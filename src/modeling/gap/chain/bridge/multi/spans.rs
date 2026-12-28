//! Partition overlapping straight edges for the stitch review. Never move an
//! endpoint or grow an edge. A cut inherits a vertex from the opposite edge
//! but its position is evaluated on the original source line.
use super::*;
use std::collections::{BTreeMap, BTreeSet};

const LIMIT: usize = 512;
const PAIR: &str = "A seam must involve exactly two edges";

#[derive(Debug)]
pub(super) struct Split {
    pub graph: Graph,
    /// One original network edge ID per expanded graph edge, including curves.
    pub source: Vec<i32>,
    /// Only subdivided lines. Each list of pieces follows native traversal.
    pub pieces: BTreeMap<i32, [P3; 2]>,
    pub groups: Vec<Vec<i32>>,
}

#[derive(Clone, Copy)]
struct Station {
    vertex: i32,
    offset: f64,
    point: P3,
}

struct Line {
    id: i32,
    direction: P3,
    ends: [Station; 2],
}

impl Line {
    fn new(id: i32, [v, w]: [i32; 2], [a, b]: [P3; 2]) -> Result<Self> {
        let length = distance(a, b);
        ensure!(
            length.is_finite() && length > JOIN && v != w,
            "Degenerate sheet line"
        );
        Ok(Self {
            id,
            direction: sub(b, a).map(|x| x / length),
            ends: [
                Station {
                    vertex: v,
                    point: a,
                    offset: 0.,
                },
                Station {
                    vertex: w,
                    point: b,
                    offset: length,
                },
            ],
        })
    }

    fn project(&self, mark: Station) -> Option<Station> {
        let [start, stop] = self.ends;
        if let Some(end) = self.ends.iter().find(|e| e.vertex == mark.vertex) {
            return Some(*end);
        }
        let offset = dot(sub(mark.point, start.point), self.direction);
        if !(0. ..=stop.offset).contains(&offset) {
            return None;
        }
        let point = std::array::from_fn(|i| start.point[i] + self.direction[i] * offset);
        (distance(point, mark.point) <= JOIN).then_some(Station {
            point,
            offset,
            vertex: mark.vertex,
        })
    }

    // The endpoints of a positive-length overlap must come from the four
    // original ends. Matching both bounds also bounds every point between
    // them, by convexity of the distance between affine interpolants.
    fn overlap(&self, other: &Self) -> Result<Option<[[Station; 2]; 2]>> {
        let mut contacts = self
            .ends
            .into_iter()
            .filter_map(|a| other.project(a).map(|b| (a, b)))
            .chain(
                other
                    .ends
                    .into_iter()
                    .filter(|b| !self.ends.iter().any(|a| a.vertex == b.vertex))
                    .filter_map(|b| self.project(b).map(|a| (a, b))),
            );
        let (Some((a, b)), Some((c, d))) = (contacts.next(), contacts.next()) else {
            return Ok(None);
        };
        ensure!(
            contacts.next().is_none()
                && distance(a.point, c.point) > JOIN
                && distance(b.point, d.point) > JOIN,
            "Ambiguous line overlap at the stitch tolerance"
        );
        // A near crossing at two tips must not turn into a short seam.
        // Compare directions over the shorter original edge, not the sliver.
        let sign = dot(self.direction, other.direction).signum();
        let deviation = distance(self.direction, other.direction.map(|x| sign * x));
        ensure!(
            deviation * self.ends[1].offset.min(other.ends[1].offset) <= 2. * JOIN,
            "Line supports diverge at a partial seam"
        );
        Ok(Some([[a, c], [b, d]]))
    }
}

fn unordered(mut pair: [i32; 2]) -> [i32; 2] {
    pair.sort_unstable();
    pair
}

// Check all positions, including projections. Comparing to just one
// representative could hide a chain of gaps spanning more than JOIN.
fn register(vertices: &mut BTreeMap<i32, Vec<P3>>, mark: Station) -> Result<()> {
    let bucket = vertices.entry(mark.vertex).or_default();
    ensure!(
        bucket.iter().all(|&p| distance(p, mark.point) <= JOIN),
        "Stitch vertex positions span more than the join tolerance"
    );
    bucket.push(mark.point);
    Ok(())
}

pub(super) fn split(
    graph: &Graph,
    lines: &BTreeMap<i32, [P3; 2]>,
    owners: &[usize],
) -> Result<Split> {
    let n = graph.len();
    ensure!(
        n <= LIMIT
            && owners.len() == n
            && graph.keys().copied().eq(1..=n as i32)
            && owners.iter().all(|id| (1..=64).contains(id)),
        "Invalid source line network"
    );
    let mut vertices = BTreeMap::new();
    let mut sources = Vec::new();
    let mut cuts = BTreeMap::new();
    for (&id, &points) in lines {
        let ends = *graph.get(&id).context("Unknown line edge")?;
        let line = Line::new(id, ends, points)?;
        for end in line.ends {
            register(&mut vertices, end)?;
        }
        cuts.insert(id, line.ends.to_vec());
        sources.push(line);
    }

    let mut size = n;
    let mut expected = BTreeSet::new();
    for (i, a) in sources.iter().enumerate() {
        for b in &sources[i + 1..] {
            let Some(intervals) = a.overlap(b)? else {
                continue;
            };
            ensure!(
                owners[a.id as usize - 1] != owners[b.id as usize - 1],
                "Cannot join a sheet to itself"
            );
            let key = unordered(intervals[0].map(|m| m.vertex));
            expected.insert((key, [a.id, b.id]));
            ensure!(expected.len() <= LIMIT / 2, "Too many overlapping seams");
            for (id, pair) in [a.id, b.id].into_iter().zip(intervals) {
                let stops = cuts.get_mut(&id).context("Missing line stops")?;
                for mark in pair {
                    register(&mut vertices, mark)?;
                    if !stops.iter().any(|stop| stop.vertex == mark.vertex) {
                        size += 1;
                        ensure!(size <= LIMIT, "At most {LIMIT} edges after splitting");
                        stops.push(mark);
                    }
                }
            }
        }
    }

    let mut out = Split {
        graph: graph.clone(),
        source: (1..=n as i32).collect(),
        pieces: BTreeMap::new(),
        groups: Vec::new(),
    };
    let mut atoms = BTreeMap::<_, Vec<i32>>::new();
    for (id, mut stops) in cuts {
        stops.sort_by(|a, b| a.offset.total_cmp(&b.offset));
        for (k, pair) in stops.windows(2).enumerate() {
            let (a, b) = (pair[0], pair[1]);
            ensure!(
                b.offset - a.offset > JOIN && distance(a.point, b.point) > JOIN,
                "Stitch cut collapses a piece at the join tolerance"
            );
            let edge = if k == 0 {
                id
            } else {
                out.source.push(id);
                out.source.len() as i32
            };
            let ends = [a.vertex, b.vertex];
            if stops.len() > 2 {
                out.graph.insert(edge, ends);
                out.pieces.insert(edge, [a.point, b.point]);
            }
            atoms.entry(unordered(ends)).or_default().push(edge);
        }
    }

    // No overlap may vanish in a second subdivision, and no new seam may
    // arise solely from two indirect contacts with a third line.
    for mut ids in atoms.into_values().filter(|g| g.len() > 1) {
        ensure!(ids.len() == 2, PAIR);
        ids.sort_unstable();
        let ends = unordered(out.graph[&ids[0]]);
        let pair = unordered([
            out.source[ids[0] as usize - 1],
            out.source[ids[1] as usize - 1],
        ]);
        ensure!(expected.remove(&(ends, pair)), PAIR);
        out.groups.push(ids);
    }
    ensure!(expected.is_empty(), PAIR);
    out.groups.sort_unstable();
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    // Synthetic networks reuse a vertex ID for coincident ends as in Network.
    fn run(edges: &[(usize, [i32; 2], [P3; 2])]) -> Result<Split> {
        let mut graph = Graph::new();
        let mut lines = BTreeMap::new();
        let mut owners = Vec::new();
        for (i, &(owner, ends, pts)) in edges.iter().enumerate() {
            let id = i as i32 + 1;
            graph.insert(id, ends);
            lines.insert(id, pts);
            owners.push(owner);
        }
        split(&graph, &lines, &owners)
    }

    fn x(a: i32, b: i32) -> [P3; 2] {
        [a, b].map(|v| [v as f64, 0., 0.])
    }

    #[test]
    fn long_edge_with_reversed_adjacent_panels_preserves_curves() -> Result<()> {
        let graph = Graph::from([
            (1, [0, 10]),
            (2, [4, 0]),
            (3, [-3, -3]),
            (4, [10, 4]),
            (5, [30, 40]),
        ]);
        let lines = BTreeMap::from([(1, x(0, 10)), (2, x(4, 0)), (4, x(10, 4)), (5, x(30, 40))]);
        let s = split(&graph, &lines, &[1, 2, 3, 4, 5])?;
        assert_eq!(s.source, [1, 2, 3, 4, 5, 1]);
        assert_eq!(s.graph[&1], [0, 4]);
        assert_eq!(s.graph[&6], [4, 10]);
        for id in 2..=5 {
            assert_eq!(s.graph[&id], graph[&id]);
        }
        assert_eq!(s.pieces, BTreeMap::from([(1, x(0, 4)), (6, x(4, 10))]));
        assert_eq!(s.groups, [vec![1, 2], vec![4, 6]]);
        Ok(())
    }

    #[test]
    fn opposite_staggered_partitions_use_native_directions() -> Result<()> {
        let s = run(&[
            (1, [0, 6], x(0, 6)),
            (1, [6, 10], x(6, 10)),
            (2, [10, 4], x(10, 4)),
            (2, [4, 0], x(4, 0)),
        ])?;
        assert_eq!(s.source, [1, 2, 3, 4, 1, 3]);
        assert_eq!(s.graph[&3], [10, 6]);
        assert_eq!(s.graph[&6], [6, 4]);
        assert_eq!(s.groups, [vec![1, 4], vec![2, 3], vec![5, 6]]);
        assert_eq!(s.pieces[&3], x(10, 6));
        assert_eq!(s.pieces[&6], x(6, 4));
        Ok(())
    }

    #[test]
    fn rotated_line_retains_two_unmatched_ends_in_order() -> Result<()> {
        let p = |i: f64| [11. + 3. * i, -7. + 4. * i, 2. - 12. * i];
        let s = run(&[(1, [9, 0], [p(9.), p(0.)]), (2, [3, 7], [p(3.), p(7.)])])?;
        assert_eq!(s.source, [1, 2, 1, 1]);
        assert_eq!(s.groups, [vec![2, 3]]);
        for (id, [a, b]) in [(1, [9, 7]), (3, [7, 3]), (4, [3, 0])] {
            assert_eq!(s.graph[&id], [a, b]);
            for (q, i) in s.pieces[&id].into_iter().zip([a, b]) {
                assert!(distance(p(i as f64), q) < 1e-10);
            }
        }
        Ok(())
    }

    #[test]
    fn overlapping_tails_can_leave_a_free_end_on_each_sheet() -> Result<()> {
        let s = run(&[(1, [0, 7], x(0, 7)), (2, [10, 4], x(10, 4))])?;
        assert_eq!(s.source, [1, 2, 1, 2]);
        assert_eq!(s.graph[&1], [0, 4]);
        assert_eq!(s.graph[&2], [10, 7]);
        assert_eq!(s.groups, [vec![3, 4]]);
        Ok(())
    }

    #[test]
    fn whole_contacts_and_crossings_are_not_cut() -> Result<()> {
        let s = run(&[
            (1, [0, 5], x(0, 5)),
            (2, [5, 0], x(5, 0)),
            (3, [5, 10], x(5, 10)),
            (4, [11, 12], [[3., 1., 0.], [3., -4., 0.]]),
            (5, [13, 14], [[7., 0., 0.], [7., 0., 3.]]),
        ])?;
        assert!(s.pieces.is_empty());
        assert_eq!(s.groups, [vec![1, 2]]);
        Ok(())
    }

    #[test]
    fn partial_projection_belongs_to_host_not_opposite_sheet() -> Result<()> {
        let pair = |y| {
            run(&[
                (1, [0, 10], x(0, 10)),
                (2, [8, 3], [[8., y, 0.], [3., y, 0.]]),
            ])
        };
        let s = pair(JOIN * 0.8)?;
        assert_eq!(s.pieces[&3], x(3, 8));
        assert_eq!(s.groups, [vec![2, 3]]);
        let disjoint = pair(JOIN * 1.1)?;
        assert!(disjoint.groups.is_empty() && disjoint.pieces.is_empty());
        Ok(())
    }

    #[test]
    fn triple_coverage_and_self_join_are_rejected() {
        let base = (1, [0, 10], x(0, 10));
        assert!(run(&[base, (1, [2, 8], x(2, 8))]).is_err());
        for (b, c) in [([10, 0], [0, 10]), ([2, 8], [5, 9]), ([3, 7], [3, 7])] {
            let err = run(&[base, (2, b, x(b[0], b[1])), (3, c, x(c[0], c[1]))]).unwrap_err();
            assert_eq!(err.to_string(), "A seam must involve exactly two edges");
        }
    }

    #[test]
    fn ambiguous_cut_and_tolerance_chain_are_rejected() {
        let base = (1, [0, 10], x(0, 10));
        let delta = JOIN * 0.8;
        assert!(
            run(&[
                base,
                (2, [0, 5], [[0., 0., 0.], [5., delta, 0.]]),
                (3, [5, 10], [[5., -delta, 0.], [10., 0., 0.]])
            ])
            .is_err()
        );
        assert!(
            run(&[
                base,
                (2, [0, 5], x(0, 5)),
                (3, [6, 10], [[5. + delta, 0., 0.], [10., 0., 0.]])
            ])
            .is_err()
        );
        assert!(run(&[base, (2, [2, 3], [[delta, 0., 0.], [3., 0., 0.]])]).is_err());
        // Contacts at the tips of two crossing supports do not make a seam.
        assert!(run(&[base, (2, [11, 12], [[9.9999, 0., 0.], [20., 0.1, 0.]])]).is_err());
    }

    #[test]
    fn invalid_geometry_and_overflow_fail_before_indexing() {
        let graph = Graph::from([(1, [0, 1])]);
        for len in [0., JOIN, f64::INFINITY, f64::NAN] {
            assert!(run(&[(1, [0, 1], [[0., 0., 0.], [len, 0., 0.]])]).is_err());
        }
        assert!(run(&[(1, [5, 5], x(0, 10))]).is_err());
        assert!(split(&graph, &BTreeMap::new(), &[]).is_err());
        assert!(split(&graph, &BTreeMap::from([(2, x(1, 2))]), &[1]).is_err());
        let mut graph: Graph = (1..=512).map(|k| (k, [-k, -k])).collect();
        graph.insert(1, [0, 4]);
        graph.insert(2, [1, 2]);
        let mut owners = [1; 512];
        owners[1] = 2;
        assert!(
            split(
                &graph,
                &BTreeMap::from([(1, x(0, 4)), (2, x(1, 2))]),
                &owners
            )
            .is_err()
        );
    }
}
