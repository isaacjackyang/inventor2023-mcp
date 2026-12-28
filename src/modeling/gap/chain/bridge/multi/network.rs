//! Resolve body-local keys before joining endpoints across bodies. A joint
//! must fit inside the tolerance pairwise, not just via a chain of near hits.
use super::*;
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd, Hash)]
pub(super) struct Owner(Option<i32>, i32);
impl Owner {
    pub fn of(t: &BodyRef) -> Self {
        Self(t.work_surface, t.body)
    }
    pub fn target(self) -> BodyRef {
        BodyRef {
            work_surface: self.0,
            body: self.1,
        }
    }
}
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd, Hash)]
pub(super) struct Key(pub Owner, pub i32);
impl Key {
    pub fn resolve(default: &BodyRef, item: &Member) -> Result<Self> {
        let (t, i) = match item {
            Member::Local(i) => (default, *i),
            Member::Other { target, edge } => (target, *edge),
        };
        t.validate()?;
        check::index(i)?;
        Ok(Self(Owner::of(t), i))
    }
    pub fn value(self, t: &BodyRef) -> Value {
        if self.0 == Owner::of(t) {
            json!(self.1)
        } else {
            json!({"target":address(&self.0.target()),"edge":self.1})
        }
    }
}
#[derive(Clone, Copy)]
struct Vertex {
    owner: Owner,
    id: i32,
    p: P3,
}
struct Segment {
    ends: Option<[Vertex; 2]>,
    line: bool,
    owner: Owner,
}
pub(super) struct Network {
    pub graph: Graph,
    pub objects: BTreeMap<i32, Obj>,
    pub keys: BTreeMap<i32, Key>,
    pub free: BTreeSet<i32>,
    pub joints: usize,
    pub max_gap: f64,
    pub duplicates: Vec<Vec<i32>>,
    pub curves: seams::Matches,
    pub endpoints: BTreeMap<i32, [P3; 2]>,
    pub lines: BTreeSet<i32>,
}
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

fn cluster(vertices: &[Vertex]) -> Result<(Vec<i32>, usize, f64)> {
    let mut parent: Vec<_> = (0..vertices.len()).collect();
    for (i, a) in vertices.iter().enumerate() {
        for (j, b) in vertices[..i].iter().enumerate() {
            if a.owner == b.owner {
                if a.id != b.id {
                    continue;
                }
                ensure!(
                    distance(a.p, b.p) <= JOIN,
                    "Inconsistent native vertex positions"
                );
            } else if distance(a.p, b.p) > JOIN {
                continue;
            }
            let x = root(&mut parent, i);
            let y = root(&mut parent, j);
            parent[x.max(y)] = x.min(y);
        }
    }
    let mut merged = BTreeSet::new();
    let mut gap = 0_f64;
    let labels = (0..vertices.len())
        .map(|i| root(&mut parent, i) as i32)
        .collect::<Vec<_>>();
    for (i, a) in vertices.iter().enumerate() {
        for (j, b) in vertices[..i].iter().enumerate() {
            if labels[i] != labels[j] {
                continue;
            }
            ensure!(
                a.owner != b.owner || a.id == b.id,
                "Joining across bodies would merge distinct vertices on one body"
            );
            let d = distance(a.p, b.p);
            ensure!(
                d <= JOIN,
                "Ambiguous chain of endpoints spans {d} mm, beyond {JOIN} mm"
            );
            if a.owner != b.owner {
                merged.insert(labels[i]);
                gap = gap.max(d)
            }
        }
    }
    Ok((labels, merged.len(), gap))
}
struct Topology {
    graph: Graph,
    joints: usize,
    max_gap: f64,
    duplicates: Vec<Vec<i32>>,
}
fn topology(segments: &[Segment]) -> Result<Topology> {
    let vertices = segments
        .iter()
        .filter_map(|s| s.ends)
        .flatten()
        .collect::<Vec<_>>();
    let (labels, joints, max_gap) = cluster(&vertices)?;
    let mut graph = Graph::new();
    let mut lines = BTreeMap::<[i32; 2], Vec<i32>>::new();
    let mut offset = 0;
    for (k, s) in segments.iter().enumerate() {
        let id = k as i32 + 1;
        let ends = if let Some([a, b]) = s.ends {
            let pair = [labels[offset], labels[offset + 1]];
            offset += 2;
            ensure!(
                pair[0] != pair[1] || a.id == b.id,
                "Joint collapses edge {id}"
            );
            pair
        } else {
            [-id, -id]
        };
        graph.insert(id, ends);
        if s.line {
            let mut pair = ends;
            pair.sort();
            lines.entry(pair).or_default().push(id)
        }
    }
    let duplicates = lines
        .into_values()
        .filter(|ids| {
            ids.iter()
                .map(|i| segments[*i as usize - 1].owner)
                .collect::<BTreeSet<_>>()
                .len()
                > 1
        })
        .collect();
    Ok(Topology {
        graph,
        joints,
        max_gap,
        duplicates,
    })
}
impl Network {
    pub fn read(c: &Obj, requested: &BTreeSet<Key>, deadline: Instant) -> Result<Self> {
        ensure!(requested.len() <= 512, "Specify at most 512 edges");
        let mut keys = BTreeMap::new();
        let mut objects = BTreeMap::new();
        let mut free = BTreeSet::new();
        let mut segments = vec![];
        let mut bodies = Vec::<Obj>::new();
        let mut current = None;
        let mut all = None;
        let mut count = 0;
        let mut solid = false;
        for (k, &key) in requested.iter().enumerate() {
            ensure!(Instant::now() < deadline, "Patch network time limit");
            let id = k as i32 + 1;
            let Key(owner, index) = key;
            if current != Some(owner) {
                let body = owner.target().get(c)?;
                for prev in &bodies {
                    ensure!(
                        !body.same(prev)?,
                        "One body was selected using multiple addresses"
                    )
                }
                let edges = body.obj("Edges")?;
                count = edges.int("Count")?;
                all = Some(edges);
                solid = body.flag("IsSolid")?;
                bodies.push(body);
                current = Some(owner)
            }
            ensure!(index <= count, "Edge outside body");
            let edge = all
                .as_ref()
                .context("Missing edge collection")?
                .item(index)?;
            if !solid && caps::free(&edge)? {
                free.insert(id);
            }
            let vertex = |v: Obj| -> Result<Vertex> {
                let p = xyz(&v.obj("Point")?)?;
                ensure!(p.iter().all(|n| n.is_finite()), "Invalid endpoint");
                Ok(Vertex {
                    owner,
                    id: v.int("TransientKey")?,
                    p,
                })
            };
            let ends = match (edge.optional("StartVertex")?, edge.optional("StopVertex")?) {
                (Some(a), Some(b)) => Some([vertex(a)?, vertex(b)?]),
                (None, None) => None,
                _ => bail!("Incomplete edge {index}"),
            };
            segments.push(Segment {
                ends,
                line: matches!(edge.int("GeometryType")?, 5122 | 5123),
                owner,
            });
            objects.insert(id, edge);
            keys.insert(id, key);
        }
        let Topology {
            graph,
            joints,
            max_gap,
            duplicates,
        } = topology(&segments)?;
        let curves = seams::detect(
            &graph,
            &keys,
            &objects,
            |id| !segments[id as usize - 1].line,
            deadline,
        )?;
        let endpoints = segments
            .iter()
            .enumerate()
            .filter_map(|(i, s)| s.ends.map(|[a, b]| (i as i32 + 1, [a.p, b.p])))
            .collect();
        Ok(Self {
            endpoints,
            lines: segments
                .iter()
                .enumerate()
                .filter(|(_, s)| s.line)
                .map(|(i, _)| i as i32 + 1)
                .collect(),
            curves,
            graph,
            keys,
            objects,
            free,
            joints,
            max_gap,
            duplicates,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn vertex(owner: i32, id: i32, p: P3) -> Vertex {
        Vertex {
            owner: Owner(Some(owner), 1),
            id,
            p,
        }
    }
    fn line(a: Vertex, b: Vertex) -> Segment {
        Segment {
            owner: a.owner,
            ends: Some([a, b]),
            line: true,
        }
    }
    #[test]
    fn walls_exclude_duplicates_and_keep_both_perimeters() {
        for n in 3..=32 {
            let mut sides = vec![];
            for i in 0..n {
                let corner = |k: i32, z: f64| {
                    let t = std::f64::consts::TAU * ((k % n) as f64) / (n as f64);
                    [
                        100. * t.cos(),
                        100. * t.sin(),
                        z + if i % 2 == 0 { 0. } else { JOIN * 0.8 },
                    ]
                };
                let a = vertex(i + 1, 1, corner(i, 0.));
                let b = vertex(i + 1, 2, corner(i + 1, 0.));
                let c = vertex(i + 1, 3, corner(i + 1, 8.));
                let d = vertex(i + 1, 4, corner(i, 8.));
                sides.extend([line(a, b), line(b, c), line(c, d), line(d, a)]);
            }
            for offset in 0..8 {
                sides.rotate_left(offset);
                let mut t = topology(&sides).unwrap();
                assert_eq!(t.joints, 2 * n as usize);
                assert_eq!(t.duplicates.len(), n as usize);
                assert!((t.max_gap - 0.8 * JOIN).abs() < 1e-10);
                for group in t.duplicates {
                    assert_eq!(group.len(), 2);
                    for k in group {
                        t.graph.remove(&k);
                    }
                }
                let paths = caps::cycles(&t.graph).unwrap();
                assert_eq!(paths.len(), 2);
                assert!(paths.iter().all(|p| p.len() == n as usize));
            }
        }
    }
    #[test]
    fn joint_tolerance_and_nontransitive_rejection() {
        let a = vertex(1, 1, [0.; 3]);
        let b = vertex(2, 1, [0.75 * JOIN, 0., 0.]);
        let c = vertex(3, 1, [1.5 * JOIN, 0., 0.]);
        assert!(cluster(&[a, b, c]).is_err());
        assert!(cluster(&[c, a, b]).is_err());
        assert_eq!(cluster(&[a, c]).unwrap().1, 0);
        let d = vertex(1, 2, [JOIN, 0., 0.]);
        assert_eq!(cluster(&[a, d]).unwrap().1, 0);
        assert!(cluster(&[a, b, d]).is_err());
        for (m, joined) in [(0., 1), (1., 1), (1.0001, 0)] {
            let p = vertex(2, 3, [JOIN * m, 0., 0.]);
            assert_eq!(cluster(&[a, p]).unwrap().1, joined);
        }
    }
    #[test]
    fn shared_endpoints_do_not_imply_shared_curve() {
        let a = vertex(1, 1, [0.; 3]);
        let b = vertex(1, 2, [10., 2., 3.]);
        let c = vertex(2, 1, b.p);
        let d = vertex(2, 2, a.p);
        let mut arc = line(c, d);
        arc.line = false;
        let t = topology(&[line(a, b), arc]).unwrap();
        assert!(t.duplicates.is_empty());
        assert_eq!(caps::cycles(&t.graph).unwrap(), vec![vec![1, 2]]);
    }
}
