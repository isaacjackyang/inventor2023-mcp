//! Insert analytic circular cuts into the existing line/network partition.
//! Keep the old edge ID for the first piece and append further IDs in order.
//! Whole curves are still compared by the original stroke matcher.
use super::*;

pub(super) type ArcCuts = BTreeMap<i32, [P3; 3]>;

#[derive(Default)]
struct Positions(Vec<(i32, P3)>);

impl Positions {
    // A new line or arc cut can inherit a label through an original endpoint.
    // Require every point in the mixed network to agree directly, not just
    // through that common endpoint.
    fn add(&mut self, labels: [i32; 2], ends: [P3; 2]) -> Result<()> {
        ensure!(
            labels[0] != labels[1] && labels.iter().all(|&v| v >= 0),
            "Invalid split endpoints"
        );
        for (v, p) in labels.into_iter().zip(ends) {
            ensure!(
                p.into_iter().all(|x| x.is_finite() && x.abs() <= 1e6)
                    && self
                        .0
                        .iter()
                        .all(|&(w, q)| (distance(p, q) <= JOIN) == (v == w)),
                "Ambiguous projected vertex in mixed sheet network"
            );
            self.0.push((v, p));
        }
        Ok(())
    }
}

pub(super) fn integrate(
    net: &mut spans::Split,
    addresses: &[Address],
    original: &Graph,
    endpoints: &BTreeMap<i32, [P3; 2]>,
    circles: &[frame::Circle],
    whole: &[Vec<i32>],
) -> Result<ArcCuts> {
    let mut cuts = ArcCuts::new();
    if circles.is_empty() {
        return Ok(cuts);
    }

    // A full circle's first real cut is selected in base/edge order.
    // Work-surface enumeration and transient vertex labels must not choose it.
    let mut ordered = circles.to_vec();
    let mut seen = BTreeSet::new();
    for arc in &ordered {
        ensure!(
            arc.source > 0
                && (arc.source as usize) <= addresses.len()
                && seen.insert(arc.source)
                && addresses[arc.source as usize - 1].0 == arc.owner,
            "Invalid circular source"
        );
    }
    ordered.sort_by_key(|a| addresses[a.source as usize - 1]);
    let canonical = ordered
        .iter()
        .enumerate()
        .map(|(i, a)| frame::Circle {
            source: i as i32 + 1,
            ..*a
        })
        .collect::<Vec<_>>();
    let projected = frame::project(&canonical, JOIN, true).map_err(anyhow::Error::msg)?;
    let divided = |id| projected.split.per_source[&id].len() > 1;
    if !projected.split.per_source.keys().copied().any(divided) {
        return Ok(cuts);
    }

    let mut positions = Positions::default();
    for (&id, &ends) in endpoints {
        // A divided line's first piece reuses its source ID, but its
        // terminal vertex is no longer the original edge's stop vertex.
        let &labels = original.get(&id).context("Unknown native edge")?;
        // A complete circle can carry a periodic parameter seam. It is
        // not a cut and is not a topological end of a partial interval.
        if labels[0] != labels[1] {
            positions.add(labels, ends)?;
        }
    }
    for (&id, &ends) in &net.pieces {
        positions.add(net.graph[&id], ends)?;
    }

    let mut claimed = BTreeSet::new();
    let mut edges = BTreeMap::new();
    for (&rank, pieces) in &projected.split.per_source {
        let arc = ordered[rank as usize - 1];
        let source = arc.source;
        ensure!(
            !net.pieces.contains_key(&source),
            "Edge cannot be both line and arc"
        );
        let f = projected.frames[&rank];
        let t = projected.trims[&rank];
        let point = |angle| f.point(t.center_mm, t.radius_mm, angle);
        let mut previous = None;
        let mut first = None;
        for (idx, piece) in pieces.iter().enumerate() {
            let id = if idx == 0 {
                source
            } else {
                ensure!(net.source.len() < 512, "At most 512 edges after splitting");
                net.source.push(source);
                net.source.len() as i32
            };
            edges.insert(
                arcs::Key {
                    source: rank,
                    part: idx + 1,
                },
                id,
            );
            if pieces.len() == 1 {
                continue;
            }
            claimed.insert(source);
            let labels = piece.vertices.context("Circular piece lacks endpoints")?;
            let [a, m, b] = [0., 0.5, 1.].map(|p| point(piece.start_rad + p * piece.sweep_rad));
            positions.add(labels, [a, b])?;
            // Emit a continuous chain. Keep the native start and stop on
            // partial arcs, and repeat the first actual cut on full rings.
            let start = previous.unwrap_or_else(|| arc.ends.map_or(a, |(_, points)| points[0]));
            let origin = *first.get_or_insert(start);
            let stop = if idx + 1 == pieces.len() {
                arc.ends.map_or(origin, |(_, points)| points[2])
            } else {
                b
            };
            ensure!(
                distance(start, a) <= JOIN && distance(stop, b) <= JOIN,
                "Disconnected arc subdivision"
            );
            net.graph.insert(id, labels);
            cuts.insert(id, [start, m, stop]);
            previous = Some(stop);
        }
    }
    for pair in projected.split.pairs.iter().copied() {
        if pair.iter().any(|k| divided(k.source)) {
            let ids = pair.map(|k| edges[&k]);
            for id in ids {
                claimed.insert(net.source[id as usize - 1]);
            }
            net.groups.push(ids.to_vec());
        }
    }
    ensure!(
        !whole.iter().flatten().any(|id| claimed.contains(id)),
        "A seam must involve exactly two edges"
    );
    Ok(cuts)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    // Two half cylinders on a circular end plate. One vertical joint is
    // split at z=3.7 while the opposite side of the joint is a single line.
    fn halves(reverse: bool, flip: bool, drift: f64, conflict: bool) -> Result<Value> {
        let mut raw = Graph::new();
        let mut positions = BTreeMap::new();
        let mut lines = BTreeMap::new();
        let mut addresses = Vec::new();
        let mut circles = Vec::new();
        let points = [
            [6., 0., 0.],
            [-6., 0., 0.],
            [-6., 0., 10.],
            [6., 0., 10.],
            [-6., 0., 3.7],
        ];
        let mut rows = [
            (1, 1, [0, 1], 1.),
            (1, 2, [2, 3], 1.),
            (1, 3, [1, 4], 0.),
            (1, 4, [4, 2], 0.),
            (1, 5, [3, 0], 0.),
            (2, 1, [1, 0], -1.),
            (2, 2, [3, 2], -1.),
            (2, 3, [0, 3], 0.),
            (2, 4, [2, 1], 0.),
            (3, 1, [0, 0], 0.),
        ];
        if reverse {
            rows.reverse();
        }
        for (k, (owner, edge, labels, side)) in rows.into_iter().enumerate() {
            let id = k as i32 + 1;
            addresses.push((owner, edge));
            let [a, b] = labels.map(|v| points[v as usize]);
            if owner == 3 && !reverse {
                raw.insert(id, [-id, -id]);
            } else {
                raw.insert(id, labels);
                positions.insert(id, [a, b]);
            }
            if owner != 3 && side == 0. {
                let line = [a, b].map(|[x, y, z]| [x, y, if z == 0. { -drift } else { z }]);
                lines.insert(id, line);
                positions.insert(id, line);
                continue;
            }
            let full = owner == 3;
            circles.push(frame::Circle {
                source: id,
                owner,
                center: [0., 0., if full { drift } else { a[2] }],
                axis: [0., 0., if flip { -1. } else { 1. }],
                radius: 6.,
                length: if full { 12. * PI } else { 6. * PI },
                ends: (!full).then_some((labels, [a, [0., 6. * side, a[2]], b])),
            });
        }
        let owners = addresses.iter().map(|a| a.0).collect::<Vec<_>>();
        let mut net = spans::split(&raw, &lines, &owners)?;
        let whole = if conflict { vec![vec![1, 6]] } else { vec![] };
        let cuts = integrate(&mut net, &addresses, &raw, &positions, &circles, &whole)?;
        segmented(3, &addresses, &lines, &net, &whole, &cuts)
    }

    #[test]
    fn mixed_cut_inventory_uses_base_order_and_arc_midpoints() -> Result<()> {
        let report = halves(false, false, 0., false)?;
        for reverse in [false, true] {
            for flip in [false, true] {
                assert_eq!(report, halves(reverse, flip, 0., false)?);
            }
        }
        assert_eq!(report["free_edge_count"], 10);
        assert_eq!(report["piece_count"], 12);
        assert_eq!(report["seam_count"], 5);
        assert_eq!(report["opening_count"], 1);
        assert_eq!(
            report["unpaired"],
            json!([{"base":1,"edge":2},{"base":2,"edge":2}])
        );
        let cuts = report["split_edges"].as_array().unwrap();
        assert_eq!(cuts.len(), 2);
        assert_eq!(cuts[0]["base"], 2);
        assert_eq!(cuts[0]["edge"], 4);
        assert!(!cuts[0].as_object().unwrap().contains_key("midpoints_mm"));
        let line: [P3; 3] = serde_json::from_value(cuts[0]["points_mm"].clone())?;
        assert!(distance(line[1], [-6., 0., 3.7]) < 1e-8);
        assert_eq!(cuts[1]["base"], 3);
        assert_eq!(cuts[1]["edge"], 1);
        let points: [P3; 3] = serde_json::from_value(cuts[1]["points_mm"].clone())?;
        let mids: [P3; 2] = serde_json::from_value(cuts[1]["midpoints_mm"].clone())?;
        assert_eq!(points[0], points[2]);
        assert!(distance(points[0], [6., 0., 0.]) < 1e-8);
        assert!(distance(points[1], [-6., 0., 0.]) < 1e-8);
        assert!(distance(mids[0], [0., 6., 0.]) < 1e-8);
        assert!(distance(mids[1], [0., -6., 0.]) < 1e-8);
        Ok(())
    }

    #[test]
    fn line_and_arc_must_agree_directly_and_not_reuse_a_seam() {
        let error = halves(false, false, 0.8 * JOIN, false).unwrap_err();
        assert!(error.to_string().contains("Ambiguous projected vertex"));
        let error = halves(false, false, 0., true).unwrap_err();
        assert!(error.to_string().contains("exactly two edges"));
    }

    #[test]
    fn cut_major_arcs_retain_native_orientation_and_exposed_middle() -> Result<()> {
        let p = [2., 0., 0.];
        let q = [0., -2., 0.];
        let r = [-2., 0., 0.];
        let s = [0., 2., 0.];
        let t = 2f64.sqrt();
        let template = frame::Circle {
            source: 1,
            owner: 1,
            center: [0.; 3],
            axis: [0., 0., 1.],
            radius: 2.,
            length: 3. * PI,
            ends: Some(([0, 1], [p, [-t, t, 0.], q])),
        };
        let second = frame::Circle {
            source: 2,
            owner: 2,
            ends: Some(([2, 3], [r, [t, -t, 0.], s])),
            ..template
        };
        let raw = Graph::from([(1, [0, 1]), (2, [2, 3])]);
        let ends = BTreeMap::from([(1, [p, q]), (2, [r, s])]);
        let mut net = spans::split(&raw, &BTreeMap::new(), &[1, 2])?;
        let cuts = integrate(
            &mut net,
            &[(1, 1), (2, 1)],
            &raw,
            &ends,
            &[template, second],
            &[],
        )?;
        assert_eq!(net.source, [1, 2, 1, 1, 2, 2]);
        assert_eq!(cuts[&1][0], p);
        assert_eq!(cuts[&4][2], q);
        assert_eq!(cuts[&2][0], r);
        assert_eq!(cuts[&6][2], s);
        assert!(distance(cuts[&3][1], [-t, t, 0.]) < 1e-8);
        assert!(distance(cuts[&5][1], [t, -t, 0.]) < 1e-8);
        let owners = net.source.iter().map(|&i| i as usize).collect::<Vec<_>>();
        let pairing = topology::pairing(2, &owners, net.groups.iter().map(Vec::as_slice)).unwrap();
        assert_eq!(pairing.seams, [[1, 6], [2, 4]]);
        assert_eq!(pairing.remaining, [3, 5]);
        Ok(())
    }

    #[test]
    fn keep_whole_curves_in_the_legacy_matcher_and_bound_expansion() -> Result<()> {
        let full = frame::Circle {
            source: 1,
            owner: 1,
            center: [0.; 3],
            axis: [0., 0., 1.],
            radius: 1.,
            length: 2. * PI,
            ends: None,
        };
        let mut second = frame::Circle {
            source: 2,
            owner: 2,
            ..full
        };
        let raw: Graph = (1..=512).map(|i| (i, [-i, -i])).collect();
        let mut owners = [1; 512];
        owners[1] = 2;
        let mut net = spans::split(&raw, &BTreeMap::new(), &owners)?;
        let addresses = owners
            .iter()
            .enumerate()
            .map(|(i, &owner)| (owner, i as i32 + 1))
            .collect::<Vec<_>>();
        let cuts = integrate(
            &mut net,
            &addresses,
            &raw,
            &BTreeMap::new(),
            &[full, second],
            &[vec![1, 2]],
        )?;
        assert!(cuts.is_empty() && net.groups.is_empty() && net.graph == raw);
        second.length = PI;
        second.ends = Some(([0, 1], [[1., 0., 0.], [0., 1., 0.], [-1., 0., 0.]]));
        let mut raw = raw;
        raw.insert(2, [0, 1]);
        net.graph = raw.clone();
        let ends = BTreeMap::from([(2, [[1., 0., 0.], [-1., 0., 0.]])]);
        let error = integrate(&mut net, &addresses, &raw, &ends, &[full, second], &[]).unwrap_err();
        assert!(error.to_string().contains("512"));
        Ok(())
    }
}
