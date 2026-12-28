//! Account for every free edge before asking Inventor to knit imported bases.
//! IDs in the report refer to the original bases and body edge collections,
//! independent of the work-surface ordering and of transient vertex keys.
use super::*;
use std::collections::BTreeMap;
mod arcs;
mod frame;
mod mixed;

type Address = (usize, i32);

pub(in crate::modeling) fn sheet_seams(c: &Obj, work_indices: &[i32]) -> Result<Value> {
    ensure!(
        (2..=64).contains(&work_indices.len()),
        "Expected 2 to 64 sheet bases"
    );
    let deadline = Instant::now() + Duration::from_secs(120);
    let works = c.obj("WorkSurfaces")?;
    let mut bases = BTreeMap::new();
    let mut requested = BTreeSet::new();
    for (pos, &index) in work_indices.iter().enumerate() {
        let target = BodyRef {
            work_surface: Some(index),
            body: 1,
        };
        target.validate()?;
        let owner = Owner::of(&target);
        ensure!(
            bases.insert(owner, pos + 1).is_none(),
            "Repeated work surface"
        );
        let bodies = works.item(index)?.obj("SurfaceBodies")?;
        ensure!(bodies.int("Count")? == 1, "Use one body per work surface");
        let body = bodies.item(1)?;
        let shells = body.obj("FaceShells")?;
        ensure!(
            !body.flag("IsSolid")?
                && shells.int("Count")? == 1
                && !shells.item(1)?.flag("IsClosed")?,
            "Use one connected open sheet per base"
        );
        let edges = body.obj("Edges")?;
        let count = edges.int("Count")?;
        ensure!(
            (1..=20000).contains(&count),
            "Invalid source sheet edge count"
        );
        let previous = requested.len();
        for i in 1..=count {
            ensure!(Instant::now() < deadline, "Sheet seam scan timed out");
            let edge = edges.item(i)?;
            match edge.obj("EdgeUses")?.int("Count")? {
                2 => continue,
                1 => ensure!(
                    edge.obj("Faces")?.int("Count")? == 1,
                    "Ambiguous sheet edge"
                ),
                _ => bail!("Non-manifold sheet edge"),
            }
            let eval = edge.obj("Evaluator")?;
            let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
            let length = eval.length_mm(lo, hi)?;
            ensure!(
                length.is_finite() && length > JOIN,
                "Sheet edge collapses at the stitch tolerance"
            );
            requested.insert(Key(owner, i));
            ensure!(requested.len() <= 512, "Use at most 512 free edges");
        }
        ensure!(
            requested.len() > previous,
            "A source sheet has no free edges"
        );
    }
    let net = Network::read(c, &requested, deadline)?;
    ensure!(
        net.free.len() == requested.len(),
        "Source edges changed during seam review"
    );
    ensure!(
        net.curves.unresolved.is_empty(),
        "Unresolved curved seam comparisons"
    );
    let addresses = net
        .keys
        .values()
        .map(|Key(owner, i)| (bases[owner], *i))
        .collect::<Vec<_>>();
    let lines = net
        .lines
        .iter()
        .map(|id| {
            Ok((
                *id,
                *net.endpoints
                    .get(id)
                    .context("Straight sheet edge lacks endpoints")?,
            ))
        })
        .collect::<Result<BTreeMap<_, _>>>()?;
    let owners = addresses.iter().map(|a| a.0).collect::<Vec<_>>();
    let mut expanded = spans::split(&net.graph, &lines, &owners)?;
    let circles = read_circles(&net, &owners, deadline)?;
    let curved = mixed::integrate(
        &mut expanded,
        &addresses,
        &net.graph,
        &net.endpoints,
        &circles,
        &net.curves.groups,
    )?;
    ensure!(Instant::now() < deadline, "Sheet subdivision timed out");
    if expanded.pieces.is_empty() && curved.is_empty() {
        // Whole-edge plans retain their original representation and hash.
        return describe(
            work_indices.len(),
            &addresses,
            &net.graph,
            expanded
                .groups
                .iter()
                .chain(&net.curves.groups)
                .map(Vec::as_slice),
        );
    }
    segmented(
        work_indices.len(),
        &addresses,
        &lines,
        &expanded,
        &net.curves.groups,
        &curved,
    )
}

// The evaluator's mid-parameter point is also the arc-length midpoint of a
// native circular trim. It is independent of parameter direction. Retain the
// native vertex order when recovering the signed sweep, including major arcs.
fn read_circles(net: &Network, owners: &[usize], deadline: Instant) -> Result<Vec<frame::Circle>> {
    let mut candidates = Vec::new();
    for (&id, edge) in &net.objects {
        if !net.lines.contains(&id) {
            ensure!(Instant::now() < deadline, "Arc review timed out");
            let kind = edge.int("GeometryType")?;
            if matches!(kind, 5124 | 5125) {
                candidates.push((id, edge, kind));
            }
        }
    }
    // Complete circles alone never introduce cuts. Keep the whole-curve
    // stroke checks for those networks, just as for noncircular curves.
    if candidates.len() < 2 || !candidates.iter().any(|(_, _, kind)| *kind == 5125) {
        return Ok(Vec::new());
    }
    let mut circles = Vec::with_capacity(candidates.len());
    for (id, edge, kind) in candidates {
        ensure!(Instant::now() < deadline, "Arc review timed out");
        let g = edge.obj("Geometry")?;
        let ev = edge.obj("Evaluator")?;
        let [lo, hi] = ev.out_numbers::<2>("GetParamExtents")?;
        ensure!(
            lo.is_finite() && hi.is_finite() && hi > lo,
            "Invalid circular parameter bounds"
        );
        let labels = net.graph[&id];
        let ends = if kind == 5125 {
            let &[a, b] = net
                .endpoints
                .get(&id)
                .context("Trimmed circle lacks native endpoints")?;
            Some((labels, [a, ev.curve_value((lo + hi) * 0.5, false)?, b]))
        } else {
            ensure!(
                labels[0] == labels[1],
                "Full circle has distinct end vertices"
            );
            None
        };
        circles.push(frame::Circle {
            source: id,
            owner: owners[id as usize - 1],
            center: xyz(&g.obj("Center")?)?,
            axis: inspect::vector(&g.obj("Normal")?)?,
            radius: g.number("Radius")? * 10.,
            length: ev.length_mm(lo, hi)?,
            ends,
        });
    }
    Ok(circles)
}

// Only split edges carry a piece number. Each piece runs from points_mm[i-1]
// to points_mm[i] along the original StartVertex -> StopVertex direction.
// Group the cuts by native address, never by work surface collection position.
fn segmented(
    bases: usize,
    addresses: &[Address],
    lines: &BTreeMap<i32, [P3; 2]>,
    split: &spans::Split,
    curves: &[Vec<i32>],
    curved: &mixed::ArcCuts,
) -> Result<Value> {
    ensure!(
        split.source.len() == split.graph.len() && split.graph.len() > addresses.len(),
        "Invalid segmented edge inventory"
    );
    let mut chains = BTreeMap::<Address, Vec<P3>>::new();
    let mut mids = BTreeMap::<Address, Vec<P3>>::new();
    let mut expanded = Vec::with_capacity(split.source.len());
    let mut parts = BTreeMap::new();
    for (index, &original) in split.source.iter().enumerate() {
        let id = i32::try_from(index + 1)?;
        let addr = *addresses
            .get(
                usize::try_from(original)?
                    .checked_sub(1)
                    .context("Invalid original edge")?,
            )
            .context("Unknown original edge")?;
        expanded.push(addr);
        let (start, a, b) = match (split.pieces.get(&id), curved.get(&id)) {
            (Some(&[a, b]), None) => {
                let &[start, _] = lines
                    .get(&original)
                    .context("Expected a straight source edge")?;
                (start, a, b)
            }
            (None, Some(&[a, m, b])) => {
                ensure!(!lines.contains_key(&original), "Arc cut on a line");
                mids.entry(addr).or_default().push(m);
                (a, a, b)
            }
            (None, None) => continue,
            _ => bail!("Conflicting line and arc subdivisions"),
        };
        let points = chains.entry(addr).or_insert_with(|| vec![start]);
        ensure!(points.last() == Some(&a), "Disconnected split points");
        parts.insert(id, points.len());
        points.push(b);
    }
    let mut cuts = Vec::new();
    for ((base, edge), points) in chains {
        let index = addresses
            .iter()
            .position(|a| *a == (base, edge))
            .context("Missing split source")?;
        ensure!(points.len() >= 3, "Incomplete edge subdivision");
        if let Some(midpoints) = mids.remove(&(base, edge)) {
            ensure!(points.len() == midpoints.len() + 1, "Missing arc midpoint");
            cuts.push(json!({"base":base,"edge":edge,"points_mm":points,"midpoints_mm":midpoints}));
        } else {
            let end = lines[&(index as i32 + 1)][1];
            ensure!(points.last() == Some(&end), "Incomplete edge subdivision");
            cuts.push(json!({"base":base,"edge":edge,"points_mm":points}));
        }
    }
    let groups = split.groups.iter().chain(curves).map(Vec::as_slice);
    let mut report = inventory(bases, &expanded, &split.graph, groups, &parts)?;
    report["split_edges"] = json!(cuts);
    report["piece_count"] = json!(expanded.len());
    report["free_edge_count"] = json!(addresses.len());
    Ok(report)
}

fn describe<'a>(
    bases: usize,
    addresses: &[Address],
    graph: &Graph,
    groups: impl IntoIterator<Item = &'a [i32]>,
) -> Result<Value> {
    inventory(bases, addresses, graph, groups, &BTreeMap::new())
}
fn inventory<'a>(
    bases: usize,
    addresses: &[Address],
    graph: &Graph,
    groups: impl IntoIterator<Item = &'a [i32]>,
    parts: &BTreeMap<i32, usize>,
) -> Result<Value> {
    let owners = addresses.iter().map(|a| a.0).collect::<Vec<_>>();
    let plan = topology::pairing(bases, &owners, groups).map_err(anyhow::Error::msg)?;
    ensure!(
        graph.keys().copied().eq(1..=addresses.len() as i32),
        "Inconsistent seam edge numbers"
    );
    let mut boundary = Graph::new();
    for &edge in &plan.remaining {
        boundary.insert(edge, graph[&edge]);
    }
    let openings = caps::cycles(&boundary)
        .context("Remaining free edges must form closed non-branching loops")?;
    check_fans(graph, &owners, &plan.seams)?;

    // Network IDs are dense in work-surface order. Canonicalize both the
    // members and the list of pairs in the caller's base-feature order.
    let position = |id: i32| {
        (
            addresses[id as usize - 1],
            parts.get(&id).copied().unwrap_or(0),
        )
    };
    let entry = |((base, edge), piece): (Address, usize)| {
        if piece == 0 {
            json!({"base":base,"edge":edge})
        } else {
            json!({"base":base,"edge":edge,"piece":piece})
        }
    };
    let mut pairs = plan
        .seams
        .into_iter()
        .map(|pair| {
            let mut ends = pair.map(position);
            ends.sort_unstable();
            ends
        })
        .collect::<Vec<_>>();
    pairs.sort_unstable();
    let mut unpaired = plan
        .remaining
        .iter()
        .map(|&id| position(id))
        .collect::<Vec<_>>();
    unpaired.sort_unstable();
    let boundary_ids = unpaired.into_iter().map(entry).collect::<Vec<_>>();
    let seams = pairs
        .into_iter()
        .map(|pair| pair.map(entry))
        .collect::<Vec<_>>();
    Ok(json!({
        "free_edge_count":addresses.len(),
        "seam_count":seams.len(),
        "seams":seams,
        "remaining_edges":boundary.len(),
        "unpaired":boundary_ids,
        "opening_count":openings.len(),
        "join_tolerance_mm":JOIN,
    }))
}

// Even when the global seam graph is connected, two independent fans can
// pinch at one vertex. At each junction, a sheet must contribute exactly
// two incident ends, and the local fans must connect via seams at that point.
fn check_fans(graph: &Graph, owners: &[usize], seams: &[[i32; 2]]) -> Result<()> {
    let owner = |id: i32| owners[id as usize - 1];
    let mut fans = BTreeMap::<i32, BTreeMap<usize, Vec<usize>>>::new();
    let mut degrees = BTreeMap::<(i32, usize), usize>::new();
    for (&id, &[a, b]) in graph {
        // Full circles have no topological endpoints. Network assigns a
        // distinct negative vertex to every vertex-free edge.
        if a == b && a < 0 {
            continue;
        }
        for v in [a, b] {
            *degrees.entry((v, owner(id))).or_default() += 1;
            fans.entry(v).or_default().entry(owner(id)).or_default();
        }
    }
    ensure!(
        degrees.values().all(|&n| n == 2),
        "Open or branching sheet boundary"
    );
    for &[i, j] in seams {
        let mut a = graph[&i];
        let mut b = graph[&j];
        if a[0] == a[1] && b[0] == b[1] && a != b {
            continue;
        }
        a.sort_unstable();
        b.sort_unstable();
        ensure!(a == b, "Mismatched seam endpoints");
        for v in a {
            let fan = fans.get_mut(&v).context("Missing sheet junction")?;
            fan.entry(owner(i)).or_default().push(owner(j));
            fan.entry(owner(j)).or_default().push(owner(i));
        }
    }
    for mut fan in fans.into_values() {
        if let Some((_, mut stack)) = fan.pop_first() {
            while let Some(id) = stack.pop() {
                if let Some(edges) = fan.remove(&id) {
                    stack.extend(edges);
                }
            }
        }
        ensure!(
            fan.is_empty(),
            "Sheets touch at a vertex without an incident seam"
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn walls_close_around_two_openings_then_form_a_box() -> Result<()> {
        let mut graph = Graph::new();
        let mut edges = Vec::new();
        for k in 0..4 {
            let next = (k + 1) % 4;
            for (i, ends) in [[k, next], [next, next + 4], [next + 4, k + 4], [k + 4, k]]
                .into_iter()
                .enumerate()
            {
                edges.push((k as usize + 1, i as i32 + 1));
                graph.insert(edges.len() as i32, ends);
            }
        }
        let mut groups = vec![[2, 8], [6, 12], [10, 16], [14, 4]];
        let side = describe(4, &edges, &graph, groups.iter().map(|p| p.as_slice()))?;
        assert_eq!(side["free_edge_count"], 16);
        assert_eq!(side["seam_count"], 4);
        assert_eq!(side["remaining_edges"], 8);
        assert_eq!(side["opening_count"], 2);
        assert_eq!(
            side["seams"][0],
            json!([{"base":1,"edge":2},{"base":2,"edge":4}])
        );
        for i in 0..4 {
            for offset in 0..2 {
                let edge = i * 4 + 1 + 2 * offset;
                edges.push((5 + offset as usize, i + 1));
                graph.insert(edges.len() as i32, graph[&edge]);
                groups.push([edge, edges.len() as i32]);
            }
        }
        let closed = describe(6, &edges, &graph, groups.iter().map(|p| p.as_slice()))?;
        assert_eq!(closed["seam_count"], 12);
        assert_eq!(closed["free_edge_count"], 24);
        assert_eq!(closed["remaining_edges"], 0);
        assert_eq!(closed["unpaired"], json!([]));
        assert_eq!(closed["opening_count"], 0);
        Ok(())
    }

    #[test]
    fn full_circles_with_and_without_native_vertices() -> Result<()> {
        let graph = (1..=6).map(|i: i32| (i, [-i, -i])).collect::<Graph>();
        // The first work surface is the last base. Report in base order.
        let edges = [(3, 2), (3, 1), (2, 1), (2, 2), (1, 1), (1, 2)];
        let ring = describe(3, &edges, &graph, [&[1, 3][..], &[2, 5]])?;
        assert_eq!(
            ring["seams"],
            json!([
            [{"base":1,"edge":1},{"base":3,"edge":1}],
            [{"base":2,"edge":1},{"base":3,"edge":2}]])
        );
        assert_eq!(ring["opening_count"], 2);
        assert_eq!(ring["remaining_edges"], 2);
        assert_eq!(
            ring["unpaired"],
            json!([{"base":1,"edge":2},{"base":2,"edge":2}])
        );
        let split = Graph::from([(1, [0, 0]), (2, [1, 1]), (3, [0, 0])]);
        let tube = describe(2, &[(1, 1), (1, 2), (2, 1)], &split, [&[1, 3][..]])?;
        assert_eq!(tube["opening_count"], 1);
        Ok(())
    }

    #[test]
    fn connected_elsewhere_does_not_allow_a_pinched_junction() {
        let graph = Graph::from([
            (1, [0, 1]),
            (2, [1, 0]),
            (3, [0, 1]),
            (4, [1, 0]),
            (5, [0, 2]),
            (6, [2, 0]),
            (7, [0, 2]),
            (8, [2, 0]),
            (9, [-9, -9]),
            (10, [-10, -10]),
        ]);
        let edges = [
            (1, 1),
            (1, 2),
            (2, 1),
            (2, 2),
            (3, 1),
            (3, 2),
            (4, 1),
            (4, 2),
            (2, 3),
            (3, 3),
        ];
        let groups = [[1, 3], [2, 4], [5, 7], [6, 8], [9, 10]];
        let error = describe(4, &edges, &graph, groups.iter().map(|p| p.as_slice())).unwrap_err();
        assert!(error.to_string().contains("without an incident seam"));
    }

    #[test]
    fn reject_branching_or_incomplete_joint_boundaries() {
        let graph = Graph::from([(1, [0, 1]), (2, [0, 1]), (3, [0, 1])]);
        assert!(describe(3, &[(1, 1), (2, 1), (3, 1)], &graph, [&[1, 2, 3][..]]).is_err());
        assert!(describe(2, &[(1, 1), (2, 1), (2, 2)], &graph, [&[1, 2][..]]).is_err());
        let mismatch = Graph::from([(1, [0, 1]), (2, [0, 1]), (3, [0, 2]), (4, [0, 2])]);
        assert!(
            describe(
                2,
                &[(1, 1), (1, 2), (2, 1), (2, 2)],
                &mismatch,
                [&[1, 3][..], &[2, 4]]
            )
            .is_err()
        );
    }
}

#[cfg(test)]
mod segmented_tests {
    use super::*;

    // Same oriented panels as fixture78.py. Feed them in reverse base order
    // so the report cannot accidentally depend on the work surface order.
    type Quad = [[i32; 3]; 4];
    const BOTTOM: Quad = [[0, 0, 0], [0, 12, 0], [10, 12, 0], [10, 0, 0]];
    const TOP: Quad = [[0, 0, 10], [10, 0, 10], [10, 12, 10], [0, 12, 10]];

    fn wall(side: usize, low: i32, high: i32) -> Quad {
        let [x, y, _] = TOP[side];
        let [u, v, _] = TOP[(side + 1) % 4];
        [[x, y, low], [u, v, low], [u, v, high], [x, y, high]]
    }

    struct Panels {
        bases: usize,
        addresses: Vec<Address>,
        lines: BTreeMap<i32, [P3; 2]>,
        split: spans::Split,
    }
    impl Panels {
        fn new(quads: &[Quad]) -> Result<Self> {
            let mut vertices = BTreeMap::new();
            let mut addresses = Vec::new();
            let mut graph = Graph::new();
            let mut lines = BTreeMap::new();
            for (base, q) in quads.iter().enumerate().rev() {
                for edge in 0..4 {
                    let ends = [q[edge], q[(edge + 1) % 4]];
                    addresses.push((base + 1, edge as i32 + 1));
                    let id = addresses.len() as i32;
                    graph.insert(
                        id,
                        ends.map(|p| {
                            let next = vertices.len() as i32;
                            *vertices.entry(p).or_insert(next)
                        }),
                    );
                    lines.insert(id, ends.map(|p| p.map(f64::from)));
                }
            }
            let owners = addresses.iter().map(|a| a.0).collect::<Vec<_>>();
            let split = spans::split(&graph, &lines, &owners)?;
            Ok(Self {
                bases: quads.len(),
                addresses,
                lines,
                split,
            })
        }
        fn report(&self) -> Result<Value> {
            segmented(
                self.bases,
                &self.addresses,
                &self.lines,
                &self.split,
                &[],
                &BTreeMap::new(),
            )
        }
    }

    fn divided() -> [Quad; 5] {
        [
            wall(0, 0, 4),
            wall(0, 4, 10),
            wall(1, 0, 10),
            wall(2, 0, 10),
            wall(3, 0, 10),
        ]
    }

    fn counts(report: &Value, free: usize, seams: usize, remaining: usize, openings: usize) {
        assert_eq!(report["free_edge_count"], free);
        assert_eq!(report["piece_count"], 2 * seams + remaining);
        assert_eq!(report["seam_count"], seams);
        assert_eq!(report["seams"].as_array().unwrap().len(), seams);
        assert_eq!(report["remaining_edges"], remaining);
        assert_eq!(report["unpaired"].as_array().unwrap().len(), remaining);
        assert_eq!(report["opening_count"], openings);
    }

    #[test]
    fn divided_wall_numbers_each_piece_in_native_direction() -> Result<()> {
        let mut panels = divided().to_vec();
        let report = Panels::new(&panels)?.report()?;
        counts(&report, 20, 7, 8, 2);
        assert_eq!(
            report["split_edges"],
            json!([
                {"base":3,"edge":4,"points_mm":[[10.,0.,10.],[10.,0.,4.],[10.,0.,0.]]},
                {"base":5,"edge":2,"points_mm":[[0.,0.,0.],[0.,0.,4.],[0.,0.,10.]]}
            ])
        );
        assert_eq!(
            report["seams"],
            json!([
                [{"base":1,"edge":2},{"base":3,"edge":4,"piece":2}],
                [{"base":1,"edge":3},{"base":2,"edge":1}],
                [{"base":1,"edge":4},{"base":5,"edge":2,"piece":1}],
                [{"base":2,"edge":2},{"base":3,"edge":4,"piece":1}],
                [{"base":2,"edge":4},{"base":5,"edge":2,"piece":2}],
                [{"base":3,"edge":2},{"base":4,"edge":4}],
                [{"base":4,"edge":2},{"base":5,"edge":4}]
            ])
        );
        assert!(
            report["unpaired"]
                .as_array()
                .unwrap()
                .iter()
                .all(|e| e.get("piece").is_none())
        );
        panels.extend([BOTTOM, TOP]);
        let sealed = Panels::new(&panels)?.report()?;
        counts(&sealed, 28, 15, 0, 0);
        assert_eq!(sealed["split_edges"], report["split_edges"]);
        Ok(())
    }

    #[test]
    fn staggered_joint_pairs_two_partial_pieces_between_heights_four_and_seven() -> Result<()> {
        let [lower, upper, _, back, left] = divided();
        let report =
            Panels::new(&[lower, upper, wall(1, 0, 7), wall(1, 7, 10), back, left])?.report()?;
        counts(&report, 24, 10, 8, 2);
        assert_eq!(
            report["split_edges"],
            json!([
                {"base":2,"edge":2,"points_mm":[[10.,0.,4.],[10.,0.,7.],[10.,0.,10.]]},
                {"base":3,"edge":4,"points_mm":[[10.,0.,7.],[10.,0.,4.],[10.,0.,0.]]},
                {"base":5,"edge":4,"points_mm":[[10.,12.,10.],[10.,12.,7.],[10.,12.,0.]]},
                {"base":6,"edge":2,"points_mm":[[0.,0.,0.],[0.,0.,4.],[0.,0.,10.]]}
            ])
        );
        let seams = report["seams"].as_array().unwrap();
        assert!(seams.contains(&json!([
            {"base":2,"edge":2,"piece":1},{"base":3,"edge":4,"piece":1}
        ])));
        assert!(seams.contains(&json!([
            {"base":2,"edge":2,"piece":2},{"base":4,"edge":4}
        ])));
        Ok(())
    }

    #[test]
    fn window_returns_only_the_exposed_remainders_along_two_split_edges() -> Result<()> {
        let [lower, _, right, back, left] = divided();
        let report = Panels::new(&[lower, right, back, left, BOTTOM, TOP])?.report()?;
        counts(&report, 24, 11, 4, 1);
        assert_eq!(
            report["unpaired"],
            json!([
                {"base":1,"edge":3},{"base":2,"edge":4,"piece":1},
                {"base":4,"edge":2,"piece":2},{"base":6,"edge":1}
            ])
        );
        Ok(())
    }

    #[test]
    fn disconnected_or_truncated_piece_chains_are_rejected() -> Result<()> {
        let mut panels = Panels::new(&divided())?;
        panels.report()?;
        let (&tail, _) = panels.split.pieces.last_key_value().unwrap();
        panels.split.pieces.get_mut(&tail).unwrap()[0][2] += 1.;
        assert!(
            panels
                .report()
                .unwrap_err()
                .to_string()
                .contains("Disconnected split points")
        );
        panels.split.pieces.remove(&tail);
        assert!(
            panels
                .report()
                .unwrap_err()
                .to_string()
                .contains("Incomplete edge subdivision")
        );
        Ok(())
    }
}
