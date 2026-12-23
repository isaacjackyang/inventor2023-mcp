//! Project all loops in the same frame. A hole must be strictly within the
//! exterior and outside all siblings, with room for the chord approximations.
use super::*;
use crate::modeling::{cage::cross, select::unit};

fn turn(a: P3, b: P3, p: P3) -> f64 {
    (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
}
fn sides(r: &[P3]) -> impl Iterator<Item = (P3, P3)> + '_ {
    r.iter().copied().zip(r.iter().copied().cycle().skip(1))
}
pub(super) fn inside(r: &[P3], p: P3) -> bool {
    sides(r)
        .filter(|&(a, b)| (a[1] > p[1]) != (b[1] > p[1]) && (turn(a, b, p) > 0.) == (b[1] > a[1]))
        .count()
        % 2
        == 1
}
pub(super) fn segment(a: P3, b: P3, p: P3) -> f64 {
    let d = sub(b, a);
    let t = (dot(sub(p, a), d) / dot(d, d)).clamp(0., 1.);
    distance(p, std::array::from_fn(|i| a[i] + t * d[i]))
}
fn separation(r: &[P3], s: &[P3]) -> f64 {
    let mut best = f64::INFINITY;
    for (a, b) in sides(r) {
        for (c, d) in sides(s) {
            if (turn(a, b, c) > 0.) != (turn(a, b, d) > 0.)
                && (turn(c, d, a) > 0.) != (turn(c, d, b) > 0.)
            {
                return 0.;
            }
            best = best
                .min(segment(a, b, c))
                .min(segment(a, b, d))
                .min(segment(c, d, a))
                .min(segment(c, d, b));
        }
    }
    best
}
pub(super) struct Region {
    pub ids: Vec<usize>,
    pub area: f64,
}
pub(super) struct Projection {
    pub depth: Vec<usize>,
    pub parent: Vec<Option<usize>>,
    pub regions: Vec<Region>,
    pub outer: usize,
    pub normal: P3,
    pub areas: Vec<f64>,
    pub offsets: Vec<f64>,
    pub net: f64,
    pub clearance: Option<f64>,
}
#[cfg(test)]
fn project(t: &[Trace], outer: Option<usize>, margin: f64) -> Result<Projection> {
    partition(t, outer, margin, false)
}
pub(super) fn partition(
    traces: &[Trace],
    explicit: Option<usize>,
    margin: f64,
    split: bool,
) -> Result<Projection> {
    let mut axes = Vec::new();
    for t in traces {
        let (n, a, _) = geometry::boundary(&t.points)?;
        axes.push((n, a));
    }
    let largest = (0..axes.len())
        .max_by(|&a, &b| axes[a].1.total_cmp(&axes[b].1))
        .context("No loops")?;
    let outer = explicit.unwrap_or(largest);
    ensure!(outer < axes.len(), "Invalid outer_ring");
    let normal = axes[outer].0;
    let origin = traces[outer].points[0];
    let basis = if normal[0].abs() < 0.8 {
        [1., 0., 0.]
    } else {
        [0., 1., 0.]
    };
    let u = unit(cross(normal, basis))?;
    let v = cross(normal, u);
    let mut areas = vec![];
    let mut offsets = vec![];
    let mut planar = vec![];
    for (i, t) in traces.iter().enumerate() {
        let mut depth = 0_f64;
        let mut points = vec![];
        for p in &t.points {
            let d = sub(*p, origin);
            depth = depth.max(dot(d, normal).abs());
            points.push([dot(d, u), dot(d, v), 0.]);
        }
        let (_, a, _) = geometry::boundary(&points).with_context(|| {
            format!(
                "Ring {} collapses or intersects in the common projection",
                i + 1
            )
        })?;
        areas.push(a);
        offsets.push(depth);
        planar.push(points);
    }
    let mut containers = vec![Vec::new(); traces.len()];
    let mut clearance = f64::INFINITY;
    for i in 0..planar.len() {
        for j in 0..i {
            let a = &planar[i];
            let b = &planar[j];
            let lower = separation(a, b) - traces[i].error - traces[j].error;
            ensure!(
                lower > margin.max(1e-7),
                "Rings {} and {} intersect, touch or lack guaranteed clearance. Refine chord_error_mm or review min_clearance_mm",
                j + 1,
                i + 1
            );
            clearance = clearance.min(lower);
            let a_in_b = inside(b, a[0]);
            let b_in_a = inside(a, b[0]);
            ensure!(!(a_in_b && b_in_a), "Ambiguous ring containment");
            if a_in_b {
                containers[i].push(j)
            }
            if b_in_a {
                containers[j].push(i)
            }
        }
    }
    let depth = containers.iter().map(Vec::len).collect::<Vec<_>>();
    let parent = containers
        .iter()
        .map(|set| set.iter().copied().max_by_key(|&k| depth[k]))
        .collect::<Vec<_>>();
    for (i, &p) in parent.iter().enumerate() {
        if let Some(k) = p {
            ensure!(
                depth[k] + 1 == depth[i] && areas[k] > areas[i],
                "Invalid containment at ring {}",
                i + 1
            );
        }
    }
    ensure!(
        depth[outer] == 0,
        "Selected outer_ring is inside another boundary"
    );
    let mut roots = vec![outer];
    let mut others: Vec<_> = (0..traces.len())
        .filter(|&i| i != outer && depth[i] % 2 == 0)
        .collect();
    others.sort_by_key(|&i| (depth[i], i));
    roots.extend(others);
    ensure!(
        split || roots.len() == 1,
        "Disjoint rings or nested islands require partition=true"
    );
    let mut regions = vec![];
    let mut net = 0.;
    for root in roots {
        let ids = std::iter::once(root)
            .chain((0..parent.len()).filter(|&j| parent[j] == Some(root)))
            .collect::<Vec<_>>();
        ensure!(ids.len() <= 9, "Region {} exceeds eight holes", root + 1);
        let area = areas[root] - ids[1..].iter().map(|&j| areas[j]).sum::<f64>();
        ensure!(
            area.is_finite() && area > 1e-8,
            "No net projected area at ring {}",
            root + 1
        );
        net += area;
        regions.push(Region { ids, area });
    }
    Ok(Projection {
        regions,
        depth,
        parent,
        outer,
        normal,
        areas,
        offsets,
        net,
        clearance: clearance.is_finite().then_some(clearance),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn ring(pts: &[[f64; 2]], angle: f64, offset: f64) -> Trace {
        let (s, c) = angle.sin_cos();
        let points: Vec<P3> = pts
            .iter()
            .map(|&[x, y]| {
                [
                    230. + x * c - offset * s,
                    -30. + y,
                    98. + x * s + offset * c,
                ]
            })
            .collect();
        let links = sides(&points)
            .enumerate()
            .map(|(i, (a, b))| Link {
                native: None,
                ends: [a, b],
                length: distance(a, b),
                id: i + 1,
                reversed: false,
            })
            .collect();
        let mut t = Trace::sample(
            &Chain::orient(links).unwrap(),
            0.01,
            Instant::now() + Duration::from_secs(2),
        )
        .unwrap();
        t.points.pop();
        t
    }
    fn rect(x: f64, y: f64, w: f64, h: f64, a: f64, z: f64) -> Trace {
        ring(&[[x, y], [x + w, y], [x + w, y + h], [x, y + h]], a, z)
    }
    #[test]
    fn alternating_depths_and_disjoint_roots() {
        for n in 1usize..=15 {
            for k in 0..=n {
                let angle = 0.27 * (k + n) as f64;
                let mut loops = vec![];
                let mut expected = 200.;
                for j in 0..n {
                    let d = j as f64;
                    let w = 100. - 2. * d;
                    loops.push(rect(d, d, w, w, angle, 0.));
                    expected += if j % 2 == 0 { w * w } else { -w * w };
                }
                loops.push(rect(-40., 5., 10., 20., angle, 0.));
                loops.rotate_left(k);
                for t in loops.iter_mut().step_by(2) {
                    t.points.reverse()
                }
                let p = partition(&loops, None, 0.1, true).unwrap();
                assert_eq!(p.regions.len(), n.div_ceil(2) + 1);
                assert!((p.net - expected).abs() < 1e-7);
                let idx = |id: usize| (id + n + 1 - k) % (n + 1);
                for j in 0..n {
                    assert_eq!(p.depth[idx(j)], j);
                    assert_eq!(p.parent[idx(j)], j.checked_sub(1).map(idx));
                }
                assert_eq!(p.regions[0].ids[0], idx(0));
                assert_eq!(p.regions[1].ids[0], idx(n));
                let mut ids = p
                    .regions
                    .iter()
                    .flat_map(|r| r.ids.iter().copied())
                    .collect::<Vec<_>>();
                ids.sort();
                assert_eq!(ids, (0..=n).collect::<Vec<_>>());
                assert!(project(&loops, None, 0.).is_err());
            }
        }
    }
    #[test]
    fn partition_keeps_geometry_guards() {
        let a = rect(0., 0., 20., 20., 0., 0.);
        let b = rect(2., 2., 4., 4., 0., 0.);
        let c = rect(4., 4., 5., 5., 0., 0.);
        assert!(partition(&[a.clone(), b.clone(), c], None, 0., true).is_err());
        assert!(partition(&[a.clone(), b], Some(1), 0., true).is_err());
        let mut rings = vec![a];
        for i in 0..9 {
            rings.push(rect(i as f64 * 2. + 0.25, 1., 1., 1., 0., 0.))
        }
        assert!(partition(&rings, None, 0., true).is_err());
    }
    #[test]
    fn rotated_exteriors_clearance_and_depth() {
        for n in 0..96 {
            let a = n as f64 * 0.17;
            let mut r = vec![
                rect(2., 3., 4., 4., a, 0.),
                rect(0., 0., 40., 30., a, 0.),
                rect(8., 3., 16., 10., a, 1.75),
            ];
            r[0].points.reverse();
            r.rotate_left(n % 3);
            let p = project(&r, None, 1.999).unwrap();
            assert_eq!(p.outer, (4 - n % 3) % 3);
            assert!((p.net - 1024.).abs() < 1e-8);
            assert!((p.clearance.unwrap() - 2.).abs() < 1e-8);
            assert!((p.offsets[(5 - n % 3) % 3] - 1.75).abs() < 1e-8);
            assert!(project(&r, None, 2.01).is_err());
            assert!(project(&r, Some((p.outer + 1) % 3), 0.).is_err());
        }
    }
    #[test]
    fn disallow_nested_touch_cross_and_margin_uncertainty() {
        let outer = rect(0., 0., 30., 30., 0., 0.);
        let inner = rect(3., 3., 10., 10., 0., 0.);
        for (x, y) in [
            (4., 4.),
            (13., 5.),
            (13., 13.),
            (25., 29.),
            (-8., -8.),
            (11., 11.),
            (0., 5.),
        ] {
            assert!(
                project(
                    &[outer.clone(), inner.clone(), rect(x, y, 2., 2., 0., 0.)],
                    None,
                    0.
                )
                .is_err()
            );
        }
        let mut other = rect(13.25, 5., 2., 2., 0., 0.);
        other.error = 0.3;
        assert!(project(&[outer, inner, other], None, 0.).is_err());
    }
    #[test]
    fn concave_notch_and_disconnected_holes() {
        let outer = ring(
            &[
                [0., 0.],
                [30., 0.],
                [30., 25.],
                [16., 25.],
                [16., 10.],
                [14., 10.],
                [14., 25.],
                [0., 25.],
            ],
            0.,
            0.,
        );
        let mut rings = vec![outer];
        // All corners are inside, but the long edges cross the notch.
        rings.push(rect(5., 12., 18., 3., 0., 0.));
        assert!(project(&rings, None, 0.).is_err());
        rings.pop();
        for i in 0..8 {
            rings.push(rect(1. + 3. * i as f64, 2., 2., 3., 0., 0.))
        }
        let p = project(&rings, None, 0.).unwrap();
        assert!((p.net - 672.).abs() < 1e-7);
        assert_eq!(p.clearance, Some(1.));
    }
}
