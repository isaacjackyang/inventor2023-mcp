//! Disk caps must be disjoint. For patches with holes, prove strict containment
//! before grouping loops. Never infer containment from area, order or winding.
use super::*;

const INITIAL_STEP: f64 = PI / 8.;
const PAIR_BUDGET: usize = 4_000_000;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Relation {
    Apart,
    Contains,
    Inside,
    Uncertain,
}

impl Relation {
    fn reversed(self) -> Self {
        match self {
            Self::Contains => Self::Inside,
            Self::Inside => Self::Contains,
            other => other,
        }
    }
}

#[derive(Clone, Copy)]
struct Chord {
    a: P3,
    b: P3,
    pad: f64,
}

impl Chord {
    fn distance(self, p: P3) -> f64 {
        let v = sub(self.b, self.a);
        let t = (dot(sub(p, self.a), v) / dot(v, v)).clamp(0., 1.);
        distance(p, add(self.a, mul(v, t)))
    }

    fn meets(self, other: Self, n: P3) -> bool {
        // If no proper intersection exists, a closest pair of two planar
        // segments has an endpoint on at least one of them.
        let straddles = |s: Self, t: Self| {
            let side = cross(n, sub(s.b, s.a));
            dot(sub(t.a, s.a), side) * dot(sub(t.b, s.a), side) < 0.
        };
        let margin = self.pad + other.pad + EPS;
        (straddles(self, other) && straddles(other, self))
            || self.distance(other.a) <= margin
            || self.distance(other.b) <= margin
            || other.distance(self.a) <= margin
            || other.distance(self.b) <= margin
    }
}

struct Rim {
    origin: P3,
    normal: P3,
    disk: Option<f64>,
    chain: Vec<Chord>,
}

impl Rim {
    fn read(report: &Value, max_step: f64) -> Result<Self> {
        let normal = unit(serde_json::from_value(report["normal"].clone())?)?;
        if report["kind"] == "circle" {
            return Ok(Self {
                origin: serde_json::from_value(report["center_mm"].clone())?,
                normal,
                disk: Some(report["radius_mm"].as_f64().context("Missing radius")?),
                chain: vec![],
            });
        }
        let points: Vec<P3> = serde_json::from_value(report["points_mm"].clone())?;
        ensure!(points.len() >= 2, "Empty opening");
        let mut chain = vec![];
        for (i, &a) in points.iter().enumerate() {
            let b = points[(i + 1) % points.len()];
            if report["kind"] == "polygon" || report["segments"][i]["kind"] == "line" {
                chain.push(Chord { a, b, pad: 0. });
                continue;
            }
            let s = &report["segments"][i];
            ensure!(s["kind"] == "arc", "Unknown opening segment");
            let c = serde_json::from_value(s["center_mm"].clone())?;
            let r = s["radius_mm"].as_f64().context("Missing arc radius")?;
            let sweep = s["sweep_rad"].as_f64().context("Missing arc span")?;
            ensure!(sweep.abs() > 0. && sweep.abs() < TAU, "Invalid arc span");
            let count = (sweep.abs() / max_step).ceil();
            let step = sweep / count;
            let (u, v) = (sub(a, c), cross(normal, sub(a, c)));
            // An arc and its chord bound a circular segment within the
            // sagitta of that chord. Enlarge the bound for native join,
            // projection and endpoint errors. Overlap means separation
            // was not proven, even when the actual trims might be clear.
            let pad = 2. * r * (step / 4.).sin().powi(2) + 5. * EPS;
            let mut start = a;
            for j in 1..=count as usize {
                let t = j as f64 * step;
                let end = if j == count as usize {
                    b
                } else {
                    add(c, add(mul(u, t.cos()), mul(v, t.sin())))
                };
                chain.push(Chord {
                    a: start,
                    b: end,
                    pad,
                });
                start = end;
            }
        }
        Ok(Self {
            normal,
            origin: points[0],
            disk: None,
            chain,
        })
    }

    fn in_plane(&self, other: &Self) -> bool {
        let depth = |p| dot(self.normal, sub(p, self.origin)).abs();
        if let Some(radius) = other.disk {
            depth(other.origin) + radius * norm(cross(self.normal, other.normal)) <= EPS
        } else {
            other.chain.iter().all(|s| depth(s.a) <= 2. * EPS)
        }
    }

    // Bound the entire filled rim along an axis. A disk projects to an
    // interval and each chord has a capsule enclosing the corresponding arc.
    fn span(&self, axis: P3, origin: P3) -> (f64, f64) {
        let projected = |p| dot(axis, sub(p, origin));
        let transverse = norm(cross(axis, self.normal));
        if let Some(radius) = self.disk {
            let c = projected(self.origin);
            let h = radius * transverse;
            return (c - h, c + h);
        }
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for s in &self.chain {
            let (a, b) = (projected(s.a), projected(s.b));
            // The sagitta lies in the rim plane. Allow for native endpoint
            // and plane tolerances, but not a full sagitta along its normal.
            let pad = s.pad.min(s.pad * transverse + 5. * EPS);
            lo = lo.min(a.min(b) - pad);
            hi = hi.max(a.max(b) + pad);
        }
        (lo, hi)
    }

    fn planes_separated(&self, other: &Self) -> bool {
        let gap = |axis| {
            let (a, b) = self.span(axis, self.origin);
            let (c, d) = other.span(axis, self.origin);
            b + 2. * EPS < c || d + 2. * EPS < a
        };
        gap(self.normal)
            || gap(other.normal)
            || unit(cross(self.normal, other.normal)).is_ok_and(gap)
    }

    fn coplanar(&self, other: &Self, budget: &mut usize) -> Result<Relation> {
        use self::Relation::*;
        let n = self.normal;
        let project = |p| {
            let v = sub(p, self.origin);
            sub(v, mul(n, dot(n, v)))
        };
        if let (Some(a), Some(b)) = (self.disk, other.disk) {
            let d = norm(project(other.origin));
            return Ok(if d > a + b + EPS {
                Apart
            } else if d + b + EPS < a {
                Contains
            } else if d + a + EPS < b {
                Inside
            } else {
                Uncertain
            });
        }
        *budget = budget
            .checked_sub(self.chain.len().max(1) * other.chain.len().max(1))
            .context("Too many coplanar trim pairs")?;
        let flatten = |rim: &Self| -> Result<Vec<Chord>> {
            rim.chain
                .iter()
                .map(|s| {
                    let (a, b) = (project(s.a), project(s.b));
                    ensure!(distance(a, b) > EPS, "Collapsed projected opening");
                    Ok(Chord { a, b, pad: s.pad })
                })
                .collect()
        };
        let (a, b) = (flatten(self)?, flatten(other)?);
        // Winding is unchanged as each arc contracts to its chord when
        // the probe stays outside all the bounding capsules.
        let outside = |path: &[Chord], p: P3| {
            path.iter()
                .map(|s| {
                    let (u, v) = (sub(s.a, p), sub(s.b, p));
                    dot(n, cross(u, v)).atan2(dot(u, v))
                })
                .sum::<f64>()
                .abs()
                < PI
        };
        let disk_to_path = |path: &[Chord], c: P3, r: f64| {
            // A disk is convex, so bounding both ends also bounds the chord.
            if path
                .iter()
                .all(|s| distance(s.a, c).max(distance(s.b, c)) + s.pad + EPS < r)
            {
                Contains
            } else if path.iter().any(|s| s.distance(c) <= r + s.pad + EPS) {
                Uncertain
            } else if outside(path, c) {
                Apart
            } else {
                Inside
            }
        };
        if let Some(r) = self.disk {
            return Ok(disk_to_path(&b, project(self.origin), r));
        }
        if let Some(r) = other.disk {
            return Ok(disk_to_path(&a, project(other.origin), r).reversed());
        }
        if a.iter().any(|s| b.iter().any(|t| s.meets(*t, n))) {
            return Ok(Uncertain);
        }
        Ok(match (outside(&a, b[0].a), outside(&b, a[0].a)) {
            (true, true) => Apart,
            (false, true) => Contains,
            (true, false) => Inside,
            (false, false) => Uncertain,
        })
    }
}

fn read_rims(items: &[Opening]) -> Result<Vec<Rim>> {
    items
        .iter()
        .map(|s| Rim::read(&s.report, INITIAL_STEP))
        .collect()
}

pub(super) fn check(items: &[Opening]) -> Result<()> {
    if items.len() < 2 {
        return Ok(());
    }
    let rims = read_rims(items)?;
    let mut budget = PAIR_BUDGET;
    for (j, b) in rims.iter().enumerate() {
        for (i, a) in rims[..j].iter().enumerate() {
            ensure!(
                !a.in_plane(b) || !b.in_plane(a) || a.coplanar(b, &mut budget)? == Relation::Apart,
                "Coplanar openings {} and {} overlap, touch, nest or lack proven clearance. Use separate disk-like caps only",
                i + 1,
                j + 1
            );
        }
    }
    Ok(())
}

fn classify(
    a: &Rim,
    b: &Rim,
    first: &Value,
    second: &Value,
    budget: &mut usize,
) -> Result<Relation> {
    if norm(cross(a.normal, b.normal)) > 1e-8 || !a.in_plane(b) || !b.in_plane(a) {
        // Openings on different planes need not be nested. Do not treat a
        // possible intersection between nonparallel patches as separation.
        return Ok(if a.planes_separated(b) {
            Relation::Apart
        } else {
            Relation::Uncertain
        });
    }
    let mut relation = a.coplanar(b, budget)?;
    if first["kind"] == "arc_chain" || second["kind"] == "arc_chain" {
        // Long curves with narrow clearances can have overlapping coarse
        // capsules. Refine only the inconclusive pairs, charging every pass.
        for step in [PI / 32., PI / 128.] {
            if relation != Relation::Uncertain {
                break;
            }
            relation = Rim::read(first, step)?.coplanar(&Rim::read(second, step)?, budget)?;
        }
    }
    Ok(relation)
}

// Sort the ancestor sets from outermost to innermost. For truly nested
// regions every ancestor has exactly the preceding prefix as its ancestors.
// This also rejects cycles and nontransitive decisions near plane tolerance.
fn group(mut ancestors: Vec<Vec<usize>>) -> Result<Vec<Vec<usize>>> {
    let depth = ancestors.iter().map(Vec::len).collect::<Vec<_>>();
    for lineage in &mut ancestors {
        lineage.sort_unstable_by_key(|&i| depth[i]);
    }
    for lineage in &ancestors {
        for (k, &i) in lineage.iter().enumerate() {
            ensure!(
                ancestors[i] == lineage[..k],
                "Inconsistent planar containment at opening {}",
                i + 1
            );
        }
    }
    let mut groups = Vec::new();
    for (outer, &level) in depth.iter().enumerate() {
        if level % 2 == 0 {
            let mut rings = vec![outer];
            for (hole, lineage) in ancestors.iter().enumerate() {
                if lineage.last() == Some(&outer) {
                    rings.push(hole);
                }
            }
            groups.push(rings);
        }
    }
    Ok(groups)
}

/// Zero-based groups, sorted by the outer opening. A hole belongs only to
/// its immediate parent. An island inside that hole starts another patch.
pub(in crate::modeling::repair74) fn regions(items: &[Opening]) -> Result<Vec<Vec<usize>>> {
    ensure!((1..=32).contains(&items.len()), "Expected 1 to 32 openings");
    let rims = read_rims(items)?;
    let mut ancestors = vec![vec![]; rims.len()];
    let mut budget = PAIR_BUDGET;
    for (j, b) in rims.iter().enumerate() {
        for (i, a) in rims[..j].iter().enumerate() {
            match classify(a, b, &items[i].report, &items[j].report, &mut budget)? {
                Relation::Apart => {}
                Relation::Contains => ancestors[j].push(i),
                Relation::Inside => ancestors[i].push(j),
                Relation::Uncertain => bail!(
                    "Openings {} and {} intersect, touch or lack proven clearance",
                    i + 1,
                    j + 1
                ),
            }
        }
    }
    group(ancestors)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cap(report: Value) -> Opening {
        Opening {
            report,
            edges: vec![],
        }
    }
    fn disc(x: f64, y: f64, z: f64, r: f64) -> Opening {
        cap(circle([x, y, z], r, [0., 0., -1.], TAU * r, 500.).unwrap())
    }
    fn ring(points: &[P2], z: f64) -> Opening {
        let pts = points.iter().map(|&[x, y]| [x, y, z]).collect::<Vec<_>>();
        cap(polygon(&pts, 500.).unwrap())
    }
    fn rect(x: f64, y: f64, w: f64, h: f64, z: f64) -> Opening {
        ring(&[[x, y], [x + w, y], [x + w, y + h], [x, y + h]], z)
    }
    #[test]
    fn concentric_disks_are_only_independent_on_different_planes() {
        for x in [0., 3., 6., 6. + EPS * 0.5] {
            assert!(check(&[disc(0., 0., 0., 4.), disc(x, 0., 0., 2.)]).is_err());
        }
        assert!(check(&[disc(0., 0., 0., 4.), disc(6.01, 0., 0., 2.)]).is_ok());
        assert!(check(&[disc(0., 0., 0., 4.), disc(0., 0., 10., 4.)]).is_ok());
    }
    #[test]
    fn crossing_nesting_contact_and_concave_clearance() {
        let outer = || rect(0., 0., 8., 8., 1.);
        for inner in [
            rect(2., 2., 1., 1., 1.),
            rect(8., 8., 1., 1., 1.),
            rect(8., 2., 10., 1., 1.),
            rect(-1., 3., 10., 1., 1.),
            rect(-1., -1., 10., 10., 1.),
            disc(4., 4., 1., 1.),
            disc(4., 4., 1., 9.),
            disc(-2., 4., 1., 2.),
        ] {
            assert!(check(&[outer(), inner]).is_err());
        }
        let notch = ring(
            &[[0., 0.], [8., 0.], [8., 2.], [2., 2.], [2., 8.], [0., 8.]],
            1.,
        );
        assert!(check(&[notch, rect(3., 3., 1., 1., 1.), disc(6., 6., 1., 1.)]).is_ok());
        assert!(check(&[outer(), rect(0., 0., 8., 8., 11.)]).is_ok());
    }
    #[test]
    fn bound_real_arc_between_chord_vertices() {
        // A semicircle closed by a diameter, with the small disk centered
        // between consecutive tessellation samples on its curved side.
        let half = |z| {
            cap(json!({"kind":"arc_chain","normal":[0.,0.,1.],
            "points_mm":[[10.,0.,z],[-10.,0.,z]],
            "segments":[{"kind":"arc","center_mm":[0.,0.,z],"radius_mm":10.,"sweep_rad":PI},{"kind":"line"}]}))
        };
        let t = PI / 16.;
        assert!(check(&[half(0.), disc(10. * t.cos(), 10. * t.sin(), 0., 0.01)]).is_err());
        assert!(check(&[half(0.), rect(-1., 2., 2., 1., 0.)]).is_err());
        assert!(check(&[half(0.), disc(0., -2., 0., 1.), half(1.)]).is_ok());
        assert_eq!(regions(&[half(0.), half(0.001)]).unwrap(), [[0], [1]]);
        assert!(regions(&[half(0.), disc(10. * t.cos(), 10. * t.sin(), 0., 0.01)]).is_err());
        assert_eq!(
            regions(&[half(0.), rect(-1., 2., 2., 1., 0.), disc(0., -2., 0., 1.)]).unwrap(),
            [vec![0, 1], vec![2]]
        );
    }

    #[test]
    fn islands_use_only_their_immediate_holes_in_source_order() -> Result<()> {
        let cases = [3., 1., 5., 7., 9.].map(|r| disc(0., 0., 3., r));
        assert_eq!(regions(&cases)?, [vec![1], vec![2, 0], vec![4, 3]]);
        assert!(check(&cases).is_err());
        let ends = [
            disc(0., 0., 10., 2.),
            disc(0., 0., 0., 4.),
            disc(0., 0., 10., 5.),
            disc(0., 0., 0., 1.),
        ];
        assert_eq!(regions(&ends)?, [[1, 3], [2, 0]]);
        Ok(())
    }

    #[test]
    fn concave_parent_with_different_holes_and_a_disjoint_notch() -> Result<()> {
        let parent = ring(
            &[[0., 0.], [0., 8.], [2., 8.], [2., 2.], [8., 2.], [8., 0.]],
            -2.,
        );
        let items = [
            disc(6., 1., -2., 0.5),
            rect(0.3, 5., 1., 2., -2.),
            parent,
            disc(4., 4., -2., 1.),
            disc(6., 1., -2., 0.25),
        ];
        assert_eq!(regions(&items)?, [vec![2, 0, 1], vec![3], vec![4]]);
        Ok(())
    }

    #[test]
    fn circle_and_polygon_compare_entire_edges_in_both_directions() -> Result<()> {
        let circle = || disc(0., 0., 0., 5.);
        let inner = || rect(-1., -2., 2., 3., 0.);
        assert_eq!(regions(&[circle(), inner()])?, [[0, 1]]);
        assert_eq!(regions(&[inner(), circle()])?, [[1, 0]]);
        // All four corners lie outside the circle but two edges cross it.
        assert!(regions(&[circle(), rect(-7., -1., 14., 2., 0.)]).is_err());
        assert!(regions(&[circle(), rect(-5., -5., 10., 10., 0.)]).is_err());
        assert!(regions(&[circle(), rect(0., 0., 3., 4., 0.)]).is_err());
        assert!(regions(&[inner(), rect(-4., 0., 8., 1., 0.)]).is_err());
        Ok(())
    }

    #[test]
    fn reject_tangencies_crossings_coincidence_and_uncertain_gaps() {
        for d in [2. - EPS / 2., 2., 3., 6., 6. + EPS / 2.] {
            assert!(regions(&[disc(0., 0., 1., 4.), disc(d, 0., 1., 2.)]).is_err());
        }
        assert!(regions(&[disc(0., 0., 1., 4.), disc(0., 0., 1., 4.)]).is_err());
        let outer = || rect(0., 0., 8., 8., 0.);
        assert!(regions(&[outer(), rect(0., 2., 4., 4., 0.)]).is_err());
        assert!(regions(&[outer(), disc(2., 2., 0., 1.), disc(4., 2., 0., 1.)]).is_err());
    }

    #[test]
    fn oblique_plane_and_reversed_axis() -> Result<()> {
        let center = [27., -9., 51.];
        let (u, v) = ([0.6, 0.8, 0.], [0., 0., 1.]);
        let square = [[-5., -5.], [5., -5.], [5., 5.], [-5., 5.]]
            .map(|[x, y]| add(center, add(mul(u, x), mul(v, y))));
        let normal = cross(v, u);
        let inner = |z| cap(circle(add(center, mul(normal, z)), 1., normal, TAU, 500.).unwrap());
        let parent = || cap(polygon(&square, 500.).unwrap());
        assert_eq!(
            regions(&[inner(0.), parent(), inner(4.)])?,
            [vec![1, 0], vec![2]]
        );
        assert!(regions(&[inner(0.), inner(1.5 * EPS)]).is_err());
        Ok(())
    }

    #[test]
    fn nonparallel_patches_need_a_separating_axis() -> Result<()> {
        let vertical = |x| cap(circle([x, 0., 0.], 1., [1., 0., 0.], TAU, 500.).unwrap());
        let flat = || disc(0., 0., 0., 3.);
        assert!(regions(&[vertical(0.), flat()]).is_err());
        assert!(regions(&[vertical(3.), flat()]).is_err());
        assert_eq!(regions(&[vertical(4.), flat()])?, [[0], [1]]);
        Ok(())
    }

    #[test]
    fn arc_clearance_can_require_refinement() -> Result<()> {
        let arcs = |r: f64| {
            let half = json!({"kind":"arc","center_mm":[0.,0.,0.],"radius_mm":r,"sweep_rad":PI});
            cap(json!({"kind":"arc_chain","normal":[0.,0.,1.],
                "points_mm":[[r,0.,0.],[-r,0.,0.]],"segments":[half,half]}))
        };
        let rims = [arcs(9.99), arcs(10.)];
        let coarse = read_rims(&rims)?;
        let mut budget = PAIR_BUDGET;
        assert!(coarse[0].coplanar(&coarse[1], &mut budget)? == Relation::Uncertain);
        assert_eq!(regions(&rims)?, [[1, 0]]);
        assert_eq!(regions(&[arcs(10.), disc(0., 0., 0., 9.99)])?, [[0, 1]]);
        assert!(regions(&[arcs(10.), arcs(10.)]).is_err());
        let mut exhausted = 10;
        assert!(coarse[0].coplanar(&coarse[1], &mut exhausted).is_err());
        Ok(())
    }

    #[test]
    fn inconsistent_ancestry_must_not_assign_holes() {
        assert!(group(vec![vec![1], vec![0]]).is_err());
        assert!(group(vec![vec![], vec![], vec![0, 1]]).is_err());
        assert!(group(vec![vec![], vec![0], vec![1]]).is_err());
        assert!(group(vec![vec![], vec![0, 0]]).is_err());
    }

    #[test]
    fn every_rim_used_once_up_to_the_limit() -> Result<()> {
        assert!(regions(&[]).is_err());
        let cases = (1..=33)
            .map(|i| disc(0., 0., 0., i as f64))
            .collect::<Vec<_>>();
        assert_eq!(regions(&cases[..1])?, [[0]]);
        let nested = regions(&cases[..32])?;
        assert_eq!(
            nested,
            (0..16).map(|i| vec![2 * i + 1, 2 * i]).collect::<Vec<_>>()
        );
        assert!(regions(&cases).is_err());
        Ok(())
    }
}
