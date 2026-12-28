//! A native knit may replace many co-cylindrical or coplanar faces with
//! one, and adjacent circular trims with a full circle. Compare the signed
//! boundaries on each supporting surface. For circles we retain the total
//! angular travel as well as the end events: opposite semicircles have the
//! same end points, and full turns have no endpoints at all.
use super::*;
use cage::{cross, mul};
use rim::curved::{Arc, Leg};
use select::{distance, dot, norm, sub, unit};
use std::f64::consts::TAU;

const EPS: f64 = gap::chain::JOIN;
type Q = [i64; 3];
fn q(x: f64) -> i64 {
    (x * 1e6).round() as i64
}
fn axis(n: P3) -> (Q, i32) {
    let a = n.map(|v| (v * 1e13).round() as i64);
    let b = a.map(|v| -v);
    if a > b { (a, 1) } else { (b, -1) }
}
#[derive(Clone, Copy, Eq, Ord, PartialEq, PartialOrd, serde::Serialize)]
enum Support {
    Plane(Q, i64),
    Cylinder(Q, Q, i64),
    Boundary,
}
#[derive(Clone, Copy, Eq, Ord, PartialEq, PartialOrd, serde::Serialize)]
enum Curve {
    Line(Q, Q),
    Circle(Q, Q, i64),
}
type Index = (Support, Curve);
#[derive(Default)]
pub(super) struct Proof {
    events: BTreeMap<(Index, Q), i32>,
    turns: BTreeMap<Index, f64>,
}
#[derive(Clone, Copy)]
enum Edge {
    Trim(Leg),
    Full(Arc),
}
fn same_ends([a, b]: [P3; 2], [u, v]: [P3; 2]) -> bool {
    let direct = distance(a, u).max(distance(b, v));
    let reverse = distance(a, v).max(distance(b, u));
    direct.min(reverse) <= EPS / 8.
}
impl Edge {
    fn read(edge: &Obj, forward: bool) -> Result<Self> {
        if edge.int("GeometryType")? != 5124 {
            let leg = Leg::read(edge, forward)?;
            leg.validate()?;
            // Evaluator limits and topological vertices can differ on
            // imported tolerant edges. Reserve most of JOIN for the
            // comparison across independent bodies, even on merged rims.
            let samples = edge.obj("Evaluator")?.edge_samples(2)?;
            ensure!(
                same_ends([leg.a, leg.b], [samples[0], samples[2]]),
                "Native analytic trim and vertex positions differ"
            );
            return Ok(Self::Trim(leg));
        }
        let geom = edge.obj("Geometry")?;
        let c = xyz(&geom.obj("Center")?)?;
        check::coord(c)?;
        let r = geom.number("Radius")? * 10.;
        ensure!(
            r.is_finite() && r > EPS && r <= 2e6,
            "Invalid native full circle"
        );
        let n = unit(inspect::vector(&geom.obj("Normal")?)?)?;
        let eval = edge.obj("Evaluator")?;
        let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
        ensure!(
            (eval.length_mm(lo, hi)? - TAU * r).abs() <= EPS,
            "Inconsistent full circle"
        );
        let sense = forward != edge.flag("IsParamReversed")?;
        Ok(Self::Full(Arc {
            c,
            r,
            n: if sense { n } else { mul(n, -1.) },
            sweep: TAU,
        }))
    }
    fn arc(self) -> Option<Arc> {
        match self {
            Self::Full(arc) => Some(arc),
            Self::Trim(leg) => leg.arc,
        }
    }
    fn ends(self) -> Option<[P3; 2]> {
        match self {
            Self::Full(_) => None,
            Self::Trim(leg) => Some([leg.a, leg.b]),
        }
    }
    fn direction(self) -> Result<(Curve, i32)> {
        if let Some(a) = self.arc() {
            let (n, sign) = axis(a.n);
            Ok((Curve::Circle(a.c.map(q), n, q(a.r)), sign))
        } else {
            let [a, b] = self.ends().context("Missing straight endpoints")?;
            let (n, sign) = axis(unit(sub(b, a))?);
            // Quantized stations must never cancel from one of several
            // parallel tracks into another. Bind the line's moment too.
            let moment = cross(a, n.map(|v| v as f64 * 1e-13)).map(q);
            Ok((Curve::Line(n, moment), sign))
        }
    }
}
// The signed area integral on a plane is half of ∮ (p × dp)·n.
// On a cylinder, use -r∮ z dθ. Axial lines have zero dθ, while a
// circular cross section contributes its signed sweep at a fixed height.
// Both are independent of the surface's arbitrary parameter origin.
#[derive(Clone, Copy)]
struct Surface {
    key: Support,
    n: P3,
    origin: P3,
    radius: Option<f64>,
}
impl Surface {
    fn new(n: P3, point: P3, radius: Option<f64>) -> Result<Self> {
        check::coord(point)?;
        let unit_n = unit(n)?;
        let (k, sign) = axis(unit_n);
        let n = mul(unit_n, f64::from(sign));
        let d = dot(n, point);
        let key = if let Some(r) = radius {
            ensure!(
                r.is_finite() && r > EPS && r <= 2e6,
                "Invalid cylinder radius"
            );
            Support::Cylinder(k, sub(point, mul(n, d)).map(q), q(r))
        } else {
            Support::Plane(k, q(d))
        };
        Ok(Self {
            key,
            n,
            origin: point,
            radius,
        })
    }
    fn read(face: &Obj) -> Result<Self> {
        let g = face.obj("Geometry")?;
        match face.int("SurfaceType")? {
            5890 => Self::new(
                inspect::vector(&g.obj("Normal")?)?,
                xyz(&g.obj("RootPoint")?)?,
                None,
            ),
            5891 => Self::new(
                inspect::vector(&g.obj("AxisVector")?)?,
                xyz(&g.obj("BasePoint")?)?,
                Some(g.number("Radius")? * 10.),
            ),
            _ => bail!("Circular merge needs planar faces or right circular cylinders"),
        }
    }
    fn contribution(self, e: Edge) -> Result<(f64, f64)> {
        let height = |p| dot(self.n, sub(p, self.origin));
        let radial = |p| norm(sub(sub(p, self.origin), mul(self.n, height(p))));
        if let Some(arc) = e.arc() {
            let align = dot(self.n, arc.n);
            let drift = norm(cross(self.n, arc.n)) * arc.r;
            ensure!(drift <= EPS, "Oblique circular boundary");
            let turn = arc.sweep.copysign(align);
            if let Some(r) = self.radius {
                ensure!(
                    (arc.r - r).abs() + radial(arc.c) + drift <= EPS,
                    "Circle off cylinder"
                );
                return Ok((-r * height(arc.c) * turn, turn));
            }
            ensure!(height(arc.c).abs() + drift <= EPS, "Circle off plane");
            let chord = e.ends().map_or([0.; 3], |[a, b]| sub(b, a));
            let term = dot(self.n, cross(sub(arc.c, self.origin), chord)) + arc.r * arc.r * turn;
            return Ok((term * 0.5, 0.));
        }
        let [a, b] = e.ends().context("Missing line ends")?;
        if let Some(r) = self.radius {
            ensure!(
                norm(cross(self.n, sub(a, b))) <= EPS
                    && (radial(a) - r).abs().max((radial(b) - r).abs()) <= EPS,
                "Non-axial cylinder line"
            );
            Ok((0., 0.))
        } else {
            ensure!(
                height(a).abs().max(height(b).abs()) <= EPS,
                "Line off plane"
            );
            Ok((
                0.5 * dot(self.n, cross(sub(a, self.origin), sub(b, self.origin))),
                0.,
            ))
        }
    }
}
impl Proof {
    // A free edge carries no face orientation. Normalize it to increasing
    // support direction so multiplicity, not signed cancellation, is compared.
    fn record(&mut self, surface: Support, edge: Edge, weight: Option<i32>) -> Result<()> {
        let (curve, sign) = edge.direction()?;
        let key = (surface, curve);
        let w = weight.unwrap_or(sign);
        if let Some([a, b]) = edge.ends() {
            *self.events.entry((key, a.map(q))).or_default() += w;
            *self.events.entry((key, b.map(q))).or_default() -= w;
        }
        if let Some(arc) = edge.arc() {
            *self.turns.entry(key).or_default() += f64::from(w * sign) * arc.sweep;
        }
        Ok(())
    }
    fn face(&mut self, s: Surface, edges: &[Edge], area: f64, role: i32) -> Result<()> {
        ensure!(
            !edges.is_empty() && area.is_finite() && area > 0.,
            "Missing analytic boundary"
        );
        // Recenter the area integral on the actual trim. An arbitrary
        // distant plane origin can even flip the sign for a small island.
        // Translate along the original support only, leaving its key and
        // the test for off-surface points unchanged.
        let reference = match edges[0] {
            Edge::Full(arc) => arc.c,
            Edge::Trim(leg) => leg.a,
        };
        let offset = dot(s.n, sub(reference, s.origin));
        let origin = if s.radius.is_some() {
            cage::add(s.origin, mul(s.n, offset))
        } else {
            sub(reference, mul(s.n, offset))
        };
        let s = Surface { origin, ..s };
        let mut incidence = BTreeMap::<Q, i32>::new();
        let (mut sum, mut theta) = (0., 0.);
        for &edge in edges {
            if let Some([a, b]) = edge.ends() {
                *incidence.entry(a.map(q)).or_default() += 1;
                *incidence.entry(b.map(q)).or_default() -= 1;
            }
            let (da, dt) = s.contribution(edge)?;
            sum += da;
            theta += dt;
        }
        ensure!(
            incidence.values().all(|n| *n == 0) && theta.abs() * s.radius.unwrap_or(1.) <= EPS,
            "Open directed boundary on analytic support"
        );
        ensure!(
            sum != 0. && close(sum.abs(), area) && (sum.abs() - area).abs() <= area * 1e-5,
            "Analytic face area mismatch"
        );
        let weight = if sum > 0. { role } else { -role };
        for &edge in edges {
            self.record(s.key, edge, Some(weight))?;
        }
        Ok(())
    }
    pub(super) fn read(bodies: &[Obj]) -> Result<Self> {
        let mut proof = Self::default();
        let mut remaining = 4096;
        for body in bodies {
            let list = body.obj("Faces")?;
            for i in 1..=list.int("Count")? {
                let face = list.item(i)?;
                let surface = Surface::read(&face)?;
                let mut edges = vec![];
                let rings = face.obj("EdgeLoops")?;
                for j in 1..=rings.int("Count")? {
                    let uses = rings.item(j)?.obj("EdgeUses")?;
                    let count = uses.int("Count")?;
                    ensure!(
                        (1..=remaining).contains(&count),
                        "Excessive analytic boundary"
                    );
                    remaining -= count;
                    for k in 1..=count {
                        let u = uses.item(k)?;
                        edges.push(Edge::read(&u.obj("Edge")?, !u.flag("IsOpposedToEdge")?)?);
                    }
                }
                proof.face(
                    surface,
                    &edges,
                    face.obj("Evaluator")?.number("Area")? * 100.,
                    1,
                )?;
            }
        }
        Ok(proof)
    }
    pub(super) fn digest(&self) -> Result<String> {
        let events = self
            .events
            .iter()
            .filter(|(_, n)| **n != 0)
            .collect::<Vec<_>>();
        // End events give the change in winding at every cut. The only
        // remaining freedom on a periodic support is a whole turn.
        let turns = self
            .turns
            .iter()
            .filter_map(|(k, t)| {
                let Curve::Circle(_, _, radius) = k.1 else {
                    return None;
                };
                // radius already uses the spatial grid. A fixed angular
                // grid alone could hide long displacements on large radii.
                let travel = (t * radius as f64).round() as i64;
                (travel != 0).then_some((k, travel))
            })
            .collect::<Vec<_>>();
        Ok(references::hash(&serde_json::to_vec(&(events, turns))?))
    }
    pub(super) fn body_digest(body: &Obj) -> Result<String> {
        Self::read(std::slice::from_ref(body))?.digest()
    }
    pub(super) fn complete(
        mut self,
        openings: &[rim::Opening],
        groups: &[Vec<usize>],
    ) -> Result<String> {
        for group in groups {
            for (k, &id) in group.iter().enumerate() {
                let opening = openings.get(id).context("Unknown circular opening")?;
                let row = &opening.report;
                let normal = serde_json::from_value(row["normal"].clone())?;
                let (origin, edges) = if row["kind"] == "circle" {
                    ensure!(opening.edges.len() == 1, "Circle expected");
                    (
                        serde_json::from_value(row["center_mm"].clone())?,
                        vec![Edge::read(&opening.edges[0], true)?],
                    )
                } else {
                    let points: Vec<P3> = serde_json::from_value(row["points_mm"].clone())?;
                    ensure!(
                        points.len() == opening.edges.len() && points.len() >= 2,
                        "Wrong patch vertex count"
                    );
                    let mut edges = vec![];
                    for (i, edge) in opening.edges.iter().enumerate() {
                        let start = xyz(&edge.obj("StartVertex")?.obj("Point")?)?;
                        let leg = Leg::read(edge, distance(start, points[i]) <= EPS)?;
                        leg.validate()?;
                        ensure!(
                            distance(leg.a, points[i]) <= EPS
                                && distance(leg.b, points[(i + 1) % points.len()]) <= EPS,
                            "Broken reviewed arc path"
                        );
                        edges.push(Edge::Trim(leg));
                    }
                    (points[0], edges)
                };
                self.face(
                    Surface::new(normal, origin, None)?,
                    &edges,
                    row["area_mm2"].as_f64().context("Missing rim area")?,
                    if k == 0 { 1 } else { -1 },
                )?;
            }
        }
        self.digest()
    }
    pub(super) fn free(&mut self, edge: &Obj) -> Result<()> {
        self.record(Support::Boundary, Edge::read(edge, true)?, None)
    }
    pub(super) fn line(&mut self, [a, b]: [P3; 2]) -> Result<()> {
        check::coord(a)?;
        check::coord(b)?;
        ensure!(distance(a, b) > EPS, "Invalid line fragment");
        self.record(
            Support::Boundary,
            Edge::Trim(Leg {
                a,
                b,
                mid: mul(cage::add(a, b), 0.5),
                arc: None,
            }),
            None,
        )
    }
    pub(super) fn fragment(&mut self, source: &Obj, [a, mid, b]: [P3; 3]) -> Result<()> {
        let g = source.obj("Geometry")?;
        let c = xyz(&g.obj("Center")?)?;
        let r = g.number("Radius")? * 10.;
        let axis = unit(inspect::vector(&g.obj("Normal")?)?)?;
        let n = if dot(cross(axis, sub(mid, c)), sub(b, a)) < 0. {
            mul(axis, -1.)
        } else {
            axis
        };
        let (u, v) = (sub(a, c), sub(b, c));
        let sweep = dot(n, cross(u, v)).atan2(dot(u, v)).rem_euclid(TAU);
        let leg = Leg {
            a,
            b,
            mid,
            arc: Some(Arc { c, r, n, sweep }),
        };
        leg.validate()?;
        self.record(Support::Boundary, Edge::Trim(leg), None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    fn line(a: P3, b: P3) -> Edge {
        Edge::Trim(Leg {
            a,
            b,
            mid: mul(cage::add(a, b), 0.5),
            arc: None,
        })
    }
    fn point(r: f64, z: f64, t: f64) -> P3 {
        [r * t.cos(), r * t.sin(), z]
    }
    fn circle(r: f64, z: f64) -> Edge {
        Edge::Full(Arc {
            c: [0., 0., z],
            r,
            n: [0., 0., 1.],
            sweep: TAU,
        })
    }
    fn arc(r: f64, z: f64, t: f64, turn: f64) -> Edge {
        let pt = |k| point(r, z, t + turn * k);
        let leg = Leg {
            a: pt(0.),
            b: pt(1.),
            mid: pt(0.5),
            arc: Some(Arc {
                c: [0., 0., z],
                r,
                n: [0., 0., turn.signum()],
                sweep: turn.abs(),
            }),
        };
        leg.validate().unwrap();
        Edge::Trim(leg)
    }
    fn reverse(e: Edge) -> Edge {
        let flip = |a: Arc| Arc {
            n: mul(a.n, -1.),
            ..a
        };
        match e {
            Edge::Trim(s) => Edge::Trim(Leg {
                a: s.b,
                b: s.a,
                arc: s.arc.map(flip),
                ..s
            }),
            Edge::Full(a) => Edge::Full(flip(a)),
        }
    }
    fn plane(z: f64) -> Surface {
        Surface::new([0., 0., -1.], [0., 0., z], None).unwrap()
    }
    fn cylinder() -> Surface {
        Surface::new([0., 0., 1.], [0., 0., 3.], Some(6.)).unwrap()
    }
    fn band(p: &mut Proof, t: f64, span: f64, low: f64, high: f64) -> Result<()> {
        let a = arc(6., low, t, span);
        let b = arc(6., high, t, span);
        let [i, j] = a.ends().unwrap();
        let [k, l] = b.ends().unwrap();
        p.face(
            cylinder(),
            &[a, line(j, l), reverse(b), line(k, i)],
            6. * (high - low) * span.abs(),
            1,
        )
    }
    #[test]
    fn offset_joints_and_reversed_wall_equal_an_untrimmed_cylinder() -> Result<()> {
        let mut expected = Proof::default();
        expected.face(
            cylinder(),
            &[circle(6., 0.), reverse(circle(6., 10.))],
            120. * PI,
            1,
        )?;
        let mut parts = Proof::default();
        for (low, high, start) in [(0., 4., 0.), (4., 10., 0.5 * PI)] {
            band(&mut parts, start, PI, low, high)?;
            band(&mut parts, start, -PI, low, high)?;
        }
        assert_eq!(expected.digest()?, parts.digest()?);
        let mut major = Proof::default();
        band(&mut major, 0., TAU / 3., 0., 10.)?;
        band(&mut major, 0., -TAU * 2. / 3., 0., 10.)?;
        assert_eq!(expected.digest()?, major.digest()?);
        let mut repeated = Proof::default();
        for _ in 0..2 {
            band(&mut repeated, 0., PI, 0., 10.)?;
        }
        assert_ne!(expected.digest()?, repeated.digest()?);
        Ok(())
    }
    #[test]
    fn two_half_disks_and_an_annular_hole_keep_signed_winding() -> Result<()> {
        let mut target = Proof::default();
        let mut disk = Proof::default();
        target.face(
            plane(0.),
            &[circle(6., 0.), reverse(circle(3., 0.))],
            27. * PI,
            1,
        )?;
        for sign in [-1., 1.] {
            let a = arc(6., 0., 0., sign * PI);
            let [p, q] = a.ends().unwrap();
            disk.face(plane(0.), &[a, line(q, p)], 18. * PI, 1)?;
        }
        assert_ne!(target.digest()?, disk.digest()?);
        disk.face(plane(0.), &[circle(3., 0.)], 9. * PI, -1)?;
        assert_eq!(target.digest()?, disk.digest()?);
        let mut wrong = Proof::default();
        wrong.face(plane(0.), &[circle(6., 0.)], 36. * PI, 1)?;
        wrong.face(plane(0.), &[circle(3., 0.)], 9. * PI, 1)?;
        assert_ne!(disk.digest()?, wrong.digest()?);
        Ok(())
    }
    #[test]
    fn free_edges_ignore_subdivision_but_preserve_extent_turns_and_multiplicity() -> Result<()> {
        let boundary = |edges: &[Edge]| -> Result<String> {
            let mut p = Proof::default();
            for &e in edges {
                p.record(Support::Boundary, e, None)?;
            }
            p.digest()
        };
        let x = arc(6., 10., 0., PI);
        let y = arc(6., 10., 0., -PI);
        let full = circle(6., 10.);
        assert_eq!(boundary(&[full])?, boundary(&[x, y])?);
        assert_eq!(boundary(&[x])?, boundary(&[reverse(x)])?);
        for wrong in [
            vec![],
            vec![x, x],
            vec![full, reverse(full)],
            vec![circle(6., 10. + 2. * EPS)],
            vec![circle(6. + EPS, 10.)],
        ] {
            assert_ne!(boundary(&[full])?, boundary(&wrong)?);
        }
        assert_ne!(boundary(&[x])?, boundary(&[y])?);
        Ok(())
    }
    #[test]
    fn distant_tiny_disk_cannot_have_the_winding_of_a_hole() -> Result<()> {
        let (x, d) = (131388., 0.001);
        let pts = [
            [x, x, 0.],
            [x + d, x, 0.],
            [x + d, x + d, 0.],
            [x, x + d, 0.],
        ];
        let ccw = [0, 1, 2, 3].map(|i| line(pts[i], pts[(i + 1) % 4]));
        let mut filled = Proof::default();
        filled.face(plane(0.), &ccw, d * d, 1)?;
        let local = Surface::new([0., 0., 1.], pts[0], None)?;
        let mut same = Proof::default();
        same.face(local, &ccw.map(reverse), d * d, 1)?;
        let mut hole = Proof::default();
        hole.face(local, &ccw, d * d, -1)?;
        assert_eq!(filled.digest()?, same.digest()?);
        assert_ne!(filled.digest()?, hole.digest()?);
        assert!(filled.face(local, &ccw, 2. * d * d, 1).is_err());
        Ok(())
    }
    #[test]
    fn large_radii_keep_physical_endpoint_and_travel_precision() -> Result<()> {
        let r = 5000.;
        let a = point(r, 0., 0.);
        let b = point(r, 0., 1.);
        assert!(same_ends([a, b], [b, a]));
        let mut previous = None;
        for t in [1. - 1.8e-9, 1. + 1.8e-9] {
            let Edge::Trim(mut leg) = arc(r, 0., 0., t) else {
                unreachable!()
            };
            assert!(!same_ends([a, b], [leg.a, leg.b]));
            leg.b = b;
            let mut proof = Proof::default();
            proof.record(Support::Boundary, Edge::Trim(leg), None)?;
            let digest = proof.digest()?;
            assert_ne!(previous.as_ref(), Some(&digest));
            previous = Some(digest);
        }
        Ok(())
    }
    #[test]
    fn reject_misdirected_off_surface_and_open_boundaries() {
        let mut p = Proof::default();
        let lo = circle(6., 0.);
        let hi = circle(6., 10.);
        assert!(p.face(cylinder(), &[lo, hi], 120. * PI, 1).is_err());
        assert!(
            p.face(cylinder(), &[lo, reverse(hi)], 119. * PI, 1)
                .is_err()
        );
        assert!(
            p.face(
                cylinder(),
                &[lo, reverse(circle(6. + 2. * EPS, 10.))],
                120. * PI,
                1
            )
            .is_err()
        );
        assert!(p.face(plane(0.), &[hi], 36. * PI, 1).is_err());
        assert!(
            p.face(plane(0.), &[arc(6., 0., 0., PI)], 18. * PI, 1)
                .is_err()
        );
    }
}
