//! Full and partial circular rims shared by planes, cylinders and coaxial cones.
pub(super) mod partial;
use super::*;
use cage::{add, mul};

#[derive(Clone, Copy)]
struct Circle {
    center: P3,
    radius: f64,
    axial: P3,
    expands: bool,
    bore: bool,
    tilt: f64,
}
impl Circle {
    // Positive tilt means that moving into this face increases the radius.
    // A meridian generator is a straight line in (radius, axial height).
    fn wall_geometry(face: &Obj, center: P3, radius: f64, normal: P3) -> Result<Self> {
        let kind = face.int("SurfaceType")?;
        ensure!(
            matches!(kind, 5891 | 5893),
            "Expected a cylindrical or conical wall"
        );
        let geom = face.obj("Geometry")?;
        let z = unit(inspect::vector(&geom.obj("AxisVector")?)?)?;
        let base = xyz(&geom.obj("BasePoint")?)?;
        let base_r = geom.number("Radius")? * 10.;
        let slope = if kind == 5893 {
            let half = geom.number("HalfAngle")?;
            ensure!(
                half.abs() > EPS && half.abs() < std::f64::consts::FRAC_PI_2 - EPS,
                "Degenerate cone"
            );
            if geom.flag("IsExpanding")? {
                half
            } else {
                -half
            }
        } else {
            0.
        };
        let diff = sub(center, base);
        ensure!(
            norm(cross(z, normal)) < EPS
                && norm(cross(diff, z)) < 1e-5
                && (base_r + dot(diff, z) * slope.tan() - radius).abs() < 1e-5,
            "Circular rim does not match the wall axis or radius"
        );
        let interior = sub(xyz(&face.obj("PointOnFace")?)?, center);
        let side = dot(interior, z);
        ensure!(
            side.abs() > EPS
                && (norm(cross(interior, z)) - radius - side * slope.tan()).abs() < 1e-5,
            "Indeterminate wall side or taper"
        );
        Ok(Self {
            center,
            radius,
            axial: mul(z, side.signum()),
            tilt: slope * side.signum(),
            bore: select::radial_inward(face)?,
            expands: false,
        })
    }
    fn generator(self, radial: P3) -> P3 {
        let (s, c) = self.tilt.sin_cos();
        add(mul(radial, s), mul(self.axial, c))
    }
    fn outward(self, radial: P3) -> P3 {
        let (s, c) = self.tilt.sin_cos();
        let n = sub(mul(radial, c), mul(self.axial, s));
        if self.bore { mul(n, -1.) } else { n }
    }
    fn section(self, travel: f64) -> (P3, f64) {
        (
            add(self.center, mul(self.axial, travel * self.tilt.cos())),
            self.radius + travel * self.tilt.sin(),
        )
    }
    fn apex(self) -> Option<(f64, Stop)> {
        if self.tilt >= 0. {
            return None;
        }
        let depth = -self.radius / self.tilt.sin();
        Some((
            depth,
            Stop {
                key: None,
                index: None,
                inner: None,
                point: self.section(depth).0,
                kind: "apex",
            },
        ))
    }
    fn contact(self, b: Self, rates: P2) -> Option<(f64, P3)> {
        if dot(self.axial, b.axial) > -1. + EPS || (self.tilt + b.tilt).abs() > EPS {
            return None;
        }
        let length = dot(sub(b.center, self.center), self.axial) / self.tilt.cos();
        let (end, r) = self.section(length);
        if length <= EPS || distance(end, b.center) > 1e-5 || (r - b.radius).abs() > 1e-5 {
            return None;
        }
        let scale = length / (rates[0] + rates[1]);
        let (o, r) = self.section(scale * rates[0]);
        Some((scale, add(o, mul(self.radial(), r))))
    }

    fn radial(self) -> P3 {
        let basis = if self.axial[0].abs() < 0.8 {
            [1., 0., 0.]
        } else {
            [0., 1., 0.]
        };
        let mut v = cross(self.axial, basis);
        // Opposite axial directions must choose the same azimuth.
        if v.iter().find(|x| x.abs() > EPS).is_some_and(|x| *x < 0.) {
            v = mul(v, -1.)
        }
        mul(v, 1. / norm(v))
    }
    fn sign(self) -> f64 {
        if self.expands { 1. } else { -1. }
    }
    fn point(self, v: P3, depth: f64) -> P3 {
        add(self.center, mul(v, self.radius + self.sign() * depth))
    }
}
#[derive(Clone, Copy)]
struct Stop {
    key: Option<i32>,
    index: Option<i32>,
    inner: Option<bool>,
    point: P3,
    kind: &'static str,
}
pub(in crate::modeling::fillet) struct Rim {
    arc: Option<Box<partial::ArcData>>,
    circle: Circle,
    face: i32,
    index: Option<i32>,
    holes: Option<usize>,
    wall: bool,
    convex: bool,
    pub(super) width: f64,
    stop: Stop,
    approx: bool,
}
fn extreme(c: P3, a: P3, b: P3, nearest: bool) -> P3 {
    let ab = sub(b, a);
    let n = dot(ab, ab);
    if nearest && n > 0. {
        add(a, mul(ab, (dot(sub(c, a), ab) / n).clamp(0., 1.)))
    } else if distance(c, a) > distance(c, b) {
        a
    } else {
        b
    }
}
impl Profile {
    fn ring(&self, key: i32, c: Circle) -> Result<Rim> {
        let mut width = if c.expands { f64::INFINITY } else { c.radius };
        let mut stop = Stop {
            key: None,
            index: None,
            inner: None,
            point: c.center,
            kind: "axis",
        };
        let mut approx = false;
        for e in self.edges.iter().filter(|e| e.key != key) {
            let mut offer = |near: P3, far: P3, sag: f64, kind| -> Result<()> {
                let min = distance(c.center, near) - sag;
                let max = distance(c.center, far) + sag;
                ensure!(
                    max < c.radius - EPS || min > c.radius + EPS,
                    "Boundary touches or crosses the rim within tolerance"
                );
                let (gap, point) = if c.expands {
                    (min - c.radius, near)
                } else {
                    (c.radius - max, far)
                };
                if gap > EPS && gap < width {
                    width = gap;
                    stop = Stop {
                        key: Some(e.key),
                        index: e.index,
                        inner: Some(e.inner),
                        point,
                        kind,
                    };
                }
                Ok(())
            };
            match &e.shape {
                Shape::Circle(o, r) => {
                    let d = unit(sub(*o, c.center)).unwrap_or_else(|_| c.radial());
                    offer(sub(*o, mul(d, *r)), add(*o, mul(d, *r)), 0., "circle")?
                }
                Shape::Line([a, b]) => offer(
                    extreme(c.center, *a, *b, true),
                    extreme(c.center, *a, *b, false),
                    0.,
                    "line",
                )?,
                Shape::Strokes(points) => {
                    approx = true;
                    ensure!(points.len() >= 2, "Missing planar boundary samples");
                    for p in points.windows(2) {
                        offer(
                            extreme(c.center, p[0], p[1], true),
                            extreme(c.center, p[0], p[1], false),
                            SAG,
                            "curve_bound",
                        )?
                    }
                }
            }
        }
        ensure!(
            width.is_finite() && width > EPS,
            "No measurable radial clearance"
        );
        Ok(Rim {
            arc: None,
            circle: c,
            face: self.key,
            index: self.index,
            holes: Some(self.holes),
            wall: false,
            convex: c.bore == c.expands,
            width,
            stop,
            approx,
        })
    }
}
// At one common azimuth compare the oriented normals with the other
// support's inward tangent. These tests work on bores and shoulders too.
fn join_rims(
    index: i32,
    mut left: Rim,
    mut right: Rim,
    tangent: P3,
    normal: P3,
    radial: P3,
) -> Result<Candidate> {
    let n = right.circle.outward(radial);
    let t = right.circle.generator(radial);
    let (angle, factor) = factor(normal, n)?;
    let side = dot(tangent, n);
    ensure!(
        (dot(normal, t) - side).abs() < EPS && (dot(tangent, t) + dot(normal, n)).abs() < EPS,
        "Inconsistent wall normals and material sides"
    );
    left.convex = side < 0.;
    right.convex = left.convex;
    Ok(Candidate {
        index,
        angle,
        factor,
        strips: [Support::Round(left), Support::Round(right)],
    })
}
impl Profiles {
    pub(in crate::modeling::fillet) fn rims(
        &mut self,
        e: &Obj,
        key: i32,
        a: &Obj,
        b: &Obj,
        index: i32,
    ) -> Result<Candidate> {
        let (a, b) = if b.int("SurfaceType")? == 5890 {
            (b, a)
        } else {
            (a, b)
        };
        let g = e.obj("Geometry")?;
        let n = unit(inspect::vector(&g.obj("Normal")?)?)?;
        let center = xyz(&g.obj("Center")?)?;
        let radius = g.number("Radius")? * 10.;
        let eval = e.obj("Evaluator")?;
        let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
        ensure!(
            radius.is_finite()
                && radius > EPS
                && (eval.length_mm(lo, hi)? - std::f64::consts::TAU * radius).abs()
                    <= 1e-6 * radius.max(1.),
            "Requires an untrimmed full rim"
        );
        let mut right = Circle::wall_geometry(b, center, radius, n)?;
        let u = right.radial();
        let (left, tangent, normal) = if a.int("SurfaceType")? == 5890 {
            let profile = self.profile(a)?;
            ensure!(norm(cross(profile.normal, n)) < EPS, "Oblique planar rim");
            let edge = profile
                .edges
                .iter()
                .find(|x| x.key == key)
                .context("Rim absent from planar support")?;
            right.expands = edge.inner;
            (
                profile.ring(key, right)?,
                mul(u, right.sign()),
                profile.normal,
            )
        } else {
            let c = Circle::wall_geometry(a, center, radius, n)?;
            (self.wall(a, key, c)?, c.generator(u), c.outward(u))
        };
        let other = self.wall(b, key, right)?;
        join_rims(index, left, other, tangent, normal, u)
    }
    fn wall(&mut self, f: &Obj, key: i32, c: Circle) -> Result<Rim> {
        let edges = f.obj("Edges")?;
        let count = edges.int("Count")?;
        ensure!(
            (1..=4096).contains(&count),
            "Expected 1..4096 wall boundaries"
        );
        let face = f.int("TransientKey")?;
        let mut first = c.apex();
        let mut approx = false;
        let dir = c.axial;
        for i in 1..=count {
            ensure!(Instant::now() < self.deadline, "Support scan time limit");
            let edge = edges.item(i)?;
            let id = edge.int("TransientKey")?;
            if id == key {
                continue;
            }
            let mut offer = |point, sag, kind| {
                // Project the chord error to a slant-distance bound.
                let depth = (dot(sub(point, c.center), dir) - sag) / c.tilt.cos();
                if first.is_none_or(|(w, _)| depth < w) {
                    first = Some((
                        depth,
                        Stop {
                            key: Some(id),
                            index: self.edge_map.get(&id).copied(),
                            inner: None,
                            point,
                            kind,
                        },
                    ))
                }
            };
            match edge.int("GeometryType")? {
                5124 => {
                    let g = edge.obj("Geometry")?;
                    let o = xyz(&g.obj("Center")?)?;
                    let depth = dot(sub(o, c.center), dir) / c.tilt.cos();
                    let (expected, r) = c.section(depth);
                    ensure!(
                        distance(expected, o) < 1e-5
                            && r > EPS
                            && (g.number("Radius")? * 10. - r).abs() < 1e-5
                            && norm(cross(unit(inspect::vector(&g.obj("Normal")?)?)?, dir)) < EPS,
                        "Non-coaxial wall boundary"
                    );
                    offer(add(o, mul(c.radial(), r)), 0., "circle")
                }
                5123 => {
                    for p in vertices(&edge)? {
                        offer(p, 0., "line")
                    }
                }
                _ => {
                    approx = true;
                    let eval = edge.obj("Evaluator")?;
                    let [a, b] = eval.out_numbers::<2>("GetParamExtents")?;
                    let points = eval.strokes_mm(a, b, SAG)?;
                    ensure!(points.len() >= 2, "Missing wall boundary samples");
                    self.remaining = self
                        .remaining
                        .checked_sub(points.len())
                        .context("Support stroke budget exceeded")?;
                    for point in points {
                        offer(point, SAG, "curve_bound")
                    }
                }
            }
        }
        let (width, stop) = first.context("Missing opposite wall boundary")?;
        ensure!(
            width.is_finite() && width > EPS,
            "Wall crosses the rim or has no positive clearance"
        );
        Ok(Rim {
            arc: None,
            circle: c,
            face,
            index: self.face_map.get(&face).copied(),
            holes: None,
            wall: true,
            convex: c.bore == c.expands,
            width,
            stop,
            approx,
        })
    }
}
impl Rim {
    pub(super) fn section_axis(&self) -> (P3, f64, P3, f64, f64) {
        let c = self.circle;
        let (radial, axial) = if self.wall {
            c.tilt.sin_cos()
        } else {
            (c.sign(), 0.)
        };
        (c.center, c.radius, c.axial, radial, axial)
    }
    pub(super) fn face_id(&self) -> i32 {
        self.face
    }
    pub(super) fn is_full(&self) -> bool {
        self.arc.is_none()
    }
    pub(super) fn opposite(&self) -> Option<i32> {
        self.stop.key
    }
    pub(super) fn tangent_ring(&self, travel: f64) -> Value {
        let c = self.circle;
        let (center, r) = if self.wall {
            c.section(travel)
        } else {
            (c.center, c.radius + c.sign() * travel)
        };
        if r <= EPS || travel > self.width + EPS {
            return Value::Null;
        }
        json!({"center_mm":center,"radius_mm":r})
    }
    pub(super) fn details(&self) -> Value {
        let c = self.circle;
        let b = self.stop;
        json!({
            "partial_arc":self.arc.is_some(),"support_kind":if !self.wall{"planar_ring"}else if c.tilt==0.{"cylindrical_wall"}else{"conical_wall"},
            "signed_taper_deg":self.wall.then_some(c.tilt.to_degrees()),
            "axial_width_mm":self.wall.then_some(self.width*c.tilt.cos()),
            "wall_inward":self.wall.then_some(c.bore),
            "face":self.index,"face_key":self.face,"inner_loops":self.holes,"width_mm":self.width,
            "center_mm":c.center,"radius_mm":c.radius,"cylinder_inward":(c.tilt==0.).then_some(c.bore),"convex":self.convex,
            "axial_direction":self.wall.then_some(c.axial),
            "radial_motion":(!self.wall).then_some(if c.expands{"expand"}else{"shrink"}),
            "boundary_kind":b.kind,"boundary_key":b.key,"boundary_edge":b.index,"inner_boundary":b.inner,
            "boundary_point_mm":b.point,"curve_tolerance_mm":if self.approx{SAG}else{0.}
        })
    }
    pub(super) fn meeting(&self, other: &Rim, rates: P2, peer: i32) -> Option<Meeting> {
        if self.face != other.face || self.wall != other.wall {
            return None;
        }
        if self.arc.is_some() || other.arc.is_some() {
            return self.arc_pair(other, rates, peer);
        }
        let (a, b) = (self.circle, other.circle);
        let delta = sub(b.center, a.center);
        let sum = rates[0] + rates[1];
        let (scale, point) = if self.wall {
            a.contact(b, rates)?
        } else {
            let d = norm(delta);
            let u = unit(delta).unwrap_or_else(|_| a.radial());
            let (gap, dir) = match (a.expands, b.expands) {
                (true, true) => (d - a.radius - b.radius, u),
                (false, true) => (a.radius - d - b.radius, u),
                (true, false) => (
                    b.radius - d - a.radius,
                    if d > 1e-10 { mul(u, -1.) } else { u },
                ),
                (false, false) => return None,
            };
            let t = gap / sum;
            (t, a.point(dir, t * rates[0]))
        };
        (scale > 0.
            && scale * rates[0] <= self.width + EPS
            && scale * rates[1] <= other.width + EPS)
            .then_some(Meeting {
                scale,
                point,
                peer,
                parallel: true,
                rate: rates[1],
            })
    }
    // The swept trapezoid grows monotonically. Its nearest (or farthest)
    // point reaches the offset ring before either support hits its own stop.
    pub(super) fn with_line(&self, other: &Strip, rates: P2, peer: i32) -> Option<Meeting> {
        if self.wall || self.face != other.face {
            return None;
        }
        if self.arc.is_some() {
            return self.arc_line(other, rates, peer);
        }
        let c = self.circle;
        let w = other.wedge;
        let f = w.frame;
        let nearest = |t: f64| {
            let y = t * rates[1];
            let v = other.outline(y);

            let center = f.point(c.center);
            let [l, r] = other.span(center[1].clamp(0., y));
            if c.expands && (0.0..=y).contains(&center[1]) && (l..=r).contains(&center[0]) {
                return (true, c.center);
            }
            let mut p = v[0];
            for i in 0..v.len() {
                let q = extreme(c.center, v[i], v[(i + 1) % v.len()], c.expands);
                if c.sign() * (distance(c.center, q) - distance(c.center, p)) < 0. {
                    p = q
                }
            }
            (
                c.sign() * (distance(c.center, p) - c.radius) <= t * rates[0],
                p,
            )
        };
        let mut hi = (self.width / rates[0]).min(other.width / rates[1]);
        let mut lo = 0.;
        if !nearest(hi).0 {
            return None;
        }
        for _ in 0..60 {
            let mid = (lo + hi) / 2.;
            if nearest(mid).0 { hi = mid } else { lo = mid }
        }
        let point = nearest(hi).1;
        let radial = unit(sub(point, c.center)).ok()?;
        Some(Meeting {
            scale: hi,
            point,
            peer,
            parallel: c.sign() * dot(radial, f.v) < -1. + 1e-10,
            rate: rates[1],
        })
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn check(x: f64, y: f64) {
        assert!((x - y).abs() < 1e-7, "{x} vs {y}")
    }
    fn sample(circles: &[Circle]) -> Profile {
        Profile {
            normal: circles[0].axial,
            key: 1,
            index: Some(1),
            holes: circles.iter().filter(|c| c.expands).count(),
            edges: circles
                .iter()
                .enumerate()
                .map(|(i, c)| Boundary {
                    key: i as i32,
                    index: None,
                    inner: c.expands,
                    shape: Shape::Circle(c.center, c.radius),
                })
                .collect(),
        }
    }
    fn disk() -> Circle {
        Circle {
            center: [0.; 3],
            axial: [0., 0., 1.],
            radius: 20.,
            expands: false,
            bore: false,
            tilt: 0.,
        }
    }
    #[test]
    fn axis_collapse_and_concentric_pair() -> Result<()> {
        let a = disk();
        let disk = sample(&[a]).ring(0, a)?;
        assert_eq!(disk.stop.kind, "axis");
        check(disk.width, 20.);
        let b = Circle {
            radius: 8.,
            expands: true,
            bore: true,
            ..a
        };
        let face = sample(&[a, b]);
        let (p, q) = (face.ring(0, a)?, face.ring(1, b)?);
        check(p.width, 12.);
        let u = p.meeting(&q, [1., 2.], 2).unwrap();
        let v = q.meeting(&p, [2., 1.], 1).unwrap();
        check(u.scale, 4.);
        check(norm(u.point), 16.);
        check(distance(u.point, v.point), 0.);
        Ok(())
    }
    #[test]
    fn rotated_holes_and_eccentric_nesting() -> Result<()> {
        for i in 0..80 {
            let (s, c) = (i as f64 * 0.19).sin_cos();
            let dir = [c, 0., s];
            let a = Circle {
                axial: [-s, 0., c],
                center: [700., -69., 92.],
                ..disk()
            };
            let b = Circle {
                radius: 2.,
                center: add(a.center, mul(dir, 8.)),
                expands: true,
                bore: true,
                ..a
            };
            let d = Circle {
                radius: 3.,
                center: sub(a.center, mul(dir, 4.)),
                ..b
            };
            let f = sample(&[a, b, d]);
            let (outer, p, q) = (f.ring(0, a)?, f.ring(1, b)?, f.ring(2, d)?);
            check(outer.width, 10.);
            check(p.width, 7.);
            let hit = p.meeting(&q, [3., 4.], 2).unwrap();
            check(hit.scale, 1.);
            check(distance(hit.point, add(a.center, mul(dir, 3.))), 0.);
            let hit = p.meeting(&outer, [1., 3.], 3).unwrap();
            check(hit.scale, 2.5);
            check(distance(hit.point, add(a.center, mul(dir, 12.5))), 0.);
            assert!(p.meeting(&outer, [9., 1.], 3).is_none());
        }
        Ok(())
    }

    #[test]
    fn opposite_tapers_and_apex() -> Result<()> {
        for i in 1..89 {
            let tilt = (i as f64).to_radians();
            let (s, c) = (i as f64 * 0.21).sin_cos();
            let a = Circle {
                tilt,
                axial: unit([s, 0.5, c])?,
                center: [45., -59., 77.],
                ..disk()
            };
            let (center, radius) = a.section(12.);
            let b = Circle {
                center,
                radius,
                axial: mul(a.axial, -1.),
                tilt: -tilt,
                ..a
            };
            let (k, p) = a.contact(b, [1., 2.]).unwrap();
            let (j, q) = b.contact(a, [2., 1.]).unwrap();
            check(k, 4.);
            check(j, k);
            check(distance(p, q), 0.);
            let d = sub(p, a.center);
            check(dot(d, a.axial), 4. * tilt.cos());
            check(norm(cross(d, a.axial)), 20. + 4. * tilt.sin());
            let (length, stop) = b.apex().unwrap();
            check(length, radius / tilt.sin());
            check(
                distance(stop.point, sub(a.center, mul(a.axial, 20. / tilt.tan()))),
                0.,
            );
            assert!(a.apex().is_none());
            assert!(a.contact(Circle { tilt, ..b }, [1., 1.]).is_none());
            assert!(
                a.contact(
                    Circle {
                        radius: radius + 0.5,
                        ..b
                    },
                    [1., 1.]
                )
                .is_none()
            );
        }
        Ok(())
    }
    #[test]
    fn conical_pair_normal_orientation() -> Result<()> {
        let a = Circle {
            tilt: 30f64.to_radians(),
            ..disk()
        };
        let b = Circle {
            tilt: 15f64.to_radians(),
            axial: [0., 0., -1.],
            ..a
        };
        let wall = |c: Circle| -> Result<Rim> {
            Ok(Rim {
                wall: true,
                ..sample(&[c]).ring(0, c)?
            })
        };
        let pair = |a: Circle, b: Circle| -> Result<Candidate> {
            let u = a.radial();
            join_rims(1, wall(a)?, wall(b)?, a.generator(u), a.outward(u), u)
        };
        let result = pair(a, b)?;
        check(result.angle, 45.);
        check(result.factor, 2f64.sqrt() - 1.);
        let Support::Round(first) = &result.strips[0] else {
            unreachable!()
        };
        assert!(!first.convex);
        let bore = Circle { bore: true, ..a };
        let inverse = pair(bore, Circle { bore: true, ..b })?;
        let Support::Round(first) = &inverse.strips[0] else {
            unreachable!()
        };
        assert!(first.convex);
        check(inverse.factor, result.factor);
        assert!(pair(bore, b).is_err());
        assert!(pair(a, Circle { tilt: -a.tilt, ..b }).is_err());
        assert!(first.tangent_ring(first.width + 0.1).is_null());
        Ok(())
    }

    #[test]
    fn clipped_wall_and_shoulder() -> Result<()> {
        let a = Circle {
            bore: true,
            ..disk()
        };
        assert_eq!(a.axial, [0., 0., 1.]);
        let b = Circle {
            axial: [0., 0., -1.],
            center: [0., 0., 6.],
            ..a
        };
        let mut p = sample(&[a]).ring(0, a)?;
        p.wall = true;
        let q = Rim {
            circle: b,
            arc: None,
            ..p
        };
        let m = p.meeting(&q, [1., 2.], 2).unwrap();
        check(m.scale, 2.);
        check(m.point[2], 2.);
        p.width = 1.99;
        assert!(p.meeting(&q, [1., 2.], 2).is_none());
        Ok(())
    }
    #[test]
    fn finite_segment_and_skew_contact() -> Result<()> {
        let c = Circle {
            center: [10., 6., 0.],
            radius: 2.,
            expands: true,
            bore: true,
            ..disk()
        };
        let mut f = sample(&[c]);
        f.edges.push(Boundary {
            key: 1,
            index: None,
            inner: false,
            shape: Shape::Line([[0.; 3], [20., 0., 0.]]),
        });
        let ring = f.ring(0, c)?;
        let mut line = Strip {
            guides: Guides::default(),
            face: 1,
            index: None,
            holes: 1,
            wedge: Wedge {
                frame: Frame {
                    a: [0.; 3],
                    len: 20.,
                    u: [1., 0., 0.],
                    v: [0., 1., 0.],
                },
                slopes: [0., 0.],
            },
            event: Event {
                point: [10., 4.],
                edge: None,
                key: 0,
                inner: true,
                kind: "circle",
            },
            reflex: [false; 2],
            width: 4.,
            approx: false,
        };
        let m = ring.with_line(&line, [1., 3.], 2).unwrap();
        check(m.scale, 1.);
        assert!(m.parallel);
        check(distance(m.point, [10., 3., 0.]), 0.);
        line.wedge.frame.len = 7.;
        let m = ring.with_line(&line, [1., 1.], 2).unwrap();
        check(m.scale, 41. / 16.);
        assert!(!m.parallel);
        line.wedge.frame.len = 1.;
        assert!(ring.with_line(&line, [1., 1.], 2).is_none());
        Ok(())
    }
    #[test]
    fn conservative_curved_trim() -> Result<()> {
        let a = disk();
        let mut f = sample(&[a]);
        f.edges.push(Boundary {
            key: 1,
            index: Some(7),
            inner: true,
            shape: Shape::Strokes(vec![[0., 0., 0.], [3., 4., 0.]]),
        });
        let ring = f.ring(0, a)?;
        check(ring.width, 15. - SAG);
        assert!(ring.approx);
        f.edges[1].shape = Shape::Line([[19., 0., 0.], [21., 0., 0.]]);
        assert!(f.ring(0, a).is_err());
        Ok(())
    }
}
