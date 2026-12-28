//! Analytic supports with finite rational charts. Sphere normals are
//! well-defined at both poles even where a latitude derivative vanishes.
#[path = "radial_band.rs"]
mod band;
use super::{
    Context, Obj, P3, Result,
    bezier::Cell,
    distance, dot, ensure, inspect,
    interval::{I, V3, cross, dot as inner, len2, normal, sub},
    unit, xyz,
};

// Only allow roundoff in mm across the native cm conversion. In particular,
// do not snap across a narrow trim when testing a zero-curvature meridian.
pub(super) fn same_sample(point: P3, native: P3) -> bool {
    let scale = point.into_iter().map(f64::abs).fold(1., f64::max);
    distance(point, native) <= (256. * f64::EPSILON * scale).clamp(1e-11, 1e-9)
}

// GetNormalAtPoint can evaluate the wrong longitude on revolved spheres
// and tori. Treat the inverse as a seed only. Require a matching forward
// point, trim membership and oriented normal at the very same native UV.
pub(super) fn revolved_normal(eval: &Obj, point: P3) -> Result<P3> {
    let seed = eval.probe_surface(point.map(|x| x * 0.1))?;
    let mut uv = seed.uv;
    for _ in 0..20 {
        let [q, u, v] = eval.surface_jet(uv)?;
        let delta = std::array::from_fn(|i| point[i] - q[i]);
        if same_sample(point, q) {
            ensure!(
                eval.param_on_face(uv)?,
                "Revolved sample outside trimmed face"
            );
            return unit(eval.face_normal_at_uv(uv)?);
        }
        let (uu, uv_dot, vv) = (dot(u, u), dot(u, v), dot(v, v));
        let det = uu * vv - uv_dot * uv_dot;
        ensure!(det > 1e-12 * uu * vv, "Singular native revolved parameters");
        let (a, b) = (dot(delta, u), dot(delta, v));
        uv[0] += (vv * a - uv_dot * b) / det;
        uv[1] += (uu * b - uv_dot * a) / det;
    }
    anyhow::bail!("Revolved forward evaluation did not reach native tolerance")
}

fn plus(a: V3, b: V3) -> V3 {
    std::array::from_fn(|k| a[k] + b[k])
}
fn scale(p: V3, s: I) -> V3 {
    p.map(|x| x * s)
}
fn mm(p: P3) -> V3 {
    p.map(|x| I::out(x, x))
}
pub(super) fn range(obj: &Obj) -> Result<V3> {
    let bbox = obj.obj("Evaluator")?.obj("RangeBox")?;
    let lo = xyz(&bbox.obj("MinPoint")?)?;
    let hi = xyz(&bbox.obj("MaxPoint")?)?;
    ensure!(
        (0..3).all(|j| lo[j].is_finite() && hi[j].is_finite() && lo[j] <= hi[j]),
        "Invalid range box"
    );
    Ok(std::array::from_fn(|j| {
        let pad = 1e-4 + 1e-12 * lo[j].abs().max(hi[j].abs());
        I::out(lo[j] - pad, hi[j] + pad)
    }))
}

#[derive(Clone, Copy)]
pub(super) struct Support {
    origin: V3,
    // Zero for a sphere. Otherwise this encloses the *unit* axis.
    axis: V3,
    radius: I,
    // Present only for a regular ring torus. Radius above then denotes the tube.
    major: Option<I>,
}

impl Support {
    // |z| <= h on the entire trimmed face implies |cos(v)| >= sqrt(1-(h/r)^2).
    // For either sign, |cos(v)|/(R+r*cos(v)) >= c/(R+r*c) where c is that
    // lower bound. This also bounds the other principal magnitude 1/r.
    pub fn axial_floor(self, hull: V3, connected_sample: Option<P3>) -> Option<f64> {
        self.height_floor(inner(sub(hull, self.origin), self.axis), connected_sample)
    }
    fn height_floor(self, z: I, connected_sample: Option<P3>) -> Option<f64> {
        let major = self.major?;
        let ratio = z / self.radius;
        if !ratio.finite() || ratio.abs().hi >= 1. {
            return None;
        }
        let c = (I::ONE - ratio.sq()).sqrt();
        let a = I::exact(c.lo);
        // A single connected patch cannot switch sides of the spine
        // cylinder without crossing |z|=r. The strict test above excludes
        // those circles. On the inside, c/(R-r*c) increases in c and may
        // exceed 1/r, so retain both principal curvature magnitudes.
        let inner_branch = connected_sample.is_some_and(|p| {
            let radial = len2(self.radial(p.map(|x| I::out(x - 1e-7, x + 1e-7)))).sqrt();
            radial.finite() && radial.hi < major.lo && self.rim_upper(p).is_some()
        });
        if inner_branch {
            let k = a / (major - self.radius * a);
            let m = I::ONE / self.radius;
            let floor = k.lo.min(m.lo);
            return (k.finite() && m.finite() && floor > 0.).then_some(floor);
        }
        let lower = a / (major + self.radius * a);
        (lower.finite() && lower.lo > 0.).then_some(lower.lo)
    }

    // A regular trim edge supplies a one-sided limit on this face. Inflate
    // its native position before evaluating either curvature, preserving
    // enclosure even at the transition between the two magnitudes.
    pub fn rim_upper(self, point: P3) -> Option<f64> {
        let major = self.major?;
        let p = point.map(|x| I::out(x - 1e-7, x + 1e-7));
        let z = inner(sub(p, self.origin), self.axis);
        let rho = len2(self.radial(p)).sqrt();
        let tube = ((rho - major).sq() + z.sq()).sqrt();
        if !tube.finite() || rho.lo <= 0. || tube.lo > self.radius.hi || tube.hi < self.radius.lo {
            return None;
        }
        let parallel = (rho - major).abs() / (self.radius * rho);
        let meridian = I::ONE / self.radius;
        (parallel.finite() && meridian.finite()).then_some(parallel.hi.min(meridian.hi))
    }

    fn radial(self, point: V3) -> V3 {
        let delta = sub(point, self.origin);
        sub(delta, scale(self.axis, inner(delta, self.axis)))
    }
    pub fn outward(self, position: V3, sign: f64) -> V3 {
        let radial = self.radial(position);
        let direction = if let Some(major) = self.major {
            // A wide control hull may overlap the rotation axis even when
            // every point of the ring is regular. Retain all orientations.
            let Some(u) = normal(radial) else {
                return [I { lo: -1., hi: 1. }; 3];
            };
            sub(sub(position, self.origin), scale(u, major))
        } else {
            radial
        };
        direction.map(|r| r * I::exact(sign) / self.radius)
    }
    // Bound separation by the difference of distances to a fixed
    // reference axis (or center), a 1-Lipschitz function. For q on b,
    // the difference of the two radial vectors is affine in q. Collect
    // coefficients before evaluation so nearly coaxial axes stay tight.
    // On a sphere or cylinder the difference of radial vectors is
    // r*(n1-n2). On a regular torus the squared azimuthal chord term
    // contains rho1*rho2 >= (R-r)^2. The meridional term is exactly
    // r^2 times the corresponding normal difference. Thus for a common
    // outward orientation |p-q| >= min(r, R-r) * |n1-n2|.
    pub fn opposed_chord(self, cos: f64) -> f64 {
        let r = self.major.map_or(self.radius.lo, |major| {
            (major - self.radius).lo.min(self.radius.lo)
        });
        (I::exact(r.max(0.)) * (I::exact(2.) * (I::ONE + I::exact(cos))).sqrt())
            .lo
            .max(0.)
    }
    pub fn lower(self, b: Self, q: V3) -> f64 {
        match (self.major, b.major) {
            (Some(r), Some(s)) => {
                // Distance to a given circle is 1-Lipschitz. Changing the
                // generating circle perturbs that distance by at most its
                // Hausdorff displacement. Translate, rescale, then align
                // the axes by a minimum-angle rotation. A rotation moves
                // a unit vector by at most the chord between those axes.
                let shift = len2(sub(self.origin, b.origin)).sqrt();
                let turn = len2(sub(self.axis, b.axis))
                    .sqrt()
                    .hi
                    .min(len2(plus(self.axis, b.axis)).sqrt().hi);
                let displacement = shift + (r - s).abs() + s * I::exact(turn);
                return ((self.radius - b.radius).abs() - displacement).lo.max(0.);
            }
            // The axial formulas are not valid for ring vs sphere/cylinder.
            (Some(_), None) | (None, Some(_)) => return 0.,
            _ => {}
        }
        let delta = self.radial(b.origin);
        let t = sub(q, b.origin);
        let shift: V3 = std::array::from_fn(|i| {
            let row = std::array::from_fn(|j| b.axis[i] * b.axis[j] - self.axis[i] * self.axis[j]);
            delta[i] + inner(row, t)
        });
        ((self.radius - b.radius).abs() - len2(shift).sqrt())
            .lo
            .max(0.)
    }
    // The second parameter is local to a 90-degree meridian. The cosine
    // is monotone in each quadrant, as is c/(R + r*c). Evaluating just
    // the endpoints encloses the whole signed parallel curvature without
    // a singularity at the zero crossing. Order *after* taking magnitudes
    // because on a thick ring the parallel curvature may exceed 1/r.
    pub fn ring_curvature(self, uv: [I; 2]) -> Option<[I; 2]> {
        let major = self.major?;
        let i = ((uv[0].lo / 2.).floor() as usize) % 4;
        let c = [I::ONE, I::ZERO, -I::ONE, I::ZERO, I::ONE];
        let k = |v: f64| {
            let t = I::exact(v);
            let h = I::ONE - t;
            let (a, b) = (h.sq(), t.sq());
            let w = I::exact(2.).sqrt() * t * h;
            let cos = (a * c[i] + w * (c[i] + c[i + 1]) + b * c[i + 1]) / (a + w + b);
            cos / (major + self.radius * cos)
        };
        let parallel = k(uv[1].lo).hull(k(uv[1].hi)).abs();
        let meridian = I::ONE / self.radius;
        Some([
            I {
                lo: parallel.lo.min(meridian.lo),
                hi: parallel.hi.min(meridian.hi),
            },
            I {
                lo: parallel.lo.max(meridian.lo),
                hi: parallel.hi.max(meridian.hi),
            },
        ])
    }
    fn charts(self, extent: Option<V3>) -> Result<Vec<Cell>> {
        let unit_vec = |i: usize| std::array::from_fn(|j| if i == j { I::ONE } else { I::ZERO });
        let (x, y, z, range) = if extent.is_some() || self.major.is_some() {
            // Choose a coordinate axis furthest from parallel, then
            // construct an orthogonal basis with outward rounding.
            let seed = (0..3)
                .min_by(|&i, &j| self.axis[i].abs().hi.total_cmp(&self.axis[j].abs().hi))
                .unwrap();
            let x = normal(cross(self.axis, unit_vec(seed))).context("Invalid cylinder axis")?;
            let y = cross(self.axis, x);
            let range = extent.map(|positions| inner(sub(positions, self.origin), self.axis));
            if let Some(r) = range {
                ensure!(r.finite() && r.lo < r.hi, "Empty cylinder");
            }
            (x, y, self.axis, range)
        } else {
            (unit_vec(0), unit_vec(1), unit_vec(2), None)
        };
        let axes = [x, y, x.map(|t| -t), y.map(|t| -t), x];
        let mut charts = vec![];
        let q = I::exact(0.5).sqrt();
        for pair in axes.windows(2) {
            let longitude = [
                (pair[0], I::ONE),
                (plus(pair[0], pair[1]), q),
                (pair[1], I::ONE),
            ];
            if let Some(major) = self.major {
                ensure!(
                    major.finite()
                        && self.radius.finite()
                        && major.lo > self.radius.hi
                        && self.radius.lo > 0.,
                    "Expected a regular ring torus"
                );
                // Tensor product of two exact rational quarter-circles.
                // Keep meridians innermost, in the order used above.
                let directions = [
                    (I::ONE, I::ZERO),
                    (I::ZERO, I::ONE),
                    (-I::ONE, I::ZERO),
                    (I::ZERO, -I::ONE),
                    (I::ONE, I::ZERO),
                ];
                for d in directions.windows(2) {
                    let mut points = vec![];
                    for (v, w) in longitude {
                        for ((c, s), t) in [
                            (d[0], I::ONE),
                            ((d[0].0 + d[1].0, d[0].1 + d[1].1), q),
                            (d[1], I::ONE),
                        ] {
                            let a = scale(v, major + self.radius * c);
                            let b = scale(z, self.radius * s);
                            points.push((plus(self.origin, plus(a, b)), w * t));
                        }
                    }
                    charts.push(Cell::chart(charts.len(), 3, points)?);
                }
            } else if let Some(h) = range {
                let mut points = vec![];
                for (v, w) in longitude {
                    let origin = plus(self.origin, scale(v, self.radius));
                    for height in [h.lo, h.hi] {
                        points.push((plus(origin, scale(z, I::exact(height))), w));
                    }
                }
                charts.push(Cell::chart(charts.len(), 2, points)?);
            } else {
                for pole in [z, z.map(|t| -t)] {
                    let mut points = vec![];
                    for (v, w) in longitude {
                        for (dir, t) in [(v, I::ONE), (plus(v, pole), q), (pole, I::ONE)] {
                            points.push((plus(self.origin, scale(dir, self.radius)), t * w));
                        }
                    }
                    charts.push(Cell::chart(charts.len(), 3, points)?);
                }
            }
        }
        Ok(charts)
    }
    pub fn native(face: &Obj, kind: i32, point: P3, radius: I) -> Result<(Self, Vec<Cell>, f64)> {
        let g = face.obj("Geometry")?;
        let origin = if kind == 5891 {
            xyz(&g.obj("BasePoint")?)?
        } else {
            xyz(&g.obj("CenterPoint")?)?
        };
        let axis = if kind == 5896 {
            [I::ZERO; 3]
        } else {
            let direction = inspect::vector(&g.obj("AxisVector")?)?;
            normal(direction.map(I::exact)).context("Invalid axis of revolution")?
        };
        let extent = if kind == 5891 {
            Some(range(face)?)
        } else {
            None
        };
        let major = if kind == 5895 {
            let r = I::exact(g.number("MajorRadius")?) * I::exact(10.);
            ensure!(
                r.finite() && r.lo > radius.hi,
                "Horn and spindle tori are unsupported"
            );
            Some(r)
        } else {
            None
        };
        let support = Self {
            origin: mm(origin),
            axis,
            radius,
            major,
        };
        let dir = support.outward(mm(point), 1.).map(I::mid);
        let eval = face.obj("Evaluator")?;
        let normal = if matches!(kind, 5895 | 5896) {
            revolved_normal(&eval, point)?
        } else {
            unit(eval.face_normal_at_mm(point)?)?
        };
        let sign = dot(unit(dir)?, normal);
        ensure!(
            sign.abs() > 1. - 1e-7 && distance(dir, unit(dir)?) * radius.hi < 1e-5,
            "Analytic face normal or radius mismatch (dot {sign}, radial vector {dir:?}, native {normal:?})"
        );
        Ok((support, support.charts(extent)?, sign.signum()))
    }
}

// A long diagonal or circular edge may fill almost the entire trim
// box. Test its larger, unbounded support before retaining such a cell.
// Ignoring endpoints or angular bounds can only retain extra cells.
pub(super) enum Boundary {
    Line(V3, V3),
    Circle(V3, I),
}
impl Boundary {
    pub fn read(edge: &Obj) -> Result<Option<Self>> {
        Ok(match edge.int("GeometryType")? {
            5122 | 5123 => {
                let vertex =
                    |name: &str| -> Result<_> { Ok(mm(xyz(&edge.obj(name)?.obj("Point")?)?)) };
                let p = vertex("StartVertex")?;
                let q = vertex("StopVertex")?;
                Some(Self::Line(
                    p,
                    normal(sub(q, p)).context("Degenerate trim line")?,
                ))
            }
            5124 | 5125 => {
                let g = edge.obj("Geometry")?;
                let r = I::exact(g.number("Radius")?) * I::exact(10.);
                ensure!(r.finite() && r.lo > 0., "Invalid trim radius");
                Some(Self::Circle(mm(xyz(&g.obj("Center")?)?), r))
            }
            _ => None,
        })
    }
    pub fn misses(&self, hull: V3, pad: f64) -> bool {
        let gap = match *self {
            Self::Line(p, u) => len2(cross(sub(hull, p), u)).sqrt(),
            Self::Circle(c, r) => (len2(sub(hull, c)).sqrt() - r).abs(),
        };
        gap.finite() && gap.lo > pad
    }
}

#[cfg(test)]
mod tests {
    use super::super::search::{Best, Patch, Task};
    use super::*;

    fn support(r: f64, axis: V3) -> Support {
        Support {
            origin: mm([1., -2., 0.]),
            axis,
            radius: I::exact(r),
            major: None,
        }
    }

    #[test]
    fn a_trimmed_ring_cannot_borrow_a_nearby_edge_witness() {
        let zero = [3., 0., 1.];
        let offset = 5e-7_f64;
        let edge = [3. + offset, 0., (1. - offset * offset).sqrt()];
        // For R=3 and r=1 this trim removes the zero of parallel curvature.
        assert!(offset / edge[0] > 1e-8);
        assert!(distance(zero, edge) < 1e-6);
        assert!(!same_sample(zero, edge));
        assert!(same_sample(zero, [3. + 1e-14, 0., 1.]));
        assert!(!same_sample(zero, [f64::NAN, 0., 1.]));
    }

    #[test]
    fn axial_bounds_include_outer_and_inner_rims_without_assuming_a_branch() {
        let mut s = support(6., [I::ZERO, I::ZERO, I::ONE]);
        s.major = Some(I::exact(30.));
        let h = 3. * 3_f64.sqrt();
        let hull = [I::out(-40., 40.), I::out(-40., 40.), I::out(-h, h)];
        s.origin = [I::ZERO; 3];
        let lo = s.axial_floor(hull, None).unwrap();
        assert!(lo <= 1. / 66. && lo > 1. / 66. - 1e-12);
        let inner = s.axial_floor(hull, Some([24., 0., 0.])).unwrap();
        assert!(inner <= 1. / 54. && inner > 1. / 54. - 1e-12);
        assert_eq!(s.axial_floor(hull, Some([36., 0., 0.])), Some(lo));
        let mut tight = s;
        tight.major = Some(I::exact(7.));
        let narrow = [hull[0], hull[1], I::out(-1., 1.)];
        let floor = tight.axial_floor(narrow, Some([1., 0., 0.])).unwrap();
        assert!(floor <= 1. / 6. && floor > 1. / 6. - 1e-12);
        for rho in [27., 33.] {
            let hi = s.rim_upper([rho, 0., h]).unwrap();
            assert!(hi >= 0.5 / rho && hi < 0.5 / rho + 1e-8);
            for i in 0..=100 {
                let a = (i as f64) / 100. * std::f64::consts::FRAC_PI_3;
                for c in [a.cos(), -a.cos()] {
                    assert!((c / (30. + 6. * c)).abs() >= lo);
                }
            }
        }
        assert!(s.rim_upper([30., 0., 0.]).is_none());
        assert!(
            s.axial_floor([hull[0], hull[1], I::out(-6., 6.)], None)
                .is_none()
        );
        s.axis = normal([1., 1., 1.].map(I::exact)).unwrap();
        assert!(s.axial_floor(hull, None).is_none());
    }
    #[test]
    fn rational_octants_enclose_poles_and_have_unit_normals() {
        let a = support(20., [I::ZERO; 3]);
        let charts = a.charts(None).unwrap();
        assert_eq!(charts.len(), 8);
        for (i, c) in charts.into_iter().enumerate() {
            let chart = Patch::analytic(1, c, 1., a);
            for u in [0., 0.25, 1.] {
                for v in [0., 0.25, 1.] {
                    let p = chart.at([chart.cell.uv[0].lo + u, v]);
                    let n = p.normal.unwrap();
                    assert!(len2(n).between(1.));
                    if v == 1. {
                        assert!(n[2].between(if i % 2 == 0 { 1. } else { -1. }));
                    }
                }
            }
        }
    }
    #[test]
    fn tilted_nested_cylinders_and_spheres_keep_exact_lower_bound() {
        let axis = normal([1., 2., 3.].map(I::exact)).unwrap();
        for (z, extent) in [([I::ZERO; 3], None), (axis, Some([I::out(-25., 25.); 3]))] {
            let a = support(32., z);
            let b = support(30., z);
            let mut roots = vec![];
            for u in a.charts(extent).unwrap() {
                for v in b.charts(extent).unwrap() {
                    roots.push(Task::Wall(
                        Patch::analytic(1, u.clone(), 1., a),
                        Patch::analytic(2, v, -1., b),
                        0.98,
                    ));
                }
            }
            let out = Best::default().solve(roots, false, 1e-6, 256, |_| true);
            assert_eq!(out["converged"], true, "{out}");
            assert!(out["lower"].as_f64().unwrap() <= 2. && out["upper"].as_f64().unwrap() >= 2.);
            assert!(out["witness"]["first"]["analytic_chart_uv"].is_array());
            assert!(
                out["witness"]["first"]
                    .as_object()
                    .is_some_and(|w| !w.contains_key("uv"))
            );
        }
    }
    fn ring(r: f64, major: f64, z: V3) -> Support {
        Support {
            major: Some(I::exact(major)),
            ..support(r, z)
        }
    }

    #[test]
    fn ring_charts_bound_meridian_and_parallel_curvature() -> Result<()> {
        let axis = [I::ZERO, I::ZERO, I::ONE];
        for (big, small) in [(30., 6.), (10., 6.)] {
            let s = ring(small, big, axis);
            let charts = s.charts(None)?;
            assert_eq!(charts.len(), 16);
            for c in &charts {
                let bounds = s.ring_curvature(c.uv).unwrap();
                let chart = Patch::analytic(1, c.clone(), 1., s);
                for u in [0., 0.25, 1.] {
                    for v in [0., 0.35, 0.5, 1.] {
                        let uv = [c.uv[0].lo + u, v];
                        let sample = chart.at(uv);
                        let [x, y, z] = sample.point;
                        let rho = (x - 1.).hypot(y + 2.);
                        assert!(((rho - big).hypot(z) - small).abs() < 1e-9);
                        assert!(len2(sample.normal.unwrap()).between(1.));
                        let k = ((rho - big) / (rho * small)).abs();
                        let expect = [k.min(1. / small), k.max(1. / small)];
                        let local = s.ring_curvature(uv.map(I::exact)).unwrap();
                        for j in 0..2 {
                            assert!(bounds[j].lo <= local[j].hi && bounds[j].hi >= local[j].lo);
                            assert!((local[j].mid() - expect[j]).abs() < 1e-10);
                        }
                    }
                }
            }
            for (max, expected) in [(false, 0.), (true, (1. / small).max(1. / (big - small)))] {
                let roots = charts
                    .iter()
                    .cloned()
                    .map(|c| Task::Curvature(Patch::analytic(1, c, 1., s), max));
                let result = Best::default().solve(roots, max, 1e-7, 128, |_| true);
                assert_eq!(result["converged"], true, "{result}");
                assert!(
                    result["lower"].as_f64().unwrap() <= expected
                        && result["upper"].as_f64().unwrap() >= expected
                );
            }
        }
        assert!(ring(6., 6., axis).charts(None).is_err());
        assert!(ring(6., 4., axis).charts(None).is_err());
        Ok(())
    }

    #[test]
    fn tilted_ring_tubes_preserve_verified_gap_and_reject_unchecked_points() -> Result<()> {
        let z = normal([1., 2., 3.].map(I::exact)).unwrap();
        let a = ring(6., 24., z);
        let b = ring(4., 24., z.map(|i| -i));
        let mut roots = vec![];
        for c in a.charts(None)? {
            for d in b.charts(None)? {
                roots.push(Task::Wall(
                    Patch::analytic(1, c.clone(), 1., a),
                    Patch::analytic(2, d, -1., b),
                    0.98,
                ));
            }
        }
        let checked = Best::default().solve(roots.clone(), false, 1e-6, 256, |_| true);
        assert_eq!(checked["converged"], true, "{checked}");
        assert!(
            checked["lower"].as_f64().unwrap() <= 2. && checked["upper"].as_f64().unwrap() >= 2.
        );
        let none = Best::default().solve(roots, false, 1e-6, 16, |_| false);
        assert_eq!(none["converged"], false);
        assert!(none["upper"].is_null());
        let q = [I::out(-50., 50.); 3];
        let shifted = Support {
            origin: mm([1., -2., 0.5]),
            major: Some(I::exact(25.)),
            ..b
        };
        assert!((0.4999999..=0.5).contains(&a.lower(shifted, q)));
        assert_eq!(a.lower(support(4., z), q), 0.);
        assert_eq!(a.lower(ring(4., 24., [I::ZERO, I::ZERO, I::ONE]), q), 0.);
        Ok(())
    }
    #[test]
    fn seed_inner_quarter_wall_requires_two_trimmed_centers() -> Result<()> {
        let z = [I::ZERO, I::ZERO, I::ONE];
        let a = ring(6., 30., z);
        let b = ring(4., 30., z.map(|v| -v));
        let first = a
            .charts(None)?
            .into_iter()
            .map(|c| Patch::analytic(1, c, 1., a))
            .collect::<Vec<_>>();
        let second = b
            .charts(None)?
            .into_iter()
            .map(|c| Patch::analytic(2, c, -1., b))
            .collect::<Vec<_>>();
        let mut roots = vec![];
        for p in &first {
            for q in &second {
                roots.push(Task::Wall(p.clone(), q.clone(), 0.98));
            }
        }
        let inner = |s: super::super::search::Sample| {
            let [x, y, z] = s.point;
            x > 1. && y > -2. && (x - 1.).hypot(y + 2.) < 30. && z.abs() < 5.2
        };
        let mut seed = Best::default();
        seed.seed_ring_pair(&first, &second, 0.98, |s| s.id == 1 && inner(s));
        assert!(seed.upper.is_infinite() && seed.at.is_null());
        seed.seed_ring_pair(&first, &second, 0.98, inner);
        assert!(seed.lower.is_infinite() && (2.0..2.000001).contains(&seed.upper));
        let checked = seed.solve(roots, false, 1e-6, 16, inner);
        assert_eq!(checked["converged"], true, "{checked}");
        assert!(checked["lower"].as_f64().unwrap() <= 2.);
        Ok(())
    }
    #[test]
    fn displaced_supports_do_not_assume_coaxiality() {
        let z = [I::ZERO, I::ZERO, I::ONE];
        let a = support(32., z);
        let q = [I::out(-50., 50.); 3];
        let mut b = support(30., z);
        b.origin = mm([2., -2., 5.]);
        let d = a.lower(b, q);
        assert!((0.9999999..=1.).contains(&d));
        b.axis = normal([1., 0., 1.].map(I::exact)).unwrap();
        assert_eq!(a.lower(b, q), 0.);
    }
    #[test]
    fn circular_holes_and_slanted_boundaries_inside_an_edge_box() {
        let c = Boundary::Circle(mm([0.; 3]), I::exact(10.));
        let z = I::ZERO;
        let inner = I::out(-4., 4.);
        assert!(c.misses([inner, inner, z], 0.0002));
        assert!(!c.misses(mm([6., 8., 0.]), 0.0002));
        assert!(!c.misses(mm([0., 9.9999, 0.]), 0.0002));
        let line = Boundary::Line(mm([0.; 3]), normal([1., 1., 0.].map(I::exact)).unwrap());
        assert!(line.misses([inner, I::out(5., 6.), z], 0.0002));
        assert!(!line.misses([inner, inner, z], 0.0002));
    }
}
