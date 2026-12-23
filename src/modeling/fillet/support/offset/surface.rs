//! Analytic supports and oriented B-spline carrier projections. The actual
//! trimmed face is always checked separately at the final contact.
use super::*;

#[derive(Clone, Copy)]
enum Carrier {
    Plane(P3, P3),
    Cone {
        base: P3,
        axis: P3,
        r: f64,
        slope: f64,
    },
    Sphere(P3, f64),
    Torus {
        center: P3,
        axis: P3,
        major: f64,
        minor: f64,
    },
    Evaluated,
}
#[derive(Clone, Copy)]
pub(super) struct Foot {
    pub point: P3,
    pub normal: P3,
    pub carrier: Option<(P2, f64)>,
}
impl Carrier {
    fn read(face: &Obj, kind: i32) -> Result<Self> {
        if !matches!(kind, 5890 | 5891 | 5893 | 5895 | 5896) {
            return Ok(Self::Evaluated);
        }
        let shape = face.obj("Geometry")?;
        let axis = || unit(inspect::vector(&shape.obj("AxisVector")?)?);
        let center = || xyz(&shape.obj("CenterPoint")?);
        let radius = |name| -> Result<f64> {
            let r = shape.number(name)? * 10.;
            ensure!(r > EPS && r.is_finite(), "Invalid support radius");
            Ok(r)
        };
        Ok(match kind {
            5890 => Self::Plane(xyz(&face.obj("PointOnFace")?)?, normal(face)?),
            5891 | 5893 => {
                let mut slope = 0.;
                if kind == 5893 {
                    slope = shape.number("HalfAngle")?.abs();
                    ensure!(
                        slope < std::f64::consts::FRAC_PI_2 - EPS,
                        "Invalid cone angle"
                    );
                    if !shape.flag("IsExpanding")? {
                        slope = -slope
                    }
                }
                Self::Cone {
                    base: xyz(&shape.obj("BasePoint")?)?,
                    axis: axis()?,
                    r: radius("Radius")?,
                    slope,
                }
            }
            5895 => {
                let (major, minor) = (radius("MajorRadius")?, radius("MinorRadius")?);
                if major <= minor + EPS {
                    return Ok(Self::Evaluated);
                }
                Self::Torus {
                    center: center()?,
                    axis: axis()?,
                    major,
                    minor,
                }
            }
            _ => Self::Sphere(center()?, radius("Radius")?),
        })
    }
    // An inward normal offset shrinks all circular sections of these
    // carriers to a point (or to the torus spine / cylinder axis). This
    // bound alone says nothing about earlier trim or peer contact.
    fn inward_radius(self) -> Option<f64> {
        match self {
            Self::Sphere(_, r) | Self::Torus { minor: r, .. } => Some(r),
            Self::Cone { r, slope: 0., .. } => Some(r),
            _ => None,
        }
    }

    // At a tangency of two untrimmed parallel surfaces a regular family
    // of centers may split, disappear or cease to wrap an axis. All radii
    // below solve a linear equation in ball radius before either carrier
    // degenerates. Trims can make a particular event inaccessible.
    fn critical(self, s: f64, other: Self, t: f64) -> Vec<(&'static str, f64)> {
        let mut out = vec![];
        let mut event = |name, gap: f64, speed: f64| {
            if speed.abs() > EPS {
                let r = -gap / speed;
                if r > TOL && r.is_finite() {
                    out.push((name, r));
                }
            }
        };
        match (self, other) {
            (
                Self::Sphere(o, r),
                Self::Cone {
                    base,
                    axis,
                    r: a,
                    slope: 0.,
                },
            ) => {
                let d = norm(cross(axis, sub(o, base)));
                // Project sphere onto the cylinder's normal plane. The
                // nearest/farthest azimuth lies at |d-a| or d+a.
                event("sphere_cylinder_near_external", r - d + a, s + t);
                event("sphere_cylinder_near_internal", r + d - a, s - t);
                if d > TOL {
                    event("sphere_cylinder_full_azimuth", r - d - a, s - t);
                }
            }
            (
                Self::Torus {
                    center,
                    axis,
                    major,
                    minor,
                },
                Self::Plane(p, n),
            ) => {
                // Height critical values on the offset torus are
                // +/- major * sin(axis, plane normal) +/- offset minor.
                let h = dot(n, sub(p, center));
                let span = major * norm(cross(axis, n));
                event("torus_plane_high", h - span - minor, t - s);
                event("torus_plane_low", h + span + minor, t + s);
                if span > TOL {
                    event("torus_plane_saddle_positive", h - span + minor, t + s);
                    event("torus_plane_saddle_negative", h + span - minor, t - s);
                }
                event("torus_inner_equator", minor - major, s);
            }
            _ => {}
        }
        out
    }
    fn foot(self, c: P3) -> Result<Foot> {
        let ball = |o, r| -> Result<Foot> {
            let n = unit(sub(c, o))?;
            Ok(Foot {
                carrier: None,
                point: add(o, mul(n, r)),
                normal: n,
            })
        };
        match self {
            Self::Plane(p, n) => Ok(Foot {
                carrier: None,
                point: sub(c, mul(n, dot(sub(c, p), n))),
                normal: n,
            }),
            Self::Sphere(o, r) => ball(o, r),
            Self::Torus {
                center,
                axis,
                major,
                minor,
            } => {
                let d = sub(c, center);
                let o = add(center, mul(unit(sub(d, mul(axis, dot(d, axis))))?, major));
                ball(o, minor)
            }
            Self::Cone {
                base,
                axis,
                r,
                slope,
            } => {
                let d = sub(c, base);
                let z = dot(d, axis);
                let radial = sub(d, mul(axis, z));
                let (s, t) = slope.sin_cos();
                let n = sub(mul(unit(radial)?, t), mul(axis, s));
                let offset = (norm(radial) - r) * t - z * s;
                ensure!(
                    norm(radial) - t * offset > EPS,
                    "Projection crosses the cone apex"
                );
                Ok(Foot {
                    carrier: None,
                    point: sub(c, mul(n, offset)),
                    normal: n,
                })
            }
            Self::Evaluated => bail!("No analytic carrier"),
        }
    }
}

// Solve the two stationarity equations for squared distance on the carrier.
// The native inverse can be pinned at a parameter boundary. Use derivatives
// of the actual evaluator. Gauss-Newton only needs first partials, which
// remain usable on continuations with discontinuous second derivatives.
fn refine(c: P3, seed: (P2, P3, P3), evaluate: impl Fn(P2) -> Result<[P3; 3]>) -> Result<Foot> {
    let (mut uv, initial, outward) = seed;
    let span = distance(c, initial);
    let mut last = span;
    let mut sense = None;
    for i in 0..18 {
        let [p, u, v] = evaluate(uv)?;
        let r = sub(p, c);
        let n = unit(cross(u, v))?;
        let cos = dot(n, outward);
        if i == 0 {
            ensure!(
                distance(initial, p) < TOL && cos.abs() > 1. - 1e-6,
                "Inconsistent carrier derivatives"
            );
            sense = Some(cos.signum());
        }
        let normal = mul(n, sense.context("Missing surface orientation")?);
        ensure!(
            dot(normal, outward) > 0.5
                && norm(r) <= last + 1e-9
                && distance(p, initial) <= 2. * span + TOL,
            "Carrier projection left local branch"
        );
        let a = dot(u, u);
        let b = dot(u, v);
        let d = dot(v, v);
        let det = a * d - b * b;
        ensure!(
            a > 0. && d > 0. && det > 1e-10 * a * d && det.is_finite(),
            "Singular carrier parameterization"
        );
        if norm(cross(r, normal)) < 1e-8 {
            return Ok(Foot {
                point: p,
                normal,
                carrier: Some((uv, distance(initial, p))),
            });
        }
        let (x, y) = (dot(u, r), dot(v, r));
        let delta = [(x * d - y * b) / det, (y * a - x * b) / det];
        ensure!(
            delta.iter().all(|v| v.is_finite()),
            "Invalid carrier update"
        );
        uv = [uv[0] - delta[0], uv[1] - delta[1]];
        last = norm(r);
    }
    bail!("No stationary point on local carrier")
}

pub(super) struct Side<'a> {
    spline: Option<Obj>,
    pub(super) geo: &'a Obj,
    pub(super) face: &'a Obj,
    evaluator: Obj,
    geometry: Carrier,
    orientation: f64,
}
impl<'a> Side<'a> {
    pub fn read(geo: &'a Obj, face: &'a Obj, mid: P3) -> Result<Self> {
        let kind = face.int("SurfaceType")?;
        let geometry = Carrier::read(face, kind)?;
        let mut side = Self {
            spline: None,
            geo,
            face,
            evaluator: face.obj("Evaluator")?,
            geometry,
            orientation: 1.,
        };
        if !side.evaluated() {
            let actual = side.at(mid)?;
            let expected = geometry.foot(mid)?;
            let sense = dot(actual.normal, expected.normal);
            ensure!(
                distance(expected.point, mid) < 1e-5 && sense.abs() > 1. - 1e-6,
                "Analytic carrier mismatch"
            );
            side.orientation = sense.signum();
        }
        if kind == 5897 {
            let calibrate = || -> Result<(Obj, f64)> {
                let raw = face.obj("Geometry")?.obj("Evaluator")?;
                let seed = raw.probe_surface(mul(mid, 0.1))?;
                let align = dot(unit(seed.normal)?, side.at(mid)?.normal);
                ensure!(
                    distance(mul(seed.point_cm, 10.), mid) < 1e-5 && align.abs() > 1. - 1e-6,
                    "B-spline carrier mismatch"
                );
                Ok((raw, align.signum()))
            };
            if let Ok((raw, sense)) = calibrate() {
                side.orientation = sense;
                side.spline = Some(raw);
            }
        }
        Ok(side)
    }
    pub(super) fn is_apex(&self, p: P3) -> bool {
        if let Carrier::Cone {
            base,
            axis,
            r,
            slope,
        } = self.geometry
        {
            let v = sub(p, base);
            return slope != 0.
                && norm(cross(v, axis)) < TOL
                && (r + dot(v, axis) * slope.tan()).abs() < TOL;
        }
        false
    }
    pub fn collapse_radius(&self, branch: f64) -> Option<f64> {
        self.geometry
            .inward_radius()
            .filter(|_| branch * self.orientation < 0.)
    }
    pub(super) fn critical_radii(&self, other: &Self, branch: f64) -> Vec<(&'static str, f64)> {
        let s = self.orientation * branch;
        let t = other.orientation * branch;
        let mut events = self.geometry.critical(s, other.geometry, t);
        events.extend(other.geometry.critical(t, self.geometry, s));
        let limit = [self.collapse_radius(branch), other.collapse_radius(branch)]
            .into_iter()
            .flatten()
            .fold(f64::INFINITY, f64::min);
        events.retain(|(_, r)| *r < limit - TOL);
        events.sort_by(|a, b| a.1.total_cmp(&b.1));
        events
    }
    // A rigid rotation around this axis leaves each carrier invariant.
    pub(super) fn axial(&self, origin: P3, axis: P3) -> bool {
        let on_axis = |p| norm(cross(sub(p, origin), axis)) < 1e-8;
        let parallel = |v| norm(cross(v, axis)) < 1e-10;
        match self.geometry {
            Carrier::Plane(_, n) => parallel(n),
            Carrier::Sphere(p, _) => on_axis(p),
            Carrier::Torus { center, axis, .. } => on_axis(center) && parallel(axis),
            Carrier::Cone { base, axis, .. } => on_axis(base) && parallel(axis),
            Carrier::Evaluated => false,
        }
    }
    pub(super) fn raw_spline(&self) -> Option<&Obj> {
        self.spline.as_ref()
    }
    pub fn is_spline(&self) -> bool {
        self.spline.is_some()
    }
    fn evaluated(&self) -> bool {
        matches!(self.geometry, Carrier::Evaluated)
    }
    pub(super) fn nearest(&self, c: P3) -> Result<P3> {
        let arg = self
            .geo
            .make("CreatePoint", c.map(|v| (v / 10.).into()).to_vec())?;
        xyz(&self.face.make("GetClosestPointTo", vec![arg.as_arg()])?)
    }
    fn at(&self, p: P3) -> Result<Foot> {
        let data = self.evaluator.probe_surface(mul(p, 0.1))?;
        let point = mul(data.point_cm, 10.);
        ensure!(distance(p, point) < 1e-5, "Face evaluation error");
        Ok(Foot {
            carrier: None,
            point,
            normal: unit(data.normal)?,
        })
    }
    /// In a tightly folded surface the inverse of the ball center can
    /// select a different turn. Seed at the station on the actual edge.
    pub fn edge_seed(&self, p: P3, n: P3) -> Result<Option<(P2, P3, P3)>> {
        let Some(raw) = &self.spline else {
            return Ok(None);
        };
        let data = raw.probe_surface(mul(p, 0.1))?;
        let point = mul(data.point_cm, 10.);
        ensure!(
            distance(point, p) < 1e-5
                && dot(n, mul(unit(data.normal)?, self.orientation)) > 1. - 1e-6,
            "Edge and B-spline carrier disagree"
        );
        Ok(Some((data.uv, point, n)))
    }
    pub fn project_seeded(&self, c: P3, seed: Option<(P2, P3, P3)>) -> Result<Foot> {
        match (&self.spline, seed) {
            (Some(raw), Some(seed)) => refine(c, seed, |uv| raw.surface_jet(uv)),
            (None, None) => self.project(c),
            _ => bail!("Invalid B-spline seed"),
        }
    }
    pub fn project(&self, c: P3) -> Result<Foot> {
        if let Some(raw) = &self.spline {
            let seed = raw.probe_surface(mul(c, 0.1))?;
            let point = mul(seed.point_cm, 10.);
            let normal = mul(unit(seed.normal)?, self.orientation);
            if norm(cross(sub(c, point), normal)) < 1e-7 {
                return Ok(Foot {
                    point,
                    normal,
                    carrier: Some((seed.uv, 0.)),
                });
            }
            return refine(c, (seed.uv, point, normal), |uv| raw.surface_jet(uv));
        }
        if self.evaluated() {
            return self.at(self.nearest(c)?);
        }
        let mut q = self.geometry.foot(c)?;
        q.normal = mul(q.normal, self.orientation);
        Ok(q)
    }
    pub fn on_edge(&self, p: P3) -> Result<P3> {
        let q = if self.evaluated() {
            self.at(p)?
        } else {
            self.project(p)?
        };
        ensure!(distance(q.point, p) < 1e-5, "Station off carrier");
        Ok(q.normal)
    }
    pub fn error(&self, p: P3) -> Result<f64> {
        let e = distance(p, self.nearest(p)?);
        ensure!(e.is_finite(), "Invalid trim projection");
        Ok(e)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const Z: P3 = [0., 0., 1.];
    #[test]
    fn eccentric_offset_carrier_events() {
        let cylinder = Carrier::Cone {
            base: [10., 0., 0.],
            axis: Z,
            r: 4.,
            slope: 0.,
        };
        let critical = Carrier::Sphere([0.; 3], 20.).critical(-1., cylinder, 1.);
        assert!(critical.contains(&("sphere_cylinder_full_azimuth", 3.)));
        assert!(critical.contains(&("sphere_cylinder_near_internal", 13.)));
        let plane = Carrier::Plane([17., 0., 0.], [1., 0., 0.]);
        let torus = Carrier::Torus {
            center: [0.; 3],
            axis: Z,
            major: 20.,
            minor: 5.,
        };
        assert!(
            torus
                .critical(-1., plane, 1.)
                .contains(&("torus_plane_high", 4.))
        );
        assert!(
            torus
                .critical(-1., plane, -1.)
                .contains(&("torus_plane_saddle_positive", 1.))
        );
    }
    #[test]
    fn inward_collapse_requires_constant_curvature_section() {
        let ring = Carrier::Torus {
            center: [0.; 3],
            axis: Z,
            major: 15.,
            minor: 0.1,
        };
        assert_eq!(ring.inward_radius(), Some(0.1));
        assert_eq!(Carrier::Sphere([0.; 3], 3.).inward_radius(), Some(3.));
        for slope in [0., 0.01, -0.01] {
            let carrier = Carrier::Cone {
                base: [0.; 3],
                axis: Z,
                r: 2.,
                slope,
            };
            assert_eq!(carrier.inward_radius(), (slope == 0.).then_some(2.))
        }
        assert_eq!(Carrier::Plane([0.; 3], Z).inward_radius(), None);
    }
    #[test]
    fn continue_skewed_plane_past_clamped_seed() {
        let plane = |[u, v]: P2| Ok([[u * 2. + v, 3. * v, 0.], [2., 0., 0.], [1., 3., 0.]]);
        for z in [-1., 1.] {
            let q = refine([0.1, -0.3, z], ([0., 0.], [0.; 3], mul(Z, z)), plane).unwrap();
            let (uv, shift) = q.carrier.unwrap();
            assert!(distance(q.point, [0.1, -0.3, 0.]) < 1e-10);
            assert_eq!(q.normal, mul(Z, z));
            assert!((uv[0] - 0.1).abs() < 1e-10 && (uv[1] + 0.1).abs() < 1e-10);
            assert!((shift - 0.1_f64.sqrt()).abs() < 1e-10);
        }
    }
    #[test]
    fn stationarity_on_curved_sheet() {
        let circle = |[angle, height]: P2| {
            let (s, c) = angle.sin_cos();
            Ok([[10. * c, 10. * s, height], [-10. * s, 10. * c, 0.], Z])
        };
        for angle in [-0.12_f64, 0.02, 0.15] {
            let (s, c) = angle.sin_cos();
            for radius in [9., 10.1, 11.] {
                let q = refine(
                    [radius * c, radius * s, 1.],
                    ([0., 1.], [10., 0., 1.], [1., 0., 0.]),
                    circle,
                )
                .unwrap();
                assert!(distance(q.point, [10. * c, 10. * s, 1.]) < 1e-7);
                assert!(distance(q.normal, [c, s, 0.]) < 1e-7)
            }
        }
    }
    #[test]
    fn reject_singular_and_discontinuous_carriers() {
        let seed = ([0.; 2], [0.; 3], Z);
        let target = [1., 0., 1.];
        let x = [1., 0., 0.];
        let y = [0., 1., 0.];
        assert!(refine(target, seed, |_| Ok([[0.; 3], x, x])).is_err());
        assert!(refine(target, seed, |_| Ok([x, x, y])).is_err());
        assert!(refine(target, seed, |_| Ok([[0.; 3], x, Z])).is_err());
        assert!(refine(target, seed, |[u, _]| Ok([[u * 4., 0., 0.], x, y])).is_err());
        assert!(refine(target, seed, |_| Ok([[0.; 3], x, y])).is_err());
    }
    #[test]
    fn cone_and_cylinder_projection() {
        for slope in [-0.5f64, 0., 0.3] {
            let cone = Carrier::Cone {
                base: [0.; 3],
                axis: Z,
                r: 7.,
                slope,
            };
            let p = [0., 7. + 2. * slope.tan(), 2.];
            let n = [0., slope.cos(), -slope.sin()];
            for step in [-1., 0., 2.] {
                let q = cone.foot(add(p, mul(n, step))).unwrap();
                assert!(distance(p, q.point) < 1e-10 && distance(n, q.normal) < 1e-10)
            }
            assert!(cone.foot(Z).is_err());
        }
    }
    #[test]
    fn ball_and_ring_inside_and_outside() {
        for shape in [
            Carrier::Sphere([8., 0., 0.], 2.),
            Carrier::Torus {
                center: [0.; 3],
                axis: Z,
                major: 8.,
                minor: 2.,
            },
        ] {
            for x in [-3., -1., 1., 3.] {
                let q = shape.foot([8. + x, 0., 0.]).unwrap();
                assert_eq!(q.point, [8. + x.signum() * 2., 0., 0.]);
                assert_eq!(q.normal, [x.signum(), 0., 0.])
            }
            assert!(shape.foot([8., 0., 0.]).is_err())
        }
    }
}
