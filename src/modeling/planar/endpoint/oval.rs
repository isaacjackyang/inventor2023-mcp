//! Ellipse geometry shared by trimming, finite cutters and sketch inspection.
use super::*;
use crate::modeling::freedom::{arc_length, stationary};

#[derive(Deserialize, serde::Serialize, JsonSchema, Clone, Copy, Debug)]
#[serde(deny_unknown_fields)]
pub struct Sweep {
    pub start: P2,
    pub end: P2,
    pub ccw: bool,
}
#[derive(Deserialize, serde::Serialize, JsonSchema, Clone, Copy, Debug)]
#[serde(deny_unknown_fields)]
pub struct Oval {
    pub center: P2,
    pub major_radius_mm: f64,
    pub minor_radius_mm: f64,
    /// Major axis in degrees. The full ellipse seam uses this direction modulo 180 degrees.
    #[serde(default)]
    pub rotation_deg: f64,
    /// Omit for a full ellipse. Otherwise supply both endpoints and the direction.
    pub arc: Option<Sweep>,
}
fn scale(a: P2, k: f64) -> P2 {
    [a[0] * k, a[1] * k]
}
fn length(v: P2) -> f64 {
    v[0].hypot(v[1])
}
impl Oval {
    pub(super) fn axis(self, major: bool) -> P2 {
        let (s, c) = self.rotation_deg.rem_euclid(180.).to_radians().sin_cos();
        if major { [c, s] } else { [-s, c] }
    }
    pub(super) fn radius(self, major: bool) -> f64 {
        if major {
            self.major_radius_mm
        } else {
            self.minor_radius_mm
        }
    }
    fn basis(self, major: bool) -> P2 {
        scale(self.axis(major), self.radius(major))
    }
    fn local(self, d: P2) -> P2 {
        [
            dot(d, self.axis(true)) / self.major_radius_mm,
            dot(d, self.axis(false)) / self.minor_radius_mm,
        ]
    }
    pub(super) fn point(self, t: f64) -> P2 {
        let (s, c) = t.sin_cos();
        let (u, v) = (self.basis(true), self.basis(false));
        std::array::from_fn(|i| self.center[i] + u[i] * c + v[i] * s)
    }
    pub(super) fn parameter(self, p: P2) -> f64 {
        let [x, y] = self.local(sub(p, self.center));
        y.atan2(x).rem_euclid(TAU)
    }
    fn on(self, p: P2) -> Result<()> {
        coord(p)?;
        let q = self.local(sub(p, self.center));
        let n = length(q);
        let slope = (q[0] / self.major_radius_mm).hypot(q[1] / self.minor_radius_mm);
        ensure!(
            n > 0. && (n - 1.).abs() * n <= EPS * slope,
            "Point is not on the ellipse"
        );
        Ok(())
    }
    pub(super) fn check(self) -> Result<()> {
        coord(self.center)?;
        positive(self.major_radius_mm)?;
        positive(self.minor_radius_mm)?;
        ensure!(
            self.major_radius_mm - self.minor_radius_mm > EPS,
            "Ellipse needs major radius greater than minor radius"
        );
        ensure!(
            self.rotation_deg.abs() <= 360.,
            "Ellipse rotation outside +/-360 degrees"
        );
        if let Some(a) = self.arc {
            distinct(a.start, a.end)?;
            self.on(a.start)?;
            self.on(a.end)?;
            let (_, sw) = self.span();
            ensure!(
                sw.abs() > 1e-10 && TAU - sw.abs() > 1e-10,
                "Degenerate elliptical arc"
            );
        }
        Ok(())
    }
    pub(super) fn span(self) -> (f64, f64) {
        if let Some(a) = self.arc {
            let t = self.parameter(a.start);
            let sign = if a.ccw { 1. } else { -1. };
            (
                t,
                sign * ((self.parameter(a.end) - t) * sign).rem_euclid(TAU),
            )
        } else {
            (0., TAU)
        }
    }
    pub(super) fn contains(self, p: P2) -> bool {
        let Some(a) = self.arc else { return true };
        let (t, sw) = self.span();
        dist(p, a.start) <= EPS
            || dist(p, a.end) <= EPS
            || ((self.parameter(p) - t) * sw.signum()).rem_euclid(TAU) < sw.abs()
    }
    pub(super) fn length(self) -> f64 {
        let (t, sw) = self.span();
        arc_length(self.major_radius_mm, self.minor_radius_mm, t, sw)
    }
    pub(super) fn station(self, p: P2) -> Result<f64> {
        self.on(p)?;
        let (t, sw) = self.span();
        let sign = sw.signum();
        let sweep = sign * ((self.parameter(p) - t) * sign).rem_euclid(TAU);
        Ok(arc_length(
            self.major_radius_mm,
            self.minor_radius_mm,
            t,
            sweep,
        ))
    }
    pub(super) fn tangent(self, p: P2) -> P2 {
        let (s, c) = self.parameter(p).sin_cos();
        sub(scale(self.basis(false), c), scale(self.basis(true), s))
    }
    pub(super) fn piece(mut self, start: P2, end: P2) -> Guide {
        let ccw = self.arc.is_none_or(|a| a.ccw);
        self.arc = Some(Sweep { start, end, ccw });
        Guide::Ellipse(self)
    }
    fn same_support(self, other: Self) -> bool {
        dist(self.center, other.center) < EPS
            && (self.major_radius_mm - other.major_radius_mm).abs() < EPS
            && (self.minor_radius_mm - other.minor_radius_mm).abs() < EPS
            && cross(self.axis(true), other.axis(true)).abs()
                * self.major_radius_mm.max(other.major_radius_mm)
                < EPS
    }
    pub(super) fn matches(self, wanted: Self) -> Result<()> {
        let same = match (self.arc, wanted.arc) {
            (None, None) => true,
            (Some(a), Some(b)) => {
                a.ccw == b.ccw && dist(a.start, b.start) < EPS && dist(a.end, b.end) < EPS
            }
            _ => false,
        };
        ensure!(
            same && self.same_support(wanted) && (self.length() - wanted.length()).abs() < 1e-5,
            "Ellipse axes, arc direction or endpoints changed"
        );
        Ok(())
    }
    pub(super) fn read(e: &Obj, kind: Element) -> Result<Self> {
        let axis = e.obj("MajorAxisVector")?;
        let arc = if kind == Element::EllipticalArc {
            Some(Sweep {
                start: xy(&e.obj("StartSketchPoint")?)?,
                end: xy(&e.obj("EndSketchPoint")?)?,
                ccw: e.number("SweepAngle")? > 0.,
            })
        } else {
            None
        };
        let out = Self {
            center: xy(&e.obj("CenterSketchPoint")?)?,
            major_radius_mm: e.number("MajorRadius")? * 10.,
            minor_radius_mm: e.number("MinorRadius")? * 10.,
            rotation_deg: axis
                .number("Y")?
                .atan2(axis.number("X")?)
                .to_degrees()
                .rem_euclid(180.),
            arc,
        };
        out.check()?;
        if arc.is_some() {
            ensure!(
                (out.span().1 - e.obj("Geometry")?.number("SweepAngle")?).abs() < 1e-7,
                "Native elliptical arc sweep changed"
            );
        }
        Ok(out)
    }
    fn line(self, p: P2, q: P2) -> Vec<P2> {
        // Closest point on the transformed infinite line to the unit circle.
        let delta = self.local(sub(p, self.center));
        let u = self.local(sub(q, p));
        let dir = scale(u, 1. / length(u));
        let h = cross(dir, delta);
        if h.abs() > 1. + 1e-12 {
            return vec![];
        }
        let span = (1. - h * h).max(0.).sqrt();
        let foot = scale([-dir[1], dir[0]], h);
        let at = |x: f64| self.point((foot[1] + x * dir[1]).atan2(foot[0] + x * dir[0]));
        if span <= 1e-14 {
            vec![at(0.)]
        } else {
            vec![at(-span), at(span)]
        }
    }
    fn conic(self, other: Self) -> Result<Vec<P2>> {
        // In the second ellipse's unit frame each interval between stationary
        // points of the squared radius is monotone. This handles 0..4 crossings
        // and repeated roots without an angular sampling grid.
        ensure!(!self.same_support(other), "Coincident elliptical supports");
        let delta = other.local(sub(self.center, other.center));
        let (u, v) = (
            other.local(self.basis(true)),
            other.local(self.basis(false)),
        );
        let mut ts = stationary(delta, u, v)
            .into_iter()
            .map(|[c, s]| s.atan2(c).rem_euclid(TAU))
            .collect::<Vec<_>>();
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
        let value = |t: f64| {
            let (s, c) = t.sin_cos();
            let w: P2 = std::array::from_fn(|i| delta[i] + u[i] * c + v[i] * s);
            length(w) - 1.
        };
        let tol = 32. * f64::EPSILON * (1. + length(delta) + length(u) + length(v));
        if ts.is_empty() {
            ensure!(value(0.).abs() > tol, "Coincident elliptical supports");
            return Ok(vec![]);
        }
        ensure!(
            ts.iter().any(|&t| value(t).abs() > tol),
            "Coincident or indistinguishable elliptical supports"
        );
        let mut out = vec![];
        ts.push(ts[0] + TAU);
        for pair in ts.windows(2) {
            let (mut lo, mut hi) = (pair[0], pair[1]);
            let (a, b) = (value(lo), value(hi));
            if a.abs() <= tol {
                out.push(self.point(lo));
            } else if b.abs() > tol && a.is_sign_negative() != b.is_sign_negative() {
                for _ in 0..64 {
                    let m = (lo + hi) * 0.5;
                    if m == lo || m == hi {
                        break;
                    }
                    if value(m).is_sign_negative() == a.is_sign_negative() {
                        lo = m
                    } else {
                        hi = m
                    }
                }
                out.push(self.point((lo + hi) * 0.5))
            }
        }
        for &p in &out {
            other.on(p).context("Unstable conic intersection")?
        }
        ensure!(out.len() <= 4, "Unresolved conic crossings");
        Ok(out)
    }
    pub(super) fn intersections(self, g: Guide) -> Result<Vec<P2>> {
        let other = match g {
            Guide::Line { start, end } => return Ok(self.line(start, end)),
            Guide::Ellipse(o) => o,
            _ => {
                let (center, r) = g.circle()?;
                Self {
                    center,
                    major_radius_mm: r,
                    minor_radius_mm: r,
                    rotation_deg: 0.,
                    arc: None,
                }
            }
        };
        if self.major_radius_mm * other.minor_radius_mm
            < other.major_radius_mm * self.minor_radius_mm
        {
            other.conic(self)
        } else {
            self.conic(other)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn oval(rotation_deg: f64) -> Oval {
        Oval {
            center: [11., -7.],
            major_radius_mm: 20.,
            minor_radius_mm: 10.,
            rotation_deg,
            arc: None,
        }
    }
    #[test]
    fn four_intersections_are_order_independent() -> Result<()> {
        for i in 0..73 {
            let a = oval(2.25 * i as f64);
            let b = oval(a.rotation_deg + 90.);
            let points = a.intersections(Guide::Ellipse(b))?;
            let reverse = b.intersections(Guide::Ellipse(a))?;
            assert_eq!((points.len(), reverse.len()), (4, 4));
            for p in points {
                let [x, y] = a.local(sub(p, a.center));
                assert!((x.abs() - 0.2_f64.sqrt()).abs() < 1e-9);
                assert!((y.abs() - 0.8_f64.sqrt()).abs() < 1e-9);
                assert!(reverse.iter().any(|&q| dist(p, q) < 1e-8));
            }
        }
        Ok(())
    }
    #[test]
    fn repeated_and_nearby_roots() -> Result<()> {
        let a = oval(0.);
        for (r, count) in [
            (9.99999, 0),
            (10., 2),
            (10.00001, 4),
            (19.99999, 4),
            (20., 2),
            (20.00001, 0),
        ] {
            let got = a.intersections(Guide::Circle {
                center: a.center,
                radius_mm: r,
            })?;
            assert_eq!(got.len(), count, "r={r} {got:?}");
        }
        assert!(a.intersections(Guide::Ellipse(oval(180.))).is_err());
        Ok(())
    }
    #[test]
    fn elliptical_arc_length_and_seam() -> Result<()> {
        let a = oval(-145.);
        let start = a.point(5.);
        let end = a.point(1.);
        let mut b = a;
        b.arc = Some(Sweep {
            start,
            end,
            ccw: true,
        });
        b.check()?;
        assert!(b.contains(a.point(0.)));
        assert!(!b.contains(a.point(3.)));
        let len = b.length();
        b.arc.as_mut().unwrap().ccw = false;
        assert!(b.contains(a.point(3.)));
        assert!(!b.contains(a.point(0.)));
        assert!((len + b.length() - a.length()).abs() < 1e-9);
        assert!((a.length() - 96.88448220547676).abs() < 1e-9);
        let opposite = oval(35.);
        a.matches(opposite)?;
        assert!(b.matches(a).is_err());
        Ok(())
    }
    #[test]
    fn eccentric_cutter_and_coincident_supports() -> Result<()> {
        let mut a = oval(51.);
        a.major_radius_mm = 10000.;
        a.minor_radius_mm = 1.;
        let p = a.intersections(Guide::Circle {
            center: a.center,
            radius_mm: 7.,
        })?;
        assert_eq!(p.len(), 4);
        for q in p {
            assert!((dist(q, a.center) - 7.).abs() < 1e-7);
            a.on(q)?;
        }
        for k in 0..180 {
            a.rotation_deg = k as f64;
            let b = Oval {
                rotation_deg: a.rotation_deg - 180.,
                ..a
            };
            assert!(a.intersections(Guide::Ellipse(b)).is_err());
        }
        Ok(())
    }
}
