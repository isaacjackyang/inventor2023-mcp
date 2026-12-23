//! A meridian is represented in the local radial/axial plane with the
//! source edge at (0,0). Normals always point out of the solid. Positive
//! travel follows the face into its trimmed region.
use super::*;

#[derive(Clone, Copy)]
pub(super) struct Meridian {
    pub(super) normal: P3,
    pub(super) tangent: P3,
    // Outward signed curvature of the meridian, zero for straight walls.
    pub(super) curvature: f64,
}

impl Meridian {
    pub(super) fn point(self, travel: f64) -> P3 {
        let k = self.curvature;
        if k == 0. {
            return mul(self.tangent, travel);
        }
        let a = travel * k;
        add(
            mul(self.tangent, a.sin() / k),
            mul(self.normal, -2. * (a / 2.).sin().powi(2) / k),
        )
    }
    pub(super) fn travel(self, p: P3) -> f64 {
        let t = dot(self.tangent, p);
        let k = self.curvature;
        if k == 0. {
            t
        } else {
            (k * t).atan2(1. + k * dot(self.normal, p)) / k
        }
    }
    pub(super) fn forward(self, p: P3) -> f64 {
        let t = self.travel(p);
        if self.curvature != 0. && t < -EPS {
            t + TAU / self.curvature.abs()
        } else {
            t
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct Pair {
    pub(super) sides: [Meridian; 2],
    pub(super) sign: f64,
    pub(super) radius: f64,
    v: P3,
    w: P3,
}
pub(super) struct Solution {
    pub(super) center: P3,
    pub(super) contacts: [P3; 2],
    pub(super) travels: P2,
}
impl Pair {
    pub(super) fn new(sides: [Meridian; 2], radius: f64) -> Result<Self> {
        let [a, b] = sides;
        let (n, m) = (a.normal, b.normal);
        let det = cross(n, m)[2];
        ensure!(det.abs() > 1e-6, "Parallel or folded meridians");
        let side = dot(a.tangent, m);
        ensure!(
            (side - dot(b.tangent, n)).abs() < 1e-6,
            "Inconsistent oriented face loops"
        );
        let solve = |x: f64, y: f64| [(m[1] * x - n[1] * y) / det, (n[0] * y - m[0] * x) / det, 0.];
        Ok(Self {
            sides,
            sign: side.signum(),
            radius,
            v: solve(1., 1.),
            w: solve(a.curvature, b.curvature),
        })
    }
    // For a rolling center C and signed offset d, each offset support
    // satisfies n.C = d + curvature * h, 2h = d² - |C|².
    // C = v*d + w*h. Use the root continuous from zero and stop before
    // either offset folds, the two centers coalesce or the axis is hit.
    pub(super) fn solve(self, r: f64) -> Option<Solution> {
        let d = self.sign * r;
        let b = 1. + d * dot(self.v, self.w);
        let c = d * d * (dot(self.v, self.v) - 1.);
        let disc = b * b - dot(self.w, self.w) * c;
        if b <= 0. || disc <= 0. {
            return None;
        }
        let h = -c / (b + disc.sqrt());
        let center = add(mul(self.v, d), mul(self.w, h));
        if center[0] + self.radius <= EPS || !norm(center).is_finite() {
            return None;
        }
        let mut contacts = [[0.; 3]; 2];
        let mut travels = [0.; 2];
        for (i, side) in self.sides.iter().enumerate() {
            let denom = 1. + side.curvature * d;
            if denom <= 1e-10 {
                return None;
            }
            let p = mul(sub(center, mul(side.normal, d)), 1. / denom);
            let t = side.travel(p);
            if p[0] + self.radius <= EPS || !t.is_finite() || t < 0. {
                return None;
            }
            contacts[i] = p;
            travels[i] = t;
        }
        Some(Solution {
            center,
            contacts,
            travels,
        })
    }
    pub(super) fn limit(self, widths: P2) -> Option<f64> {
        if widths.contains(&0.) {
            return Some(0.);
        }
        let fits = |r| {
            self.solve(r)
                .is_some_and(|q| q.travels.into_iter().zip(widths).all(|(s, w)| s < w))
        };
        let mut hi = self.radius;
        while fits(hi) {
            if hi > 1e10 {
                return None;
            }
            hi *= 2.;
        }
        let mut lo = 0f64;
        for _ in 0..64 {
            let mid = lo.midpoint(hi);
            if fits(mid) { lo = mid } else { hi = mid }
        }
        Some(hi)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn corner(k: f64, l: f64, sign: f64) -> Result<Pair> {
        let x = [1., 0., 0.];
        let y = [0., 1., 0.];
        Pair::new(
            [
                Meridian {
                    normal: x,
                    tangent: mul(y, sign),
                    curvature: k,
                },
                Meridian {
                    normal: y,
                    tangent: mul(x, sign),
                    curvature: l,
                },
            ],
            20.,
        )
    }
    #[test]
    fn hemispherical_equator_and_pole() -> Result<()> {
        let pair = corner(0.05, 0., -1.)?;
        let s = pair.solve(2.).unwrap();
        let h = 320f64.sqrt();
        assert!(distance(s.center, [h - 20., -2., 0.]) < 1e-10);
        assert!((s.travels[0] - 20. * (2f64 / 18.).asin()).abs() < 1e-10);
        assert!((s.travels[1] - 20. + h).abs() < 1e-10);
        assert!((pair.limit([PI * 10., 20.]).unwrap() - 10.).abs() < 1e-6);
        assert!(pair.solve(11.).is_none());
        Ok(())
    }
    #[test]
    fn half_torus_and_inner_wall() -> Result<()> {
        let pair = corner(0.2, 0., -1.)?;
        let s = pair.solve(1.).unwrap();
        assert!((s.travels[0] - 5. * 0.25f64.asin()).abs() < 1e-10);
        assert!((s.travels[1] - 5. + 15f64.sqrt()).abs() < 1e-10);
        assert!((pair.limit([5. * PI, 10.]).unwrap() - 2.5).abs() < 1e-8);
        assert!(pair.solve(3.).is_none());
        Ok(())
    }
    #[test]
    fn opposite_curvatures_obey_both_offsets() -> Result<()> {
        for side in [-1., 1.] {
            for k in [-0.25, -0.05, 0.1, 0.4] {
                for l in [0.2, 0., -0.25] {
                    let pair = corner(k, l, side)?;
                    for r in [1e-6, 0.01, 0.1, 0.5] {
                        let solution = pair.solve(r).unwrap();
                        for (i, face) in pair.sides.iter().enumerate() {
                            let q = solution.contacts[i];
                            assert!(distance(q, face.point(solution.travels[i])) < 1e-10);
                            let n = add(face.normal, mul(q, face.curvature));
                            assert!(distance(add(q, mul(n, side * r)), solution.center) < 1e-10);
                        }
                    }
                }
            }
        }
        Ok(())
    }
    #[test]
    fn nonlinear_boundary_limit_is_not_linear_setback() -> Result<()> {
        let pair = corner(0.1, 0., -1.)?;
        let limit = pair.limit([100., 3.]).unwrap();
        assert!((limit - 2.55).abs() < 1e-9);
        assert_eq!(pair.limit([0., 2.]), Some(0.));
        Ok(())
    }
}
