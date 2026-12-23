//! Local cross section of a plane meeting a cylinder along a generator.
//! All distances are in mm. Use the plane normal and the projection of
//! the oriented cylinder normal into the plane as the two basis vectors.
pub type Point = [f64; 3];
pub fn add(a: Point, b: Point) -> Point {
    std::array::from_fn(|k| a[k] + b[k])
}
pub fn sub(a: Point, b: Point) -> Point {
    std::array::from_fn(|k| a[k] - b[k])
}
pub fn mul(a: Point, s: f64) -> Point {
    a.map(|v| v * s)
}
pub fn dot(a: Point, b: Point) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}
pub fn norm(a: Point) -> f64 {
    dot(a, a).sqrt()
}
pub fn unit(a: Point) -> Option<Point> {
    let d = norm(a);
    (d.is_finite() && d > 1e-10).then(|| mul(a, 1. / d))
}
#[derive(Clone, Copy)]
pub struct Section {
    plane: Point,
    normal: Point,
    tangent: Point,
    pub radius: f64,
}
pub struct Contact {
    pub plane: Point,
    pub wall: Point,
    pub center: Point,
    pub arc: f64,
}
impl Section {
    pub fn new(n: Point, u: Point, radius: f64) -> Option<Self> {
        let plane = unit(n)?;
        let normal = unit(u)?;
        let tangent = unit(sub(normal, mul(plane, dot(plane, normal))))?;
        (radius.is_finite() && radius.abs() > 1e-8).then_some(Self {
            plane,
            normal,
            tangent,
            radius,
        })
    }
    pub fn factor(self) -> f64 {
        dot(self.normal, self.tangent) / (1. + dot(self.normal, self.plane))
    }
    // Intersect C = d*n + t*v with the offset cylinder.
    // Use the root continuous at zero and stop at a fold or a cusp.
    pub fn solve(self, d: f64) -> Option<Contact> {
        let r = self.radius;
        if !d.is_finite() || r * (r + d) <= 0. {
            return None;
        }
        let b = r * dot(self.normal, self.tangent);
        let w = 2. * r * d * (1. - dot(self.plane, self.normal));
        let disc = b * b + w;
        if disc <= 0. {
            return None;
        }
        let t = w / (b + disc.sqrt().copysign(b));
        let plane = mul(self.tangent, t);
        let center = add(plane, mul(self.plane, d));
        let wall = mul(sub(center, mul(self.normal, d)), r / (r + d));
        let arc = 2. * r.abs() * (norm(wall) / (2. * r.abs())).clamp(0., 1.).asin();
        Some(Contact {
            plane,
            wall,
            center,
            arc,
        })
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cylinders_of_both_orientations() {
        for r in [-10., 10.] {
            let s = Section::new([0., 1., 0.], [1., 0., 0.], r).unwrap();
            for d in [-1., 0.25, 1.] {
                let q = s.solve(d).unwrap();
                assert!(
                    (norm(q.plane) - ((r * r + 2. * r * d).sqrt() - r.abs()).abs()).abs() < 1e-10
                );
                assert!((q.arc - r.abs() * (d / (r + d)).asin().abs()).abs() < 1e-10);
                assert!((norm(sub(q.wall, q.center)) - d.abs()).abs() < 1e-10);
            }
            assert!(s.solve(-r / 2.).is_none());
        }
    }
    #[test]
    fn oblique_incidence() {
        for angle in 1..180 {
            let (sin, cos) = (angle as f64).to_radians().sin_cos();
            for r in [-3., 19.] {
                let n = [cos, sin, 0.];
                let s = Section::new(n, [1., 0., 0.], r).unwrap();
                for d in [-0.01, 0.01] {
                    if let Some(q) = s.solve(d) {
                        assert!(dot(n, q.plane).abs() < 1e-9);
                        assert!((dot(n, q.center) - d).abs() < 1e-9);
                        assert!((norm(sub(q.center, q.wall)) - d.abs()).abs() < 1e-9);
                        assert!((norm(add(q.wall, [r, 0., 0.])) - r.abs()).abs() < 1e-9);
                    }
                }
            }
        }
    }
}
/// Refine changes in a sampled trim test. A small island or hole between
/// two equal samples is not detectable with this method.
pub fn spans<E>(
    mask: &[bool],
    length: f64,
    mut valid: impl FnMut(f64) -> Result<bool, E>,
) -> Result<Vec<[f64; 2]>, E> {
    let mut out = vec![];
    if mask.len() < 2 {
        return Ok(out);
    }
    let mut start = 0.;
    for (i, ends) in mask.windows(2).enumerate() {
        if ends[0] == ends[1] {
            continue;
        }
        let (mut a, mut b) = (
            i as f64 / (mask.len() - 1) as f64,
            (i + 1) as f64 / (mask.len() - 1) as f64,
        );
        for _ in 0..48 {
            if (b - a) * length < 1e-7 {
                break;
            }
            let mid = a.midpoint(b);
            if valid(mid)? == ends[0] {
                a = mid;
            } else {
                b = mid;
            }
        }
        if ends[0] {
            out.push([start, a]);
        } else {
            start = b;
        }
    }
    if mask[mask.len() - 1] {
        out.push([start, 1.]);
    }
    Ok(out)
}
#[cfg(test)]
mod trim_tests {
    use super::*;
    #[test]
    fn islands_with_reversed_edge() {
        for rev in [true, false] {
            let f = |t: f64| {
                let k = if rev { 1. - t } else { t };
                k < 0.24 || (0.4..0.83).contains(&k)
            };
            let samples = (0..=32).map(|i| f(i as f64 / 32.)).collect::<Vec<_>>();
            let ranges = spans(&samples, 17., |p| Ok::<_, ()>(f(p))).unwrap();
            assert_eq!(ranges.len(), 2);
            assert!(ranges.iter().flatten().all(|&t| f(t)));
            let total = ranges.iter().map(|[a, b]| b - a).sum::<f64>();
            assert!((total - 0.67).abs() < 3e-8);
        }
    }
}
