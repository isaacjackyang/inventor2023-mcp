//! Distance between two closed, finite solids of revolution. The support of
//! a truncated cone is the better of the two cap disks. No end hemisphere is
//! added. A simplex gives an upper bound and its separating plane a lower one.
use super::*;

const TOL: f64 = 1e-7;

#[derive(Clone, Copy)]
pub(super) struct Section {
    pub start: P3,
    pub axis: P3,
    pub length: f64,
    pub radii: [f64; 2],
    pub name: &'static str,
}

fn len(v: P3) -> f64 {
    dot(v, v).sqrt()
}

impl Section {
    // Return a point and the exact support value relative to start.
    fn support(&self, direction: P3) -> (P3, f64) {
        let tangent = cross(self.axis, direction);
        let radial = len(tangent);
        let u = if radial > 1e-18 {
            mul(cross(tangent, self.axis), 1. / radial)
        } else {
            [0.; 3]
        };
        let [r0, r1] = self.radii;
        let base = r0 * radial;
        let end = self.length * dot(self.axis, direction) + r1 * radial;
        if end > base {
            (add(mul(self.axis, self.length), mul(u, r1)), end)
        } else {
            (mul(u, r0), base)
        }
    }

    // Offset both caps and the conical side inward independently. Uniform
    // scaling can hide shallow axial overlaps on a very slender drill.
    fn interior(self) -> Option<Self> {
        let [r0, r1] = self.radii;
        let slope = (r1 - r0) / self.length;
        let inset = EPS * slope.hypot(1.);
        let mut lo = EPS;
        let mut hi = self.length - EPS;
        if slope > 0. {
            lo = lo.max((inset - r0) / slope);
        } else if slope < 0. {
            hi = hi.min((inset - r0) / slope);
        } else if r0 <= inset {
            return None;
        }
        if hi <= lo {
            return None;
        }
        Some(Self {
            start: add(self.start, mul(self.axis, lo)),
            length: hi - lo,
            radii: [lo, hi].map(|t| (r0 + slope * t - inset).max(0.)),
            ..self
        })
    }
}

#[derive(Default)]
struct Simplex {
    p: [P3; 4],
    size: usize,
}

impl Simplex {
    fn push(&mut self, q: P3) -> P3 {
        self.p[self.size] = q;
        self.size += 1;
        let points = &self.p[..self.size];
        let mut best = f64::INFINITY;
        let mut nearest = [0.; 3];
        let mut used = 0;
        let mut candidate = |weights: [f64; 4]| {
            if weights.iter().any(|&w| !(0.0..=1.0).contains(&w)) {
                return;
            }
            let mut mask = 0;
            let mut v = [0.; 3];
            for (i, &p) in points.iter().enumerate() {
                if weights[i] > 0. {
                    mask |= 1 << i;
                    v = add(v, mul(p, weights[i]));
                }
            }
            let d = dot(v, v);
            if d < best {
                best = d;
                nearest = v;
                used = mask;
            }
        };
        // Project on every face and retain the smallest valid convex
        // combination. Degenerate faces are covered by their boundary.
        for (i, &p) in points.iter().enumerate() {
            let mut w = [0.; 4];
            w[i] = 1.;
            candidate(w);
            for (j, &b) in points.iter().enumerate().skip(i + 1) {
                let e = sub(b, p);
                let e2 = dot(e, e);
                if e2 == 0. {
                    continue;
                }
                let mut w = [0.; 4];
                w[j] = -dot(e, p) / e2;
                w[i] = 1. - w[j];
                candidate(w);
                for (k, &c) in points.iter().enumerate().skip(j + 1) {
                    let f = sub(c, p);
                    let normal = cross(e, f);
                    let n2 = dot(normal, normal);
                    if n2 == 0. {
                        continue;
                    }
                    let mut w = [0.; 4];
                    w[j] = dot(cross(f, p), normal) / n2;
                    w[k] = dot(cross(p, e), normal) / n2;
                    w[i] = 1. - w[j] - w[k];
                    candidate(w);
                }
            }
        }
        if let [a, b, c, d] = points {
            let (e, f, g) = (sub(*b, *a), sub(*c, *a), sub(*d, *a));
            let det = dot(e, cross(f, g));
            if det.abs() > 0. {
                let u = -dot(*a, cross(f, g)) / det;
                let v = -dot(*a, cross(g, e)) / det;
                let w = -dot(*a, cross(e, f)) / det;
                candidate([1. - u - v - w, u, v, w]);
            }
        }
        let mut n = 0;
        for i in 0..self.size {
            if used & (1 << i) != 0 {
                self.p[n] = self.p[i];
                n += 1;
            }
        }
        self.size = n;
        nearest
    }
}

#[derive(Clone, Copy)]
pub(super) struct Bounds {
    pub low: f64,
    pub high: f64,
}

fn gjk(a: Section, b: Section) -> Bounds {
    let delta = sub(a.start, b.start);
    let mut v = if len(delta) > 0. { delta } else { a.axis };
    let mut simplex = Simplex::default();
    let mut bounds = Bounds {
        low: 0.,
        high: f64::INFINITY,
    };
    for _ in 0..128 {
        let d = mul(v, 1. / len(v));
        let (p, m) = a.support(mul(d, -1.));
        let (q, n) = b.support(d);
        // The plane normal d gives a certificate independently of the
        // relative angle or skew of the axes. Retain the strongest one.
        bounds.low = bounds.low.max(dot(delta, d) - m - n - TOL * 0.05);
        v = simplex.push(add(delta, sub(p, q)));
        bounds.high = bounds.high.min(len(v) + TOL * 0.05);
        if bounds.high - bounds.low <= TOL || simplex.size == 4 {
            break;
        }
    }
    bounds.low = bounds.low.min(bounds.high);
    bounds
}

pub(super) fn distance(a: Section, b: Section) -> (Bounds, bool) {
    let range = gjk(a, b);
    let overlap = range.high <= EPS
        && a.interior()
            .zip(b.interior())
            .is_some_and(|(p, q)| gjk(p, q).high < EPS);
    (range, overlap)
}
