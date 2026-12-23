//! Intersect the two swept planar footprints, not their unbounded circles.
//! At first contact their boundaries meet. Searching accumulated travel
//! also catches an arc end stopping against the flank of the other sweep.
use super::*;

#[derive(Clone, Copy)]
enum BoundaryCurve {
    Segment(P3, P3),
    Arc(P3, f64, Option<Window>),
}
use BoundaryCurve::{Arc, Segment};

impl BoundaryCurve {
    fn ends(self) -> Vec<P3> {
        match self {
            Segment(a, b) => vec![a, b],
            Arc(o, r, Some(w)) => [w.start, w.ray(w.span)]
                .into_iter()
                .map(|u| add(o, mul(u, r)))
                .collect(),
            Arc(..) => vec![],
        }
    }
    fn contains(self, p: P3) -> bool {
        match self {
            Arc(o, r, w) => {
                (distance(o, p) - r).abs() <= 1e-8
                    && (r <= EPS || w.is_none_or(|v| v.contains(sub(p, o))))
            }
            Segment(a, b) => distance(p, extreme(p, a, b, true)) <= 1e-8,
        }
    }
    fn intersect(self, other: Self, n: P3) -> Option<P3> {
        let valid = |&p: &P3| self.contains(p) && other.contains(p);
        match (self, other) {
            (Segment(a, b), Segment(x, y)) => {
                let d = sub(b, a);
                let v = sub(y, x);
                let det = dot(cross(d, v), n);
                if det.abs() <= 1e-14 {
                    return [a, b, x, y].into_iter().find(valid);
                }
                let t = dot(cross(sub(x, a), v), n) / det;
                Some(add(a, mul(d, t))).filter(valid)
            }
            (Segment(a, b), Arc(o, r, _)) | (Arc(o, r, _), Segment(a, b)) => {
                let Ok(u) = unit(sub(b, a)) else {
                    return Some(a).filter(valid);
                };
                let base = add(a, mul(u, dot(sub(o, a), u)));
                roots(base, u, r, distance(base, o)).into_iter().find(valid)
            }
            (Arc(a, r, _), Arc(b, s, _)) => {
                let d = distance(a, b);
                if d < EPS {
                    return self.ends().into_iter().chain(other.ends()).find(valid);
                }
                let u = mul(sub(b, a), 1. / d);
                let t = (d * d + (r - s) * (r + s)) / (2. * d);
                roots(add(a, mul(u, t)), cross(n, u), r, t.abs())
                    .into_iter()
                    .find(valid)
            }
        }
    }
}
fn roots(p: P3, u: P3, r: f64, d: f64) -> Vec<P3> {
    if d > r + 1e-9 {
        return vec![];
    }
    let h = ((r - d) * (r + d)).max(0.).sqrt();
    vec![add(p, mul(u, h)), sub(p, mul(u, h))]
}
#[derive(Clone, Copy)]
pub(in crate::modeling::fillet::support) enum Foot<'a> {
    Round(P3, f64, f64, Option<Window>),
    Line(&'a Strip),
    Rect(Frame),
}
impl<'a> Foot<'a> {
    fn ring(r: &Rim) -> Self {
        Self::Round(
            r.circle.center,
            r.circle.radius,
            r.circle.sign(),
            r.window(),
        )
    }
    pub(in crate::modeling::fillet::support) fn from_support(s: &'a Support) -> Self {
        match s {
            Support::Straight(strip) => Self::Line(strip),
            Support::Round(r) => Self::ring(r),
        }
    }
    pub(in crate::modeling::fillet::support) fn overlap(
        self,
        other: Self,
        depth: P2,
        n: P3,
    ) -> Option<(P3, bool)> {
        let first = self.boundary(depth[0]);
        let second = other.boundary(depth[1]);
        let p = first
            .iter()
            .find_map(|x| second.iter().find_map(|y| x.intersect(*y, n)))?;
        Some((p, dot(self.normal_at(p), other.normal_at(p)) < -1. + EPS))
    }
    fn boundary(self, h: f64) -> Vec<BoundaryCurve> {
        match self {
            Self::Round(o, r, sign, w) => {
                let offset = r + sign * h;
                let mut edges = vec![Arc(o, r, w), Arc(o, offset, w)];
                if let Some(w) = w {
                    edges.extend(
                        [w.start, w.ray(w.span)]
                            .map(|u| Segment(add(o, mul(u, r)), add(o, mul(u, offset)))),
                    );
                }
                edges
            }
            Self::Rect(f) => {
                let [a, b, c, d] = [
                    f.a,
                    f.world([f.len, 0.]),
                    f.world([f.len, h]),
                    f.world([0., h]),
                ];
                vec![Segment(a, b), Segment(b, c), Segment(c, d), Segment(d, a)]
            }
            Self::Line(b) => {
                let points = b.outline(h);
                (0..points.len())
                    .map(|i| Segment(points[i], points[(i + 1) % points.len()]))
                    .collect()
            }
        }
    }
    fn normal_at(self, p: P3) -> P3 {
        match self {
            Self::Round(o, _, sign, _) => mul(unit(sub(p, o)).unwrap_or([0.; 3]), sign),
            Self::Line(s) => s.wedge.frame.v,
            Self::Rect(f) => f.v,
        }
    }
}
fn meet(a: &Rim, b: Foot, limit: f64, rates: P2, peer: i32) -> Option<Meeting> {
    let one = Foot::ring(a);
    let n = a.circle.axial;
    let hit = |t: f64| {
        let first = one.boundary(t * rates[0]);
        let second = b.boundary(t * rates[1]);
        first
            .iter()
            .find_map(|x| second.iter().find_map(|y| x.intersect(*y, n)))
    };
    let mut hi = (a.width / rates[0]).min(limit / rates[1]);
    let mut lo = 0f64;
    if hi <= 0. || hit(0.).is_some() {
        return None;
    }
    let mut point = hit(hi)?;
    for _ in 0..56 {
        let mid = lo.midpoint(hi);
        if let Some(q) = hit(mid) {
            hi = mid;
            point = q;
        } else {
            lo = mid;
        }
    }
    Some(Meeting {
        scale: hi,
        point,
        peer,
        parallel: dot(one.normal_at(point), b.normal_at(point)) < -1. + EPS,
        rate: rates[1],
    })
}
impl Rim {
    pub(in crate::modeling::fillet::support::rim) fn arc_line(
        &self,
        b: &Strip,
        rates: P2,
        peer: i32,
    ) -> Option<Meeting> {
        meet(self, Foot::Line(b), b.width, rates, peer)
    }
    pub(in crate::modeling::fillet::support::rim) fn arc_pair(
        &self,
        b: &Rim,
        rates: P2,
        peer: i32,
    ) -> Option<Meeting> {
        if !self.wall {
            return meet(self, Foot::ring(b), b.width, rates, peer);
        }
        let ray = match (self.window(), b.window()) {
            (Some(w), Some(v)) => w.common(v)?,
            (Some(w), None) | (None, Some(w)) => w.ray(w.span * 0.5),
            _ => return None,
        };
        let (k, _) = self.circle.contact(b.circle, rates)?;
        if k * rates[0] > self.width + EPS || k * rates[1] > b.width + EPS {
            return None;
        }
        let (o, r) = self.circle.section(k * rates[0]);
        Some(Meeting {
            scale: k,
            point: add(o, mul(ray, r)),
            peer,
            parallel: true,
            rate: rates[1],
        })
    }
}
