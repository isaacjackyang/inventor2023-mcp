//! Non-shared planar contacts between ellipses, elliptical arcs, circles and arcs.
//! Use the stationary values of the second implicit conic along the first.
//! No angular sampling or guess about the direction between centers is needed.
use super::*;

#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ConicRef {
    Ellipse { index: usize },
    Circle { index: usize },
    Arc { index: usize },
}

impl ConicRef {
    fn ends(self, net: &SketchNetwork) -> Result<Option<([usize; 2], EndCurve)>> {
        Ok(match self {
            Self::Ellipse { index } => net
                .ellipse(index)?
                .arc
                .map(|a| ([a.start, a.end], EndCurve::Ellipse { index })),
            Self::Arc { index: i } => {
                let a = index(net.arcs(), i)?;
                Some(([a.start, a.end], EndCurve::Arc { index: i }))
            }
            Self::Circle { .. } => None,
        })
    }
}

// Isolate roots of a degree <= 4 polynomial on [-1,1]. Each open
// interval between derivative roots is monotonic. Include the critical
// points themselves to retain repeated roots and both chart seams.
fn roots(p: &[f64]) -> Vec<f64> {
    let size = p.iter().map(|v| v.abs()).sum::<f64>();
    if p.len() < 2 || size == 0. {
        return vec![];
    }
    let dp: Vec<_> = p
        .iter()
        .enumerate()
        .skip(1)
        .map(|(k, c)| k as f64 * c)
        .collect();
    let value = |x: f64| p.iter().rev().fold(0_f64, |y, c| y.mul_add(x, *c));
    let mut cuts = vec![-1.];
    cuts.extend(roots(&dp));
    cuts.push(1.);
    let mut out = vec![];
    for (j, &x) in cuts.iter().enumerate() {
        let fx = value(x);
        if j > 0 {
            let (mut lo, mut hi) = (cuts[j - 1], x);
            let fl = value(lo);
            if fl != 0. && fx != 0. && fl.is_sign_negative() != fx.is_sign_negative() {
                for _ in 0..64 {
                    let mid = 0.5 * (lo + hi);
                    if mid == lo || mid == hi {
                        break;
                    }
                    let fm = value(mid);
                    if fm == 0. {
                        lo = mid;
                        hi = mid;
                        break;
                    }
                    if fm.is_sign_negative() == fl.is_sign_negative() {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                out.push(0.5 * (lo + hi));
            }
        }
        if fx.abs() <= 32. * f64::EPSILON * size {
            out.push(x);
        }
    }
    out.dedup_by(|a, b| (*a - *b).abs() < 1e-14);
    out
}

// Stationary parameters of the squared distance from a transformed
// ellipse to the origin. Used for both tangency and crossing isolation.
pub(in crate::modeling) fn stationary(delta: P2, u: P2, v: P2) -> Vec<P2> {
    let c = dot(u, v);
    let d = 0.5 * (dot(v, v) - dot(u, u));
    let mut out = vec![];
    for sign in [1., -1.] {
        let a = sign * dot(delta, v);
        let b = -sign * dot(delta, u);
        for z in roots(&[a + c, 2. * b + 4. * d, -6. * c, 2. * b - 4. * d, c - a]) {
            out.push(scale([1. - z * z, 2. * z], sign / (1. + z * z)));
        }
    }
    out
}
struct Contact {
    xy: P2,
    uv: P2,
    n: P2,
    internal: bool,
}

struct Conic {
    id: ConicRef,
    center: usize,
    c: P2,
    u: P2,
    a: f64,
    b: f64,
}
impl Conic {
    fn new(net: &SketchNetwork, id: ConicRef) -> Result<Self> {
        let (center, u, a, b) = match id {
            ConicRef::Ellipse { index } => {
                let e = net.ellipse(index)?;
                (e.center, e.axis(true), e.major_radius_mm, e.minor_radius_mm)
            }
            ConicRef::Circle { index } => {
                let c = net.circle(index)?;
                (c.center, [1., 0.], c.radius_mm, c.radius_mm)
            }
            ConicRef::Arc { index } => {
                let arc = net.arc(index)?;
                (arc.center, [1., 0.], arc.radius, arc.radius)
            }
        };
        Ok(Self {
            id,
            center,
            c: net.point(center)?,
            u,
            a,
            b,
        })
    }
    fn local(&self, d: P2) -> P2 {
        [dot(d, self.u) / self.a, dot(d, rot(self.u)) / self.b]
    }
    fn normal(&self, [x, y]: P2) -> Result<P2> {
        // Scale the implicit gradient by ab before normalization.
        unit(minus(
            scale(self.u, self.b * x),
            scale(rot(self.u), -self.a * y),
        ))
    }
    fn contains(&self, net: &SketchNetwork, p: P2) -> Result<()> {
        match self.id {
            ConicRef::Ellipse { index } => net.ellipse(index)?.contains(net, p),
            ConicRef::Arc { index } => net.arc(index)?.contains(net, p),
            ConicRef::Circle { .. } => Ok(()),
        }
    }
    fn position(&self, [x, y]: P2) -> P2 {
        minus(
            minus(self.c, scale(self.u, -self.a * x)),
            scale(rot(self.u), -self.b * y),
        )
    }
    fn support(&self, n: P2) -> Result<P2> {
        unit([self.a * dot(n, self.u), self.b * dot(n, rot(self.u))])
    }

    // A roundoff error on a narrow axis can be amplified by a/b when
    // measuring an implicit residual. Refine the common normal instead,
    // then measure the separation of the two support points in mm.
    fn refine(&self, other: &Self, guess: P2) -> Result<Option<Contact>> {
        let mut n = self.normal(guess)?;
        let uv = other.local(minus(self.position(guess), other.c));
        // A broad rejection bound only. The final tolerance is Euclidean.
        if (len(uv) - 1.).abs() * other.b > 32. * FIT {
            return Ok(None);
        }
        let m = other.normal(uv)?;
        let internal = dot(n, m) > 0.;
        let sense = if internal { 1. } else { -1. };
        for _ in 0..6 {
            let xy = self.support(n)?;
            let uv = other.support(scale(n, sense))?;
            let gap = minus(self.position(xy), other.position(uv));
            let tangent = rot(n);
            let along = dot(gap, tangent);
            if len(gap) <= FIT && along.abs() <= 1e-10 {
                return Ok(Some(Contact {
                    xy,
                    uv,
                    n,
                    internal,
                }));
            }
            // d(position)/d(normal angle) is radius of curvature times
            // the tangent. The projection direction itself also rotates.
            let derivative =
                self.curvature_radius(xy) - sense * other.curvature_radius(uv) - dot(gap, n);
            let change = along / derivative;
            if !change.is_finite() || change.abs() > 0.001 {
                break;
            }
            n = unit(minus(n, scale(tangent, change)))?;
        }
        Ok(None)
    }
    fn curvature_radius(&self, [x, y]: P2) -> f64 {
        (self.a * y).hypot(self.b * x).powi(3) / (self.a * self.b)
    }
    // At contact the unknown change in the curve parameter moves the
    // point along the tangent. Project on a common normal to eliminate it.
    fn velocity(&self, net: &SketchNetwork, [x, y]: P2, n: P2) -> Result<Row> {
        let d = minus(self.position([x, y]), self.c);
        let mut row = net.gradient(&[(self.center, n)])?;
        let dx = x * dot(n, self.u);
        let dy = y * dot(n, rot(self.u));
        match self.id {
            ConicRef::Ellipse { index } => {
                let base = net.ellipse_base(index);
                row[base..base + 3].copy_from_slice(&[dx, dy, dot(rot(d), n)]);
            }
            _ => {
                let dr = match self.id {
                    ConicRef::Circle { index } => net.radius(index)?,
                    ConicRef::Arc { index: i } => {
                        net.length([self.center, index(net.arcs(), i)?.start])?
                    }
                    _ => unreachable!(),
                };
                for (v, w) in row.iter_mut().zip(dr) {
                    *v += (dx + dy) * w;
                }
            }
        }
        Ok(row)
    }
    fn contact(&self, net: &SketchNetwork, other: &Self) -> Result<round::Joint> {
        let delta = other.local(minus(self.c, other.c));
        let u = other.local(scale(self.u, self.a));
        let v = other.local(scale(rot(self.u), self.b));
        // d/dt |delta + u cos t + v sin t|² / 2
        // = A cos t + B sin t + C cos 2t + D sin 2t.
        let mut result: Option<round::Joint> = None;
        for xy in stationary(delta, u, v) {
            let Some(Contact {
                xy,
                uv,
                n,
                internal,
            }) = self.refine(other, xy)?
            else {
                continue;
            };
            let p = self.position(xy);
            if self.contains(net, p).is_err() || other.contains(net, other.position(uv)).is_err() {
                continue;
            }
            if internal {
                let r = self.curvature_radius(xy);
                let s = other.curvature_radius(uv);
                ensure!(
                    (r - s).abs() > 1e-8 * r.max(s),
                    "Singular contact with matching curvature"
                );
            }
            if let Some(prev) = &result {
                ensure!(
                    len(minus(p, prev.point)) <= FIT,
                    "Ambiguous conic tangency at multiple points"
                );
                continue;
            }
            result = Some(round::Joint {
                point: p,
                relation: if internal { "internal" } else { "external" },
                shared: None,
                row: diff(self.velocity(net, xy, n)?, other.velocity(net, uv, n)?),
            });
        }
        result.context("No isolated tangency on the selected conics or arc sweeps")
    }
}
impl SketchNetwork {
    pub(super) fn conic_rule(&self, curves: [ConicRef; 2]) -> Result<SketchRule> {
        let [a, b] = curves;
        ensure!(
            a != b
                && (matches!(a, ConicRef::Ellipse { .. }) || matches!(b, ConicRef::Ellipse { .. })),
            "Choose distinct conics including an ellipse or elliptical arc. Use tangent_curves for two circular curves"
        );
        if let (Some((one, i)), Some((two, j))) = (a.ends(self)?, b.ends(self)?)
            && one.iter().any(|p| two.contains(p))
        {
            return Ok(TangentEnds { curves: [i, j] });
        }
        Ok(TangentConics { curves })
    }
    pub(super) fn conic_joint(&self, curves: [ConicRef; 2]) -> Result<round::Joint> {
        if let TangentEnds { curves } = self.conic_rule(curves)? {
            return self.tangent_ends(curves);
        }
        let [a, b] = curves;
        // Parameterize the more eccentric curve. Keep the implicit
        // transformation well conditioned even for reversed inputs.
        let mut first = Conic::new(self, a)?;
        let mut second = Conic::new(self, b)?;
        if first.a / first.b < second.a / second.b
            || (first.a / first.b == second.a / second.b
                && matches!((a,b),(ConicRef::Ellipse{index:i},ConicRef::Ellipse{index:j}) if i>j))
        {
            std::mem::swap(&mut first, &mut second);
        }
        first.contact(self, &second)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn both_charts_and_repeated_roots() {
        // (x-1)(x+1)(x-0.25)^2
        let found = roots(&[-0.0625, 0.5, -0.9375, -0.5, 1.]);
        assert_eq!(found.len(), 3, "{found:?}");
        for (a, b) in found.iter().zip([-1., 0.25, 1.]) {
            assert!((a - b).abs() < 1e-12);
        }
        assert!(roots(&[0.; 5]).is_empty());
    }

    #[test]
    fn contact_velocity_matches_support_derivative() -> Result<()> {
        // Off-axis contact, unrelated orientations. Differentiate the common
        // support-line separation in the prescribed direction independently.
        let n = [0.6, 0.8];
        let mut state = [-12., 7., 0., 0., 22., 9., 0.35, 7., 3., 1.15];
        let support = |q: &[f64], i: usize| {
            let (s, c) = q[i + 2].sin_cos();
            let (u, v) = ([c, s], [-s, c]);
            let x = q[i] * dot(n, u);
            let y = q[i + 1] * dot(n, v);
            scale(
                minus(scale(u, x * q[i]), scale(v, -y * q[i + 1])),
                1. / x.hypot(y),
            )
        };
        let gap = |q: &[f64], sign: f64| {
            dot(n, [q[0] - q[2], q[1] - q[3]]) + dot(n, support(q, 4))
                - sign * dot(n, support(q, 7))
        };
        for sign in [-1., 1.] {
            let d = minus(support(&state, 4), scale(support(&state, 7), sign));
            state[2] = state[0] + d[0];
            state[3] = state[1] + d[1];
            let net: SketchNetwork = serde_json::from_value(json!({
                "points_mm":[&state[..2],&state[2..4]],
                "ellipses":[{"center":1,"major_radius_mm":22,"minor_radius_mm":9,"rotation_deg":state[6].to_degrees()},
                {"center":2,"major_radius_mm":7,"minor_radius_mm":3,"rotation_deg":state[9].to_degrees()}]
            }))?;
            let joint = net.conic_joint([
                ConicRef::Ellipse { index: 1 },
                ConicRef::Ellipse { index: 2 },
            ])?;
            for (i, v) in joint.row.iter().enumerate() {
                let mut lo = state;
                let mut hi = state;
                lo[i] -= 1e-6;
                hi[i] += 1e-6;
                let numerical = (gap(&hi, sign) - gap(&lo, sign)) / 2e-6;
                assert!(
                    (v - numerical).abs() < 1e-7,
                    "{sign} column {i}: {v} vs {numerical}"
                );
            }
        }
        Ok(())
    }
}
