//! A correspondence solves F(t,u)=(G(u)-C(t))·C'(t)=0.
//! At every possible zero require F_u>0 and F_t<0. Together with
//! aligned endpoints and G1 joins this gives a single increasing graph.
use super::*;

#[derive(Clone, Copy)]
pub(super) enum Curve {
    Polynomial([P3; 4]),
    Arc {
        p: P3,
        t: P3,
        n: P3,
        r: f64,
        turn: f64,
    },
}
impl Curve {
    pub fn cubic(Cubic([a, b, c, d]): Cubic) -> Self {
        let (x, y, z) = (sub(b, a), sub(c, b), sub(d, c));
        Self::Polynomial([a, mul(x, 3.), mul(sub(y, x), 3.), add(sub(z, y), sub(x, y))])
    }
    pub fn from_leg(leg: &Leg3, f: &Frame) -> Self {
        let local = |p| [dot(p, f.x), dot(p, f.y), dot(p, f.z)];
        let p = f.local(leg.start_world_mm);
        if let Some(points) = leg.poles_world_mm {
            Self::cubic(Cubic(points.map(|p| f.local(p))))
        } else if leg.turn_deg == 0. {
            Self::Polynomial([p, sub(f.local(leg.end_world_mm), p), [0.; 3], [0.; 3]])
        } else {
            let turn = leg.turn_deg.to_radians();
            Self::Arc {
                p,
                t: local(leg.tangent),
                n: local(leg.normal),
                r: leg.length_mm / turn,
                turn,
            }
        }
    }
    pub fn sample(self, u: f64) -> (P3, P3) {
        match self {
            Self::Polynomial([a, b, c, d]) => {
                let pos = add(a, mul(add(b, mul(add(c, mul(d, u)), u)), u));
                (pos, add(b, mul(add(mul(c, 2.), mul(d, 3. * u)), u)))
            }
            Self::Arc { p, t, n, r, turn } => {
                let q = u * turn;
                let (s, c) = q.sin_cos();
                (
                    add(
                        p,
                        mul(add(mul(t, s), mul(n, 2. * (q * 0.5).sin().powi(2))), r),
                    ),
                    mul(add(mul(t, c), mul(n, s)), r * turn),
                )
            }
        }
    }
    pub fn eval(self, u: J) -> [JetVec; 3] {
        match self {
            Self::Polynomial(pts) => {
                let [a, b, c, d] = pts.map(vec3);
                let p = plus(a, times(plus(b, times(plus(c, times(d, u)), u)), u));
                let v = plus(
                    b,
                    times(plus(times(c, J::c(2.)), times(d, J::c(3.) * u)), u),
                );
                let h = plus(times(c, J::c(2.)), times(d, J::c(6.) * u));
                [p, v, h]
            }
            Self::Arc { p, t, n, r, turn } => {
                let (s, c) = (u * J::c(turn)).trig();
                let (t, n) = (vec3(t), vec3(n));
                [
                    plus(
                        vec3(p),
                        times(plus(times(t, s), times(n, J::c(1.) - c)), J::c(r)),
                    ),
                    times(plus(times(t, c), times(n, s)), J::c(r * turn)),
                    times(minus(times(n, c), times(t, s)), J::c(r * turn * turn)),
                ]
            }
        }
    }
}
#[derive(Clone, Copy)]
pub(super) struct Pair {
    pub path: Curve,
    pub guide: Curve,
    pub t: I,
    pub u: I,
}
impl Pair {
    fn residual(self, t: f64, u: f64) -> f64 {
        let (p, v) = self.path.sample(t);
        dot(sub(self.guide.sample(u).0, p), v)
    }
    fn root(self, interval: I, eval: impl Fn(f64) -> f64) -> f64 {
        let I(mut a, mut b) = interval;
        for _ in 0..54 {
            let mid = (a + b) * 0.5;
            if eval(mid) < 0. {
                a = mid;
            } else {
                b = mid;
            }
        }
        (a + b) * 0.5
    }
    pub fn solve(self, t: f64) -> f64 {
        self.root(self.u, |u| self.residual(t, u))
    }
    pub fn split(self) -> [Self; 2] {
        let t = val(self.t);
        let u = self.solve(t);
        [
            Self {
                t: I(self.t.0, t),
                u: I(self.u.0, u),
                ..self
            },
            Self {
                t: I(t, self.t.1),
                u: I(u, self.u.1),
                ..self
            },
        ]
    }
    fn certify(self, depth: usize, count: &mut usize) -> Result<()> {
        *count += 1;
        ensure!(
            depth < 40 && *count <= 250000,
            "Rail correspondence is ambiguous or too complex"
        );
        let [p, v, a] = self.path.eval(J::var(self.t));
        let [q, d, _] = self.guide.eval(J::var(self.u));
        let offset = minus(q, p);
        let f = inner(offset, v).0;
        if f.0 > 0. || f.1 < 0. {
            return Ok(());
        }
        let fu = inner(d, v).0;
        let forward = inner(v, v).0 - inner(offset, a).0;
        if fu.0 > 0. && forward.0 > 0. {
            return Ok(());
        }

        let (mut l, mut r) = (self, self);
        if self.t.1 - self.t.0 >= self.u.1 - self.u.0 {
            l.t.1 = val(self.t);
            r.t.0 = l.t.1;
        } else {
            l.u.1 = val(self.u);
            r.u.0 = l.u.1;
        }
        l.certify(depth + 1, count)?;
        r.certify(depth + 1, count)
    }
}
pub(super) fn align(path: &[Curve], guide: &[Curve], checks: &mut usize) -> Result<Vec<Pair>> {
    let mut pairs = vec![];
    for &p in path {
        for &g in guide {
            Pair {
                path: p,
                guide: g,
                t: I(0., 1.),
                u: I(0., 1.),
            }
            .certify(0, checks)?;
        }
    }
    let (mut i, mut j, mut t, mut u) = (0, 0, 0., 0.);
    while i < path.len() && j < guide.len() {
        let mut pair = Pair {
            path: path[i],
            guide: guide[j],
            t: I(t, 1.),
            u: I(u, 1.),
        };
        let d = pair.residual(1., 1.) / select::norm(path[i].sample(1.).1);
        if d.abs() <= 1e-8 {
            i += 1;
            j += 1;
            t = 0.;
            u = 0.;
        } else if d > 0. {
            u = pair.solve(1.);
            pair.u.1 = u;
            t = 0.;
            i += 1;
        } else {
            t = pair.root(pair.t, |t| -pair.residual(t, 1.));
            pair.t.1 = t;
            u = 0.;
            j += 1;
        }
        ensure!(
            pair.t.1 > pair.t.0 && pair.u.1 > pair.u.0,
            "Degenerate rail correspondence"
        );
        pairs.push(pair);
    }
    ensure!(
        i == path.len() && j == guide.len(),
        "Guide endpoint must lie in the last normal plane"
    );
    Ok(pairs)
}
