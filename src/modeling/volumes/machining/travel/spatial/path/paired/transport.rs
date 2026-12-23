//! Differentiate the implicit normal-plane equation, then propagate
//! derivative enclosures through the actual scaled, rotated section.
use super::*;

pub(super) struct Field {
    pub center: JetVec,
    pub x: JetVec,
    pub y: JetVec,
    pub tangent: JetVec,
    pub scale: J,
    pub weights: [J; 3],
    pub rail: JetVec,
}
impl Field {
    pub fn basis(&self) -> Result<Basis> {
        Ok(Basis {
            c: values(self.center),
            x: unit(values(self.x))?,
            y: unit(values(self.y))?,
            t: unit(values(self.tangent))?,
            scale: val(self.scale.0),
        })
    }
    pub fn derivative_bound(&self, k: usize, span: f64) -> f64 {
        let size = |v: JetVec| norm_max(v.map(|x| if k == 1 { x.1 } else { x.2 }));
        size(self.center) + span * size(self.x).hypot(size(self.y))
    }
    pub fn forward(&self, t: P3, span: f64) -> f64 {
        let projection = |v| inner(v, vec3(t)).1;
        projection(self.center).0
            - span * projection(self.x).size().hypot(projection(self.y).size())
    }
}

pub(super) struct Transport {
    pub offset: P2,
    pub radius: f64,
    pub resize: bool,
}
impl Transport {
    pub fn field(&self, pair: Pair, t: I, u: I) -> Option<Field> {
        let [p, v, a] = pair.path.eval(J::var(t));
        let [q, d, b] = pair.guide.eval(J::var(u));
        let delta = minus(q, p);
        let fu = inner(v, d).0;
        let speed2 = inner(v, v);
        let advance = speed2.0 - inner(delta, a).0;
        if fu.0 <= 0. || advance.0 <= 0. || speed2.0.0 <= 0. {
            return None;
        }
        let du = advance * fu.inv();
        // F_tt = (G-C)·C''' - 3 C'·C'', F_tu = G'·C'', F_uu = G''·C'.
        let jerk = a.map(|x| J(x.1, I::at(0.), I::at(0.)));
        let ftt = inner(delta, jerk).0 - I::at(3.) * inner(v, a).0;
        let ddu = -(ftt + I::at(2.) * inner(d, a).0 * du + inner(b, v).0 * du.square()) * fu.inv();
        let [rail, _, _] = pair.guide.eval(J(u, du, ddu));
        let mut e = minus(rail, p);
        // Mean-value enclosure removes the common displacement of path
        // and rail that would otherwise dominate the radial bound.
        if t.1 > t.0 {
            let mt = val(t);
            let mu = pair.solve(mt);
            let mid = minus(
                pair.guide.eval(J::var(I::at(mu)))[0],
                pair.path.eval(J::var(I::at(mt)))[0],
            );
            for (k, item) in e.iter_mut().enumerate() {
                let err = item.1.size() * 0.5 * (t.1 - t.0) + d[k].0.size() * 1e-14 + 1e-10;
                item.0 = I::widen(mid[k].0.0 - err, mid[k].0.1 + err);
            }
        }
        let speed = speed2.sqrt();
        let tangent = times(v, speed.inv());
        let curvature = times(minus(a, times(tangent, inner(tangent, a))), speed.inv());
        let mut r2 = inner(e, e);
        r2.0 = e.iter().fold(I::at(0.), |sum, k| sum + k.0.square());
        if r2.0.0 <= 1e-12 || r2.0.0 < self.radius.powi(2) * 1e-6 {
            return None;
        }
        let r = r2.sqrt();
        let scale = if self.resize {
            r * J::c(1. / self.radius)
        } else {
            J::c(1.)
        };
        let f = outer(tangent, e);
        let inv = if self.resize {
            J::c(1. / self.radius)
        } else {
            r.inv()
        };
        let [ax, ay] = self.offset.map(|x| J::c(x / self.radius) * inv);
        let x = minus(times(e, ax), times(f, ay));
        let y = plus(times(e, ay), times(f, ax));
        let s2 = scale * scale;
        let weights = [
            s2 * speed,
            J::c(-1.) * s2 * inner(x, curvature),
            J::c(-1.) * s2 * inner(y, curvature),
        ];
        Some(Field {
            center: p,
            x,
            y,
            tangent,
            scale,
            weights,
            rail,
        })
    }
    pub fn at(&self, pair: Pair, t: f64, u: f64) -> Result<Field> {
        self.field(pair, I::at(t), I::at(u))
            .context("Guide passes through the axis, reverses or has a singular tangent")
    }
    pub fn integral(&self, pair: Pair) -> Result<P3> {
        // Five point Gauss for the central estimate. A separate midpoint
        // enclosure below bounds its deviation even for non-polynomials.
        let mut out = [0.; 3];
        let half = (pair.t.1 - pair.t.0) / 2.;
        for (x, w) in [
            (0., 0.5688888888888889),
            (0.5384693101056831, 0.47862867049936647),
            (-0.5384693101056831, 0.47862867049936647),
            (0.906179845938664, 0.23692688505618908),
            (-0.906179845938664, 0.23692688505618908),
        ] {
            let t = val(pair.t) + half * x;
            let a = self.at(pair, t, pair.solve(t))?;
            out = add(out, mul(values(a.weights), half * w));
        }
        Ok(out)
    }
}
