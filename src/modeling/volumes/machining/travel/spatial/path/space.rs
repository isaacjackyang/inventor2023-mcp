//! Rotation-minimizing frames for genuinely nonplanar cubic spans.
//! Integrate in each de Casteljau interval, including zero-curvature points.
//! For v=C', a=v', q=v.v, the transport equation is q X'=(v x a) x X.
//! Its propagator is orthogonal, so the integrated residual bounds the
//! frame error without an exponential factor.
use super::*;
use select::norm;
const N: usize = 14;

struct Step {
    x: P3,
    y: P3,
    bend: P2,
    angle_error: f64,
    bend_error: f64,
}
fn advance(a: Basis, velocity: [P3; 3], low: f64, accel: f64, prior: f64) -> Option<Step> {
    let [v, b, d] = velocity;
    let w = mul(sub(b, v), 2.);
    let z = add(sub(d, b), sub(v, b));
    let end = unit(d).ok()?;
    let q = [
        dot(v, v),
        2. * dot(v, w),
        dot(w, w) + 2. * dot(v, z),
        2. * dot(w, z),
        dot(z, z),
    ];
    let rotation = [cross(v, w), mul(cross(v, z), 2.), cross(w, z)];
    // Power series for 1/sqrt(q), from 2 q f' + q' f = 0.
    let mut inv = [0.; N + 1];
    inv[0] = 1. / q[0].sqrt();
    for i in 1..=N {
        let sum = (1..=i.min(4))
            .map(|k| (2 * i - k) as f64 * q[k] * inv[i - k])
            .sum::<f64>();
        inv[i] = -sum / (2. * i as f64 * q[0]);
    }
    let mut square = [0.; 2 * N + 1];
    for (i, x) in inv.iter().enumerate() {
        for (j, y) in inv.iter().enumerate() {
            square[i + j] += x * y;
        }
    }
    let mut residual = [0.; 2 * N + 5];
    residual[0] = -1.;
    for (i, x) in square.iter().enumerate() {
        for (j, y) in q.iter().enumerate() {
            residual[i + j] += x * y;
        }
    }
    let inv_err = residual.iter().map(|x| x.abs()).sum::<f64>();
    if !inv_err.is_finite() || inv_err > 1e-11 {
        return None;
    }
    // The integral for an eccentric section also needs -X.a/sqrt(q).
    let axis = |start: P3| {
        let mut r = [[0.; 3]; N + 4];
        let mut last = start;
        let mut value = start;
        let mut integral = 0.;
        for i in 0..=N {
            if i > 0 {
                last = mul(r[i - 1], 1. / (i as f64 * q[0]));
                value = add(value, last);
                for (k, &c) in q.iter().enumerate() {
                    r[i - 1 + k] = sub(r[i - 1 + k], mul(last, i as f64 * c));
                }
            }
            for (k, &c) in rotation.iter().enumerate() {
                r[i + k] = add(r[i + k], cross(c, last));
            }
            let u = dot(w, last);
            let h = 2. * dot(z, last);
            for (j, &f) in inv.iter().enumerate() {
                integral -= f * (u / (i + j + 1) as f64 + h / (i + j + 2) as f64);
            }
        }
        let err = r
            .iter()
            .enumerate()
            .map(|(i, &p)| norm(p) / (i + 1) as f64)
            .sum::<f64>()
            / low.powi(2);
        (value, integral, err)
    };
    let (px, bx, dx) = axis(a.x);
    let (py, by, dy) = axis(a.y);
    let y = unit(cross(end, px)).ok()?;
    let x = unit(cross(y, end)).ok()?;
    let delta = (dx + norm(sub(px, x))).hypot(dy + norm(sub(py, y))) + 2e-14;
    if !delta.is_finite() || delta > 1e-11 {
        return None;
    }
    let angle_error = prior + delta;
    let bend_error = (angle_error + 2. * inv_err) * accel / low + 2e-14;
    Some(Step {
        x,
        y,
        bend: [bx, by],
        angle_error,
        bend_error,
    })
}

impl cubic::Sweep<'_> {
    pub(super) fn space(
        &mut self,
        start: Basis,
        control: [P3; 3],
        source: Option<&SplineRef>,
    ) -> Result<Basis> {
        let [b, c, d] = control;
        let curve = Cubic([start.c, b, c, d]);
        for p in curve.0 {
            check::coord(p)?;
        }
        ensure!(
            select::distance(b, start.c) > 1e-6
                && select::distance(c, d) > 1e-6
                && select::distance(start.c, d) > 1e-6,
            "Collapsed space cubic endpoint"
        );
        ensure!(
            select::distance(unit(sub(b, start.c))?, start.t) < 1e-9,
            "First 3D pole must follow the incoming tangent"
        );
        let [length, error] = curve.length()?;
        let leg = curve.as_leg(self.frame, start.y, length, 0., true, source)?;
        self.refine_space(curve, 0)?;
        let m = &mut self.motion;
        m.length += length;
        m.length_error += error;
        m.weight += length;
        m.path.push(leg);
        m.stations.last().copied().context("Missing 3D end frame")
    }

    fn refine_space(&mut self, curve: Cubic, depth: u32) -> Result<()> {
        ensure!(
            depth <= 22 && self.motion.stations.len() <= 2048,
            "Space cubic cusp, tight bend or over 2048 intervals"
        );
        let a = *self
            .motion
            .stations
            .last()
            .context("Missing 3D start frame")?;
        let (v, acc) = curve.derivatives();
        let min = v.iter().map(|&d| dot(d, a.t)).fold(f64::INFINITY, f64::min);
        let max = v.map(norm).into_iter().fold(0., f64::max);
        let accel = norm(acc[0]).max(norm(acc[1]));
        let low = min.max(1e-15);
        let omega = v
            .iter()
            .flat_map(|&p| acc.map(|q| norm(cross(p, q))))
            .fold(0., f64::max)
            / low.powi(2);
        let alpha = max * norm(sub(acc[1], acc[0])) / low.powi(2) + 2. * omega * accel / low;
        let second = accel + self.span * (alpha + omega * omega);
        let progress = min - self.span * omega;
        let step = if min > 1e-10
            && omega <= 0.1
            && progress > 0.
            && second / 8. <= self.tol.min(0.08 * progress)
        {
            advance(a, v, min, accel, self.motion.frame_error)
        } else {
            None
        };
        let Some(step) = step else {
            for part in curve.split() {
                self.refine_space(part, depth + 1)?;
            }
            return Ok(());
        };
        let b = Basis {
            c: curve.0[3],
            x: step.x,
            y: step.y,
            t: unit(v[2])?,
            scale: 1.,
        };
        let offset = self.span * step.angle_error;
        let pad = second / 8. + offset;
        ensure!(
            pad <= self.tol && pad <= 0.08 * progress,
            "Space curve accuracy limit reached"
        );
        let mut cell = Cell::new(a, b, [0., 1.], self.span, 0., 0.);
        cell.pad = pad;
        cell.bounds = Box3::from_points(&cell.pts, pad);
        ensure!(
            self.cells
                .iter()
                .rev()
                .skip(1)
                .all(|old| cell.separate(old)),
            "Space cubic sweep envelopes may intersect"
        );
        self.cells.push(cell);
        let m = &mut self.motion;
        m.deviations.push(Deviation {
            index: m.stations.len() - 1,
            axis: None,
            area_per_width: (second / 12. + offset) * (max + self.span * omega + 2. * offset),
        });
        m.frame_error = step.angle_error;
        m.pairing.error += self.span * step.bend_error;
        for (total, part) in m.bend.iter_mut().zip(step.bend) {
            *total += part;
        }
        m.sag = m.sag.max(pad);
        m.stations.push(b);
        Ok(())
    }
}
