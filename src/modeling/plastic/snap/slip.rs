//! Sliding upper-corner contact in the directed Coulomb limit.
//! X points right and Y (deflection) down. The contact point acts on the
//! hook with signed horizontal force eta*N and downward normal force N.
//! Dimensionless arc length t, bending angle q and curvature K obey
//! q' = K, K' = lambda * (eta*sin(q) - cos(q)), lambda=N L²/EI.
//! The two unknowns are the normal force and the shoulder angle.
//! Integrate backward from the contact to preserve the exact tooth lever.
use super::*;

#[derive(Deserialize, JsonSchema, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum Direction {
    PositiveX,
    NegativeX,
}
request!(Sliding {
    /// Kinetic coefficient in [0,1]. Static sticking is not modeled.
    coefficient: f64,
    /// Keeper sliding direction relative to the tooth in hook coordinates.
    keeper_direction: Direction
});
impl Sliding {
    pub(super) fn signed_ratio(&self) -> Result<f64> {
        ensure!(
            (0.0..=1.).contains(&self.coefficient),
            "Sliding coefficient must be in [0,1]"
        );
        Ok(match self.keeper_direction {
            Direction::PositiveX => self.coefficient,
            Direction::NegativeX => -self.coefficient,
        })
    }
}

pub(super) struct State {
    pub span: f64,
    pub drop: f64,
    pub p: f64,
    pub load: f64,
    pub root: f64,
}

// Start at the rear shoulder, integrate in the direction of the root.
// The accumulated coordinates are positive span and drop, not position.
fn backward(eta: f64, h: f64, angle: f64, lambda: f64) -> [f64; 4] {
    let (s, c) = angle.sin_cos();
    let mut z = [0., 0., angle, lambda * h * (s + eta * c)];
    let rate = |v: [f64; 4]| {
        let (s, c) = v[2].sin_cos();
        [c, s, -v[3], lambda * (c - eta * s)]
    };
    let step = 1. / 192.;
    for _ in 0..192 {
        let offset =
            |k: [f64; 4], factor: f64| std::array::from_fn(|i| z[i] + step * factor * k[i]);
        let a = rate(z);
        let b = rate(offset(a, 0.5));
        let c = rate(offset(b, 0.5));
        let d = rate(offset(c, 1.));
        z = std::array::from_fn(|i| z[i] + step * (a[i] + 2. * b[i] + 2. * c[i] + d[i]) / 6.);
    }
    z
}

pub(super) fn solve(
    pair: &Pair,
    eta: f64,
    initial_angle: f64,
    initial_lambda: f64,
) -> Option<State> {
    let l = pair.length;
    let h = (pair.arm * 0.5 + pair.tooth) / l;
    let residual = |q: f64, n: f64| {
        let [_, y, root_angle, _] = backward(eta, h, q, n);
        [root_angle, y + h * (1. - q.cos()) - pair.engagement / l]
    };
    let mut q = initial_angle;
    let mut n = initial_lambda;
    for _ in 0..16 {
        let [u, v] = residual(q, n);
        if u.hypot(v) < 1e-13 {
            let [x, y, _, k] = backward(eta, h, q, n);
            let (s, c) = q.sin_cos();
            let tip = n * h * (s + eta * c);
            // |K'|<=A globally. The root starts horizontal, so
            // |theta(t)| <= k + A/2 < pi/4 keeps K' negative throughout.
            // Concavity then places the full angle above t*q>=0.
            let bound = n * eta.hypot(1.);
            if !(k > 0.
                && k + bound * 0.5 < 0.75
                && q > 0.
                && q < 0.6_f64.asin()
                && n > 0.
                && tip.abs().max(k) * pair.arm < 2. * l * (1. - 1e-9)
                && (k - n * (x + h * s + eta * (h - pair.engagement / l))).abs() < 1e-9)
            {
                return None;
            }
            return Some(State {
                span: x * l,
                drop: y * l,
                p: s,
                load: n / (l * l),
                root: k / l,
            });
        }
        let derivative = |dx: f64, dy: f64| {
            let a = residual(q + dx, n + dy);
            let b = residual(q - dx, n - dy);
            [
                (a[0] - b[0]) / (2. * (dx + dy)),
                (a[1] - b[1]) / (2. * (dx + dy)),
            ]
        };
        let [a, b] = derivative(1e-5, 0.);
        let [c, d] = derivative(0., 1e-5);
        let det = a * d - b * c;
        if !det.is_finite() || det.abs() < 1e-10 {
            return None;
        }
        q += (c * v - d * u) / det;
        n += (b * u - a * v) / det;
        if !(q > 0. && q < 0.75 && n > 0. && n < 1.5) {
            return None;
        }
    }
    None
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn sliding_reaction_matches_the_corner_moment_for_both_directions() -> Result<()> {
        let pair = Pair {
            arm: 3.,
            length: 26.,
            width: 8.,
            tooth: 2.5,
            flat: 2.,
            ramp: 7.,
            depth: 4.,
            engagement: 1.5,
            gap: 0.5,
        };
        for (direction, eta) in [(Direction::NegativeX, -0.25), (Direction::PositiveX, 0.25)] {
            let row = contact::solve_contact(
                &pair,
                UpperContact {
                    offset_mm: 1.,
                    youngs_modulus_mpa: Some(2000.),
                    sliding: Some(Sliding {
                        coefficient: 0.25,
                        keeper_direction: direction,
                    }),
                },
            )?;
            assert_eq!(row["status"], "single_upper_corner");
            let f = row["force_n"].as_f64().unwrap();
            let u = row["contact_point_mm"][0].as_f64().unwrap() - 6.;
            let m = row["root_curvature_per_mm"].as_f64().unwrap() * 36000.;
            assert!((m - f * (u + eta * 2.5)).abs() < 1e-7);
            assert!(
                (f * eta - row["sliding"]["reaction_on_hook_x_n"].as_f64().unwrap()).abs() < 1e-9
            );
            assert!((f - 8.97747575).abs() > 0.1);
        }
        Ok(())
    }
}
