//! Positive-weight cubic Bézier spans. Store Cartesian poles so distances
//! and the chord/control-polygon length bracket use the same units as lines.
use super::*;

#[derive(Clone, Copy)]
pub(super) struct Cubic {
    pub(super) poles: Polygon,
    weights: [f64; 4],
}

impl Cubic {
    pub(super) fn from_leg(start: P2, leg: &Leg) -> Result<Self> {
        let (b, c, d, mut weights) = match *leg {
            Leg::Cubic {
                control1_mm,
                control2_mm,
                end_mm,
            } => (control1_mm, control2_mm, end_mm, [1.; 4]),
            Leg::RationalCubic {
                control1_mm,
                control2_mm,
                end_mm,
                weights,
            } => (control1_mm, control2_mm, end_mm, weights),
            _ => bail!("Expected a cubic route segment"),
        };
        for p in [b, c, d] {
            check::coord(p)?;
        }
        ensure!(
            weights.iter().all(|w| (1e-9..=1e9).contains(w)),
            "Use finite positive cubic weights from 1e-9 through 1e9"
        );
        if weights.iter().all(|w| *w == weights[0]) {
            weights.fill(1.);
        }
        let curve = Self {
            poles: [start, b, c, d],
            weights,
        };
        ensure!(curve.bounds()[1] > EPS, "Degenerate cubic");
        Ok(curve)
    }

    pub(super) fn rational(self) -> bool {
        self.weights != [1.; 4]
    }

    pub(super) fn split(self, t: f64) -> [Self; 2] {
        // Project each homogeneous blend once. Interpolating from the
        // nearer pole retains small displacements even with unlike weights.
        let mix = |(p, w): (P2, f64), (q, v): (P2, f64)| {
            if w == v {
                return (lerp(p, q, t), w);
            }
            let (a, b) = ((1. - t) * w, t * v);
            let point = if a >= b {
                lerp(p, q, b / (a + b))
            } else {
                lerp(q, p, a / (a + b))
            };
            (point, a + b)
        };
        let [a, b, c, d] = std::array::from_fn(|i| (self.poles[i], self.weights[i]));
        let u = mix(a, b);
        let v = mix(b, c);
        let w = mix(c, d);
        let left = mix(u, v);
        let right = mix(v, w);
        let mid = mix(left, right);
        [[a, u, left, mid], [mid, right, w, d]].map(|net| Self {
            poles: net.map(|p| p.0),
            weights: net.map(|p| p.1),
        })
    }

    pub(super) fn bounds(self) -> [f64; 2] {
        // With positive weights every split inserts convex combinations
        // on polygon edges. Subdivision cannot increase polygon length.
        let [a, b, c, d] = self.poles;
        let lo = distance(a, d);
        [lo, lo.max(distance(a, b) + distance(b, c) + distance(c, d))]
    }

    // For C(t) = N(t)/W(t), these are the degree-four Bernstein controls
    // of (N'W - NW')/3. Use differences to avoid cancellation far from zero.
    fn velocity(self) -> [P2; 5] {
        let d = |i: usize, j: usize| -> P2 {
            let w = self.weights[i] * self.weights[j];
            std::array::from_fn(|k| (self.poles[j][k] - self.poles[i][k]) * w)
        };
        let (outer, inner) = (d(0, 3), d(1, 2));
        [
            d(0, 1),
            d(0, 2).map(|v| v / 2.),
            std::array::from_fn(|k| (outer[k] + 3. * inner[k]) / 6.),
            d(1, 3).map(|v| v / 2.),
            d(2, 3),
        ]
    }

    pub(super) fn direction(self, t: f64) -> P2 {
        let mut net = self.velocity();
        let t = if t > 0.5 {
            net.reverse();
            1. - t
        } else {
            t
        };
        for n in (1..5).rev() {
            for i in 0..n {
                net[i] = lerp(net[i], net[i + 1], t);
            }
        }
        net[0]
    }

    pub(super) fn regular(self) -> Result<()> {
        let mut net = self.velocity();
        // Divide out endpoint factors t and (1-t). Repeated endpoint
        // controls can give valid one-sided tangents. Interior zeros,
        // including even-multiplicity zeros, must still be rejected.
        let mut n = 4;
        while n > 0 && net[0] == [0.; 2] {
            for i in 0..n {
                net[i] = net[i + 1].map(|v| v * n as f64 / (i + 1) as f64);
            }
            n -= 1;
        }
        while n > 0 && net[n] == [0.; 2] {
            for (i, p) in net[..n].iter_mut().enumerate() {
                *p = p.map(|v| v * n as f64 / (n - i) as f64);
            }
            n -= 1;
        }
        let scale = net[..=n]
            .iter()
            .map(|p| p[0].hypot(p[1]))
            .fold(0., f64::max);
        certify(&net[..=n], scale * 1e-13, 0)
    }
}

// A signed coordinate on the entire control hull excludes the origin.
// Otherwise subdivide the derivative, independently of station spacing.
fn certify(net: &[P2], tol: f64, depth: u8) -> Result<()> {
    if (0..2).any(|k| net.iter().all(|p| p[k] > tol) || net.iter().all(|p| p[k] < -tol)) {
        return Ok(());
    }
    let n = net.len();
    ensure!(
        depth < 48 && n > 1 && [net[0], net[n - 1]].iter().all(|p| p[0].hypot(p[1]) > tol),
        "Undefined tangent at a stationary point or ill-conditioned rational cubic"
    );
    let mut left = [[0.; 2]; 5];
    let mut right = left;
    right[..n].copy_from_slice(net);
    for (i, p) in left[..n].iter_mut().enumerate() {
        *p = right[0];
        for j in 0..n - i - 1 {
            right[j] = lerp(right[j], right[j + 1], 0.5);
        }
    }
    certify(&left[..n], tol, depth + 1)?;
    certify(&right[..n], tol, depth + 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, SQRT_2};

    fn path([start_mm, control1_mm, control2_mm, end_mm]: Polygon, weights: [f64; 4]) -> Route {
        Route {
            start_mm,
            segments: vec![Leg::RationalCubic {
                control1_mm,
                control2_mm,
                end_mm,
                weights,
            }],
            locations: Locations::Equal { count: 9 },
        }
    }

    fn frames(path: &Route, sample: &Sample) -> Result<Value> {
        path.frames(sample, [0.; 3], [1., 0., 0.], [0., 1., 0.])
    }

    #[test]
    fn quarter_circle_stations_are_equidistant_and_tangents_are_radially_orthogonal() -> Result<()>
    {
        // Elevate the exact quadratic, then reparameterize by u = 2t/(1+t).
        // The halfway station is t = 1/3 rather than the parameter midpoint.
        let r = 200.;
        let c = r * SQRT_2 / (1. + SQRT_2);
        let k = (1. + SQRT_2) / 3.;
        let mut poles = [[r, 0.], [r, c], [c, r], [0., r]];
        let mut weights = [1., 2. * k, 4. * k, 8.];
        for reverse in [false, true] {
            let route = path(poles, weights);
            let sample = route.sample()?;
            let [lo, hi] = sample.length_bounds_mm;
            assert!(lo <= FRAC_PI_2 * r && hi >= FRAC_PI_2 * r && hi - lo <= EPS);
            let f = frames(&route, &sample)?;
            let sign = if reverse { -1. } else { 1. };
            let mid_t = if reverse { 2. / 3. } else { 1. / 3. };
            assert!((sample.parameters[4] - mid_t).abs() < 1e-8);
            for (i, &p) in sample.points_mm.iter().enumerate() {
                let j = if reverse { 8 - i } else { i };
                let (sin, cos) = (FRAC_PI_2 * j as f64 / 8.).sin_cos();
                assert!(distance(p, [r * cos, r * sin]) < EPS);
                let v: P3 = serde_json::from_value(f[i]["tangent"].clone())?;
                assert!(distance([v[0], v[1]], [-sign * sin, sign * cos]) < 1e-8);
            }
            poles.reverse();
            weights.reverse();
        }
        Ok(())
    }

    #[test]
    fn rational_speed_and_join_are_preserved_on_a_straight_span() -> Result<()> {
        let mut route: Route = serde_json::from_value(json!({
            "start_mm":[0,0],
            "segments":[
                {"kind":"rational_cubic","control1_mm":[10,0],"control2_mm":[20,0],
                 "end_mm":[30,0],"weights":[1,2,4,8]},
                {"kind":"line","end_mm":[60,0]}
            ],
            "locations":{"kind":"equal","count":5}
        }))?;
        let sample = route.sample()?;
        assert_eq!(sample.length_bounds_mm, [60.; 2]);
        assert!((sample.parameters[1] - 1. / 3.).abs() < 1e-12);
        assert!(distance(sample.points_mm[1], [15., 0.]) < 1e-10);
        assert_eq!(frames(&route, &sample)?[2]["tangent"], json!([1., 0., 0.]));
        route.segments[1] = Leg::Line { end_mm: [30., 30.] };
        assert!(
            frames(&route, &route.sample()?)
                .unwrap_err()
                .to_string()
                .contains("station 3")
        );
        Ok(())
    }

    #[test]
    fn stationary_point_between_stations_is_rejected_even_without_a_reversal() -> Result<()> {
        // x(u) = 4u^3 - 6u² + 3u, x'(u) = 3(2u-1)². With these
        // weights the double zero is t = 1/3. No station samples it.
        let weights = [1., 2., 4., 8.];
        let mut route = path([[0., 0.], [1., 0.], [0., 0.], [1., 0.]], weights);
        route.locations = Locations::Equal { count: 2 };
        assert!(
            frames(&route, &route.sample()?)
                .unwrap_err()
                .to_string()
                .contains("stationary")
        );
        let regular = path([[0., 0.], [1., 1.], [0., 2.], [1., 3.]], weights);
        frames(&regular, &regular.sample()?)?;
        let repeated = path([[0., 0.], [0., 0.], [8., 0.], [8., 0.]], weights);
        let f = frames(&repeated, &repeated.sample()?)?;
        assert_eq!(f[0]["tangent"], json!([1., 0., 0.]));
        assert_eq!(f[8]["tangent"], f[0]["tangent"]);
        Ok(())
    }

    #[test]
    fn reject_unsafe_weights_and_unresolvable_parameters() {
        let p = [[0., 0.], [1., 0.], [2., 0.], [3., 0.]];
        for w in [0., -1., 1e-10, 1e10, f64::NAN, f64::INFINITY] {
            assert!(path(p, [1., w, 1., 1.]).sample().is_err());
        }
        // A positive denominator alone cannot guarantee invertibility in
        // binary64. The last millimetre lies closer to 1 than one ulp.
        assert!(path(p, [1e9, 1e9, 1e9, 1e-9]).sample().is_err());
    }
}
