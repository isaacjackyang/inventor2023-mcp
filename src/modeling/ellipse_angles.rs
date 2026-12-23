//! The solver uses (a cos t, b sin t). Inventor 2023 SketchEllipticalArcs.Add
//! takes the polar angle of that point in the ellipse's major-axis frame.
use std::f64::consts::TAU;

/// Convert both endpoints to native CCW order. Converting the
/// sweep as a direction on its own only works for special start positions.
pub(super) fn sketch_angles(a: f64, b: f64, start: f64, sweep: f64) -> (f64, f64) {
    let (start, sweep) = if sweep < 0. {
        (start + sweep, -sweep)
    } else {
        (start, sweep)
    };
    let polar = |t: f64| (b * t.sin()).atan2(a * t.cos());
    let angle = polar(start);
    (
        angle.rem_euclid(TAU),
        (polar(start + sweep) - angle).rem_euclid(TAU),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn linked_band_endpoints() {
        let t = 0.8_f64.atan2(0.6);
        let (start, span) = sketch_angles(20., 10., t, PI - 2. * t);
        let expected = 8_f64.atan2(12.);
        assert!((start - expected).abs() < 1e-14);
        assert!((span - (PI - 2. * expected)).abs() < 1e-14);
    }

    #[test]
    fn ccw_quadrants_branch_cuts_and_long_spans() {
        for b in [0.1, 4.5, 20.] {
            for start in [-1.3, 0., 1., 3.1, 4., 6.2] {
                for sweep in [0.01, 0.3, 2., PI, 5., TAU - 0.01] {
                    let (a, s) = sketch_angles(20., b, start, sweep);
                    let (rev, len) = sketch_angles(20., b, start + sweep, -sweep);
                    assert!((rev - a).sin().abs() < 1e-10 && (len - s).abs() < 1e-10);
                    assert!((0.0..TAU).contains(&a) && s > 0. && s < TAU);
                    assert_eq!(s > PI + 1e-10, sweep > PI + 1e-10);
                    for (t, p) in [(start, a), (start + sweep, a + s)] {
                        let (x, y) = (20. * t.cos(), b * t.sin());
                        let r = 1. / (p.cos() / 20.).hypot(p.sin() / b);
                        assert!((x - r * p.cos()).hypot(y - r * p.sin()) < 1e-10);
                    }
                }
            }
        }
    }
}
