//! Represent native ellipse arcs without replacing the sketch entity or
//! relying on Inventor to retain weights when creating a fixed spline.
use super::*;
use crate::modeling::freedom::arc_length;
use std::f64::consts::{FRAC_PI_2, TAU};

struct Ellipse {
    center: P2,
    axis: P2,
    a: f64,
    b: f64,
}

impl Ellipse {
    fn parameter(&self, p: P2) -> f64 {
        let [x, y] = [p[0] - self.center[0], p[1] - self.center[1]];
        let [u, v] = self.axis;
        ((u * y - v * x) / self.b).atan2((u * x + v * y) / self.a)
    }

    fn radial(&self, t: f64) -> P2 {
        let (s, c) = t.sin_cos();
        let [u, v] = self.axis;
        [
            u * self.a * c - v * self.b * s,
            v * self.a * c + u * self.b * s,
        ]
    }

    fn point(&self, t: f64) -> P2 {
        let r = self.radial(t);
        [self.center[0] + r[0], self.center[1] + r[1]]
    }

    fn spans(&self, start: f64, sweep: f64) -> Vec<route::Leg> {
        let n = (sweep.abs() / FRAC_PI_2).ceil() as usize;
        let step = sweep / n as f64;
        // The middle quadratic pole is the tangent intersection, with
        // weight w. Degree elevation in homogeneous coordinates cancels
        // the division by w in the middle pole's radial displacement.
        let w = (step * 0.5).cos();
        let den = 1. + 2. * w;
        (0..n)
            .map(|i| {
                let t = start + i as f64 * step;
                let mid = self.radial(t + step * 0.5);
                let control = |angle| {
                    let r = self.radial(angle);
                    std::array::from_fn(|k| self.center[k] + (r[k] + 2. * mid[k]) / den)
                };
                route::Leg::RationalCubic {
                    control1_mm: control(t),
                    control2_mm: control(t + step),
                    end_mm: self.point(t + step),
                    weights: [1., den / 3., den / 3., 1.],
                }
            })
            .collect()
    }
}

pub(super) fn read(
    entity: &Obj,
    frame: &Frame,
    center: P2,
    start: P2,
    end: P2,
    reverse: bool,
) -> Result<Vec<route::Leg>> {
    ensure!(
        !entity.flag("Reference")?,
        "Use a native elliptical arc without projections"
    );
    let axis = entity.obj("MajorAxisVector")?;
    let oval = Ellipse {
        center,
        axis: [axis.number("X")?, axis.number("Y")?],
        a: entity.number("MajorRadius")? * 10.,
        b: entity.number("MinorRadius")? * 10.,
    };
    // The sketch entity reports polar angles. Its 2D geometry reports
    // ellipse parameters, which are needed for the conic construction.
    let sweep = entity.obj("Geometry")?.number("SweepAngle")? * if reverse { -1. } else { 1. };
    ensure!(
        oval.a.is_finite()
            && oval.a >= oval.b
            && oval.b > EPS
            && (oval.axis[0].hypot(oval.axis[1]) - 1.).abs() < 1e-9
            && sweep.abs() > 0.
            && sweep.abs() < TAU,
        "Invalid elliptical guide axes or sweep"
    );
    let t = oval.parameter(start);
    let len = arc_length(oval.a, oval.b, t, sweep);
    let g = entity.obj("Geometry3d")?;
    let endpoints = if reverse { [end, start] } else { [start, end] };
    ensure!(
        separation(oval.point(t), start) < EPS
            && separation(oval.point(t + sweep), end) < EPS
            && (len - entity.number("Length")? * 10.).abs() < 1e-5 + len * 1e-8
            && select::distance(frame.world(center), xyz(&g.obj("Center")?)?) < EPS
            && select::distance(frame.world(endpoints[0]), xyz(&g.obj("StartPoint")?)?) < EPS
            && select::distance(frame.world(endpoints[1]), xyz(&g.obj("EndPoint")?)?) < EPS,
        "Elliptical guide center, endpoints or length disagree with native geometry"
    );
    Ok(oval.spans(t, sweep))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotated_ellipse_crossing_zero_has_equal_lengths_and_opposite_tangents() -> Result<()> {
        let oval = Ellipse {
            center: [5., -20.],
            axis: [0.6, 0.8],
            a: 31.,
            b: 12.,
        };
        for sweep in [0.6, 2.6, 4.1, 5.7] {
            let t = -0.37;
            let run = |angle, span| {
                let p = route::Route {
                    start_mm: oval.point(angle),
                    segments: oval.spans(angle, span),
                    locations: route::Locations::Equal { count: 9 },
                };
                let frame = Frame {
                    origin: [p.start_mm[0], p.start_mm[1], 0.],
                    x: [1., 0., 0.],
                    y: [0., 1., 0.],
                    z: [0., 0., 1.],
                };
                evaluate(&p, &frame, Value::Null)
            };
            let f = run(t, sweep)?;
            let r = run(t + sweep, -sweep)?;
            assert!(
                (f.report["sample"]["length_mm"].as_f64().unwrap()
                    - arc_length(oval.a, oval.b, t, sweep))
                .abs()
                    < 1e-6
            );
            for i in 0..9 {
                assert!(select::distance(f.points[i], r.points[8 - i]) < 2e-6);
                let tangent = |s: &Resolved, k: usize| {
                    serde_json::from_value::<P3>(s.report["frames"][k]["tangent"].clone())
                };
                assert!(select::norm(add(tangent(&f, i)?, tangent(&r, 8 - i)?)) < 1e-6);
            }
        }
        Ok(())
    }
}
