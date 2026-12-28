//! Independent audit of trimmed circular subdivisions. Recover one arc from
//! its chord and arc-length midpoint, then check all of it against the native
//! support and directed traversal before accepting its face stamp.
use super::*;
use cage::cross;
use select::norm;
use std::f64::consts::TAU;

fn scale(v: P3, s: f64) -> P3 {
    v.map(|x| x * s)
}

// For a circular segment the chord points along the tangent at its arc
// midpoint, even for sweeps greater than π. In that local frame the half
// angle is 2*atan2(sagitta, half_chord). Evaluate about the midpoint to
// avoid subtracting two large radii for a shallow arc.
pub(super) fn samples([a, m, b]: [P3; 3]) -> Result<[P3; 9]> {
    for p in [a, m, b] {
        check::coord(p)?;
    }
    let d = distance(a, b) * 0.5;
    ensure!(2. * d > EPS, "Collapsed circular piece");
    let tangent = unit(sub(b, a))?;
    let offset = std::array::from_fn(|i| m[i] - (a[i] + b[i]) * 0.5);
    let skew = dot(offset, tangent);
    ensure!(skew.abs() <= EPS, "Asymmetric arc midpoint");
    let radial = sub(offset, scale(tangent, skew));
    let h = norm(radial);
    ensure!(h > 0., "Collinear circular piece");
    let radius = 0.5 * (h + d * d / h);
    ensure!(
        radius.is_finite() && radius > EPS,
        "Invalid circular piece radius"
    );
    let half = 2. * h.atan2(d);
    let mut row = [m; 9];
    for (i, p) in row.iter_mut().enumerate() {
        let t = (i as f64 - 4.) * 0.25 * half;
        let x = radius * t.sin();
        let y = -2. * radius * (0.5 * t).sin().powi(2);
        *p = std::array::from_fn(|k| m[k] + x * tangent[k] + y * (radial[k] / h));
        check::coord(*p)?;
    }
    ensure!(
        distance(row[0], a) <= EPS && distance(row[8], b) <= EPS,
        "Inconsistent circular bounds"
    );
    row[0] = a;
    row[8] = b;
    Ok(row)
}

struct Source {
    center: P3,
    normal: P3,
    radius: f64,
    length: f64,
    ends: Option<[P3; 2]>,
}

impl Source {
    fn radial(&self, p: P3) -> Result<P3> {
        check::coord(p)?;
        let u = sub(p, self.center);
        let ray = unit(sub(u, scale(self.normal, dot(self.normal, u))))?;
        ensure!(
            distance(u, scale(ray, self.radius)) <= EPS,
            "Arc point leaves the source circle"
        );
        Ok(ray)
    }
    fn at(&self, u: P3, v: P3, t: f64) -> P3 {
        let (sin, cos) = t.sin_cos();
        std::array::from_fn(|i| self.center[i] + self.radius * (cos * u[i] + sin * v[i]))
    }

    fn predict(&self, native: &[P3], points: &[P3], mids: &[P3]) -> Result<Vec<EdgeStamp>> {
        ensure!(
            native.len() == 9
                && (3..=513).contains(&points.len())
                && mids.len() == points.len() - 1,
            "Missing native arc samples or segment midpoints"
        );
        check::coord(self.center)?;
        ensure!(
            self.radius.is_finite()
                && self.radius > EPS
                && self.length.is_finite()
                && self.length > EPS,
            "Invalid native circle dimensions"
        );
        let start = points[0];
        let end = points[points.len() - 1];
        let sweep = if let Some([a, b]) = self.ends {
            ensure!(
                distance(a, b) > EPS
                    && distance(start, a) <= EPS
                    && distance(end, b) <= EPS
                    && self.length < self.radius * TAU,
                "Arc endpoints or extent differ from the native trim"
            );
            self.length / self.radius
        } else {
            ensure!(
                distance(start, end) <= EPS && (self.length - self.radius * TAU).abs() <= EPS,
                "A split full circle must close and cover exactly one turn"
            );
            TAU
        };

        // The CAD normal, evaluator parameter order and native vertex order
        // are independent. Determine traversal from the first *piece*. A
        // closed circle can start at any cut rather than its evaluator seam.
        let u = self.radial(start)?;
        let sense = dot(
            cross(self.normal, sub(mids[0], self.center)),
            sub(points[1], start),
        );
        ensure!(
            sense.is_finite() && sense != 0.,
            "Ambiguous circular traversal"
        );
        let axis = scale(self.normal, sense.signum());
        let v = cross(axis, u);
        let origin = if self.ends.is_some() {
            u
        } else {
            self.radial(native[0])?
        };
        let tangent = cross(axis, origin);
        let matches_native = |reverse: bool| {
            (0..=8).all(|i| {
                let p = self.at(origin, tangent, sweep * i as f64 / 8.);
                distance(native[if reverse { 8 - i } else { i }], p) <= EPS
            })
        };
        ensure!(
            matches_native(false) || matches_native(true),
            "Circular traversal differs from native samples"
        );

        let mut offset = 0.;
        let mut stamps = Vec::with_capacity(mids.len());
        for (i, &mid) in mids.iter().enumerate() {
            let b = points[i + 1];
            let ray = self.radial(b)?;
            let next = if i + 1 == mids.len() {
                sweep
            } else {
                dot(v, ray).atan2(dot(u, ray)).rem_euclid(TAU)
            };
            let span = next - offset;
            ensure!(
                span * self.radius > EPS && next <= sweep,
                "Circular pieces overlap or exceed the source"
            );
            let predicted = samples([points[i], mid, b])?;
            for (k, p) in predicted.iter().enumerate() {
                let actual = self.at(u, v, offset + span * k as f64 / 8.);
                ensure!(
                    distance(*p, actual) <= EPS,
                    "Circular piece differs from the source trim"
                );
            }
            stamps.push(sample_stamp(5125, predicted, quantize));
            offset = next;
        }
        Ok(stamps)
    }
}

pub(super) fn subdivide(
    edge: &Obj,
    kind: i32,
    points: &[P3],
    mids: &[P3],
) -> Result<Vec<EdgeStamp>> {
    let (center, normal, radius) = circle(edge)?;
    let eval = edge.obj("Evaluator")?;
    let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
    let length = eval.length_mm(lo, hi)?;
    let ends = match kind {
        5124 => None,
        5125 => {
            let vertex = |key| xyz(&edge.obj(key)?.obj("Point")?);
            Some([vertex("StartVertex")?, vertex("StopVertex")?])
        }
        _ => bail!("Expected native circular geometry"),
    };
    Source {
        center,
        normal,
        radius,
        length,
        ends,
    }
    .predict(&eval.edge_samples(8)?, points, mids)
}

#[cfg(test)]
mod tests {
    use super::*;

    // An independently parameterized, tilted circle and native sampler.
    fn point(degrees: f64) -> P3 {
        let (s, c) = degrees.to_radians().sin_cos();
        [1. + 4.8 * c, -2. + 3.6 * c, 3. + 6. * s]
    }
    fn trace(start: f64, end: f64) -> [P3; 9] {
        std::array::from_fn(|i| point(start + (end - start) * i as f64 / 8.))
    }
    fn source(start: f64, end: f64) -> Source {
        let sweep = (end - start).abs();
        Source {
            center: [1., -2., 3.],
            normal: [0.6, -0.8, 0.],
            radius: 6.,
            length: 6. * sweep.to_radians(),
            ends: (sweep < 360.).then_some([point(start), point(end)]),
        }
    }

    #[test]
    fn midpoint_reconstructs_native_samples_for_shallow_and_reflex_arcs() -> Result<()> {
        for span in [
            0.01, 45., 120., 180., 240., 359.9, -0.02, -90., -180., -270.,
        ] {
            let [a, _, _, _, mid, _, _, _, b] = trace(310., 310. + span);
            let row = samples([a, mid, b])?;
            for (p, q) in row.into_iter().zip(trace(310., 310. + span)) {
                assert!(distance(p, q) < 1e-8, "{span}");
            }
            assert_eq!(
                sample_stamp(5125, row, quantize),
                sample_stamp(5125, samples([b, mid, a])?, quantize)
            );
        }
        Ok(())
    }

    #[test]
    fn full_circle_ignores_parameter_seam_and_keeps_complementary_shapes() -> Result<()> {
        let mut support = source(0., 360.);
        for [s, t, e] in [[30., 150., 390.], [30., -210., -330.], [270., 450., 630.]] {
            let pieces = support.predict(
                &trace(42., -318.),
                &[point(s), point(t), point(e)],
                &[point((s + t) / 2.), point((t + e) / 2.)],
            )?;
            assert_eq!(
                pieces,
                vec![
                    sample_stamp(5125, trace(s, t), quantize),
                    sample_stamp(5125, trace(t, e), quantize)
                ]
            );
            assert_ne!(pieces[0], pieces[1]);
            support.normal = scale(support.normal, -1.);
        }
        Ok(())
    }

    #[test]
    fn staggered_cut_preserves_vertex_order_with_reversed_evaluator_and_axis() -> Result<()> {
        let mut support = source(270., 450.);
        let mut points = [point(270.), point(360.), point(450.)];
        let mut mids = [point(315.), point(405.)];
        let native = trace(450., 270.);
        let mut pieces = support.predict(&native, &points, &mids)?;
        support.normal = scale(support.normal, -1.);
        assert_eq!(pieces, support.predict(&native, &points, &mids)?);
        points.reverse();
        mids.reverse();
        assert!(support.predict(&native, &points, &mids).is_err());
        support.ends = Some([points[0], points[2]]);
        pieces.reverse();
        assert_eq!(pieces, support.predict(&native, &points, &mids)?);
        Ok(())
    }

    #[test]
    fn reject_wrong_native_span_complementary_half_arc_and_moved_cut() {
        let native = trace(0., 180.);
        let support = source(0., 180.);
        let points = [point(0.), point(90.), point(180.)];
        let mids = [point(45.), point(135.)];
        assert!(support.predict(&trace(0., -180.), &points, &mids).is_err());
        assert!(
            support
                .predict(&native, &points, &[point(225.), mids[1]])
                .is_err()
        );
        let mut moved = points;
        moved[1][2] += 3. * EPS;
        assert!(support.predict(&native, &moved, &mids).is_err());
        let mut shorter = support;
        shorter.length -= 0.01;
        assert!(shorter.predict(&native, &points, &mids).is_err());
    }

    #[test]
    fn reject_double_traversal_and_missing_portions_of_closed_arc() {
        let mut ring = source(0., 360.);
        let native = trace(60., 420.);
        let points = [point(0.), point(180.), point(360.)];
        let mids = [point(90.), point(270.)];
        assert!(ring.predict(&native, &points, &[mids[0], mids[0]]).is_err());
        assert!(ring.predict(&native, &points, &mids[..1]).is_err());
        assert!(
            ring.predict(&native, &[points[0], points[1], point(340.)], &mids)
                .is_err()
        );
        assert!(
            ring.predict(
                &native,
                &[points[0], points[1], points[0], points[1], points[0]],
                &[mids[0], mids[1], mids[0], mids[1]]
            )
            .is_err()
        );
        ring.length -= 3. * EPS;
        assert!(ring.predict(&native, &points, &mids).is_err());
    }

    #[test]
    fn free_arc_hash_binds_midpoint_and_distinguishes_complements() -> Result<()> {
        let [a, m, b, q] = [point(0.), point(90.), point(180.), point(270.)];
        let upper = split_boundary(&[], &[], &[[a, m, b]])?;
        assert_eq!(upper, split_boundary(&[], &[], &[[b, m, a]])?);
        assert_ne!(upper, split_boundary(&[], &[], &[[a, q, b]])?);
        let mut off = m;
        off[2] += EPS * 0.5;
        assert_ne!(upper, split_boundary(&[], &[], &[[a, off, b]])?);
        assert_ne!(upper, split_boundary(&[], &[[a, b]], &[])?);
        assert!(samples([a, m, a]).is_err());
        assert!(samples([[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]]).is_err());
        assert!(samples([a, [f64::NAN, 0., 0.], b]).is_err());
        Ok(())
    }
}
