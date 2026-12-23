//! Exact rational or polynomial spans for the planar assembly guide sampler.
use super::*;

type GuideCubic = ([P3; 4], [f64; 4]);

fn elevate(net: &[P3], weights: &[f64]) -> Result<GuideCubic> {
    // Elevate homogeneous controls, then project the new poles. This also
    // preserves the native parameter on rational straight segments.
    let third = |i: usize, j: usize| {
        let (a, b) = (2. * weights[i], weights[j]);
        let p = std::array::from_fn(|k| (a * net[i][k] + b * net[j][k]) / (a + b));
        (p, (a + b) / 3.)
    };
    let at = |i: usize| (net[i], weights[i]);
    let spans = match net.len() {
        2 => [at(0), third(0, 1), third(1, 0), at(1)],
        3 => [at(0), third(1, 0), third(1, 2), at(2)],
        4 => [at(0), at(1), at(2), at(3)],
        _ => bail!("Expected a linear, quadratic or cubic guide span"),
    };
    Ok((spans.map(|p| p.0), spans.map(|p| p.1)))
}

impl SplineGeometry {
    /// Attach explicit guide-only weights to a previously audited, polynomial
    /// fixed spline. Never replace weights retained by the native curve.
    pub(in crate::modeling) fn apply_guide_weights(&mut self, weights: &[f64]) -> Result<()> {
        ensure!(
            self.weights.iter().all(|w| *w == self.weights[0]),
            "Native spline already has nonuniform weights. Omit fixed_weights"
        );
        ensure!(
            weights.len() == self.poles_mm.len(),
            "Provide one fixed weight per native pole"
        );
        self.weights.copy_from_slice(weights);
        Ok(())
    }

    /// One cubic in assembly millimetres per nonempty knot interval, in
    /// traversal order. Reverse the source first for an opposed traversal.
    pub(in crate::modeling) fn guide_cubics(&self) -> Result<Vec<GuideCubic>> {
        // curve() validates clamping, interior multiplicities and planarity.
        let mut c = self.curve()?;
        ensure!(
            !c.periodic && (2..=4).contains(&c.order),
            "Guide spline must be open, nonperiodic and degree 1 to 3"
        );
        check::distinct(c.poles[0], c.poles[c.count() - 1])
            .context("Guide spline requires distinct endpoints")?;
        // A common homogeneous scale cancels. Normalize before inserting
        // knots so rounding cannot introduce spurious weight differences.
        if c.weights.iter().all(|w| *w == c.weights[0]) {
            c.weights.fill(1.);
        }
        let degree = c.order - 1;
        let interior = &self.knots[c.order..c.count()];
        let groups: Vec<_> = interior.chunk_by(|a, b| a == b).collect();
        let spans = groups.len() + 1;
        let pole_count = spans * degree + 1;
        ensure!(
            spans <= 128 && pole_count <= 256,
            "Guide spline exceeds 128 route segments or 256 refined poles"
        );
        // At multiplicity degree, adjacent Bézier nets share exactly one
        // pole. Preserve every original knot, including very short spans.
        for group in groups {
            for _ in group.len()..degree {
                c = c.inserted(group[0])?;
            }
        }
        ensure!(c.count() == pole_count, "Unexpected refined guide topology");
        c.poles
            .windows(c.order)
            .zip(c.weights.windows(c.order))
            .step_by(degree)
            .map(|(net, weights)| elevate(net, weights))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spline(degree: usize, interior: &[f64]) -> SplineGeometry {
        let order = degree + 1;
        let n = order + interior.len();
        let mut knots = vec![-4.; order];
        knots.extend_from_slice(interior);
        knots.extend(std::iter::repeat_n(8., order));
        let poles_mm = (0..n)
            .map(|i| {
                let h = ((i * i + 2 * i) % 7) as f64;
                [7.5 * i as f64, 4. + 3. * h, -3. + 4. * h]
            })
            .collect();
        SplineGeometry {
            order: order as i32,
            poles_mm,
            knots,
            weights: vec![0.25; n],
            plane_normal: [0., 0.8, -0.6],
        }
    }

    fn bernstein([a, b, c, d]: [P3; 4], t: f64) -> P3 {
        let s = 1. - t;
        std::array::from_fn(|j| {
            s * s * s * a[j] + 3. * s * s * t * b[j] + 3. * s * t * t * c[j] + t * t * t * d[j]
        })
    }

    fn verify(shape: &SplineGeometry) -> Result<Vec<GuideCubic>> {
        let original = shape.curve()?;
        let spans: Vec<_> = original.knots.windows(2).filter(|w| w[0] < w[1]).collect();
        let cubics = shape.guide_cubics()?;
        assert_eq!(cubics.len(), spans.len());
        assert!(
            cubics
                .windows(2)
                .all(|w| w[0].0[3] == w[1].0[0] && w[0].1[3] == w[1].1[0])
        );
        for ((net, weights), span) in cubics.iter().zip(spans) {
            let weighted = std::array::from_fn(|i| net[i].map(|v| v * weights[i]));
            for i in 0..=16 {
                let t = f64::from(i) / 16.;
                let u = span[0] + t * (span[1] - span[0]);
                let expected = original.value(u)?;
                let w = bernstein(weights.map(|v| [v; 3]), t)[0];
                let actual = bernstein(weighted, t).map(|v| v / w);
                assert!(distance(actual, expected) < 1e-10, "at u={u}");
            }
        }
        Ok(cubics)
    }

    #[test]
    fn nonuniform_spans_match_de_boor_in_both_directions() -> Result<()> {
        for mut shape in [
            spline(1, &[]),
            spline(2, &[]),
            spline(3, &[]),
            spline(1, &[-3., 1., 5.]),
            spline(2, &[-3., 1., 1., 5.]),
            spline(3, &[-3., 1., 1., 5., 5., 5.]),
        ] {
            for weighted in [false, true] {
                if weighted {
                    for (i, w) in shape.weights.iter_mut().enumerate() {
                        *w = [0.125, 3., 1., 2.5][i % 4];
                    }
                }
                let forward = verify(&shape)?;
                shape.reverse();
                let reverse = verify(&shape)?;
                assert_eq!(forward.len(), reverse.len());
                for ((p, w), (q, v)) in forward.iter().zip(reverse.iter().rev()) {
                    for i in 0..4 {
                        assert!(distance(p[i], q[3 - i]) < 1e-10);
                        assert!((w[i] - v[3 - i]).abs() < 1e-12);
                    }
                }
            }
        }
        Ok(())
    }

    #[test]
    fn rejects_invalid_weights_closed_unclamped_and_high_degree() {
        let mut shape = spline(3, &[-1.]);
        shape.weights[2] = 0.;
        assert!(shape.guide_cubics().is_err());
        let mut shape = spline(2, &[1.]);
        shape.poles_mm[3] = shape.poles_mm[0];
        assert!(shape.guide_cubics().is_err());
        let mut shape = spline(3, &[1.]);
        shape.knots[0] = -5.;
        assert!(shape.guide_cubics().is_err());
        assert!(spline(4, &[]).guide_cubics().is_err());
    }

    #[test]
    fn fixed_guide_weights_precede_refinement_and_reverse_in_pole_order() -> Result<()> {
        let mut shape = spline(2, &[-2., 3.]);
        assert!(shape.apply_guide_weights(&[1.; 3]).is_err());
        let weights = [1., 2., 0.6, 1., 1.5];
        shape.apply_guide_weights(&weights)?;
        assert!(shape.apply_guide_weights(&[1.; 5]).is_err());
        let spans = verify(&shape)?;
        assert_eq!(spans.len(), 3);
        shape.reverse();
        let back = verify(&shape)?;
        for (front, reverse) in spans.iter().zip(back.iter().rev()) {
            for i in 0..4 {
                assert!((front.1[i] - reverse.1[3 - i]).abs() < 1e-12);
            }
        }
        Ok(())
    }

    #[test]
    fn limits_cover_both_route_size_and_knot_refinement() -> Result<()> {
        let knots: Vec<_> = (1..=128).map(|i| f64::from(i) / 64.).collect();
        assert_eq!(spline(1, &knots[..127]).guide_cubics()?.len(), 128);
        assert!(spline(1, &knots).guide_cubics().is_err());
        let full: Vec<_> = knots[..84].iter().flat_map(|&u| [u; 3]).collect();
        assert_eq!(spline(3, &full).guide_cubics()?.len(), 85);
        assert!(spline(3, &knots[..85]).guide_cubics().is_err());
        Ok(())
    }
}
