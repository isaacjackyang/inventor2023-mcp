//! Arc-length table for rational segments. Integrate separately on each
//! non-empty knot span so a corner never shares its two one-sided speeds.
use super::*;
#[derive(Clone, Copy)]
struct Cell {
    span: usize,
    lo: f64,
    hi: f64,
    offset: f64,
    length: f64,
}
pub(super) struct Table<'a, const N: usize> {
    curve: &'a Curve<N>,
    cells: Vec<Cell>,
    pub(super) total: f64,
}
impl<const N: usize> Curve<N> {
    // At the penultimate de Boor level the homogeneous derivative with
    // respect to the local span fraction equals degree * (right - left).
    pub(super) fn span_sample(&self, i: usize, x: f64) -> (P3, P3) {
        let p = self.order - 1;
        let knots = &self.knots;
        let h = knots[i + 1] - knots[i];
        let mut d = [[0.; 4]; 16];
        for (j, q) in d[..=p].iter_mut().enumerate() {
            let index = i - p + j;
            q[3] = self.weights[index];
            for (v, t) in q[..N].iter_mut().zip(self.poles[index]) {
                *v = t * self.weights[index];
            }
        }
        for level in 1..p {
            for j in (level..=p).rev() {
                let k = i - p + j;
                let t =
                    ((knots[i] - knots[k]) + x * h) / (knots[k + self.order - level] - knots[k]);
                d[j] = std::array::from_fn(|axis| (1. - t) * d[j - 1][axis] + t * d[j][axis]);
            }
        }
        let (l, r) = (d[p - 1], d[p]);
        let w = (1. - x) * l[3] + x * r[3];
        let point = std::array::from_fn(|j| ((1. - x) * l[j] + x * r[j]) / w);
        let tangent = std::array::from_fn(|j| p as f64 * (r[j] * l[3] - l[j] * r[3]) / (w * w));
        (point, tangent)
    }
    fn speed(&self, i: usize, x: f64) -> f64 {
        norm(self.span_sample(i, x).1)
    }
}
impl<'a, const N: usize> Table<'a, N> {
    pub(super) fn build(curve: &'a Curve<N>) -> Result<Self> {
        let mut table = Self {
            curve,
            cells: vec![],
            total: 0.,
        };
        for i in curve.order - 1..curve.poles.len() {
            if curve.knots[i] < curve.knots[i + 1] {
                let y = [0., 0.5, 1.].map(|t| curve.speed(i, t));
                table.divide(i, 0., 1., y, 0)?;
            }
        }
        ensure!(
            table.total > 1e-6 && table.total.is_finite(),
            "Invalid integrated arc length"
        );
        Ok(table)
    }
    fn divide(&mut self, i: usize, a: f64, b: f64, y: [f64; 3], depth: usize) -> Result<()> {
        let h = b - a;
        let m = a + h * 0.5;
        let u = self.curve.speed(i, a + h * 0.25);
        let v = self.curve.speed(i, a + h * 0.75);
        let coarse = h * (y[0] + 4. * y[1] + y[2]) / 6.;
        let fine = h * (y[0] + 4. * u + 2. * y[1] + 4. * v + y[2]) / 12.;
        let correction = (fine - coarse) / 15.;
        if depth >= 2 && correction.abs() <= 1e-10 * h + 2e-11 * fine {
            ensure!(
                self.cells.len() < 131072,
                "Arc length integration budget exceeded"
            );
            let length = fine + correction;
            self.cells.push(Cell {
                span: i,
                lo: a,
                hi: b,
                offset: self.total,
                length,
            });
            self.total += length;
        } else {
            ensure!(depth < 34, "Unresolved rational speed near knot span {i}");
            self.divide(i, a, m, [y[0], u, y[1]], depth + 1)?;
            self.divide(i, m, b, [y[1], v, y[2]], depth + 1)?;
        }
        Ok(())
    }
    fn end(&self, c: Cell) -> f64 {
        let k = &self.curve.knots;
        if c.hi == 1. {
            k[c.span + 1]
        } else {
            k[c.span] + (k[c.span + 1] - k[c.span]) * c.hi
        }
    }
    fn partial(&self, c: Cell, x: f64) -> f64 {
        if x <= c.lo {
            return 0.;
        }
        if x >= c.hi {
            return c.length;
        }
        // Two-panel Richardson-corrected Simpson rule (Boole's rule).
        let h = x - c.lo;
        [7., 32., 12., 32., 7.]
            .into_iter()
            .enumerate()
            .map(|(i, w)| w * self.curve.speed(c.span, c.lo + h * (i as f64 / 4.)))
            .sum::<f64>()
            * h
            / 90.
    }
    pub(super) fn at(&self, t: f64) -> f64 {
        let i = self.cells.partition_point(|&c| self.end(c) <= t);
        let Some(&c) = self.cells.get(i) else {
            return self.total;
        };
        let k = &self.curve.knots;
        c.offset + self.partial(c, (t - k[c.span]) / (k[c.span + 1] - k[c.span]))
    }
    pub(super) fn invert(&self, s: f64) -> Result<f64> {
        let i = self.cells.partition_point(|c| c.offset + c.length < s);
        let c = *self.cells.get(i).context("Arc station outside curve")?;
        let (mut a, mut b) = (c.lo, c.hi);
        for _ in 0..54 {
            let m = (a + b) * 0.5;
            if c.offset + self.partial(c, m) < s {
                a = m
            } else {
                b = m
            }
        }
        let k = &self.curve.knots;
        let t = k[c.span] + (k[c.span + 1] - k[c.span]) * ((a + b) * 0.5);
        ensure!(
            (self.at(t) - s).abs() <= 1e-8 + 1e-10 * self.total,
            "Arc station lost parameter precision"
        );
        Ok(t)
    }
    pub(super) fn annotate(&self, report: &mut Value) -> Result<()> {
        report["native_length_mm"] = report["length_mm"].clone();
        report["length_mm"] = json!(self.total);
        report["length_method"] = json!("integrated_rational_derivative");
        for sample in report["samples"]
            .as_array_mut()
            .context("Missing geometry samples")?
        {
            let t = sample["parameter"]
                .as_f64()
                .context("Missing sample parameter")?;
            sample["native_distance_mm"] = sample["distance_mm"].clone();
            sample["distance_mm"] = json!(self.at(t));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn high_weight_polyline_stations() -> Result<()> {
        let c = Curve::expand(
            2,
            &[[0., 0.], [3., 4.], [6., 4.]],
            &[1., 1., 2., 5., 5.],
            Some(&[1., 200., 3.]),
            false,
        )?;
        let map = Table::build(&c)?;
        assert!((map.total - 8.).abs() < 1e-9);
        for (s, p) in [(2.5, [1.5, 2., 0.]), (5., [3., 4., 0.]), (7., [5., 4., 0.])] {
            assert!(distance(c.value(map.invert(s)?)?, p) < 1e-9);
        }
        Ok(())
    }
    #[test]
    fn rational_quadrant_by_length() -> Result<()> {
        let c = Curve::expand(
            3,
            &[[10., 0.], [10., 10.], [0., 10.]],
            &[0., 0., 0., 1., 1., 1.],
            Some(&[1., std::f64::consts::FRAC_1_SQRT_2, 1.]),
            false,
        )?;
        let map = Table::build(&c)?;
        assert!((map.total - 5. * std::f64::consts::PI).abs() < 1e-9);
        for i in 1..=60 {
            let s = i as f64 * map.total / 60.;
            let t = map.invert(s)?;
            assert!(
                distance(
                    c.value(t)?,
                    [10. * (s / 10.).cos(), 10. * (s / 10.).sin(), 0.]
                ) < 1e-9
            );
        }
        Ok(())
    }
}
