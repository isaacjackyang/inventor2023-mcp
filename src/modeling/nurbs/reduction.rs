//! Inverse of one homogeneous knot insertion. Solve only the affected band,
//! including cyclic indices. Certify the result on the original basis.
use super::*;
type H = [f64; 4];

// Each row blends adjacent unknowns. QR by Givens rotations avoids the
// divisions by tiny alpha or 1-alpha in one-sided inverse recurrences.
fn solve(rows: &mut [[f64; 16]], rhs: &mut [H]) -> Result<()> {
    let n = rows.len() - 1;
    for i in 0..n {
        let (a, b) = (rows[i][i], rows[i + 1][i]);
        let r = a.hypot(b);
        ensure!(r > 1e-12, "Ill-conditioned inverse insertion");
        let (c, s) = (a / r, b / r);
        let rotate = |u: &mut [f64], v: &mut [f64]| {
            for (x, y) in u.iter_mut().zip(v) {
                (*x, *y) = (c * *x + s * *y, c * *y - s * *x);
            }
        };
        let (top, tail) = rows.split_at_mut(i + 1);
        rotate(&mut top[i][i..n], &mut tail[0][i..n]);
        let (top, tail) = rhs.split_at_mut(i + 1);
        rotate(&mut top[i], &mut tail[0]);
    }
    for i in (0..n).rev() {
        let (top, tail) = rhs.split_at_mut(i + 1);
        for (d, x) in top[i].iter_mut().enumerate() {
            let sum = rows[i][i + 1..n]
                .iter()
                .zip(tail.iter())
                .map(|(a, y)| a * y[d])
                .sum::<f64>();
            *x = (*x - sum) / rows[i][i];
        }
    }
    Ok(())
}

impl<const N: usize> Curve<N> {
    // The product of two positive rational denominators expands in
    // nonnegative B_i B_j. Group (i,j) and (j,i) to bound the norm of
    // the numerator by the same weighted sum of coefficient norms.
    pub(super) fn same_basis_bound(&self, q: &Self) -> Result<f64> {
        ensure!(
            self.order == q.order && self.knots == q.knots && self.poles.len() == q.poles.len(),
            "Incompatible knot bases"
        );
        let mut bound = 0f64;
        for i in 0..self.poles.len() {
            for j in i..(i + self.order).min(self.poles.len()) {
                if self.knots[j] >= self.knots[i + self.order] {
                    continue;
                }
                let a = self.weights[i] * q.weights[j];
                let b = self.weights[j] * q.weights[i];
                // Differences form first so distant coordinates cancel
                // exactly for equal weights and identical control polygons.
                let d = (0..N)
                    .map(|k| {
                        let x = self.poles[i][k] - q.poles[j][k];
                        let y = self.poles[j][k] - q.poles[i][k];
                        ((a * x + b * y) / (a + b)).powi(2)
                    })
                    .sum::<f64>()
                    .sqrt();
                ensure!(d.is_finite(), "Invalid removal residual");
                bound = bound.max(d);
            }
        }
        Ok(bound)
    }

    pub(super) fn reduced(&self, index: usize, tolerance: f64) -> Result<(Self, Option<Value>)> {
        ensure!(
            (1e-9..=1e6).contains(&tolerance),
            "Use a knot removal tolerance in [1e-9,1e6] mm"
        );
        let n = self.count() - 1;
        let p = self.order - 1;
        ensure!(
            n >= self.order && (!self.periodic || n >= 3),
            "Too few remaining poles"
        );
        let mut knots = self.breaks().to_vec();
        let lo = if self.periodic { 1 } else { self.order };
        ensure!(
            index > lo && index <= knots.len() - lo,
            "Remove an interior knot by compact 1-based index"
        );
        let u = knots.remove(index - 1);
        let period = knots[n] - knots[0];
        let full = if self.periodic {
            knots[n - p..n]
                .iter()
                .map(|t| t - period)
                .chain(knots.iter().copied())
                .chain(knots[1..=p].iter().map(|t| t + period))
                .collect::<Vec<_>>()
        } else {
            knots.clone()
        };
        let k = full.partition_point(|x| *x <= u) - 1;
        let s = k + 1 - full.partition_point(|x| *x < u);
        let (l, r) = (k - p, k - s);
        let mut out = vec![[0.; 4]; n];
        let homogeneous = |j: usize| {
            let i = j % (n + 1);
            let w = self.weights[i];
            let mut z = [0., 0., 0., w];
            for (d, v) in z[..N].iter_mut().zip(self.poles[i]) {
                *d = v * w;
            }
            z
        };
        let begin = if self.periodic { l } else { 0 };
        for j in begin..begin + n {
            if j <= l || j >= r {
                out[j % n] = homogeneous(if j <= l { j } else { j + 1 });
            }
        }
        let mut rows = vec![[0.; 16]; r - l];
        let mut rhs = vec![[0.; 4]; r - l];
        for j in l + 1..=r {
            let i = j - l - 1;
            let t = (u - full[j]) / (full[j + p] - full[j]);
            ensure!(t > 0. && t < 1., "Insufficient knot precision");
            rhs[i] = homogeneous(j);
            for (pole, factor) in [(j - 1, 1. - t), (j, t)] {
                if pole == l || pole == r {
                    for d in 0..4 {
                        rhs[i][d] -= factor * out[pole % n][d];
                    }
                } else {
                    rows[i][pole - l - 1] = factor;
                }
            }
        }
        solve(&mut rows, &mut rhs)?;
        for j in l + 1..r {
            out[j % n] = rhs[j - l - 1];
        }
        let weights: Vec<_> = out.iter().map(|h| h[3]).collect();
        ensure!(
            weights.iter().all(|w| (1e-9..=1e9).contains(w)),
            "Removal produced an invalid weight"
        );
        let poles: Vec<_> = out
            .iter()
            .map(|h| std::array::from_fn(|i| h[i] / h[3]))
            .collect();
        let result = Self::expand(
            self.order as i32,
            &poles,
            &knots,
            Some(&weights),
            self.periodic,
        )?;
        let reconstructed = result.inserted(u)?;
        let bound = self.same_basis_bound(&reconstructed)?;
        ensure!(
            bound <= tolerance,
            "Removal displacement bound {bound} mm exceeds {tolerance} mm at knot {index}"
        );
        Ok((
            result,
            Some(
                json!({"index":index,"parameter":u,"multiplicity_before":s+1,"multiplicity_after":s,
            "poles_after":n,"bound_mm":bound,"tolerance_mm":tolerance}),
            ),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rational_removal_roundtrip() -> Result<()> {
        for order in 2..=16usize {
            for periodic in [true, false] {
                let n = order.max(3) + 3;
                let pts: Vec<_> = (0..n)
                    .map(|i| {
                        [
                            i as f64 * 2.,
                            (i as f64).sin() * 10.,
                            (i as f64 * 2.).cos() * 5.,
                        ]
                    })
                    .collect();
                let ws: Vec<_> = (0..n).map(|i| 0.5 + (i % 5) as f64).collect();
                let knots: Vec<_> = if periodic {
                    (0..=n).map(|i| (i as f64).powi(2) / 3. - 2.).collect()
                } else {
                    (0..n + order)
                        .map(|i| i.saturating_sub(order - 1).min(n - order + 1) as f64)
                        .collect()
                };
                let src = Curve::expand(order as i32, &pts, &knots, Some(&ws), periodic)?;
                let (a, b) = src.domain();
                for u in [a + 0.11, b - 0.18, 0.44 * a + 0.56 * b] {
                    let inserted = src.inserted(u)?;
                    let index = inserted.breaks().partition_point(|x| *x <= u);
                    let (back, report) = inserted.reduced(index, 1e-7)?;
                    assert!(report.unwrap()["bound_mm"].as_f64().unwrap() < 1e-7);
                    assert!(src.same_basis_bound(&back)? < 1e-7);
                }
                if order > 2 {
                    let u = knots[if periodic { n - 1 } else { order }];
                    let mut c = src.clone();
                    for _ in 2..order {
                        c = c.inserted(u)?;
                    }
                    for _ in 2..order {
                        let index = c.breaks().partition_point(|x| *x < u) + 1;
                        c = c.reduced(index, 1e-7)?.0;
                    }
                    assert!(src.same_basis_bound(&c)? < 1e-7);
                }
            }
        }
        Ok(())
    }
    #[test]
    fn removal_tolerance_and_domain() -> Result<()> {
        let line = Curve::expand(
            2,
            &[[0., 0.], [1., 0.004], [2., 0.]],
            &[0., 0., 0.5, 1., 1.],
            None,
            false,
        )?;
        for i in [0, 1, 2, 4, 5, 6] {
            assert!(line.reduced(i, 1.).is_err());
        }
        assert!(line.reduced(3, 0.0039).is_err());
        let (result, report) = line.reduced(3, 0.0041)?;
        assert_eq!(report.unwrap()["bound_mm"], 0.004);
        assert!(result.reduced(2, 1.).is_err());
        Ok(())
    }
    #[test]
    fn rational_bound_encloses_dense_error() -> Result<()> {
        let c = Curve::expand(
            4,
            &[[1., 2.], [2., 4.], [6., 3.], [12., 5.], [20., 7.]],
            &[0., 0., 0., 0., 0.4, 1., 1., 1., 1.],
            Some(&[1., 1.3, 1., 1.1, 1.]),
            false,
        )?;
        assert!(c.reduced(5, 1e-6).is_err());
        let (q, r) = c.reduced(5, 100.)?;
        let bound = r.unwrap()["bound_mm"].as_f64().unwrap();
        for i in 0..=2048 {
            let u = i as f64 / 2048.;
            assert!(distance(c.value(u)?, q.value(u)?) <= bound + 1e-12);
        }
        Ok(())
    }
}
