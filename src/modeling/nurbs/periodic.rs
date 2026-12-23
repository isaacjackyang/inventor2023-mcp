//! Inventor 2023 accepts a compact periodic knot vector and one repeated
//! pole, starting a degree earlier in parameter than the conventional basis.
//! Readback has a separate convention, with a leading sentinel knot.
use super::*;
impl<const N: usize> Curve<N> {
    pub(super) fn create_checked(&self, tg: &Obj, strict: bool) -> Result<Obj> {
        if !strict {
            return self.geometry(tg);
        }
        ensure!(
            self.periodic,
            "require_native_periodic requires periodic=true"
        );
        let n = self.count();
        let shift = self.order - 1;
        let mut pts = Vec::with_capacity(n + 1);
        let mut w = Vec::with_capacity(n + 1);
        for i in 0..=n {
            let k = (i + shift) % n;
            pts.push(self.poles[k]);
            w.push(self.weights[k]);
        }
        tg.spline_with_periodicity(self.order as i32, &pts, self.breaks(), &w, true)
    }
    pub(super) fn verify_checked(
        &self,
        g: &Obj,
        strict: bool,
        fractions: &[f64],
        by_length: bool,
    ) -> Result<Value> {
        let mut report = self.audit(g, fractions, by_length)?;
        if strict {
            ensure!(
                self.periodic
                    && report["native_periodic"] == true
                    && report["native_closed"] == true,
                "Inventor did not preserve the native periodic flag"
            );
            let evaluator = g.obj("Evaluator")?;
            let [a, b] = evaluator.out_numbers::<2>("GetParamExtents")?;
            let start = evaluator.spline_derivative_mm(a, N == 3)?;
            let end = evaluator.spline_derivative_mm(b, N == 3)?;
            let gap = distance(start, end);
            let tolerance = 1e-7 * norm(start).max(norm(end)).max(1.);
            // Order 2 has a genuine corner. Higher orders have simple seam
            // knots and must preserve C1, including the derivative magnitude.
            ensure!(
                self.order == 2 || gap <= tolerance,
                "Periodic seam derivative mismatch {gap}"
            );
            report["seam"] = json!({"first_derivative_start_mm":&start[..N],
                "first_derivative_end_mm":&end[..N],"derivative_error_mm":gap,
                "first_derivative_continuous":gap<=tolerance});
            let mut readback = g.fixed_spline_data(N == 3)?;
            decode(&mut readback, [a, b])?;
            let points: Vec<[f64; N]> = readback
                .poles_mm
                .iter()
                .map(|p| std::array::from_fn(|i| p[i]))
                .collect();
            let restored = Curve::expand(
                readback.order,
                &points,
                &readback.knots,
                readback.weights.as_deref(),
                true,
            )?;
            self.matches_basis(&restored)?;
            report["periodic_basis_verified"] = json!(true);
        }
        Ok(report)
    }
}

pub(super) fn decode(s: &mut crate::com::SplineData, [a, b]: [f64; 2]) -> Result<()> {
    if !s.periodic || s.knots.len() != s.poles_mm.len() {
        return Ok(());
    }
    let n = s.knots.len().saturating_sub(1);
    let order = s.order as usize;
    ensure!(
        s.closed
            && (2..=n.min(16)).contains(&order)
            && a.is_finite()
            && b > a
            && b.is_finite()
            && s.knots[1] == a
            && s.knots[n] < b
            && distance(s.poles_mm[0], s.poles_mm[n]) < 1e-6,
        "Unexpected compact periodic layout"
    );
    if let Some(w) = s.weights.as_mut() {
        ensure!(
            w.len() == n + 1 && w[0] == w[n],
            "Inconsistent repeated weight"
        );
        w.remove(0);
        w.rotate_right(order - 1);
    }
    s.poles_mm.remove(0);
    s.poles_mm.rotate_right(order - 1);
    s.knots.remove(0);
    s.knots.push(b);
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn compact_periodic_api_order_is_distinct_from_de_boor_order() -> Result<()> {
        let mut data = crate::com::SplineData {
            order: 4,
            closed: true,
            periodic: true,
            planar: true,
            poles_mm: vec![
                [2., 2., 0.],
                [0., 2., 0.],
                [0., 0., 0.],
                [2., 0., 0.],
                [2., 2., 0.],
            ],
            weights: Some(vec![1., 0.5, 1., 2., 1.]),
            knots: vec![0., 0., 0.7, 1.8, 2.4],
        };
        decode(&mut data, [0., 4.2])?;
        assert_eq!(
            data.poles_mm,
            vec![[0., 0., 0.], [2., 0., 0.], [2., 2., 0.], [0., 2., 0.]]
        );
        assert_eq!(data.weights, Some(vec![1., 2., 1., 0.5]));
        assert_eq!(data.knots, vec![0., 0.7, 1.8, 2.4, 4.2]);
        Ok(())
    }
}
