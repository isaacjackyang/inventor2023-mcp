//! Exact clamping at two interior parameters, with a single connected
//! output across a closed seam. Positions may be specified by arc length.
use super::*;
use serde::Serialize;
request!(#[derive(Serialize,Clone)] SegmentRule{
    /// Start and end fractions on the edited source. Decreasing pairs cross a closed seam.
    range:[f64;2],
    /// Interpret range as normalized arc lengths instead of knot parameters.
    by_length:Option<bool>,
    /// Optional ordered changes to the working copy before trimming. The source is never edited.
    edits:Option<Vec<NurbsOp>>
});
request!(SegmentPlan {
    source: NurbsSource,
    rule: SegmentRule
});

impl SegmentRule {
    pub(super) fn validate(&self) -> Result<()> {
        let [a, b] = self.range;
        ensure!(
            (0.0..1.0).contains(&a) && b > 0. && b <= 1. && a != b,
            "Start must be in [0,1), end in (0,1], and fractions distinct"
        );
        ensure!(
            self.edits
                .as_ref()
                .is_none_or(|e| (1..=64).contains(&e.len())),
            "Use 1-64 edits or omit edits"
        );
        Ok(())
    }
}
impl<const N: usize> Curve<N> {
    // Clamping can need temporary poles outside the selected interval,
    // including translated periods. Only the extracted array is published.
    pub(super) fn clamp_interval(&self, u: f64, v: f64) -> Result<Self> {
        let p = self.order - 1;
        let n = self.count();
        let (a, b) = self.domain();
        ensure!(
            a <= u && u < v && v <= b,
            "Empty or reversed parameter interval"
        );
        let (mut poles, mut weights, mut knots) = if self.periodic {
            let period = b - a;
            let mut k = Vec::new();
            for j in 0..=3 * n + 2 * p {
                let i = j + n - p;
                let t = self.breaks()[i % n] + ((i / n) as f64 - 2.) * period;
                // Use the original coordinates throughout the central period.
                let t = if (n + p..=2 * n + p).contains(&j) {
                    self.breaks()[j - n - p]
                } else {
                    t
                };
                k.push(t);
            }
            ensure!(
                k.windows(2).all(|v| v[0] <= v[1]),
                "Lost knot precision near the seam"
            );
            (
                (0..3 * n + p)
                    .map(|j| self.poles[j % n])
                    .collect::<Vec<_>>(),
                (0..3 * n + p)
                    .map(|j| self.weights[j % n])
                    .collect::<Vec<_>>(),
                k,
            )
        } else {
            (self.poles.clone(), self.weights.clone(), self.knots.clone())
        };
        for t in [u, v] {
            loop {
                let k = knots.partition_point(|x| *x <= t) - 1;
                let m = k + 1 - knots.partition_point(|x| *x < t);
                if m >= p {
                    break;
                }
                let end = k - m;
                poles.insert(end + 1, poles[end]);
                weights.insert(end + 1, weights[end]);
                for j in (k - p + 1..=end).rev() {
                    let alpha = (t - knots[j]) / (knots[j + p] - knots[j]);
                    ensure!(alpha > 0. && alpha < 1., "Cut too close to knot");
                    let l = (1. - alpha) * weights[j - 1];
                    let r = alpha * weights[j];
                    poles[j] =
                        std::array::from_fn(|d| (l * poles[j - 1][d] + r * poles[j][d]) / (l + r));
                    weights[j] = l + r;
                }
                knots.insert(k + 1, t);
            }
        }
        let i = knots.partition_point(|x| *x <= u);
        let j = knots.partition_point(|x| *x < v);
        let range = i - self.order..j;
        let mut k = vec![u; self.order];
        k.extend_from_slice(&knots[i..j]);
        k.extend(std::iter::repeat_n(v, self.order));
        Self::expand(
            self.order as i32,
            &poles[range.clone()],
            &k,
            Some(&weights[range]),
            false,
        )
    }
    fn portion(&self, u: f64, v: f64) -> Result<Self> {
        let (a, b) = self.domain();
        if u < v {
            return self.clamp_interval(u, v);
        }
        ensure!(
            u > v && distance(self.value(a)?, self.value(b)?) <= 1e-8,
            "Only a closed curve can cross its seam"
        );
        let mut left = self.clamp_interval(u, b)?;
        let right = self.clamp_interval(a, v)?;
        let scale = left.weights[left.poles.len() - 1] / right.weights[0];
        left.knots.pop();
        left.knots
            .extend(right.knots[self.order..].iter().map(|t| b + (t - a)));
        left.poles.extend_from_slice(&right.poles[1..]);
        left.weights
            .extend(right.weights[1..].iter().map(|w| w * scale));
        Self::expand(
            self.order as i32,
            &left.poles,
            &left.knots,
            Some(&left.weights),
            false,
        )
    }
    pub(super) fn segment(&self, tg: &Obj, rule: &SegmentRule) -> Result<(Self, Value)> {
        rule.validate()?;
        let (work, removals) = match &rule.edits {
            Some(ops) => self.traced_edits(ops)?,
            None => (self.clone(), vec![]),
        };
        let g = work.geometry(tg)?;
        let mut before = work.audit(&g, &[0., 0.5, 1.], false)?;
        let (a, b) = work.domain();
        let table = arc::Table::build(&work)?;
        table.annotate(&mut before)?;
        let length = table.total;
        let locate = |f: f64| -> Result<(f64, f64)> {
            if f == 0. {
                return Ok((a, 0.));
            }
            if f == 1. {
                return Ok((b, length));
            }
            let by_length = rule.by_length.unwrap_or(false);
            let z = if by_length {
                (table.invert(f * length)? - a) / (b - a)
            } else {
                f
            };
            let mut t = a + z * (b - a);
            for &k in &work.knots[work.order..work.poles.len()] {
                if ((k - a) / (b - a) - z).abs() <= 8. * f64::EPSILON {
                    t = k;
                    break;
                }
            }
            ensure!(t > a && t < b, "Insufficient precision for cut");
            let s = table.at(t);
            ensure!(
                !by_length || (s - f * length).abs() <= 1e-8 + length * 1e-10,
                "Arc length inversion failed"
            );
            Ok((t, s))
        };
        let (u, s0) = locate(rule.range[0])?;
        let (v, s1) = locate(rule.range[1])?;
        ensure!(
            (u < v) == (rule.range[0] < rule.range[1]) && u != v,
            "Coincident cut positions"
        );
        let segment = work.portion(u, v)?;
        let mut deviation = 0f64;
        let mut checked = 0;
        for pair in segment.knots.windows(2).filter(|x| x[0] < x[1]) {
            for i in 0..=8 {
                let t = pair[0] + (pair[1] - pair[0]) * i as f64 / 8.;
                let q = if u > v && t > b { a + (t - b) } else { t };
                deviation = deviation.max(distance(work.value(q)?, segment.value(t)?));
                checked += 1;
            }
        }
        ensure!(deviation <= 1e-6, "Trim changed geometry by {deviation} mm");
        let mut after = segment.audit(&segment.geometry(tg)?, &[0., 0.25, 0.5, 0.75, 1.], false)?;
        let integrated = arc::Table::build(&segment)?;
        integrated.annotate(&mut after)?;
        let delta = integrated.total - if u > v { length - s0 + s1 } else { s1 - s0 };
        ensure!(
            delta.abs() <= 1e-7 + length * 1e-9,
            "Segment length changed by {delta} mm"
        );
        let native_delta = after["native_length_mm"]
            .as_f64()
            .context("Missing segment length")?
            - integrated.total;
        let report = json!({"rule":rule,"removals":removals,"edited_source":work.definition(),
          "before":before,"parameters":[u,v],"stations_mm":[s0,s1],"crosses_seam":u>v,
          "result":segment.definition(),"after":after,"max_sample_error_mm":deviation,
          "samples_checked":checked,"native_length_difference_mm":native_delta,"length_residual_mm":delta});
        Ok((segment, report))
    }
}

pub fn spline_segment_plan(p: SegmentPlan) -> Result<Value> {
    let tg = Obj::apprentice()?.obj("TransientGeometry")?;
    Ok(match p.source {
        NurbsSource::Planar(n) => n.expand()?.segment(&tg, &p.rule)?.1,
        NurbsSource::Spatial(n) => n.expand()?.segment(&tg, &p.rule)?.1,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn clamp_across_rational_period() -> Result<()> {
        for order in 2..=16usize {
            let n = order.max(3) + 3;
            let pts: Vec<_> = (0..n)
                .map(|i| [i as f64, (i as f64).sin() * 12., (i as f64).cos() * 8.])
                .collect();
            let weights: Vec<_> = (0..n).map(|i| (i % 4 + 1) as f64 / 3.).collect();
            let knots: Vec<_> = (0..=n)
                .map(|i| i as f64 * 0.9 + (i * i) as f64 * 0.1 - 3.)
                .collect();
            let c = Curve::expand(order as i32, &pts, &knots, Some(&weights), true)?;
            let (a, b) = c.domain();
            for (u, v) in [
                (a, b),
                (a + 0.45, b - 0.3),
                (knots[n - 1], knots[1]),
                (b - 0.81, a + 0.87),
            ] {
                let q = c.portion(u, v)?;
                assert!(!q.periodic);
                let (x, y) = q.domain();
                for i in 0..=256 {
                    let t = x + (y - x) * i as f64 / 256.;
                    let original = if t > b { a + (t - b) } else { t };
                    assert!(
                        distance(c.value(original)?, q.value(t)?) < 1e-8,
                        "order {order} at {t}"
                    );
                }
            }
        }
        Ok(())
    }
    #[test]
    fn clamp_to_repeated_knots() -> Result<()> {
        let c = Curve::expand(
            3,
            &[[0., 1.], [1., 2.], [3., 4.], [4., 5.], [5., 4.]],
            &[0., 0., 0., 1., 1., 2., 2., 2.],
            None,
            false,
        )?;
        for (u, v) in [(0., 1.), (1., 2.), (0.25, 1.75), (1.25, 1.5)] {
            let sub = c.portion(u, v)?;
            for i in 0..=64 {
                let t = u + (v - u) * i as f64 / 64.;
                assert!(distance(c.value(t)?, sub.value(t)?) < 1e-10);
            }
        }
        assert!(c.portion(1.8, 0.3).is_err());
        Ok(())
    }
}
