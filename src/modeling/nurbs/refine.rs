//! Ordered edits to a compact Cartesian NURBS definition. Knot insertion
//! blends homogeneous coordinates, including the translated spans at a seam.
use super::*;

#[derive(Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum NurbsSource {
    Planar(Nurbs),
    Spatial(Nurbs3d),
}

#[derive(Deserialize, JsonSchema, serde::Serialize, Clone)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum NurbsOp {
    SetPole {
        index: usize,
        point_mm: Vec<f64>,
    },
    SetWeight {
        index: usize,
        weight: f64,
    },
    SetKnot {
        index: usize,
        value: f64,
    },
    /// Actual parameter in the open domain, not an arc-length fraction.
    InsertKnot {
        value: f64,
    },
    /// Remove one occurrence at a 1-based compact interior knot index. Per-step displacement bound defaults to 0.000001 mm.
    RemoveKnot {
        index: usize,
        tolerance_mm: Option<f64>,
    },
}
request!(NurbsChange{
    /// Exactly one planar or spatial definition, using the inventor_nurbs_plan format.
    source:NurbsSource,
    /// Sequential edits. Indices start at 1 in the current compact arrays, including after insertion.
    edits:Vec<NurbsOp>
});

impl<const N: usize> Curve<N> {
    pub(super) fn count(&self) -> usize {
        self.poles.len() - if self.periodic { self.order - 1 } else { 0 }
    }
    pub(super) fn breaks(&self) -> &[f64] {
        if self.periodic {
            &self.knots[self.order - 1..=self.poles.len()]
        } else {
            &self.knots
        }
    }
    pub(super) fn definition(&self) -> Value {
        let n = self.count();
        let points: Vec<_> = self.poles[..n].iter().map(|p| p.as_slice()).collect();
        let spec = json!({"order":self.order,"poles_mm":points,"weights":&self.weights[..n],"knots":self.breaks(),"periodic":self.periodic});
        if N == 2 {
            json!({"planar":spec})
        } else {
            json!({"spatial":spec})
        }
    }

    pub(super) fn inserted(&self, u: f64) -> Result<Self> {
        let (lo, hi) = self.domain();
        let p = self.order - 1;
        let n = self.count();
        ensure!(
            u > lo && u < hi,
            "Insert strictly inside the active knot domain"
        );
        ensure!(n < 256, "Insertion would exceed 256 poles");
        let k = self.knots.partition_point(|x| *x <= u) - 1;
        let s = k + 1 - self.knots.partition_point(|x| *x < u);
        ensure!(s < p, "Knot multiplicity would exceed degree {p}");
        let mut knots = self.breaks().to_vec();
        knots.insert(if self.periodic { k + 1 - p } else { k + 1 }, u);
        let mut poles = vec![[0.; N]; n + 1];
        let mut weights = vec![0.; n + 1];
        // In the periodic case use one complete cycle beginning with
        // the first affected pole. Wrap both blended and unchanged poles.
        let first = if self.periodic { k + 1 - p } else { 0 };
        for j in first..=first + n {
            let slot = j % (n + 1);
            if j <= k - p || j > k - s {
                let old = (if j <= k - p { j } else { j - 1 }) % n;
                poles[slot] = self.poles[old];
                weights[slot] = self.weights[old];
            } else {
                let t = (u - self.knots[j]) / (self.knots[j + p] - self.knots[j]);
                let a = (1. - t) * self.weights[j - 1];
                let b = t * self.weights[j];
                weights[slot] = a + b;
                poles[slot] = std::array::from_fn(|i| {
                    (a * self.poles[j - 1][i] + b * self.poles[j][i]) / (a + b)
                });
            }
        }
        let result = Self::expand(
            self.order as i32,
            &poles,
            &knots,
            Some(&weights),
            self.periodic,
        )?;
        for span in result.knots[p..=result.poles.len()].windows(2) {
            if span[0] < span[1] {
                for f in [0., 0.25, 0.5, 0.75, 1.] {
                    let t = span[0] + (span[1] - span[0]) * f;
                    let x = self.value(t)?;
                    ensure!(
                        distance(x, result.value(t)?) <= 1e-7 + norm(x) * 1e-11,
                        "Knot insertion changed geometry at {t}"
                    );
                }
            }
        }
        Ok(result)
    }
    fn edited(&self, op: &NurbsOp) -> Result<(Self, Option<Value>)> {
        let n = self.count();
        let mut poles = self.poles[..n].to_vec();
        let mut weights = self.weights[..n].to_vec();
        let mut knots = self.breaks().to_vec();
        let offset = |i: usize, len: usize| -> Result<usize> {
            ensure!((1..=len).contains(&i), "Index {i} outside 1..={len}");
            Ok(i - 1)
        };
        match op {
            NurbsOp::SetPole { index, point_mm } => {
                poles[offset(*index, n)?] = point_mm
                    .as_slice()
                    .try_into()
                    .map_err(|_| anyhow::anyhow!("Expected {N} coordinates"))?;
            }
            NurbsOp::SetWeight { index, weight } => weights[offset(*index, n)?] = *weight,
            NurbsOp::SetKnot { index, value } => {
                let j = offset(*index, knots.len())?;
                ensure!(
                    if self.periodic {
                        j > 0 && j < n
                    } else {
                        j >= self.order && j < n
                    },
                    "Only interior knots can be changed"
                );
                knots[j] = *value;
            }
            NurbsOp::InsertKnot { value } => return Ok((self.inserted(*value)?, None)),
            NurbsOp::RemoveKnot {
                index,
                tolerance_mm,
            } => return self.reduced(*index, tolerance_mm.unwrap_or(1e-6)),
        }
        Self::expand(
            self.order as i32,
            &poles,
            &knots,
            Some(&weights),
            self.periodic,
        )
        .map(|c| (c, None))
    }
    pub(super) fn apply_edits(&self, edits: &[NurbsOp]) -> Result<Self> {
        Ok(self.traced_edits(edits)?.0)
    }
    pub(super) fn traced_edits(&self, edits: &[NurbsOp]) -> Result<(Self, Vec<Value>)> {
        ensure!((1..=64).contains(&edits.len()), "Use 1-64 NURBS edits");
        let mut current = self.clone();
        let mut removals = Vec::new();
        for (k, op) in edits.iter().enumerate() {
            let (next, report) = current
                .edited(op)
                .with_context(|| format!("NURBS edit {}", k + 1))?;
            if let Some(mut row) = report {
                row["step"] = json!(k + 1);
                removals.push(row);
            }
            current = next;
        }
        ensure!(
            current.poles != self.poles
                || current.knots != self.knots
                || current.weights != self.weights,
            "Unchanged NURBS definition"
        );
        Ok((current, removals))
    }
    pub(super) fn endpoints(&self) -> Result<[P3; 2]> {
        let (a, b) = self.domain();
        Ok([self.value(a)?, self.value(b)?])
    }
    pub(super) fn compare(&self, other: &Self) -> Result<Value> {
        let (a, b) = self.domain();
        let mut peak = 0_f64;
        let mut at = a;
        let mut params = vec![a, b];
        let (c, d) = other.domain();
        for curve in [self, other] {
            let (lo, hi) = curve.domain();
            for pair in curve.knots[curve.order - 1..=curve.poles.len()].windows(2) {
                for j in 0..8 {
                    let t = pair[0] + (pair[1] - pair[0]) * (j as f64 / 8.);
                    params.push(if (lo, hi) == (a, b) {
                        t
                    } else {
                        a + (b - a) * ((t - lo) / (hi - lo))
                    });
                }
            }
        }
        params.sort_by(f64::total_cmp);
        params.dedup();
        for &t in &params {
            let q = if (a, b) == (c, d) {
                t
            } else if t == b {
                d
            } else {
                c + (d - c) * ((t - a) / (b - a))
            };
            let delta = distance(self.value(t)?, other.value(q)?);
            if delta > peak {
                peak = delta;
                at = t;
            }
        }
        let [s, e] = self.endpoints()?;
        let [u, v] = other.endpoints()?;
        Ok(
            json!({"max_sample_displacement_mm":peak,"parameter_at_sample_max":at,"sample_count":params.len(),
            "endpoint_displacements_mm":[distance(s,u),distance(e,v)],"pole_count_before":self.count(),"pole_count_after":other.count()}),
        )
    }
    fn preview(&self, edits: &[NurbsOp]) -> Result<Value> {
        let (changed, removals) = self.traced_edits(edits)?;
        let a = Obj::apprentice()?;
        let tg = a.obj("TransientGeometry")?;
        let fractions = [0., 0.25, 0.5, 0.75, 1.];
        let measure = |c: &Self| -> Result<Value> {
            let g = c.geometry(&tg)?;
            let mut result = c.audit(&g, &fractions, false)?;
            result["native_definition"] = native_definition(&g, N == 3)?;
            Ok(result)
        };
        let before = measure(self)?;
        let after = measure(&changed)?;
        let insert_only = edits
            .iter()
            .all(|o| matches!(o, NurbsOp::InsertKnot { .. }));
        let native_delta =
            after["length_mm"].as_f64().unwrap() - before["length_mm"].as_f64().unwrap();
        // With degree one, positive weights only reparameterize line
        // segments. Native quadrature can drift when a span is subdivided.
        let exact_length = |curve: &Self| -> f64 {
            curve
                .poles
                .windows(2)
                .map(|p| {
                    p[0].iter()
                        .zip(p[1])
                        .map(|(a, b)| (a - b).powi(2))
                        .sum::<f64>()
                        .sqrt()
                })
                .sum()
        };
        let delta = if self.order == 2 {
            exact_length(&changed) - exact_length(self)
        } else {
            native_delta
        };
        if insert_only {
            ensure!(
                delta.abs() <= 1e-5 + 1e-6 * before["length_mm"].as_f64().unwrap(),
                "Length changed after knot insertion"
            );
        }
        Ok(
            json!({"before":before,"after":after,"result":changed.definition(),"removals":removals,"insertion_only":insert_only,
            "change":self.compare(&changed)?,"length_delta_mm":delta,"native_length_delta_mm":native_delta,
            "length_method":if self.order==2 {"line_segments"} else {"native_evaluator"}}),
        )
    }
}

pub(super) fn native_definition(g: &Obj, spatial: bool) -> Result<Value> {
    let mut s = g.fixed_spline_data(spatial)?;
    if s.periodic {
        periodic::decode(
            &mut s,
            g.obj("Evaluator")?.out_numbers::<2>("GetParamExtents")?,
        )?;
    }
    let points: Vec<_> = s
        .poles_mm
        .iter()
        .map(|p| &p[..if spatial { 3 } else { 2 }])
        .collect();
    let spec = json!({"order":s.order,"poles_mm":points,"knots":s.knots,"weights":s.weights,"periodic":s.periodic});
    Ok(if spatial {
        json!({"spatial":spec})
    } else {
        json!({"planar":spec})
    })
}
pub fn refine_nurbs(p: NurbsChange) -> Result<Value> {
    match p.source {
        NurbsSource::Planar(n) => n.expand()?.preview(&p.edits),
        NurbsSource::Spatial(n) => n.expand()?.preview(&p.edits),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rational_periodic_insertion_at_both_sides_of_seam() {
        for order in 2..=16_usize {
            for n in order.max(3)..=order + 4 {
                let points: Vec<_> = (0..n)
                    .map(|j| {
                        let t = (j as f64) * std::f64::consts::TAU / n as f64;
                        [12. * t.cos(), 7. * t.sin(), (3. * t).sin()]
                    })
                    .collect();
                let weights: Vec<_> = (0..n).map(|j| (j * 7 % 13 + 1) as f64 / 5.).collect();
                let knots: Vec<_> = (0..=n).map(|i| (i * i + 2 * i) as f64 / 7. - 4.).collect();
                let original =
                    Curve::expand(order as i32, &points, &knots, Some(&weights), true).unwrap();
                let mut changed = original
                    .inserted(knots[0] + 0.1)
                    .unwrap()
                    .inserted(knots[n] - 0.2)
                    .unwrap();
                let interior = knots[n / 2];
                for _ in 1..order - 1 {
                    changed = changed.inserted(interior).unwrap();
                }
                assert!(changed.inserted(interior).is_err());
                assert_eq!(changed.count(), n + order);
                let (a, b) = original.domain();
                for i in 0..=200 {
                    let u = a + (b - a) * i as f64 / 200.;
                    assert!(
                        distance(original.value(u).unwrap(), changed.value(u).unwrap()) < 1e-10
                    );
                }
            }
        }
    }
    #[test]
    fn sequential_indices_and_limits() {
        let pts: Vec<_> = (0..255).map(|j| [j as f64, (j % 3) as f64]).collect();
        let c = Curve::expand(3, &pts, &[], None, true).unwrap();
        let ops = [
            NurbsOp::InsertKnot { value: 3.2 },
            NurbsOp::SetWeight {
                index: 256,
                weight: 1.7,
            },
        ];
        let refined = c.apply_edits(&ops).unwrap();
        assert_eq!(refined.weights[255], 1.7);
        assert_eq!(refined.poles[255], pts[254]);
        assert!(refined.inserted(12.3).is_err());
        assert!(c.edited(&ops[1]).is_err());
        assert!(c.apply_edits(&[]).is_err());
        let many: Vec<_> = (0..65)
            .map(|i| NurbsOp::SetWeight {
                index: 1,
                weight: 2. + i as f64,
            })
            .collect();
        assert!(c.apply_edits(&many).is_err());
        assert!(c.apply_edits(&many[..64]).is_ok());
    }
}
