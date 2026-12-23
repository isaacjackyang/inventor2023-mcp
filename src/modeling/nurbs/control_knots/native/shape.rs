//! Convert a requested NURBS shape to editable native polynomial control
//! points on a common refinement. Never claim a native knot was deleted or
//! a weight was written when only the corresponding shape was realized.
use super::*;

request!(ControlShape {
    document_id:String, geometry_version:String,
    sketch:String,spatial:bool,index:i32,
    /// Current inventor_inspect_control_spline fingerprint.
    fingerprint:String,
    /// Virtual NURBS edits using the inspected source. Endpoints must stay fixed.
    edits:Vec<NurbsOp>,
    /// Maximum permitted error relative to the requested shape, in mm.
    tolerance_mm:f64,
    /// A successful preview reports how many extra native knots will remain.
    #[serde(default)]
    commit:bool
});
struct Common<const N: usize> {
    actual: Curve<N>,
    fractions: Vec<f64>,
    report: Value,
}
fn missing(left: &[f64], right: &[f64]) -> Vec<f64> {
    let mut v = vec![];
    let mut j = 0;
    for &k in left {
        while j < right.len() && right[j] < k {
            j += 1
        }
        if j < right.len() && right[j] == k {
            j += 1
        } else {
            v.push(k)
        }
    }
    v
}
impl<const N: usize> Curve<N> {
    fn control_target(&self, edits: &[NurbsOp], tolerance: f64) -> Result<Common<N>> {
        ensure!(
            !self.periodic && self.weights.iter().all(|w| *w == self.weights[0]),
            "Expected an open polynomial control spline"
        );
        ensure!(
            (1e-5..=100.).contains(&tolerance),
            "Use tolerance_mm from 0.00001 to 100"
        );
        let (target, removals) = self.traced_edits(edits)?;
        let [a, b] = self.endpoints()?;
        let [p, q] = target.endpoints()?;
        ensure!(
            distance(a, p) < 1e-7 && distance(b, q) < 1e-7 && distance(a, b) > 1e-5,
            "Keep the two distinct endpoints"
        );
        let mut refined = target.clone();
        let retained = missing(&self.knots, &target.knots);
        for &t in &retained {
            refined = refined.inserted(t)?;
        }
        let mut inserted = missing(&target.knots, &self.knots);
        let (lo, hi) = self.domain();
        loop {
            ensure!(
                inserted.len() <= 32 && refined.count() < 256,
                "Cannot meet tolerance within 32 additional knots"
            );
            let mut actual = refined.clone();
            actual.weights.fill(1.);
            let bound = refined.same_basis_bound(&actual)?;
            let padded = bound + 2e-6;
            if padded <= tolerance {
                let fractions = inserted.iter().map(|t| (t - lo) / (hi - lo)).collect();
                let report = json!({"requested":target.definition(),"native_target":actual.definition(),"retained_knots":retained,
                    "additional_knots":inserted,"removals":removals,"polynomial_bound_mm":bound,
                    "target_error_limit_mm":tolerance,"scope":"Matches target geometry on a refined polynomial basis. Redundant native knots remain. No native weight setter is used."});
                return Ok(Common {
                    actual,
                    fractions,
                    report,
                });
            }
            let mids = refined
                .knots
                .windows(2)
                .filter(|u| u[0] < u[1])
                .map(|u| (u[0] + u[1]) / 2.)
                .collect::<Vec<_>>();
            ensure!(
                inserted.len() + mids.len() <= 32,
                "Cannot meet tolerance within 32 additional knots"
            );
            for t in mids {
                refined = refined.inserted(t)?;
                inserted.push(t);
            }
        }
    }
}

impl ControlShape {
    fn read(&self, x: &Ctx<'_>) -> Result<State> {
        let s = State::capture(x, &self.sketch, self.spatial, self.index)?;
        if let Some(reason) = &s.incomplete_bindings {
            bail!("Cannot validate control spline attachments: {reason}");
        }
        ensure!(
            s.state["can_insert"] == true && s.state["closed"] == false && s.protected.len() == 2,
            "Use an open spline with free, unshared interior control points"
        );
        let keys: Vec<String> = serde_json::from_value(s.state["spline_constraints"].clone())?;
        for id in keys {
            let (rule, _) = s.constraints.get(&id).context("Missing spline binding")?;
            ensure!(
                !self.spatial && rule.int("Type")? == 83900160,
                "Only endpoint coincidence is supported"
            );
            let a = rule.obj("EntityOne")?;
            let b = rule.obj("EntityTwo")?;
            let other = if a.same(&s.spline)? {
                b
            } else {
                ensure!(b.same(&s.spline)?, "Unknown spline reference");
                a
            };
            ensure!(
                other.same(&s.spline.obj("StartSketchPoint")?)?
                    || other.same(&s.spline.obj("EndSketchPoint")?)?,
                "Coincident relation outside the spline endpoints"
            );
        }
        Ok(s)
    }
    fn apply<const N: usize>(
        &self,
        x: &Ctx<'_>,
        before: &State,
        source: Curve<N>,
    ) -> Result<Value> {
        let Common {
            actual,
            fractions,
            mut report,
        } = source.control_target(&self.edits, self.tolerance_mm)?;
        let job = ControlKnots {
            sketch: self.sketch.clone(),
            spatial: self.spatial,
            index: self.index,
            fingerprint: None,
            fractions,
        };
        if !job.fractions.is_empty() {
            job.insert(x, before, source)?;
        }
        let current = self.read(x)?;
        let poly = control::Polygon::read(&current.spline, 256)?;
        let basis = compact::<N>(
            &current
                .spline
                .obj("Geometry")?
                .fixed_spline_data(self.spatial)?,
        )?;
        ensure!(
            poly.points.len() == basis.poles.len() && actual.poles.len() == basis.poles.len(),
            "The native control polygon is not a direct pole array"
        );
        let to_xyz = |p: &[f64; N]| -> P3 { [p[0], p[1], p.get(2).copied().unwrap_or(0.)] };
        for (p, q) in poly.points.iter().zip(&basis.poles) {
            ensure!(
                distance(point(p, self.spatial)?, to_xyz(q)) < 1e-6,
                "Unsupported native control polygon mapping"
            );
        }
        let mut count = 0;
        for (i, (pt, pole)) in poly.points.iter().zip(&actual.poles).enumerate() {
            let p = to_xyz(pole);
            if distance(point(pt, self.spatial)?, p) < 1e-8 {
                continue;
            }
            ensure!(
                i > 0 && i + 1 < poly.points.len() && !current.protected.contains_key(&key(pt)?),
                "Protected control point"
            );
            let to = if self.spatial {
                x.p3(p)?
            } else {
                x.p2([p[0], p[1]])?
            };
            pt.call("MoveTo", vec![to.as_arg()])?;
            count += 1;
        }
        current.sketch.call("Solve", vec![])?;
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                && !x.d.flag("RequiresUpdate")?,
            "Failed to solve revised control polygon"
        );
        let after = self.read(x)?;
        ensure!(
            before.spline.same(&after.spline)?
                && current.state["control_keys"] == after.state["control_keys"],
            "Control vertices or spline replaced"
        );
        for field in [
            "reference_hash",
            "endpoint_keys",
            "construction",
            "constraints_hash",
            "spline_constraints",
        ] {
            ensure!(before.state[field] == after.state[field], "Changed {field}");
        }
        for id in before.protected.keys() {
            let a = before
                .vertices
                .get(id)
                .context("Missing original endpoint")?;
            let b = after.vertices.get(id).context("Missing control endpoint")?;
            ensure!(
                a.point.same(&b.point)?
                    && a.links == b.links
                    && distance(a.location, b.location) < 1e-6,
                "Control endpoint moved or was rebound"
            );
        }
        let geometry = after.spline.obj("Geometry")?;
        let native = compact::<N>(&geometry.fixed_spline_data(self.spatial)?)?;
        actual.matches_basis(&native)?;
        let shift = actual
            .poles
            .iter()
            .zip(&native.poles)
            .map(|(p, q)| distance(to_xyz(p), to_xyz(q)))
            .fold(0., f64::max);
        let bound = report["polynomial_bound_mm"]
            .as_f64()
            .context("Missing error bound")?
            + shift;
        ensure!(
            bound <= self.tolerance_mm,
            "Control shape error above tolerance"
        );
        report["verified_basis_bound_mm"] = json!(bound);
        report["native_audit"] = actual.audit(&geometry, &[0.13, 0.37, 0.59, 0.81], false)?;
        report["after"] = after.state;
        report["points_moved"] = json!(count);
        Ok(report)
    }
}
pub fn reshape_control(a: &Obj, p: ControlShape) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let original = p.read(&x)?;
    ensure!(
        original.state["fingerprint"] == p.fingerprint
            && original.state["geometry_version"] == p.geometry_version,
        "Stale control shape"
    );
    let result =
        crate::modeling::ipt_trial::edit(&x, "MCP reshape control spline", p.commit, |q| {
            let s = p.read(q)?;
            ensure!(
                s.state["source"] == original.state["source"],
                "Control basis changed during trial"
            );
            match s.source()? {
                NurbsSource::Planar(n) => p.apply(q, &s, n.expand()?),
                NurbsSource::Spatial(n) => p.apply(q, &s, n.expand()?),
            }
        })?;
    if !p.commit {
        original.verify(&p.read(&x)?, 0)?
    }
    Ok(result)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn common_knots_and_bounded_weight_conversion() -> Result<()> {
        let curve = Curve::expand(
            4,
            &[[0., 0.], [4., 8.], [12., 10.], [18., 0.]],
            &[0., 0., 0., 0., 1., 1., 1., 1.],
            None,
            false,
        )?;
        let original = curve.inserted(0.5)?;
        let base = original.control_target(
            &[NurbsOp::RemoveKnot {
                index: 5,
                tolerance_mm: None,
            }],
            1e-5,
        )?;
        assert!(base.fractions.is_empty());
        original.matches_basis(&base.actual)?;
        let moved = original.control_target(
            &[NurbsOp::SetKnot {
                index: 5,
                value: 0.6,
            }],
            1e-5,
        )?;
        assert_eq!(moved.fractions, vec![0.6]);
        let edits = [NurbsOp::SetWeight {
            index: 2,
            weight: 1.12,
        }];
        let weighted = curve.control_target(&edits, 0.05)?;
        let target = curve.apply_edits(&edits)?;
        for i in 0..=250 {
            let u = i as f64 / 250.;
            assert!(distance(weighted.actual.value(u)?, target.value(u)?) <= 0.05);
        }
        Ok(())
    }
}
