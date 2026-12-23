//! Reposition a free, non-reference fit point, then remeasure its active handle.
//! A dimensionless Weight alone is not a length after moving the fit point.
use super::*;

request!(FitPivotMove {
    document_id:String,geometry_version:String,
    sketch:String,index:i32,
    /// Current fingerprint from inspect_fit_spline.
    fingerprint:String,
    /// One-based index of an interior fit point with an active handle.
    point:usize,
    /// Model-space destination in mm.
    to_mm:P3,
    /// Optional new tangent. Omit to restore the original unit tangent.
    tangent:Option<P3>,
    /// Optional full endpoint distance. Omit to retain the old measured span.
    length_mm:Option<f64>,
    /// Limit the total deviation from the original curve, including relocation.
    max_deviation_mm:f64,
    #[serde(default)]
    commit:bool
});
impl FitPivotMove {
    fn validate(&self, n: usize) -> Result<()> {
        ensure!(
            self.point > 1 && self.point < n,
            "Choose an interior fit point"
        );
        check::coord(self.to_mm)?;
        if let Some(axis) = self.tangent {
            check::vector(axis)?;
            select::unit(axis)?;
        }
        ensure!(
            self.length_mm.is_none_or(|v| (1e-5..=1e6).contains(&v))
                && (1e-7..=1e6).contains(&self.max_deviation_mm),
            "Invalid length or deviation cap"
        );
        Ok(())
    }
    fn inspect(&self, x: &Ctx<'_>) -> Result<Snapshot> {
        let s = Snapshot::read(x, &self.sketch, true, self.index)?;
        self.validate(s.points.len())?;
        s.check_source(false, &None)?;
        let pivot = &s.points[self.point - 1];
        ensure!(
            !pivot.flag("Reference")? && pivot.int("ConstraintStatus")? == 51714,
            "Pivot must be an under-constrained, editable fit point"
        );
        ensure!(
            s.measured.handles.iter().any(|h| h.point == self.point),
            "Activate the pivot handle first"
        );
        ensure!(
            !s.rules
                .values()
                .any(|(_, v)| v.get("driven") == Some(&Value::Bool(false))),
            "Use a path without driving dimensions"
        );
        Ok(s)
    }
    fn apply(&self, x: &Ctx<'_>, source: &Snapshot) -> Result<Value> {
        let mut before = self.inspect(x)?;
        ensure!(
            same_saved_geometry(&source.info, &before.info),
            "Reviewed fit geometry no longer matches"
        );
        let mut positions = before
            .points
            .iter()
            .map(|p| point(p, true))
            .collect::<Result<Vec<_>>>()?;
        let i = self.point - 1;
        let pivot = &before.points[i];
        let from = positions[i];
        let delta = distance(from, self.to_mm);
        ensure!(
            delta > 1e-6 && delta <= self.max_deviation_mm,
            "Pivot displacement outside maximum deviation"
        );
        positions[i] = self.to_mm;
        validate_points(&positions, false)?;
        let old = before
            .measured
            .handles
            .iter()
            .find(|h| h.point == self.point)
            .context("Missing active handle")?;
        let tangent = self
            .tangent
            .map_or_else(|| old.tangent.clone(), |v| v.to_vec());
        let span = before
            .spans
            .iter()
            .map(spans::Span::measure)
            .find(|h| h.point == self.point)
            .context("Missing handle length")?;
        let wanted = self.length_mm.unwrap_or(span.length_mm);
        let change = HandleChange {
            changes: vec![FitHandlePatch {
                point: self.point,
                weight: None,
                length_mm: Some(wanted),
                tangent: Some(tangent),
                disable: false,
                add_reference: false,
            }],
            max_deviation_mm: self.max_deviation_mm,
        };
        spans::prepare(&before, &change)?;
        pivot.call("MoveTo", vec![x.p3(self.to_mm)?.as_arg()])?;
        solve(x, &before.sketch)?;
        let moved = self.inspect(x)?;
        before.verify_identity(&moved, 0)?;
        let lengths = moved
            .spans
            .iter()
            .map(spans::Span::measure)
            .collect::<Vec<_>>();
        let desired = change.resolve_lengths(
            &moved.measured.handles,
            moved.points.len(),
            true,
            moved.method,
            &lengths,
        )?;
        let tg = x.a.obj("TransientGeometry")?;
        write_handle(
            &tg,
            &moved.curve,
            &moved.points[i],
            desired.iter().find(|h| h.point == self.point),
            Some(&change.changes[0]),
        )?;
        solve(x, &moved.sketch)?;
        let mut after = self.inspect(x)?;
        before.verify_identity(&after, 0)?;
        verify_points(&after.curve, &before.points, false)?;
        ensure!(
            before.info["fit_point_keys"] == after.info["fit_point_keys"],
            "Fit point identity changed"
        );
        for (obj, position) in after.points.iter().zip(positions) {
            check_location(obj, position, true)?;
        }
        spans::verify(&mut before, &mut after, &change, &BTreeMap::new())?;
        before.verify_rules(&after, &[], &[], true)?;
        verify_handles(&desired, &after.measured.handles)?;
        let other = |s: &Snapshot| {
            s.measured
                .handles
                .iter()
                .filter(|h| h.point != self.point)
                .cloned()
                .collect::<Vec<_>>()
        };
        verify_handles(&other(&before), &other(&after))?;
        let analysis = change.analysis(&before.measured, &after.measured)?;
        ensure!(
            analysis["within_limits"] == true,
            "Total curve deviation exceeds max_deviation_mm"
        );
        Ok(
            json!({"point":self.point,"from_mm":from,"to_mm":self.to_mm,"displacement_mm":delta,
        "before_length_mm":span.length_mm,"moved_length_mm":lengths.iter().find(|h|h.point==self.point).map(|h|h.length_mm),
        "target_length_mm":wanted,"handles":after.info["source"]["handles"],"handle_spans":after.info["handle_spans"],
        "source_key":after.info["reference_hash"],"fit_point_keys":after.info["fit_point_keys"],
        "analysis":analysis,"scope":"Single repositioning. Recalibrates the active handle at its new location. No persistent dimension is added."}),
        )
    }
}
pub fn move_fit_pivot(a: &Obj, p: FitPivotMove) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let original = p.inspect(&x)?;
    ensure!(
        original.info["geometry_version"] == p.geometry_version
            && original.info["fingerprint"] == p.fingerprint,
        "Stale fit pivot or version"
    );
    let result = crate::modeling::ipt_trial::edit(&x, "MCP move fit pivot", p.commit, |q| {
        p.apply(q, &original)
    })?;
    if !p.commit {
        original.verify(&p.inspect(&x)?, &[], &[], true)?;
    }
    Ok(result)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn no_seam_endpoint_or_null_tangent() -> Result<()> {
        let mut p: FitPivotMove = serde_json::from_value(
            json!({"document_id":"doc","geometry_version":"g","sketch":"S","index":1,"fingerprint":"f","to_mm":[1,1,1],"point":2,"max_deviation_mm":3}),
        )?;
        p.validate(4)?;
        assert!(p.validate(2).is_err());
        p.point = 1;
        assert!(p.validate(4).is_err());
        p.point = 2;
        p.tangent = Some([0.; 3]);
        assert!(p.validate(4).is_err());
        Ok(())
    }
}
