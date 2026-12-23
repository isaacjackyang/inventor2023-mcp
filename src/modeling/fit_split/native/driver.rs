//! Persistent handle lengths. AddLineLength on SketchSplineHandle3D is
//! dimensionless and acts on Weight. Only accept a fixed fit polygon. Use
//! a calibrated expression against an independent user length in mm.
use super::*;
use crate::com::missing;

request!(SpatialHandleDriveAngle {
    /// Fixed direction from the handle pivot in part coordinates.
    axis: P3,
    parameter: String,
    angle_deg: f64
});
request!(FitHandleDriver {
    document_id:String,
    geometry_version:String,
    sketch:String, index:i32,
    /// One-based location of an already active handle.
    point:usize,
    /// Current spatial inspect_fit_spline fingerprint.
    fingerprint:String,
    /// New length user parameter. ASCII letters, digits and underscore.
    parameter:String,
    length_mm:f64,
    /// Optional angle between the directed tangent and a new construction line.
    angle:Option<SpatialHandleDriveAngle>,
    /// Defaults to a preview in a separate native copy.
    #[serde(default)]
    commit:bool
});

fn valid_name(name: &str) -> Result<()> {
    ensure!(
        (1..=64).contains(&name.len())
            && name.as_bytes()[0].is_ascii_alphabetic()
            && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_'),
        "Invalid parameter name"
    );
    Ok(())
}
fn calibration(name: &str, length: f64, weight: f64) -> Result<String> {
    valid_name(name)?;
    let unit_span = length / weight;
    ensure!(
        (1e-5..=1e6).contains(&unit_span) && weight > 0.,
        "Unusable handle calibration"
    );
    Ok(format!("{name} / ({unit_span:.15} mm)"))
}

fn fixed_polygon(s: &Snapshot) -> Result<()> {
    let mut fixed = HashSet::new();
    for (rule, signature) in s.rules.values() {
        if signature["type"] == 83965952 {
            let obj = rule
                .interface(Dispatch::GroundConstraint3D)?
                .obj("Entity")?;
            fixed.insert(key(&obj)?);
        }
    }
    for p in &s.points {
        ensure!(
            fixed.contains(&key(p)?),
            "Ground all fit points before calibrating a persistent length driver"
        );
    }
    Ok(())
}

fn handle_tangent(h: &Obj) -> Result<P3> {
    let v = h.obj("Tangent")?;
    Ok([v.number("X")?, v.number("Y")?, v.number("Z")?])
}
fn angle_expression(name: &str, measured: f64, initial: f64) -> Result<String> {
    valid_name(name)?;
    if (measured - initial).abs() < 2e-4 {
        Ok(name.to_owned())
    } else {
        ensure!(
            (std::f64::consts::PI - measured - initial).abs() < 2e-4,
            "Ambiguous angle dimension orientation"
        );
        Ok(format!("180 deg - {name}"))
    }
}
impl SpatialHandleDriveAngle {
    fn build(&self, x: &Ctx<'_>, s: &Snapshot, pivot: &Obj, handle: &Obj) -> Result<Value> {
        valid_name(&self.parameter)?;
        let axis = select::unit(self.axis)?;
        let angle = self.angle_deg.to_radians();
        ensure!(
            (1.0..=179.0).contains(&self.angle_deg),
            "Use 1 to 179 degrees"
        );
        let tangent = handle_tangent(handle)?;
        let initial = dot(axis, tangent).clamp(-1., 1.).acos();
        ensure!(
            initial.sin().abs() > 1e-3 && initial.cos().abs() > 1e-3,
            "Initial handle must not be parallel or perpendicular to the datum"
        );
        let origin = point(pivot, true)?;
        let end = std::array::from_fn(|i| origin[i] + 10. * axis[i]);
        let line = s.sketch.obj("SketchLines3D")?.make(
            "AddByTwoPoints",
            vec![pivot.as_arg(), x.p3(end)?.as_arg(), false.into()],
        )?;
        line.set("Construction", true)?;
        let tip = line.obj("EndSketchPoint")?;
        s.sketch
            .obj("GeometricConstraints3D")?
            .make("AddGround", vec![tip.as_arg()])?;
        solve(x, &s.sketch)?;
        let dim = s.sketch.obj("DimensionConstraints3D")?.make(
            "AddTwoLineAngle",
            vec![line.as_arg(), handle.as_arg(), missing(), false.into()],
        )?;
        solve(x, &s.sketch)?;
        ensure!(!dim.flag("Driven")?, "Expected a driving 3D angle");
        let model = dim.obj("Parameter")?;
        let formula = angle_expression(&self.parameter, model.number("ModelValue")?, initial)?;
        let param = x.c.obj("Parameters")?.obj("UserParameters")?.make(
            "AddByValue",
            vec![self.parameter.as_str().into(), angle.into(), "deg".into()],
        )?;
        ensure!(
            param.text("Name")? == self.parameter,
            "Angle parameter name conflict"
        );
        model.set("Expression", formula.as_str())?;
        solve(x, &s.sketch)?;
        let actual = handle_tangent(handle)?;
        let measured = dot(axis, actual).clamp(-1., 1.).acos();
        let transverse = dot(tangent, actual) - dot(axis, tangent) * dot(axis, actual);
        ensure!(
            (measured - angle).abs() < 1e-6
                && transverse > 0.
                && line.obj("StartSketchPoint")?.same(pivot)?
                && line.flag("Construction")?
                && distance(point(&tip, true)?, end) < 1e-5,
            "Angle readback, tangent branch or construction axis changed unexpectedly"
        );
        Ok(
            json!({"axis":axis,"parameter":self.parameter,"initial_deg":initial.to_degrees(),
           "angle_deg":measured.to_degrees(),"driver_name":model.text("Name")?,
           "driver_expression":model.text("Expression")?,"line_key":key(&line)?,"dimension_key":key(&dim)?}),
        )
    }
}
impl FitHandleDriver {
    fn inspect(&self, x: &Ctx<'_>) -> Result<Snapshot> {
        let s = Snapshot::read(x, &self.sketch, true, self.index)?;
        ensure!(
            s.info["can_split"] == true && (1..=s.points.len()).contains(&self.point),
            "Select an editable spatial spline and a valid fit point"
        );
        fixed_polygon(&s)?;
        Ok(s)
    }
    fn build(&self, x: &Ctx<'_>, original: &Snapshot) -> Result<Value> {
        let before = self.inspect(x)?;
        ensure!(
            same_saved_geometry(&original.info, &before.info),
            "Stale geometry or copied fit spline identity changed"
        );
        let pivot = &before.points[self.point - 1];
        let handle = before.curve.make("GetHandle", vec![pivot.as_arg()])?;
        let handle_key = key(&handle)?;
        let initial = 10. * handle.number("Length")?;
        let weight = handle.number("Weight")?;
        let formula = calibration(&self.parameter, initial, weight)?;
        let users = x.c.obj("Parameters")?.obj("UserParameters")?;
        let span = users.make(
            "AddByValue",
            vec![
                self.parameter.as_str().into(),
                (self.length_mm / 10.).into(),
                "mm".into(),
            ],
        )?;
        ensure!(
            span.text("Name")? == self.parameter,
            "Length parameter name conflict"
        );
        let dims = before.sketch.obj("DimensionConstraints3D")?;
        let dim = dims.make(
            "AddLineLength",
            vec![handle.as_arg(), missing(), false.into()],
        )?;
        ensure!(
            !dim.flag("Driven")?,
            "Inventor created a reference instead of a driver"
        );
        solve(x, &before.sketch)?;
        let driver = dim.obj("Parameter")?;
        driver.set("Expression", formula.as_str())?;
        solve(x, &before.sketch)?;
        let angle = self
            .angle
            .as_ref()
            .map(|spec| spec.build(x, &before, pivot, &handle))
            .transpose()?;
        let after = self.inspect(x)?;
        before.verify_identity(&after, 1 + usize::from(self.angle.is_some()))?;
        verify_points(&after.curve, &before.points, before.measured.closed)?;
        ensure!(
            before.info["source"]["points_mm"] == after.info["source"]["points_mm"]
                && before.info["fit_point_keys"] == after.info["fit_point_keys"],
            "Unexpected fit point or constraint changes"
        );
        for (id, (rule, signature)) in &before.rules {
            let (c, current) = after.rules.get(id).context("Missing original constraint")?;
            let mut expected = signature.clone();
            if signature["type"] == 83971328 && signature["driven"] == true {
                expected["value"] = current["value"].clone();
            }
            ensure!(
                rule.same(c)? && &expected == current,
                "Original dimension or constraint changed"
            );
        }
        let measured = after.curve.make("GetHandle", vec![pivot.as_arg()])?;
        let actual = 10. * measured.number("Length")?;
        let target_weight = weight * self.length_mm / initial;
        let axis = &before.measured.handles;
        let updated = &after.measured.handles;
        ensure!(
            axis.len() == updated.len()
                && axis.iter().zip(updated).all(|(a, b)| {
                    let wanted = if a.point == self.point {
                        target_weight
                    } else {
                        a.weight
                    };
                    a.point == b.point
                        && (b.weight - wanted).abs() <= 1e-7 * wanted
                        && ((self.angle.is_some() && a.point == self.point)
                            || a.tangent
                                .iter()
                                .zip(&b.tangent)
                                .all(|(u, v)| (u - v).abs() <= 1e-7))
                }),
            "Unexpected handle rotation or weight"
        );
        let start = point(&measured.obj("StartSketchPoint")?, true)?;
        let end = point(&measured.obj("EndSketchPoint")?, true)?;
        ensure!(
            handle.same(&measured)?
                && key(&measured)? == handle_key
                && (distance(start, end) - self.length_mm).abs() < 1e-5
                && (actual - self.length_mm).abs() < 1e-5
                && (10. * span.number("ModelValue")? - actual).abs() < 1e-5
                && (driver.number("ModelValue")? - target_weight).abs() < 1e-7
                && driver.obj("DrivenBy")?.int("Count")? == 1
                && driver.obj("DrivenBy")?.item(1)?.same(&span)?,
            "Failed to verify native weight driver, user parameter or measured handle span"
        );
        Ok(
            json!({"sketch":self.sketch,"source_key":after.info["reference_hash"],"handle_key":handle_key,
            "angle":angle,"tangent":handle_tangent(&measured)?,"point":self.point,"parameter":self.parameter,"length_mm":actual,
            "initial_length_mm":initial,"weight":target_weight,"unit_span_mm":initial/weight,
            "driver_name":driver.text("Name")?,"driver_expression":driver.text("Expression")?,
            "dimension_key":key(&dim)?,"geometry":after.info["geometry"],
            "scope":"Calibrated length requires the original fixed fit points, fit method and model scale."}),
        )
    }
}
pub fn fit_handle_driver(a: &Obj, p: FitHandleDriver) -> Result<Value> {
    ensure!((1e-4..=1e5).contains(&p.length_mm), "Invalid target length");
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let original = p.inspect(&x)?;
    ensure!(
        original.info["fingerprint"] == p.fingerprint
            && original.info["geometry_version"] == p.geometry_version,
        "Stale spatial handle fingerprint or geometry version"
    );
    let result =
        crate::modeling::ipt_trial::edit(&x, "MCP drive spatial handle", p.commit, |ctx| {
            p.build(ctx, &original)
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
    fn native_angular_orientation() -> Result<()> {
        assert_eq!(angle_expression("AxisAngle", 0.5, 0.5)?, "AxisAngle");
        assert_eq!(
            angle_expression("AxisAngle", std::f64::consts::PI - 0.5, 0.5)?,
            "180 deg - AxisAngle"
        );
        assert!(angle_expression("AxisAngle", 0.1, 0.5).is_err());
        Ok(())
    }
    #[test]
    fn handle_length_formula_requires_independent_mm_parameter() -> Result<()> {
        assert_eq!(
            calibration("Mcp_Span", 8., 2.)?,
            "Mcp_Span / (4.000000000000000 mm)"
        );
        for name in ["", "2X", "a + b", "d1/5", "x)"] {
            assert!(calibration(name, 8., 1.).is_err())
        }
        assert!(calibration("Valid", 0., 1.).is_err());
        assert!(calibration("Valid", 8., 0.).is_err());
        Ok(())
    }
}
