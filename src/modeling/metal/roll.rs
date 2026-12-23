//! Cylindrical constant-section roll made with a single-arc contour flange.
//! Inventor 2023 exposes no creation method on ContourRollFeatures.
use super::*;

request!(RolledSheet {
    document_id: String,
    geometry_version: String,
    name: String,
    inner_radius_mm: f64,
    width_mm: f64,
    thickness_mm: f64,
    sweep_deg: f64,
    /// Optional independent check against the active linear unfolding rule.
    expected_k_factor: Option<f64>,
    /// Omit or set false to measure only on a private copy.
    commit: Option<bool>
});

fn check_dimensions(p: &RolledSheet) -> Result<()> {
    check::label(&p.name)?;
    for d in [p.inner_radius_mm, p.width_mm, p.thickness_mm] {
        ensure!(
            (0.01..=100_000.).contains(&d),
            "Use dimensions from 0.01 to 100000 mm"
        );
    }
    ensure!(
        (1.0..=359.0).contains(&p.sweep_deg),
        "Use a sweep between 1 and 359 degrees"
    );
    ensure!(
        p.expected_k_factor.is_none_or(|v| (0.0..=1.).contains(&v)),
        "Use a K factor from zero to one"
    );
    Ok(())
}

fn near(measured: f64, expected: f64, what: &str) -> Result<()> {
    ensure!(
        (measured - expected).abs() <= 1e-5 + 1e-6 * expected.abs(),
        "Unexpected {what}: measured {measured}, expected {expected}"
    );
    Ok(())
}

fn radii(b: &Obj) -> Result<[f64; 2]> {
    let faces = b.obj("Faces")?;
    let mut values = vec![];
    for i in 1..=faces.int("Count")? {
        let face = faces.item(i)?;
        if face.int("SurfaceType")? == 5891 {
            values.push(face.obj("Geometry")?.number("Radius")? * 10.);
        }
    }
    values.sort_by(f64::total_cmp);
    values
        .try_into()
        .map_err(|_| anyhow::anyhow!("Expected two cylindrical faces"))
}

pub fn rolled_sheet(a: &Obj, p: RolledSheet) -> Result<Value> {
    check_dimensions(&p)?;
    let (d, plain, c) = edit::sheet(a, &p.document_id)?;
    let x = Ctx {
        a,
        d: &d,
        c: &plain,
    };
    let version = c.text("ModelGeometryVersion")?;
    ensure!(version == p.geometry_version, "Stale sheet geometry");
    ensure!(
        c.obj("SurfaceBodies")?.int("Count")? == 0
            && c.obj("Features")?.int("Count")? == 0
            && !c.flag("HasFlatPattern")?,
        "Use an empty sheet metal IPT"
    );
    let old = c.obj("Thickness")?.text("Expression")?;
    let style = c.flag("UseSheetMetalStyleThickness")?;
    let commit = p.commit.unwrap_or(false);
    let result = ipt_trial::edit(&x, "MCP rolled sheet", commit, |part| {
        let d = part.d;
        let c = part.c.interface(Dispatch::SheetDefinition)?;
        ensure!(
            c.obj("Features")?.int("Count")? == 0
                && c.obj("SurfaceBodies")?.int("Count")? == 0
                && !c.flag("HasFlatPattern")?,
            "Sheet is no longer empty"
        );
        let theta = p.sweep_deg.to_radians();
        let r = p.inner_radius_mm;
        let w = p.width_mm;
        let t = p.thickness_mm;
        let features = c.obj("Features")?.interface(Dispatch::SheetFeatures)?;
        c.set("UseSheetMetalStyleThickness", false)?;
        c.obj("Thickness")?.set("Value", t / 10.)?;
        let sketch = c
            .obj("Sketches")?
            .make("Add", vec![c.obj("WorkPlanes")?.item(3)?.as_arg()])?;
        let arc = sketch.obj("SketchArcs")?.make(
            "AddByCenterStartSweepAngle",
            vec![
                point(a, 0., 0.)?.as_arg(),
                (r / 10.).into(),
                0_f64.into(),
                theta.into(),
            ],
        )?;
        let path = features.make("CreatePath", vec![arc.as_arg()])?;
        let coll = features.obj("ContourFlangeFeatures")?;
        let def = coll.make("CreateContourFlangeDefinition", vec![path.as_arg()])?;
        def.call(
            "SetDistanceExtent",
            vec![(w / 10.).into(), Direction::Positive.code()],
        )?;
        let f = coll.make("Add", vec![def.as_arg()])?;
        f.set("Name", p.name.as_str())?;
        ensure!(
            bool::try_from(&d.call("Update2", vec![false.into()])?)?
                && f.int("HealthStatus")? == 11778,
            "Rolled sheet did not rebuild"
        );
        let before = c.obj("SurfaceBodies")?.item(1)?.precise_volume_cm3()? * 1000.;
        let measured = radii(&c.obj("SurfaceBodies")?.item(1)?)?;
        near(measured[0], r, "inner radius")?;
        near(measured[1], r + t, "outer radius")?;
        let sweep = before / (w * t * (r + t * 0.5));
        near(sweep, theta, "sweep angle")?;
        c.call("Unfold", vec![])?;
        let fp = c.obj("FlatPattern")?;
        let flat = edit::flat(&c);
        fp.call("ExitEdit", vec![])
            .context("Could not return to folded model")?;
        let flat = flat?;
        let l = flat["length_mm"].as_f64().context("Missing flat length")?;
        let h = flat["width_mm"].as_f64().context("Missing flat width")?;
        let (axial, length) = if (w - h).abs() < (w - l).abs() {
            (h, l)
        } else {
            (l, h)
        };
        near(axial, w, "axial width")?;
        let k = (length / theta - r) / t;
        ensure!(
            (-1e-5..=1.00001).contains(&k),
            "Flat length outside inner and outer arc lengths"
        );
        if let Some(expected) = p.expected_k_factor {
            near(
                length,
                theta * (r + t * expected),
                "flat length for expected K factor",
            )?;
        }
        near(
            flat["volume_mm3"].as_f64().context("Missing flat volume")?,
            w * length * t,
            "flat volume",
        )?;
        let b = c.obj("SurfaceBodies")?.item(1)?;
        near(b.precise_volume_cm3()? * 1000., before, "refolded volume")?;
        near(
            c.obj("Thickness")?.number("Value")? * 10.,
            t,
            "sheet thickness",
        )?;
        ensure!(
            f.int("HealthStatus")? == 11778
                && radii(&b)?
                    .iter()
                    .zip(measured)
                    .all(|(x, y)| (x - y).abs() < 1e-6)
                && features.obj("ContourRollFeatures")?.int("Count")? == 0
                && coll.int("Count")? == 1,
            "Unexpected feature after refold"
        );
        Ok(
            json!({"feature":f.text("Name")?, "native_type":"ContourFlangeFeature","sketch":sketch.text("Name")?,
            "inner_radius_mm":measured[0],"outer_radius_mm":measured[1],"sweep_deg":sweep.to_degrees(),
            "width_mm":axial,"thickness_mm":t,"volume_mm3":before,"flat_pattern":flat,
            "developed_length_mm":length,"effective_k_factor":k,"refold_verified":true,
            "scope":"Constant cylindrical section on XY. The native feature is an arc contour flange."}),
        )
    });
    if !commit {
        ensure!(
            !c.flag("HasFlatPattern")?
                && c.obj("Thickness")?.text("Expression")? == old
                && c.flag("UseSheetMetalStyleThickness")? == style,
            "Flat pattern or sheet thickness changed after rollback"
        );
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn invalid_roll_parameters_are_rejected() {
        let mut r = RolledSheet {
            document_id: String::new(),
            geometry_version: String::new(),
            name: "Barrel".into(),
            inner_radius_mm: 30.,
            width_mm: 40.,
            thickness_mm: 2.,
            sweep_deg: 118.8,
            expected_k_factor: Some(0.44),
            commit: None,
        };
        assert!(check_dimensions(&r).is_ok());
        assert!(
            near(
                r.sweep_deg.to_radians() * (30. + 0.44 * 2.),
                64.02817155428,
                "length"
            )
            .is_ok()
        );
        r.sweep_deg = 360.;
        assert!(check_dimensions(&r).is_err());
        r.sweep_deg = 240.;
        r.expected_k_factor = Some(1.1);
        assert!(check_dimensions(&r).is_err());
    }
}
