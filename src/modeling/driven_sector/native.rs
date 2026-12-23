use super::*;
use select::distance;

fn plane_data(plane: &Obj) -> Result<(P3, P3)> {
    let g = plane.obj("Plane")?;
    Ok((
        xyz(&g.obj("RootPoint")?)?,
        unit(inspect::vector(&g.obj("Normal")?)?)?,
    ))
}
fn reference(
    axis: &Obj,
    base: &Obj,
    origin: &Obj,
    direction: Direction,
    angles: [f64; 2],
) -> Result<Frame> {
    let line = axis.obj("Line")?;
    let root = xyz(&line.obj("RootPoint")?)?;
    let dir = unit(inspect::vector(&line.obj("Direction")?)?)?;
    let at = xyz(&origin.obj("Point")?)?;
    ensure!(
        norm(cross(sub(at, root), dir)) < 1e-6,
        "Sketch origin is not on the work axis"
    );
    let (p, n) = plane_data(base)?;
    ensure!(
        dot(n, sub(at, p)).abs() < 1e-6,
        "Reference plane misses the axis"
    );
    Frame::new(at, dir, n, direction, angles)
}
fn check_sketch(frame: &Frame, sketch: &Obj) -> Result<()> {
    let app = sketch.obj("Application")?;
    for [x, y] in [[0., 0.], [10., 0.], [0., 10.]] {
        let q = sketch.make("SketchToModelSpace", vec![point(&app, x, y)?.as_arg()])?;
        ensure!(
            distance(xyz(&q)?, frame.at([x, y], frame.start)) <= 1e-6,
            "Unexpected start sketch origin, radial direction or axis"
        );
    }
    Ok(())
}
fn check_plane(frame: &Frame, plane: &Obj) -> Result<()> {
    let (root, normal) = plane_data(plane)?;
    ensure!(
        dot(normal, sub(frame.origin, root)).abs() < 1e-6
            && distance(normal, cross(frame.axis, frame.ray(frame.start))) < 1e-7,
        "Incorrect angular start plane or normal"
    );
    Ok(())
}
fn rebuild(x: &Ctx<'_>) -> Result<()> {
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?,
        "Sector rebuild failed"
    );
    Ok(())
}
fn driver_names(name: &str) -> [String; 2] {
    let [a, b, _] = names(name);
    [a, b]
}
fn compact(s: &str) -> String {
    s.chars().filter(|c| !c.is_whitespace()).collect()
}

pub(in crate::modeling) struct Drivers {
    pub(in crate::modeling) parameters: [Obj; 2],
    pub(in crate::modeling) direction: i32,
    pub(in crate::modeling) report: Value,
}
/// Re-identify the generated feature without relying on the feature name
/// alone. Protect both formulas and all of their direct native references.
pub(in crate::modeling) fn read_drivers(c: &Obj, f: &Obj, name: &str) -> Result<Drivers> {
    ensure!(
        !f.flag("IsTwoDirectional")? && f.int("ExtentType")? == 20738,
        "Expected a single driven angle extent"
    );
    let extent = f.obj("Extent")?;
    let direction = extent.int("Direction")?;
    let dir = match direction {
        20993 => Direction::Positive,
        20994 => Direction::Negative,
        _ => bail!("Expected a one-sided extent"),
    };
    let [a, b, start] = names(name);
    let list = c.obj("Parameters")?.obj("UserParameters")?;
    let user_angles = [list.item(a.as_str())?, list.item(b.as_str())?];
    let degrees = [
        user_angles[0].number("Value")?.to_degrees(),
        user_angles[1].number("Value")?.to_degrees(),
    ];
    let total = extent.obj("Angle")?;
    let sweep = total.text("Expression")?;
    ensure!(
        compact(&sweep) == format!("{a}+{b}")
            && (total.number("Value")?.to_degrees() - degrees.iter().sum::<f64>()).abs() < 1e-7,
        "Sector angle formula changed"
    );
    let sketch = c
        .obj("Sketches")?
        .item(f.obj("Profile")?.obj("Parent")?.text("Name")?.as_str())?;
    let plane = c.obj("WorkPlanes")?.item(start.as_str())?;
    let def = plane.obj("Definition")?;
    let tilt = def.obj("Angle")?;
    let expr = tilt.text("Expression")?;
    let formula = compact(&expr).replace(['°', '度'], "deg");
    ensure!(
        formula == b || formula == format!("360deg-{b}"),
        "Sector start formula changed"
    );
    for (model, inputs) in [(&total, &user_angles[..]), (&tilt, &user_angles[1..])] {
        let dependencies = model.obj("DrivenBy")?;
        ensure!(
            dependencies.int("Count")? as usize == inputs.len(),
            "Incorrect number of sector drivers"
        );
        for user in inputs {
            let mut found = false;
            for i in 1..=dependencies.int("Count")? {
                found |= dependencies.item(i)?.same(user)?;
            }
            ensure!(found, "Sector expression lost a user parameter");
        }
    }
    let origin = sketch.obj("OriginPoint")?;
    let base = def.obj("Plane")?;
    let axis = def.obj("Line")?;
    ensure!(
        axis.int("Type")? == 83891200
            && c.obj("WorkAxes")?
                .item(axis.text("Name")?.as_str())?
                .same(&axis)?,
        "Expected the original work axis on the angular plane"
    );
    ensure!(
        sketch.same(&f.obj("Profile")?.obj("Parent")?)?,
        "Sector profile no longer belongs to the original sketch"
    );
    ensure!(
        sketch.obj("PlanarEntity")?.same(&plane)?,
        "Sector sketch plane changed"
    );
    // RevolveFeature can return the projection it created in the section
    // instead of the WorkAxis passed to AddByAngle. Follow just this one
    // local projection. A coincident or renamed line is not sufficient.
    for (owner, entity) in [
        ("revolution", f.obj("AxisEntity")?),
        ("sketch", sketch.obj("AxisEntity")?),
    ] {
        let ty = entity.int("Type")?;
        let axis_matches = if ty == 83891200 {
            entity.same(&axis)?
        } else if ty == 83896064 {
            entity.flag("Reference")?
                && entity.obj("Parent")?.same(&sketch)?
                && entity.obj("ReferencedEntity")?.same(&axis)?
        } else {
            false
        };
        ensure!(axis_matches, "Sector {owner} axis changed (type {ty})");
    }
    let frame = reference(&axis, &base, &origin, dir, degrees)?;
    check_plane(&frame, &plane)?;
    check_sketch(&frame, &sketch)?;
    let report = json!({"frame":frame.report(),"sketch":sketch.text("Name")?,"axis":axis.text("Name")?,
        "origin_point":origin.text("Name")?,"reference_plane":base.text("Name")?,"start_plane":start,
        "start_expression":expr,"sweep_expression":sweep,"start_parameter":tilt.text("Name")?,"sweep_parameter":total.text("Name")?});
    Ok(Drivers {
        parameters: user_angles,
        direction,
        report,
    })
}
fn check_cap(f: &Obj, frame: &Frame, field: &str, deg: f64) -> Result<()> {
    let faces = f.obj(field)?;
    ensure!(faces.int("Count")? > 0, "Missing {field} on sector");
    for i in 1..=faces.int("Count")? {
        let face = faces.item(i)?;
        let delta = sub(xyz(&face.obj("PointOnFace")?)?, frame.origin);
        let radial = unit(sub(delta, mul(frame.axis, dot(delta, frame.axis))))?;
        ensure!(
            face.int("SurfaceType")? == 5890 && distance(radial, frame.ray(deg)) < 1e-6,
            "Sector cap is on the wrong side of the axis"
        );
    }
    Ok(())
}
impl SectorRevolve {
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let (sketch_name, reference_name) = self.section.support()?;
        let axis = x.axis(&self.axis)?;
        let base = x.plane(reference_name)?;
        let points = x.c.obj("WorkPoints")?;
        let origin = if let Some(name) = &self.origin_point {
            points.item(name.as_str())?
        } else {
            points.item(1)?
        };
        let frame = reference(&axis, &base, &origin, self.direction, self.angles_deg)?;
        let [a, b, start] = names(&self.name);
        let params = x.c.obj("Parameters")?.obj("UserParameters")?;
        for (driver, deg) in driver_names(&self.name).iter().zip(self.angles_deg) {
            let param = params.make(
                "AddByValue",
                vec![
                    driver.as_str().into(),
                    deg.to_radians().into(),
                    11279.into(),
                ],
            )?;
            ensure!(param.text("Name")? == *driver, "Angle driver name conflict");
        }
        // Calibrate using a non-quadrant angle. Plane definitions may choose
        // either sign with respect to the axis. Do this before adding a sketch.
        let plane = x.c.obj("WorkPlanes")?.make(
            "AddByLinePlaneAndAngle",
            vec![
                axis.as_arg(),
                base.as_arg(),
                37_f64.to_radians().into(),
                false.into(),
            ],
        )?;
        plane.set("Name", start.as_str())?;
        let (_, test) = plane_data(&plane)?;
        let rot = |d| cross(frame.axis, frame.ray(d));
        let calibration = if dot(test, rot(37.)).abs() > 1. - 1e-10 {
            1.
        } else {
            ensure!(
                dot(test, rot(-37.)).abs() > 1. - 1e-10,
                "Unexpected work plane angle convention"
            );
            -1.
        };
        let expr = if calibration * frame.start > 0. {
            b.clone()
        } else {
            format!("360 deg - {b}")
        };
        plane
            .obj("Definition")?
            .obj("Angle")?
            .set("Expression", expr.as_str())?;
        rebuild(x)?;
        if dot(plane_data(&plane)?.1, rot(frame.start)) < 0. {
            plane.call("FlipNormal", vec![])?;
            rebuild(x)?;
        }
        check_plane(&frame, &plane)?;
        plane.set("Visible", false)?;
        let sketch = x.c.obj("Sketches")?.make(
            "AddWithOrientation",
            vec![
                plane.as_arg(),
                axis.as_arg(),
                true.into(),
                true.into(),
                origin.as_arg(),
                false.into(),
            ],
        )?;
        check_sketch(&frame, &sketch)?;
        let mut predicted = None;
        let (profile, section) = match &self.section {
            SectorSection::Polygons { loops_mm, .. } => {
                sketch.set("Name", sketch_name)?;
                let plan = Plan::new(loops_mm)?;
                let mut summary = frame.predict(&plan)?;
                predicted = summary["swept_volume_mm3"].as_f64();
                summary.as_object_mut().unwrap().remove("caps");
                let pts = sketch.obj("SketchPoints")?;
                (
                    plan.sketch_profile(&sketch, |p| {
                        pts.make("Add", vec![x.p2(p)?.as_arg(), false.into()])
                    })?,
                    summary,
                )
            }
            SectorSection::Constrained {
                sketch: spec,
                contours,
            } => {
                let summary = spec.execute_on(x, sketch.clone())?;
                (
                    x.contour_profile(sketch_name, self.operation, contours)?,
                    summary,
                )
            }
        };
        ensure!(
            sketch.text("Name")? == sketch_name,
            "Sector sketch name changed"
        );
        if matches!(&self.section, SectorSection::Constrained { .. }) {
            for i in 1..=profile.int("Count")? {
                let path = profile.item(i)?;
                for j in 1..=path.int("Count")? {
                    let range = path
                        .item(j)?
                        .obj("Curve")?
                        .obj("Evaluator")?
                        .obj("RangeBox")?;
                    ensure!(
                        range.obj("MinPoint")?.number("Y")? >= -1e-7,
                        "Contour extends below the rotation axis"
                    );
                }
            }
        }
        if self.operation != Operation::Surface {
            let props = profile.obj("RegionProperties")?;
            let radius = props.obj("Centroid")?.number("Y")? * 10.;
            let volume = props.number("Area")?
                * 100.
                * radius
                * (frame.end - frame.start).abs().to_radians();
            ensure!(
                volume > 0. && predicted.is_none_or(|v| (v - volume).abs() <= 1e-5 + v * 1e-6),
                "Check profile area, centroid and positive radius"
            );
            predicted = Some(volume);
        }
        let list = x.features()?.obj("RevolveFeatures")?;
        let count = list.int("Count")?;
        let formula = format!("{a} + {b}");
        let f = list.make(
            "AddByAngle",
            vec![
                profile.as_arg(),
                axis.as_arg(),
                formula.as_str().into(),
                self.direction.code(),
                self.operation.code(),
            ],
        )?;
        if let Some(ids) = &self.affected_bodies {
            f.call("SetAffectedBodies", vec![x.bodies(ids)?.as_arg()])?;
        }
        let mut result = finish_feature(f.clone(), &self.name)?;
        rebuild(x)?;
        ensure!(
            list.int("Count")? == count + 1
                && f.text("Name")? == self.name
                && f.int("HealthStatus")? == 11778,
            "Expected exactly one healthy revolution"
        );
        let checked = read_drivers(x.c, &f, &self.name)?;
        ensure!(
            checked.direction == i32::try_from(&self.direction.code())?
                && f.int("Operation")? == i32::try_from(&self.operation.code())?,
            "Unexpected revolution direction or operation"
        );
        for (p, expected) in checked.parameters.iter().zip(self.angles_deg) {
            ensure!(
                (p.number("Value")?.to_degrees() - expected).abs() < 1e-7,
                "User angle driver mismatch"
            );
        }
        if self.operation == Operation::NewBody {
            check_cap(&f, &frame, "StartFaces", frame.start)?;
            check_cap(&f, &frame, "EndFaces", frame.end)?;
            let bodies = f.obj("SurfaceBodies")?;
            let mut measured = 0.;
            for i in 1..=bodies.int("Count")? {
                measured += bodies.item(i)?.volume_cm3()? * 1000.;
            }
            let expected = predicted.context("Missing sweep volume")?;
            ensure!(
                (measured - expected).abs() <= 1e-4 + expected * 1e-4,
                "Unexpected sector volume, expected {expected}, measured {measured}"
            );
            result["measured_volume_mm3"] = json!(measured);
        }
        result["construction"] = json!("rotated_start_plane");
        result["native_two_directional"] = json!(false);
        result["drivers"] = checked.report;
        result["user_parameters"] = json!([a, b]);
        result["section"] = section;
        result["swept_volume_mm3"] = json!(predicted);
        Ok(result)
    }
}
