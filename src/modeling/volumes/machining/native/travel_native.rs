use super::*;
pub(super) mod spatial;

pub(super) fn revolve(
    all: &Obj,
    sketch: &Obj,
    profile: &Obj,
    tool: &Tool,
    angle: f64,
    sense: f64,
    create: impl Fn(P2) -> Result<Obj>,
) -> Result<Obj> {
    // Keep the oriented axis outside any existing axial sketch edge.
    let end = tool
        .plan
        .as_ref()
        .context("Missing revolve profile")?
        .rings
        .iter()
        .flat_map(|r| &r.points)
        .map(|p| p[0])
        .fold(f64::NEG_INFINITY, f64::max);
    let a = create([end + 1., 0.])?;
    let b = create([end + 11., 0.])?;
    let line = sketch
        .obj("SketchLines")?
        .make("AddByTwoPoints", vec![a.as_arg(), b.as_arg()])?;
    line.set("Construction", true)?;
    sketch.call("Solve", vec![])?;
    let collection = all.obj("RevolveFeatures")?;
    let mut args = vec![profile.as_arg(), line.as_arg()];
    let method = if angle.abs() == 360. {
        "AddFull"
    } else {
        args.push(angle.abs().to_radians().into());
        args.push(
            if angle * sense > 0. {
                Direction::Positive
            } else {
                Direction::Negative
            }
            .code(),
        );
        "AddByAngle"
    };
    args.push(Operation::Cut.code());
    let f = collection.make(method, args)?;
    ensure!(f.obj("AxisEntity")?.same(&line)?, "Revolution axis changed");
    if method == "AddByAngle" {
        ensure!(
            f.obj("Extent")?.int("Direction")? == if angle * sense > 0. { 20993 } else { 20994 },
            "Revolution direction changed"
        );
    }
    Ok(f)
}

fn world(f: &Frame, p: P2) -> P3 {
    add(f.origin, add(mul(f.y, p[0]), mul(f.z, p[1])))
}
fn verify_path(path: &Obj, tool: &Tool) -> Result<()> {
    let legs = &tool.travel.as_ref().context("No path segments")?.legs;
    ensure!(
        path.int("Count")? as usize == legs.len(),
        "Sweep path count changed"
    );
    let mut prev = tool.frame.origin;
    for (i, leg) in legs.iter().enumerate() {
        let node = path.item(i as i32 + 1)?;
        let e = node.obj("SketchEntity")?;
        let mut start = xyz(&e.obj("StartSketchPoint")?.obj("Geometry3d")?)?;
        let mut end = xyz(&e.obj("EndSketchPoint")?.obj("Geometry3d")?)?;
        if node.flag("OpposedToSketchEntity")? {
            std::mem::swap(&mut start, &mut end);
        }
        let dest = world(&tool.frame, leg.end);
        ensure!(
            select::distance(start, prev) < 1e-5
                && select::distance(end, dest) < 1e-5
                && (e.number("Length")? * 10. - leg.length).abs() < 1e-5,
            "Sweep segment {} changed",
            i + 1
        );
        if let Some(mid) = leg.mid {
            let center = xyz(&e.obj("CenterSketchPoint")?.obj("Geometry3d")?)?;
            let radius = leg.length / leg.turn.abs();
            ensure!(
                (e.number("SweepAngle")?.abs() - leg.turn.abs()).abs() < 1e-7
                    && (select::distance(center, world(&tool.frame, mid)) - radius).abs() < 1e-5,
                "Sweep arc {} changed",
                i + 1
            );
        }
        prev = dest;
    }
    Ok(())
}

pub(super) fn sweep(x: &Ctx<'_>, all: &Obj, profile: &Obj, tool: &Tool) -> Result<Obj> {
    let f = &tool.frame;
    let plane = x.c.obj("WorkPlanes")?.make(
        "AddFixed",
        vec![
            x.p3(f.origin)?.as_arg(),
            x.unit(f.y)?.as_arg(),
            x.unit(f.z)?.as_arg(),
            false.into(),
        ],
    )?;
    plane.set("Visible", false)?;
    let sketch =
        x.c.obj("Sketches")?
            .make("Add", vec![plane.as_arg(), false.into()])?;
    let points = sketch.obj("SketchPoints")?;
    let constraints = sketch.obj("GeometricConstraints")?;
    let planar = |p: P2| sketch.make("ModelToSketchSpace", vec![x.p3(world(f, p))?.as_arg()]);
    let vertex = |p: P2| -> Result<Obj> {
        let pt = points.make("Add", vec![planar(p)?.as_arg(), false.into()])?;
        constraints.call("AddGround", vec![pt.as_arg()])?;
        Ok(pt)
    };
    let curves = x.collection()?;
    let mut a = vertex([0., 0.])?;
    for part in &tool.travel.as_ref().context("No sweep path")?.legs {
        let b = vertex(part.end)?;
        let entity = if let Some(mid) = part.mid {
            sketch.obj("SketchArcs")?.make(
                "AddByThreePoints",
                vec![a.as_arg(), planar(mid)?.as_arg(), b.as_arg()],
            )?
        } else {
            sketch
                .obj("SketchLines")?
                .make("AddByTwoPoints", vec![a.as_arg(), b.as_arg()])?
        };
        curves.call("Add", vec![entity.as_arg()])?;
        a = b;
    }
    sketch.call("Solve", vec![])?;
    let path = all.make("CreateSpecifiedPath", vec![curves.as_arg()])?;
    verify_path(&path, tool)?;
    let sweeps = all.obj("SweepFeatures")?;
    // In 2023 IAMs the general Add(SweepDefinition) can return E_FAIL
    // even when AddUsingPath succeeds. configure() reconciles participants
    // before measuring or returning the new feature.
    sweeps.make(
        "AddUsingPath",
        vec![
            profile.as_arg(),
            path.as_arg(),
            Operation::Cut.code(),
            59649.into(),
            0.0.into(),
        ],
    )
}

pub(super) fn verify(f: &Obj, profile: &Footprint, tool: &Tool) -> Result<Value> {
    let Some(path) = &tool.travel else {
        return Ok(Value::Null);
    };
    let mut v = path.report.clone();
    match profile {
        Footprint::Revolve { angle_deg, .. } => {
            if angle_deg.abs() == 360. {
                ensure!(
                    f.int("ExtentType")? == 20739,
                    "Expected a full native revolution"
                );
            } else {
                ensure!(
                    f.int("ExtentType")? == 20738,
                    "Expected native angle extent"
                );
                let parameter = f.obj("Extent")?.obj("Angle")?;
                ensure!(
                    (parameter.number("Value")?.abs().to_degrees() - angle_deg.abs()).abs() < 1e-6,
                    "Revolved cut angle changed"
                );
                v["angle_parameter"] = json!(parameter.text("Name")?);
            }
        }
        Footprint::Sweep { .. } => {
            let def = f.obj("Definition")?;
            ensure!(
                def.int("SweepType")? == 104449 && def.int("ProfileOrientation")? == 59649,
                "Native sweep orientation changed"
            );
            verify_path(&def.obj("Path")?, tool)?;
        }
        Footprint::SpatialSweep { .. } => spatial::verify(&f.obj("Definition")?, tool, None)?,
        _ => bail!("Unexpected path cut"),
    }
    Ok(v)
}
