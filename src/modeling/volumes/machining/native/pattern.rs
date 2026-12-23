//! Create Inventor feature patterns from a just-verified assembly cut.
//! Match native element transforms to the reviewed layout, independent
//! of the ordering of a 2-D pattern in Inventor.
use super::super::pattern::{Layout, Pattern, Pose};
use super::*;
pub(super) const ADJUST: i32 = 47362;

fn axis(x: &Ctx<'_>, point: P3, dir: P3) -> Result<Obj> {
    let a = x.c.obj("WorkAxes")?.make(
        "AddFixed",
        vec![x.p3(point)?.as_arg(), x.unit(dir)?.as_arg(), false.into()],
    )?;
    a.set("Visible", false)?;
    Ok(a)
}
fn planar(f: &Frame, angle: f64) -> P3 {
    let (s, c) = angle.to_radians().sin_cos();
    add(mul(f.x, c), mul(f.y, s))
}
struct LocatorSketch {
    sketch: Obj,
    base: Obj,
    points: Vec<(Obj, P3)>,
}
impl LocatorSketch {
    fn build(x: &Ctx<'_>, f: &Frame, points: &[P2]) -> Result<Self> {
        let plane = x.c.obj("WorkPlanes")?.make(
            "AddFixed",
            vec![
                x.p3(f.origin)?.as_arg(),
                x.unit(f.x)?.as_arg(),
                x.unit(f.y)?.as_arg(),
                false.into(),
            ],
        )?;
        plane.set("Visible", false)?;
        let sketch =
            x.c.obj("Sketches")?
                .make("Add", vec![plane.as_arg(), false.into()])?;
        let collection = sketch.obj("SketchPoints")?;
        let constraints = sketch.obj("GeometricConstraints")?;
        let mut created = Vec::new();
        for &locator in points {
            let world = f.world(locator);
            let uv = sketch.make("ModelToSketchSpace", vec![x.p3(world)?.as_arg()])?;
            let point = collection.make("Add", vec![uv.as_arg(), true.into()])?;
            constraints.call("AddGround", vec![point.as_arg()])?;
            created.push((point, world));
        }
        sketch.call("Solve", vec![])?;
        let base = created.first().context("Missing anchor")?.0.clone();
        let result = Self {
            sketch,
            base,
            points: created,
        };
        result.verify()?;
        Ok(result)
    }
    fn verify(&self) -> Result<()> {
        for (point, world) in &self.points {
            ensure!(
                point.flag("HoleCenter")?
                    && select::distance(xyz(&point.obj("Geometry3d")?)?, *world) < 1e-5,
                "Sketch locator position or type changed"
            );
        }
        Ok(())
    }
}
fn create(
    x: &Ctx<'_>,
    seed: &Obj,
    plan: &Preview,
    pattern: &Pattern,
) -> Result<(Obj, Option<LocatorSketch>)> {
    let f = &plan.tool.frame;
    let mut locator = None;
    let all = x.c.obj("Features")?;
    let parents = x.collection()?;
    parents.call("Add", vec![seed.as_arg()])?;
    let (collection, definition) = match pattern.layout {
        Layout::Rectangular {
            columns,
            column_spacing_mm,
            rows,
            row_spacing_mm,
            angle_deg,
        } => {
            let col = all.obj("RectangularPatternFeatures")?;
            let dir = planar(f, angle_deg.unwrap_or(0.));
            let first = axis(x, f.origin, dir)?;
            let def = col.make(
                "CreateDefinition",
                vec![
                    parents.as_arg(),
                    first.as_arg(),
                    true.into(),
                    (columns as i32).into(),
                    (column_spacing_mm / 10.).into(),
                ],
            )?;
            if let Some(spacing) = row_spacing_mm {
                let second = axis(x, f.origin, cross(f.z, dir))?;
                def.set_ref("YDirectionEntity", &second)?;
                def.set("NaturalYDirection", true)?;
                def.set("YCount", rows.context("Missing row count")? as i32)?;
                def.set("YSpacing", spacing / 10.)?;
            }
            def.set("ComputeType", ADJUST)?;
            (col, def)
        }
        Layout::Circular {
            center_mm,
            count,
            step_deg,
        } => {
            let col = all.obj("CircularPatternFeatures")?;
            let line = axis(x, f.world(center_mm), f.z)?;
            // CreateDefinition returns Nothing in Inventor 2023 IAMs.
            let feature = col.make(
                "Add",
                vec![
                    parents.as_arg(),
                    line.as_arg(),
                    (step_deg > 0.).into(),
                    (count as i32).into(),
                    drill_deg(step_deg.abs()),
                    false.into(),
                    ADJUST.into(),
                ],
            )?;
            feature.set("Name", pattern.name.as_str())?;
            return Ok((feature, None));
        }
        Layout::Sketch { .. } | Layout::AlongPolyline { .. } | Layout::AlongCurve { .. } => {
            let col = all.obj("SketchDrivenPatternFeatures")?;
            let sk = LocatorSketch::build(
                x,
                f,
                plan.tool
                    .copies
                    .locators
                    .as_deref()
                    .context("Missing sketch pattern points")?,
            )?;
            let def = col.make(
                "CreateDefinition",
                vec![parents.as_arg(), sk.sketch.as_arg(), sk.base.as_arg()],
            )?;
            def.set("ComputeType", ADJUST)?;
            let affected = x.collection()?;
            for key in &plan.copy_names {
                affected.call("Add", vec![key.resolve(x.c)?.as_arg()])?;
            }
            def.set_ref("AffectedOccurrences", &affected)?;
            locator = Some(sk);
            (col, def)
        }
        Layout::Mirror {
            point_mm,
            axis_angle_deg,
        } => {
            let col = all.obj("MirrorFeatures")?;
            let plane = x.c.obj("WorkPlanes")?.make(
                "AddFixed",
                vec![
                    x.p3(f.world(point_mm))?.as_arg(),
                    x.unit(planar(f, axis_angle_deg))?.as_arg(),
                    x.unit(f.z)?.as_arg(),
                    false.into(),
                ],
            )?;
            plane.set("Visible", false)?;
            let def = col.make(
                "CreateDefinition",
                vec![parents.as_arg(), plane.as_arg(), ADJUST.into()],
            )?;
            (col, def)
        }
    };
    let feature = collection.make(
        if locator.is_some() {
            "Add"
        } else {
            "AddByDefinition"
        },
        vec![definition.as_arg()],
    )?;
    feature.set("Name", pattern.name.as_str())?;
    Ok((feature, locator))
}
fn matches(f: &Frame, pose: &Pose, matrix: [P3; 3], translation: P3) -> bool {
    let rotate = |p| matrix.map(|row| dot(row, p));
    let origin = add(rotate(f.origin), translation);
    select::distance(origin, f.world(pose.translation)) < 1e-5
        && [f.x, f.y, f.z]
            .into_iter()
            .zip(pose.axes(f))
            .all(|(a, b)| select::distance(rotate(a), b) < 1e-8)
}
// A definition can return an internal kBeyondStopNodeHealth copy.
// Verify the actual consumed sketch and, for holes, shared center identities.
pub(super) fn same_parent(parent: &Obj, seed: &Obj) -> Result<bool> {
    if parent.same(seed)? {
        return Ok(true);
    }
    if parent.int("Type")? != seed.int("Type")? || parent.int("HealthStatus")? != 11785 {
        return Ok(false);
    }
    if seed.int("Type")? == 83912192 {
        if !parent.obj("Sketch")?.same(&seed.obj("Sketch")?)? {
            return Ok(false);
        }
        let a = parent.obj("HoleCenterPoints")?;
        let b = seed.obj("HoleCenterPoints")?;
        let n = a.int("Count")?;
        if n < 1 || n != b.int("Count")? {
            return Ok(false);
        }
        for i in 1..=n {
            if !a.item(i)?.same(&b.item(i)?)? {
                return Ok(false);
            }
        }
        return Ok(true);
    }
    let profile = |o: &Obj| o.obj("Profile")?.obj("Parent");
    profile(parent)?.same(&profile(seed)?)
}
fn mapping(feature: &Obj, tool: &Tool) -> Result<Vec<i32>> {
    let elements = feature.obj("PatternElements")?;
    let n = elements.int("Count")?;
    let poses = &tool.copies.poses;
    ensure!(
        n as usize == poses.len(),
        "Native pattern element count mismatch"
    );
    let mut ids = vec![0; n as usize];
    for i in 1..=n {
        let element = elements.item(i)?;
        let m = element.obj("Transform")?;
        let rows = iam::rotation(&m)?;
        let shift = xyz(&m.obj("Translation")?)?;
        let mut found = poses
            .iter()
            .enumerate()
            .filter(|(_, pose)| matches(&tool.frame, pose, rows, shift));
        let (idx, _) = found
            .next()
            .context("Unexpected native pattern transform")?;
        ensure!(
            ids[idx] == 0 && found.next().is_none() && (idx == 0) == (i == 1),
            "Duplicate or ambiguous pattern transform"
        );
        ids[idx] = i;
    }
    Ok(ids)
}
pub(super) fn apply(x: &Ctx<'_>, seed: &Obj, plan: &Preview, spec: &Pattern) -> Result<Value> {
    let tool = &plan.tool;
    let (feature, locator) = create(x, seed, plan, spec)?;
    let mut ids = vec![];
    if !matches!(spec.layout, Layout::Mirror { .. }) {
        ids = mapping(&feature, tool)?;
        let elems = feature.obj("PatternElements")?;
        for (pose, &id) in tool.copies.poses.iter().zip(&ids).skip(1) {
            if pose.suppressed {
                elems.item(id)?.set("Suppressed", true)?;
            }
        }
    }
    let def;
    let settings = if let Some(locator) = &locator {
        // This feature supports definition-level scope, not AddParticipant.
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                && !x.d.flag("RequiresUpdate")?,
            "Sketch pattern recompute failed"
        );
        verify_participation(&feature, &plan.copy_names, &spec.name)?;
        def = feature.obj("Definition")?;
        ensure!(
            def.obj("Sketch")?.same(&locator.sketch)?
                && def.obj("BasePoint")?.same(&locator.base)?,
            "Sketch pattern reference changed"
        );
        locator.verify()?;
        &def
    } else {
        configure(x, &feature, &plan.copy_names, &spec.name)?;
        &feature
    };
    let parents = settings.obj("ParentFeatures")?;
    ensure!(
        parents.int("Count")? == 1 && same_parent(&parents.item(1)?, seed)?,
        "Unexpected pattern parent"
    );
    ensure!(
        settings.int("ComputeType")? == ADJUST,
        "Unexpected pattern compute method"
    );
    if let Layout::Mirror {
        point_mm,
        axis_angle_deg,
    } = spec.layout
    {
        let f = &tool.frame;
        let plane = feature.obj("MirrorPlaneEntity")?.obj("Plane")?;
        let normal = unit(inspect::vector(&plane.obj("Normal")?)?)?;
        let root = xyz(&plane.obj("RootPoint")?)?;
        let expected = cross(planar(f, axis_angle_deg), f.z);
        ensure!(
            dot(normal, expected).abs() > 1. - 1e-10
                && dot(normal, sub(root, f.world(point_mm))).abs() < 1e-5,
            "Native mirror plane mismatch"
        );
    } else {
        let elems = feature.obj("PatternElements")?;
        ensure!(
            elems.int("Count")? as usize == ids.len(),
            "Pattern count changed"
        );
        for (pose, &id) in tool.copies.poses.iter().zip(&ids) {
            let element = elems.item(id)?;
            ensure!(
                element.flag("Suppressed")? == pose.suppressed,
                "Pattern suppression mismatch"
            );
            if !pose.suppressed {
                let m = element.obj("Transform")?;
                ensure!(
                    matches(
                        &tool.frame,
                        pose,
                        iam::rotation(&m)?,
                        xyz(&m.obj("Translation")?)?
                    ),
                    "Pattern moved after update"
                );
            }
        }
    }
    Ok(
        json!({"name":spec.name,"participants":plan.copy_names,"active_count":tool.copies.active().count(),
        "native_indices":if ids.is_empty(){None}else{Some(ids)},"health":feature.int("HealthStatus")?}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rotated_assembly_frame_transform() {
        let f = Frame {
            origin: [10., 20., 30.],
            x: [0., 1., 0.],
            y: [0., 0., 1.],
            z: [1., 0., 0.],
        };
        let pose = Pose {
            matrix: [[0., -1.], [1., 0.]],
            translation: [2., 4.],
            suppressed: false,
        };
        let m = [[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]];
        assert!(matches(&f, &pose, m, [0., 52., 14.]));
        assert!(!matches(&f, &pose, m, [0., 52., 14.001]));
        assert!(!matches(&f, &pose, [f.x, f.y, f.z], [0., 52., 14.]));
    }
}
