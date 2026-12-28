//! Build only the section on an arbitrary IAM work plane. No temporary
//! replacement sweep and no approximation of the source or guide.
use super::*;
use travel::spatial::Data;

pub(super) fn data(tool: &Tool) -> Result<&Data> {
    let d = tool
        .travel
        .as_ref()
        .and_then(|v| v.spatial.as_ref())
        .context("Missing spatial sweep")?;
    ensure!(
        d.stages.is_empty()
            && d.source.is_empty()
            && !d.path.is_empty()
            && d.path
                .iter()
                .chain(d.rail.iter().flatten())
                .all(|l| l.spatial && l.source_3d.is_some()),
        "Use fully bound cubic 3D sources, no approximation or split features"
    );
    Ok(d)
}

pub(super) fn review(
    c: &Obj,
    p: &AssemblyCut,
    plan: &Preview,
    spec: &SpatialPreparation,
) -> Result<()> {
    check::label(&spec.sketch_name)?;
    ensure!(
        spec.confirm_profile_only
            && p.cut.pattern.is_none()
            && plan.report["can_apply"] == false
            && plan.report["proxy_binding"] == spec.expected_proxy_binding
            && plan.report["ordered_proxy_chains"]["path"]["verified"] == true,
        "Confirm section-only creation with a fresh complete proxy binding"
    );
    data(&plan.tool)?;
    let sketches = c.obj("Sketches")?;
    for i in 1..=sketches.int("Count")? {
        ensure!(
            !sketches
                .item(i)?
                .text("Name")?
                .eq_ignore_ascii_case(&spec.sketch_name),
            "Section sketch name already exists"
        );
    }
    Ok(())
}

pub(super) fn section(x: &Ctx<'_>, plan: &Preview, spec: &SpatialPreparation) -> Result<Value> {
    let d = data(&plan.tool)?;
    let state = Snapshot::read(x.c)?;
    let before = counts(x.c)?;
    let f = &plan.tool.frame;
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
    sketch.set("Name", spec.sketch_name.as_str())?;
    let points = sketch.obj("SketchPoints")?;
    let rules = sketch.obj("GeometricConstraints")?;
    let profile = travel_native::spatial::section_profile(x, &sketch, &plan.tool, f, d, |point| {
        let world = f.world(point);
        let xy = sketch.make("ModelToSketchSpace", vec![x.p3(world)?.as_arg()])?;
        let pt = points.make("Add", vec![xy.as_arg(), false.into()])?;
        rules.call("AddGround", vec![pt.as_arg()])?;
        ensure!(
            select::distance(xyz(&pt.obj("Geometry3d")?)?, world) < 1e-5,
            "Section point moved"
        );
        Ok(pt)
    })?;
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?
            && sketch.int("HealthStatus")? == 11778
            && sketch.text("Name")? == spec.sketch_name
            && sketch.same(&x.c.obj("Sketches")?.item(spec.sketch_name.as_str())?)?,
        "Assembly section did not rebuild"
    );
    let area = audit::section(
        &profile,
        f,
        d,
        plan.tool.plan.as_ref().context("No profile")?,
    )?;
    let after = counts(x.c)?;
    ensure!(
        after[0] == before[0]
            && after[2] == before[2] + 1
            && after[3] == before[3] + 1
            && after[4] == before[4],
        "Expected one new sketch and plane, no feature or work axis"
    );
    state.verify(&Snapshot::read(x.c)?)?;
    let mut report = json!({"cut":plan.report["cut"]});
    bindings(x.c, &plan.tool, true, &mut report);
    ensure!(
        proxy_binding(&x.d.text("InternalName")?, &report)?.as_ref()
            == Some(&spec.expected_proxy_binding),
        "Source path or guide changed while building the section"
    );
    let path = d
        .path
        .iter()
        .filter_map(|l| l.source_3d.as_ref())
        .collect::<Vec<_>>();
    let mut selection = json!({"feature_name":report["cut"]["name"],"operation":"cut",
        "participants":report["cut"]["participants"],"section":spec.sketch_name,"path":path});
    if let Some(rail) = &d.rail {
        selection["guide"] = json!(
            rail.iter()
                .filter_map(|l| l.source_3d.as_ref())
                .collect::<Vec<_>>()
        );
        selection["profile_scaling"] = json!(if d.scaled { "xy" } else { "none" });
    } else {
        selection["profile_orientation"] = json!("normal");
    }
    Ok(
        json!({"profile_only":true,"sweep_created":false,"removed_mm3":0.0,"saved":false,
        "selection_order":selection,
        "sketch_name":spec.sketch_name,"sketch_key":feature_key(&sketch)?,"plane_name":plane.text("Name")?,
        "section_mm2":area,"proxy_binding":spec.expected_proxy_binding,"ordered_proxy_chains":report["ordered_proxy_chains"],
        "scope":"Native section only. Select this section and the listed original curves in the Inventor Sweep command. Use assembly_sweep_audit after completing the sweep."}),
    )
}
