use super::*;
use iam::layout::{AssemblyState, placements};

pub(super) mod audit;
pub(super) mod edit;
pub(super) mod finish;
mod preparation;
pub(super) mod variant;
use crate::modeling::isolation::{assembly_counts as counts, assembly_trial as trial};
pub(super) mod threads;
fn feature_key(obj: &Obj) -> Result<String> {
    let k = obj.read_key(0)?;
    ensure!(!k.is_empty(), "Empty reference key");
    Ok(references::hash(&k))
}
fn feature_history(c: &Obj, f: &Obj) -> Result<Value> {
    ensure!(
        c.end_of_assembly_features()?,
        "Move End of Features to the bottom before replacement"
    );
    let all = c.obj("Features")?;
    let mut order = vec![];
    let mut slot = None;
    for i in 1..=all.int("Count")? {
        let other = all.item(i)?;
        let name = other.text("Name")?;
        ensure!(
            other.int("HealthStatus")? == 11778 && !other.flag("Suppressed")?,
            "Unhealthy or suppressed assembly feature {name}"
        );
        let id = if other.same(f)? {
            slot = Some(i);
            None
        } else {
            Some(feature_key(&other)?)
        };
        order.push((name, id));
    }
    let mut sketches = vec![];
    let list = c.obj("Sketches")?;
    for i in 1..=list.int("Count")? {
        let sketch = list.item(i)?;
        sketches.push((sketch.text("Name")?, feature_key(&sketch)?));
    }
    sketches.sort();
    let index = slot.context("Feature missing from history")?;
    Ok(json!({"index":index,"order":order,"sketches":sketches,"counts":counts(c)?}))
}
struct Snapshot {
    layout: AssemblyState,
    nested: occurrence::NestedState,
    volumes: BTreeMap<OccPath, f64>,
}
impl Snapshot {
    fn read(c: &Obj) -> Result<Self> {
        let layout = AssemblyState::read(c, "", placements(c)?)?;
        let nodes = iam::occurrence_tree(c)?;
        let nested = occurrence::nested_state(&nodes)?;
        let mut values = BTreeMap::new();
        for node in nodes {
            ensure!(node.suppressed || !node.missing, "Missing occurrence");
            if node.part && !node.suppressed {
                let path = OccPath(node.path);
                ensure!(
                    OccPath::native(&node.obj)? == path
                        && values.insert(path, volumes(&node.obj)?).is_none(),
                    "Ambiguous assembly occurrence"
                );
            }
        }
        Ok(Self {
            layout,
            nested,
            volumes: values,
        })
    }
    fn hash(&self) -> Result<String> {
        Ok(references::hash(&serde_json::to_vec(&(
            &self.layout,
            self.nested.iter().collect::<Vec<_>>(),
            self.volumes.iter().collect::<Vec<_>>(),
        ))?))
    }
    fn verify(&self, after: &Self) -> Result<()> {
        self.verify_except(after, None)
    }
    fn verify_except(&self, after: &Self, except: Option<&OccPath>) -> Result<()> {
        self.verify_allowed(after, |key| Some(key) == except)
    }
    fn verify_allowed(&self, after: &Self, allowed: impl Fn(&OccPath) -> bool) -> Result<()> {
        self.layout.verify(&after.layout, "", "")?;
        ensure!(
            self.nested.len() == after.nested.len() && self.volumes.len() == after.volumes.len(),
            "Component count changed"
        );
        for (key, old) in &self.nested {
            old.check(
                after
                    .nested
                    .get(key)
                    .context("Nested occurrence disappeared")?,
                false,
            )?;
        }
        for (key, old) in &self.volumes {
            if allowed(key) {
                ensure!(after.volumes.contains_key(key), "Target disappeared");
                continue;
            }
            check_removed(
                *old,
                *after.volumes.get(key).context("Part disappeared")?,
                false,
            )
            .with_context(|| format!("Unexpected volume change in {key}"))?;
        }
        Ok(())
    }
}

pub(super) mod travel_native;
pub(super) use travel_native::spatial::{bindings, refresh};
fn build(
    x: &Ctx<'_>,
    cut: &Machining,
    tool: &Tool,
    stage: Option<&travel::spatial::Stage>,
) -> Result<Obj> {
    if let Some(section) = &tool.near {
        return section.build(x, &cut.name);
    }
    let f = stage.map_or(&tool.frame, |s| &s.frame);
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
    let at =
        |p: P2| -> Result<P3> { xyz(&sketch.make("SketchToModelSpace", vec![x.p2(p)?.as_arg()])?) };
    let zero = at([0., 0.])?;
    let normal = unit(cross(sub(at([1., 0.])?, zero), sub(at([0., 1.])?, zero)))?;
    let sense = dot(normal, f.z);
    ensure!(
        sense.abs() > 1. - 1e-9,
        "Unexpected assembly sketch orientation"
    );
    let direction = if sense > 0. {
        Direction::Positive
    } else {
        Direction::Negative
    };
    let points = sketch.obj("SketchPoints")?;
    let geometry = sketch.obj("GeometricConstraints")?;
    let create = |p: P2, hole: bool| -> Result<Obj> {
        let p3 = f.world(p);
        let xy = sketch.make("ModelToSketchSpace", vec![x.p3(p3)?.as_arg()])?;
        let pt = points.make("Add", vec![xy.as_arg(), hole.into()])?;
        geometry.call("AddGround", vec![pt.as_arg()])?;
        let actual = xyz(&sketch.make("SketchToModelSpace", vec![pt.obj("Geometry")?.as_arg()])?)?;
        ensure!(
            select::distance(p3, actual) < 1e-5,
            "Assembly sketch point moved"
        );
        Ok(pt)
    };
    let all = x.c.obj("Features")?;
    let feature = match &cut.profile {
        Footprint::SpatialSweep { .. } => {
            travel_native::spatial::sweep(x, &all, &sketch, tool, stage, |p| create(p, false))?
        }
        Footprint::Revolve { .. } | Footprint::Sweep { .. } => {
            let profile = tool
                .plan
                .as_ref()
                .context("Missing path region plan")?
                .sketch_profile(&sketch, |p| create(p, false))?;
            match &cut.profile {
                Footprint::Revolve { angle_deg, .. } => {
                    travel_native::revolve(&all, &sketch, &profile, tool, *angle_deg, sense, |p| {
                        create(p, false)
                    })?
                }
                _ => travel_native::sweep(x, &all, &profile, tool)?,
            }
        }
        Footprint::Drill {
            tap,
            clearance,
            centers_mm,
            recess,
            tip_deg,
            ..
        } => {
            let holes = all.obj("HoleFeatures")?;
            let centers = x.collection()?;
            for &p in centers_mm {
                centers.call("Add", vec![create(p, true)?.as_arg()])?;
            }
            sketch.call("Solve", vec![])?;
            let placement =
                holes.make("CreateSketchPlacementDefinition", vec![centers.as_arg()])?;
            let size = if let Some(t) = tap {
                t.info(&holes)?.as_arg()
            } else {
                // Supplying a raw Double lets an inch template round the model parameter.
                let diameter = tool.bore.as_ref().context("Missing bore")?.diameter_mm;
                drill_mm(diameter)
            };
            let mut args = vec![placement.as_arg(), size];
            let extent = if let Some(t) = &tool.termination {
                // The IAM drilled ToFace API rejects a curved end unless
                // passed true. We independently require full trimmed coverage.
                args.extend([
                    t.native()?.as_arg(),
                    (t.extend || t.curved.is_some()).into(),
                ]);
                "ToFace"
            } else if let Some(h) = tool.depth {
                args.push(drill_mm(h));
                "Distance"
            } else {
                "ThroughAll"
            };
            if tool.termination.is_none() {
                args.push(direction.drill_code()?);
            }
            let prefix = recess
                .as_ref()
                .map_or("Drilled", |r| r.native_args(&mut args));
            if let Some(angle) = tip_deg {
                args.extend([false.into(), drill_deg(*angle)]);
            } else if tool.depth.is_some() || tool.termination.is_some() {
                args.push(true.into());
            }
            let feature = holes.make(&format!("Add{prefix}By{extent}Extent"), args)?;
            if let Some(t) = tap {
                t.restore_hand(&holes, &feature)?;
            }
            if let Some(c) = clearance {
                feature.set_ref("ClearanceInfo", &c.info(&holes)?)?;
            }
            feature
        }
        Footprint::Polygon { .. } | Footprint::Contours { .. } => {
            let profile = tool
                .plan
                .as_ref()
                .context("Missing region plan")?
                .sketch_profile(&sketch, |p| create(p, false))?;
            let extrudes = all.obj("ExtrudeFeatures")?;
            if let Some(t) = &tool.termination {
                extrudes.make(
                    "AddByToExtent",
                    vec![
                        profile.as_arg(),
                        t.native()?.as_arg(),
                        Operation::Cut.code(),
                        t.extend.into(),
                    ],
                )?
            } else if let Some(h) = tool.depth {
                extrudes.make(
                    "AddByDistanceExtent",
                    vec![
                        profile.as_arg(),
                        (h / 10.).into(),
                        direction.code(),
                        Operation::Cut.code(),
                    ],
                )?
            } else {
                extrudes.make(
                    "AddByThroughAllExtent",
                    vec![profile.as_arg(), direction.code(), Operation::Cut.code()],
                )?
            }
        }
    };
    feature.set("Name", stage.map_or(cut.name.as_str(), |s| s.name.as_str()))?;
    Ok(feature)
}
fn verify_recess(feature: &Obj, recess: &Recess) -> Result<Value> {
    let (diameter, size, d, v) = match *recess {
        Recess::Counterbore {
            diameter_mm,
            depth_mm,
        } => (
            "CBoreDiameter",
            "CBoreDepth",
            diameter_mm / 10.,
            depth_mm / 10.,
        ),
        Recess::Spotface {
            diameter_mm,
            depth_mm,
        } => (
            "SpotFaceDiameter",
            "SpotFaceDepth",
            diameter_mm / 10.,
            depth_mm / 10.,
        ),
        Recess::Countersink {
            diameter_mm,
            angle_deg,
        } => (
            "CSinkDiameter",
            "CSinkAngle",
            diameter_mm / 10.,
            angle_deg.to_radians(),
        ),
    };
    let mut result = json!({});
    for (field, expected) in [(diameter, d), (size, v)] {
        let param = feature.obj(field)?;
        ensure!(
            (param.number("Value")? - expected).abs() < 1e-7,
            "Unexpected {field} after native update"
        );
        result[field] = json!(param.text("Name")?);
    }
    Ok(result)
}
fn participants(feature: &Obj) -> Result<BTreeMap<OccPath, Obj>> {
    let all = feature.obj("Participants")?;
    let mut result = BTreeMap::new();
    for i in 1..=all.int("Count")? {
        let occ = all.item(i)?;
        ensure!(
            result.insert(OccPath::native(&occ)?, occ).is_none(),
            "Non-unique assembly participant"
        );
    }
    Ok(result)
}
fn check_removed(initial: f64, current: f64, selected: bool) -> Result<f64> {
    let removed = initial - current;
    let tolerance = (initial * 1e-9).max(1e-7);
    if selected {
        ensure!(
            removed > tolerance && current > tolerance,
            "No measurable cut or entire occurrence removed"
        );
    } else {
        ensure!(
            removed.abs() <= tolerance,
            "Excluded occurrence changed volume"
        );
    }
    Ok(removed)
}
mod pattern;
pub(super) mod pattern_edit;
fn verify_participation(feature: &Obj, requested: &BTreeSet<OccPath>, name: &str) -> Result<i32> {
    let health = feature.int("HealthStatus")?;
    ensure!(
        health == 11778 && !feature.flag("Suppressed")? && feature.text("Name")? == name,
        "Failed assembly feature verification for {name}, health {health}"
    );
    ensure!(
        participants(feature)?.into_keys().collect::<BTreeSet<_>>() == *requested,
        "Native participation differs for {name}"
    );
    Ok(health)
}
fn configure(x: &Ctx<'_>, feature: &Obj, requested: &BTreeSet<OccPath>, name: &str) -> Result<()> {
    ensure!(!requested.is_empty(), "No participants for {name}");
    let initial = participants(feature)?;
    for part in requested {
        if !initial.contains_key(part) {
            feature.call("AddParticipant", vec![part.resolve(x.c)?.as_arg()])?;
        }
    }
    for (part, o) in initial {
        if !requested.contains(&part) {
            feature.call("RemoveParticipant", vec![o.as_arg()])?;
        }
    }
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?,
        "Assembly did not recompute"
    );
    verify_participation(feature, requested, name)?;
    Ok(())
}
fn reviewed(d: &Obj, c: &Obj, p: &AssemblyCut) -> Result<Preview> {
    ensure!(!d.flag("RequiresUpdate")?, "Update before machining");
    let plan = preview(c, &p.cut, Some(&p.document_id))?;
    ensure!(
        plan.report["fingerprint"] == p.fingerprint,
        "Stale assembly cut. Review assembly_cut_plan again"
    );
    if let Some(spec) = &p.prepare_spatial_profile {
        ensure!(
            !d.flag("Dirty")? && !d.text("FullFileName")?.is_empty(),
            "Save the IAM before a spatial section trial"
        );
        preparation::review(c, p, &plan, spec)?;
        return Ok(plan);
    }
    ensure!(
        plan.report["can_apply"] == true,
        "Review blocked_reason, empty_stages, uncertain_stages, missed targets, minimum_floor_mm, continuous thread depth, termination face coverage and 3D space_bindings"
    );
    Ok(plan)
}
pub fn assembly_cut(a: &Obj, p: AssemblyCut) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    if let Some(spec) = &p.prepare_spatial_profile {
        let proof = trial(
            a,
            &p.document_id,
            &p.fingerprint,
            |doc, c| reviewed(doc, c, &p),
            |x, plan| preparation::section(x, &plan, spec),
        )?;
        ensure!(
            proof["trial_mode"] == "isolated_copy"
                && proof["history_verified"] == true
                && proof["rollback_verified"] == true
                && target(a, &p.document_id, &[ASSEMBLY])?.same(&d)?,
            "Spatial section trial not verified"
        );
        return transaction(a, &d, "MCP spatial sweep section only", || {
            let plan = reviewed(&d, &c, &p)?;
            let mut result = preparation::section(&Ctx { a, d: &d, c: &c }, &plan, spec)?;
            result["trial_verified"] = json!(true);
            Ok(result)
        });
    }
    transaction(a, &d, "MCP assembly machining", || {
        let plan = reviewed(&d, &c, &p)?;
        perform(&Ctx { a, d: &d, c: &c }, &p, plan)
    })
}

pub fn assembly_cut_trial(a: &Obj, p: AssemblyCut) -> Result<Value> {
    trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| reviewed(d, c, &p),
        |x, plan| match &p.prepare_spatial_profile {
            Some(spec) => preparation::section(x, &plan, spec),
            None => perform(x, &p, plan),
        },
    )
}

fn build_stages(
    x: &Ctx<'_>,
    cut: &Machining,
    plan: &Preview,
    stages: &[travel::spatial::Stage],
) -> Result<(Obj, Value)> {
    let mut made = Vec::new();
    let mut rows = vec![];
    let mut previous = plan.before.clone();
    for stage in stages {
        let f = build(x, cut, &plan.tool, Some(stage))
            .with_context(|| format!("Create sweep {}", stage.name))?;
        let targets = &plan.stage_names[stage.index];
        configure(x, &f, targets, &stage.name)?;
        let volumes = occurrence::after_update(x.c, plan)?;
        let mut removed = 0.;
        for (key, &initial) in &previous {
            let selected = targets.contains(key);
            let change = check_removed(initial, volumes[key], selected)
                .with_context(|| format!("Verify {} on {key}", stage.name))?;
            if selected {
                removed += change;
            }
        }
        previous = volumes;
        rows.push(json!({"feature":stage.name,"participants":targets,"removed_mm3":removed}));
        made.push(f);
    }
    for (stage, f) in stages.iter().zip(&made) {
        verify_participation(f, &plan.stage_names[stage.index], &stage.name)?;
        ensure!(f.int("Operation")? == 20482, "Unexpected operation");
        travel_native::spatial::verify(&f.obj("Definition")?, &plan.tool, Some(stage))?;
    }
    Ok((
        made.into_iter().next().context("No split features")?,
        json!(rows),
    ))
}
fn perform(x: &Ctx<'_>, p: &AssemblyCut, mut plan: Preview) -> Result<Value> {
    let c = x.c;
    let before = AssemblyState::read(c, "", placements(c)?)?;
    if let Some(t) = plan.tool.termination.as_mut() {
        t.materialize(x)?;
    }
    let stages = plan.tool.stages();
    let (feature, staged) = if stages.is_empty() {
        let f = build(x, &p.cut, &plan.tool, None)?;
        configure(x, &f, &plan.seed_names, &p.cut.name)?;
        (f, Value::Null)
    } else {
        build_stages(x, &p.cut, &plan, stages)?
    };
    let requested = p.cut.participants.iter().cloned().collect::<BTreeSet<_>>();
    let mut intermediate = BTreeMap::new();
    let mut patterned = None;
    if let Some(spec) = &p.cut.pattern {
        let seed_volumes = occurrence::after_update(c, &plan)?;
        for (name, prev) in &plan.before {
            let current = seed_volumes[name];
            check_removed(*prev, current, plan.seed_names.contains(name))
                .with_context(|| format!("Verify seed on {name}"))?;
            intermediate.insert(name.clone(), current);
        }
        patterned = Some(pattern::apply(x, &feature, &plan, spec)?);
    }
    let health = verify_participation(
        &feature,
        plan.stage_names.first().unwrap_or(&plan.seed_names),
        &p.cut.name,
    )?;
    let travel = if stages.is_empty() {
        travel_native::verify(&feature, &p.cut.profile, &plan.tool)?
    } else {
        plan.report["travel"].clone()
    };
    let after = AssemblyState::read(c, "", placements(c)?)?;
    before.verify(&after, "", "")?;
    let mut changes = vec![];
    let mut total = 0.;
    let final_volumes = occurrence::after_update(c, &plan)?;
    for (name, prev) in plan.before {
        let current = final_volumes[&name];
        let selected = requested.contains(&name);
        let removed =
            check_removed(prev, current, selected).with_context(|| format!("Verify {name}"))?;
        let copies = if let Some(&mid) = intermediate.get(&name) {
            check_removed(mid, current, plan.copy_names.contains(&name))
                .with_context(|| format!("Verify copies on {name}"))?
        } else {
            0.
        };
        if selected {
            changes.push(
                    json!({"name":name,"path":name.0,"before_mm3":prev,"after_mm3":current,"removed_mm3":removed,
                    "seed_removed_mm3":removed-copies,"copies_removed_mm3":copies}),
                );
            total += removed;
        }
    }
    let mut termination = plan.report["termination"].clone();
    if let Some(t) = &plan.tool.termination {
        let readback = if let Some(section) = &plan.tool.near {
            section.verify(c, t, &feature)?
        } else {
            t.verify(&feature)?
        };
        if let Some(surface) = &t.curved {
            surface.check_volumes(&plan.report["occurrences"], &changes)?;
            termination["native"] = readback;
        }
    }
    let mut checked = None;
    let mut bottom = None;
    let mut cylinder = None;
    let mut thread_depth = None;
    let mut taper = None;
    let diameter = if plan.tool.near.is_some() {
        ensure!(
            feature.int("Operation")? == 20482,
            "Expected native near-side cut"
        );
        if plan.tool.bore.is_some() {
            cylinder = Some(
                termination["native"]["diameter_mm"]
                    .as_f64()
                    .context("Missing verified section diameter")?,
            );
        }
        None
    } else if let Footprint::Drill {
        ref tap,
        ref clearance,
        ref centers_mm,
        ref recess,
        tip_deg,
        ..
    } = p.cut.profile
    {
        if p.cut.depth_mm.is_some() || plan.tool.termination.is_some() {
            let mut info = json!({"depth_mm":plan.tool.depth});
            if let Some(depth) = p.cut.depth_mm {
                let distance = feature.obj("Extent")?.obj("Distance")?;
                ensure!(
                    (distance.number("Value")? * 10. - depth).abs() < 1e-6,
                    "Blind hole depth mismatch"
                );
                info["depth_parameter"] = json!(distance.text("Name")?);
            }
            ensure!(
                feature.flag("FlatBottom")? == tip_deg.is_none(),
                "Drill end type mismatch"
            );
            if let Some(angle) = tip_deg {
                let tip = feature.obj("BottomTipAngle")?;
                let actual = tip.number("Value")?.to_degrees();
                ensure!((actual - angle).abs() < 1e-6, "Drill tip angle mismatch");
                info["tip_deg"] = json!(actual);
                info["angle_parameter"] = json!(tip.text("Name")?);
            }
            bottom = Some(info);
        }
        checked = recess
            .as_ref()
            .map(|r| verify_recess(&feature, r))
            .transpose()?;
        let bore = plan.tool.bore.as_ref().context("Missing bore")?;
        if let Some(t) = tap {
            if let Some(row) = &bore.taper {
                let mut verified = t.verify_taper(&feature, row)?;
                verified["prediction"] = plan.report["taper_prediction"].clone();
                verified["audit"] = match taper_cut::audit(&feature, &plan.tool, centers_mm) {
                    Ok(v) => v,
                    Err(e) => json!({"error":format!("{e:#}")}),
                };
                let range = &plan.report["estimated_removed_mm3"];
                if let (Some(lo), Some(hi)) = (range[0].as_f64(), range[1].as_f64()) {
                    verified["within_mesh_estimate"] =
                        json!(lo - 1e-6 <= total && total <= hi + 1e-6);
                }
                taper = Some(verified);
            } else {
                thread_depth = t.verify(&feature, bore)?;
                cylinder = Some(bore.verify_cylinder(&feature)?);
            }
            None
        } else if let Some(c) = clearance {
            bore::verify_clearance(c, &feature)?;
            cylinder = Some(bore.verify_cylinder(&feature)?);
            None
        } else {
            let param = feature.obj("HoleDiameter")?;
            ensure!(
                (10. * param.number("Value")? - bore.diameter_mm).abs() < 1e-6,
                "Diameter verification failed"
            );
            Some(param.text("Name")?)
        }
    } else {
        ensure!(feature.int("Operation")? == 20482, "Expected native cut");
        None
    };
    Ok(
        json!({"feature":p.cut.name,"stages":staged,"travel":travel,"pattern":patterned,"participants":changes,"removed_mm3":total,"health":health,
            "estimated_removed_mm3":plan.report["estimated_removed_mm3"],"volume_basis":plan.report["volume_basis"],"verified_taper":taper,"bore":plan.tool.bore,"verified_cylinder_mm":cylinder,"verified_thread_depth_mm":thread_depth,"thread_engagement":plan.report["thread_engagement"],"diameter_parameter":diameter,"recess_parameters":checked,"blind_end":bottom,"termination":termination,
            "geometry_version":c.text("ModelGeometryVersion")?}),
    )
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn changed_volume_must_agree_with_participation() {
        for (prev, now, chosen, valid) in [
            (50., 50., false, true),
            (50., 45., false, false),
            (50., 45., true, true),
            (50., 50., true, false),
            (50., 55., true, false),
            (50., 0., true, false),
        ] {
            assert_eq!(check_removed(prev, now, chosen).is_ok(), valid);
        }
    }
}
