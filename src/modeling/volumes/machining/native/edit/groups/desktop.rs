//! Bind each feature and dimension before writing. The regular trial helper
//! rechecks the restored original after an isolated-copy or in-memory trial.
use super::*;

struct Bound {
    state: HoleNetwork,
    ids: Value,
    history: Value,
    sketches: Vec<Obj>,
    params: Vec<Obj>,
}
pub(super) struct Review {
    pub(super) analysis: Analysis,
    original: Bound,
    before: Snapshot,
}
fn sketch_frame(x: &Ctx<'_>, s: &Obj) -> Result<SketchFrame> {
    let point = |p| -> Result<P3> { xyz(&s.make("SketchToModelSpace", vec![x.p2(p)?.as_arg()])?) };
    let origin_mm = point([0., 0.])?;
    let frame = SketchFrame {
        origin_mm,
        x_axis: sub(point([1., 0.])?, origin_mm),
        y_axis: sub(point([0., 1.])?, origin_mm),
    };
    frame.validate()?;
    Ok(frame)
}
// A pattern can move additional holes without changing any participating
// part's volume. Its seed relationship is not a parameter dependency.
fn check_consumers(c: &Obj, holes: &[Obj], sketches: &[Obj]) -> Result<()> {
    use super::super::super::pattern::same_parent;
    let all = c.obj("Features")?;
    for kind in [
        "RectangularPatternFeatures",
        "CircularPatternFeatures",
        "SketchDrivenPatternFeatures",
    ] {
        let patterns = all.obj(kind)?;
        for i in 1..=patterns.int("Count")? {
            let p = patterns.item(i)?;
            let owner = if kind == "SketchDrivenPatternFeatures" {
                p.obj("Definition")?
            } else {
                p.clone()
            };
            let seeds = owner.obj("ParentFeatures")?;
            for j in 1..=seeds.int("Count")? {
                let parent = seeds.item(j)?;
                for f in holes {
                    ensure!(
                        !same_parent(&parent, f)?,
                        "Hole {} drives an unselected pattern {}",
                        f.text("Name")?,
                        p.text("Name")?
                    );
                }
            }
        }
    }
    for s in sketches {
        let deps = s.obj("Dependents")?;
        for i in 1..=deps.int("Count")? {
            let d = deps.item(i)?;
            let mut known = false;
            // The IAM can report the hole twice, once through a 11785
            // wrapper. Accept it only with identical sketch and center COM IDs.
            for item in holes.iter().chain(sketches) {
                if same_parent(&d, item)? {
                    known = true;
                    break;
                }
            }
            ensure!(
                known,
                "Placement sketch {} has an external geometric consumer (type {})",
                s.text("Name")?,
                d.int("Type")?
            );
        }
    }
    Ok(())
}
fn read(x: &Ctx<'_>, names: &[String]) -> Result<Bound> {
    selected(names)?;
    let features = x.c.obj("Features")?.obj("HoleFeatures")?;
    let mut groups = vec![];
    let mut holes = vec![];
    let mut identities = vec![];
    let mut sets = vec![];
    let mut sketches = vec![];
    let mut history = Value::Null;
    for name in names {
        let f = features.item(name.as_str())?;
        if groups.is_empty() {
            history = feature_history(x.c, &f)?;
        }
        let members = participants(&f)?;
        ensure!(!members.is_empty(), "No participants for {name}");
        verify_participation(&f, &members.keys().cloned().collect(), name)?;
        ensure!(
            f.obj("PlacementDefinition")?.int("Type")? == 83966720,
            "Select sketch-placed holes"
        );
        let points = f.obj("HoleCenterPoints")?;
        let n = points.int("Count")?;
        ensure!(
            (1..=128).contains(&n),
            "Unsupported placement count for {name}"
        );
        let s = points.item(1)?.obj("Parent")?;
        let sketch = s.text("Name")?;
        ensure!(
            f.obj("Sketch")?.same(&s)? && x.c.obj("Sketches")?.item(sketch.as_str())?.same(&s)?,
            "Use an assembly sketch"
        );
        let frame = sketch_frame(x, &s)?;
        let diameter = f
            .obj("HoleDiameter")
            .context("Use a hole with a measurable nominal bore")?;
        let mut centers = vec![];
        let mut keys = vec![];
        for i in 1..=n {
            let pt = points.item(i)?;
            ensure!(s.same(&pt.obj("Parent")?)?, "Mixed sketches within {name}");
            let xy = pt.obj("Geometry")?;
            let position_mm = [xy.number("X")? * 10., xy.number("Y")? * 10.];
            let world = xyz(&s.make("SketchToModelSpace", vec![xy.as_arg()])?)?;
            ensure!(
                norm(sub(frame.world(position_mm), world)) < EPS,
                "Inconsistent sketch transformation"
            );
            keys.push(live::key(&pt)?);
            centers.push(Center {
                position_mm,
                mobility: Mobility::Linked,
                anchor_mm: None,
                driver_indices: None,
                xy_parameters: None,
            });
        }
        identities.push(
            json!({"name":name,"feature":live::key(&f)?,"sketch":live::key(&s)?,
            "participants":members.values().map(live::key).collect::<Result<Vec<_>>>()?,
            "diameter":diameter.text("Name")?,"centers":keys}),
        );
        groups.push(HoleGroup {
            name: name.clone(),
            sketch,
            participants: members.into_keys().collect(),
            frame,
            diameter_mm: 10. * diameter.number("Value")?,
            centers,
        });
        sets.push((points, n));
        sketches.push(s);
        holes.push(f);
    }
    check_consumers(x.c, &holes, &sketches)?;
    let data = linked::inspect_groups(x.c, &sets).context(
        "Check every upstream and downstream dimension. Select all linked hole features together",
    )?;
    for ((center, pair), dims) in groups
        .iter_mut()
        .flat_map(|g| &mut g.centers)
        .zip(&data.pairs)
        .zip(&data.dimensions)
    {
        center.anchor_mm = Some(pair.origin);
        center.xy_parameters = Some(dims.clone());
    }
    let params = data
        .pairs
        .into_iter()
        .flat_map(|p| p.parameters)
        .chain(data.user_objects)
        .collect::<Vec<_>>();
    let ids = json!({"features":identities,"drivers":data.identities,"parameter_keys":params.iter().map(live::key).collect::<Result<Vec<_>>>()?});
    Ok(Bound {
        state: HoleNetwork {
            groups,
            user_parameters: data.users,
        },
        ids,
        history,
        sketches,
        params,
    })
}

pub(super) fn review(
    x: &Ctx<'_>,
    id: &str,
    names: &[String],
    writes: Option<&[LengthWrite]>,
) -> Result<Review> {
    Ok(review_with(x, id, names, |_| Ok(writes))?.0)
}

// Bind the live network once, then select either the explicit edits or the
// differing driver values from a reviewed component.
pub(super) fn review_with<W: AsRef<[LengthWrite]>>(
    x: &Ctx<'_>,
    id: &str,
    names: &[String],
    select: impl FnOnce(&HoleNetwork) -> Result<Option<W>>,
) -> Result<(Review, Option<W>)> {
    ensure!(
        !x.d.flag("RequiresUpdate")?,
        "Update the IAM before reviewing linked holes"
    );
    let version = x.c.text("ModelGeometryVersion")?;
    let original = read(x, names)?;
    let before = Snapshot::read(x.c)?;
    for path in original.state.groups.iter().flat_map(|g| &g.participants) {
        ensure!(
            before.volumes.contains_key(path),
            "Missing or suppressed participant {path}"
        );
    }
    let writes = select(&original.state)?;
    let mut analysis = analyze(&original.state, writes.as_ref().map(AsRef::as_ref))?;
    let report = &mut analysis.report;
    report["document_id"] = json!(id);
    report["geometry_version"] = json!(version);
    report["assembly_sha256"] = json!(before.hash()?);
    report["identities"] = original.ids.clone();
    report["history"] = original.history.clone();
    if writes.is_some() {
        report["hole_scope"] = live::user_length_scope(x.c)?;
        report["can_apply"] = json!(true);
        report["fingerprint"] = json!(references::hash(&serde_json::to_vec(report)?));
    }
    ensure!(
        version == x.c.text("ModelGeometryVersion")? && !x.d.flag("RequiresUpdate")?,
        "Assembly changed during review"
    );
    Ok((
        Review {
            analysis,
            original,
            before,
        },
        writes,
    ))
}

pub(super) fn reviewed(x: &Ctx<'_>, p: &HoleGroupsEdit) -> Result<Review> {
    let r = review(x, &p.document_id, &p.features, Some(&p.writes))?;
    ensure!(
        r.analysis.report["fingerprint"] == p.fingerprint,
        "Stale hole group plan. Review the current assembly"
    );
    Ok(r)
}
pub(super) fn apply(x: &Ctx<'_>, p: &HoleGroupsEdit, r: Review) -> Result<Value> {
    apply_checked(x, p, r, || Ok(()))
}

pub(super) fn apply_checked(
    x: &Ctx<'_>,
    p: &HoleGroupsEdit,
    r: Review,
    verify_source: impl Fn() -> Result<()>,
) -> Result<Value> {
    let scope = &r.analysis.report["hole_scope"];
    let mut bound = r.original;
    let mut measurements = vec![];
    let members = bound
        .state
        .groups
        .iter()
        .flat_map(|g| g.participants.iter().cloned())
        .collect::<BTreeSet<_>>();
    let mut final_snapshot = None;
    ensure!(
        p.writes.len() == r.analysis.steps.len(),
        "Missing approved write"
    );
    for ((id, expected), write) in r.analysis.steps.into_iter().zip(&p.writes) {
        ensure!(
            *scope == live::user_length_scope(x.c)?,
            "Model state or edit scope changed"
        );
        let obj = bound
            .params
            .get(id)
            .context("Missing native driving length")?;
        ensure!(
            obj.text("Name")? == write.name
                && obj.obj("DrivenBy")?.int("Count")? == 0
                && xy::literal(&obj.text("Expression")?),
            "Driver is no longer independent"
        );
        verify_source()?;
        obj.set("Value", write.value_mm / 10.)?;
        for s in &bound.sketches {
            s.call("Solve", vec![])?;
        }
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                && !x.d.flag("RequiresUpdate")?,
            "Could not recompute the assembly after setting {}",
            write.name
        );
        verify_source()?;
        let actual = read(x, &p.features)?;
        actual.state.clearance()?;
        ensure!(
            *scope == live::user_length_scope(x.c)?
                && actual.ids == bound.ids
                && actual.history == bound.history,
            "Feature, participant, sketch, parameter, scope or order changed"
        );
        ensure!(
            expected.matches(&actual.state),
            "Regenerated hole groups differ after setting {}",
            write.name
        );
        let after = Snapshot::read(x.c)?;
        r.before.verify_allowed(&after, |o| members.contains(o))?;
        let mut delta = vec![];
        for path in &members {
            let initial = r.before.volumes[path];
            let current = after.volumes[path];
            ensure!(
                current.is_finite() && current > 1e-7,
                "A complete participant was removed"
            );
            delta.push(json!({"occurrence":path,"before_mm3":initial,"after_mm3":current,"net_removed_mm3":initial-current}));
        }
        measurements.push(
            json!({"write":write,"moves":moves(&bound.state,&actual.state),"participants":delta}),
        );
        bound = actual;
        final_snapshot = Some(after);
    }
    let snapshot = final_snapshot.context("Expected a parameter change")?;
    let parts = &measurements.last().context("No measurement")?["participants"];
    Ok(
        json!({"state":bound.state,"identities":bound.ids,"history":bound.history,"hole_scope":scope,
        "participants":parts,"measurements":measurements,"geometry_version":x.c.text("ModelGeometryVersion")?,
        "assembly_sha256":snapshot.hash()?}),
    )
}
