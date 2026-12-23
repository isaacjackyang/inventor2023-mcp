//! IAM sweep alternatives. Never implicitly promote an in-place edit to a rebuild.
use super::*;
use live::key;

pub(super) fn validate(original: &[Leg], picks: &[Pick], trace: bool) -> Result<()> {
    let first = picks
        .first()
        .context("Select a replacement path")?
        .planar()?;
    let old = original
        .first()
        .context("Missing original path")?
        .source
        .planar()?;
    ensure!(old != first, "Select a different path sketch");
    for p in picks {
        ensure!(p.planar()? == first, "Use a single IAM path sketch");
    }
    for leg in original {
        ensure!(
            leg.source.planar()? == old,
            "Use a single IAM source sketch"
        );
    }
    if trace {
        ensure!(
            picks.len() == original.len()
                && picks.iter().all(Pick::assembly_line)
                && original.iter().all(|l| l.source.assembly_line()),
            "Trace requires matching line chains"
        );
    }
    Ok(())
}
pub(super) fn moves(old: &[Leg], next: &[Leg]) -> Result<Vec<NodeMove>> {
    ensure!(old.len() == next.len(), "Trace segment count changed");
    let mut edits = vec![];
    for (i, (a, b)) in old.iter().zip(next).enumerate() {
        if select::distance(a.to_mm, b.to_mm) > EPS {
            edits.push(NodeMove {
                after: i as i32 + 1,
                position_mm: b.to_mm,
            });
        }
    }
    ensure!(!edits.is_empty(), "Trace geometry is unchanged");
    Ok(edits)
}

fn section(profile: &Obj) -> Result<Value> {
    let mut rings = vec![];
    let mut seen = BTreeSet::new();
    for i in 1..=profile.int("Count")? {
        let p = profile.item(i)?;
        ensure!(p.flag("Closed")?, "Open profile");
        let mut edges = vec![];
        for j in 1..=p.int("Count")? {
            let id = key(&p.item(j)?.obj("SketchEntity")?)?;
            ensure!(seen.insert(id.clone()), "Repeated section edge");
            edges.push(id);
        }
        ensure!(!edges.is_empty(), "Empty profile ring");
        edges.sort();
        rings.push((p.flag("AddsMaterial")?, edges));
    }
    ensure!(!rings.is_empty(), "Empty profile");
    rings.sort();
    Ok(json!({"sketch":key(&profile.obj("Parent")?)?,"rings":rings}))
}

pub(super) fn history(c: &Obj, f: &Obj) -> Result<Value> {
    let mut h = feature_history(c, f)?;
    h["profile"] = section(&f.obj("Profile")?)?;
    Ok(h)
}
pub(super) fn route_history(c: &Obj, f: &Obj) -> Result<Value> {
    let mut guard = history(c, f)?;
    let params = f.obj("Parameters")?;
    let mut parameters = vec![];
    for i in 1..=params.int("Count")? {
        let param = params.item(i)?;
        parameters.push((param.text("Name")?, param.text("Expression")?));
    }
    guard["parameters"] = json!(parameters);
    Ok(guard)
}
pub(super) fn review(c: &Obj, f: &Obj, picks: &[Pick], old_key: &str) -> Result<Value> {
    ensure!(
        key(f)? == old_key,
        "replace_feature_key does not match the reviewed feature"
    );
    ensure!(
        !f.flag("IsOwnedByFeature")? && f.obj("AttributeSets")?.int("Count")? == 0,
        "Cannot replace an owned sweep or one with custom attributes"
    );
    let def = f.obj("Definition")?;
    ensure!(
        def.int("SweepType")? == 104449 && def.int("ProfileOrientation")? == 59649,
        "Replacement requires an unguided perpendicular path sweep"
    );
    let params = f.obj("Parameters")?;
    ensure!(params.int("Count")? == 2, "Expected just taper and twist");
    let mut lost = vec![];
    for i in 1..=2 {
        let p = params.item(i)?;
        let expression = p.text("Expression")?;
        ensure!(
            p.number("Value")?.abs() < 1e-12
                && crate::modeling::revolution::angle_literal(&expression) == Some(0.)
                && p.obj("DrivenBy")?.int("Count")? == 0
                && p.obj("Dependents")?.int("Count")? == 0
                && p.obj("AttributeSets")?.int("Count")? == 0,
            "Keep driven, referenced, attributed or nonzero sweep parameters"
        );
        lost.push((p.text("Name")?, expression));
    }
    let s = c.obj("Sketches")?.item(picks[0].planar()?)?;
    ensure!(!s.flag("Consumed")?, "Replacement sketch already consumed");
    for p in picks {
        let e = p.entity(c)?;
        ensure!(
            !e.flag("Construction")? && !e.flag("Reference")?,
            "Use regular unprojected sketch geometry"
        );
    }
    Ok(
        json!({"history":history(c,f)?,"replaced_parameters":lost,"old_feature":old_key,"path_sketch":key(&s)?}),
    )
}

pub(super) fn apply(
    x: &Ctx<'_>,
    old: &Obj,
    picks: &[Pick],
    next: &State,
    review: &Value,
) -> Result<()> {
    let sketch = old.obj("Profile")?.obj("Parent")?;
    // Restore the marker in the same transaction. Any error aborts the
    // enclosing edit, including all temporary history changes.
    old.call("SetEndOfPart", vec![false.into()])?;
    old.call("Delete", vec![true.into(), true.into(), true.into()])?;
    let profile = sketch
        .obj("Profiles")?
        .make("AddForSolid", vec![true.into()])?;
    ensure!(
        section(&profile)? == review["history"]["profile"],
        "Original material loops were not reproduced"
    );
    let path = curves::build(x, picks)
        .context("Replacement path must exist before the original feature")?;
    let feature = x.c.obj("Features")?.obj("SweepFeatures")?.make(
        "AddUsingPath",
        vec![
            profile.as_arg(),
            path.as_arg(),
            Operation::Cut.code(),
            59649.into(),
            0.0.into(),
        ],
    )?;
    let name = &next.target.name;
    feature.set("Name", name.as_str())?;
    configure(
        x,
        &feature,
        &next.participants.iter().cloned().collect(),
        name,
    )?;
    x.c.call("SetEndOfFeaturesToTopOrBottom", vec![false.into()])?;
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?,
        "Replacement failed to regenerate"
    );
    ensure!(
        history(x.c, &feature)? == review["history"],
        "Replacement changed the section, history, dimensions, or sketch identities"
    );
    ensure!(
        key(&feature)? != review["old_feature"],
        "Expected a distinct replacement feature"
    );
    Ok(())
}
