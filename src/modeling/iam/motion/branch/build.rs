use super::*;
use layout::{AssemblyState, placements};

// All setters below are applied to top-level native occurrences of
// a private IAM. A proxy in the source assembly is never a write target.
fn native(c: &Obj, name: &str) -> Result<Obj> {
    let o = c.obj("Occurrences")?.indexed("ItemByName", name)?;
    ensure!(
        o.text("Name")? == name
            && !o.flag("Suppressed")?
            && !o.flag("Adaptive")?
            && !o.flag("IsSubstituteOccurrence")?,
        "Unexpected native occurrence {name}"
    );
    Ok(o)
}
fn replace(x: &Ctx<'_>, name: &str, file: &Path) -> Result<()> {
    let before = AssemblyState::read(x.c, name, placements(x.c)?)?;
    native(x.c, name)?.call("Replace", vec![files::text(file)?.into(), false.into()])?;
    files::update(x.d)?;
    let new = before.new_name(name, &placements(x.c)?)?;
    let o = native(x.c, &new)?;
    ensure!(
        files::path(&o.obj("Definition")?.obj("Document")?, "iam")? == file,
        "Incorrect replacement for {name}"
    );
    if new != name {
        o.set("Name", name)?;
        files::update(x.d)?;
    }
    before.verify(
        &AssemblyState::read(x.c, name, placements(x.c)?)?,
        name,
        name,
    )
}
fn configure(x: &Ctx<'_>, name: &str, state: &str, flex: Option<bool>) -> Result<()> {
    let mut o = native(x.c, name)?;
    if flex == Some(false) && o.flag("Flexible")? {
        o.set("Flexible", false)?;
        files::update(x.d)?;
        o = native(x.c, name)?;
    }
    if o.text("ActiveModelState")? != state {
        ensure!(
            !o.obj("Definition")?
                .obj("Document")?
                .flag("RequiresUpdate")?,
            "Update linked component {name} first"
        );
        o.set("ActiveModelState", state)?;
        files::update(x.d)?;
        o = native(x.c, name)?;
    }
    if let Some(value) = flex
        && value != o.flag("Flexible")?
    {
        o.set("Flexible", value)?;
        files::update(x.d)?;
        o = native(x.c, name)?;
    }
    ensure!(
        o.text("ActiveModelState")? == state
            && (flex.is_none() || Some(o.flag("Flexible")?) == flex),
        "Configuration did not take effect at {name}"
    );
    Ok(())
}
fn change_owner(
    x: &Ctx<'_>,
    r: &BranchReview,
    changes: &[BranchChange],
    owner: &[String],
    dir: &Path,
) -> Result<()> {
    verify::private(x.d, dir)?;
    let target_state = if owner.is_empty() {
        &r.root_state
    } else {
        r.scene
            .member(owner)?
            .model_state
            .as_ref()
            .context("Missing parent state")?
    };
    let states = x.c.obj("ModelStates")?;
    if current_state(x.c)? != *target_state {
        states
            .item(target_state.as_str())?
            .call("Activate", vec![])?;
    }
    files::update(x.d)?;
    ensure!(
        current_state(x.c)? == *target_state && x.d.flag("IsModifiable")?,
        "Cannot edit selected member of {owner:?}"
    );
    verify::private(x.d, dir)?;
    let scope = states.int("MemberEditScope")?;
    if scope != 57601 {
        states.set("MemberEditScope", 57601)?;
    }
    let result = (|| -> Result<()> {
        ensure!(
            states.int("MemberEditScope")? == 57601,
            "Changes would affect other model states"
        );
        for member in &r.scene.members {
            let Some((name, parent)) = member.path.split_last() else {
                continue;
            };
            if parent != owner {
                continue;
            }
            let file = r.copies.get(&member.path);
            let edit = changes.iter().find(|v| v.path == member.path);
            if file.is_none() && edit.is_none() {
                continue;
            }
            let before = AssemblyState::read(x.c, name, placements(x.c)?)?;
            let state = member.model_state.as_deref().context("Missing state")?;
            let o = native(x.c, name)?;
            let doc = o.obj("Definition")?.obj("Document")?;
            let expected = dir.join(files::basename(verify::source(member, &r.sources)?)?);
            ensure!(
                files::path(&doc, if member.part { "ipt" } else { "iam" })? == expected
                    && o.text("ActiveModelState")? == state
                    && (member.part || Some(o.flag("Flexible")?) == member.flexible),
                "Unexpected source binding at {:?}",
                member.path
            );
            if let Some(new) = file {
                replace(x, name, &dir.join(new))?;
            }
            let required = edit.and_then(|v| v.model_state.as_deref()).unwrap_or(state);
            let flexible = edit.and_then(|v| v.flexible).or(member.flexible);
            configure(x, name, required, flexible)?;
            before.verify(
                &AssemblyState::read(x.c, name, placements(x.c)?)?,
                name,
                name,
            )?;
        }
        Ok(())
    })();
    if scope != 57601 {
        states.set("MemberEditScope", scope)?;
    }
    result?;
    files::update(x.d)?;
    verify::private(x.d, dir)?;
    ensure!(
        current_state(x.c)? == *target_state,
        "Unexpected owner state"
    );
    Ok(())
}

fn private_copies(r: &BranchReview, dir: &Path) -> Result<PathBuf> {
    // Keep the source filename available for the final Save Copy As.
    let mut working = dir.join("Working.iam");
    let mut seq = 0;
    while r.sources.keys().any(|p| {
        p.file_name()
            .is_some_and(|v| v.eq_ignore_ascii_case(working.file_name().unwrap_or_default()))
    }) {
        seq += 1;
        working = dir.join(format!("Working{seq}.iam"));
    }
    files::duplicate(&r.sources, &r.root, &working)?;
    for p in r.sources.keys().filter(|p| **p != r.root) {
        files::duplicate(&r.sources, p, &dir.join(files::basename(p)?))?;
    }
    Ok(working)
}
pub(super) fn package(
    a: &Obj,
    r: &BranchReview,
    changes: &[BranchChange],
    output: &Path,
    trial: bool,
) -> Result<Value> {
    let stage = tempfile::Builder::new()
        .prefix("work-")
        .tempdir_in(output)?;
    let working = private_copies(r, stage.path())?;
    let dir = working.parent().context("Missing directory")?;
    // BTreeMap lexicographic order puts every parent before its descendants.
    // Walk backwards so each child has been persisted before it is rebound.
    for (owner, new) in r.copies.iter().rev() {
        let src = verify::source(r.scene.member(owner)?, &r.sources)?;
        let input = dir.join(files::basename(src)?);
        files::run(a, &input, |x| {
            change_owner(x, r, changes, owner, dir)?;
            files::save_copy(x.d, &input, &dir.join(new))
        })
        .with_context(|| format!("Private owner {owner:?}"))?;
    }
    let root = dir.join(files::basename(&r.root)?);
    files::run(a, &working, |x| {
        change_owner(x, r, changes, &[], dir)?;
        verify::compare(&Scene::read(x)?, r, changes, dir)?;
        files::save_copy(x.d, &working, &root)
    })
    .context("Rebind private assembly")?;
    // Activating a member may cause Inventor to save its referenced
    // factory even on Save Copy As. Keep those writes in a staging folder.
    // Only the generated IAMs graduate from staging. Every original dependency
    // in the deliverable comes directly from the reviewed bytes.
    let mut generated = Sources::new();
    for name in r
        .copies
        .values()
        .map(String::as_str)
        .chain([files::basename(&r.root)?])
    {
        let src = dir.join(name);
        generated.insert(src.clone(), files::digest(&src)?);
        files::duplicate(&generated, &src, &output.join(name))?;
    }
    for src in r.sources.keys().filter(|p| **p != r.root) {
        files::duplicate(&r.sources, src, &output.join(files::basename(src)?))?;
    }
    stage.close()?;
    let dir = output;
    let root = dir.join(files::basename(&r.root)?);
    let mut out = files::run(a, &root, |x| {
        ready(x.d)?;
        verify::private(x.d, dir)?;
        ensure!(
            current_state(x.c)? == r.root_state,
            "Wrong root state after reopening"
        );
        let scene = Scene::read(x)?;
        verify::compare(&scene, r, changes, dir)?;
        let scopes = changes
            .iter()
            .map(|c| c.path.as_slice())
            .collect::<Vec<_>>();
        let hits = scene.interference_in(x, &scopes)?;
        ensure!(
            trial || hits.is_empty(),
            "Selected branch interferes. Review the trial"
        );
        let mut result = verify::identity(&scene, x.d)?;
        result["interference"] = json!(hits);
        result["collision_free"] = json!(hits.is_empty());
        ready(x.d)?;
        Ok(result)
    })
    .context("Audit reopened branch package")?;
    for (src, sha) in &r.sources {
        if src != &r.root {
            ensure!(
                files::digest(&dir.join(files::basename(src)?))? == *sha,
                "Changed a shared dependency"
            );
        }
    }
    out["copies"] = r.report["copies"].clone();
    Ok(out)
}
