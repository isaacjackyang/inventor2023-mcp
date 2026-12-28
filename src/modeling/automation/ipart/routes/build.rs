use super::*;

fn occurrence(c: &Obj, name: &str) -> Result<Obj> {
    let o = c.obj("Occurrences")?.indexed("ItemByName", name)?;
    ensure!(
        o.text("Name")? == name
            && !o.flag("Suppressed")?
            && !o.flag("Adaptive")?
            && !o.flag("IsPatternElement")?
            && !o.flag("IsSubstituteOccurrence")?,
        "Unexpected occurrence {name}"
    );
    Ok(o)
}
fn check_file(o: &Obj, expected: &Path) -> Result<()> {
    let doc = typed(o.obj("Definition")?.obj("Document")?)?;
    let path = PathBuf::from(local(&doc.text("FullFileName")?, &["iam", "ipt"])?);
    ensure!(
        path == expected,
        "Expected {}, found {}",
        expected.display(),
        path.display()
    );
    Ok(())
}
fn replace(x: &Ctx<'_>, name: &str, initial: &scene::Item, dest: &Path) -> Result<()> {
    let o = occurrence(x.c, name)?;
    check_file(&o, &initial.file).context("Resolve original occurrence in the private copy")?;
    let before = AssemblyState::read(x.c, name, placements(x.c)?)?;
    initial.placement.check(&before.occurrences[name], false)?;
    // Replace only this native occurrence in a private owning document. Never
    // call ChangeRowOfiPartMember on a shared source or edit a proxy.
    o.call("Replace", vec![files::text(dest)?.into(), false.into()])?;
    files::update(x.d)?;
    let mut after = placements(x.c)?;
    let new = before.new_name(name, &after)?;
    let changed = occurrence(x.c, &new)?;
    check_file(&changed, dest).context("Resolve destination occurrence")?;
    if new != name {
        changed.set("Name", name)?;
        files::update(x.d)?;
        check_file(&occurrence(x.c, name)?, dest)?;
        after = placements(x.c)?;
    }
    before.verify(&AssemblyState::read(x.c, name, after)?, name, name)
}
fn write_owner(a: &Obj, r: &Review, owner: &Route, out: &Path, dir: &Path) -> Result<()> {
    // Keep relative links resolvable without calling SaveAs on an open
    // source document. Even Save Copy As can clear existing Undo entries.
    let src = &r.scene.owners[owner];
    let (work, hash) = crate::modeling::isolation::duplicate(src, "iam")?;
    ensure!(
        crate::modeling::references::hex_hash(hash) == r.sources[src],
        "Owner changed after review"
    );
    let result = files::run(a, &work, |x| {
        ensure!(
            files::path(x.d, "iam")? == *work,
            "Expected the private IAM"
        );
        for (route, initial) in &r.scene.nodes {
            let (name, parent) = route.split_last().context("Missing occurrence path")?;
            if owner != parent {
                continue;
            }
            let file = if let Some(copy) = r.owners.get(route) {
                dir.join(copy)
            } else if let Some(member) = r.changes.get(route) {
                member.file.clone()
            } else {
                continue;
            };
            replace(x, name, initial, &file).with_context(|| format!("Rebind {route:?}"))?;
        }
        files::update(x.d)?;
        ensure!(
            x.d.flag("IsModifiable")?
                && files::path(x.d, "iam")? == *work
                && out.parent() == Some(dir)
                && !out.try_exists()?,
            "Expected a private document and a fresh export path"
        );
        x.d.call("SaveAs", vec![files::text(out)?.into(), true.into()])?;
        ensure!(
            files::path(x.d, "iam")? == *work && out.is_file(),
            "Save Copy As failed"
        );
        Ok(())
    });
    work.close()
        .context("Remove temporary assembly beside its source")?;
    result
}
fn verify(r: &Review, scene: &Scene, dir: &Path) -> Result<Value> {
    ensure!(
        scene.nodes.len() == r.scene.nodes.len() && scene.relations == r.scene.relations,
        "Occurrence count, constraints or assembly joints changed"
    );
    let mut deltas = Vec::new();
    for (path, old) in &r.scene.nodes {
        let current = scene
            .nodes
            .get(path)
            .with_context(|| format!("Occurrence disappeared {path:?}"))?;
        let member = r.changes.get(path);
        let copy = r.owners.get(path);
        let selected = member.is_some() || copy.is_some();
        old.placement
            .check(&current.placement, selected)
            .with_context(|| format!("Placement changed {path:?}"))?;
        ensure!(
            old.assembly == current.assembly
                && old.blocked == current.blocked
                && old.structure == current.structure
                && (member.is_some() || old.model_state == current.model_state),
            "Occurrence settings changed at {path:?}"
        );
        if let Some(new) = member {
            ensure!(
                scene.member(path)? == new,
                "Unexpected iPart row, part number, factory or content at {path:?}"
            );
            let prior = r.scene.member(path)?;
            deltas.push((
                files::text(&prior.file)?.to_owned(),
                prior.part_number.clone(),
                files::text(&new.file)?.to_owned(),
                new.part_number.clone(),
            ));
        } else if let Some(name) = copy {
            ensure!(
                current.file == dir.join(name),
                "Wrong subassembly binding at {path:?}"
            );
        } else {
            ensure!(
                old.key == current.key && old.file == current.file,
                "Unselected occurrence replaced at {path:?}"
            );
            if let Some(m) = r.scene.members.get(&old.file) {
                ensure!(
                    scene.member(path)? == m,
                    "Unselected member changed at {path:?}"
                );
            }
        }
    }
    for (file, sha) in &scene.sources {
        let private = file.parent() == Some(dir)
            && file
                .extension()
                .is_some_and(|v| v.eq_ignore_ascii_case("iam"));
        ensure!(
            private || r.sources.get(file) == Some(sha),
            "Unreviewed reference {}",
            file.display()
        );
    }
    ensure!(deltas.len() == r.changes.len(), "An edit was skipped");
    let check = bom::check(&r.scene.bom, &scene.bom, &deltas)?;
    Ok(
        json!({"bom_check":check,"bom":scene.bom,"verified_paths":deltas.len(),
        "placements_verified":scene.nodes.len(),"member_files_preserved":true,
        "owner_files_written":r.owners.values().collect::<BTreeSet<_>>().len(),
        "relationships_verified":scene.relations.len()}),
    )
}
pub(super) fn run(a: &Obj, r: &Review, dir: &Path) -> Result<Value> {
    let mut created = BTreeSet::new();
    for (owner, name) in r.owners.iter().rev() {
        if !created.insert(name) {
            continue;
        }
        let out = dir.join(if owner.is_empty() {
            "Switched.iam"
        } else {
            name
        });
        write_owner(a, r, owner, &out, dir).with_context(|| format!("Private owner {owner:?}"))?;
    }
    let root = dir.join("Switched.iam");
    files::run(a, &root, |x| {
        let state = Scene::read(x.d).context("Reopen saved iPart routes")?;
        ensure!(
            state.owners[&Route::new()] == root,
            "Unexpected exported root"
        );
        verify(r, &state, dir)
    })
}
