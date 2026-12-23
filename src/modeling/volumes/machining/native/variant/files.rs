//! Only private copies are ever edited. Check actual resolved document
//! paths before every write and again after reopening the exported IAM.
use super::*;
pub(super) use isolation::files::{basename, digest, path, update};
use isolation::files::{duplicate, run, save_copy, text};

pub(super) fn trial(a: &Obj, r: &Review, p: &Machining) -> Result<Value> {
    let tm = a.obj("TransactionManager")?;
    let scratch = tempfile::Builder::new()
        .prefix("sweep-trial-")
        .tempdir_in(output_dir()?)?;
    let mut rows = vec![];
    for job in &r.jobs {
        let file = scratch.path().join(&job.file);
        duplicate(&r.sources, &job.source, &file)?;
        let result = run(a, &file, |x| {
            let tx = tm.make(
                "StartTransaction",
                vec![x.d.as_arg(), "MCP test component sweep".into()],
            )?;
            let result = job.build(x, p);
            tx.call("Abort", vec![]).context("Abort component trial")?;
            check_removed(job.before, volumes(x.c)?, false)?;
            result
        });
        ensure!(
            digest(&file)? == r.sources[&job.source],
            "Trial wrote to the scratch copy"
        );
        rows.push(result.with_context(|| format!("Trial for {}", job.name))?);
    }
    scratch.close()?;
    Ok(
        json!({"committed":false,"rollback_verified":true,"features":rows,"scope":"Isolated part cuts only. The assembly wiring is checked during export."}),
    )
}

fn check_assembly(c: &Obj, r: &Review, dir: &Path, edited: bool) -> Result<()> {
    // A background Open can load "Default" while the source is in
    // "[Primary]". Match it in the private IAM before comparing visibility.
    let manager = c.obj("RepresentationsManager")?;
    let active = || manager.obj("ActiveDesignViewRepresentation")?.text("Name");
    if active()? != r.view {
        manager
            .obj("DesignViewRepresentations")?
            .item(r.view.as_str())?
            .call("Activate", vec![])?;
        ensure!(active()? == r.view, "Wrong design view on the variant");
    }
    let state = AssemblyState::read(c, "", placements(c)?)?;
    let old = &r.snapshot.layout;
    ensure!(
        state.occurrences.len() == r.parts.len()
            && old.constraints == state.constraints
            && old.joints == state.joints,
        "Assembly relationships or occurrence count changed"
    );
    for (name, source) in &r.parts {
        let k = OccPath(vec![name.clone()]);
        let o = k.resolve(c)?;
        let d = o.obj("Definition")?.obj("Document")?;
        let job = r.jobs.iter().find(|j| edited && j.name == *name);
        let filename = job.map_or(basename(source)?, |j| j.file.as_str());
        let expected = dir.join(filename);
        ensure!(
            path(&d, "ipt")? == expected,
            "Reference for {name} did not resolve to {}",
            expected.display()
        );
        old.occurrences[name]
            .check(
                state.occurrences.get(name).context("Missing occurrence")?,
                true,
            )
            .with_context(|| format!("Check placement of {name}"))?;
        let volume = volumes(&o)?;
        if let Some(j) = job {
            j.check_volume(volume)?;
            check_removed(volume, volumes(&o.obj("Definition")?)?, false)?;
        } else {
            check_removed(r.snapshot.volumes[&k], volume, false)?;
        }
    }
    Ok(())
}
fn assemble(x: &Ctx<'_>, r: &Review, dir: &Path, p: &Machining) -> Result<Value> {
    check_assembly(x.c, r, dir, false).context("Before variant replacement")?;
    for job in &r.jobs {
        let occ = OccPath(vec![job.name.clone()]).resolve(x.c)?;
        let file = dir.join(&job.file);
        let before = AssemblyState::read(x.c, &job.name, placements(x.c)?)?;
        occ.call("Replace", vec![text(&file)?.into(), false.into()])?;
        update(x.d)?;
        let after = placements(x.c)?;
        let name = before.new_name(&job.name, &after)?;
        let candidate = OccPath(vec![name.clone()]).resolve(x.c)?;
        ensure!(
            path(&candidate.obj("Definition")?.obj("Document")?, "ipt")? == file,
            "Wrong replacement"
        );
        if name != job.name {
            candidate.set("Name", job.name.as_str())?;
        }
        update(x.d)?;
        before.verify(
            &AssemblyState::read(x.c, &job.name, placements(x.c)?)?,
            &job.name,
            &job.name,
        )?;
    }
    check_assembly(x.c, r, dir, true).context("After variant replacement")?;
    inspect(x.c, p)
}
pub(super) fn export(a: &Obj, r: &Review, p: &Machining) -> Result<Value> {
    let scratch = tempfile::Builder::new()
        .prefix("sweep-")
        .tempdir_in(output_dir()?)?;
    let dir = scratch.path();
    let root = dir.join(basename(&r.root)?);
    let working = dir.join(if basename(&r.root)?.eq_ignore_ascii_case("Working.iam") {
        "Working2.iam"
    } else {
        "Working.iam"
    });
    duplicate(&r.sources, &r.root, &working)?;
    for file in r.sources.keys().filter(|f| *f != &r.root) {
        duplicate(&r.sources, file, &dir.join(basename(file)?))?;
    }
    let mut made = vec![];
    for job in &r.jobs {
        let file = dir.join(&job.file);
        let stock = dir.join(basename(&job.source)?);
        let feature = run(a, &stock, |x| {
            let result = job.build(x, p)?;
            save_copy(x.d, &stock, &file)?;
            Ok(result)
        })
        .with_context(|| format!("Build {}", job.name))?;
        made.push(feature);
    }
    let before = run(a, &working, |x| {
        let result = assemble(x, r, dir, p)?;
        save_copy(x.d, &working, &root)?;
        Ok(result)
    })?;
    ensure!(
        r.sources[&r.root] == digest(&working)?,
        "Working assembly changed on disk"
    );
    std::fs::remove_file(&working)?;
    let mut report = run(a, &root, |x| {
        check_assembly(x.c, r, dir, true).context("Reopened assembly")?;
        inspect(x.c, p)
    })?;
    ensure!(
        report["identity_sha256"] == before["identity_sha256"],
        "Sweep identities changed after reopening"
    );
    for (i, job) in r.jobs.iter().enumerate() {
        let item = &mut report["features"][i];
        ensure!(
            item["identities"] == made[i]["identities"],
            "Part sweep keys changed"
        );
        let volume = item["volume_mm3"].as_f64().context("Missing volume")?;
        item["removed_mm3"] = json!(job.check_volume(volume)?);
        item["before_mm3"] = json!(job.before);
    }
    for file in r.parts.values() {
        ensure!(
            digest(&dir.join(basename(file)?))? == r.sources[file],
            "Untouched stock changed"
        );
    }
    report["assembly"] = json!(root);
    report["reopened"] = json!(true);
    report["committed"] = json!(true);
    report["directory"] = json!(scratch.keep());
    Ok(report)
}
