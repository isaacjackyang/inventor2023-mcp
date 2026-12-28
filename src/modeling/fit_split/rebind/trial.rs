//! A broken IPT may require an update that cannot succeed until the repair.
//! Copy it without updating. Never relax the normal healthy-document
//! preconditions for other tools or discard the source's undo history.
use super::*;
use std::{fs, path::Path};

fn independent(x: &Ctx<'_>) -> Result<()> {
    ensure!(
        x.d.obj("ReferencedDocuments")?.int("Count")? == 0
            && x.d
                .obj("File")?
                .obj("ReferencedFileDescriptors")?
                .int("Count")?
                == 0,
        "Repair requires an independent IPT without external file references"
    );
    Ok(())
}

fn snapshot(x: &Ctx<'_>, p: &ProfileRebind) -> Result<Value> {
    ensure!(
        target(x.a, &p.document_id, &[PART])?.same(x.d)?
            && x.d.flag("IsModifiable")?
            && x.a
                .obj("TransactionManager")?
                .pending_transaction()?
                .is_none(),
        "Finish the current command and activate the original part"
    );
    independent(x)?;
    let mut state = p.identity(x)?;
    let path = x.d.text("FullFileName")?;
    if !path.is_empty() {
        state["file_sha256"] = json!(files::digest(&files::path(x.d, "ipt")?)?);
    }
    state["dirty"] = json!(x.d.flag("Dirty")?);
    state["pending"] = json!(x.d.flag("RequiresUpdate")?);
    Ok(state)
}

fn private(x: &Ctx<'_>, p: &ProfileRebind, before: &Value, dir: &Path) -> Result<Value> {
    let input = dir.join("Input.ipt");
    let output = dir.join("Repaired.ipt");
    if let Some(hash) = before["file_sha256"]
        .as_str()
        .filter(|_| before["dirty"] == false)
    {
        let file = files::path(x.d, "ipt")?;
        files::duplicate(
            &std::collections::BTreeMap::from([(file.clone(), hash.to_owned())]),
            &file,
            &input,
        )?;
    } else {
        ensure!(!input.try_exists()?, "Use a fresh repair directory");
        x.d.call("SaveAs", vec![files::text(&input)?.into(), true.into()])
            .context("Snapshot the editable IPT for trial")?;
    }
    let edited = files::run(x.a, &input, |q| {
        independent(q)?;
        let copy = p.identity(q)?;
        for k in [
            "feature_key",
            "previous_sketch_key",
            "sketch_key",
            "sketch_entities",
            "previous_entities",
            "feature_tree",
            "depth",
        ] {
            ensure!(copy[k] == before[k], "Source snapshot differs on {k}");
        }
        let result = p.apply(q, before)?;
        files::save_copy(q.d, &input, &output)?;
        Ok(result)
    })
    .context("Validate repair on a private part")?;
    fs::remove_file(&input)?;
    let contours: Contours = serde_json::from_value(edited["profile_loops"].clone())?;
    let links = read_links(&edited)?;
    let mut reopened = files::run(x.a, &output, |q| {
        independent(q)?;
        ensure!(!q.d.flag("Dirty")?, "Reopened repair was modified on load");
        p.inspect(q, before, &contours, &links)
    })
    .context("Verify repaired IPT after reopen")?;
    compare(&edited, &reopened)?;
    reopened["reopened"] = json!(true);
    Ok(reopened)
}

fn read_links(v: &Value) -> Result<Links> {
    v["projections"]
        .as_array()
        .context("Missing projection records")?
        .iter()
        .map(|row| {
            Ok((
                row["source_key"]
                    .as_str()
                    .context("Missing source key")?
                    .to_owned(),
                row["projected_key"]
                    .as_str()
                    .context("Missing projected key")?
                    .to_owned(),
            ))
        })
        .collect()
}

// Native reference keys created on a trial file need not equal newly
// allocated keys on commit. Compare each path by its linked source keys.
fn source_paths(v: &Value) -> Result<Contours> {
    let mut contours: Contours = serde_json::from_value(v["profile_loops"].clone())?;
    let links = read_links(v)?;
    if !links.is_empty() {
        let mut lookup = links
            .into_iter()
            .map(|(src, dst)| (dst, src))
            .collect::<std::collections::BTreeMap<_, _>>();
        for (_, path) in &mut contours {
            for item in path.iter_mut() {
                *item = lookup.remove(item).context("Unverified profile link")?;
            }
            path.sort();
        }
        ensure!(lookup.is_empty(), "Extra projection links");
    }
    contours.sort();
    Ok(contours)
}
fn compare(a: &Value, b: &Value) -> Result<()> {
    ensure!(
        source_paths(a)? == source_paths(b)? && a["solid_count"] == b["solid_count"],
        "Profile selection or solid count differs from preview"
    );
    for k in ["area_mm2", "volume_mm3"] {
        let first = a[k].as_f64().context("Missing trial measurement")?;
        let second = b[k].as_f64().context("Missing repair measurement")?;
        ensure!(
            (first - second).abs() <= 1e-5 + first.abs() * 1e-7,
            "Unexpected change in {k}"
        );
    }
    Ok(())
}

pub(super) fn run(a: &Obj, p: ProfileRebind, export: bool) -> Result<Value> {
    p.validate()?;
    ensure!(
        !export || (!p.commit && p.expected_identity.is_some()),
        "Export requires a preview identity"
    );
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let before = snapshot(&x, &p)?;
    ensure!(
        before["geometry_version"] == p.geometry_version,
        "Stale geometry version"
    );
    // Moving a donor not yet consumed by a solid can leave its reference
    // keys, volume and ModelGeometryVersion unchanged. Bind approval to the
    // native undo/redo sequence as well. Do not expose undo IDs to clients.
    let tm = a.obj("TransactionManager")?;
    let history = History::read(&tm)?;
    let digest = references::hash(&serde_json::to_vec(&(
        "profile-rebind-v3",
        &history,
        &p.document_id,
        &before,
    ))?);
    ensure!(
        p.expected_identity.as_ref().is_none_or(|s| s == &digest),
        "Stale feature or profile identity"
    );
    let docs = a.obj("Documents")?;
    let count = docs.int("Count")?;
    let mut work = tempfile::Builder::new();
    work.prefix("rebind-");
    let dir = if export {
        work.tempdir_in(output_dir()?)?
    } else {
        work.tempdir()?
    };
    let silent = a.flag("SilentOperation")?;
    a.set("SilentOperation", true)?;
    let preview = files::with_cleanup(
        || private(&x, &p, &before, dir.path()),
        || {
            a.set("SilentOperation", silent)
                .context("Restore Inventor prompts")?;
            ensure!(
                history == History::read(&tm)? && docs.int("Count")? == count,
                "Repair trial changed transaction history or open documents"
            );
            ensure!(
                snapshot(&x, &p)? == before,
                "Source changed during repair trial"
            );
            Ok(())
        },
    )?;
    let mut reply = if p.commit {
        dir.close()?;
        ensure!(
            target(a, &p.document_id, &[PART])?.same(&d)?,
            "Active source changed"
        );
        transaction(a, &d, "MCP repair extrusion profile", || {
            ensure!(
                p.identity(&x)?
                    .as_object()
                    .context("Missing identity")?
                    .iter()
                    .all(|(k, v)| before.get(k) == Some(v)),
                "Source changed before commit"
            );
            let result = p.apply(&x, &before)?;
            compare(&preview, &result)?;
            Ok(result)
        })?
    } else {
        let mut reply = json!({"committed":false,"isolated_copy":true,"source_unchanged":true,
            "history_verified":true,"exported":export,"result":preview});
        if export {
            reply["path"] = json!(dir.path().join("Repaired.ipt"));
            reply["directory"] = json!(dir.keep());
        } else {
            dir.close()?;
            reply["rollback_verified"] = json!(true);
        }
        reply
    };
    reply["identity"] = json!(digest);
    reply["reviewed"] = before;
    Ok(reply)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn row(src: &str, dst: &str, material: bool) -> Value {
        json!({"solid_count":1,"area_mm2":20,"volume_mm3":100,"profile_loops":[[material,[dst]]],
            "projections":[{"source_key":src,"projected_key":dst}]})
    }
    #[test]
    fn preview_and_commit_compare_link_sources_and_material() {
        let original = row("donor", "new-1", true);
        assert!(compare(&original, &row("donor", "new-2", true)).is_ok());
        assert!(compare(&original, &row("other", "new-1", true)).is_err());
        assert!(compare(&original, &row("donor", "new-1", false)).is_err());
    }
    #[test]
    fn lost_and_unselected_links_fail() {
        let mut r = row("donor", "project", true);
        r["profile_loops"] = json!([[true, ["different"]]]);
        assert!(source_paths(&r).is_err());
        r["profile_loops"] = json!([]);
        assert!(source_paths(&r).is_err());
    }
}
