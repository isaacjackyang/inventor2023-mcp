//! Reconstruct an independent assembly package. File identity is taken from
//! native descriptors. A projected edge must bind before and after Save Copy As.
use super::*;
use isolation::{History, files};
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

request!(ProjectionEdge {
    sketch: String,
    /// One-based SketchEntities index, including points.
    entity_index: i32,
    /// Previously captured IPT edge token, for example from an earlier preview.
    reference: String
});
request!(ProjectionRepair {
    /// Absolute path to a closed, trusted IAM with planar projected edges.
    assembly: String,
    /// Supply all direct IPTs, including any that moved. Only one path may
    /// match each original internal identity. Independent, single-state parts.
    candidates: Vec<String>,
    /// Optional complete set of original edge bindings. Reject changes or omissions.
    expected_edges: Option<Vec<ProjectionEdge>>,
    /// Default false. True writes a separate package under INVENTOR_MCP_OUTPUT.
    export: Option<bool>,
    /// Required for export. Review the preview and its edge mapping first.
    fingerprint: Option<String>
});

type EdgeId = (String, i32);
type Keys = BTreeMap<EdgeId, String>;
type Sources = BTreeMap<PathBuf, String>;

struct PartLink {
    source: PathBuf,
    name: String,
    missing: bool,
}
struct Plan {
    original: PathBuf,
    files: Sources,
    parts: BTreeMap<String, PartLink>,
    expected: Keys,
    summary: Value,
}

fn required_keys(items: Option<Vec<ProjectionEdge>>) -> Result<Keys> {
    let mut keys = Keys::new();
    if let Some(items) = items {
        ensure!(
            (1..=256).contains(&items.len()),
            "Supply 1 to 256 expected edges"
        );
        for row in items {
            ensure!(
                !row.sketch.trim().is_empty()
                    && row.entity_index > 0
                    && row.reference.len() == 64
                    && row.reference.bytes().all(|c| c.is_ascii_hexdigit()),
                "Invalid sketch, entity index or reference"
            );
            ensure!(
                keys.insert((row.sketch, row.entity_index), row.reference)
                    .is_none(),
                "Duplicate projection address"
            );
        }
    }
    Ok(keys)
}
fn identity(s: String) -> Result<String> {
    ensure!(
        !s.trim().is_empty() && s.bytes().any(|c| c.is_ascii_hexdigit() && c != b'0'),
        "Missing native file identity"
    );
    Ok(s.to_ascii_lowercase())
}
fn read_disk<T>(app: &Obj, path: &Path, read: impl FnOnce(&Obj) -> Result<T>) -> Result<T> {
    let d = app.make("Open", vec![files::text(path)?.into()])?;
    let result = (|| {
        let f = d.obj("File")?;
        ensure!(
            f.text("FullFileName")?
                .eq_ignore_ascii_case(files::text(path)?),
            "Redirected file"
        );
        read(&f)
    })();
    d.call("Close", vec![])?;
    result
}
fn choose<'a>(files: &'a [(String, PathBuf)], id: &str) -> Result<&'a Path> {
    let mut matches = files.iter().filter(|(k, _)| k == id);
    let path = &matches
        .next()
        .context("No candidate matches the original IPT identity")?
        .1;
    ensure!(
        matches.next().is_none(),
        "Ambiguous IPT identity. Supply only the intended revision"
    );
    Ok(path)
}
fn plan(p: ProjectionRepair) -> Result<Plan> {
    ensure!(
        (1..=32).contains(&p.candidates.len()),
        "Provide 1 to 32 trusted candidate files"
    );
    let expected = required_keys(p.expected_edges)?;
    let original = PathBuf::from(local(&p.assembly, &["iam"])?);
    let mut sources = Sources::from([(original.clone(), files::digest(&original)?)]);
    let mut candidates = vec![];
    let app = Obj::apprentice()?;
    for path in p.candidates {
        let path = PathBuf::from(local(&path, &["ipt"])?);
        ensure!(
            sources
                .insert(path.clone(), files::digest(&path)?)
                .is_none(),
            "Repeated candidate"
        );
        let id = read_disk(&app, &path, |f| {
            ensure!(
                f.obj("ReferencedFileDescriptors")?.int("Count")? == 0,
                "Expected independent IPTs without external file references"
            );
            identity(f.text("InternalName")?)
        })?;
        candidates.push((id, path));
    }
    let mut parts = BTreeMap::new();
    let mut rows = vec![];
    let mut names = HashSet::new();
    read_disk(&app, &original, |f| {
        let refs = f.obj("ReferencedFileDescriptors")?;
        let n = refs.int("Count")?;
        ensure!((1..=32).contains(&n), "Expected 1 to 32 direct IPT links");
        for i in 1..=n {
            let r = refs.item(i)?;
            ensure!(!r.flag("ReferenceDisabled")?, "Disabled reference {i}");
            let id = identity(r.text("ReferencedFileInternalName")?)?;
            let path = r.text("FullFileName")?;
            let reported = Path::new(&path);
            ensure!(
                reported
                    .extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("ipt")),
                "Only direct IPT sources are supported"
            );
            let source = choose(&candidates, &id)?.to_path_buf();
            // Only use a basename from a canonical, caller-supplied local file.
            let name = files::basename(&source)?.to_string();
            ensure!(
                names.insert(name.to_lowercase()),
                "Two required IPTs have the same output name"
            );
            let missing = r.flag("ReferenceMissing")?;
            rows.push(json!({"internal_name":id,"reported":path,"missing":missing,
                "identity_changed":r.flag("ReferenceInternalNameDifferent")?,
                "source":source,"output_name":name,"sha256":sources[&source]}));
            ensure!(
                parts
                    .insert(
                        id,
                        PartLink {
                            source,
                            name,
                            missing
                        }
                    )
                    .is_none(),
                "An internal name identifies more than one assembly descriptor"
            );
        }
        Ok(())
    })?;
    let summary = json!({"assembly":original,"assembly_sha256":sources[&original],"sources":rows,
        "candidates":sources});
    Ok(Plan {
        original,
        files: sources,
        parts,
        expected,
        summary,
    })
}
fn rebind(x: &Ctx<'_>, r: &Plan, folder: &Path) -> Result<()> {
    let file = x.d.obj("File")?;
    let refs = file.obj("ReferencedFileDescriptors")?;
    let n = refs.int("Count")?;
    ensure!(
        n as usize == r.parts.len(),
        "Assembly reference count changed"
    );
    // Resolve one identity at a time. Replacement can reorder the collection.
    for (id, part) in &r.parts {
        let mut found = None;
        for i in 1..=n {
            let desc = refs.item(i)?;
            if identity(desc.text("ReferencedFileInternalName")?)? == *id {
                ensure!(
                    found.replace(desc).is_none(),
                    "Ambiguous assembly reference"
                );
            }
        }
        let desc = found.context("Assembly descriptor changed")?;
        let dest = folder.join(&part.name);
        if desc.flag("ReferenceMissing")?
            || desc.flag("ReferenceInternalNameDifferent")?
            || !desc
                .text("FullFileName")?
                .eq_ignore_ascii_case(files::text(&dest)?)
        {
            desc.call("ReplaceReference", vec![files::text(&dest)?.into()])?;
        }
    }
    files::update(x.d)
}
fn verify_sources(x: &Ctx<'_>, r: &Plan, folder: &Path) -> Result<BTreeMap<String, Vec<String>>> {
    let docs = x.d.obj("AllReferencedDocuments")?;
    let mut found = HashSet::new();
    for i in 1..=docs.int("Count")? {
        let d = typed(docs.item(i)?)?;
        let id = identity(d.text("InternalName")?)?;
        let part = r.parts.get(&id).context("Unexpected document resolved")?;
        ensure!(
            kind(&d)? == PART
                && files::path(&d, "ipt")? == folder.join(&part.name)
                && !d.flag("RequiresUpdate")?
                && !d.flag("Dirty")?
                && d.obj("ComponentDefinition")?
                    .obj("ModelStates")?
                    .int("Count")?
                    == 1
                && found.insert(id),
            "Not a clean independent single-state private IPT"
        );
    }
    ensure!(found.len() == r.parts.len(), "Missing assembly participant");
    let refs = x.d.obj("File")?.obj("ReferencedFileDescriptors")?;
    ensure!(
        refs.int("Count")? as usize == found.len(),
        "Unexpected assembly file reference"
    );
    for i in 1..=refs.int("Count")? {
        let desc = refs.item(i)?;
        ensure!(
            !desc.flag("ReferenceMissing")?
                && !desc.flag("ReferenceDisabled")?
                && !desc.flag("ReferenceInternalNameDifferent")?,
            "A reference is unresolved or mismatched"
        );
        let id = identity(desc.text("ReferencedFileInternalName")?)?;
        let part = r.parts.get(&id).context("Unexpected descriptor")?;
        ensure!(
            files::path(&desc.obj("ReferencedFile")?, "ipt")? == folder.join(&part.name),
            "A reference escaped the private package"
        );
    }
    let occ = x.c.obj("Occurrences")?;
    ensure!(
        (1..=512).contains(&occ.int("Count")?),
        "Expected up to 512 component occurrences"
    );
    let mut names = BTreeMap::<String, Vec<String>>::new();
    for i in 1..=occ.int("Count")? {
        let item = occ.item(i)?;
        ensure!(
            !item.flag("Suppressed")? && !item.flag("Adaptive")?,
            "Suppressed or adaptive occurrence"
        );
        let id = identity(
            item.obj("Definition")?
                .obj("Document")?
                .text("InternalName")?,
        )?;
        ensure!(found.contains(&id), "Unexpected occurrence definition");
        names.entry(id).or_default().push(item.text("Name")?);
    }
    Ok(names)
}

// Projected curves on an assembly can return an Edges collection of *native*
// IPT edges instead of an EdgeProxy. Never guess the occurrence in that case.
fn edge_from(entity: &Obj) -> Result<(Obj, Option<String>)> {
    let mut e = entity
        .obj("ReferencedEntity")
        .context("Projection is disconnected")?;
    if e.int("Type")? == 1073963056 {
        ensure!(
            e.int("Count")? == 1,
            "Ambiguous or empty projected edge collection"
        );
        e = e.item(1)?;
    }
    let mut occurrence = None;
    if e.int("Type")? != 67120176 {
        occurrence = Some(
            e.obj("ContainingOccurrence")
                .context("Expected a projected IPT edge")?
                .text("Name")?,
        );
        e = e.obj("NativeObject")?;
    }
    ensure!(e.int("Type")? == 67120176, "Unsupported projected geometry");
    Ok((e, occurrence))
}
struct Audit {
    rows: Vec<Value>,
    keys: Keys,
}
fn audit(x: &Ctx<'_>, r: &Plan, dir: &Path, expected: &Keys) -> Result<Audit> {
    ensure!(
        !x.d.flag("RequiresUpdate")? && x.c.obj("ModelStates")?.int("Count")? == 1,
        "Expected a resolved single-state assembly"
    );
    let occurrences = verify_sources(x, r, dir)?;
    let sketches = x.c.obj("Sketches")?;
    let n = sketches.int("Count")?;
    ensure!(
        (1..=128).contains(&n),
        "Expected 1 to 128 planar assembly sketches"
    );
    let mut rows = vec![];
    let mut keys = Keys::new();
    let mut used = HashSet::new();
    let mut total = 0;
    for i in 1..=n {
        let sketch = sketches.item(i)?;
        let name = sketch.text("Name")?;
        let entities = sketch.obj("SketchEntities")?;
        let count = entities.int("Count")?;
        ensure!(
            (0..=4096 - total).contains(&count),
            "Too many sketch entities"
        );
        total += count;
        for j in 1..=count {
            let entity = entities.item(j)?;
            let kind = entity.int("Type")?;
            if kind == 83896576 || !entity.flag("Reference")? {
                continue;
            }
            ensure!(rows.len() < 256, "More than 256 projected edges");
            ensure!(
                sketch.int("HealthStatus")? == 11778,
                "Unhealthy projected sketch {name}"
            );
            let (edge, owner) =
                edge_from(&entity).with_context(|| format!("{name}, sketch entity {j}"))?;
            let d = typed(
                edge.obj("Parent")?
                    .obj("ComponentDefinition")?
                    .obj("Document")?,
            )?;
            let id = identity(d.text("InternalName")?)?;
            let link = r
                .parts
                .get(&id)
                .context("Projected edge does not belong to a reviewed IPT")?;
            ensure!(
                files::path(&d, "ipt")? == dir.join(&link.name),
                "Incorrect projection document"
            );
            let names = occurrences.get(&id).context("No matching occurrence")?;
            let occurrence = match owner {
                Some(name) if names.contains(&name) => name,
                None if names.len() == 1 => names[0].clone(),
                _ => bail!("Ambiguous occurrence for {name}, entity {j}"),
            };
            let address = (name.clone(), j);
            let token = if expected.is_empty() {
                references::projection_key(&d, &edge, files::text(&link.source)?)?
            } else {
                let key = expected
                    .get(&address)
                    .context("Unexpected or renumbered projection")?;
                references::check_projection(&d, &edge, key)
                    .with_context(|| format!("Check {name} entity {j}"))?;
                // Keep the original token across repeated previews and reopens.
                // A fresh context on every bind would grow the key cache indefinitely.
                key.clone()
            };
            let adjacent = edge.obj("Faces")?;
            let mut producers = std::collections::BTreeSet::new();
            for k in 1..=adjacent.int("Count")? {
                if let Ok(f) = adjacent.item(k)?.obj("CreatedByFeature") {
                    producers.insert(f.text("Name")?);
                }
            }
            let length = entity.number("Length").ok().map(|cm| cm * 10.);
            rows.push(
                json!({"sketch":name,"entity_index":j,"entity_type":kind,"occurrence":occurrence,
                "source":link.name,"source_identity":id,"projected_length_mm":length,
                "adjacent_features":producers,"reference":token}),
            );
            ensure!(
                keys.insert(address, token).is_none(),
                "Duplicate projection address"
            );
            used.insert(id);
        }
    }
    ensure!(!rows.is_empty(), "No associated projected edges found");
    ensure!(
        expected.is_empty() || keys.len() == expected.len(),
        "Missing expected projection"
    );
    ensure!(
        r.parts
            .iter()
            .all(|(id, p)| !p.missing || used.contains(id)),
        "A missing source has no verified projected edge"
    );
    Ok(Audit { rows, keys })
}

fn build(a: &Obj, r: &Plan, dir: &Path) -> Result<Audit> {
    let input = dir.join("ProjectionTrial.iam");
    let output = dir.join("Repaired.iam");
    files::duplicate(&r.files, &r.original, &input)?;
    for p in r.parts.values() {
        files::duplicate(&r.files, &p.source, &dir.join(&p.name))?;
    }
    let before = files::run(a, &input, |x| {
        rebind(x, r, dir)?;
        let before = audit(x, r, dir, &r.expected)?;
        files::save_copy(x.d, &input, &output)?;
        Ok(before)
    })
    .context("Check private assembly")?;
    std::fs::remove_file(&input)?;
    let after = files::run(a, &output, |x| {
        files::update(x.d)?;
        audit(x, r, dir, &before.keys)
    })
    .context("Reopen repaired assembly and bind native edge keys")?;
    for (pre, post) in before.rows.iter().zip(&after.rows) {
        for field in [
            "entity_type",
            "occurrence",
            "source_identity",
            "adjacent_features",
            "projected_length_mm",
        ] {
            ensure!(
                pre[field] == post[field],
                "Projection {field} changed after saving"
            );
        }
    }
    for p in r.parts.values() {
        ensure!(
            files::digest(&dir.join(&p.name))? == r.files[&p.source],
            "A private part changed"
        );
    }
    Ok(after)
}
fn fingerprint(r: &Plan, rows: &[Value]) -> Result<String> {
    // Native key contexts can vary across independent document loads. File bytes,
    // the reviewed mapping and any caller-pinned tokens are stable.
    let mut projection = rows.to_vec();
    for row in &mut projection {
        row["reference"] = Value::Null;
    }
    let pins = r.expected.iter().collect::<Vec<_>>();
    Ok(references::hash(&serde_json::to_vec(&(
        &r.summary, pins, projection,
    ))?))
}
pub fn repair_projection(a: &Obj, p: ProjectionRepair) -> Result<Value> {
    let export = p.export.unwrap_or(false);
    let reviewed = p.fingerprint.clone();
    ensure!(
        !export
            || reviewed
                .as_ref()
                .is_some_and(|s| s.len() == 64 && s.bytes().all(|c| c.is_ascii_hexdigit())),
        "Export requires the reviewed preview fingerprint"
    );
    let tm = a.obj("TransactionManager")?;
    ensure!(
        tm.pending_transaction()?.is_none(),
        "Finish the active transaction"
    );
    let history = History::read(&tm)?;
    let docs = a.obj("Documents")?;
    let count = docs.int("Count")?;
    let r = plan(p)?;
    for i in 1..=count {
        let path = docs.item(i)?.text("FullFileName")?;
        ensure!(
            !r.files
                .keys()
                .any(|f| f.to_string_lossy().eq_ignore_ascii_case(&path)),
            "Close the source assembly and candidate files first"
        );
    }
    let scratch = tempfile::Builder::new()
        .prefix("projection-")
        .tempdir_in(output_dir()?)?;
    let silent = a.flag("SilentOperation")?;
    a.set("SilentOperation", true)?;
    let result = build(a, &r, scratch.path());
    a.set("SilentOperation", silent)
        .context("Restore SilentOperation")?;
    ensure!(
        docs.int("Count")? == count
            && tm.pending_transaction()?.is_none()
            && history == History::read(&tm)?,
        "Open documents, transaction or undo history changed"
    );
    for (p, sha) in &r.files {
        ensure!(
            files::digest(p)? == *sha,
            "Source changed during verification"
        );
    }
    let audit = result?;
    let fingerprint = fingerprint(&r, &audit.rows)?;
    ensure!(
        reviewed.is_none_or(|s| s == fingerprint),
        "Stale projection preview. Review again"
    );
    let mut out = r.summary;
    out["fingerprint"] = json!(fingerprint);
    out["projections"] = json!(audit.rows);
    out["expected_edges"] = json!(
        audit
            .keys
            .into_iter()
            .map(|((s, i), k)| json!({"sketch":s,"entity_index":i,"reference":k}))
            .collect::<Vec<_>>()
    );
    out["exported"] = json!(export);
    out["reopened"] = json!(true);
    out["source_hashes_verified"] = json!(true);
    out["edge_keys_verified"] = json!(true);
    out["history_verified"] = json!(true);
    if export {
        out["path"] = json!(scratch.path().join("Repaired.iam"));
        out["directory"] = json!(scratch.keep());
    } else {
        scratch.close()?;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn file_identity_wins_over_duplicate_basenames() -> Result<()> {
        let mut choices = vec![
            ("other".into(), "one/Plate.ipt".into()),
            ("right".into(), "two/Plate.ipt".into()),
        ];
        assert_eq!(choose(&choices, "right")?, Path::new("two/Plate.ipt"));
        assert!(choose(&choices, "unknown").is_err());
        choices.push(("right".into(), "three/Renamed.ipt".into()));
        assert!(choose(&choices, "right").is_err());
        assert!(identity("{00000000-0000-0000-0000-000000000000}".into()).is_err());
        Ok(())
    }
    #[test]
    fn require_complete_unique_edge_addresses() {
        let key = |i| ProjectionEdge {
            sketch: "Trace".to_string(),
            entity_index: i,
            reference: "a".repeat(64),
        };
        assert!(required_keys(Some(vec![key(1), key(2)])).is_ok());
        assert!(required_keys(Some(vec![key(1), key(1)])).is_err());
        assert!(required_keys(Some(vec![key(0)])).is_err());
        assert!(required_keys(Some(vec![])).is_err());
    }
}
