//! Independent solid copies with a common affine map. No source edits.
use super::*;
use isolation::{History, files};
use serde::Serialize;
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};
mod exchange;
mod map;
mod native;
mod verify;
use map::{AffineMap, Matrix};
use verify::Metrics;
pub(super) use verify::Metrics as BodyMetrics;

request!(AffineBodies {
    document_id:String,
    /// Ordered, distinct, 1-based solid body indices. 1 to 16 entries.
    bodies:Vec<i32>,
    transform:AffineMap
});
request!(ApplyAffineBodies {
    document_id:String,
    bodies:Vec<i32>,
    transform:AffineMap,
    /// The fingerprint returned by affine_bodies_plan for the same source and transform.
    fingerprint:String
});
struct Selection {
    body: i32,
    solid: Obj,
    before: Metrics,
}
struct Review {
    selected: Vec<Selection>,
    matrix: Matrix,
    template: PathBuf,
    version: String,
    sources: BTreeMap<PathBuf, String>,
    report: Value,
}

fn indices(bodies: &[i32]) -> Result<()> {
    ensure!((1..=16).contains(&bodies.len()), "Select 1 to 16 bodies");
    let mut ids = HashSet::new();
    for &id in bodies {
        ensure!(
            id >= 1 && ids.insert(id),
            "Use distinct positive body indices"
        );
    }
    Ok(())
}
fn clean(d: &Obj) -> Result<()> {
    ensure!(
        !d.flag("Dirty")? && !d.flag("RequiresUpdate")?,
        "Save and update the source IPT and its references before transforming"
    );
    Ok(())
}
fn files_used(d: &Obj, templ: &Path) -> Result<BTreeMap<PathBuf, String>> {
    let refs = d.obj("AllReferencedDocuments")?;
    let n = refs.int("Count")?;
    ensure!((0..=1024).contains(&n), "Too many dependencies");
    let mut result = BTreeMap::from([(templ.to_owned(), files::digest(templ)?)]);
    let mut links = HashSet::new();
    for i in 0..=n {
        let file = if i == 0 {
            d.clone()
        } else {
            typed(refs.item(i)?)?
        };
        clean(&file)?;
        let path = PathBuf::from(local(&file.text("FullFileName")?, &["ipt", "iam"])?);
        let sha = files::digest(&path)?;
        result.insert(path, sha);
        // AllReferencedDocuments alone omits missing and non-native links.
        let descriptors = file.obj("File")?.obj("ReferencedFileDescriptors")?;
        let count = descriptors.int("Count")?;
        ensure!((0..=1024).contains(&count), "Too many referenced files");
        for j in 1..=count {
            let link = descriptors.item(j)?;
            ensure!(
                !link.flag("ReferenceMissing")?
                    && !link.flag("ReferenceDisabled")?
                    && !link.flag("ReferenceInternalNameDifferent")?,
                "Resolve missing, disabled or changed references first"
            );
            links.insert(PathBuf::from(local(
                &link.text("FullFileName")?,
                &["ipt", "iam", "stp", "step"],
            )?));
            ensure!(links.len() <= 1024, "Too many linked files");
        }
    }
    for link in links {
        if !result.contains_key(&link) {
            let ext = link
                .extension()
                .and_then(|e| e.to_str())
                .unwrap_or_default();
            ensure!(
                ext.eq_ignore_ascii_case("step") || ext.eq_ignore_ascii_case("stp"),
                "Unresolved native document"
            );
            result.insert(link.clone(), files::digest(&link)?);
        }
    }
    Ok(result)
}
fn review(a: &Obj, d: &Obj, id: &str, bodies: &[i32], transform: &AffineMap) -> Result<Review> {
    indices(bodies)?;
    let matrix = transform.resolve()?;
    let c = d.obj("ComponentDefinition")?;
    let solids = c.obj("SurfaceBodies")?;
    let n = solids.int("Count")?;
    let template = a
        .obj("FileManager")?
        .call("GetTemplateFile", vec![PART.into(), 8962.into()])?;
    let template = PathBuf::from(local(
        &windows::core::BSTR::try_from(&template)?.to_string(),
        &["ipt"],
    )?);
    let path = files::path(d, "ipt")?;
    let sources = files_used(d, &template)?;
    let digest = sources
        .get(&path)
        .context("Source path changed during review")?;
    let mut selected = vec![];
    let mut items = vec![];
    let mut budget = 4096;
    for &body in bodies {
        ensure!(body <= n, "No body {body}");
        let solid = solids.item(body)?;
        let before = Metrics::read(&solid).with_context(|| format!("Validate body {body}"))?;
        ensure!(before.faces <= budget, "Select at most 4096 faces in total");
        budget -= before.faces;
        let expected = matrix.point(before.center);
        check::coord(expected)?;
        items.push(json!({"body":body,"name":solid.text("Name")?,"volume_mm3":before.volume,"center_mm":before.center,
            "expected_volume_mm3":before.volume*matrix.determinant,"expected_center_mm":expected,
            "source_faces":before.faces,"source_edges":before.edges,"shells":before.shells}));
        selected.push(Selection {
            body,
            solid,
            before,
        });
    }
    let version = c.text("ModelGeometryVersion")?;
    ensure!(
        files::path(d, "ipt")? == path && target(a, id, &[PART])?.same(d)?,
        "Source changed during review"
    );
    // The immutable files, document state, ordered indices and complete map
    // are the inputs. Avoid binding to small numerical variations in COM
    // integration of the same part's mass properties across calls.
    let token = hash(&serde_json::to_vec(&(
        "affine-bodies-v1",
        id,
        &version,
        &path,
        &sources,
        bodies,
        transform,
    ))?);
    let report = json!({"document_id":id,"geometry_version":version,"source":path,
        "source_sha256":digest,"files_checked":sources.len(),"matrix":matrix,"bodies":items,
        "fingerprint":token,
        "scope":"New independent solid base features. A private STEP intermediate carries NURBS trims. Procedural surfaces can be approximated. Review the reopened body metrics and sample deviations."});
    Ok(Review {
        selected,
        matrix,
        template,
        version,
        sources,
        report,
    })
}
fn guarded<T>(a: &Obj, id: &str, f: impl FnOnce(&Obj) -> Result<T>) -> Result<T> {
    let d = target(a, id, &[PART])?;
    let tm = a.obj("TransactionManager")?;
    let docs = a.obj("Documents")?;
    ensure!(
        tm.pending_transaction()?.is_none() && d.flag("IsModifiable")?,
        "Finish the active edit first"
    );
    clean(&d)?;
    let version = d.obj("ComponentDefinition")?.text("ModelGeometryVersion")?;
    let history = History::read(&tm)?;
    let count = docs.int("Count")?;
    files::with_cleanup(
        || f(&d),
        || {
            ensure!(
                target(a, id, &[PART])?.same(&d)? && docs.int("Count")? == count,
                "Active document or open count changed"
            );
            ensure!(
                tm.pending_transaction()?.is_none() && history == History::read(&tm)?,
                "Transaction or undo history changed"
            );
            clean(&d)?;
            ensure!(
                d.obj("ComponentDefinition")?.text("ModelGeometryVersion")? == version,
                "Source geometry version changed"
            );
            Ok(())
        },
    )
}
pub fn affine_bodies_plan(a: &Obj, p: AffineBodies) -> Result<Value> {
    guarded(a, &p.document_id, |d| {
        Ok(review(a, d, &p.document_id, &p.bodies, &p.transform)?.report)
    })
}

fn build(a: &Obj, d: &Obj, id: &str, r: &Review, dir: &Path) -> Result<Value> {
    let scratch = tempfile::Builder::new()
        .prefix("transfer-")
        .tempdir_in(dir)?;
    let empty = scratch.path().join("Blank.ipt");
    let output = scratch.path().join("Scaled.ipt");
    files::duplicate(&r.sources, &r.template, &empty)?;
    let mut left = 500_000;
    let mut transfers = vec![];
    for (i, selection) in r.selected.iter().enumerate() {
        let solid = native::capture(&selection.solid, &r.matrix, &mut left)
            .with_context(|| format!("Read alternate body {}", selection.body))?;
        let step = exchange::step(&solid)
            .with_context(|| format!("Write boundary of body {}", selection.body))?;
        let file = scratch.path().join(format!("Solid{:02}.step", i + 1));
        use std::io::Write;
        fs::File::create_new(&file)?.write_all(step.as_bytes())?;
        transfers.push(file);
    }
    clean(d)?;
    ensure!(
        target(a, id, &[PART])?.same(d)?
            && d.flag("IsModifiable")?
            && d.obj("ComponentDefinition")?.text("ModelGeometryVersion")? == r.version
            && a.obj("TransactionManager")?
                .pending_transaction()?
                .is_none(),
        "Source or command changed during conversion"
    );
    let silent = a.flag("SilentOperation")?;
    a.set("SilentOperation", true)?;
    files::with_cleanup(
        || {
            files::run_active_import(a, &empty, |x| {
                let bodies = x.c.obj("SurfaceBodies")?;
                ensure!(
                    bodies.int("Count")? == 0 && x.d.obj("ReferencedDocuments")?.int("Count")? == 0,
                    "Use an empty metric part template"
                );
                let mut names = HashSet::new();
                for (i, selection) in r.selected.iter().enumerate() {
                    let path = files::text(&transfers[i])?.to_owned();
                    StepImport {
                        path,
                        linked: Some(false),
                        include_surfaces: Some(false),
                    }
                    .execute(x)
                    .with_context(|| format!("Import transformed body {}", selection.body))?;
                    // SurfaceBodies is a snapshot. Reacquire it after each base feature.
                    let bodies = x.c.obj("SurfaceBodies")?;
                    let n = bodies.int("Count")?;
                    ensure!(
                        n == i as i32 + 1,
                        "Expected one independent body per import, found {n} after import {}",
                        i + 1
                    );
                    let mut created = None;
                    for j in 1..=n {
                        let item = bodies.item(j)?;
                        if !names.contains(&item.text("Name")?) {
                            ensure!(created.is_none(), "Multiple new solids");
                            created = Some(item);
                        }
                    }
                    let item = created.context("Missing new solid")?;
                    let name = format!("Affine-{:03}", selection.body);
                    item.set("Name", name.as_str())?;
                    ensure!(item.text("Name")? == name, "Could not identify body");
                    names.insert(name);
                }
                files::update(x.d)?;
                ensure!(
                    x.d.obj("ReferencedDocuments")?.int("Count")? == 0,
                    "Unexpected external reference"
                );
                files::save_copy(x.d, &empty, &output)
            })
            .context("Construct private part")?;
            let final_file = dir.join("Scaled.ipt");
            fs::rename(&output, &final_file)?;
            // Verify with intermediates already gone, to detect a hidden STEP dependency.
            scratch.close()?;
            files::run(a, &final_file, |x| verify::reopen(x, r))
                .context("Reopen and verify scaled IPT")
        },
        || {
            a.set("SilentOperation", silent)
                .context("Restore Inventor SilentOperation")
        },
    )
}

fn run(a: &Obj, p: ApplyAffineBodies, trial: bool) -> Result<Value> {
    ensure!(
        p.fingerprint.len() == 64 && p.fingerprint.bytes().all(|v| v.is_ascii_hexdigit()),
        "Expected a plan fingerprint"
    );
    let (mut result, dir) = guarded(a, &p.document_id, |d| {
        let r = review(a, d, &p.document_id, &p.bodies, &p.transform)?;
        ensure!(
            r.report["fingerprint"] == p.fingerprint,
            "Stale affine fingerprint. Review the plan again"
        );
        let dir = tempfile::Builder::new()
            .prefix("affine-")
            .tempdir_in(output_dir()?)?;
        let work = files::with_cleanup(
            || build(a, d, &p.document_id, &r, dir.path()),
            || {
                ensure!(
                    files_used(d, &r.template)? == r.sources,
                    "Source files or template changed during reconstruction"
                );
                Ok(())
            },
        )?;
        Ok((work, dir))
    })?;
    result["fingerprint"] = json!(p.fingerprint);
    result["sources_verified"] = json!(true);
    result["history_verified"] = json!(true);
    result["committed"] = json!(!trial);
    result["reopened"] = json!(true);
    if trial {
        dir.close()?;
        result["rollback_verified"] = json!(true);
    } else {
        result["path"] = json!(dir.path().join("Scaled.ipt"));
        result["directory"] = json!(dir.keep());
    }
    Ok(result)
}
pub fn affine_bodies_trial(a: &Obj, p: ApplyAffineBodies) -> Result<Value> {
    run(a, p, true)
}
pub fn affine_bodies_export(a: &Obj, p: ApplyAffineBodies) -> Result<Value> {
    run(a, p, false)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn ordered_distinct_solid_indices() {
        assert!(indices(&[2, 1]).is_ok());
        assert!(indices(&[1, 1]).is_err());
        assert!(indices(&[]).is_err());
        assert!(indices(&[0]).is_err());
        assert!(indices(&(1..=16).collect::<Vec<_>>()).is_ok());
        assert!(indices(&(1..=17).collect::<Vec<_>>()).is_err());
    }
}
