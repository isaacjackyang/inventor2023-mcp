//! A recovery set is immutable. Before the first publication it already
//! contains every original and replacement. Disk hashes, not a mutable
//! progress counter, identify which half of each pair was actually written.
use super::*;
use serde::Serialize;
use std::path::PathBuf;
mod files;
mod publish;
mod stage;

const TABLE_LIMIT: usize = 8 * 1024 * 1024;
const MAX_MANIFEST: usize = 32 * 1024 * 1024;
const FORMAT: &str = "InventorDesignRecoveryV1";

request!(GroupReview { documents: Vec<GroupDocument> });
request!(GroupSync {
    documents: Vec<GroupDocument>,
    fingerprint: String,
    /// A new ASCII identifier, 1-64 letters, digits, hyphens or underscores.
    run_id: String,
    /// Stop at a complete document boundary and resume later. Omit to finish all.
    checkpoint_after: Option<usize>
});
request!(SnapshotItem {document_id:String, workbook_path:Option<String>});
request!(ModelSnapshot {run_id:String, documents: Vec<SnapshotItem>});
request!(#[derive(Serialize, Clone, Debug, PartialEq, Eq)] RecoveryTarget {
    /// Full original part path from the sync review or snapshot.
    path: String,
    /// Repeat the original absolute workbook path, if any.
    workbook_path: Option<String>
});
#[derive(Serialize, Deserialize, JsonSchema, Debug, PartialEq, Eq, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum RecoveryAction {
    Restore,
    Resume,
}
request!(#[derive(Serialize)] RecoveryReview {
    run_id: String,
    /// SHA-256 returned by the original operation, or the sealed manifest digest after interruption.
    manifest_sha256: String,
    targets: Vec<RecoveryTarget>,
    action: RecoveryAction
});
request!(RecoveryApply {
    review: RecoveryReview,
    fingerprint: String
});

#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
struct Hashes {
    ipt: String,
    xlsx: Option<String>,
}
impl Hashes {
    fn matches(&self, target: &Self, other: &Self) -> bool {
        (self.ipt == target.ipt || self.ipt == other.ipt)
            && (self.xlsx == target.xlsx || self.xlsx == other.xlsx)
    }
}
#[derive(Serialize, Deserialize, Clone)]
#[serde(deny_unknown_fields)]
struct Image {
    hashes: Hashes,
    identity: Value,
    output: Option<GroupOutput>,
}
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Pair {
    target: RecoveryTarget,
    before: Image,
    after: Option<Image>,
}
impl Pair {
    fn desired(&self, action: RecoveryAction) -> Result<&Image> {
        match action {
            RecoveryAction::Restore => Ok(&self.before),
            RecoveryAction::Resume => self
                .after
                .as_ref()
                .context("Only a synchronization set has an after image"),
        }
    }
    fn state(&self, current: &Hashes) -> &'static str {
        let before = &self.before.hashes;
        if let Some(after) = &self.after {
            if current == before && current == &after.hashes {
                "unchanged"
            } else if current == before {
                "before"
            } else if current == &after.hashes {
                "after"
            } else if current.matches(before, &after.hashes) {
                "mixed"
            } else {
                "conflict"
            }
        } else if current == before {
            "before"
        } else {
            "modified"
        }
    }
}
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Manifest {
    format: String,
    run_id: String,
    pairs: Vec<Pair>,
}

fn limit(n: usize) -> Result<()> {
    ensure!((1..=16).contains(&n), "Choose 1 to 16 independent parts");
    Ok(())
}
fn fingerprint(v: &impl Serialize) -> Result<String> {
    Ok(files::digest(&serde_json::to_vec(v)?))
}
fn valid_digest(s: &str) -> bool {
    s.len() == 64
        && s.bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}
fn job_name(run: &str) -> Result<String> {
    ensure!(
        (1..=64).contains(&run.len())
            && run
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_'),
        "Use 1-64 ASCII letters, digits, '-' or '_' for run_id"
    );
    Ok(format!("design-group-{run}"))
}
fn job(run: &str, create: bool) -> Result<PathBuf> {
    let name = job_name(run)?;
    let base = if create {
        output_dir()?
    } else {
        output_root()?
    };
    let path = files::child(&files::dir(&base)?, &name)?;
    if create {
        files::create_dir(&path).context("Choose an unused run_id")?;
    }
    files::dir(&path)
}

fn path_text(p: &Path) -> Result<String> {
    Ok(p.to_str().context("Non-Unicode file path")?.to_owned())
}
fn stored(dir: &Path, i: usize, after: bool, book: bool) -> Result<PathBuf> {
    let side = if after { "after" } else { "before" };
    let ext = if book { "xlsx" } else { "ipt" };
    files::child(dir, &format!("{side}-{:02}.{ext}", i + 1))
}
impl RecoveryTarget {
    fn new(path: &str, book: Option<&str>) -> Result<Self> {
        let normalize = |s: &str, ext: &str| {
            let path = files::file(Path::new(s), ext)?;
            // Protect other runs too, even if the output root has since moved.
            for ancestor in path.ancestors().skip(1) {
                if ancestor
                    .file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(|name| name.to_ascii_lowercase().starts_with("design-group-"))
                {
                    ensure!(
                        !ancestor.join("manifest.json").try_exists()?
                            && !ancestor.join("manifest.sha256").try_exists()?,
                        "Recovery copies are not editable targets"
                    );
                }
            }
            path_text(&path)
        };
        Ok(Self {
            path: normalize(path, "ipt")?,
            workbook_path: book.map(|s| normalize(s, "xlsx")).transpose()?,
        })
    }
    fn book(&self) -> Result<Option<Vec<u8>>> {
        self.workbook_path
            .as_ref()
            .map(|p| files::read(Path::new(p), TABLE_LIMIT))
            .transpose()
    }
    fn hashes(&self) -> Result<Hashes> {
        Ok(Hashes {
            ipt: files::hash(Path::new(&self.path))?,
            xlsx: self
                .workbook_path
                .as_ref()
                .map(|p| files::exclusive(Path::new(p)))
                .transpose()?,
        })
    }
    fn unique(&self, seen: &mut HashSet<String>) -> Result<()> {
        for path in std::iter::once(&self.path).chain(self.workbook_path.iter()) {
            ensure!(
                seen.insert(path.to_lowercase()),
                "Duplicate part or workbook in this group"
            );
        }
        Ok(())
    }
    fn capture(&self, dir: &Path, i: usize, before: &Hashes) -> Result<()> {
        files::copy(
            Path::new(&self.path),
            &stored(dir, i, false, false)?,
            &before.ipt,
        )?;
        if let (Some(p), Some(sha)) = (&self.workbook_path, &before.xlsx) {
            files::copy(Path::new(p), &stored(dir, i, false, true)?, sha)?;
        }
        Ok(())
    }
}
impl Manifest {
    fn targets(&self) -> Vec<RecoveryTarget> {
        self.pairs.iter().map(|p| p.target.clone()).collect()
    }
    fn seal(&self, dir: &Path) -> Result<String> {
        let bytes = serde_json::to_vec_pretty(self)?;
        ensure!(bytes.len() <= MAX_MANIFEST, "Recovery manifest too large");
        let sha = files::create(&files::child(dir, "manifest.json")?, &bytes)?;
        files::create(&files::child(dir, "manifest.sha256")?, sha.as_bytes())?;
        Ok(sha)
    }
    fn validate(&self, req: &RecoveryReview, dir: &Path) -> Result<()> {
        limit(req.targets.len())?;
        ensure!(
            self.format == FORMAT && self.run_id == req.run_id && self.targets() == req.targets,
            "Recovery set or ordered target list does not match"
        );
        let mut seen = HashSet::new();
        for (i, p) in self.pairs.iter().enumerate() {
            let t = &p.target;
            t.unique(&mut seen)?;
            ensure!(
                RecoveryTarget::new(&t.path, t.workbook_path.as_deref())? == *t,
                "Target path changed"
            );
            for path in std::iter::once(&t.path).chain(t.workbook_path.iter()) {
                ensure!(
                    !Path::new(path).starts_with(dir),
                    "Recovery data cannot be its own destination"
                );
            }
            ensure!(
                p.after.is_some() == self.pairs[0].after.is_some(),
                "Mixed recovery set kinds"
            );
            p.desired(req.action)?;
            for (after, image) in [(false, Some(&p.before)), (true, p.after.as_ref())] {
                let Some(image) = image else { continue };
                ensure!(
                    image.identity["internal_name"]
                        .as_str()
                        .is_some_and(|s| !s.is_empty())
                        && image.identity["internal_name"] == p.before.identity["internal_name"]
                        && image.hashes.xlsx.is_some() == t.workbook_path.is_some(),
                    "Incomplete recovery identity"
                );
                ensure!(
                    image.output.is_some() == p.after.is_some(),
                    "Missing synchronization evidence"
                );
                for (book, sha) in [
                    (false, Some(&image.hashes.ipt)),
                    (true, image.hashes.xlsx.as_ref()),
                ] {
                    if let Some(sha) = sha {
                        ensure!(
                            valid_digest(sha)
                                && files::hash(&stored(dir, i, after, book)?)? == *sha,
                            "Recovery image {} was modified",
                            i + 1
                        );
                    }
                }
            }
        }
        Ok(())
    }
}
fn idle(a: &Obj) -> Result<()> {
    ensure!(
        a.flag("Ready")?
            && a.obj("TransactionManager")?
                .pending_transaction()?
                .is_none(),
        "Finish the current Inventor command first"
    );
    Ok(())
}
fn clean(d: &Obj) -> Result<()> {
    ensure!(
        kind(d)? == PART
            && !d.flag("Dirty")?
            && !d.flag("RequiresUpdate")?
            && d.flag("IsModifiable")?,
        "Use a saved, clean, editable, up-to-date IPT"
    );
    ensure!(
        d.obj("ReferencingDocuments")?.int("Count")? == 0
            && d.obj("ReferencedDocuments")?.int("Count")? == 0
            && d.obj("ComponentDefinition")?
                .obj("ModelStates")?
                .int("Count")?
                == 1,
        "Use independent single-state parts without open dependents or external model references"
    );
    Ok(())
}
fn visible(a: &Obj, t: &RecoveryTarget) -> Result<Option<Obj>> {
    let docs = a.obj("Documents")?.obj("VisibleDocuments")?;
    let mut out = None;
    for i in 1..=docs.int("Count")? {
        let d = docs.item(i)?;
        let name = d.text("FullFileName")?;
        if name.eq_ignore_ascii_case(&t.path)
            || (!name.is_empty()
                && Path::new(&name).canonicalize().ok().is_some_and(|p| {
                    p.to_string_lossy()
                        .trim_start_matches(r"\\?\")
                        .eq_ignore_ascii_case(&t.path)
                }))
        {
            ensure!(out.is_none(), "Multiple open handles to the same IPT");
            let d = typed(d)?;
            clean(&d)?;
            out = Some(d);
        }
    }
    Ok(out)
}
fn open_exact(a: &Obj, path: &Path) -> Result<Obj> {
    let name = path_text(path)?;
    let d = typed(
        a.obj("Documents")?
            .make("Open", vec![name.as_str().into(), true.into()])?,
    )?;
    ensure!(
        files::file(Path::new(&d.text("FullFileName")?), "ipt")? == path,
        "Inventor resolved a different model"
    );
    Ok(d)
}
fn active_id(a: &Obj) -> Result<Option<String>> {
    a.optional("ActiveDocument")?.as_ref().map(id).transpose()
}
fn activate(a: &Obj, original: &Option<String>) -> Result<()> {
    if let Some(doc) = original
        && active_id(a)?.as_ref() != Some(doc)
    {
        find(a, doc)?.call("Activate", vec![])?;
        ensure!(
            active_id(a)?.as_ref() == Some(doc),
            "Original active document could not be reactivated"
        );
    }
    Ok(())
}

pub fn design_group_plan(a: &Obj, p: GroupReview) -> Result<Value> {
    Ok(stage::review(a, &p.documents)?.report)
}
pub fn design_group_sync(a: &Obj, p: GroupSync) -> Result<Value> {
    let original = active_id(a)?;
    let result = stage::sync(a, p);
    let activated = activate(a, &original);
    let mut report = result?;
    report["active_restored"] = json!(activated.is_ok());
    Ok(report)
}
pub fn snapshot_models(a: &Obj, p: ModelSnapshot) -> Result<Value> {
    stage::snapshot(a, p)
}
pub fn design_recovery_plan(a: &Obj, p: RecoveryReview) -> Result<Value> {
    Ok(publish::review(a, &p)?.report)
}
pub fn design_recover(a: &Obj, p: RecoveryApply) -> Result<Value> {
    let original = active_id(a)?;
    let result = publish::apply(a, &p.review, &p.fingerprint, None);
    let activated = activate(a, &original);
    let mut report = result?;
    report["active_restored"] = json!(activated.is_ok());
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn hashes(ipt: &str, book: &str) -> Hashes {
        Hashes {
            ipt: ipt.into(),
            xlsx: Some(book.into()),
        }
    }
    #[test]
    fn interruption_between_two_files_is_recoverable_but_foreign_bytes_are_not() {
        let before = hashes("old", "base");
        let after = hashes("new", "result");
        assert!(hashes("new", "base").matches(&before, &after));
        assert!(hashes("old", "result").matches(&before, &after));
        assert!(!hashes("other", "base").matches(&before, &after));
        assert!(!hashes("old", "external").matches(&before, &after));
    }
    #[test]
    fn other_jobs_cannot_replace_recovery_images() -> Result<()> {
        let temp = tempfile::tempdir()?;
        let root = files::dir(temp.path())?;
        let dir = root.join("Design-Group-Previous");
        files::create_dir(&dir)?;
        let original = root.join("original.ipt");
        let model = stored(&dir, 0, false, false)?;
        let book = stored(&dir, 0, true, true)?;
        for p in [&original, &model, &book] {
            files::create(p, b"test")?;
        }
        files::create(&dir.join("manifest.json"), b"{}")?;
        let original = path_text(&original)?;
        RecoveryTarget::new(&original, None)?;
        assert!(RecoveryTarget::new(&path_text(&model)?, None).is_err());
        assert!(RecoveryTarget::new(&original, Some(&path_text(&book)?)).is_err());
        Ok(())
    }
    #[test]
    fn journal_names_are_single_new_components() {
        assert!(job_name("Batch-07_A").is_ok());
        for bad in ["", "..", "a:b", "x/y", "C:\\temp", "run.txt", " a"] {
            assert!(job_name(bad).is_err())
        }
        assert!(job_name(&"x".repeat(65)).is_err());
    }
}
