//! Isolate trials on saved, clean parts and assemblies. Aborting a normal edit can
//! leave a document dirty. Closing a hidden copy directly can clear Undo history.
//! Abort the document-open transaction itself after the inner edit aborts.
pub(super) mod files;
use super::*;
use sha2::{Digest, Sha256};
use std::{fs::File, io::Read, path::Path};

pub(super) fn digest(mut reader: impl Read) -> Result<[u8; 32]> {
    let mut state = Sha256::new();
    let mut buf = [0; 65536];
    loop {
        let n = reader.read(&mut buf)?;
        if n == 0 {
            return Ok(state.finalize().into());
        }
        state.update(&buf[..n]);
    }
}

// Use a sibling to preserve project-relative references. Never save, replace,
// or clear the Dirty flag on the source document.
pub(super) fn duplicate(path: &Path, suffix: &str) -> Result<(tempfile::TempPath, [u8; 32])> {
    ensure!(
        path.is_absolute()
            && path
                .extension()
                .and_then(|p| p.to_str())
                .is_some_and(|s| s.eq_ignore_ascii_case(suffix)),
        "Isolated preview requires a saved .{suffix} document"
    );
    let mut source = File::open(path)?;
    let mut copy = tempfile::Builder::new()
        .prefix("McpTrial-")
        .suffix(&format!(".{suffix}"))
        .tempfile_in(path.parent().context("No document folder")?)
        .context("Isolated trials require a temporary file in the model folder")?;
    let copied = std::io::copy(&mut source, &mut copy)?;
    ensure!(
        copied > 0 && copied == source.metadata()?.len(),
        "Incomplete trial copy"
    );
    let tmp = copy.into_temp_path();
    let hash = digest(File::open(&tmp)?)?;
    ensure!(
        digest(File::open(path)?)? == hash,
        "Source changed while copying"
    );
    Ok((tmp, hash))
}

#[derive(PartialEq, serde::Serialize)]
pub(super) struct History {
    committed: Vec<i32>,
    undone: Vec<i32>,
}
impl History {
    fn verify(&self, current: &Self) -> Result<()> {
        ensure!(
            current.committed == self.committed,
            "Inventor undo history changed ({} to {} committed entries). Check other commands or automation",
            self.committed.len(),
            current.committed.len()
        );
        ensure!(
            current.undone == self.undone,
            "Inventor redo history changed ({} to {} undone entries). Check other commands or automation",
            self.undone.len(),
            current.undone.len()
        );
        Ok(())
    }

    pub(super) fn read(tm: &Obj) -> Result<Self> {
        let ids = |name: &str| -> Result<Vec<i32>> {
            let list = tm.obj(name)?;
            (1..=list.int("Count")?)
                .map(|i| list.item(i)?.int("Id"))
                .collect()
        };
        Ok(Self {
            committed: ids("CommittedTransactions")?,
            undone: ids("UndoneTransactions")?,
        })
    }
}

#[derive(PartialEq)]
struct Saved {
    name: String,
    revision: String,
    saves: i32,
    geometry: String,
    state: String,
    references: Vec<(String, String, bool)>,
}
impl Saved {
    fn read(d: &Obj) -> Result<Self> {
        ensure!(
            !d.flag("Dirty")? && !d.flag("RequiresUpdate")? && d.flag("IsModifiable")?,
            "Expected an up-to-date, clean model"
        );
        let refs = d.obj("AllReferencedDocuments")?;
        let mut references = vec![];
        for i in 1..=refs.int("Count")? {
            let doc = refs.item(i)?;
            references.push((
                doc.text("FullDocumentName")?,
                doc.text("InternalName")?,
                doc.flag("Dirty")?,
            ));
        }
        references.sort_unstable();
        Ok(Self {
            name: d.text("InternalName")?,
            revision: d.text("DatabaseRevisionId")?,
            saves: d.int("FileSaveCounter")?,
            geometry: d.obj("ComponentDefinition")?.text("ModelGeometryVersion")?,
            state: d.text("ModelStateName")?,
            references,
        })
    }
}

pub(super) fn isolated(
    a: &Obj,
    tm: &Obj,
    original: &Obj,
    action: impl FnOnce(&Obj, &Obj) -> Result<Value>,
) -> Result<Value> {
    let path = original.text("FullFileName")?;
    let source = Path::new(&path);
    let saved = Saved::read(original)?;
    let docs = a.obj("Documents")?;
    let count = docs.int("Count")?;
    let suffix = match kind(original)? {
        PART => "ipt",
        ASSEMBLY => "iam",
        _ => bail!("Isolated preview requires an IPT or IAM"),
    };
    let (temp, hash) = duplicate(source, suffix)?;
    let file = temp.to_str().context("Invalid model folder name")?;
    let wrapper = tm.make(
        "StartTransactionForDocumentOpen",
        vec!["MCP isolated model preview".into()],
    )?;
    let result = (|| -> Result<Value> {
        let copy = crate::cad::typed(docs.make("Open", vec![file.into(), false.into()])?)?;
        ensure!(
            !copy.same(original)? && copy.text("FullFileName")?.eq_ignore_ascii_case(file),
            "Inventor did not open the temporary model"
        );
        wrapper.call("IdentifyForDocumentOpen", vec![copy.as_arg()])?;
        ensure!(
            crate::cad::active(a)?.same(original)? && Saved::read(&copy)? == saved,
            "Temporary model differs from the original. Check model state, references and unsaved changes"
        );
        let c = copy.obj("ComponentDefinition")?;
        action(&copy, &c)
    })();
    wrapper
        .call("Abort", vec![])
        .context("Failed to abort temporary model open. Inspect the document list")?;
    ensure!(
        docs.int("Count")? == count,
        "Open document count changed during preview"
    );
    temp.close().context("Could not remove temporary model")?;
    ensure!(
        Saved::read(original)? == saved && digest(File::open(source)?)? == hash,
        "Original model or references changed during preview"
    );
    result
}

pub(super) fn assembly_counts(c: &Obj) -> Result<[i32; 5]> {
    Ok([
        c.obj("Features")?.int("Count")?,
        c.obj("Parameters")?.int("Count")?,
        c.obj("Sketches")?.int("Count")?,
        c.obj("WorkPlanes")?.int("Count")?,
        c.obj("WorkAxes")?.int("Count")?,
    ])
}

pub(super) fn assembly_trial<T>(
    a: &Obj,
    document_id: &str,
    fingerprint: &str,
    review: impl Fn(&Obj, &Obj) -> Result<T>,
    execute: impl FnOnce(&Ctx<'_>, T) -> Result<Value>,
) -> Result<Value> {
    let d = target(a, document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let tm = a.obj("TransactionManager")?;
    ensure!(
        d.flag("IsModifiable")? && tm.pending_transaction()?.is_none(),
        "Finish the active command before an assembly trial"
    );
    let dirty = d.flag("Dirty")?;
    let original = assembly_counts(&c)?;
    let history = History::read(&tm)?;
    let plan = review(&d, &c)?;
    // A long preflight may span unrelated automation on the same desktop.
    // Check again before opening a scratch file or starting a transaction.
    ensure!(
        tm.pending_transaction()?.is_none() && d.flag("IsModifiable")?,
        "An Inventor command started during preflight. Finish it and review the plan again"
    );
    ensure!(
        target(a, document_id, &[ASSEMBLY])?.same(&d)? && d.flag("Dirty")? == dirty,
        "Active assembly changed during preflight"
    );
    history
        .verify(&History::read(&tm)?)
        .context("Assembly trial cancelled before editing")?;
    let run = |doc: &Obj, root: &Obj, ready: T| -> Result<Value> {
        let tx = tm.make(
            "StartTransaction",
            vec![doc.as_arg(), "MCP temporary assembly operation".into()],
        )?;
        let result = execute(&Ctx { a, d: doc, c: root }, ready);
        tx.call("Abort", vec![])
            .context("Assembly trial rollback failed. Inspect the assembly before editing")?;
        result
    };
    let trial = if dirty {
        run(&d, &c, plan)
    } else {
        drop(plan);
        isolated(a, &tm, &d, |copy, root| {
            // Rebind all COM handles and check the original fingerprint again.
            let ready = review(copy, root)
                .context("The scratch IAM does not match the reviewed assembly plan")?;
            run(copy, root, ready)
        })
    };
    // Repeat the operation-specific review to verify the original fingerprint.
    let restored = (|| -> Result<()> {
        let document = target(a, document_id, &[ASSEMBLY])?;
        let root = document.obj("ComponentDefinition")?;
        ensure!(
            tm.pending_transaction()?.is_none()
                && document.flag("IsModifiable")?
                && document.flag("Dirty")? == dirty
                && assembly_counts(&root)? == original,
            "Document state or collection counts changed"
        );
        ensure!(document.same(&d)?, "Active document identity changed");
        history.verify(&History::read(&tm)?)?;
        review(&document, &root)?;
        Ok(())
    })();
    restored
        .context("Could not verify assembly rollback. Inspect the assembly and refresh the plan")?;
    let mut result = trial.context("Assembly trial failed. Rollback verified")?;
    // The geometry version from within the aborted transaction is obsolete.
    result
        .as_object_mut()
        .context("Invalid trial response")?
        .remove("geometry_version");
    Ok(
        json!({"committed":false,"rollback_verified":true,"history_verified":true,"trial_mode":if dirty {"active_transaction"} else {"isolated_copy"},"fingerprint":fingerprint,"result":result}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn history_detects_replaced_ids_and_reordered_redo() -> Result<()> {
        let history = |committed, undone| History { committed, undone };
        let a = history(vec![6, 7], vec![10, 11]);
        a.verify(&history(vec![6, 7], vec![10, 11]))?;
        for (other, expected) in [
            (history(vec![7, 8], vec![10, 11]), "undo history"),
            (history(vec![], vec![10, 11]), "undo history"),
            (history(vec![6, 7], vec![11, 10]), "redo history"),
            (history(vec![6, 7], vec![]), "redo history"),
        ] {
            assert!(a.verify(&other).unwrap_err().to_string().contains(expected));
        }
        Ok(())
    }
    #[test]
    fn isolated_iam_copies_are_exact_unique_and_temporary() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let src = dir.path().join("組合件.IAM");
        let body = vec![83u8; 170_000];
        std::fs::write(&src, &body)?;
        let (a, h) = duplicate(&src, "iam")?;
        let (b, other) = duplicate(&src, "iam")?;
        assert_eq!(h, other);
        assert_ne!(a.to_path_buf(), b.to_path_buf());
        assert_eq!(a.parent(), src.parent());
        assert_eq!(std::fs::read(&a)?, body);
        std::fs::write(&a, b"new")?;
        assert_ne!(digest(File::open(&a)?)?, h);
        drop((a, b));
        assert_eq!(std::fs::read(&src)?, body);
        assert_eq!(std::fs::read_dir(dir.path())?.count(), 1);
        Ok(())
    }
    #[test]
    fn isolated_ipt_is_a_sibling_with_the_right_type() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let src = dir.path().join("橢圓.IPT");
        let data = b"saved sketch";
        std::fs::write(&src, data)?;
        assert!(duplicate(&src, "iam").is_err());
        let (temp, hash) = duplicate(&src, "ipt")?;
        assert_eq!(temp.parent(), src.parent());
        assert_eq!(temp.extension().unwrap(), "ipt");
        assert_eq!(hash, digest(&data[..])?);
        temp.close()?;
        assert_eq!(std::fs::read_dir(dir.path())?.count(), 1);
        Ok(())
    }
    #[test]
    fn failed_duplication_does_not_leave_an_iam() -> Result<()> {
        let dir = tempfile::tempdir()?;
        for name in ["empty.iam", "model.ipt"] {
            let path = dir.path().join(name);
            File::create(&path)?;
            assert!(duplicate(&path, "iam").is_err());
        }
        assert!(duplicate(Path::new("relative.iam"), "iam").is_err());
        assert_eq!(std::fs::read_dir(dir.path())?.count(), 2);
        Ok(())
    }
}
