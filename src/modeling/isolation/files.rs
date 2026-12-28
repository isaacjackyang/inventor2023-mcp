//! Checked file copies and temporary document-open transactions for private variants.
use crate::modeling::*;
use std::{
    collections::BTreeMap,
    fs::File,
    path::{Path, PathBuf},
};

pub(in crate::modeling) fn digest(p: &Path) -> Result<String> {
    Ok(references::hex_hash(super::digest(File::open(p)?)?))
}
pub(in crate::modeling) fn text(p: &Path) -> Result<&str> {
    p.to_str().context("Invalid output path")
}
pub(in crate::modeling) fn basename(p: &Path) -> Result<&str> {
    p.file_name()
        .and_then(|s| s.to_str())
        .context("Missing filename")
}
pub(in crate::modeling) fn path(d: &Obj, ext: &str) -> Result<PathBuf> {
    Ok(local(&d.text("FullFileName")?, &[ext])?.into())
}
pub(in crate::modeling) fn update(d: &Obj) -> Result<()> {
    ensure!(
        bool::try_from(&d.call("Update2", vec![false.into()])?)? && !d.flag("RequiresUpdate")?,
        "Failed to recompute variant"
    );
    Ok(())
}
pub(in crate::modeling) fn duplicate(
    sources: &BTreeMap<PathBuf, String>,
    from: &Path,
    to: &Path,
) -> Result<()> {
    let mut out = File::create_new(to)?;
    std::io::copy(&mut File::open(from)?, &mut out)?;
    drop(out);
    ensure!(
        sources.get(from) == Some(&digest(to)?),
        "Source changed during copy"
    );
    Ok(())
}
fn opened(a: &Obj, file: &Path, visible: bool) -> Result<Obj> {
    let doc = typed(
        a.obj("Documents")?
            .make("Open", vec![text(file)?.into(), visible.into()])?,
    )?;
    ensure!(
        doc.text("FullFileName")?.eq_ignore_ascii_case(text(file)?),
        "Inventor redirected the temporary file"
    );
    Ok(doc)
}
pub(in crate::modeling) fn run<T>(
    a: &Obj,
    file: &Path,
    f: impl FnOnce(&Ctx<'_>) -> Result<T>,
) -> Result<T> {
    run_open(a, file, false, f)
}

// ImportedComponents.Add can write to the active part even if the collection
// came from another file. Use only with a fresh, private empty template.
pub(in crate::modeling) fn run_active_import<T>(
    a: &Obj,
    file: &Path,
    f: impl FnOnce(&Ctx<'_>) -> Result<T>,
) -> Result<T> {
    run_open(a, file, true, f)
}

// Preserve both diagnostics if an operation and its cleanup fail together.
// Always run COM cleanup before propagating an unwind.
pub(in crate::modeling) fn with_cleanup<T>(
    work: impl FnOnce() -> Result<T>,
    cleanup: impl FnOnce() -> Result<()>,
) -> Result<T> {
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(work));
    let restored = cleanup();
    match result {
        Err(panic) => std::panic::resume_unwind(panic),
        Ok(Err(err)) => match restored {
            Ok(()) => Err(err),
            Err(recovery) => Err(err.context(format!("Cleanup failed: {recovery:#}"))),
        },
        Ok(Ok(value)) => restored.map(|_| value),
    }
}

fn run_open<T>(
    a: &Obj,
    file: &Path,
    visible: bool,
    f: impl FnOnce(&Ctx<'_>) -> Result<T>,
) -> Result<T> {
    // Direct Close can erase the user's Undo and Redo stacks. Keep
    // the open and all in-memory edits inside a disposable transaction.
    // Save Copy As persists independently of the open transaction. Reopen
    // from disk to verify the saved model after aborting this scope.
    let wrapper = a.obj("TransactionManager")?.make(
        "StartTransactionForDocumentOpen",
        vec!["MCP component copy".into()],
    )?;
    with_cleanup(
        || {
            let doc = opened(a, file, visible)?;
            wrapper.call("IdentifyForDocumentOpen", vec![doc.as_arg()])?;
            if visible {
                ensure!(
                    active(a)?.same(&doc)?,
                    "Private import target did not become active"
                );
            }
            let component = doc.obj("ComponentDefinition")?;
            f(&Ctx {
                a,
                c: &component,
                d: &doc,
            })
        },
        || {
            wrapper
                .call("Abort", vec![])
                .with_context(|| format!("Close isolated copy {}", file.display()))?;
            Ok(())
        },
    )
}
pub(in crate::modeling) fn save_copy(d: &Obj, input: &Path, file: &Path) -> Result<()> {
    ensure!(
        d.text("FullFileName")?.eq_ignore_ascii_case(text(input)?)
            && d.flag("IsModifiable")?
            && !d.flag("RequiresUpdate")?
            && input.parent() == file.parent()
            && !file.try_exists()?,
        "Expected a private document and a fresh sibling output"
    );
    // Save2 clears the undo stack even in an isolated document-open
    // transaction. Save Copy As leaves the original open and unsaved.
    d.call("SaveAs", vec![text(file)?.into(), true.into()])?;
    ensure!(
        d.text("FullFileName")?.eq_ignore_ascii_case(text(input)?) && file.is_file(),
        "Save Copy As failed"
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::with_cleanup;
    #[test]
    fn restores_even_while_unwinding() {
        let mut calls = 0;
        let panic = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _ = with_cleanup::<()>(
                || panic!("failure"),
                || {
                    calls += 1;
                    Ok(())
                },
            );
        }));
        assert!(panic.is_err());
        assert_eq!(calls, 1);
    }
    #[test]
    fn reports_failure_and_cleanup_errors() {
        let r = with_cleanup::<()>(|| anyhow::bail!("import"), || anyhow::bail!("abort"));
        let message = format!("{:#}", r.unwrap_err());
        assert!(message.contains("import") && message.contains("abort"));
        assert!(with_cleanup(|| Ok(()), || anyhow::bail!("abort")).is_err());
    }
}
