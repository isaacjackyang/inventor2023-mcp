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
fn opened(a: &Obj, file: &Path) -> Result<Obj> {
    let doc = typed(
        a.obj("Documents")?
            .make("Open", vec![text(file)?.into(), false.into()])?,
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
    // Direct Close can erase the user's Undo and Redo stacks. Keep
    // the open and all in-memory edits inside a disposable transaction.
    // Save Copy As persists independently of the open transaction. Reopen
    // from disk to verify the saved model after aborting this scope.
    let wrapper = a.obj("TransactionManager")?.make(
        "StartTransactionForDocumentOpen",
        vec!["MCP component copy".into()],
    )?;
    let result = (|| {
        let doc = opened(a, file)?;
        wrapper.call("IdentifyForDocumentOpen", vec![doc.as_arg()])?;
        let component = doc.obj("ComponentDefinition")?;
        f(&Ctx {
            a,
            c: &component,
            d: &doc,
        })
    })();
    wrapper
        .call("Abort", vec![])
        .with_context(|| format!("Close isolated copy {}", file.display()))?;
    result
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
