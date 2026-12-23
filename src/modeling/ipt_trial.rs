//! Inventor may leave a pristine document dirty after aborting Unfold or
//! Redefine. Run previews on a private native copy and verify the source.
use super::*;
use std::path::Path;

pub(super) fn edit(
    x: &Ctx<'_>,
    label: &str,
    commit: bool,
    apply: impl Fn(&Ctx<'_>) -> Result<Value>,
) -> Result<Value> {
    let tm = x.a.obj("TransactionManager")?;
    let doc = id(x.d)?;
    ensure!(
        id(&active(x.a)?)? == doc
            && x.d.flag("IsModifiable")?
            && !x.d.flag("RequiresUpdate")?
            && tm.pending_transaction()?.is_none(),
        "Use an idle, editable, up-to-date part"
    );
    let state = || -> Result<_> {
        Ok((
            x.c.text("ModelGeometryVersion")?,
            x.d.flag("Dirty")?,
            x.d.text("FullFileName")?,
            x.c.obj("SurfaceBodies")?.int("Count")?,
            x.c.obj("Features")?.int("Count")?,
            x.c.obj("Sketches")?.int("Count")?,
        ))
    };
    let before = state()?;
    ensure!(
        x.d.obj("ReferencedDocuments")?.int("Count")? == 0,
        "Use an independent IPT without external references"
    );
    let temp = tempfile::Builder::new().prefix("inventor-ipt-").tempdir()?;
    let path = temp.path().join("Preview.ipt");
    let name = path.to_str().context("Invalid temporary path")?;
    x.d.call("SaveAs", vec![name.into(), true.into()])
        .context("Cannot save private trial copy")?;
    ensure!(
        state()? == before && id(&active(x.a)?)? == doc,
        "Part changed while saving preview copy"
    );
    let copy = typed(
        x.a.obj("Documents")?
            .make("Open", vec![name.into(), true.into()])?,
    )?;
    ensure!(
        Path::new(&copy.text("FullFileName")?).canonicalize()? == path.canonicalize()?
            && kind(&copy)? == PART,
        "Unexpected trial document"
    );
    let result = (|| -> Result<Value> {
        let c = copy.obj("ComponentDefinition")?;
        let trial = Ctx {
            a: x.a,
            d: &copy,
            c: &c,
        };
        transaction(x.a, &copy, label, || apply(&trial))
    })();
    copy.call("Close", vec![true.into()])
        .with_context(|| format!("Close the private trial file {name} before continuing"))?;
    if id(&active(x.a)?)? != doc {
        x.d.call("Activate", vec![])?;
    }
    ensure!(
        tm.pending_transaction()?.is_none()
            && id(&active(x.a)?)? == doc
            && !x.d.flag("RequiresUpdate")?
            && state()? == before,
        "Source part changed during private trial"
    );
    let preview = result?;
    if commit {
        transaction(x.a, x.d, label, || apply(x))
    } else {
        Ok(
            json!({"committed":false,"isolated_copy":true,"source_unchanged":true,"result":preview["result"]}),
        )
    }
}
