//! Additional native part features. All edits run inside Job's transaction.
use super::*;
use check::{Symbols, index, indices, label};

mod bend;
mod composite;
mod finish;
mod mold;
pub use bend::*;
pub use composite::*;
pub use finish::*;
pub use mold::*;

fn verify_redefinition(x: &Ctx<'_>, f: &Obj) -> Result<()> {
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && f.int("HealthStatus")? == 11778
            && !x.d.flag("RequiresUpdate")?,
        "Revised feature did not regenerate"
    );
    Ok(())
}

fn checked_body(x: &Ctx<'_>, id: i32, solid: bool) -> Result<Obj> {
    let b = x.body(id)?;
    ensure!(
        b.flag("IsSolid")? == solid,
        "Body {id} must be {}",
        if solid { "a solid" } else { "an open surface" }
    );
    Ok(b)
}

fn finish(f: Obj, name: &str, details: Value) -> Result<Value> {
    let mut v = advanced::finish_feature(f, name)?;
    v["definition"] = details;
    Ok(v)
}
