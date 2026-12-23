//! Checked JSON metadata on native Inventor objects. One named set per record.
use super::*;
use base64::{Engine, engine::general_purpose::STANDARD};
const CAP: usize = 65536;
fn attr(set: &Obj, key: &str, v: &str) -> Result<()> {
    set.call("Add", vec![key.into(), 14595.into(), v.into()])?;
    Ok(())
}

pub(super) fn contains(f: &Obj, name: &str) -> Result<bool> {
    Ok(bool::try_from(
        &f.obj("AttributeSets")?
            .property_at("NameIsUsed", vec![name.into()])?,
    )?)
}
pub(super) fn write(f: &Obj, name: &str, data: &[u8]) -> Result<()> {
    ensure!(data.len() <= CAP, "MCP record too large");
    let set = f
        .obj("AttributeSets")?
        .make("Add", vec![name.into(), false.into()])?;
    attr(&set, "Digest", &references::hash(data))?;
    for (i, chunk) in data.chunks(150).enumerate() {
        attr(&set, &format!("Data{i}"), &STANDARD.encode(chunk))?;
    }

    Ok(())
}
pub(super) fn read(f: &Obj, name: &str) -> Result<Vec<u8>> {
    let set = f
        .obj("AttributeSets")?
        .item(name)
        .context("Missing MCP record")?;
    let n = set.int("Count")? - 1;
    ensure!(
        n > 0 && n as usize <= CAP.div_ceil(150),
        "Invalid MCP record"
    );
    let mut bytes = vec![];
    for i in 0..n {
        let value = set.item(format!("Data{i}").as_str())?.text("Value")?;
        ensure!(value.len() <= 200, "Invalid chunk size");
        bytes.extend(STANDARD.decode(value)?);
    }
    ensure!(
        bytes.len() <= CAP && references::hash(&bytes) == set.item("Digest")?.text("Value")?,
        "Invalid MCP record checksum"
    );

    Ok(bytes)
}
