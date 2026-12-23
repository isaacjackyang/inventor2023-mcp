use crate::{cad::*, com::Obj, model::*};
use anyhow::{Context, Result, bail, ensure};
use rmcp::schemars;
use serde_json::{Value, json};
use std::fs;
use std::path::Path;

fn path_str(p: &Path) -> Result<&str> {
    p.to_str().context("Invalid file path")
}
fn snapshot(a: &Obj, path: &Path) -> Result<()> {
    a.obj("ActiveView")?.call(
        "SaveAsBitmap",
        vec![path_str(path)?.into(), 1280.into(), 960.into()],
    )?;
    Ok(())
}
pub fn capture(a: &Obj, p: Target) -> Result<Vec<u8>> {
    target(a, &p.document_id, &[PART, ASSEMBLY, DRAWING])?;
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("view.png");
    snapshot(a, &path)?;
    let bytes = fs::read(path)?;
    ensure!(
        bytes.starts_with(b"\x89PNG\r\n\x1a\n"),
        "Invalid PNG from Inventor"
    );
    Ok(bytes)
}
pub fn fit(a: &Obj, p: Target) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY, DRAWING])?;
    let camera = a.obj("ActiveView")?.obj("Camera")?;
    if kind(&d)? != DRAWING {
        camera.set("ViewOrientationType", 10759)?;
    }
    camera.call("Fit", vec![])?;
    camera.call("ApplyWithoutTransition", vec![])?;
    summary(&d)
}

fn translate(a: &Obj, d: &Obj, path: &Path, f: &Format) -> Result<()> {
    let key = match f {
        Format::Step => "{90AF7F40-0C01-11D5-8E83-0010B541CD80}",
        Format::Stl => "{533E9A98-FC3B-11D4-8E7E-0010B541CD80}",
        Format::Pdf => "{0AC6FD96-2F4D-42CE-8BE0-8AEA580399E4}",
        Format::Dxf => "{C24E3AC4-122E-11D5-8E91-0010B541CD80}",
        Format::Dwg => "{C24E3AC2-122E-11D5-8E91-0010B541CD80}",
        _ => bail!("No translator"),
    };
    let addin = a
        .obj("ApplicationAddIns")?
        .indexed("ItemById", key)?
        .interface(crate::com::Dispatch::Translator)?;
    if !addin.flag("Activated")? {
        addin.call("Activate", vec![])?;
    }
    let objects = a.obj("TransientObjects")?;
    let context = objects.make("CreateTranslationContext", vec![])?;
    context.set("Type", 13059)?;
    let options = objects.make("CreateNameValueMap", vec![])?;
    if bool::try_from(&addin.property_at(
        "HasSaveCopyAsOptions",
        vec![d.as_arg(), context.as_arg(), options.as_arg()],
    )?)? {
        match f {
            Format::Pdf => options.put_at("Value", "Sheet_Range", 14082)?,
            Format::Step => options.put_at("Value", "ApplicationProtocolType", 3)?,
            Format::Stl => options.put_at("Value", "ExportUnits", 5)?,
            _ => (),
        }
    }
    let medium = objects.make("CreateDataMedium", vec![])?;
    medium.set("FileName", path_str(path)?)?;
    addin.call(
        "SaveCopyAs",
        vec![
            d.as_arg(),
            context.as_arg(),
            options.as_arg(),
            medium.as_arg(),
        ],
    )?;
    Ok(())
}
fn validate(ty: i32, f: &Format) -> Result<()> {
    use Format::*;
    ensure!(
        matches!(
            (ty, f),
            (PART, Ipt | Dxf)
                | (ASSEMBLY, Iam)
                | (DRAWING, Idw | Pdf | Dwg | Dxf)
                | (PART | ASSEMBLY, Step | Stl)
                | (PART | ASSEMBLY | DRAWING, Png)
        ),
        "Format does not match active document"
    );
    Ok(())
}
pub fn export(a: &Obj, p: Export) -> Result<Value> {
    let file = p.filename()?;
    let d = target(a, &p.document_id, &[PART, ASSEMBLY, DRAWING])?;
    let ty = kind(&d)?;
    validate(ty, &p.format)?;
    ensure!(!d.flag("RequiresUpdate")?, "Update document before export");
    // A fresh private directory per export also isolates translator sidecar files.
    let dir = tempfile::Builder::new()
        .prefix("job-")
        .tempdir_in(output_dir()?)?
        .keep();
    let path = dir.join(file);
    ensure!(!path.try_exists()?, "Refusing to overwrite");
    let mut first_save = false;
    match &p.format {
        Format::Ipt | Format::Iam | Format::Idw => {
            if ty == DRAWING {
                ensure!(
                    !d.flag("IsInventorDWG")?,
                    "Use IDW template for native IDW save"
                );
            }
            first_save = d.text("FullFileName")?.is_empty();
            d.call(
                "SaveAs",
                vec![path_str(&path)?.into(), (!first_save).into()],
            )?;
        }
        Format::Png => snapshot(a, &path)?,
        Format::Dxf if ty == PART => {
            ensure!(
                d.text("SubType")?.eq_ignore_ascii_case(SHEET),
                "Part DXF requires sheet metal"
            );
            let c = d
                .obj("ComponentDefinition")?
                .interface(crate::com::Dispatch::SheetDefinition)?;
            ensure!(c.flag("HasFlatPattern")?, "Call inventor_unfold before DXF");
            c.obj("DataIO")?.call(
                "WriteDataToFile",
                vec![
                    "FLAT PATTERN DXF?AcadVersion=2018".into(),
                    path_str(&path)?.into(),
                ],
            )?;
        }
        f => translate(a, &d, &path, f)?,
    }
    let bytes = fs::metadata(&path)
        .with_context(|| format!("Check translator output in {}", dir.display()))?
        .len();
    ensure!(bytes > 0, "Export produced an empty file");
    Ok(json!({"path":path,"bytes":bytes,"first_save":first_save,"document":summary(&d)?}))
}
request!(Batch {document_id:String,name:String,formats:Vec<Format>});
pub fn batch(a: &Obj, p: Batch) -> Result<Value> {
    ensure!(
        !p.formats.is_empty() && p.formats.len() <= 8,
        "Choose 1-8 formats"
    );
    let d = target(a, &p.document_id, &[PART, ASSEMBLY, DRAWING])?;
    let mut unique = std::collections::HashSet::new();
    for f in &p.formats {
        validate(kind(&d)?, f)?;
        ensure!(unique.insert(f.ext()), "Duplicate format");
    }
    let mut done = vec![];
    for f in p.formats {
        ensure!(
            id(&active(a)?)? == id(&d)?,
            "Active document changed. Completed: {done:?}"
        );
        let cmd = Export {
            document_id: id(&d)?,
            name: p.name.clone(),
            format: f,
        };
        done.push(
            export(a, cmd)
                .with_context(|| format!("Batch stopped. Completed outputs: {done:?}"))?,
        );
    }
    Ok(json!({"outputs":done}))
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn formats() {
        assert!(validate(ASSEMBLY, &Format::Iam).is_ok());
        assert!(validate(DRAWING, &Format::Pdf).is_ok());
        assert!(validate(PART, &Format::Step).is_ok());
        assert!(validate(ASSEMBLY, &Format::Idw).is_err());
        assert!(validate(DRAWING, &Format::Stl).is_err());
    }
}
