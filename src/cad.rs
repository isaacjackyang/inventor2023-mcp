use crate::{com::Obj, model::*};
use anyhow::{Context, Result, bail, ensure};
use serde_json::{Value, json};
use std::{
    hash::{DefaultHasher, Hash, Hasher},
    path::{Path, PathBuf},
};

pub const PART: i32 = 12290;
pub const ASSEMBLY: i32 = 12291;
pub const DRAWING: i32 = 12292;
pub const SHEET: &str = "{9C464203-9BAE-11D3-8BAD-0060B0CE6BB4}";
pub const DESIGN: &str = "{32853F0F-3444-11D1-9E93-0060B03C1CA6}";

impl Obj {
    /// `TransactionManager.CurrentTransaction`, ignoring the ambient
    /// "Unidentified transaction" that some Inventor 2023 sessions keep open
    /// while idle. That one has no document (reading it fails with E_FAIL)
    /// and no parent; every transaction started by a command or by
    /// `StartTransaction` belongs to a document.
    pub fn pending_transaction(&self) -> Result<Option<Obj>> {
        let Some(t) = self.optional("CurrentTransaction")? else {
            return Ok(None);
        };
        let none = |name: &str| !matches!(t.optional(name), Ok(Some(_)));
        let ambient = none("Document") && none("ParentTransaction");
        Ok((!ambient).then_some(t))
    }
}

pub fn status() -> Result<Value> {
    let Some(app) = Obj::active()? else {
        return Ok(
            json!({"connected":false,"message":"Open Inventor 2023, finish licensing and wait until ready. Use the same Windows session and privilege level."}),
        );
    };
    Ok(
        json!({"connected":true,"ready":app.flag("Ready")?,"version":app.obj("SoftwareVersion")?.text("DisplayName")?,
        "visible_documents":app.obj("Documents")?.obj("VisibleDocuments")?.int("Count")?}),
    )
}
pub fn connect() -> Result<Obj> {
    let a =
        Obj::active()?.context("Inventor 2023 is offline. Open it and finish licensing first.")?;
    ensure!(a.flag("Ready")?, "Inventor is starting. Retry later.");
    Ok(a)
}
pub fn kind(d: &Obj) -> Result<i32> {
    d.int("DocumentType")
}
pub fn id(d: &Obj) -> Result<String> {
    let mut h = DefaultHasher::new();
    let internal = d.text("InternalName")?;
    ensure!(
        !internal.is_empty(),
        "Inventor returned an empty document identifier"
    );
    let path = d.text("FullFileName")?;
    // Inventor changes a new drawing's caption to the first base model
    // name. Its InternalName stays unique across unsaved drawings. SaveAs
    // must still invalidate the handle when the path changes.
    let display = if path.is_empty() && kind(d)? == DRAWING {
        String::new()
    } else {
        d.text("DisplayName")?
    };
    (
        internal,
        path,
        display,
        d.text("ModelStateName").unwrap_or_default(),
    )
        .hash(&mut h);
    Ok(format!("{:016x}", h.finish()))
}
pub fn summary(d: &Obj) -> Result<Value> {
    let ty = match kind(d)? {
        PART if d.text("SubType")?.eq_ignore_ascii_case(SHEET) => "sheet_metal",
        PART => "part",
        ASSEMBLY => "assembly",
        DRAWING => "drawing",
        _ => "other",
    };
    Ok(
        json!({"document_id":id(d)?,"name":d.text("DisplayName")?,"path":d.text("FullFileName")?,"type":ty,
        "dirty":d.flag("Dirty")?,"modifiable":d.flag("IsModifiable")?,"requires_update":d.flag("RequiresUpdate")?}),
    )
}
pub fn active(a: &Obj) -> Result<Obj> {
    typed(
        a.optional("ActiveDocument")?
            .context("No active document")?,
    )
}
pub fn target(a: &Obj, expected: &str, types: &[i32]) -> Result<Obj> {
    let d = active(a)?;
    ensure!(
        id(&d)? == expected,
        "Active document changed. Inspect again."
    );
    ensure!(
        types.contains(&kind(&d)?),
        "Unsupported document type for this tool"
    );
    Ok(d)
}
pub fn list(a: &Obj) -> Result<Value> {
    let docs = a.obj("Documents")?.obj("VisibleDocuments")?;
    let mut out = vec![];
    for i in 1..=docs.int("Count")? {
        out.push(summary(&docs.item(i)?)?);
    }
    Ok(
        json!({"documents":out,"active":a.optional("ActiveDocument")?.as_ref().map(id).transpose()?}),
    )
}
pub fn find(a: &Obj, key: &str) -> Result<Obj> {
    let docs = a.obj("Documents")?.obj("VisibleDocuments")?;
    for i in 1..=docs.int("Count")? {
        let d = docs.item(i)?;
        if id(&d)? == key {
            return typed(d);
        }
    }
    bail!("Document not visible. Run inventor_documents.")
}
pub fn local(path: &str, extensions: &[&str]) -> Result<String> {
    let p = Path::new(path);
    ensure!(
        p.is_absolute() && path.as_bytes().get(1) == Some(&b':') && !path[2..].contains(':'),
        "Use an absolute local drive path"
    );
    let full = std::fs::canonicalize(p)?;
    ensure!(full.is_file(), "File missing");
    let path = full.to_str().context("Non-Unicode path")?;
    let path = path.strip_prefix(r"\\?\").unwrap_or(path);
    ensure!(
        path.as_bytes().get(1) == Some(&b':')
            && full
                .extension()
                .and_then(|s| s.to_str())
                .is_some_and(|s| extensions.iter().any(|e| s.eq_ignore_ascii_case(e))),
        "Expected a local Inventor file"
    );
    Ok(path.to_owned())
}
pub fn open(a: &Obj, p: Open) -> Result<Value> {
    let path = local(&p.path, &["ipt", "iam", "idw", "dwg"])?;
    let d = a
        .obj("Documents")?
        .make("Open", vec![path.as_str().into(), true.into()])?;
    summary(&d)
}
pub fn new_metal_doc(a: &Obj) -> Result<Obj> {
    let path = a.obj("FileManager")?.call(
        "GetTemplateFile",
        vec![PART.into(), 8962.into(), 9729.into(), SHEET.into()],
    )?;
    let d = typed(
        a.obj("Documents")?
            .make("Add", vec![PART.into(), path, true.into()])?,
    )?;
    ensure!(
        d.text("SubType")?.eq_ignore_ascii_case(SHEET),
        "Expected the sheet metal template"
    );
    Ok(d)
}
pub fn new_doc(a: &Obj, ty: i32) -> Result<Obj> {
    let path = a
        .obj("FileManager")?
        .call("GetTemplateFile", vec![ty.into(), 8962.into()])?;
    typed(
        a.obj("Documents")?
            .make("Add", vec![ty.into(), path, true.into()])?,
    )
}

/// Run an edit on a document this call may have just created. If it fails and
/// the new document is still blank (refused before editing, or rolled back),
/// close it unsaved so failed calls do not pile up empty documents. Anything
/// with content stays open for inspection.
pub fn cleanup_new(created: bool, d: &Obj, f: impl FnOnce() -> Result<Value>) -> Result<Value> {
    f().map_err(|e| {
        let blank = || -> Result<bool> {
            let c = d.obj("ComponentDefinition")?;
            Ok(match kind(d)? {
                PART => {
                    c.obj("Sketches")?.int("Count")? == 0
                        && c.obj("Sketches3D")?.int("Count")? == 0
                        && c.obj("Features")?.int("Count")? == 0
                        && c.obj("SurfaceBodies")?.int("Count")? == 0
                }
                ASSEMBLY => c.obj("Occurrences")?.int("Count")? == 0,
                _ => false,
            })
        };
        if created && matches!(blank(), Ok(true)) && d.call("Close", vec![true.into()]).is_ok() {
            e.context("Nothing was built; the new blank document was closed")
        } else {
            e
        }
    })
}
pub fn transaction(
    a: &Obj,
    d: &Obj,
    label: &str,
    f: impl FnOnce() -> Result<Value>,
) -> Result<Value> {
    ensure!(
        d.flag("IsModifiable")? && id(d)? == id(&active(a)?)?,
        "Document not active or locked"
    );
    let tm = a.obj("TransactionManager")?;
    ensure!(
        tm.pending_transaction()?.is_none(),
        "Finish the current Inventor command first"
    );
    let t = tm.make("StartTransaction", vec![d.as_arg(), label.into()])?;
    let result = f().and_then(|v| {
        ensure!(
            bool::try_from(&d.call("Update2", vec![false.into()])?)?,
            "Inventor failed to recompute"
        );
        t.call("End", vec![])?;
        Ok(v)
    });
    match result {
        Ok(v) => Ok(
            json!({"committed":true,"document":summary(d).context("Edit committed but inspection failed. Do not repeat.")?,"result":v}),
        ),
        Err(e) => {
            t.call("Abort", vec![]).with_context(|| {
                format!("Rollback failed after {e:#}. Inspect document immediately.")
            })?;
            Err(e.context("Transaction aborted"))
        }
    }
}
pub fn point(a: &Obj, x: f64, y: f64) -> Result<Obj> {
    ensure!(
        x.is_finite() && y.is_finite() && x.abs().max(y.abs()) <= 1e6,
        "Point out of range"
    );
    a.obj("TransientGeometry")?
        .make("CreatePoint2d", vec![(x / 10.).into(), (y / 10.).into()])
}
pub fn xyz(p: &Obj) -> Result<[f64; 3]> {
    Ok([
        p.number("X")? * 10.,
        p.number("Y")? * 10.,
        p.number("Z")? * 10.,
    ])
}
pub fn inspect(a: &Obj) -> Result<Value> {
    let d = active(a)?;
    let mut v = summary(&d)?;
    if matches!(kind(&d)?, PART | ASSEMBLY) {
        let mut c = d.obj("ComponentDefinition")?;
        if v["type"] == "sheet_metal" {
            c = c.interface(crate::com::Dispatch::SheetDefinition)?;
        }
        let b = c.obj("RangeBox")?;
        v["range_mm"] = json!({"min":xyz(&b.obj("MinPoint")?)?,"max":xyz(&b.obj("MaxPoint")?)?});
        v["parameters"] = json!(c.obj("Parameters")?.int("Count")?);
        if kind(&d)? == PART {
            v["bodies"] = json!(c.obj("SurfaceBodies")?.int("Count")?);
            v["features"] = json!(c.obj("Features")?.int("Count")?);
            if v["type"] == "sheet_metal" {
                v["thickness_mm"] = json!(c.obj("Thickness")?.number("Value")? * 10.);
                v["flat_pattern"] = json!(c.flag("HasFlatPattern")?);
            }
        } else {
            v["occurrences"] = json!(c.obj("Occurrences")?.int("Count")?);
            v["constraints"] = json!(c.obj("Constraints")?.int("Count")?);
        }
    } else if kind(&d)? == DRAWING {
        v["sheets"] = json!(d.obj("Sheets")?.int("Count")?);
        v["active_sheet"] = json!(d.obj("ActiveSheet")?.text("Name")?);
    }
    let props = d.obj("PropertySets")?.item(DESIGN)?;
    for (k, n) in [
        ("part_number", 5),
        ("description", 29),
        ("project", 7),
        ("designer", 41),
        ("stock_number", 55),
    ] {
        v[k] = json!(props.indexed("ItemByPropId", n)?.text("Value")?);
    }
    Ok(v)
}
pub fn property(a: &Obj, p: PropertyEdit) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY, DRAWING])?;
    let n = match p.field {
        Property::PartNumber => 5,
        Property::Description => 29,
        Property::Project => 7,
        Property::Designer => 41,
        Property::StockNumber => 55,
    };
    ensure!(
        p.value.len() <= 2048 && !p.value.contains('\0'),
        "Invalid property"
    );
    let prop = d
        .obj("PropertySets")?
        .item(DESIGN)?
        .indexed("ItemByPropId", n)?;
    transaction(a, &d, "MCP iProperty", || {
        ensure!(prop.text("Value")? == p.expected, "Property changed");
        prop.set("Value", p.value.as_str())?;
        Ok(json!({"value":prop.text("Value")?}))
    })
}
pub fn parameters(a: &Obj, p: Page) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    let params = d.obj("ComponentDefinition")?.obj("Parameters")?;
    let n = params.int("Count")? as u32;
    let start = p.offset.unwrap_or(0).min(n);
    let mut rows = vec![];
    for i in start..(start + 100).min(n) {
        let par = params.item((i + 1) as i32)?;
        rows.push(json!({"name":par.text("Name")?,"expression":par.text("Expression")?,"units":par.text("Units")?,"type":par.int("ParameterType")?}));
    }
    Ok(json!({"total":n,"parameters":rows}))
}
pub fn change(a: &Obj, p: Change) -> Result<Value> {
    positive(p.value_mm)?;
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    let par = d
        .obj("ComponentDefinition")?
        .obj("Parameters")?
        .item(p.name.as_str())?;
    ensure!(
        matches!(par.int("ParameterType")?, 11521 | 11524),
        "Only model/user parameters are editable"
    );
    d.obj("UnitsOfMeasure")?
        .call(
            "ConvertUnits",
            vec![1.0.into(), par.get("Units")?, "mm".into()],
        )
        .context("Not a length parameter")?;
    transaction(a, &d, "MCP length", || {
        ensure!(
            par.text("Expression")? == p.expected_expression,
            "Parameter changed. Refresh before editing."
        );
        par.set("Value", p.value_mm / 10.)?;
        Ok(json!({"name":p.name,"expression":par.text("Expression")?}))
    })
}
pub fn output_root() -> Result<PathBuf> {
    let root = std::env::var_os("INVENTOR_MCP_OUTPUT")
        .map(PathBuf::from)
        .unwrap_or(
            std::env::current_exe()?
                .parent()
                .context("No server directory")?
                .join("exports"),
        );
    ensure!(root.is_absolute(), "Output directory must be absolute");
    Ok(root)
}
pub fn output_dir() -> Result<PathBuf> {
    let root = output_root()?;
    std::fs::create_dir_all(&root)?;
    Ok(root)
}
/// Read only the file on disk. No call to a save or property flush method.
pub fn read_file(p: Open) -> Result<Value> {
    let path = local(&p.path, &["ipt", "iam", "idw", "dwg"])?;
    let app = Obj::apprentice().context("Apprentice 2023 unavailable")?;
    let d = app.make("Open", vec![path.as_str().into()])?;
    let read = (|| -> Result<Value> {
        let mut v = json!({"name":d.text("DisplayName")?,"path":d.text("FullFileName")?,"type":match kind(&d)?{PART=>"part",ASSEMBLY=>"assembly",DRAWING=>"drawing",_=>"other"},
            "needs_migration":d.flag("NeedsMigrating")?,"source":"Apprentice 2023"});
        let props = d.obj("FilePropertySets")?.item(DESIGN)?;
        for (key, n) in [
            ("part_number", 5),
            ("description", 29),
            ("project", 7),
            ("designer", 41),
            ("stock_number", 55),
        ] {
            v[key] = json!(props.indexed("ItemByPropId", n)?.text("Value")?);
        }
        let refs = d.obj("ReferencedDocumentDescriptors")?;
        let count = refs.int("Count")?;
        let mut out = vec![];
        for i in 1..=count.min(200) {
            let r = refs.item(i)?;
            out.push(
                json!({"file":r.text("FullDocumentName")?,"missing":r.flag("ReferenceMissing")?}),
            );
        }
        if kind(&d)? == PART && d.obj("ComponentDefinition")?.int("Type")? == 150995200 {
            v["type"] = json!("sheet_metal");
        }
        v["references"] = json!(out);
        v["reference_count"] = json!(count);
        if kind(&d)? == DRAWING {
            v["sheets"] = json!(
                d.interface(crate::com::Dispatch::ApprenticeDrawing)?
                    .obj("Sheets")?
                    .int("Count")?
            );
        }
        Ok(v)
    })();
    d.call("Close", vec![])?;
    read
}
pub fn typed(d: Obj) -> Result<Obj> {
    use crate::com::Dispatch;
    match kind(&d)? {
        PART => d.interface(Dispatch::Part),
        ASSEMBLY => d.interface(Dispatch::Assembly),
        DRAWING => d.interface(Dispatch::Drawing),
        _ => Ok(d),
    }
}
pub fn formulas(a: &Obj, p: Formulas) -> Result<Value> {
    ensure!((1..=50).contains(&p.edits.len()), "Choose 1-50 edits");
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    let params = d.obj("ComponentDefinition")?.obj("Parameters")?;
    transaction(a, &d, "MCP parameter expressions", || {
        let mut seen = std::collections::HashSet::new();
        let mut edits = vec![];
        for edit in p.edits {
            ensure!(seen.insert(edit.name.to_lowercase()), "Duplicate parameter");
            ensure!(
                !edit.expression.trim().is_empty()
                    && edit.expression.len() <= 512
                    && edit
                        .expression
                        .chars()
                        .all(|ch| ch.is_alphanumeric() || " _+-*/^().,".contains(ch)),
                "Use numeric Inventor expressions only"
            );
            let par = params.item(edit.name.as_str())?;
            ensure!(
                matches!(par.int("ParameterType")?, 11521 | 11524)
                    && par.text("Expression")? == edit.expected_expression,
                "Parameter {} is stale or read only",
                edit.name
            );
            edits.push((par, edit));
        }
        let mut rows = vec![];
        for (par, edit) in edits {
            par.set("Expression", edit.expression.as_str())?;
            rows.push(json!({"name":edit.name,"expression":par.text("Expression")?}));
        }
        Ok(json!({"parameters":rows}))
    })
}

#[cfg(test)]
#[test]
#[ignore = "Requires a licensed, empty Inventor 2023 editor. Saves and reopens one test IPT."]
fn live_roundtrip() -> Result<()> {
    let _sta = crate::com::Apartment::enter()?;
    let app = connect()?;
    ensure!(status()?["visible_documents"] == 0, "Use an empty session");
    let input = Plate {
        length_mm: 30.,
        width_mm: 15.,
        thickness_mm: 5.,
        hole_diameter_mm: None,
        edge_mm: None,
        corner_radius_mm: None,
    };
    let created = crate::part::plate(&app, input, false)?;
    let key = created["document"]["document_id"]
        .as_str()
        .context("Missing ID")?;
    let d = target(&app, key, &[PART])?;
    let volume = |doc: &Obj| -> Result<f64> {
        Ok(doc
            .obj("ComponentDefinition")?
            .obj("SurfaceBodies")?
            .item(1)?
            .volume_cm3()?
            * 1000.)
    };
    let length = || {
        d.obj("ComponentDefinition")?
            .obj("Parameters")?
            .obj("UserParameters")?
            .item("MCP_Length")
    };
    ensure!(
        (volume(&d)? - 2250.).abs() < 0.01,
        "Unexpected original volume"
    );
    let rollback = transaction(&app, &d, "MCP controlled rollback", || {
        length()?.set("Expression", "35 mm")?;
        ensure!(
            bool::try_from(&d.call("Update2", vec![false.into()])?)?,
            "Failed update"
        );
        ensure!(
            (volume(&d)? - 2625.).abs() < 0.01,
            "Parameter did not drive geometry"
        );
        bail!("deliberate test abort")
    });
    ensure!(
        rollback.is_err_and(|e| format!("{e:#}").contains("deliberate test abort")),
        "Failed rollback test"
    );
    ensure!(
        (volume(&d)? - 2250.).abs() < 0.01,
        "Rollback changed volume"
    );
    transaction(&app, &d, "MCP resize test", || {
        length()?.set("Expression", "40 mm")?;
        Ok(json!({}))
    })?;
    ensure!(
        bool::try_from(&d.call("Rebuild2", vec![false.into()])?)?,
        "Rebuild failed"
    );
    ensure!(
        (volume(&d)? - 3000.).abs() < 0.01,
        "Unexpected volume after rebuild"
    );
    let saved = crate::output::export(
        &app,
        Export {
            document_id: key.into(),
            name: "McpRoundTrip".into(),
            format: Format::Ipt,
        },
    )?;
    let path = saved["path"].as_str().context("Missing file")?;
    let close = |doc: &Obj| -> Result<()> {
        ensure!(
            doc.same(&active(&app)?)?
                && !doc.flag("Dirty")?
                && doc.text("FullFileName")?.eq_ignore_ascii_case(path),
            "Test file changed. Leaving open."
        );
        doc.call("Close", vec![false.into()])?;
        Ok(())
    };
    close(&d)?;
    let reopened = open(&app, Open { path: path.into() })?;
    let doc = target(
        &app,
        reopened["document_id"].as_str().context("Missing ID")?,
        &[PART],
    )?;
    ensure!(
        (volume(&doc)? - 3000.).abs() < 0.01,
        "Saved geometry differs"
    );
    close(&doc)?;
    Ok(())
}
