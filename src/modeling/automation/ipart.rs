//! iPart member creation is a file operation outside a modeling transaction.
//! Never give a client-supplied output path or row snapshot directly to COM.
use super::*;
mod batch;
mod multi;
mod routes;
pub use multi::*;
pub use routes::*;
mod switch;
use crate::com::Dispatch;
pub use batch::*;
use serde::Serialize;
use std::{
    collections::BTreeMap,
    io::ErrorKind,
    os::windows::fs::{MetadataExt, OpenOptionsExt},
    path::{Component, PathBuf},
};
pub use switch::*;

request!(IPartInspect{source:Source,offset:Option<u32>,row:Option<i32>});
#[derive(Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Cell {
    heading: String,
    value: String,
    custom: bool,
    valid: bool,
    min: Option<String>,
    max: Option<String>,
    increment: Option<String>,
}
#[derive(Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct FactorySnapshot {
    factory_file: String,
    sha256: String,
    index: i32,
    member: String,
    part_name: String,
    custom_factory: bool,
    cache_dir: Option<String>,
    cells: Vec<Cell>,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CustomValue {
    /// 1-based column in the original factory table.
    column: i32,
    value: String,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct IPartReview {
    /// Use the exact snapshot from ipart_inspect with row.
    snapshot: FactorySnapshot,
    request_id: String,
    /// Required only for a custom factory. Base name without extension.
    name: Option<String>,
    /// Omit to use native defaults. Overrides are reordered to match the factory.
    overrides: Option<Vec<CustomValue>>,
}
request!(IPartCreate {
    document_id: String,
    review: IPartReview,
    fingerprint: String
});
fn definition(c: &Obj) -> Result<Obj> {
    c.interface(if c.int("Type")? == 150995200 {
        Dispatch::SheetDefinition
    } else {
        Dispatch::PartDefinition
    })
}
fn snapshot_of(d: &Obj, f: &Obj, n: i32) -> Result<FactorySnapshot> {
    index(n)?;
    let factory_file = local(&d.text("FullFileName")?, &["ipt"])?;
    let row = f.obj("TableRows")?.item(n)?;
    ensure!(row.int("Index")? == n, "Factory row changed");
    let columns = f.obj("TableColumns")?;
    let count = row.int("Count")?;
    ensure!(
        (1..=1024).contains(&count) && count == columns.int("Count")?,
        "Expected 1-1024 matching factory columns"
    );
    let custom_factory = f.flag("CustomFactory")?;
    let mut cells = vec![];
    for i in 1..=count {
        let cell = row.item(i)?;
        let col = columns.item(i)?;
        let custom = custom_factory && (cell.flag("CustomCell")? || col.flag("CustomColumn")?);
        let hint = |k: &str| {
            if custom {
                cell.text(k)
                    .ok()
                    .filter(|s| !s.is_empty())
                    .or_else(|| col.text(k).ok().filter(|s| !s.is_empty()))
            } else {
                None
            }
        };
        cells.push(Cell {
            heading: col.text("Heading")?,
            value: cell.text("Value")?,
            valid: cell.flag("IsValid")?,
            custom,
            min: hint("CustomRangeMinimum"),
            max: hint("CustomRangeMaximum"),
            increment: hint("CustomIncrement"),
        });
    }
    Ok(FactorySnapshot {
        sha256: inputs::digest(&factory_file)?,
        factory_file,
        index: n,
        member: row.text("MemberName")?,
        part_name: row.text("PartName")?,
        custom_factory,
        cells,
        cache_dir: if custom_factory {
            None
        } else {
            Some(f.text("MemberCacheDir")?)
        },
    })
}
pub fn ipart_inspect(p: IPartInspect) -> Result<Value> {
    p.source.read(|_,d,c|{
        let c=definition(c)?;
        if c.flag("IsiPartFactory")?{
            let f=c.obj("iPartFactory")?;
            let mut out=inspect::page(&f.obj("TableRows")?,p.offset,|r|Ok(json!({"member":r.text("MemberName")?,"part":r.text("PartName")?})))?;
            out["kind"]=json!("factory");
            out["default"]=json!(f.obj("DefaultRow")?.text("MemberName")?);
            out["custom_factory"]=json!(f.flag("CustomFactory")?);
            if let Some(n)=p.row{
                if p.source.document_id.is_some(){clean(d)?;}
                out["snapshot"]=json!(snapshot_of(d,&f,n)?);
            }
            Ok(out)
        }else{
            ensure!(p.row.is_none(),"Expected an iPart factory");
            if c.flag("IsiPartMember")?{
                let m=c.obj("iPartMember")?;
                Ok(json!({"kind":"member","health":m.int("HealthStatus")?,"linked":m.flag("LinkedToFile")?,
                    "custom":m.flag("CustomMember")?,"member":m.obj("Row").and_then(|r|r.text("MemberName")).ok(),
                    "factory":m.obj("ReferencedDocumentDescriptor").and_then(|r|r.text("FullDocumentName")).ok()}))
            }else{Ok(json!({"kind":"ordinary_part"}))}
        }
    })
}
fn clean(d: &Obj) -> Result<()> {
    ensure!(
        !d.flag("Dirty")? && !d.flag("RequiresUpdate")?,
        "Save and update the factory before generating members"
    );
    Ok(())
}
fn drive(path: &Path) -> Result<()> {
    let s = path.to_str().context("Invalid local path")?;
    ensure!(
        path.is_absolute()
            && s.as_bytes().get(1) == Some(&b':')
            && !s[2..].contains(':')
            && !s.contains('\0')
            && !path
                .components()
                .any(|part| matches!(part, Component::ParentDir)),
        "Expected an absolute local drive path without parent traversal"
    );
    Ok(())
}
fn member_name(part: &str) -> Result<String> {
    let end = part.len().saturating_sub(4);
    let stem = if part
        .get(end..)
        .is_some_and(|e| e.eq_ignore_ascii_case(".ipt"))
    {
        &part[..end]
    } else {
        part
    };
    ensure!(
        !stem.is_empty()
            && stem.trim() == stem
            && !stem.ends_with('.')
            && stem.encode_utf16().count() <= 240
            && !stem
                .chars()
                .any(|c| c.is_control() || "<>:\"/\\|?*".contains(c)),
        "Unsafe member filename"
    );
    let device = stem
        .split('.')
        .next()
        .unwrap_or_default()
        .trim_end()
        .to_ascii_uppercase();
    ensure!(
        !matches!(
            device.as_str(),
            "" | "CON" | "NUL" | "PRN" | "AUX" | "CONIN$" | "CONOUT$"
        ) && !["COM", "LPT"]
            .iter()
            .any(|p| device
                .strip_prefix(p)
                .is_some_and(|n| n.chars().count() == 1 && n.chars().all(char::is_numeric))),
        "Reserved device name"
    );
    Ok(format!("{stem}.ipt"))
}
fn absent(path: &Path) -> Result<bool> {
    match fs::symlink_metadata(path) {
        Ok(_) => Ok(false),
        Err(e) if e.kind() == ErrorKind::NotFound => Ok(true),
        Err(e) => Err(e.into()),
    }
}
fn safe_parent(path: &Path) -> Result<()> {
    drive(path)?;
    for ancestor in path.ancestors().skip(1) {
        match fs::symlink_metadata(ancestor) {
            Ok(m) => ensure!(
                m.is_dir() && m.file_attributes() & 0x400 == 0,
                "Refusing redirected or non-directory parent {}",
                ancestor.display()
            ),
            Err(e) if e.kind() == ErrorKind::NotFound => (),
            Err(e) => return Err(e.into()),
        }
    }
    Ok(())
}
impl IPartReview {
    fn output(&self, root: &Path) -> Result<PathBuf> {
        let job = job_path(root, &self.request_id)?;
        let s = &self.snapshot;
        let target = if s.custom_factory {
            ensure!(
                s.cache_dir.is_none(),
                "Custom factory cannot supply a cache directory"
            );
            let name = self
                .name
                .as_deref()
                .context("Custom member needs a base name")?;
            ensure!(
                !name.to_ascii_lowercase().ends_with(".ipt"),
                "Omit the .ipt extension"
            );
            job.join(member_name(name)?)
        } else {
            ensure!(
                self.name.is_none(),
                "Standard member filename is set by Inventor"
            );
            s.cache_file()?
        };
        safe_parent(&target)?;
        Ok(target)
    }
    fn values(&self) -> Result<Vec<String>> {
        self.snapshot
            .values(self.overrides.as_deref().unwrap_or_default())
    }
}
impl FactorySnapshot {
    fn cache_file(&self) -> Result<PathBuf> {
        let s = self;
        let dir = Path::new(
            s.cache_dir
                .as_deref()
                .context("Missing factory cache directory")?,
        );
        drive(dir)?;
        let raw = Path::new(&s.part_name);
        let part = if raw.is_absolute() {
            ensure!(
                raw.parent() == Some(dir),
                "Factory member outside the cache"
            );
            raw.file_name()
                .and_then(|n| n.to_str())
                .context("Missing member filename")?
        } else {
            &s.part_name
        };
        Ok(dir.join(member_name(part)?))
    }
    fn values(&self, overrides: &[CustomValue]) -> Result<Vec<String>> {
        let s = self;
        index(s.index)?;
        label(&s.member)?;
        drive(Path::new(&s.factory_file))?;
        ensure!(
            s.factory_file.to_ascii_lowercase().ends_with(".ipt")
                && s.sha256.len() == 64
                && s.sha256.bytes().all(|b| b.is_ascii_hexdigit()),
            "Invalid factory file or digest"
        );
        ensure!((1..=1024).contains(&s.cells.len()), "Expected 1-1024 cells");
        let mut values = BTreeMap::new();
        for (i, c) in s.cells.iter().enumerate() {
            ensure!(c.valid, "Invalid factory cell at column {}", i + 1);
            if c.custom {
                ensure!(s.custom_factory, "Unexpected custom cell");
                values.insert((i + 1) as i32, c.value.clone());
            }
        }
        if overrides.is_empty() {
            return Ok(vec![]);
        }
        let mut used = HashSet::new();
        for item in overrides {
            ensure!(used.insert(item.column), "Duplicate column {}", item.column);
            let dst = values
                .get_mut(&item.column)
                .with_context(|| format!("Column {} is not custom", item.column))?;
            label(&item.value)?;
            ensure!(
                !item.value.starts_with('='),
                "Use a value, not an Excel formula"
            );
            dst.clone_from(&item.value);
        }
        Ok(values.into_values().collect())
    }
}

fn fingerprint(req: &IPartReview, path: &Path) -> Result<String> {
    Ok(hash(&serde_json::to_vec(&("ipart-v1", req, path))?))
}
fn root() -> Result<PathBuf> {
    Ok(output_root()?.join("ipart"))
}
pub fn ipart_plan(p: &IPartReview) -> Result<Value> {
    let root = root()?;
    let values = p.values()?;
    let target = p.output(&root)?;
    let job = job_path(&root, &p.request_id)?;
    let fresh = absent(&job)?;
    let vacant = absent(&target)?;
    Ok(
        json!({"fingerprint":fingerprint(p,&target)?,"member":p.snapshot.member,
        "path":target,"file_exists":!vacant,"request_used":!fresh,
        "available":fresh&&vacant,"custom_factory":p.snapshot.custom_factory,
        "ordered_custom_values":values,"native_defaults":values.is_empty(),
        "scope":"Preview only. Creation rechecks the active saved factory, row, path and file conflicts. Inventor evaluates custom expressions and limits."}),
    )
}
fn reserve(target: &Path) -> Result<fs::File> {
    use windows::Win32::Storage::FileSystem::FILE_FLAG_DELETE_ON_CLOSE;
    safe_parent(target)?;
    let dir = target.parent().context("Missing destination folder")?;
    fs::create_dir_all(dir)?;
    safe_parent(target)?;
    // A create-new lock adjacent to the member also excludes MCP instances
    // with a different output root. Never open or remove an existing lock.
    let lock = target.with_extension("ipt.mcp-lock");
    let handle = fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .share_mode(0)
        .custom_flags(FILE_FLAG_DELETE_ON_CLOSE.0)
        .open(lock)
        .context("Cannot exclusively reserve iPart destination")?;
    ensure!(
        absent(target)?,
        "Member already exists. Refusing to update it"
    );
    Ok(handle)
}
fn checked_factory(a: &Obj, document: &str, expected: &FactorySnapshot) -> Result<(Obj, Obj)> {
    let d = target(a, document, &[PART])?;
    clean(&d)?;
    let c = definition(&d.obj("ComponentDefinition")?)?;
    ensure!(c.flag("IsiPartFactory")?, "Expected a factory");
    let f = c.obj("iPartFactory")?;
    let snapshot = snapshot_of(&d, &f, expected.index)?;
    ensure!(
        &snapshot == expected,
        "Factory data changed. Inspect the selected row again"
    );
    Ok((d, f))
}
fn create(a: &Obj, p: &IPartCreate, path: &Path, values: &[String]) -> Result<Value> {
    let snapshot = &p.review.snapshot;
    let (d, f) = checked_factory(a, &p.document_id, snapshot)?;
    let prev = f.obj("DefaultRow")?.text("MemberName")?;
    let _claim = reserve(path)?;
    let path_str = path.to_str().context("Invalid member path")?;
    let n = snapshot.index;
    clean(&target(a, &p.document_id, &[PART])?)?;
    let result = (|| -> Result<Value> {
        let member = if snapshot.custom_factory {
            let mut args = vec![path_str.into(), n.into()];
            if !values.is_empty() {
                args.push(Obj::string_array(values)?);
            }
            f.make("CreateCustomMember", args)?
        } else {
            f.make("CreateMember", vec![n.into()])?
        };
        let doc = typed(member.obj("Parent")?.obj("Document")?)?;
        let actual = doc.text("FullFileName")?;
        ensure!(
            kind(&doc)? == PART && fs::canonicalize(&actual)? == fs::canonicalize(path)?,
            "Unexpected member path {actual}"
        );
        let row = member.obj("Row")?;
        ensure!(
            member.flag("CustomMember")? == snapshot.custom_factory
                && row.int("Index")? == n
                && row.text("MemberName")? == snapshot.member,
            "Created member does not match the reviewed row"
        );
        let health = member.int("HealthStatus")?;
        ensure!(
            health == 11778 && member.flag("LinkedToFile")?,
            "Unhealthy or unlinked member, status {health}"
        );
        let meta = fs::symlink_metadata(path)?;
        ensure!(
            meta.is_file() && meta.file_attributes() & 0x400 == 0 && meta.len() > 0,
            "Expected a regular IPT"
        );
        let current = f.obj("DefaultRow")?.text("MemberName")?;
        Ok(
            json!({"path":path,"sha256":inputs::digest(path_str)?,"factory_file":snapshot.factory_file,
            "custom":snapshot.custom_factory,"row":n,"member":snapshot.member,"health":health,"linked":true,
            "document":summary(&doc)?,"factory_dirty":d.flag("Dirty")?,"previous_default":prev,"current_default":current,
            "custom_input":values,"active":active(a).and_then(|doc|summary(&doc)).ok()}),
        )
    })();
    result.with_context(||format!("Member generation may have written {}. Check the factory and destination before retrying",path.display()))
}
pub fn ipart_create(a: &Obj, p: IPartCreate) -> Result<Value> {
    let root = root()?;
    let values = p.review.values()?;
    let path = p.review.output(&root)?;
    let token = fingerprint(&p.review, &path)?;
    ensure!(
        token == p.fingerprint,
        "Review fingerprint mismatch. Run ipart_plan again"
    );
    safe_parent(&job_path(&root, &p.review.request_id)?)?;
    fs::create_dir_all(&root)?;
    let response = receipt(&root, &p.review.request_id, &token, |_| {
        create(a, &p, &path, &values)
    })?;
    if response["cached"] == true {
        ensure!(
            response["output"]["path"] == json!(path)
                && response["output"]["sha256"]
                    == inputs::digest(path.to_str().context("Invalid IPT path")?)?,
            "Previously generated member has changed. Inspect it before proceeding"
        );
    }
    Ok(response)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn no_clobber() -> Result<()> {
        let temp = tempfile::tempdir()?;
        let dest = temp.path().join("Members").join("快取.ipt");
        let lock = reserve(&dest)?;
        assert!(reserve(&dest).is_err());
        drop(lock);
        let lock = reserve(&dest)?;
        fs::write(&dest, b"keep")?;
        drop(lock);
        assert!(reserve(&dest).is_err());
        assert_eq!(fs::read(&dest)?, b"keep");
        assert_eq!(fs::read_dir(dest.parent().unwrap())?.count(), 1);
        Ok(())
    }
    #[test]
    fn names_and_extensions() -> Result<()> {
        for (raw, file) in [
            ("M3.5", "M3.5.ipt"),
            ("M6.IPT", "M6.ipt"),
            ("大規格 1", "大規格 1.ipt"),
        ] {
            assert_eq!(member_name(raw)?, file);
        }
        for raw in [
            "COM¹",
            "LPT7.txt",
            "NUL .ipt",
            "..",
            "T?",
            "a/b",
            "a\\b",
            "c:d",
            "aux.txt.ipt",
            ".ipt",
        ] {
            assert!(member_name(raw).is_err(), "{raw}");
        }
        Ok(())
    }
    #[test]
    #[ignore = "Needs an empty licensed editor. Generates and leaves an iPart factory and member for inspection."]
    fn live_ipart() -> Result<()> {
        use crate::model::Plate;
        let _sta = crate::com::Apartment::enter()?;
        let a = connect()?;
        ensure!(status()?["visible_documents"] == 0, "Use an empty editor");
        let temp = tempfile::Builder::new()
            .prefix("ipart-test-")
            .tempdir_in(output_dir()?)?
            .keep();
        let path = temp.join("McpFactory.ipt");
        let plate = crate::part::plate(
            &a,
            Plate {
                length_mm: 50.,
                width_mm: 20.,
                thickness_mm: 3.,
                hole_diameter_mm: None,
                edge_mm: None,
                corner_radius_mm: None,
            },
            false,
        )?;
        let d = target(
            &a,
            plate["document"]["document_id"].as_str().context("No ID")?,
            &[PART],
        )?;
        d.call("SaveAs", vec![path.to_str().unwrap().into(), false.into()])?;
        let c = definition(&d.obj("ComponentDefinition")?)?;
        let f = c.make("CreateFactory", vec![])?;
        let first = f.obj("TableRows")?.item(1)?;
        let other = first.make("Copy", vec!["McpSizeB".into()])?;
        if other.text("PartName")? == first.text("PartName")? && other.flag("PartNameModifiable")? {
            other.set("PartName", "McpSizeB.ipt")?;
        }
        let second_index = other.int("Index")?;
        ensure!(second_index > 1, "Expected a second factory row");
        ensure!(
            bool::try_from(&d.call("Update2", vec![false.into()])?)?,
            "Factory update failed"
        );
        d.call("Save", vec![])?;
        clean(&d)?;
        let snapshot = snapshot_of(&d, &f, 1)?;
        ensure!(!snapshot.custom_factory, "Expected a standard factory");
        let review = IPartReview {
            snapshot,
            request_id: format!("live-{}", hash(path.to_string_lossy().as_bytes())),
            name: None,
            overrides: None,
        };
        let plan = ipart_plan(&review)?;
        ensure!(plan["available"] == true, "Unexpected existing member");
        let out = PathBuf::from(plan["path"].as_str().context("No output")?);
        ensure!(
            out.starts_with(&temp),
            "Test cache outside dedicated directory"
        );
        let input =
            json!({"document_id":id(&d)?,"review":review,"fingerprint":plan["fingerprint"]});
        let mut stale = input.clone();
        stale["review"]["snapshot"]["member"] = json!("Wrong");
        assert!(ipart_create(&a, serde_json::from_value(stale)?).is_err());
        assert!(!out.exists());
        let second = IPartReview {
            snapshot: snapshot_of(&d, &f, second_index)?,
            request_id: format!("{}-second", review.request_id),
            name: None,
            overrides: None,
        };
        let out_second = second.output(&root()?)?;
        ensure!(
            out_second.starts_with(&temp),
            "Test cache outside dedicated directory"
        );
        let reviews = vec![review, second];
        let batch = ipart_batch_plan(&reviews)?;
        assert_eq!(batch["ready"], 2);
        let mut req = json!({"document_id":id(&d)?,"reviews":reviews,"fingerprint":"old"});
        assert!(ipart_batch_create(&a, serde_json::from_value(req.clone())?).is_err());
        assert!(!out.exists());
        req["fingerprint"] = batch["fingerprint"].clone();
        let made = ipart_batch_create(&a, serde_json::from_value(req)?)?;
        assert_eq!(made["created"], 2);
        assert!(out_second.is_file());
        assert_eq!(ipart_batch_plan(&reviews)?["verified"], 2);
        let v = ipart_create(&a, serde_json::from_value(input.clone())?)?;
        assert_eq!(v["cached"], true);
        assert_eq!(v["output"]["health"], 11778);
        assert_eq!(v["output"]["linked"], true);
        assert!(out.is_file());
        let again = ipart_create(&a, serde_json::from_value(input)?)?;
        assert_eq!(again["cached"], true);
        assert_eq!(again["output"], v["output"]);
        switch::live_switch(&a, &out, &out_second, second_index)?;
        println!("iPart acceptance files {}", temp.display());
        Ok(())
    }
}
