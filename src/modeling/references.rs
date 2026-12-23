//! Opaque, content-addressed references. Only feed locally exported native keys
//! to Inventor. Never interpret a client-supplied byte array as an OLE context.
use super::*;
mod recover;
pub use recover::*;
use serde::Serialize;
use sha2::{Digest, Sha256};
use std::{fs, io::Write, path::PathBuf};

request!(Source {
    /// Exactly one of document_id (live part) and path (saved IPT via Apprentice).
    document_id:Option<String>,path:Option<String>,
    /// Guard a selection made in a previous call.
    geometry_version:Option<String>
});
impl Source {
    pub(super) fn read(&self, f: impl FnOnce(&Obj, &Obj, &Obj) -> Result<Value>) -> Result<Value> {
        let read = |a: &Obj, d: &Obj| -> Result<Value> {
            ensure!(kind(d)? == PART, "Expected a part");
            let c = d.obj("ComponentDefinition")?;
            let version = c.text("ModelGeometryVersion")?;
            if let Some(v) = &self.geometry_version {
                ensure!(v == &version, "Stale geometry. Refresh the selection.");
            }
            let mut result = f(a, d, &c)?;
            ensure!(
                version == c.text("ModelGeometryVersion")?,
                "Model changed while reading geometry"
            );
            result["geometry_version"] = json!(version);
            Ok(result)
        };
        match (&self.document_id, &self.path) {
            (Some(id), None) => {
                let app = connect()?;
                let d = target(&app, id, &[PART])?;
                read(&app, &d)
            }
            (None, Some(file)) => {
                let path = local(file, &["ipt"])?;
                let app = Obj::apprentice()?;
                let doc = app.make("Open", vec![path.as_str().into()])?;
                let result = read(&app, &doc);
                doc.call("Close", vec![])?;
                result
            }
            _ => bail!("Provide document_id or path, not both"),
        }
    }
}
impl Selection {
    pub(super) fn group(self) -> &'static str {
        match self {
            Self::Faces => "Faces",
            Self::Edges => "Edges",
        }
    }
    fn type_id(self) -> i32 {
        match self {
            Self::Faces => 67119408,
            Self::Edges => 67120176,
        }
    }
}
#[derive(Serialize, Deserialize)]
struct Record {
    internal: String,
    path: String,
    state: String,
    group: String,
    key: Vec<u8>,
    context: Vec<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    signature: Option<recover::Signature>,
}
fn directory() -> Result<PathBuf> {
    let base = std::env::var_os("INVENTOR_MCP_REFERENCE_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(std::env::var_os("LOCALAPPDATA").unwrap_or_default())
                .join("Inventor2023Mcp")
                .join("keys")
        });
    ensure!(base.is_absolute(), "Reference directory must be absolute");
    Ok(base)
}
pub(crate) fn hash(data: &[u8]) -> String {
    hex_hash(Sha256::digest(data).into())
}
pub(super) fn hex_hash(bytes: [u8; 32]) -> String {
    use std::fmt::Write;
    let mut s = String::with_capacity(64);
    for byte in bytes {
        write!(&mut s, "{byte:02x}").expect("infallible String");
    }
    s
}
fn save(r: &Record) -> Result<String> {
    let root = directory()?;
    fs::create_dir_all(&root)?;
    let bytes = serde_json::to_vec(r)?;
    ensure!(
        bytes.len() <= 16 * 1024 * 1024,
        "Reference record too large"
    );
    let token = hash(&bytes);
    let path = root.join(&token);
    if !path.exists() {
        let mut f = tempfile::NamedTempFile::new_in(root)?;
        f.write_all(&bytes)?;
        f.flush()?;
        if let Err(e) = f.persist_noclobber(&path) {
            ensure!(
                e.error.kind() == std::io::ErrorKind::AlreadyExists,
                "Cannot persist reference: {e}"
            );
        }
    }
    ensure!(hash(&fs::read(path)?) == token, "Reference store mismatch");
    Ok(token)
}
fn load(token: &str) -> Result<Record> {
    ensure!(
        token.len() == 64 && token.bytes().all(|c| c.is_ascii_hexdigit()),
        "Invalid reference id"
    );
    let path = directory()?.join(token);
    ensure!(
        fs::metadata(&path)?.len() <= 16 * 1024 * 1024,
        "Invalid reference size"
    );
    let data = fs::read(path)?;
    ensure!(hash(&data) == token, "Reference store mismatch");
    Ok(serde_json::from_slice(&data)?)
}
struct NativeContext<'a> {
    manager: &'a Obj,
    id: i32,
}
impl Drop for NativeContext<'_> {
    fn drop(&mut self) {
        let _ = self.manager.call("ReleaseKeyContext", vec![self.id.into()]);
    }
}
request!(Remember{source:Source,body:i32,selection:Selection,indices:Vec<i32>});
request!(Resolve{source:Source,references:Vec<String>});

fn record(
    d: &Obj,
    manager: &Obj,
    obj: &Obj,
    group: Selection,
    signature: Option<recover::Signature>,
) -> Result<Record> {
    let ctx = NativeContext {
        manager,
        id: i32::try_from(&manager.call("CreateKeyContext", vec![])?)?,
    };
    let key = obj.read_key(ctx.id)?;
    Ok(Record {
        internal: d.text("InternalName")?,
        path: d.text("FullFileName")?,
        state: d.text("ModelStateName").unwrap_or_default(),
        group: group.group().into(),
        key,
        context: manager.save_context(ctx.id)?,
        signature,
    })
}
impl Record {
    fn verify(&self, d: &Obj, relocated: bool) -> Result<Selection> {
        ensure!(
            !self.internal.is_empty() && self.internal == d.text("InternalName")?,
            "Reference belongs to another document"
        );
        if !self.path.is_empty() && !relocated {
            ensure!(
                self.path.eq_ignore_ascii_case(&d.text("FullFileName")?),
                "File path changed. Re-select geometry or explicitly review a relocated file."
            );
        }
        if !self.state.is_empty() {
            ensure!(
                d.text("ModelStateName")? == self.state,
                "Different model state"
            );
        }
        match self.group.as_str() {
            "Faces" => Ok(Selection::Faces),
            "Edges" => Ok(Selection::Edges),
            _ => bail!("Bad reference group"),
        }
    }
    fn bind(&self, manager: &Obj, group: Selection) -> Result<Obj> {
        let ctx = NativeContext {
            manager,
            id: manager.load_context(&self.context)?,
        };
        let obj = manager
            .bind_key(&self.key, ctx.id)
            .context("Reference no longer binds. Review candidates.")?;
        ensure!(
            obj.int("Type")? == group.type_id(),
            "Ambiguous or different result. Review candidates."
        );
        Ok(obj)
    }
}
pub(super) fn bound_face(d: &Obj, token: &str) -> Result<Obj> {
    let r = load(token)?;
    let group = r.verify(d, false)?;
    ensure!(group == Selection::Faces, "Requires a face reference");
    r.bind(&d.obj("ReferenceKeyManager")?, group)
}
pub fn remember(p: Remember) -> Result<Value> {
    check::index(p.body)?;
    check::indices(&p.indices)?;
    ensure!(p.indices.len() <= 64, "Choose 1-64 items");
    p.source.read(|_, d, c| {
        let manager = d.obj("ReferenceKeyManager")?;
        let all = c
            .obj("SurfaceBodies")?
            .item(p.body)?
            .obj(p.selection.group())?;
        let mut refs = vec![];
        for &i in &p.indices {
            let obj = all.item(i)?;
            let signature=recover::signature(&obj,p.selection);
            let note=signature.as_ref().err().map(|e|format!("{e:#}"));
            let record=record(d,&manager,&obj,p.selection,signature.ok())?;
            refs.push(json!({"index":i,"reference":save(&record)?,"can_compare":record.signature.is_some(),"comparison_error":note}));
        }
        Ok(json!({"items":refs,"body":p.body,"selection":p.selection.group()}))
    })
}
pub fn resolve(p: Resolve) -> Result<Value> {
    ensure!((1..=64).contains(&p.references.len()), "Resolve 1-64 items");
    p.source.read(|_,d,c|{
        let manager=d.obj("ReferenceKeyManager")?;
        let mut refs=vec![];
        let mut locations=std::collections::HashMap::new();
        for token in &p.references{
            let r=load(token)?;
            let group=r.verify(d,false)?;
            let obj=r.bind(&manager,group)?;
            let key=obj.int("TransientKey")?;
            let map=locations.entry(group.group()).or_insert_with(std::collections::HashMap::new);
            if map.is_empty(){
                let bodies=c.obj("SurfaceBodies")?;
                for b in 1..=bodies.int("Count")?{
                    let list=bodies.item(b)?.obj(group.group())?;
                    for i in 1..=list.int("Count")?{
                        let k=list.item(i)?.int("TransientKey")?;
                        map.entry(k).and_modify(|v|*v=None).or_insert(Some((b,i)));
                    }
                }
            }
            let &(body,index)=map.get(&key).and_then(Option::as_ref).context("No unique index for this reference")?;
            refs.push(json!({"reference":token,"selection":group.group().to_lowercase(),"body":body,"index":index}));
        }
        Ok(json!({"items":refs}))
    })
}
