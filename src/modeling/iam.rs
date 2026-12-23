//! Assembly inspection does not enable BOM views or edit referenced files.
use super::*;
pub(super) mod layout;
mod motion;
use crate::{
    assembly::{walk_bom, write_bom},
    com::Facets,
};
use cage::{add, mul};
pub use motion::*;
use select::sub;

request!(AssemblySource{path:Option<String>,document_id:Option<String>});
impl AssemblySource {
    pub(super) fn read<T>(&self, f: impl FnOnce(&Obj) -> Result<T>) -> Result<T> {
        self.read_with_app(|_, c| f(c))
    }
    pub(super) fn read_with_app<T>(&self, f: impl FnOnce(&Obj, &Obj) -> Result<T>) -> Result<T> {
        match (&self.path, &self.document_id) {
            (Some(path), None) => {
                let path = local(path, &["iam"])?;
                let app = Obj::apprentice()?;
                let d = app.make("Open", vec![path.as_str().into()])?;
                let result = (|| {
                    ensure!(kind(&d)? == ASSEMBLY, "Expected an assembly");
                    f(&app, &d.obj("ComponentDefinition")?)
                })();
                d.call("Close", vec![])?;
                result
            }
            (None, Some(key)) => {
                let a = connect()?;
                let d = target(&a, key, &[ASSEMBLY])?;
                f(&a, &d.obj("ComponentDefinition")?)
            }
            _ => bail!("Specify path for a saved IAM or document_id for the active assembly"),
        }
    }
}
request!(AssemblyTree{source:AssemblySource,offset:Option<usize>});
request!(AssemblyView{source:AssemblySource,chord_mm:Option<f64>,size:Option<usize>,eye:Option<P3>,explode:Option<f64>,include_hidden:Option<bool>,only:Option<Vec<Vec<String>>>});
choices!(BomKind {
    Model,
    Structured,
    PartsOnly
});
impl BomKind {
    fn code(self) -> i32 {
        match self {
            Self::Model => 62465,
            Self::Structured => 62466,
            Self::PartsOnly => 62467,
        }
    }
}
request!(ReadBom{source:AssemblySource,view:BomKind,offset:Option<usize>});
request!(SaveBom {
    source: AssemblySource,
    view: BomKind
});

pub(super) struct Node {
    pub(super) path: Vec<String>,
    pub(super) obj: Obj,
    pub(super) suppressed: bool,
    hidden: bool,
    pub(super) missing: bool,
    reference: Option<String>,
    pub(super) part: bool,
}
fn collect(items: &Obj, parents: &[String], hidden: bool, nodes: &mut Vec<Node>) -> Result<()> {
    ensure!(parents.len() < 32, "Assembly exceeds 32 levels");
    for i in 1..=items.int("Count")? {
        ensure!(nodes.len() < 10000, "Assembly exceeds 10000 occurrences");
        let o = items.item(i)?;
        let mut path = parents.to_vec();
        path.push(o.text("Name")?);
        let suppressed = o.flag("Suppressed")?;
        let hidden = hidden || o.flag("Visible").is_ok_and(|v| !v);
        let descriptor = o.optional("ReferencedDocumentDescriptor").ok().flatten();
        let reference = descriptor
            .as_ref()
            .and_then(|v| v.text("FullDocumentName").ok());
        let missing = descriptor
            .as_ref()
            .is_some_and(|v| v.flag("ReferenceMissing").unwrap_or(false));
        let ty = if suppressed || missing {
            0
        } else {
            o.int("DefinitionDocumentType")?
        };
        let children = if ty == ASSEMBLY {
            Some(o.obj("SubOccurrences")?)
        } else {
            None
        };
        nodes.push(Node {
            path: path.clone(),
            obj: o,
            suppressed,
            hidden,
            missing,
            reference,
            part: ty == PART,
        });
        if let Some(kids) = children {
            collect(&kids, &path, hidden, nodes)?;
        }
    }
    Ok(())
}
pub(super) fn occurrence_tree(c: &Obj) -> Result<Vec<Node>> {
    let mut nodes = vec![];
    collect(&c.obj("Occurrences")?, &[], false, &mut nodes)?;
    Ok(nodes)
}
fn views(c: &Obj) -> Result<Vec<Value>> {
    let all = c.obj("BOM")?.obj("BOMViews")?;
    let mut result = vec![];
    for i in 1..=all.int("Count")? {
        let view = all.item(i)?;
        result.push(json!({"name":view.text("Name")?,"view":match view.int("ViewType")?{62465=>"model",62466=>"structured",62467=>"parts_only",_=>"other"},"top_rows":view.obj("BOMRows").and_then(|r|r.int("Count")).ok()}));
    }
    Ok(result)
}
/// Rows of the native 3x3 rotation in assembly coordinates. Translation is reported separately.
pub(super) fn rotation(m: &Obj) -> Result<[P3; 3]> {
    let mut rows = [[0.; 3]; 3];
    for (i, row) in rows.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = f64::try_from(&m.property_at(
                "Cell",
                vec![((i + 1) as i32).into(), ((j + 1) as i32).into()],
            )?)?;
            ensure!(v.is_finite(), "Invalid occurrence orientation");
        }
    }
    Ok(rows)
}
pub fn assembly_tree(p: AssemblyTree) -> Result<Value> {
    p.source.read(|c|{
   let all=occurrence_tree(c)?;
   let start=p.offset.unwrap_or(0).min(all.len());let end=(start+100).min(all.len());
   let mut rows=vec![];
   for node in &all[start..end]{
      let o=&node.obj;
      let mut row=json!({"path":node.path,"suppressed":node.suppressed,"hidden":node.hidden,"reference_missing":node.missing,"file":node.reference});
      if !node.suppressed&&!node.missing{
        row["type"]=json!(match o.int("DefinitionDocumentType")?{PART=>"part",ASSEMBLY=>"assembly",_=>"other"});
        row["model_state"]=json!(o.text("ActiveModelState").ok());
        if !node.part {row["flexible"]=json!(o.flag("Flexible").ok());}
        row["rotation"]=json!(o.obj("Transformation").and_then(|m|rotation(&m)).ok());
        if node.part {row["ipart_member"]=json!(o.flag("IsiPartMember").ok());}
        row["translation_mm"]=json!(o.obj("Transformation").and_then(|m|xyz(&m.obj("Translation")?)).ok());
        row["bounds_mm"]=json!(o.obj("RangeBox").and_then(|b|inspect::bounds(&b)).ok());
        row["grounded"]=json!(o.flag("Grounded").ok());
        if node.part{row["body_count"]=json!(o.obj("SurfaceBodies").and_then(|b|b.int("Count")).ok());}
      }
      rows.push(row);
   }
   let available=views(c);
   Ok(json!({"items":rows,"total":all.len(),"bom_views":available.as_ref().ok(),"bom_error":available.as_ref().err().map(ToString::to_string),
   "next_offset":(end<all.len()).then_some(end),"scope":"Root to leaf paths. Suppressed and missing subtrees are not expanded. Unsupported properties return null."}))
 })
}
fn bom_rows(source: &AssemblySource, kind: BomKind) -> Result<Vec<crate::assembly::BomLine>> {
    source.read(|c| {
        let all = c.obj("BOM")?.obj("BOMViews")?;
        for i in 1..=all.int("Count")? {
            let view = all.item(i)?;
            if view.int("ViewType")? == kind.code() {
                let mut out = vec![];
                walk_bom(
                    &view.obj("BOMRows")?,
                    1,
                    "",
                    kind == BomKind::PartsOnly,
                    &mut out,
                )?;
                return Ok(out);
            }
        }
        bail!("View is not enabled in this assembly. Check assembly_tree for available views")
    })
}
pub fn read_bom(p: ReadBom) -> Result<Value> {
    let rows = bom_rows(&p.source, p.view)?;
    let start = p.offset.unwrap_or(0).min(rows.len());
    let end = (start + 100).min(rows.len());
    let values=rows[start..end].iter().map(|r|json!({"level":r[0],"parent":r[1],"item":r[2],"part_number":r[3],"description":r[4],"quantity":r[5],"merged_definitions":r[6]})).collect::<Vec<_>>();
    Ok(
        json!({"rows":values,"total":rows.len(),"next_offset":(end<rows.len()).then_some(end),"view_settings_changed":false}),
    )
}
pub fn save_bom(p: SaveBom) -> Result<Value> {
    let rows = bom_rows(&p.source, p.view)?;
    let dir = tempfile::Builder::new()
        .prefix("bom-")
        .tempdir_in(output_dir()?)?;
    let path = dir.path().join("BOM.xlsx");
    write_bom(&rows, &path)?;
    let bytes = std::fs::read(&path)?;
    let _ = dir.keep();
    Ok(
        json!({"file":path,"bytes":bytes.len(),"sha256":references::hash(&bytes),"row_count":rows.len(),"view_settings_changed":false}),
    )
}
fn midpoint(pts: &[P3]) -> P3 {
    let mut lo = pts[0];
    let mut hi = lo;
    for p in pts {
        for j in 0..3 {
            lo[j] = lo[j].min(p[j]);
            hi[j] = hi[j].max(p[j]);
        }
    }
    mul(add(lo, hi), 0.5)
}
pub fn render_assembly(p: AssemblyView) -> Result<(Value, Vec<u8>)> {
    const COLORS: [[u8; 3]; 8] = [
        [59, 146, 198],
        [239, 161, 70],
        [69, 178, 145],
        [199, 100, 121],
        [153, 136, 202],
        [171, 197, 92],
        [88, 179, 195],
        [187, 144, 114],
    ];
    let explode = p.explode.unwrap_or(0.);
    ensure!((0.0..=10.).contains(&explode), "Use explode 0-10");
    let tolerance = quality::chord(p.chord_mm)?;
    let only = p.only.as_deref().unwrap_or_default();
    ensure!(
        p.only.is_none() || (1..=256).contains(&only.len()),
        "Specify 1-256 paths, or omit only"
    );
    let (mut mesh, colors, parts, skipped) = p.source.read(|c| {
        let all = occurrence_tree(c)?;
        for path in only {
            ensure!(
                !path.is_empty() && all.iter().any(|n| n.path == *path),
                "Unknown occurrence path {path:?}"
            );
        }
        let mut mesh = Facets {
            pts: vec![],
            normals: vec![],
            tris: vec![],
        };
        let mut parts = vec![];
        let mut colors = vec![];
        let mut skipped = vec![];
        for n in all {
            if !only.is_empty() && !only.iter().any(|prefix| n.path.starts_with(prefix)) {
                continue;
            }
            if n.suppressed || n.missing || (n.hidden && !p.include_hidden.unwrap_or(false)) {
                skipped.push(n.path);
                continue;
            }
            if !n.part {
                continue;
            }
            let bodies = n.obj.obj("SurfaceBodies")?;
            let begin = mesh.pts.len();
            let color = COLORS[parts.len() % COLORS.len()];
            for i in 1..=bodies.int("Count")? {
                let f = bodies
                    .item(i)?
                    .facets(tolerance)
                    .with_context(|| format!("Tessellating {:?}, body {i}", n.path))?;
                let offset = mesh.pts.len();
                ensure!(
                    offset + f.pts.len() <= 1_000_000
                        && mesh.tris.len() + f.tris.len() <= 1_000_000,
                    "Too many facets. Select a subtree or increase chord_mm"
                );
                colors.extend(std::iter::repeat_n(color, f.tris.len()));
                mesh.pts.extend(f.pts);
                mesh.normals.extend(f.normals);
                mesh.tris
                    .extend(f.tris.iter().map(|t| t.map(|j| j + offset)));
            }
            if mesh.pts.len() > begin {
                parts.push((n.path, begin..mesh.pts.len(), color));
            } else {
                skipped.push(n.path);
            }
        }
        ensure!(
            !mesh.tris.is_empty(),
            "No renderable visible part. Inspect assembly_tree or enable include_hidden"
        );
        Ok((mesh, colors, parts, skipped))
    })?;
    let center = midpoint(&mesh.pts);
    let mut legend = vec![];
    for (path, range, color) in &parts {
        let pts = &mut mesh.pts[range.clone()];
        let shift = mul(sub(midpoint(pts), center), explode);
        for q in pts {
            *q = add(*q, shift);
        }
        if legend.len() < 100 {
            legend.push(json!({"path":path,"rgb":color,"display_shift_mm":shift}));
        }
    }
    let out = json!({"parts":parts.len(),"facets":mesh.tris.len(),"chord_mm":tolerance,"skipped":skipped.len(),"skipped_paths":&skipped[..skipped.len().min(100)],"legend":legend,"scope":"Display-only radial expansion of occurrence body meshes. Assembly-level overrides and appearance are not simulated."});
    let image = quality::render_mesh(
        RenderBody {
            shape: None,
            source: None,
            body: None,
            chord_mm: None,
            eye: p.eye,
            style: None,
            pull: None,
            min_draft_deg: None,
            size: p.size,
        },
        Some((mesh, colors)),
    )?;
    Ok((out, image))
}
