use crate::{cad::*, com::Obj, model::*};
use anyhow::{Context, Result, ensure};
use rmcp::schemars::{self, JsonSchema};
use serde::Deserialize;
use serde_json::{Value, json};

request!(Place {document_id:String,path:String,x_mm:f64,y_mm:f64,z_mm:f64,rotation_z_deg:Option<f64>,grounded:bool});
#[derive(Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Plane {
    Xy,
    Yz,
    Xz,
}
impl Plane {
    fn index(&self) -> i32 {
        match self {
            Self::Xy => 3,
            Self::Yz => 1,
            Self::Xz => 2,
        }
    }
}
#[derive(Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Constraint {
    Mate,
    Flush,
}
request!(Constrain {
    document_id: String,
    occurrence_a: String,
    plane_a: Plane,
    occurrence_b: String,
    plane_b: Plane,
    relation: Constraint,
    offset_mm: f64
});
request!(Bom {document_id:String,parts_only:bool,offset:Option<u32>});
pub fn place(a: &Obj, p: Place) -> Result<Value> {
    let path = local(&p.path, &["ipt", "iam"])?;
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let check = crate::dependencies::check_link(a, &d, &path)?;
    let tg = a.obj("TransientGeometry")?;
    let m = tg.make("CreateMatrix", vec![])?;
    if let Some(deg) = p.rotation_z_deg {
        ensure!(
            deg.is_finite() && deg.abs() <= 360.,
            "Expected -360 to 360 degrees"
        );
        let z = tg.make("CreateVector", vec![0.0.into(), 0.0.into(), 1.0.into()])?;
        let origin = tg.make("CreatePoint", vec![0.0.into(), 0.0.into(), 0.0.into()])?;
        m.call(
            "SetToRotation",
            vec![deg.to_radians().into(), z.as_arg(), origin.as_arg()],
        )?;
    }
    let coords = [p.x_mm, p.y_mm, p.z_mm];
    ensure!(
        coords.iter().all(|n| n.abs() <= 1e6),
        "Placement out of bounds"
    );
    let v = tg.make("CreateVector", coords.map(|n| (n / 10.).into()).to_vec())?;
    m.call("SetTranslation", vec![v.as_arg(), false.into()])?;
    transaction(a, &d, "MCP place component", || {
        let occ = d
            .obj("ComponentDefinition")?
            .obj("Occurrences")?
            .make("Add", vec![path.as_str().into(), m.as_arg()])?;
        occ.set("Grounded", p.grounded)?;
        Ok(json!({"occurrence":occ.text("Name")?,"position_mm":coords,"link_check":check}))
    })
}
pub fn occurrences(a: &Obj, p: Page) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let occ = c.obj("Occurrences")?;
    let n = occ.int("Count")? as u32;
    let start = p.offset.unwrap_or(0).min(n);
    let mut rows = vec![];
    for i in start..(start + 100).min(n) {
        let o = occ.item((i + 1) as i32)?;
        let mut row = json!({"name":o.text("Name")?,"suppressed":o.flag("Suppressed")?});
        if !o.flag("Suppressed")? {
            row["position_mm"] = json!(xyz(&o.obj("Transformation")?.obj("Translation")?)?);
            row["grounded"] = json!(o.flag("Grounded")?);
            row["visible"] = json!(o.flag("Visible")?);
            row["path"] = json!(
                o.obj("ReferencedDocumentDescriptor")?
                    .text("FullDocumentName")?
            );
        }
        rows.push(row);
    }
    Ok(json!({"total":n,"occurrences":rows,"constraint_count":c.obj("Constraints")?.int("Count")?}))
}
pub fn constrain(a: &Obj, p: Constrain) -> Result<Value> {
    ensure!(
        p.occurrence_a != p.occurrence_b && p.offset_mm.abs() <= 1e6,
        "Choose distinct components and a valid offset"
    );
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let occ = c.obj("Occurrences")?;
    let proxy = |name: &str, plane: Plane| -> Result<Obj> {
        let o = occ.indexed("ItemByName", name)?;
        o.proxy(
            &o.obj("Definition")?
                .interface(if o.int("DefinitionDocumentType")? == PART {
                    crate::com::Dispatch::PartDefinition
                } else {
                    crate::com::Dispatch::AssemblyDefinition
                })?
                .obj("WorkPlanes")?
                .item(plane.index())?,
        )
    };
    let first = proxy(&p.occurrence_a, p.plane_a)?;
    let second = proxy(&p.occurrence_b, p.plane_b)?;
    transaction(a, &d, "MCP assembly constraint", || {
        let method = match p.relation {
            Constraint::Mate => "AddMateConstraint",
            Constraint::Flush => "AddFlushConstraint",
        };
        let constraint = c.obj("Constraints")?.make(
            method,
            vec![first.as_arg(), second.as_arg(), (p.offset_mm / 10.).into()],
        )?;
        Ok(json!({"constraint":constraint.text("Name")?}))
    })
}
pub fn interference(a: &Obj, p: Target) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let occ = c.obj("Occurrences")?;
    let all = a
        .obj("TransientObjects")?
        .make("CreateObjectCollection", vec![])?;
    for i in 1..=occ.int("Count")? {
        let o = occ.item(i)?;
        if !o.flag("Suppressed")? {
            all.call("Add", vec![o.as_arg()])?;
        }
    }
    ensure!(all.int("Count")? >= 2, "Need two unsuppressed components");
    let results = c.make("AnalyzeInterference", vec![all.as_arg()])?;
    let n = results.int("Count")?;
    let mut rows = vec![];
    for i in 1..=n.min(200) {
        let r = results.item(i)?;
        rows.push(json!({"a":r.obj("OccurrenceOne")?.text("Name")?,"b":r.obj("OccurrenceTwo")?.text("Name")?,"volume_mm3":r.number("Volume")?*1000.}));
    }
    Ok(json!({"total":n,"interference":rows}))
}
fn bom_sets(def: &Obj) -> Result<Obj> {
    def.obj("PropertySets").or_else(|_| {
        let d = def.obj("Document")?;
        d.obj("PropertySets").or_else(|_| d.obj("FilePropertySets"))
    })
}
pub fn bom(a: &Obj, p: Bom) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let bom = d.obj("ComponentDefinition")?.obj("BOM")?;
    let (enabled, ty) = if p.parts_only {
        ("PartsOnlyViewEnabled", 62467)
    } else {
        ("StructuredViewEnabled", 62466)
    };
    if !bom.flag(enabled)? {
        transaction(a, &d, "MCP enable BOM view", || {
            bom.set(enabled, true)?;
            Ok(Value::Null)
        })?;
    }
    let views = bom.obj("BOMViews")?;
    let mut rows = None;
    for i in 1..=views.int("Count")? {
        let v = views.item(i)?;
        if v.int("ViewType")? == ty {
            rows = Some(v.obj("BOMRows")?);
            break;
        }
    }
    let rows = rows.context("BOM view unavailable")?;
    let n = rows.int("Count")? as u32;
    let start = p.offset.unwrap_or(0).min(n);
    let mut out = vec![];
    for i in start..(start + 100).min(n) {
        let row = rows.item((i + 1) as i32)?;
        let defs = row.obj("ComponentDefinitions")?;
        let def = defs.item(1)?;
        let sets = bom_sets(&def)?;
        let props = sets.item(DESIGN)?;
        out.push(json!({"item":row.text("ItemNumber")?,"quantity":row.text("TotalQuantity")?,"part_number":props.indexed("ItemByPropId",5)?.text("Value")?,
            "description":props.indexed("ItemByPropId",29)?.text("Value")?,"merged_definitions":defs.int("Count")?}));
    }
    Ok(json!({"total":n,"parts_only":p.parts_only,"rows":out}))
}

#[derive(Deserialize, JsonSchema, PartialEq, Copy, Clone)]
#[serde(rename_all = "lowercase")]
pub enum Pick {
    Face,
    Edge,
    Vertex,
}
impl Pick {
    fn collection(self) -> &'static str {
        match self {
            Self::Face => "Faces",
            Self::Edge => "Edges",
            Self::Vertex => "Vertices",
        }
    }
}
request!(OccPick {
    occurrence: String,
    parents:Option<Vec<String>>,
    body: i32,
    kind: Pick,
    index: i32
});
request!(OccGeometry{document_id:String,occurrence:String,parents:Option<Vec<String>>,body:i32,kind:Pick,offset:Option<u32>});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum GeometricRelation {
    Mate { offset_mm: f64 },
    Flush { offset_mm: f64 },
    Insert { opposed: bool, offset_mm: f64 },
    Tangent { inside: bool, offset_mm: f64 },
    Angle { degrees: f64 },
    RotateRotate { ratio: f64, forward: bool },
    RotateTranslate { mm_per_turn: f64, forward: bool },
}
request!(Pair {
    document_id: String,
    first: OccPick,
    second: OccPick,
    relation: GeometricRelation
});
fn path_key(parents: &Option<Vec<String>>, leaf: &str) -> Result<Vec<String>> {
    let mut path = parents.clone().unwrap_or_default();
    path.push(leaf.to_string());
    ensure!(
        path.len() <= 32 && path.iter().all(|n| !n.trim().is_empty()),
        "Supply the ordered subassembly names followed by a nonempty occurrence name"
    );
    Ok(path)
}
pub(crate) fn occurrence(c: &Obj, parents: &Option<Vec<String>>, leaf: &str) -> Result<Obj> {
    let path = path_key(parents, leaf)?;
    let mut node = c
        .obj("Occurrences")?
        .indexed("ItemByName", path[0].as_str())?;
    for name in &path[1..] {
        ensure!(!node.flag("Suppressed")?, "Suppressed parent");
        let children = node.obj("SubOccurrences")?;
        let mut found = None;
        for i in 1..=children.int("Count")? {
            let child = children.item(i)?;
            if child.text("Name")? == *name {
                found = Some(child);
                break;
            }
        }
        node = found.with_context(|| format!("Missing occurrence {name} in {path:?}"))?;
    }
    ensure!(!node.flag("Suppressed")?, "Suppressed occurrence");
    Ok(node)
}
fn occ_body(c: &Obj, parents: &Option<Vec<String>>, name: &str, id: i32) -> Result<Obj> {
    ensure!(
        id >= 1 && !name.trim().is_empty(),
        "Missing occurrence or body"
    );
    let o = occurrence(c, parents, name)?;
    ensure!(
        !o.flag("Suppressed")? && o.int("DefinitionDocumentType")? == PART,
        "Select an unsuppressed part"
    );
    o.obj("SurfaceBodies")?.item(id)
}
pub fn geometry(a: &Obj, p: OccGeometry) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let items = occ_body(&c, &p.parents, &p.occurrence, p.body)?.obj(p.kind.collection())?;
    let n = items.int("Count")? as u32;
    let start = p.offset.unwrap_or(0).min(n);
    let end = (start + 64).min(n);
    let mut rows = Vec::new();
    for i in start + 1..=end {
        let item = items.item(i as i32)?;
        rows.push(match p.kind{
   Pick::Face=>json!({"index":i,"surface_type":item.int("SurfaceType")?,"point_mm":xyz(&item.obj("PointOnFace")?)?,"area_mm2":item.obj("Evaluator")?.number("Area")?*100.}),
   Pick::Edge=>json!({"index":i,"curve_type":item.int("GeometryType")?,"point_mm":xyz(&item.obj("PointOnEdge")?)?}),
   Pick::Vertex=>json!({"index":i,"point_mm":xyz(&item.obj("Point")?)?})
  });
    }
    Ok(
        json!({"total":n,"items":rows,"next_offset":(end<n).then_some(end),"occurrence":p.occurrence,"parents":p.parents,"body":p.body}),
    )
}
impl Pair {
    fn validate(&self) -> Result<()> {
        use GeometricRelation::*;
        let (a, b) = (&self.first, &self.second);
        ensure!(
            !path_key(&a.parents, &a.occurrence)?
                .iter()
                .map(|n| n.to_lowercase())
                .eq(path_key(&b.parents, &b.occurrence)?
                    .iter()
                    .map(|n| n.to_lowercase()))
                && [a, b]
                    .iter()
                    .all(|p| p.body > 0 && p.index > 0 && !p.occurrence.trim().is_empty()),
            "Select distinct occurrences with positive indices"
        );
        let kinds = |k| a.kind == k && b.kind == k;
        let offset = match self.relation {
            Mate { offset_mm } => offset_mm,
            Flush { offset_mm } | Tangent { offset_mm, .. } => {
                ensure!(kinds(Pick::Face), "Select two faces");
                offset_mm
            }
            Insert { offset_mm, .. } => {
                ensure!(kinds(Pick::Edge), "Select two circular edges");
                offset_mm
            }
            RotateRotate { ratio, .. }
            | RotateTranslate {
                mm_per_turn: ratio, ..
            } => {
                ensure!(
                    ratio > 0. && ratio <= 1e6 && a.kind != Pick::Vertex && b.kind != Pick::Vertex,
                    "Use faces or linear edges with a positive motion ratio"
                );
                0.
            }
            Angle { degrees } => {
                ensure!(
                    degrees.abs() <= 360. && a.kind != Pick::Vertex && b.kind != Pick::Vertex,
                    "Choose edges or faces and an angle within 360 degrees"
                );
                0.
            }
        };
        ensure!(offset.abs() <= 1e6, "Offset too large");
        Ok(())
    }
}
pub fn pair(a: &Obj, p: Pair) -> Result<Value> {
    use GeometricRelation::*;
    p.validate()?;
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let get = |r: &OccPick| {
        occ_body(&c, &r.parents, &r.occurrence, r.body)?
            .obj(r.kind.collection())?
            .item(r.index)
    };
    let x = get(&p.first)?;
    let y = get(&p.second)?;
    if matches!(p.relation, RotateRotate { .. } | RotateTranslate { .. }) {
        for (pick, item) in [(&p.first, &x), (&p.second, &y)] {
            if pick.kind == Pick::Edge {
                ensure!(
                    matches!(item.int("GeometryType")?, 5122 | 5123),
                    "Motion requires linear edges or planar/revolved faces"
                );
            }
        }
    }
    let mut args = vec![x.as_arg(), y.as_arg()];
    let (method, v) = match p.relation {
        Mate { offset_mm } => ("AddMateConstraint", offset_mm / 10.),
        Flush { offset_mm } => {
            ensure!(
                x.int("SurfaceType")? == 5890 && y.int("SurfaceType")? == 5890,
                "Flush requires planar faces"
            );
            ("AddFlushConstraint", offset_mm / 10.)
        }
        Tangent { inside, offset_mm } => {
            args.push(inside.into());
            ("AddTangentConstraint", offset_mm / 10.)
        }
        Insert { opposed, offset_mm } => {
            ensure!(
                x.int("GeometryType")? == 5124 && y.int("GeometryType")? == 5124,
                "Insert requires circular edges"
            );
            args.push(opposed.into());
            ("AddInsertConstraint", offset_mm / 10.)
        }
        Angle { degrees } => ("AddAngleConstraint", degrees.to_radians()),
        RotateRotate { ratio, .. } => ("AddRotateRotateConstraint", ratio),
        RotateTranslate { mm_per_turn, .. } => ("AddRotateTranslateConstraint", mm_per_turn / 10.),
    };
    args.push(v.into());
    if let RotateRotate { forward, .. } | RotateTranslate { forward, .. } = p.relation {
        args.push(forward.into());
    }
    transaction(a, &d, "MCP constrain occurrence geometry", || {
        let result = c.obj("Constraints")?.make(method, args)?;
        Ok(json!({"constraint":result.text("Name")?,"method":method}))
    })
}
#[test]
fn geometry_checks() {
    let pick = |name: &str| OccPick {
        occurrence: name.into(),
        parents: None,
        body: 1,
        index: 1,
        kind: Pick::Edge,
    };
    let mut p = Pair {
        document_id: "assembly".into(),
        first: pick("unit:1"),
        second: pick("unit:2"),
        relation: GeometricRelation::Insert {
            opposed: true,
            offset_mm: 0.,
        },
    };
    assert!(p.validate().is_ok());
    p.second.kind = Pick::Face;
    assert!(p.validate().is_err());
    p.relation = GeometricRelation::Mate { offset_mm: 0. };
    assert!(p.validate().is_ok());
    p.second = pick("UNIT:1");
    assert!(p.validate().is_err());
}

request!(BomWorkbook {
    document_id: String,
    parts_only: bool
});
pub(crate) type BomLine = [String; 7];
pub(crate) fn walk_bom(
    rows: &Obj,
    level: usize,
    parent: &str,
    parts_only: bool,
    out: &mut Vec<BomLine>,
) -> Result<()> {
    ensure!(level <= 32, "BOM exceeds depth 32");
    for i in 1..=rows.int("Count")? {
        ensure!(out.len() < 10000, "BOM exceeds 10000 rows");
        let row = rows.item(i)?;
        let definitions = row.obj("ComponentDefinitions")?;
        let def = definitions.item(1)?;
        let sets = bom_sets(&def)?;
        let props = sets.item(DESIGN)?;
        let item = row.text("ItemNumber")?;
        let path = if parent.is_empty() {
            item.clone()
        } else {
            format!("{parent}/{item}")
        };
        out.push([
            level.to_string(),
            parent.to_string(),
            item,
            props.indexed("ItemByPropId", 5)?.text("Value")?,
            props.indexed("ItemByPropId", 29)?.text("Value")?,
            row.text("TotalQuantity")?,
            definitions.int("Count")?.to_string(),
        ]);
        if !parts_only && let Some(children) = row.optional("ChildRows")? {
            walk_bom(&children, level + 1, &path, false, out)?;
        }
    }
    Ok(())
}
pub(crate) fn write_bom(rows: &[BomLine], path: &std::path::Path) -> Result<()> {
    use rust_xlsxwriter::{Format, Workbook};
    let mut book = Workbook::new();
    let s = book.add_worksheet();
    s.set_name("BOM")?;
    let head = Format::new()
        .set_bold()
        .set_font_color(0xFFFFFF)
        .set_background_color(0x154560);
    for (i, title) in [
        "階層",
        "上層項次路徑",
        "項次",
        "料號",
        "說明",
        "總數量",
        "合併定義數",
    ]
    .iter()
    .enumerate()
    {
        s.write_string_with_format(0, i as u16, *title, &head)?;
        s.set_column_width(i as u16, [9., 22., 14., 30., 48., 16., 16.][i])?;
    }
    for (i, row) in rows.iter().enumerate() {
        for (j, spec) in row.iter().enumerate() {
            // Preserve item numbers, leading zeros, units, and formula-like strings literally.
            s.write_string(i as u32 + 1, j as u16, spec)?;
        }
    }
    s.set_freeze_panes(1, 0)?;
    if !rows.is_empty() {
        s.autofilter(0, 0, rows.len() as u32, 6)?;
    }
    book.save(path)?;
    Ok(())
}
pub fn bom_workbook(a: &Obj, p: BomWorkbook) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let bom = d.obj("ComponentDefinition")?.obj("BOM")?;
    let (flag, ty) = if p.parts_only {
        ("PartsOnlyViewEnabled", 62467)
    } else {
        ("StructuredViewEnabled", 62466)
    };
    let enable = !bom.flag(flag)?;
    let expand = !p.parts_only && bom.flag("StructuredViewFirstLevelOnly")?;
    if enable || expand {
        transaction(a, &d, "MCP enable full BOM view", || {
            if enable {
                bom.set(flag, true)?;
            }
            if expand {
                bom.set("StructuredViewFirstLevelOnly", false)?;
            }
            Ok(Value::Null)
        })?;
    }
    let views = bom.obj("BOMViews")?;
    for i in 1..=views.int("Count")? {
        let view = views.item(i)?;
        if view.int("ViewType")? != ty {
            continue;
        }
        let mut rows = vec![];
        walk_bom(&view.obj("BOMRows")?, 1, "", p.parts_only, &mut rows)?;
        let folder = tempfile::Builder::new()
            .prefix("bom-")
            .tempdir_in(output_dir()?)?;
        let file = folder.path().join("BOM.xlsx");
        write_bom(&rows, &file)?;
        let bytes = std::fs::metadata(&file)?.len();
        let _ = folder.keep();
        return Ok(
            json!({"file":file,"bytes":bytes,"row_count":rows.len(),"parts_only":p.parts_only,"view_settings_changed":enable||expand}),
        );
    }
    anyhow::bail!("Could not access requested BOM")
}
#[test]
fn bom_data() -> Result<()> {
    use calamine::{Reader, Xlsx, open_workbook};
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("test.xlsx");
    write_bom(
        &[["1", "", "001", "007", "=literal", "2 m", "1"].map(String::from)],
        &path,
    )?;
    let mut file: Xlsx<_> = open_workbook(&path)?;
    let r = file.worksheet_range("BOM")?;
    assert_eq!(r[(1, 3)].to_string(), "007");
    assert_eq!(r[(1, 4)].to_string(), "=literal");
    assert_eq!(r[(1, 5)].to_string(), "2 m");
    Ok(())
}

request!(Freedom{document_id:String,occurrence:String,parents:Option<Vec<String>>});
pub fn freedom(a: &Obj, p: Freedom) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let o = occurrence(&d.obj("ComponentDefinition")?, &p.parents, &p.occurrence)?;
    let mut out = freedom_data(&o)?;
    out["path"] = json!(path_key(&p.parents, &p.occurrence)?);
    Ok(out)
}
pub(crate) fn freedom_data(o: &Obj) -> Result<Value> {
    let ([translations, rotations], [axes, spins, center]) = o.degrees_of_freedom()?;
    let vectors = |count: i32, collection: Option<Obj>| -> Result<Vec<[f64; 3]>> {
        let mut result = vec![];
        if count == 0 {
            return Ok(result);
        }
        let coll = collection.context("Missing direction vectors")?;
        ensure!(coll.int("Count")? == count, "Vector count mismatch");
        for i in 1..=count {
            let v = coll.item(i)?;
            result.push([v.number("X")?, v.number("Y")?, v.number("Z")?]);
        }
        Ok(result)
    };
    Ok(json!({"translations":translations,"rotations":rotations,
 "translation_vectors":vectors(translations,axes)?,"rotation_vectors":vectors(rotations,spins)?,
 "center_mm":center.as_ref().map(xyz).transpose()?,"grounded":o.flag("Grounded")?}))
}
#[test]
fn nested_paths() -> Result<()> {
    let mut p: Pair = serde_json::from_value(
        json!({"document_id":"iam","first":{"parents":["Frame:1"],"occurrence":"Part:1","kind":"face","body":1,"index":1},"second":{"parents":["Frame:2"],"occurrence":"Part:1","kind":"edge","body":1,"index":1},"relation":{"type":"rotate_translate","mm_per_turn":12.5,"forward":true}}),
    )?;
    p.validate()?;
    p.second.parents = Some(vec!["FRAME:1".into()]);
    assert!(p.validate().is_err());
    p.second.parents = None;
    p.relation = GeometricRelation::RotateRotate {
        ratio: 0.,
        forward: false,
    };
    assert!(p.validate().is_err());
    Ok(())
}
