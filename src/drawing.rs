mod layout;
pub use layout::*;
mod auto;
mod avoid;
mod dimensions;
mod fits;
mod gdt;
use crate::{cad::*, com::Obj, model::*};
use anyhow::{Result, ensure};
pub use auto::*;
pub use avoid::*;
pub use dimensions::*;
pub use fits::*;
pub use gdt::*;
use rmcp::schemars::{self, JsonSchema};
use serde::Deserialize;
use serde_json::{Value, json};

#[derive(Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Orientation {
    Front,
    Top,
    Right,
    Iso,
}
impl Orientation {
    fn code(&self) -> i32 {
        match self {
            Self::Front => 10764,
            Self::Top => 10754,
            Self::Right => 10755,
            Self::Iso => 10759,
        }
    }
}
#[derive(Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Size {
    A2,
    A3,
    A4,
}
request!(NewSheet {
    document_id: String,
    size: Size
});
request!(SelectSheet {
    document_id: String,
    sheet_index: i32
});
request!(Base {
    document_id: String,
    sheet: String,
    model_id: String,
    x_mm: f64,
    y_mm: f64,
    scale: f64,
    orientation: Orientation,
    shaded: bool
});
request!(Project {
    document_id: String,
    sheet: String,
    view_index: i32,
    x_mm: f64,
    y_mm: f64
});
request!(Curves{document_id:String,sheet:String,view_index:i32,offset:Option<u32>});
request!(Note {
    document_id: String,
    sheet: String,
    x_mm: f64,
    y_mm: f64,
    text: String
});
#[derive(Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Dim {
    Horizontal,
    Vertical,
    Aligned,
    Diameter,
}
request!(Dimension {
    document_id: String,
    sheet: String,
    view_index: i32,
    curve_index: i32,
    dimension: Dim,
    x_mm: f64,
    y_mm: f64
});

fn sheet(a: &Obj, key: &str, name: &str) -> Result<(Obj, Obj)> {
    let d = target(a, key, &[DRAWING])?;
    let s = d.obj("ActiveSheet")?;
    ensure!(
        s.text("Name")? == name,
        "Active sheet changed. Inspect drawing again."
    );
    Ok((d, s))
}
fn pos(a: &Obj, s: &Obj, x: f64, y: f64) -> Result<Obj> {
    ensure!(
        (0.0..=s.number("Width")? * 10.).contains(&x)
            && (0.0..=s.number("Height")? * 10.).contains(&y),
        "Position outside sheet"
    );
    point(a, x, y)
}
fn xy(p: &Obj) -> Result<[f64; 2]> {
    Ok([p.number("X")? * 10., p.number("Y")? * 10.])
}
pub fn sheets(a: &Obj, p: Target) -> Result<Value> {
    let d = target(a, &p.document_id, &[DRAWING])?;
    let sheets = d.obj("Sheets")?;
    let mut out = vec![];
    for i in 1..=sheets.int("Count")? {
        let s = sheets.item(i)?;
        let views = s.obj("DrawingViews")?;
        let mut list = vec![];
        for j in 1..=views.int("Count")? {
            let v = views.item(j)?;
            list.push(json!({"index":j,"name":v.text("Name")?,"scale":v.number("Scale")?,"center_mm":xy(&v.obj("Center")?)?,
                "width_mm":v.number("Width")?*10.,"height_mm":v.number("Height")?*10.,"ready":v.flag("IsUpdateComplete")?}));
        }
        out.push(json!({"index":i,"name":s.text("Name")?,"width_mm":s.number("Width")?*10.,"height_mm":s.number("Height")?*10.,
            "views":list,"dimensions":s.obj("DrawingDimensions")?.int("Count")?,"parts_lists":s.obj("PartsLists")?.int("Count")?}));
    }
    Ok(json!({"active":d.obj("ActiveSheet")?.text("Name")?,"sheets":out}))
}
pub fn new_sheet(a: &Obj, p: NewSheet) -> Result<Value> {
    let d = target(a, &p.document_id, &[DRAWING])?;
    transaction(a, &d, "MCP new sheet", || {
        let size = match p.size {
            Size::A2 => 9995,
            Size::A3 => 9996,
            Size::A4 => 9997,
        };
        let s = d
            .obj("Sheets")?
            .make("Add", vec![size.into(), 10242.into()])?;
        Ok(json!({"sheet":s.text("Name")?}))
    })
}
pub fn select(a: &Obj, p: SelectSheet) -> Result<Value> {
    let d = target(a, &p.document_id, &[DRAWING])?;
    let s = d.obj("Sheets")?.item(p.sheet_index)?;
    s.call("Activate", vec![])?;
    Ok(json!({"sheet":s.text("Name")?}))
}
pub fn base(a: &Obj, p: Base) -> Result<Value> {
    let (d, s) = sheet(a, &p.document_id, &p.sheet)?;
    let model = find(a, &p.model_id)?;
    ensure!(
        matches!(kind(&model)?, PART | ASSEMBLY) && !model.text("FullFileName")?.is_empty(),
        "Open a saved part or assembly first"
    );
    ensure!((0.001..=100.).contains(&p.scale), "Invalid scale");
    let pt = pos(a, &s, p.x_mm, p.y_mm)?;
    transaction(a, &d, "MCP base view", || {
        let views = s.obj("DrawingViews")?;
        let v = views.make(
            "AddBaseView",
            vec![
                model.as_arg(),
                pt.as_arg(),
                p.scale.into(),
                p.orientation.code().into(),
                (if p.shaded { 32259 } else { 32258 }).into(),
            ],
        )?;
        Ok(json!({"view":v.text("Name")?,"index":views.int("Count")?}))
    })
}
pub fn project(a: &Obj, p: Project, table: bool) -> Result<Value> {
    let (d, s) = sheet(a, &p.document_id, &p.sheet)?;
    let parent = s.obj("DrawingViews")?.item(p.view_index)?;
    let pt = pos(a, &s, p.x_mm, p.y_mm)?;
    transaction(a, &d, "MCP view or parts list", || {
        if table {
            s.obj("PartsLists")?
                .make("Add", vec![parent.as_arg(), pt.as_arg()])?;
            Ok(json!({"parts_lists":s.obj("PartsLists")?.int("Count")?}))
        } else {
            let v = s.obj("DrawingViews")?.make(
                "AddProjectedView",
                vec![parent.as_arg(), pt.as_arg(), 32260.into()],
            )?;
            Ok(json!({"view":v.text("Name")?,"index":s.obj("DrawingViews")?.int("Count")?}))
        }
    })
}
pub fn note(a: &Obj, p: Note) -> Result<Value> {
    let (d, s) = sheet(a, &p.document_id, &p.sheet)?;
    ensure!(
        !p.text.trim().is_empty() && p.text.len() <= 4000 && !p.text.contains('\0'),
        "Invalid note"
    );
    let msg = p
        .text
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;");
    let pt = pos(a, &s, p.x_mm, p.y_mm)?;
    transaction(a, &d, "MCP note", || {
        let notes = s.obj("DrawingNotes")?.obj("GeneralNotes")?;
        notes.make("AddFitted", vec![pt.as_arg(), msg.as_str().into()])?;
        Ok(json!({"notes":notes.int("Count")?}))
    })
}
fn geometry(s: &Obj, view: i32) -> Result<Obj> {
    let v = s.obj("DrawingViews")?.item(view)?;
    ensure!(
        v.flag("IsUpdateComplete")?,
        "View is updating. Retry later."
    );
    v.obj("DrawingCurves")
}
pub fn curves(a: &Obj, p: Curves) -> Result<Value> {
    let (_, s) = sheet(a, &p.document_id, &p.sheet)?;
    let curves = geometry(&s, p.view_index)?;
    let n = curves.int("Count")? as u32;
    let start = p.offset.unwrap_or(0).min(n);
    let mut out = vec![];
    for i in start..(start + 100).min(n) {
        let c = curves.item((i + 1) as i32)?;
        let mut r = json!({"index":i+1,"curve_type":c.int("CurveType")?,"projected_type":c.int("ProjectedCurveType")?});
        for (name, key) in [
            ("StartPoint", "start_mm"),
            ("EndPoint", "end_mm"),
            ("CenterPoint", "center_mm"),
        ] {
            if let Some(pt) = c.optional(name)? {
                r[key] = json!(xy(&pt)?);
            }
        }
        out.push(r);
    }
    Ok(json!({"total":n,"curves":out}))
}
pub fn dimension(a: &Obj, p: Dimension) -> Result<Value> {
    let (d, s) = sheet(a, &p.document_id, &p.sheet)?;
    let c = geometry(&s, p.view_index)?.item(p.curve_index)?;
    let pt = pos(a, &s, p.x_mm, p.y_mm)?;
    transaction(a, &d, "MCP drawing dimension", || {
        let dims = s.obj("DrawingDimensions")?.obj("GeneralDimensions")?;
        if matches!(p.dimension, Dim::Diameter) {
            let intent = s.make("CreateGeometryIntent", vec![c.as_arg()])?;
            dims.make("AddDiameter", vec![pt.as_arg(), intent.as_arg()])?;
        } else {
            let ty = match p.dimension {
                Dim::Horizontal => 60162,
                Dim::Vertical => 60163,
                _ => 60161,
            };
            let start = s.make("CreateGeometryIntent", vec![c.as_arg(), 57857.into()])?;
            let end = s.make("CreateGeometryIntent", vec![c.as_arg(), 57858.into()])?;
            dims.make(
                "AddLinear",
                vec![pt.as_arg(), start.as_arg(), end.as_arg(), ty.into()],
            )?;
        }
        Ok(json!({"dimensions":dims.int("Count")?}))
    })
}

#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Derived {
    Section { path_mm: Vec<[f64; 2]> },
    Detail { center_mm: [f64; 2], radius_mm: f64 },
}
request!(DerivedView {
    document_id: String,
    sheet: String,
    view_index: i32,
    position_mm: [f64; 2],
    scale: f64,
    view: Derived
});
impl DerivedView {
    fn validate(&self) -> Result<()> {
        ensure!(
            self.view_index > 0 && self.scale > 0. && self.scale <= 100.,
            "Choose a parent view and scale (0,100]"
        );
        match &self.view {
            Derived::Section { path_mm } => {
                ensure!(
                    (2..=32).contains(&path_mm.len()),
                    "Use 2..32 cutting path points"
                );
                for segment in path_mm.windows(2) {
                    let [x, y] = segment[0];
                    let [u, v] = segment[1];
                    ensure!((x - u).hypot(y - v) > 0.001, "Coincident section points");
                }
            }
            Derived::Detail { radius_mm, .. } => positive(*radius_mm)?,
        }
        Ok(())
    }
}
pub fn derived(a: &Obj, p: DerivedView) -> Result<Value> {
    p.validate()?;
    let (d, s) = sheet(a, &p.document_id, &p.sheet)?;
    let at = |[x, y]: [f64; 2]| pos(a, &s, x, y);
    let views = s.obj("DrawingViews")?;
    let parent = views.item(p.view_index)?;
    ensure!(parent.flag("UpToDate")?, "Update the parent view first");
    let destination = at(p.position_mm)?;
    transaction(a, &d, "MCP derived drawing view", || {
        let view = match p.view {
            Derived::Section { path_mm } => {
                let points = path_mm.into_iter().map(at).collect::<Result<Vec<_>>>()?;
                let sketch = parent.obj("Sketches")?.make("Add", vec![])?;
                sketch.call("Edit", vec![])?;
                let draw = (|| -> Result<()> {
                    let to_local = |pt: &Obj| sketch.make("SheetToSketchSpace", vec![pt.as_arg()]);
                    let lines = sketch.obj("SketchLines")?;
                    let mut last = to_local(&points[0])?;
                    for pt in &points[1..] {
                        let end = to_local(pt)?;
                        let line =
                            lines.make("AddByTwoPoints", vec![last.as_arg(), end.as_arg()])?;
                        last = line.obj("EndSketchPoint")?;
                    }
                    Ok(())
                })();
                sketch.call("ExitEdit", vec![])?;
                draw?;
                views.make(
                    "AddSectionView",
                    vec![
                        parent.as_arg(),
                        sketch.as_arg(),
                        destination.as_arg(),
                        32258.into(),
                        p.scale.into(),
                    ],
                )?
            }
            Derived::Detail {
                center_mm,
                radius_mm,
            } => {
                let center = at(center_mm)?;
                views.make(
                    "AddDetailView",
                    vec![
                        parent.as_arg(),
                        destination.as_arg(),
                        32258.into(),
                        true.into(),
                        center.as_arg(),
                        (radius_mm / 10.).into(),
                        crate::com::missing(),
                        p.scale.into(),
                    ],
                )?
            }
        };
        Ok(
            json!({"name":view.text("Name")?,"scale":view.number("Scale")?,"parent_index":p.view_index}),
        )
    })
}
#[test]
fn section_inputs() {
    let mut p = DerivedView {
        document_id: "D".into(),
        sheet: "Sheet:1".into(),
        view_index: 1,
        position_mm: [100., 100.],
        scale: 0.5,
        view: Derived::Section {
            path_mm: vec![[10., 50.], [110., 50.]],
        },
    };
    assert!(p.validate().is_ok());
    p.view = Derived::Section {
        path_mm: vec![[10., 10.]; 2],
    };
    assert!(p.validate().is_err());
    p.view = Derived::Detail {
        center_mm: [10., 10.],
        radius_mm: -1.,
    };
    assert!(p.validate().is_err());
}
