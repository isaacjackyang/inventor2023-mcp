use crate::{cad::*, com::Obj, model::*};
use anyhow::{Context, Result, ensure};
use rmcp::schemars;
use serde_json::{Value, json};

pub(crate) fn sketch(c: &Obj) -> Result<Obj> {
    c.obj("Sketches")?.make(
        "Add",
        vec![c.obj("WorkPlanes")?.item(3)?.as_arg(), false.into()],
    )
}
fn length(c: &Obj, name: &str, mm: f64) -> Result<()> {
    c.obj("Parameters")?.obj("UserParameters")?.make(
        "AddByValue",
        vec![name.into(), (mm / 10.).into(), 11269.into()],
    )?;
    Ok(())
}
pub(crate) fn distance(
    a: &Obj,
    s: &Obj,
    start: &Obj,
    end: &Obj,
    expr: &str,
    vertical: bool,
    xy: [f64; 2],
) -> Result<()> {
    let dim = s.obj("DimensionConstraints")?.make(
        "AddTwoPointDistance",
        vec![
            start.as_arg(),
            end.as_arg(),
            (if vertical { 19202 } else { 19201 }).into(),
            point(a, xy[0], xy[1])?.as_arg(),
            false.into(),
        ],
    )?;
    dim.obj("Parameter")?.set("Expression", expr)
}
pub(crate) fn circle(
    a: &Obj,
    s: &Obj,
    x: f64,
    y: f64,
    diam: f64,
    expr: Option<&str>,
) -> Result<Obj> {
    let circle = s.obj("SketchCircles")?.make(
        "AddByCenterRadius",
        vec![point(a, x, y)?.as_arg(), (diam / 20.).into()],
    )?;
    if let Some(expr) = expr {
        let dim = s.obj("DimensionConstraints")?.make(
            "AddDiameter",
            vec![
                circle.as_arg(),
                point(a, x + diam, y + diam)?.as_arg(),
                false.into(),
            ],
        )?;
        dim.obj("Parameter")?.set("Expression", expr)?;
    }
    circle.obj("CenterSketchPoint")
}
pub(crate) fn ground(s: &Obj, p: &Obj) -> Result<()> {
    s.obj("GeometricConstraints")?
        .call("AddGround", vec![p.as_arg()])?;
    Ok(())
}
fn extrude(c: &Obj, s: &Obj, dist: crate::com::V, dir: i32, op: i32) -> Result<()> {
    let profile = s.obj("Profiles")?.make("AddForSolid", vec![true.into()])?;
    c.obj("Features")?.obj("ExtrudeFeatures")?.make(
        "AddByDistanceExtent",
        vec![profile.as_arg(), dist, dir.into(), op.into()],
    )?;
    Ok(())
}
fn corners(a: &Obj, c: &Obj) -> Result<()> {
    let chain = a
        .obj("TransientObjects")?
        .make("CreateEdgeCollection", vec![])?;
    let edges = c.obj("SurfaceBodies")?.item(1)?.obj("Edges")?;
    for i in 1..=edges.int("Count")? {
        let e = edges.item(i)?;
        if e.int("GeometryType")? != 5123 {
            continue;
        }
        let p = xyz(&e.obj("StartVertex")?.obj("Point")?)?;
        let q = xyz(&e.obj("StopVertex")?.obj("Point")?)?;
        if (p[0] - q[0]).abs() + (p[1] - q[1]).abs() < 1e-6
            && (p[2] - q[2]).abs() > 1e-6
            && e.obj("Faces")?.int("Count")? == 2
        {
            // The cylindrical seam of a hole is not an outside corner.
            let faces = e.obj("Faces")?;
            if faces.item(1)?.int("SurfaceType")? == 5890
                && faces.item(2)?.int("SurfaceType")? == 5890
            {
                chain.call("Add", vec![e.as_arg()])?;
            }
        }
    }
    ensure!(
        chain.int("Count")? == 4,
        "Expected four vertical corner edges"
    );
    c.obj("Features")?
        .obj("FilletFeatures")?
        .make("AddSimple", vec![chain.as_arg(), "MCP_Radius".into()])?;
    Ok(())
}
pub fn plate(a: &Obj, p: Plate, sheet: bool) -> Result<Value> {
    let plan = p.plan()?;
    let d = if sheet {
        new_metal_doc(a)?
    } else {
        new_doc(a, PART)?
    };
    let d = typed(d)?;
    cleanup_new(true, &d, || {
        transaction(a, &d, "MCP plate", || {
            let mut c = d.obj("ComponentDefinition")?;
            if sheet {
                c = c.interface(crate::com::Dispatch::SheetDefinition)?;
            }
            let (l, w) = (p.length_mm, p.width_mm);
            for (name, n) in [
                ("MCP_Length", l),
                ("MCP_Width", w),
                ("MCP_Thickness", p.thickness_mm),
            ] {
                length(&c, name, n)?;
            }
            let s = sketch(&c)?;
            let lines = s.obj("SketchLines")?;
            lines.call(
                "AddAsTwoPointRectangle",
                vec![point(a, 0., 0.)?.as_arg(), point(a, l, w)?.as_arg()],
            )?;
            let mut origin = None;
            let mut opposite = None;
            for i in 1..=4 {
                let line = lines.item(i)?;
                for key in ["StartSketchPoint", "EndSketchPoint"] {
                    let pt = line.obj(key)?;
                    let g = pt.obj("Geometry")?;
                    let (x, y) = (g.number("X")? * 10., g.number("Y")? * 10.);
                    if x.abs() + y.abs() < 1e-6 {
                        origin = Some(pt);
                    } else if (x - l).abs() + (y - w).abs() < 1e-6 {
                        opposite = Some(pt);
                    }
                }
            }
            let start = origin.context("Origin not found")?;
            let end = opposite.context("Corner not found")?;
            ground(&s, &start)?;
            distance(a, &s, &start, &end, "MCP_Length", false, [l / 2., -5.])?;
            distance(a, &s, &start, &end, "MCP_Width", true, [-5., w / 2.])?;
            if let (Some(dia), Some(edge)) = (p.hole_diameter_mm, p.edge_mm) {
                length(&c, "MCP_Hole", dia)?;
                length(&c, "MCP_Edge", edge)?;
                for [x, y] in p.centers()? {
                    let center = circle(a, &s, x, y, dia, Some("MCP_Hole"))?;
                    distance(
                        a,
                        &s,
                        &start,
                        &center,
                        if x > l / 2. {
                            "MCP_Length - MCP_Edge"
                        } else {
                            "MCP_Edge"
                        },
                        false,
                        [x / 2., y + 2.],
                    )?;
                    distance(
                        a,
                        &s,
                        &start,
                        &center,
                        if y > w / 2. {
                            "MCP_Width - MCP_Edge"
                        } else {
                            "MCP_Edge"
                        },
                        true,
                        [x + 2., y / 2.],
                    )?;
                }
            }
            if sheet {
                c.set("UseSheetMetalStyleThickness", false)?;
                c.obj("Thickness")?.set("Expression", "MCP_Thickness")?;
                let faces = c
                    .obj("Features")?
                    .interface(crate::com::Dispatch::SheetFeatures)?
                    .obj("FaceFeatures")?;
                let profile = s.obj("Profiles")?.make("AddForSolid", vec![true.into()])?;
                let def = faces.make("CreateFaceFeatureDefinition", vec![profile.as_arg()])?;
                faces.make("Add", vec![def.as_arg()])?;
            } else {
                extrude(&c, &s, "MCP_Thickness".into(), 20993, 20481)?;
            }
            if let Some(r) = p.corner_radius_mm {
                length(&c, "MCP_Radius", r)?;
                corners(a, &c)?;
            }
            Ok(plan)
        })
    })
}
pub fn cylinder(a: &Obj, p: Cylinder) -> Result<Value> {
    p.validate()?;
    let d = new_doc(a, PART)?;
    cleanup_new(true, &d, || {
        transaction(a, &d, "MCP cylinder", || {
            let c = d.obj("ComponentDefinition")?;
            length(&c, "MCP_Diameter", p.diameter_mm)?;
            length(&c, "MCP_Height", p.height_mm)?;
            let s = sketch(&c)?;
            let center = circle(a, &s, 0., 0., p.diameter_mm, Some("MCP_Diameter"))?;
            ground(&s, &center)?;
            if let Some(b) = p.bore_mm {
                length(&c, "MCP_Bore", b)?;
                let p = circle(a, &s, 0., 0., b, Some("MCP_Bore"))?;
                ground(&s, &p)?;
            }
            extrude(&c, &s, "MCP_Height".into(), 20993, 20481)?;
            Ok(json!({"diameter_mm":p.diameter_mm,"height_mm":p.height_mm}))
        })
    })
}
pub fn feature(a: &Obj, p: Feature) -> Result<Value> {
    positive(p.diameter_mm)?;
    positive(p.depth_mm.abs())?;
    let d = target(a, &p.document_id, &[PART])?;
    transaction(a, &d, "MCP circular extrusion", || {
        let c = d.obj("ComponentDefinition")?;
        let s = sketch(&c)?;
        circle(a, &s, p.x_mm, p.y_mm, p.diameter_mm, None)?;
        extrude(
            &c,
            &s,
            (p.depth_mm.abs() / 10.).into(),
            if p.depth_mm > 0. { 20993 } else { 20994 },
            match p.operation {
                Operation::Join => 20481,
                Operation::Cut => 20482,
            },
        )?;
        Ok(json!({"features":c.obj("Features")?.int("Count")?}))
    })
}
fn metal(a: &Obj, key: &str) -> Result<(Obj, Obj)> {
    let d = target(a, key, &[PART])?;
    ensure!(
        d.text("SubType")?.eq_ignore_ascii_case(SHEET),
        "Requires a sheet metal part"
    );
    let c = d.obj("ComponentDefinition")?;
    Ok((d, c.interface(crate::com::Dispatch::SheetDefinition)?))
}
pub fn unfold(a: &Obj, p: Target) -> Result<Value> {
    let (d, c) = metal(a, &p.document_id)?;
    transaction(a, &d, "MCP flat pattern", || {
        if !c.flag("HasFlatPattern")? {
            c.call("Unfold", vec![])?;
            c.obj("FlatPattern")?.call("ExitEdit", vec![])?;
        }
        let f = c.obj("FlatPattern")?;
        Ok(json!({"length_mm":f.number("Length")?*10.,"width_mm":f.number("Width")?*10.}))
    })
}
pub fn edges(a: &Obj, p: Page) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let edges = d
        .obj("ComponentDefinition")?
        .obj("SurfaceBodies")?
        .item(1)?
        .obj("Edges")?;
    let mut rows = vec![];
    let count = edges.int("Count")? as u32;
    let start = p.offset.unwrap_or(0).min(count);
    for i in start..(start + 100).min(count) {
        let e = edges.item((i + 1) as i32)?;
        if e.int("GeometryType")? == 5123 {
            rows.push(json!({"index":i+1,"start_mm":xyz(&e.obj("StartVertex")?.obj("Point")?)?,"end_mm":xyz(&e.obj("StopVertex")?.obj("Point")?)?}));
        }
    }
    Ok(json!({"total_edges":count,"linear_edges":rows}))
}
request!(Flange {
    document_id: String,
    edge_index: i32,
    height_mm: f64,
    angle_deg: f64
});
pub fn flange(a: &Obj, p: Flange) -> Result<Value> {
    positive(p.height_mm)?;
    ensure!(
        p.edge_index > 0 && (0.1..179.9).contains(&p.angle_deg),
        "Invalid angle or edge"
    );
    let (d, c) = metal(a, &p.document_id)?;
    transaction(a, &d, "MCP flange", || {
        let e = c
            .obj("SurfaceBodies")?
            .item(1)?
            .obj("Edges")?
            .item(p.edge_index)?;
        ensure!(e.int("GeometryType")? == 5123, "Select a linear edge");
        let edges = a
            .obj("TransientObjects")?
            .make("CreateEdgeCollection", vec![])?;
        edges.call("Add", vec![e.as_arg()])?;
        let f = c
            .obj("Features")?
            .interface(crate::com::Dispatch::SheetFeatures)?
            .obj("FlangeFeatures")?;
        let def = f.make(
            "CreateFlangeDefinition",
            vec![
                edges.as_arg(),
                p.angle_deg.to_radians().into(),
                (p.height_mm / 10.).into(),
            ],
        )?;
        Ok(json!({"feature":f.make("Add",vec![def.as_arg()])?.text("Name")?}))
    })
}

request!(MetalStyle{document_id:String,expected_style:String,style:String,thickness_mm:Option<f64>});
pub fn sheet_rules(a: &Obj, p: Target) -> Result<Value> {
    let (_, c) = metal(a, &p.document_id)?;
    let styles = c.obj("SheetMetalStyles")?;
    let mut names = vec![];
    for i in 1..=styles.int("Count")?.min(500) {
        names.push(styles.item(i)?.text("Name")?);
    }
    Ok(
        json!({"style":c.obj("ActiveSheetMetalStyle")?.text("Name")?,"styles":names,
    "style_count":styles.int("Count")?,"uses_rule_thickness":c.flag("UseSheetMetalStyleThickness")?,
    "thickness_mm":c.obj("Thickness")?.number("Value")?*10.,"radius_mm":c.obj("BendRadius")?.number("Value")?*10.,
    "unfold_method":c.obj("UnfoldMethod")?.text("Name")?,"has_flat_pattern":c.flag("HasFlatPattern")?,"bends":c.obj("Bends")?.int("Count")?}),
    )
}
pub fn sheet_style(a: &Obj, p: MetalStyle) -> Result<Value> {
    let (d, c) = metal(a, &p.document_id)?;
    ensure!(
        c.obj("ActiveSheetMetalStyle")?.text("Name")? == p.expected_style,
        "Rule changed. Inspect sheet rules again"
    );
    let style = c.obj("SheetMetalStyles")?.item(p.style.as_str())?;
    if let Some(t) = p.thickness_mm {
        positive(t)?
    }
    transaction(a, &d, "MCP sheet rule", || {
        style.call("Activate", vec![])?;
        c.set("UseSheetMetalStyleThickness", p.thickness_mm.is_none())?;
        if let Some(t) = p.thickness_mm {
            c.obj("Thickness")?.set("Value", t / 10.)?;
        }
        ensure!(
            c.obj("ActiveSheetMetalStyle")?.text("Name")? == p.style,
            "Rule did not activate"
        );
        Ok(json!({"style":p.style,"thickness_mm":c.obj("Thickness")?.number("Value")?*10.}))
    })
}
pub fn bends(a: &Obj, p: Page) -> Result<Value> {
    let (_, c) = metal(a, &p.document_id)?;
    ensure!(c.flag("HasFlatPattern")?, "Create flat pattern first");
    let f = c.obj("FlatPattern")?;
    let bends = f.obj("FlatBendResults")?;
    let n = bends.int("Count")? as u32;
    let start = p.offset.unwrap_or(0).min(n);
    let stop = (start + 100).min(n);
    let mut rows = vec![];
    for i in start + 1..=stop {
        let b = bends.item(i as i32)?;
        let edge = b.obj("Edge")?;
        let [order, source] = b.bend_order()?;
        rows.push(json!({"index":i,"order":order,"order_source":source,"k_factor":b.number("kFactor").ok(),"id":b.text("InternalName")?,"angle_deg":b.number("Angle")?.to_degrees(),
   "radius_mm":b.number("InnerRadius")?*10.,"up":b.flag("IsDirectionUp")?,"bottom":b.flag("IsOnBottomFace")?,
   "start_mm":xyz(&edge.obj("StartVertex")?.obj("Point")?)?,"end_mm":xyz(&edge.obj("StopVertex")?.obj("Point")?)?}));
    }
    Ok(
        json!({"total_results":n,"rows":rows,"next_offset":(stop<n).then_some(stop),"length_mm":f.number("Length")?*10.,"width_mm":f.number("Width")?*10.,"scope":"Bend results can include both top and bottom sides of a physical bend."}),
    )
}

request!(BendOrder{document_id:String,index:i32,id:String,expected_order:i32,new_order:i32,allow_duplicate:Option<bool>});
pub fn set_bend_order(a: &Obj, p: BendOrder) -> Result<Value> {
    let (d, c) = metal(a, &p.document_id)?;
    ensure!(
        p.index > 0 && p.new_order > 0,
        "Index and new order must be positive"
    );
    ensure!(c.flag("HasFlatPattern")?, "Create flat pattern first");
    let f = c.obj("FlatPattern")?;
    let b = f.obj("FlatBendResults")?.item(p.index)?;
    ensure!(
        b.text("InternalName")? == p.id && b.bend_order()?[0] == p.expected_order,
        "Bend changed. Inspect flat_bends again"
    );
    transaction(a, &d, "MCP bend order", || {
        b.call(
            "SetBendOrder",
            vec![
                p.new_order.into(),
                p.allow_duplicate.unwrap_or(false).into(),
            ],
        )?;
        let [order, source] = b.bend_order()?;
        ensure!(
            order == p.new_order && b.text("InternalName")? == p.id,
            "Bend order verification failed"
        );
        Ok(json!({"id":p.id,"order":order,"order_source":source,"previous_order":p.expected_order}))
    })
}
pub fn model_bends(a: &Obj, p: Page) -> Result<Value> {
    let (_, c) = metal(a, &p.document_id)?;
    let all = c.obj("Bends")?;
    let total = all.int("Count")? as u32;
    let start = p.offset.unwrap_or(0).min(total);
    let end = total.min(start + 50);
    let mut rows = vec![];
    for i in start + 1..=end {
        let b = all.item(i as i32)?;
        let side = |key: &str| -> Result<Value> {
            let faces = b.obj(key)?;
            let n = faces.int("Count")?;
            let mut pts = vec![];
            for j in 1..=n.min(8) {
                pts.push(xyz(&faces.item(j)?.obj("PointOnFace")?)?);
            }
            Ok(json!({"count":n,"points_mm":pts}))
        };
        rows.push(json!({"index":i,"is_flat":b.flag("IsFlat")?,"front":side("FrontFaces")?,"back":side("BackFaces")?}));
    }
    Ok(
        json!({"geometry_version":c.text("ModelGeometryVersion")?,"total":total,"items":rows,"next_offset":(end<total).then_some(end)}),
    )
}
