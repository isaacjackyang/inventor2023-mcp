//! Shared native curve descriptions for saved IPT edges and transient section wires.
use super::*;
use cage::mul;
use select::{norm, unit};
request!(EdgeCurve {
    source: Source,
    body: i32,
    edge: i32
});
request!(SectionCurves{document_id:String,geometry_version:Option<String>,body:i32,point_mm:P3,normal:P3,offset:Option<usize>});
fn describe(e: &Obj) -> Result<Value> {
    let eval = e.obj("Evaluator")?;
    let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
    let length = eval.length_mm(lo, hi)?;
    let g = e.obj("Geometry")?;
    let center = || xyz(&g.obj("Center")?);
    let axis = |key: &str| inspect::vector(&g.obj(key)?);
    let code = e.int("GeometryType")?;
    let data = match code {
        5122 | 5123 => json!({"kind":"line"}),
        5124 | 5125 => {
            let mut r = json!({"kind":if code==5124{"circle"}else{"arc"},"center_mm":center()?,"radius_mm":g.number("Radius")?*10.,"normal":axis("Normal")?});
            if code == 5125 {
                r["reference_axis"] = json!(axis("ReferenceVector")?);
                r["start_deg"] = json!(g.number("StartAngle")?.to_degrees());
                r["sweep_deg"] = json!(g.number("SweepAngle")?.to_degrees());
            }
            r
        }
        5126 => {
            let major = axis("MajorAxisVector")?;
            let radius = norm(major) * 10.;
            json!({"kind":"ellipse","center_mm":center()?,"normal":axis("Normal")?,
            "major_axis":unit(major)?,"major_radius_mm":radius,"minor_radius_mm":radius*g.number("MinorMajorRatio")?})
        }
        5127 => {
            json!({"kind":"elliptical_arc","center_mm":center()?,"major_axis":axis("MajorAxis")?,"minor_axis":axis("MinorAxis")?,
            "major_radius_mm":g.number("MajorRadius")?*10.,"minor_radius_mm":g.number("MinorRadius")?*10.,
            "start_deg":g.number("StartAngle")?.to_degrees(),"sweep_deg":g.number("SweepAngle")?.to_degrees()})
        }
        5128 => {
            let s = g.spline_data()?;
            let [u, v] = g.obj("Evaluator")?.out_numbers::<2>("GetParamExtents")?;
            // Edge parameters can be negated relative to the NURBS knot domain.
            let domain = if e.flag("IsParamReversed")? {
                [v, u]
            } else {
                [u, v]
            };
            json!({"kind":"bspline","parameters_start_end":domain,"order":s.order,"poles_mm":s.poles_mm,"knots":s.knots,"weights":s.weights,
            "periodic":s.periodic,"closed":s.closed,"planar":s.planar})
        }
        _ => bail!("Unsupported native curve type {code}"),
    };
    let reversed = e.flag("IsParamReversed")?;
    let start = eval.curve_value(lo, false)?;
    let end = eval.curve_value(hi, false)?;
    Ok(
        json!({"curve":data,"length_mm":length,"parameter_range":[lo,hi],"edge_reversed":reversed,
    "start_mm":start,"end_mm":end,"mid_parameter_mm":eval.curve_value((lo+hi)*0.5,false)?}),
    )
}
pub fn edge_curve(p: EdgeCurve) -> Result<Value> {
    check::index(p.body)?;
    check::index(p.edge)?;
    p.source.read(|_, _, c| {
        describe(
            &c.obj("SurfaceBodies")?
                .item(p.body)?
                .obj("Edges")?
                .item(p.edge)?,
        )
    })
}
pub fn section_curves(a: &Obj, p: SectionCurves) -> Result<Value> {
    check::coord(p.point_mm)?;
    check::index(p.body)?;
    let n = unit(p.normal)?;
    let d = target(a, &p.document_id, &[PART])?;
    ensure!(!d.flag("RequiresUpdate")?, "Rebuild the model first");
    let c = d.obj("ComponentDefinition")?;
    let version = c.text("ModelGeometryVersion")?;
    ensure!(
        p.geometry_version.as_ref().is_none_or(|v| v == &version),
        "Geometry changed"
    );
    let body = c.obj("SurfaceBodies")?.item(p.body)?;
    let tg = a.obj("TransientGeometry")?;
    let point = tg.make("CreatePoint", mul(p.point_mm, 0.1).map(V::from).to_vec())?;
    let normal = tg.make("CreateVector", n.map(V::from).to_vec())?;
    let plane = tg.make("CreatePlane", vec![point.as_arg(), normal.as_arg()])?;
    let wires = a
        .obj("TransientBRep")?
        .make(
            "CreateIntersectionWithPlane",
            vec![body.as_arg(), plane.as_arg()],
        )
        .context("Could not form native section. Check plane and body")?
        .obj("Wires")?;
    let count = wires.int("Count")?;
    ensure!((0..=10000).contains(&count), "Unexpected wire count");
    let offset = p.offset.unwrap_or(0);
    let mut total = 0usize;
    let mut items = vec![];
    let mut poles = 0usize;
    for i in 1..=count {
        let edges = wires.item(i)?.obj("Edges")?;
        let n = edges.int("Count")? as usize;
        ensure!(n <= 100_000, "Excessive wire size");
        if offset < total + n && items.len() < 32 {
            for j in offset.saturating_sub(total)..n {
                if items.len() >= 32 || poles >= 4096 {
                    break;
                }
                let mut curve = describe(&edges.item((j + 1) as i32)?)?;
                poles += curve["curve"]["poles_mm"].as_array().map_or(0, Vec::len);
                curve["wire"] = json!(i);
                curve["edge"] = json!(j + 1);
                items.push(curve);
            }
        }
        total += n;
    }
    ensure!(
        version == c.text("ModelGeometryVersion")?,
        "Geometry changed during section"
    );
    let end = offset.saturating_add(items.len());
    Ok(
        json!({"geometry_version":version,"normal":n,"point_mm":p.point_mm,"wires":count,"total":total,
    "items":items,"next_offset":(end<total).then_some(end),"scope":"Transient BRep intersection grouped by wire. Edge order is native collection order, not guaranteed traversal order."}),
    )
}
