use super::*;

choices!(Group {
    Bodies,
    Features,
    Sketches,
    Paths,
    Planes,
    Axes,
    Points
});
choices!(Selection { Faces, Edges });
choices!(Measurement { Distance, Angle });
request!(Tree{document_id:String,group:Group,offset:Option<u32>});
request!(Geometry{document_id:String,body:i32,selection:Selection,offset:Option<u32>});
request!(SketchInfo{document_id:String,sketch:String,kind:Element,offset:Option<u32>});
request!(Materials{document_id:String,library:Option<String>,offset:Option<u32>});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Pick {
    Face { body: i32, index: i32 },
    Edge { body: i32, index: i32 },
    Axis { name: String },
    Plane { name: String },
    Point { name: String },
}
request!(Measure{document_id:String,geometry_version:Option<String>,measurement:Measurement,first:Pick,second:Pick});

pub(super) fn page(
    coll: &Obj,
    offset: Option<u32>,
    mut read: impl FnMut(&Obj) -> Result<Value>,
) -> Result<Value> {
    let n = coll.int("Count")?;
    let start = offset.unwrap_or(0).min(n as u32) as i32;
    let end = n.min(start.saturating_add(50));
    let mut items = vec![];
    for i in (start + 1)..=end {
        let mut row = match coll.item(i).and_then(|item| read(&item)) {
            Ok(v) => v,
            Err(e) => json!({"error":format!("{e:#}")}),
        };
        row["index"] = json!(i);
        items.push(row);
    }
    Ok(json!({"total":n,"next_offset":(end<n).then_some(end),"items":items}))
}
pub(super) fn vector(p: &Obj) -> Result<P3> {
    Ok([p.number("X")?, p.number("Y")?, p.number("Z")?])
}
pub(super) fn bounds(b: &Obj) -> Result<Value> {
    Ok(json!({"min":xyz(&b.obj("MinPoint")?)?,"max":xyz(&b.obj("MaxPoint")?)?}))
}
pub(super) fn xy(p: &Obj) -> Result<P2> {
    let g = p.obj("Geometry")?;
    Ok([g.number("X")? * 10., g.number("Y")? * 10.])
}
pub fn tree(a: &Obj, p: Tree) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    use Group::*;
    let kind = match p.group {
        Bodies => "SurfaceBodies",
        Features => "Features",
        Sketches => "Sketches",
        Paths => "Sketches3D",
        Planes => "WorkPlanes",
        Axes => "WorkAxes",
        Points => "WorkPoints",
    };
    let mut out = page(&c.obj(kind)?, p.offset, |it| {
        let name = it.text("Name").ok();
        Ok(match p.group {
            Bodies => {
                json!({"name":name,"solid":it.flag("IsSolid")?,"visible":it.flag("Visible")?,"faces":it.obj("Faces")?.int("Count")?,"edges":it.obj("Edges")?.int("Count")?,"bounds_mm":bounds(&it.obj("PreciseRangeBox").or_else(|_|it.obj("RangeBox"))?)?})
            }
            Features => {
                json!({"name":name,"type":it.int("Type")?,"health":it.int("HealthStatus")?,"suppressed":it.flag("Suppressed")?})
            }
            Sketches | Paths => {
                json!({"name":name,"health":it.int("HealthStatus")?,"consumed":it.flag("Consumed")?,"visible":it.flag("Visible")?})
            }
            Planes => {
                let plane = it.obj("Plane")?;
                json!({"name":name,"origin_mm":xyz(&plane.obj("RootPoint")?)?,"normal":vector(&plane.obj("Normal")?)?})
            }
            Axes => {
                let line = it.obj("Line")?;
                json!({"name":name,"origin_mm":xyz(&line.obj("RootPoint")?)?,"direction":vector(&line.obj("Direction")?)?})
            }
            Points => json!({"name":name,"point_mm":xyz(&it.obj("Point")?)?}),
        })
    })?;
    out["geometry_version"] = json!(c.text("ModelGeometryVersion")?);
    Ok(out)
}
pub(super) fn surface(ty: i32) -> &'static str {
    match ty {
        5890 => "plane",
        5891 => "cylinder",
        5892 => "elliptical_cylinder",
        5893 => "cone",
        5894 => "elliptical_cone",
        5895 => "torus",
        5896 => "sphere",
        5897 => "bspline",
        _ => "other",
    }
}
pub(super) fn edge(e: &Obj) -> Result<Value> {
    let kind = match e.int("GeometryType")? {
        5122 | 5123 => "line",
        5124 => "circle",
        5125 => "arc",
        5126 | 5127 => "ellipse",
        5128 => "bspline",
        _ => "other",
    };
    let mut r =
        json!({"type":kind,"point_mm":xyz(&e.obj("PointOnEdge")?)?,"key":e.int("TransientKey")?});
    for (v, k) in [("StartVertex", "start_mm"), ("StopVertex", "end_mm")] {
        if let Ok(Some(pt)) = e.optional(v) {
            r[k] = json!(xyz(&pt.obj("Point")?)?);
        }
    }
    if matches!(kind, "circle" | "arc") {
        let g = e.obj("Geometry")?;
        r["radius_mm"] = json!(g.number("Radius")? * 10.);
        r["center_mm"] = json!(xyz(&g.obj("Center")?)?);
    }
    Ok(r)
}
pub fn geometry(a: &Obj, p: Geometry) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    geometry_page(&c, p.body, p.selection, p.offset)
}
fn geometry_page(c: &Obj, body: i32, selection: Selection, offset: Option<u32>) -> Result<Value> {
    let b = c.obj("SurfaceBodies")?.item(body)?;
    let mut out = match selection {
        Selection::Edges => page(&b.obj("Edges")?, offset, edge)?,
        Selection::Faces => page(&b.obj("Faces")?, offset, |f| {
            let ty = f.int("SurfaceType")?;
            let ev = f.obj("Evaluator")?;
            let edges = f.obj("Edges")?;
            let mut r = json!({"type":surface(ty),"point_mm":xyz(&f.obj("PointOnFace")?)?,"area_mm2":ev.number("Area")?*100.,
                "bounds_mm":bounds(&ev.obj("RangeBox")?)?,"edge_count":edges.int("Count")?});
            if ty == 5890 {
                r["normal"] = json!(select::normal(f)?);
            }
            if ty == 5891 {
                r["radius_mm"] = json!(f.obj("Geometry")?.number("Radius")? * 10.);
                let mut local = vec![];
                for i in 1..=edges.int("Count")?.min(32) {
                    let e = edges.item(i)?;
                    local.push(json!({"local_edge":i,"key":e.int("TransientKey")?,"point_mm":xyz(&e.obj("PointOnEdge")?)?}));
                }
                r["thread_edges"] = json!(local);
            }
            Ok(r)
        })?,
    };
    out["geometry_version"] = json!(c.text("ModelGeometryVersion")?);
    Ok(out)
}
pub fn sketch_info(a: &Obj, p: SketchInfo) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let s = c.obj("Sketches")?.item(p.sketch.as_str())?;
    let mut out = page(&s.obj(p.kind.collection())?, p.offset, |e| {
        use Element::*;
        let mut v = json!({"construction":e.flag("Construction").ok(),"constraint_status":e.int("ConstraintStatus").ok(),"constraints":e.obj("Constraints").and_then(|x|x.int("Count")).ok()});
        if matches!(p.kind, Line | Arc) {
            v["start_mm"] = json!(xy(&e.obj("StartSketchPoint")?)?);
            v["end_mm"] = json!(xy(&e.obj("EndSketchPoint")?)?);
        }
        if matches!(
            p.kind,
            EllipticalArc | FixedSpline | ControlSpline | Spline | Ellipse | Arc
        ) {
            let g = e.obj("Geometry")?;
            let ev = g.obj("Evaluator")?;
            let [lo, hi] = ev.out_numbers::<2>("GetParamExtents")?;
            v["length_mm"] = json!(ev.length_mm(lo, hi)?);
            v["mid_parameter_mm"] = json!(ev.curve_point2((lo + hi) / 2.)?);
            if matches!(p.kind, EllipticalArc | FixedSpline | ControlSpline | Spline) {
                v["start_mm"] = json!(ev.curve_point2(lo)?);
                v["end_mm"] = json!(ev.curve_point2(hi)?);
            }
        }
        if matches!(p.kind, ControlSpline | Spline) {
            let fit = p.kind == Spline;
            let n = if fit {
                e.int("FitPointCount")?
            } else {
                e.int("ControlPointCount")?
            };
            let mut rows = vec![];
            for i in 1..=n.min(65) {
                let pt = e.indexed(if fit { "FitPoint" } else { "ControlPoint" }, i)?;
                let mut row = json!({"index":i,"point_mm":xy(&pt)?});
                if fit {
                    row["handle_active"] = json!(bool::try_from(
                        &e.call("GetHandleStatus", vec![pt.as_arg()])?
                    )?);
                }
                rows.push(row);
            }
            let ([order, poles, knots], [rational, periodic, closed, _]) =
                e.obj("Geometry")?.spline_header(false)?;
            v["spline_geometry"] = json!({"order":order,"pole_count":poles,"knot_count":knots,
                "periodic":periodic,"closed":closed,"rational":rational});
            v["closed"] = json!(if fit {
                e.flag("Closed")?
            } else {
                e.flag("IsClosed")?
            });
            if fit {
                v["method"] = json!(FitMethod::read(e)?);
            }
            v["vertex_count"] = json!(n);
            v["vertices"] = json!(rows);
            v["vertices_truncated"] = json!(n > 65);
        }
        if matches!(p.kind, Ellipse | EllipticalArc) {
            let axis = e.obj("MajorAxisVector")?;
            v["major_axis"] = json!([axis.number("X")?, axis.number("Y")?]);
            v["major_radius_mm"] = json!(e.number("MajorRadius")? * 10.);
            v["minor_radius_mm"] = json!(e.number("MinorRadius")? * 10.);
        }
        if matches!(p.kind, Arc | Circle | Ellipse | EllipticalArc) {
            v["center_mm"] = json!(xy(&e.obj("CenterSketchPoint")?)?);
        }
        if matches!(p.kind, Circle | Arc) {
            v["radius_mm"] = json!(e.number("Radius")? * 10.);
        }
        if matches!(p.kind, Line | Arc | Circle | Ellipse | EllipticalArc) {
            match planar::trim_geometry(e, p.kind) {
                Ok(g) => v["trim_geometry"] = g,
                Err(err) => v["trim_error"] = json!(format!("{err:#}")),
            }
        }
        if p.kind == Point {
            v["point_mm"] = json!(xy(e)?);
        }
        Ok(v)
    })?;
    let to3 = |x, y| xyz(&s.make("SketchToModelSpace", vec![point(a, x, y)?.as_arg()])?);
    out["frame_mm"] = json!({"origin":to3(0.,0.)?,"x_at_1mm":to3(1.,0.)?,"y_at_1mm":to3(0.,1.)?});
    out["geometry_version"] = json!(c.text("ModelGeometryVersion")?);
    out["status"] = json!(match s.int("ConstraintStatus")? {
        51713 => "fully_constrained",
        51714 => "under_constrained",
        51715 => "over_constrained",
        _ => "unknown",
    });
    out["geometric_constraints"] = json!(s.obj("GeometricConstraints")?.int("Count")?);
    out["dimensions"] = json!(s.obj("DimensionConstraints")?.int("Count")?);
    Ok(out)
}
pub fn measure(a: &Obj, p: Measure) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    if let Some(expected) = p.geometry_version {
        ensure!(
            c.text("ModelGeometryVersion")? == expected,
            "Geometry changed"
        );
    }
    let ctx = Ctx { a, d: &d, c: &c };
    let pick = |v: Pick| -> Result<V> {
        Ok(match v {
            Pick::Face { body, index } => ctx.body(body)?.obj("Faces")?.item(index)?,
            Pick::Edge { body, index } => ctx.body(body)?.obj("Edges")?.item(index)?,
            Pick::Plane { name } => ctx.plane(&name)?,
            Pick::Axis { name } => ctx.axis(&name)?,
            Pick::Point { name } => c.obj("WorkPoints")?.item(name.as_str())?,
        }
        .as_arg())
    };
    let args = vec![pick(p.first)?, pick(p.second)?];
    let tools = a.obj("MeasureTools")?;
    Ok(match p.measurement {
        Measurement::Distance => {
            json!({"distance_mm":f64::try_from(&tools.call("GetMinimumDistance",args)?)?*10.})
        }
        Measurement::Angle => {
            json!({"angle_deg":f64::try_from(&tools.call("GetAngle",args)?)?.to_degrees()})
        }
    })
}
pub fn mass(a: &Obj, p: Target) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    let m = d.obj("ComponentDefinition")?.obj("MassProperties")?;
    m.set("CacheResultsOnCompute", false)?;
    Ok(
        json!({"mass_kg":m.number("Mass")?,"volume_mm3":m.number("Volume")?*1000.,
        "area_mm2":m.number("Area")?*100.,"center_mm":xyz(&m.obj("CenterOfMass")?)?,
        "mass_overridden":m.flag("MassOverridden")?,"volume_overridden":m.flag("VolumeOverridden")?}),
    )
}
pub fn materials(a: &Obj, p: Materials) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let libs = a.obj("AssetLibraries")?;
    let mut names = vec![];
    for i in 1..=libs.int("Count")? {
        names.push(libs.item(i)?.text("DisplayName")?);
    }
    let source = match p.library {
        Some(name) => libs.item(name.as_str())?,
        None => d.clone(),
    };
    let mut out = page(&source.obj("MaterialAssets")?, p.offset, |asset| {
        Ok(json!({"asset":asset.text("Name")?,"display_name":asset.text("DisplayName")?}))
    })?;
    out["libraries"] = json!(names);
    out["current"] = json!(d.obj("ActiveMaterial")?.text("DisplayName")?);
    Ok(out)
}

request!(FileGeometry {
    path:String,
    /// Omit to list all bodies. Provide body and selection together to page through faces or edges.
    body:Option<i32>,selection:Option<Selection>,offset:Option<u32>
});
pub fn file_geometry(p: FileGeometry) -> Result<Value> {
    let path = local(&p.path, &["ipt"])?;
    ensure!(
        p.body.is_some() == p.selection.is_some(),
        "Select both body and selection, or neither"
    );
    let app = Obj::apprentice()?;
    let d = app.make("Open", vec![path.as_str().into()])?;
    let result = (|| -> Result<Value> {
        let c = d.obj("ComponentDefinition")?;
        if let (Some(body), Some(selection)) = (p.body, p.selection) {
            return geometry_page(&c, body, selection, p.offset);
        }
        let mut out = page(&c.obj("SurfaceBodies")?, p.offset, |it| {
            Ok(
                json!({"name":it.text("Name").ok(),"solid":it.flag("IsSolid")?,
                "faces":it.obj("Faces")?.int("Count")?,"edges":it.obj("Edges")?.int("Count")?,
                "bounds_mm":bounds(&it.obj("PreciseRangeBox").or_else(|_|it.obj("RangeBox"))?)?}),
            )
        })?;
        out["geometry_version"] = json!(c.text("ModelGeometryVersion")?);
        Ok(out)
    })();
    d.call("Close", vec![])?;
    result
}
