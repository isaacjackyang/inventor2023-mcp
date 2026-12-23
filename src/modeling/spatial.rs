use super::check::{
    Symbols, chain, coord, distinct, equations, expression, index, indices, vector,
};
use super::*;
choices!(Frame {
    Cartesian,
    Cylindrical,
    Spherical
});
choices!(Projection {
    Along,
    Closest,
    Wrap
});
request!(FitFace{body:i32,face:i32,points_mm:Vec<P3>});
request!(SpaceCurve{name:String,append:Option<bool>,curve:Space});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Space {
    Nurbs(Nurbs3d),
    /// Create one fixed, non-associative spline from 2-64 tangent open splines of the same order, in traversal order. Requires a new sketch.
    JoinSplines {
        path: String,
        segments: Vec<PathSegment3d>,
    },
    Circle {
        center_mm: P3,
        normal: P3,
        diameter_mm: f64,
    },
    ControlSpline {
        /// Control vertices in order. Use closed=true to add the seam automatically.
        points_mm: Vec<P3>,
        closed: Option<bool>,
        construction: Option<bool>,
    },
    Helix {
        axis_start_mm: P3,
        axis_end_mm: P3,
        start_mm: P3,
        pitch_mm: f64,
        turns: f64,
        clockwise: bool,
    },
    Equation {
        frame: Frame,
        x: String,
        y: String,
        z: String,
        min: f64,
        max: f64,
    },
    Intersection {
        first: Boundary,
        second: Boundary,
    },
    IncludeEdges {
        body: i32,
        edges: Vec<i32>,
    },
    /// Include 2D curves such as an ellipse from a named sketch.
    IncludeSketch {
        sketch: String,
        entities: Vec<EntityRef>,
    },
    Project {
        sketch: String,
        entities: Vec<EntityRef>,
        body: i32,
        faces: Vec<i32>,
        method: Projection,
        axis: Option<String>,
    },
    OnFace {
        sections: Vec<FitFace>,
    },
}
fn diameter(a: P3, b: P3, p: P3) -> Result<f64> {
    distinct(a, b)?;
    distinct(a, p)?;
    let v = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let w = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
    let dot = |l: P3, r: P3| l.iter().zip(r).map(|(x, y)| x * y).sum::<f64>();
    let r = dot(w, w).sqrt();
    let d = 2. * r;
    ensure!(
        dot(v, w).abs() <= 1e-8 * dot(v, v).sqrt() * r,
        "Helix start must be on the plane normal to the axis through axis_start_mm"
    );
    positive(d)?;
    Ok(d)
}
impl SpaceCurve {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        use Space::*;
        if self.append.unwrap_or(false) {
            s.needs("path", &self.name)?;
        }
        let cost = match &self.curve {
            Nurbs(n) => n.validate()?,
            JoinSplines { path, segments } => {
                ensure!(
                    !self.append.unwrap_or(false)
                        && (2..=64).contains(&segments.len())
                        && segments.iter().all(|r| matches!(
                            r.kind,
                            SpatialKind::ControlSpline
                                | SpatialKind::FixedSpline
                                | SpatialKind::Spline
                        ) && r
                            .sketch
                            .as_deref()
                            .unwrap_or(path)
                            .to_lowercase()
                            != self.name.to_lowercase()),
                    "Join 2-64 splines into a new sketch"
                );
                PathSegment3d::validate_path(s, path, Some(segments), &mut HashSet::new())?;
                1
            }
            Circle {
                center_mm,
                normal,
                diameter_mm,
            } => {
                coord(*center_mm)?;
                vector(*normal)?;
                positive(*diameter_mm)?;
                1
            }
            ControlSpline {
                points_mm, closed, ..
            } => {
                let (vertices, looped) = control::direct_input(points_mm, *closed)?;
                vertices.len() + usize::from(looped)
            }
            Helix {
                axis_start_mm,
                axis_end_mm,
                start_mm,
                pitch_mm,
                turns,
                ..
            } => {
                diameter(*axis_start_mm, *axis_end_mm, *start_mm)?;
                positive(*pitch_mm)?;
                ensure!(*turns > 0. && *turns <= 1000., "Use up to 1000 turns");
                turns.ceil() as usize
            }
            Equation {
                x, y, z, min, max, ..
            } => {
                equations(&[x, y, z], *min, *max)?;
                1
            }
            Intersection { first, second } => {
                s.boundary(first)?;
                s.boundary(second)?;
                ensure!(
                    !matches!(
                        (first, second),
                        (Boundary::Plane { .. }, Boundary::Plane { .. })
                    ),
                    "Use two_plane_axis for plane intersections"
                );
                1
            }
            IncludeEdges { body, edges } => {
                index(*body)?;
                indices(edges)?;
                edges.len()
            }
            IncludeSketch { sketch, entities }
            | Project {
                sketch, entities, ..
            } => {
                s.needs("sketch", sketch)?;
                if let Project {
                    body,
                    faces,
                    method,
                    axis,
                    ..
                } = &self.curve
                {
                    index(*body)?;
                    indices(faces)?;
                    if let Some(name) = axis {
                        ensure!(*method == Projection::Along, "Use axis only with along");
                        s.needs("axis", name)?;
                    }
                }
                ensure!(
                    entities.iter().all(|e| e.kind != Element::Point),
                    "Curves required"
                );
                planar::selection(entities)?
            }
            OnFace { sections } => {
                ensure!(
                    (1..=64).contains(&sections.len()),
                    "Use 1-64 connected faces"
                );
                let mut n = 0;
                for f in sections {
                    index(f.body)?;
                    index(f.face)?;
                    chain(&f.points_mm, 2)?;
                    n += f.points_mm.len();
                }
                n
            }
        };
        s.budget += cost;
        if self.append.unwrap_or(false) {
            Ok(())
        } else {
            s.add("path", &self.name)
        }
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        use Space::*;
        let sketches = x.c.obj("Sketches3D")?;
        let s = if self.append.unwrap_or(false) {
            sketches.item(self.name.as_str())?
        } else {
            let o = sketches.make("Add", vec![])?;
            o.set("Name", self.name.as_str())?;
            o
        };
        let p = |pt: P3| -> Result<V> { Ok(x.p3(pt)?.as_arg()) };
        let before = s.obj("SketchEntities3D")?.int("Count")?;
        let mut fixed = None;
        let mut control_curve = None;
        let mut joined = None;
        match &self.curve {
            Nurbs(n) => {
                let g = n.create(&x.a.obj("TransientGeometry")?)?;
                let added = s
                    .obj("SketchFixedSplines3D")?
                    .make("Add", vec![g.as_arg()])?;
                fixed = Some((n, added));
            }
            JoinSplines { path, segments } => {
                let sources = segments
                    .iter()
                    .map(|r| r.resolve(x.c, path))
                    .collect::<Result<Vec<_>>>()?;
                let (n, meta) = nurbs::join_splines(&sources)?;
                let g = n.create(&x.a.obj("TransientGeometry")?)?;
                let added = s
                    .obj("SketchFixedSplines3D")?
                    .make("Add", vec![g.as_arg()])?;
                joined = Some((n, added, meta));
            }
            Circle {
                center_mm,
                normal,
                diameter_mm,
            } => {
                s.obj("SketchCircles3D")?.call(
                    "AddByCenterRadius",
                    vec![
                        p(*center_mm)?,
                        x.unit(*normal)?.as_arg(),
                        (diameter_mm / 20.).into(),
                    ],
                )?;
            }
            ControlSpline {
                points_mm,
                closed,
                construction,
            } => {
                let (vertices, looped) = control::direct_input(points_mm, *closed)?;
                let pts = x.collection()?;
                for &v in vertices.iter().chain(looped.then(|| &vertices[0])) {
                    pts.call("Add", vec![p(v)?])?;
                }
                let spline = s
                    .obj("SketchControlPointSplines3D")?
                    .make("Add", vec![pts.as_arg()])?;
                let auxiliary = construction.unwrap_or(false);
                if auxiliary {
                    spline.set("Construction", true)?;
                }
                control_curve = Some((spline, vertices, looped, auxiliary));
            }
            Helix {
                axis_start_mm: a,
                axis_end_mm: b,
                start_mm: o,
                pitch_mm,
                turns,
                clockwise,
            } => {
                let h = s.obj("HelicalCurves")?;
                let def = h.make(
                    "CreateConstantShapeDefinition",
                    vec![
                        115713.into(),
                        p(*a)?,
                        p(*b)?,
                        p(*o)?,
                        (diameter(*a, *b, *o)? / 10.).into(),
                        (pitch_mm / 10.).into(),
                        (*turns).into(),
                    ],
                )?;
                def.set("Clockwise", *clockwise)?;
                h.call("Add", vec![def.as_arg()])?;
            }
            Equation {
                frame,
                x,
                y,
                z,
                min,
                max,
            } => {
                let code = match frame {
                    Frame::Cartesian => 98561,
                    Frame::Cylindrical => 98563,
                    Frame::Spherical => 98564,
                };
                s.obj("SketchEquationCurves3D")?.call(
                    "Add",
                    vec![
                        code.into(),
                        x.as_str().into(),
                        y.as_str().into(),
                        z.as_str().into(),
                        (*min).into(),
                        (*max).into(),
                    ],
                )?;
            }
            Intersection { first, second } => {
                s.obj("IntersectionCurves")?.call(
                    "Add",
                    vec![
                        x.boundary(first)?.0.as_arg(),
                        x.boundary(second)?.0.as_arg(),
                    ],
                )?;
            }
            IncludeEdges { body, edges } => {
                let c = x.body(*body)?.obj("Edges")?;
                for &i in edges {
                    s.call("Include", vec![c.item(i)?.as_arg()])?;
                }
            }
            IncludeSketch { sketch, entities }
            | Project {
                sketch, entities, ..
            } => {
                let src = x.sketch(sketch)?;
                let curves = x.collection()?;
                for r in entities {
                    let e = src.obj(r.kind.collection())?.item(r.index)?;
                    if matches!(self.curve, IncludeSketch { .. }) {
                        s.call("Include", vec![e.as_arg()])?;
                    } else {
                        curves.call("Add", vec![e.as_arg()])?;
                    }
                }
                if let Project {
                    body,
                    faces,
                    method,
                    axis,
                    ..
                } = &self.curve
                {
                    let selected = x.collection()?;
                    let fc = x.body(*body)?.obj("Faces")?;
                    for &i in faces {
                        selected.call("Add", vec![fc.item(i)?.as_arg()])?;
                    }
                    let code = match method {
                        Projection::Along => 117505,
                        Projection::Closest => 117506,
                        Projection::Wrap => 117507,
                    };
                    let mut args = vec![selected.as_arg(), curves.as_arg(), code.into()];
                    if let Some(name) = axis {
                        args.push(x.axis(name)?.as_arg());
                    }
                    s.obj("ProjectToSurfaceCurves")?.call("Add", args)?;
                }
            }
            OnFace { sections } => {
                let transient = x.a.obj("TransientObjects")?;
                let faces = transient.make("CreateNameValueMap", vec![])?;
                let sets = transient.make("CreateNameValueMap", vec![])?;
                for (i, f) in sections.iter().enumerate() {
                    let name = format!("Face{}", i + 1);
                    let face = x.body(f.body)?.obj("Faces")?.item(f.face)?;
                    faces.call("Add", vec![name.as_str().into(), face.as_arg()])?;
                    let pts = x.collection()?;
                    for &v in &f.points_mm {
                        pts.call("Add", vec![p(v)?])?;
                    }
                    sets.call("Add", vec![name.as_str().into(), pts.as_arg()])?;
                }
                s.obj("OnFaceCurves")?
                    .call("Add", vec![faces.as_arg(), sets.as_arg()])?;
            }
        }
        s.call("Solve", vec![])?;
        let after = s.obj("SketchEntities3D")?.int("Count")?;
        ensure!(after > before, "No 3D geometry created");
        let mut report = json!({"path":self.name,"entities":after,"added":after-before});
        if let Some((o, vertices, closed, construction)) = control_curve {
            report["control_spline"] = control::verify_direct(&o, vertices, closed, construction)?;
        }
        if let Some((curve, spline)) = fixed {
            report["nurbs"] = curve.verify(&spline.obj("Geometry")?)?;
        }
        if let Some((curve, added, meta)) = joined {
            let data = curve.verify(&added.obj("Geometry")?)?;
            let length = meta["source_length_mm"]
                .as_f64()
                .context("Missing input length")?;
            let actual = data["length_mm"]
                .as_f64()
                .context("Missing output length")?;
            ensure!(
                (actual - length).abs() <= 1e-5 + length * 1e-6,
                "Joined length changed"
            );
            report["nurbs"] = data;
            report["join"] = meta;
        }
        Ok(report)
    }
}

choices!(SpatialKind {
    Line,
    Arc,
    Circle,
    Ellipse,
    EllipticalArc,
    Point,
    Spline,
    ControlSpline,
    Equation,
    FixedSpline
});
impl SpatialKind {
    fn group(self) -> &'static str {
        match self {
            Self::Line => "SketchLines3D",
            Self::Arc => "SketchArcs3D",
            Self::Circle => "SketchCircles3D",
            Self::Ellipse => "SketchEllipses3D",
            Self::EllipticalArc => "SketchEllipticalArcs3D",
            Self::Point => "SketchPoints3D",
            Self::Spline => "SketchSplines3D",
            Self::ControlSpline => "SketchControlPointSplines3D",
            Self::Equation => "SketchEquationCurves3D",
            Self::FixedSpline => "SketchFixedSplines3D",
        }
    }
}
request!(SpaceInfo{document_id:String,path:String,kind:SpatialKind,offset:Option<u32>});
pub fn space_info(a: &Obj, p: SpaceInfo) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let s = c.obj("Sketches3D")?.item(p.path.as_str())?;
    let mut out = inspect::page(&s.obj(p.kind.group())?, p.offset, |e| {
        let pt = |name: &str| {
            e.obj(name)
                .and_then(|p| p.obj("Geometry"))
                .and_then(|p| xyz(&p))
                .ok()
        };
        let mut v = json!({"type":e.int("Type")?,"constraint_status":e.int("ConstraintStatus").ok(),"start_mm":pt("StartSketchPoint"),"end_mm":pt("EndSketchPoint"),"center_mm":pt("CenterSketchPoint"),"control_points":e.int("ControlPointCount").ok(),"fit_points":e.int("FitPointCount").ok(),"radius_mm":e.number("Radius").ok().map(|r|r*10.)});
        if matches!(p.kind, SpatialKind::Circle | SpatialKind::Arc) {
            v["center_mm"] = json!(xyz(&e.obj("CenterPoint")?)?);
            let g = e.obj("Geometry")?;
            v["normal"] = json!(inspect::vector(&g.obj("Normal")?)?);
            if p.kind == SpatialKind::Arc {
                v["sweep_deg"] = json!(g.number("SweepAngle")?.to_degrees());
            }
        }
        if matches!(p.kind, SpatialKind::Ellipse | SpatialKind::EllipticalArc) {
            v["center_mm"] = json!(xyz(&e.obj("CenterPoint")?)?);
            v["major_axis"] = json!(inspect::vector(&e.obj("MajorAxisVector")?)?);
            v["major_radius_mm"] = json!(10. * e.number("MajorRadius")?);
            v["minor_radius_mm"] = json!(10. * e.number("MinorRadius")?);
            let g = e.obj("Geometry")?;
            if p.kind == SpatialKind::EllipticalArc {
                v["length_mm"] = json!(10. * e.number("Length")?);
                v["normal"] = json!(cage::cross(
                    inspect::vector(&g.obj("MajorAxis")?)?,
                    inspect::vector(&g.obj("MinorAxis")?)?
                ));
                v["sweep_parameter_deg"] = json!(e.number("SweepAngle")?.to_degrees());
            } else {
                v["normal"] = json!(inspect::vector(&g.obj("Normal")?)?);
            }
        }
        if p.kind == SpatialKind::Spline {
            v["method"] = json!(FitMethod::read(e)?);
            v["length_mm"] = json!(e.number("Length")? * 10.);
            v["closed"] = json!(e.flag("Closed")?);
            v["construction"] = json!(e.flag("Construction")?);
            let n = e.int("FitPointCount")?;
            let mut pts = Vec::new();
            for i in 1..=n.min(65) {
                let pt = e.indexed("FitPoint", i)?;
                pts.push(json!({"index":i,"point_mm":xyz(&pt.obj("Geometry")?)?,
                    "handle_active":bool::try_from(&e.call("GetHandleStatus",vec![pt.as_arg()])?)?}));
            }
            v["fit_details"] = json!(pts);
            v["fit_details_truncated"] = json!(n > 65);
            let eval = e.obj("Geometry")?.obj("Evaluator")?;
            let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
            let tangent = |t| eval.curve_value(t, true).and_then(select::unit).ok();
            v["start_tangent"] = json!(tangent(lo));
            v["end_tangent"] = json!(tangent(hi));
        }
        if p.kind == SpatialKind::ControlSpline {
            let details = control::geometry(e)?;
            v.as_object_mut()
                .unwrap()
                .extend(details.as_object().unwrap().clone());
            let n = e.int("ControlPointCount")?;
            let pts = (1..=n.min(65))
                .map(|i| xyz(&e.indexed("ControlPoint", i)?.obj("Geometry")?))
                .collect::<Result<Vec<_>>>()?;
            v["control_points_mm"] = json!(pts);
            v["control_points_truncated"] = json!(n > 65);
        }
        if p.kind == SpatialKind::Point {
            v["point_mm"] = json!(xyz(&e.obj("Geometry")?)?);
        }
        Ok(v)
    })?;
    out["geometry_version"] = json!(c.text("ModelGeometryVersion")?);
    out["health"] = json!(s.int("HealthStatus")?);
    Ok(out)
}
/// A curve selected for a 3D path. An omitted sketch uses the path's default sketch.
#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PathSegment3d {
    pub(super) sketch: Option<String>,
    pub(super) kind: SpatialKind,
    pub(super) index: i32,
}

impl PathSegment3d {
    pub(super) fn validate_path(
        s: &mut Symbols,
        default: &str,
        segments: Option<&[Self]>,
        seen: &mut HashSet<(String, u8, i32)>,
    ) -> Result<()> {
        s.needs("path", default)?;
        let Some(parts) = segments else { return Ok(()) };
        ensure!(
            (1..=256).contains(&parts.len()),
            "Specify 1-256 path segments"
        );
        for r in parts {
            index(r.index)?;
            if let Some(name) = &r.sketch {
                s.needs("path", name)?;
            }
            let key = r.sketch.as_deref().unwrap_or(default).to_lowercase();
            ensure!(
                r.kind != SpatialKind::Point && seen.insert((key, r.kind as u8, r.index)),
                "Invalid or repeated path segment"
            );
        }
        s.budget += parts.len();
        Ok(())
    }

    fn resolve(&self, c: &Obj, default: &str) -> Result<Obj> {
        let name = self.sketch.as_deref().unwrap_or(default);
        let sketch = c.obj("Sketches3D")?.item(name)?;
        sketch.obj(self.kind.group())?.item(self.index)
    }

    pub(super) fn verify_selection(
        c: &Obj,
        name: &str,
        segments: &[Self],
        path: &Obj,
    ) -> Result<()> {
        let expected = segments
            .iter()
            .map(|s| s.resolve(c, name))
            .collect::<Result<Vec<_>>>()?;
        Self::verify(path, &expected)
    }

    fn verify(path: &Obj, expected: &[Obj]) -> Result<()> {
        ensure!(
            path.int("Count")? as usize == expected.len(),
            "Specified 3D path count changed"
        );
        for (i, curve) in expected.iter().enumerate() {
            let node = path.item(i as i32 + 1)?;
            ensure!(
                node.obj("SketchEntity")?.same(curve)?,
                "Specified 3D path changed curve or order at segment {}",
                i + 1
            );
        }
        Ok(())
    }
}

request!(SpaceRef {
    kind: SpatialKind,
    index: i32
});
impl SpaceRef {
    pub(super) fn get(&self, s: &Obj) -> Result<Obj> {
        s.obj(self.kind.group())?.item(self.index)
    }
}
choices!(SpatialRelation {
    Ground,
    Parallel,
    Perpendicular,
    Collinear,
    Equal,
    Tangent,
    Smooth,
    Coincident,
    Midpoint,
    AlongX,
    AlongY,
    AlongZ,
    ParallelXy,
    ParallelXz,
    ParallelYz,
    Angle,
    Distance,
    Length,
    Radius,
    SplineLength
});
request!(SpaceConstraint{path:String,relation:SpatialRelation,first:SpaceRef,second:Option<SpaceRef>,parameter:Option<String>,expression:Option<String>});
impl SpaceConstraint {
    fn method(&self) -> (&'static str, bool, bool) {
        use SpatialRelation::*;
        match self.relation {
            Ground => ("AddGround", false, false),
            Parallel => ("AddParallel", true, false),
            Perpendicular => ("AddPerpendicular", true, false),
            Collinear => ("AddCollinear", true, false),
            Equal => ("AddEqual", true, false),
            Tangent => ("AddTangent", true, false),
            Smooth => ("AddSmooth", true, false),
            Coincident => ("AddCoincident", true, false),
            Midpoint => ("AddMidpoint", true, false),
            AlongX => ("AddParallelToXAxis", false, false),
            AlongY => ("AddParallelToYAxis", false, false),
            AlongZ => ("AddParallelToZAxis", false, false),
            ParallelXy => ("AddParallelToXYPlane", false, false),
            ParallelXz => ("AddParallelToXZPlane", false, false),
            ParallelYz => ("AddParallelToYZPlane", false, false),
            Angle => ("AddTwoLineAngle", true, true),
            Distance => ("AddTwoPointDistance", true, true),
            Length => ("AddLineLength", false, true),
            Radius => ("AddRadius", false, true),
            SplineLength => ("AddSplineLength", false, true),
        }
    }
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        use SpatialKind::*;
        use SpatialRelation::*;
        s.needs("path", &self.path)?;
        index(self.first.index)?;
        let (_, binary, dim) = self.method();
        ensure!(
            self.second.is_some() == binary,
            "Incorrect number of references"
        );
        if let Some(r) = &self.second {
            index(r.index)?;
            ensure!(
                self.first.kind != r.kind || self.first.index != r.index,
                "Repeated entity"
            );
        }
        let pair = (self.first.kind, self.second.as_ref().map(|r| r.kind));
        ensure!(
            match self.relation {
                AlongX | AlongY | AlongZ | Length => pair.0 == Line,
                Angle | Collinear => pair == (Line, Some(Line)),
                Distance => pair == (Point, Some(Point)),
                Midpoint => pair == (Point, Some(Line)),
                Radius => matches!(pair.0, Circle | Arc),
                SplineLength if pair.0 == ControlSpline => bail!(
                    "Spline length dimensions require a fit-point spline. Use spatial_entities to measure a control spline."
                ),
                SplineLength => pair.0 == Spline,
                _ => true,
            },
            "Incorrect spatial entity type"
        );
        ensure!(
            dim || (self.parameter.is_none() && self.expression.is_none()),
            "Only dimensions accept parameters"
        );
        if let Some(n) = &self.parameter {
            s.add("parameter", n)?;
        }
        if let Some(e) = &self.expression {
            expression(e)?;
        }
        Ok(())
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let s = x.c.obj("Sketches3D")?.item(self.path.as_str())?;
        let (method, _, dim) = self.method();
        let mut args = vec![self.first.get(&s)?.as_arg()];
        if let Some(r) = &self.second {
            args.push(r.get(&s)?.as_arg());
        }
        let mut v = json!({"path":self.path,"method":method});
        if dim {
            let p = s
                .obj("DimensionConstraints3D")?
                .make(method, args)?
                .obj("Parameter")?;
            if let Some(n) = &self.parameter {
                p.set("Name", n.as_str())?;
            }
            if let Some(e) = &self.expression {
                p.set("Expression", e.as_str())?;
            }
            v["parameter"] = json!(p.text("Name")?);
            v["expression"] = json!(p.text("Expression")?);
        } else {
            s.obj("GeometricConstraints3D")?.call(method, args)?;
        }
        s.call("Solve", vec![])?;
        Ok(v)
    }
}

request!(SplineEdit{path:String,spline:SpaceRef,point:Option<i32>,move_to_mm:Option<P3>,tangent:Option<P3>,weight:Option<f64>,curvature_display:Option<bool>});
impl SplineEdit {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        s.needs("path", &self.path)?;
        index(self.spline.index)?;
        let fit = self.spline.kind == SpatialKind::Spline;
        ensure!(
            fit || self.spline.kind == SpatialKind::ControlSpline,
            "Choose a spline"
        );
        ensure!(
            self.point.is_some() == (self.move_to_mm.is_some() || self.tangent.is_some()),
            "Point required for a move or tangent"
        );
        ensure!(
            self.point.is_some() || self.curvature_display.is_some(),
            "No spline edit"
        );
        if let Some(i) = self.point {
            index(i)?;
        }
        if let Some(p) = self.move_to_mm {
            coord(p)?;
        }
        if let Some(v) = self.tangent {
            ensure!(fit, "Tangents require a fit spline");
            vector(v)?;
        }
        if let Some(w) = self.weight {
            ensure!(
                self.tangent.is_some() && w > 0. && w <= 1e5,
                "Invalid tangent weight"
            );
        }
        Ok(())
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let s = x.c.obj("Sketches3D")?.item(self.path.as_str())?;
        let curve = self.spline.get(&s)?;
        let original = if self.spline.kind == SpatialKind::ControlSpline {
            Some(control::Polygon::read(&curve, 4096)?)
        } else {
            None
        };
        if let Some(i) = self.point {
            let pt = curve.indexed(
                if self.spline.kind == SpatialKind::Spline {
                    "FitPoint"
                } else {
                    "ControlPoint"
                },
                i,
            )?;
            if let Some(p) = self.move_to_mm {
                pt.call("MoveTo", vec![x.p3(p)?.as_arg()])?;
            }
            if let Some(v) = self.tangent {
                curve.call("SetHandleStatus", vec![pt.as_arg(), true.into()])?;
                let h = curve.make("GetHandle", vec![pt.as_arg()])?;
                h.set_ref("Tangent", &x.unit(v)?)?;
                if let Some(w) = self.weight {
                    h.set("Weight", w)?;
                }
            }
        }
        if let Some(show) = self.curvature_display {
            curve.set("CurvatureDisplay", show)?;
        }
        s.call("Solve", vec![])?;
        let mut result =
            json!({"path":self.path,"curvature_display":curve.flag("CurvatureDisplay")?});
        if let Some(before) = original {
            let now = control::Polygon::read(&curve, 4096)?;
            ensure!(
                now.closed == before.closed
                    && now.construction == before.construction
                    && now.points.len() == before.points.len(),
                "Control polygon changed during edit"
            );
            for (a, b) in before.points.iter().zip(&now.points) {
                ensure!(a.same(b)?, "Control point connections changed during edit");
            }
            if let (Some(i), Some(target)) = (self.point, self.move_to_mm) {
                let actual = xyz(&curve.indexed("ControlPoint", i)?.obj("Geometry")?)?;
                ensure!(
                    select::distance(actual, target) <= 1e-5,
                    "Solver did not move control point {i} to its target"
                );
                result["point_mm"] = json!(actual);
            }
            result["control_spline"] = control::geometry(&curve)?;
        }
        Ok(result)
    }
}
impl Ctx<'_> {
    pub(super) fn spatial_path(
        &self,
        name: &str,
        refs: &Option<Vec<PathSegment3d>>,
    ) -> Result<Obj> {
        let s = self.c.obj("Sketches3D")?.item(name)?;
        let features = self.features()?;
        if let Some(segments) = refs {
            let list = self.collection()?;
            let mut sources = Vec::with_capacity(segments.len());
            for r in segments {
                let entity = r.resolve(self.c, name)?;
                list.call("Add", vec![entity.as_arg()])?;
                sources.push(entity);
            }
            let path = features.make("CreateSpecifiedPath", vec![list.as_arg()])?;
            PathSegment3d::verify(&path, &sources)?;
            return Ok(path);
        }
        for coll in [
            "HelicalCurves",
            "OnFaceCurves",
            "IntersectionCurves",
            "ProjectToSurfaceCurves",
        ] {
            let curves = s.obj(coll)?;
            if curves.int("Count")? > 0 {
                let seed = curves.item(1)?.obj("SketchEntities")?.item(1)?;
                return features.make("CreatePath", vec![seed.as_arg()]);
            }
        }
        for kind in [
            SpatialKind::Line,
            SpatialKind::Arc,
            SpatialKind::Spline,
            SpatialKind::ControlSpline,
            SpatialKind::Equation,
            SpatialKind::FixedSpline,
            SpatialKind::Circle,
            SpatialKind::Ellipse,
            SpatialKind::EllipticalArc,
        ] {
            let curves = s.obj(kind.group())?;
            for i in 1..=curves.int("Count")? {
                let seed = curves.item(i)?;
                if seed.flag("Construction")?
                    || (kind == SpatialKind::Line && control::is_polygon_side(&seed)?)
                {
                    continue;
                }
                return features.make("CreatePath", vec![seed.as_arg()]);
            }
        }
        bail!("No non-construction 3D path found")
    }
}
