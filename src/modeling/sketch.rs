use super::*;

impl Ctx<'_> {
    pub(super) fn work(&self, w: &Work) -> Result<Value> {
        let (obj, name) = match w {
            Work::Derived {
                name,
                method,
                refs,
                near_mm,
                redefine,
            } => return self.derived(name, *method, refs, *near_mm, redefine.unwrap_or(false)),
            Work::Point { name, at_mm } => (
                self.c
                    .obj("WorkPoints")?
                    .make("AddFixed", vec![self.p3(*at_mm)?.as_arg()])?,
                name,
            ),
            Work::Axis {
                name,
                origin_mm,
                direction,
            } => (
                self.c.obj("WorkAxes")?.make(
                    "AddFixed",
                    vec![
                        self.p3(*origin_mm)?.as_arg(),
                        self.unit(*direction)?.as_arg(),
                    ],
                )?,
                name,
            ),
            Work::FaceAxis { name, body, face } => (
                self.c.obj("WorkAxes")?.make(
                    "AddByRevolvedFace",
                    vec![self.body(*body)?.obj("Faces")?.item(*face)?.as_arg()],
                )?,
                name,
            ),
            Work::FixedPlane {
                name,
                origin_mm,
                x_direction,
                y_direction,
            } => (
                self.c.obj("WorkPlanes")?.make(
                    "AddFixed",
                    vec![
                        self.p3(*origin_mm)?.as_arg(),
                        self.unit(*x_direction)?.as_arg(),
                        self.unit(*y_direction)?.as_arg(),
                    ],
                )?,
                name,
            ),
            Work::OffsetPlane {
                name,
                plane,
                offset_mm,
            } => (
                self.c.obj("WorkPlanes")?.make(
                    "AddByPlaneAndOffset",
                    vec![self.plane(plane)?.as_arg(), (offset_mm / 10.).into()],
                )?,
                name,
            ),
            Work::AnglePlane {
                name,
                plane,
                axis,
                angle_deg,
            } => (
                self.c.obj("WorkPlanes")?.make(
                    "AddByLinePlaneAndAngle",
                    vec![
                        self.axis(axis)?.as_arg(),
                        self.plane(plane)?.as_arg(),
                        angle_deg.to_radians().into(),
                    ],
                )?,
                name,
            ),
        };
        obj.set("Name", name.as_str())?;
        Ok(json!({"work_geometry":obj.text("Name")?}))
    }
    pub(super) fn start_sketch(
        &self,
        plane: &Option<String>,
        face: &Option<FaceRef>,
    ) -> Result<Obj> {
        let support = if let Some(f) = face {
            let obj = self.body(f.body)?.obj("Faces")?.item(f.face)?;
            ensure!(
                obj.int("SurfaceType")? == 5890,
                "Sketch support must be planar"
            );
            obj
        } else {
            self.plane(plane.as_deref().context("Missing plane")?)?
        };
        self.c
            .obj("Sketches")?
            .make("Add", vec![support.as_arg(), false.into()])
    }
    pub(super) fn draw(&self, p: &Sketch) -> Result<Value> {
        let s = self.start_sketch(&p.plane, &p.face)?;
        s.set("Name", p.name.as_str())?;
        let mut points = std::collections::HashMap::<[i64; 2], Obj>::new();
        // Reuse identical endpoint objects to close a profile without tolerance-based snapping.
        let mut vertex = |xy: P2| -> Result<V> {
            let key = xy.map(|x| (x * 1e9).round() as i64);
            if let Some(v) = points.get(&key) {
                return Ok(v.as_arg());
            }
            let v = s
                .obj("SketchPoints")?
                .make("Add", vec![self.p2(xy)?.as_arg(), false.into()])?;
            points.insert(key, v.clone());
            Ok(v.as_arg())
        };
        let mut fixed = Vec::new();
        let mut ellipse_ends = vec![];
        for (i, e) in p.entities.iter().enumerate() {
            use Entity::*;
            (|| -> Result<()> {
                match e {
                    RegularPolygon {
                        center,
                        vertex: at,
                        sides,
                        inscribed,
                    } => {
                        s.obj("SketchLines")?.call(
                            "AddAsPolygon",
                            vec![
                                (*sides).into(),
                                self.p2(*center)?.as_arg(),
                                self.p2(*at)?.as_arg(),
                                inscribed.unwrap_or(true).into(),
                            ],
                        )?;
                    }
                    EllipticalArc {
                        center,
                        major_radius_mm,
                        minor_radius_mm,
                        rotation_deg,
                        start_deg,
                        sweep_deg,
                    } => {
                        let (sn, cs) = rotation_deg.to_radians().sin_cos();
                        let axis = self
                            .a
                            .obj("TransientGeometry")?
                            .make("CreateUnitVector2d", vec![cs.into(), sn.into()])?;
                        let (start, sweep) = super::ellipse_angles::sketch_angles(
                            *major_radius_mm,
                            *minor_radius_mm,
                            start_deg.to_radians(),
                            sweep_deg.to_radians(),
                        );
                        let item = s.obj("SketchEllipticalArcs")?.make(
                            "Add",
                            vec![
                                self.p2(*center)?.as_arg(),
                                axis.as_arg(),
                                (major_radius_mm / 10.).into(),
                                (minor_radius_mm / 10.).into(),
                                start.into(),
                                sweep.into(),
                            ],
                        )?;
                        for key in ["StartSketchPoint", "EndSketchPoint"] {
                            ellipse_ends.push(item.obj(key)?);
                        }
                    }
                    Equation {
                        x,
                        y,
                        min,
                        max,
                        polar,
                        explicit,
                    } => {
                        let kind = if explicit.unwrap_or(false) {
                            98306
                        } else {
                            98305
                        };
                        let frame = if polar.unwrap_or(false) { 98562 } else { 98561 };
                        s.obj("SketchEquationCurves")?.call(
                            "Add",
                            vec![
                                kind.into(),
                                frame.into(),
                                x.as_str().into(),
                                y.as_str().into(),
                                (*min).into(),
                                (*max).into(),
                            ],
                        )?;
                    }
                    Text {
                        at,
                        text,
                        height_mm,
                        rotation_deg,
                    } => {
                        let escaped = text
                            .replace('&', "&amp;")
                            .replace('<', "&lt;")
                            .replace('>', "&gt;");
                        let formatted = if let Some(h) = height_mm {
                            format!(
                                "<StyleOverride FontSize='{}'>{escaped}</StyleOverride>",
                                h / 10.
                            )
                        } else {
                            escaped
                        };
                        let t = s.obj("TextBoxes")?.make(
                            "AddFitted",
                            vec![self.p2(*at)?.as_arg(), formatted.as_str().into()],
                        )?;
                        if let Some(a) = rotation_deg {
                            t.set("Rotation", a.to_radians())?;
                        }
                    }
                    Image { path, at, width_mm } => {
                        let file = local(path, &["png", "jpg", "jpeg", "bmp"])?;
                        let img = s.obj("SketchImages")?.make(
                            "Add",
                            vec![file.as_str().into(), self.p2(*at)?.as_arg(), false.into()],
                        )?;
                        img.set("Width", width_mm / 10.)?;
                    }
                    Nurbs(n) => {
                        let g = n.create(&self.a.obj("TransientGeometry")?)?;
                        let added = s.obj("SketchFixedSplines")?.make("Add", vec![g.as_arg()])?;
                        fixed.push((n, added));
                    }
                    ControlSpline { points } => {
                        let v = self.collection()?;
                        for &pt in points {
                            v.call("Add", vec![vertex(pt)?])?;
                        }
                        s.obj("SketchControlPointSplines")?
                            .call("Add", vec![v.as_arg()])?;
                    }
                    Point { at } => {
                        vertex(*at)?;
                    }
                    Line {
                        start,
                        end,
                        construction,
                    } => {
                        let line = s
                            .obj("SketchLines")?
                            .make("AddByTwoPoints", vec![vertex(*start)?, vertex(*end)?])?;
                        if construction.unwrap_or(false) {
                            line.set("Construction", true)?;
                        }
                    }
                    Arc { start, mid, end } => {
                        s.obj("SketchArcs")?.make(
                            "AddByThreePoints",
                            vec![vertex(*start)?, self.p2(*mid)?.as_arg(), vertex(*end)?],
                        )?;
                    }
                    Rectangle { a, b } => {
                        s.obj("SketchLines")?.call(
                            "AddAsTwoPointRectangle",
                            vec![self.p2(*a)?.as_arg(), self.p2(*b)?.as_arg()],
                        )?;
                    }
                    Polyline { points } | Polygon { points } => {
                        let lines = s.obj("SketchLines")?;
                        let n = points.len();
                        let count = if matches!(e, Polygon { .. }) {
                            n
                        } else {
                            n - 1
                        };
                        for j in 0..count {
                            lines.make(
                                "AddByTwoPoints",
                                vec![vertex(points[j])?, vertex(points[(j + 1) % n])?],
                            )?;
                        }
                    }
                    Circle {
                        center,
                        diameter_mm,
                    } => {
                        s.obj("SketchCircles")?.make(
                            "AddByCenterRadius",
                            vec![self.p2(*center)?.as_arg(), (diameter_mm / 20.).into()],
                        )?;
                    }
                    Ellipse {
                        center,
                        major_radius_mm,
                        minor_radius_mm,
                        rotation_deg,
                    } => {
                        let (sn, cs) = rotation_deg.unwrap_or(0.).to_radians().sin_cos();
                        let vector = self
                            .a
                            .obj("TransientGeometry")?
                            .make("CreateUnitVector2d", vec![cs.into(), sn.into()])?;
                        s.obj("SketchEllipses")?.make(
                            "Add",
                            vec![
                                self.p2(*center)?.as_arg(),
                                vector.as_arg(),
                                (major_radius_mm / 10.).into(),
                                (minor_radius_mm / 10.).into(),
                            ],
                        )?;
                    }
                    Slot {
                        start,
                        end,
                        width_mm,
                    } => {
                        s.call(
                            "AddStraightSlotByCenterToCenter",
                            vec![
                                self.p2(*start)?.as_arg(),
                                self.p2(*end)?.as_arg(),
                                (width_mm / 10.).into(),
                            ],
                        )?;
                    }
                    ArcSlot {
                        start,
                        mid,
                        end,
                        width_mm,
                    } => {
                        s.call(
                            "AddArcSlotByThreePointArc",
                            vec![
                                self.p2(*start)?.as_arg(),
                                self.p2(*mid)?.as_arg(),
                                self.p2(*end)?.as_arg(),
                                (width_mm / 10.).into(),
                            ],
                        )?;
                    }
                    Spline { points, closed } => {
                        let fit = self.collection()?;
                        for &p in points {
                            fit.call("Add", vec![vertex(p)?])?;
                        }
                        let curve = s.obj("SketchSplines")?.make("Add", vec![fit.as_arg()])?;
                        if closed.unwrap_or(false) {
                            curve.set("Closed", true)?;
                        }
                    }
                    ProjectCut { name } => {
                        let cut = s.obj("ProjectedCuts")?.make("Add", vec![])?;
                        ensure!(
                            cut.obj("SketchEntities")?.int("Count")? > 0,
                            "No intersection at this plane"
                        );
                        cut.set("Name", name.as_str())?;
                    }
                    ProjectEdge { body, edge } => {
                        let e = self.body(*body)?.obj("Edges")?.item(*edge)?;
                        s.call("AddByProjectingEntity", vec![e.as_arg()])?;
                    }
                }
                Ok(())
            })()
            .with_context(|| format!("Sketch '{}' entity {}", p.name, i + 1))?;
        }
        // Elliptical arcs create their own sketch points. Bind coincident ends
        // using the same key as line and circular arc vertices.
        for pt in ellipse_ends {
            let key = inspect::xy(&pt)?.map(|x| (x * 1e9).round() as i64);
            if let Some(existing) = points.get(&key) {
                if !pt.same(existing)? {
                    pt.call("Merge", vec![existing.as_arg()])?;
                }
            } else {
                points.insert(key, pt);
            }
        }
        s.call("Solve", vec![])?;
        let mut report = json!({"sketch":s.text("Name")?,"constraint_status":s.int("ConstraintStatus")?,"entities":s.obj("SketchEntities")?.int("Count")?});
        if !fixed.is_empty() {
            let mut audits = Vec::new();
            for (n, spline) in fixed {
                audits.push(n.verify(&spline.obj("Geometry")?)?);
            }
            report["nurbs"] = json!(audits);
        }
        Ok(report)
    }
    pub(super) fn spatial(&self, p: &Path3) -> Result<Value> {
        let s = self.c.obj("Sketches3D")?.make("Add", vec![])?;
        s.set("Name", p.name.as_str())?;
        let pts = s.obj("SketchPoints3D")?;
        let mut vertices = Vec::new();
        for (i, &point) in p.points_mm.iter().enumerate() {
            // AddByThreePoints accepts sketch endpoints but requires a
            // transient Point in the middle on Inventor 2023.
            let v = self.p3(point)?;
            vertices.push(if matches!(p.curve, Curve::Arc) && i == 1 {
                v
            } else {
                pts.make("Add", vec![v.as_arg(), false.into()])?
            });
        }
        match p.curve {
            Curve::Polyline => {
                let lines = s.obj("SketchLines3D")?;
                for pair in vertices.windows(2) {
                    lines.make(
                        "AddByTwoPoints",
                        if let Some(r) = p.bend_radius_mm {
                            vec![
                                pair[0].as_arg(),
                                pair[1].as_arg(),
                                true.into(),
                                (r / 10.).into(),
                            ]
                        } else {
                            vec![pair[0].as_arg(), pair[1].as_arg(), false.into()]
                        },
                    )?;
                }
            }
            Curve::Arc => {
                s.obj("SketchArcs3D")?.make(
                    "AddByThreePoints",
                    vertices.iter().map(Obj::as_arg).collect(),
                )?;
            }
            Curve::Spline => {
                let fit = self.collection()?;
                for pt in vertices {
                    fit.call("Add", vec![pt.as_arg()])?;
                }
                s.obj("SketchSplines3D")?.make("Add", vec![fit.as_arg()])?;
            }
        }
        Ok(json!({"path":s.text("Name")?}))
    }
    pub(super) fn constrain(&self, p: &Constraint) -> Result<Value> {
        use Relation::*;
        let s = self.sketch(&p.sketch)?;
        let entity = |r: &EntityRef| s.obj(r.kind.collection())?.item(r.index);
        let mut args = vec![entity(&p.first)?.as_arg()];
        if let Some(other) = &p.second {
            args.push(entity(other)?.as_arg());
        }
        let method = match p.relation {
            Ground => "AddGround",
            Horizontal => "AddHorizontal",
            Vertical => "AddVertical",
            Parallel => "AddParallel",
            Perpendicular => "AddPerpendicular",
            Collinear => "AddCollinear",
            EqualLength => "AddEqualLength",
            EqualRadius => "AddEqualRadius",
            Concentric => "AddConcentric",
            Tangent => "AddTangent",
            Coincident => "AddCoincident",
            Midpoint => "AddMidpoint",
            HorizontalAlign => "AddHorizontalAlign",
            VerticalAlign => "AddVerticalAlign",
            Radius => "AddRadius",
            Diameter => "AddDiameter",
            Angle => "AddTwoLineAngle",
            Distance | DistanceX | DistanceY => {
                args.push(
                    match p.relation {
                        DistanceX => 19201,
                        DistanceY => 19202,
                        _ => 19203,
                    }
                    .into(),
                );
                "AddTwoPointDistance"
            }
        };
        let mut result = json!({"sketch":p.sketch});
        if let Some(xy) = p.text_mm {
            args.push(self.p2(xy)?.as_arg());
            let par = s
                .obj("DimensionConstraints")?
                .make(method, args)?
                .obj("Parameter")?;
            if let Some(n) = &p.parameter {
                par.set("Name", n.as_str())?;
            }
            if let Some(e) = &p.expression {
                par.set("Expression", e.as_str())?;
            }
            result["parameter"] = json!(par.text("Name")?);
            result["expression"] = json!(par.text("Expression")?);
        } else {
            s.obj("GeometricConstraints")?.call(method, args)?;
        }
        s.call("Solve", vec![])?;
        let status = s.int("ConstraintStatus")?;
        ensure!(status != 51715, "Sketch is over-constrained");
        result["constraint_status"] = json!(status);
        Ok(result)
    }
}
