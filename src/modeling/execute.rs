use super::*;
use crate::com::missing;

impl Ctx<'_> {
    pub(super) fn features(&self) -> Result<Obj> {
        self.c.obj("Features")
    }
    pub(super) fn profile(&self, name: &str, surface: bool) -> Result<Obj> {
        let profiles = self.sketch(name)?.obj("Profiles")?;
        if surface {
            profiles.make("AddForSurface", vec![])
        } else {
            profiles.make("AddForSolid", vec![true.into()])
        }
    }
    pub(super) fn profiles(&self, name: &str, op: Operation) -> Result<V> {
        Ok(self.profile(name, op == Operation::Surface)?.as_arg())
    }
    pub(super) fn faces(&self, body: i32, indices: &[i32]) -> Result<Obj> {
        let faces = self.body(body)?.obj("Faces")?;
        let selected = self
            .a
            .obj("TransientObjects")?
            .make("CreateFaceCollection", vec![])?;
        for &i in indices {
            selected.call("Add", vec![faces.item(i)?.as_arg()])?;
        }
        Ok(selected)
    }
    pub(super) fn bodies(&self, indices: &[i32]) -> Result<Obj> {
        let selected = self.collection()?;
        for &i in indices {
            selected.call("Add", vec![self.body(i)?.as_arg()])?;
        }
        Ok(selected)
    }
    pub(super) fn parents(&self, names: &[String]) -> Result<V> {
        let f = self.features()?;
        let parents = self.collection()?;
        for n in names {
            let feat = f
                .item(n.as_str())
                .with_context(|| format!("Cannot find feature {n}"))?;
            ensure!(!feat.flag("Suppressed")?, "Feature {n} is suppressed");
            parents.call("Add", vec![feat.as_arg()])?;
        }
        Ok(parents.as_arg())
    }
    fn hole(&self, p: &Hole) -> Result<Obj> {
        let h = self.features()?.obj("HoleFeatures")?;
        let placement = self.placement(&h, p)?;
        let size = if let Some(t) = &p.tap {
            let mut args = vec![
                (!t.left_handed.unwrap_or(false)).into(),
                t.standard.as_str().into(),
                t.designation.as_str().into(),
            ];
            let method = if t.tapered.unwrap_or(false) {
                "CreateTaperedTapInfo"
            } else {
                args.extend([
                    t.class.as_deref().context("Missing class")?.into(),
                    true.into(),
                ]);
                "CreateTapInfo"
            };
            h.make(method, args)?.as_arg()
        } else if let Some(c) = &p.clearance {
            drill_mm(c.diameter()?)
        } else {
            drill_mm(p.diameter_mm.context("Missing diameter")?)
        };
        let mut args = vec![placement.as_arg(), size];
        let extent = if let Some(f) = &p.to_face {
            args.extend([
                self.body(f.body)?.obj("Faces")?.item(f.face)?.as_arg(),
                p.extend.unwrap_or(false).into(),
            ]);
            "ToFace"
        } else if let Some(v) = p.depth_mm {
            args.extend([drill_mm(v), p.direction.drill_code()?]);
            "Distance"
        } else {
            args.push(p.direction.drill_code()?);
            "ThroughAll"
        };
        let prefix = p
            .recess
            .as_ref()
            .map_or("Drilled", |r| r.native_args(&mut args));
        if let Some(angle) = p.tip_deg {
            args.extend([false.into(), drill_deg(angle)]);
        }
        let drilled = h.make(&format!("Add{prefix}By{extent}Extent"), args)?;
        if let Some(c) = &p.clearance {
            drilled.set_ref("ClearanceInfo", &c.info(&h)?)?;
            ensure!(
                drilled.flag("IsClearanceHole")?,
                "Failed to apply clearance specification"
            );
        }
        Ok(drilled)
    }
    fn sweep(&self, p: &Sweep) -> Result<Obj> {
        p.check_sweep_sources()?;
        let path = self.spatial_path(&p.path, &p.segments)?;
        let profile = self.profiles(&p.sketch, p.operation)?;
        let feature = if let Some(SweepGuide::Rail {
            path: guide,
            segments,
            scaling,
        }) = &p.guide
        {
            let rail = self.spatial_path(guide, segments)?;
            // Capture the original bodies before the cut can reorder them.
            let targets = p
                .affected_bodies
                .as_ref()
                .map(|ids| self.bodies(ids))
                .transpose()?;
            let feature = self.sweep_rail(
                profile,
                &path,
                &rail,
                p.operation,
                scaling.unwrap_or(Scaling::Xy),
            )?;
            if let Some(bodies) = targets {
                feature.call("SetAffectedBodies", vec![bodies.as_arg()])?;
            }
            feature
        } else {
            let sweeps = self.features()?.obj("SweepFeatures")?;
            let def = sweeps.make(
                "CreateSweepDefinition",
                vec![
                    (if p.guide.is_some() { 104451 } else { 104449 }).into(),
                    profile,
                    path.as_arg(),
                    p.operation.code(),
                ],
            )?;
            if let Some(SweepGuide::Surface { body, face }) = &p.guide {
                def.set_ref(
                    "GuideSurface",
                    &self.body(*body)?.obj("Faces")?.item(*face)?,
                )?;
            }
            if let Some(ids) = &p.affected_bodies {
                def.set_ref("AffectedBodies", &self.bodies(ids)?)?;
            }
            if let Some(t) = p.twist_deg {
                def.set("TwistAngle", t.to_radians())?;
            }
            if let Some(t) = p.taper_deg {
                def.set("TaperAngle", t.to_radians())?;
            }
            sweeps.make("Add", vec![def.as_arg()])?
        };
        if let Some(segments) = &p.segments {
            PathSegment3d::verify_selection(
                self.c,
                &p.path,
                segments,
                &feature.obj("Definition")?.obj("Path")?,
            )
            .context("Verify part sweep path after creation")?;
        }
        if let Some(SweepGuide::Rail {
            path,
            segments: Some(segments),
            ..
        }) = &p.guide
        {
            PathSegment3d::verify_selection(
                self.c,
                path,
                segments,
                &feature.obj("Definition")?.obj("GuideRail")?,
            )
            .context("Verify part sweep rail after creation")?;
        }
        Ok(feature)
    }
    fn extrude(&self, p: &Extrude) -> Result<Obj> {
        let extrusions = self.features()?.obj("ExtrudeFeatures")?;
        let def = extrusions.make(
            "CreateExtrudeDefinition",
            vec![
                self.contour_profile(&p.sketch, p.operation, &p.contours)?
                    .as_arg(),
                p.operation.code(),
            ],
        )?;
        if let Some(ids) = &p.affected_bodies {
            def.set_ref("AffectedBodies", &self.bodies(ids)?)?;
        }
        if let Some(l) = &p.limit {
            self.set_limit(&def, l, p.direction, false)?;
        } else if let Some(n) = p.distance_mm {
            def.call(
                "SetDistanceExtent",
                vec![(n / 10.).into(), p.direction.code()],
            )?;
            if let Some(h) = p.opposite_mm {
                def.call("SetDistanceExtentTwo", vec![(h / 10.).into()])?;
            }
        } else if let Some(name) = &p.to_plane {
            def.call(
                "SetToExtent",
                vec![self.plane(name)?.as_arg(), false.into()],
            )?;
        } else {
            def.call("SetThroughAllExtent", vec![p.direction.code()])?;
        }
        if let Some(t) = p.taper_deg {
            def.set("TaperAngle", t.to_radians())?;
        }
        extrusions.make("Add", vec![def.as_arg()])
    }
    pub(super) fn apply_material(&self, p: &Material) -> Result<Value> {
        let mats = self.d.obj("MaterialAssets")?;
        let asset = if let Some(lib) = &p.library {
            let library = self.a.obj("AssetLibraries")?.item(lib.as_str())?;
            let selected = library.obj("MaterialAssets")?.item(p.asset.as_str())?;
            let internal = selected.text("Name")?;
            match mats.item(internal.as_str()) {
                Ok(local) => local,
                Err(_) => selected.make("CopyTo", vec![self.d.as_arg(), false.into()])?,
            }
        } else {
            mats.item(p.asset.as_str())?
        };
        self.d.set_ref("ActiveMaterial", &asset)?;
        Ok(json!({"material":self.d.obj("ActiveMaterial")?.text("DisplayName")?}))
    }
    pub(super) fn run(&self, cmd: &Step) -> Result<Value> {
        let (feature, name) = match cmd {
            Step::Constrained(p) => return p.execute(self),
            Step::Revision(p) => return p.execute(self),
            Step::MetalFeature(p) => return p.execute(self),
            Step::RuleFillet(p) => return p.execute(self),
            Step::Plastic(p) => {
                ensure!(
                    !self.d.text("SubType")?.eq_ignore_ascii_case(SHEET),
                    "Use a standard part"
                );
                return p.execute(self);
            }
            Step::BendPart(p) => return p.execute(self),
            Step::MarkPart(p) => return p.execute(self),
            Step::PartDecal(p) => return p.execute(self),
            Step::CoreCavity(p) => return p.execute(self),
            Step::Composite(p) => return p.execute(self),

            Step::PlanarSolid(p) => return p.execute(self),
            Step::Freeform(p) => return p.execute(self),

            Step::InsertFeature(p) => return p.execute(self),
            Step::StyleBatch(p) => return p.execute(self),

            Step::Direct(p) => return p.execute(self),
            Step::StepImport(p) => return p.execute(self),

            Step::SurfaceEdit(p) => return p.execute(self),

            Step::ThreadCut(p) => return p.execute(self),

            Step::Derive(p) => return p.execute(self),

            Step::Blend(p) => return p.execute(self),
            Step::AdvancedPattern(p) => return p.execute(self),

            Step::SolidSweep(p) => return p.execute(self),

            Step::ImportSketch(p) => return p.execute(self),

            Step::ConstrainedPath(p) => return p.execute(self),
            Step::SpaceCurve(p) => return p.execute(self),
            Step::SpaceConstraint(p) => return p.execute(self),
            Step::FitHandles(p) => return p.execute(self),
            Step::FitInsert(p) => return p.execute(self),
            Step::FitSplit(p) => return p.execute(self),
            Step::ControlKnots(p) => return p.execute(self),
            Step::FixedEdit(p) => return p.execute(self),
            Step::SplineEdit(p) => return p.execute(self),

            Step::SketchEdit(p) => return p.execute(self),

            Step::Work(p) => return self.work(p),
            Step::Sketch(p) => return self.draw(p),
            Step::Path3(p) => return self.spatial(p),
            Step::Constraint(p) => return self.constrain(p),
            Step::Material(p) => return self.apply_material(p),
            Step::Parameter(p) => {
                let par = self.c.obj("Parameters")?.obj("UserParameters")?.make(
                    "AddByExpression",
                    vec![
                        p.name.as_str().into(),
                        p.expression.as_str().into(),
                        p.units.as_str().into(),
                    ],
                )?;
                return Ok(
                    json!({"parameter":par.text("Name")?,"expression":par.text("Expression")?}),
                );
            }
            Step::Edit(p) => {
                let f = self.features()?.item(p.feature.as_str())?;
                if let Some(n) = &p.new_name {
                    f.set("Name", n.as_str())?;
                }
                if let Some(flag) = p.suppressed {
                    f.set("Suppressed", flag)?;
                }
                return Ok(json!({"feature":f.text("Name")?,"suppressed":f.flag("Suppressed")?}));
            }
            Step::Extrude(p) => (self.extrude(p)?, &p.name),
            Step::SectorRevolve(p) => return p.execute(self),
            Step::Revolve(p) => {
                if let Some(degrees) = p.opposite_deg {
                    return p.sector(self, degrees);
                }
                let rev = self.features()?.obj("RevolveFeatures")?;
                let mut args = vec![
                    self.contour_profile(&p.sketch, p.operation, &p.contours)?
                        .as_arg(),
                    self.axis(&p.axis)?.as_arg(),
                ];
                let method = if let Some(l) = &p.limit {
                    let (suffix, extras) = self.limit_args(l, p.direction, true)?;
                    args.extend(extras);
                    match suffix {
                        "FromToExtent" => "AddByFromToExtent",
                        "ToFaceExtent" => "AddByToFaceExtent",
                        "ToNextExtent" => "AddByToNextExtent",
                        _ => bail!("Unsupported revolve limit"),
                    }
                } else if p.angle_deg == Some(360.) {
                    "AddFull"
                } else {
                    args.extend([
                        p.angle_deg
                            .context("Missing revolution angle")?
                            .to_radians()
                            .into(),
                        p.direction.code(),
                    ]);
                    "AddByAngle"
                };
                args.push(p.operation.code());
                let f = rev.make(method, args)?;
                if let Some(ids) = &p.affected_bodies {
                    f.call("SetAffectedBodies", vec![self.bodies(ids)?.as_arg()])?;
                }
                (f, &p.name)
            }
            Step::Loft(p) => {
                let lofts = self.features()?.obj("LoftFeatures")?;
                let secs = self.collection()?;
                for name in &p.sections {
                    secs.call("Add", vec![self.profiles(name, p.operation)?])?;
                }
                let def = lofts.make(
                    "CreateLoftDefinition",
                    vec![secs.as_arg(), p.operation.code()],
                )?;
                if let Some(flag) = p.merge_tangent_faces {
                    def.set("MergeTangentFaces", flag)?;
                }
                if let Some(flag) = p.closed {
                    def.set("Closed", flag)?;
                }
                self.loft_options(&def, p)?;
                (lofts.make("Add", vec![def.as_arg()])?, &p.name)
            }
            Step::Sweep(p) => (self.sweep(p)?, &p.name),
            Step::Coil(p) => (self.coil(p)?, &p.name),
            Step::Hole(p) => (self.hole(p)?, &p.name),
            Step::Thread(p) => {
                let faces = self.body(p.body)?.obj("Faces")?;
                let face = faces.item(p.face)?;
                ensure!(
                    face.int("SurfaceType")?
                        == if p.spec.tapered.unwrap_or(false) {
                            5893
                        } else {
                            5891
                        },
                    "Select a cylindrical face for straight threads or a conical face for tapered threads"
                );
                let edge = face.obj("Edges")?.item(p.local_edge)?;
                let threads = self.features()?.obj("ThreadFeatures")?;
                let t = &p.spec;
                let mut spec_args = vec![
                    p.internal.into(),
                    (!t.left_handed.unwrap_or(false)).into(),
                    t.standard.as_str().into(),
                    t.designation.as_str().into(),
                ];
                let method = if t.tapered.unwrap_or(false) {
                    "CreateTaperedThreadInfo"
                } else {
                    spec_args.push(t.class.as_deref().context("Missing class")?.into());
                    "CreateStandardThreadInfo"
                };
                let spec = threads.make(method, spec_args)?;
                let mut args = vec![
                    face.as_arg(),
                    edge.as_arg(),
                    spec.as_arg(),
                    p.reverse.unwrap_or(false).into(),
                    p.depth_mm.is_none().into(),
                ];
                if let Some(n) = p.depth_mm {
                    args.push(drill_mm(n));
                }
                (threads.make("Add", args)?, &p.name)
            }
            Step::Rib(p) => {
                let s = self.sketch(&p.sketch)?;
                let curves = self.collection()?;
                for key in ["SketchLines", "SketchArcs", "SketchSplines"] {
                    let group = s.obj(key)?;
                    for i in 1..=group.int("Count")? {
                        let curve = group.item(i)?;
                        if !curve.flag("Construction")? {
                            curves.call("Add", vec![curve.as_arg()])?;
                        }
                    }
                }
                let ribs = self.features()?.obj("RibFeatures")?;
                let def = ribs.make(
                    "CreateDefinition",
                    vec![
                        curves.as_arg(),
                        (!p.web).into(),
                        p.reverse.into(),
                        (p.thickness_mm / 10.).into(),
                    ],
                )?;
                if let Some(n) = p.draft_deg {
                    def.set("DraftAngle", n.to_radians())?;
                }
                if let Some(b) = p.extend {
                    def.set("ExtendProfile", b)?;
                }
                if let Some(b) = p.draft_ends {
                    def.set("DraftProfileEnds", b)?;
                }
                if let Some(i) = p.body {
                    def.set_ref("AffectedBody", &self.body(i)?)?;
                }
                if let Some(dir) = p.side {
                    def.set("ThicknessDirection", dir.code())?;
                }
                (ribs.make("Add", vec![def.as_arg()])?, &p.name)
            }
            Step::Emboss(p) => {
                let method = if p.engrave {
                    "AddEngraveFromFace"
                } else {
                    "AddEmbossFromFace"
                };
                let mut args = vec![
                    self.profile(&p.sketch, false)?.as_arg(),
                    (p.depth_mm / 10.).into(),
                    p.direction.code(),
                ];
                if let Some(f) = &p.wrap {
                    args.extend([
                        missing(),
                        self.body(f.body)?.obj("Faces")?.item(f.face)?.as_arg(),
                    ]);
                }
                (
                    self.features()?.obj("EmbossFeatures")?.make(method, args)?,
                    &p.name,
                )
            }
            Step::Grid(p) => {
                let x = &p.first;
                let mut args = vec![
                    self.parents(&p.features)?,
                    self.axis(&x.axis)?.as_arg(),
                    (!x.reverse.unwrap_or(false)).into(),
                    x.count.into(),
                    (x.spacing_mm / 10.).into(),
                ];
                if let Some(y) = &p.second {
                    args.extend([
                        33537.into(),
                        missing(),
                        self.axis(&y.axis)?.as_arg(),
                        (!y.reverse.unwrap_or(false)).into(),
                        y.count.into(),
                        (y.spacing_mm / 10.).into(),
                    ]);
                }
                (
                    self.features()?
                        .obj("RectangularPatternFeatures")?
                        .make("Add", args)?,
                    &p.name,
                )
            }
            Step::Polar(p) => {
                let args = vec![
                    self.parents(&p.features)?,
                    self.axis(&p.axis)?.as_arg(),
                    (!p.reverse.unwrap_or(false)).into(),
                    p.count.into(),
                    p.angle_deg.to_radians().into(),
                    true.into(),
                ];
                (
                    self.features()?
                        .obj("CircularPatternFeatures")?
                        .make("Add", args)?,
                    &p.name,
                )
            }
            Step::Mirror(p) => (
                self.features()?.obj("MirrorFeatures")?.make(
                    "Add",
                    vec![
                        self.parents(&p.features)?,
                        self.plane(&p.plane)?.as_arg(),
                        false.into(),
                    ],
                )?,
                &p.name,
            ),
            Step::Shell(p) => {
                let shells = self.features()?.obj("ShellFeatures")?;
                let dir = match p.side {
                    ShellSide::Inside => 41217,
                    ShellSide::Outside => 41218,
                    ShellSide::Both => 41219,
                };
                let input = if p.open_faces.is_empty() {
                    ensure!(
                        p.body == 1 && self.c.obj("SurfaceBodies")?.int("Count")? == 1,
                        "Closed shell requires one body"
                    );
                    missing()
                } else {
                    self.faces(p.body, &p.open_faces)?.as_arg()
                };
                let def = shells.make(
                    "CreateShellDefinition",
                    vec![input, (p.thickness_mm / 10.).into(), dir.into()],
                )?;
                for wall in p.thickness_sets.iter().flatten() {
                    def.call(
                        "AddThicknessFaceSet",
                        vec![
                            self.faces(p.body, &wall.faces)?.as_arg(),
                            (wall.thickness_mm / 10.).into(),
                        ],
                    )?;
                }
                (shells.make("Add", vec![def.as_arg()])?, &p.name)
            }
            Step::Draft(p) => (self.draft(p)?, &p.name),
            Step::Thicken(p) => (
                self.features()?.obj("ThickenFeatures")?.make(
                    "Add",
                    vec![
                        self.faces(p.body, &p.faces)?.as_arg(),
                        (p.distance_mm / 10.).into(),
                        p.direction.code(),
                        p.operation.code(),
                    ],
                )?,
                &p.name,
            ),
            Step::Patch(p) => {
                let patches = self.features()?.obj("BoundaryPatchFeatures")?;
                let def = patches.make("CreateBoundaryPatchDefinition", vec![])?;
                def.obj("BoundaryPatchLoops")?
                    .call("Add", vec![self.profile(&p.sketch, false)?.as_arg()])?;
                (patches.make("Add", vec![def.as_arg()])?, &p.name)
            }
            Step::Split(p) => (self.split(p)?, &p.name),
            Step::Combine(p) => (
                self.features()?.obj("CombineFeatures")?.make(
                    "Add",
                    vec![
                        self.body(p.base)?.as_arg(),
                        self.bodies(&p.tools)?.as_arg(),
                        p.operation.code(),
                        p.keep_tools.into(),
                    ],
                )?,
                &p.name,
            ),
            Step::Move(p) => {
                let moves = self.features()?.obj("MoveFeatures")?;
                let def = moves.make(
                    "CreateMoveDefinition",
                    vec![self.bodies(&p.bodies)?.as_arg()],
                )?;
                if let Some(r) = &p.rotation {
                    def.call(
                        "AddRotateAboutAxis",
                        vec![
                            self.axis(&r.axis)?.as_arg(),
                            (r.angle_deg > 0.).into(),
                            r.angle_deg.abs().to_radians().into(),
                        ],
                    )?;
                }
                if let Some(v) = p.translation_mm {
                    def.call(
                        "AddFreeDrag",
                        v.into_iter().map(|x| (x / 10.).into()).collect(),
                    )?;
                }
                (moves.make("Add", vec![def.as_arg()])?, &p.name)
            }
            Step::Finish(p) => {
                let chain = self
                    .a
                    .obj("TransientObjects")?
                    .make("CreateEdgeCollection", vec![])?;
                let edges = self.body(p.body)?.obj("Edges")?;
                for &i in &p.edges {
                    chain.call("Add", vec![edges.item(i)?.as_arg()])?;
                }
                let f = self.features()?;
                let mut args = vec![chain.as_arg(), (p.size_mm / 10.).into(), false.into()];
                let feature = match p.kind {
                    EdgeKind::Chamfer => {
                        f.obj("ChamferFeatures")?.make("AddUsingDistance", args)?
                    }
                    EdgeKind::Fillet => {
                        args.extend([false.into(), false.into()]);
                        f.obj("FilletFeatures")?.make("AddSimple", args)?
                    }
                };
                (feature, &p.name)
            }
        };
        finish_feature(feature, name)
    }
}
