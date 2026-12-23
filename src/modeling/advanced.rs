use super::*;
use crate::com::missing;
use check::{Symbols, angle, coord, index, indices, taper};
choices!(Scaling { Xy, X, None });
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum SweepGuide {
    Rail {
        path: String,
        /// Ordered rail selection. Each segment may specify its own 3D sketch.
        segments: Option<Vec<PathSegment3d>>,
        scaling: Option<Scaling>,
    },
    Surface {
        body: i32,
        face: i32,
    },
}
choices!(LoftCondition {
    Free,
    Tangent,
    Smooth,
    Angle
});
request!(LoftEnd{condition:LoftCondition,angle_deg:Option<f64>,impact:Option<f64>,reverse:Option<bool>});
request!(Flat {
    transition_deg: f64,
    flat_deg: f64
});
request!(Wall{faces:Vec<i32>,thickness_mm:f64});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum DraftMethod {
    FixedEdges {
        edges: Vec<i32>,
        pull_axis: String,
        reverse: Option<bool>,
    },
    Parting {
        plane: String,
        pull_axis: String,
        cut: Option<bool>,
        angle_two_deg: Option<f64>,
        reverse: Option<bool>,
    },
}
impl Sweep {
    // Inventor 27.0.158 terminated inside SweepFeatures.Add with an
    // explicit, multi-sketch composite spine and composite guide. Resolve
    // these selections into one native fixed spline per chain first.
    pub(super) fn check_sweep_sources(&self) -> Result<()> {
        let single_sketch = |name: &str, parts: Option<&[PathSegment3d]>| {
            let mut selected = parts
                .into_iter()
                .flatten()
                .map(|r| r.sketch.as_deref().unwrap_or(name).to_lowercase());
            selected
                .next()
                .is_none_or(|first| selected.all(|n| n == first))
        };
        if let Some(guide) = &self.guide {
            ensure!(
                single_sketch(&self.path, self.segments.as_deref()),
                "Join the 3D path into one sketch before a guided sweep on Inventor 2023"
            );
            if let SweepGuide::Rail { path, segments, .. } = guide {
                ensure!(
                    single_sketch(path, segments.as_deref()),
                    "Join the 3D rail into one sketch before a guided sweep on Inventor 2023"
                );
            }
        }
        Ok(())
    }
    pub(super) fn options(&self, s: &mut Symbols) -> Result<()> {
        self.check_sweep_sources()?;
        let mut used = HashSet::new();
        PathSegment3d::validate_path(s, &self.path, self.segments.as_deref(), &mut used)?;
        if let Some(g) = &self.guide {
            ensure!(
                self.twist_deg.is_none() && self.taper_deg.is_none(),
                "Guided sweep cannot be tapered or twisted"
            );
            match g {
                SweepGuide::Rail { path, segments, .. } => {
                    PathSegment3d::validate_path(s, path, segments.as_deref(), &mut used)?;
                    ensure!(
                        (self.segments.is_some() && segments.is_some())
                            || self.path.to_lowercase() != path.to_lowercase(),
                        "Rail and path must differ"
                    );
                }
                SweepGuide::Surface { body, face } => {
                    index(*body)?;
                    index(*face)?;
                }
            }
        }
        if let Some(ids) = &self.affected_bodies {
            indices(ids)?;
            ensure!(
                matches!(
                    self.operation,
                    Operation::Join | Operation::Cut | Operation::Intersect
                ),
                "Affected bodies require Boolean operation"
            );
        }
        Ok(())
    }
}
impl Loft {
    pub(super) fn options(&self, s: &mut Symbols) -> Result<()> {
        if let Some(names) = &self.rails {
            ensure!(self.centerline.is_none(), "Choose rails or centerline");
            s.group("path", names)?;
        }
        if let Some(n) = &self.centerline {
            s.needs("path", n)?;
        }
        for opt in [&self.start, &self.end].into_iter().flatten() {
            ensure!(!self.closed.unwrap_or(false), "Closed loft has no ends");
            ensure!(
                (opt.condition == LoftCondition::Angle) == opt.angle_deg.is_some(),
                "Only angle conditions require angle_deg"
            );
            if let Some(v) = opt.angle_deg {
                ensure!((0.0..=180.).contains(&v), "Angle out of range");
            }
            if let Some(v) = opt.impact {
                ensure!(v > 0. && v <= 1e4, "Invalid loft impact");
            }
        }
        if let Some(paths) = &self.map_points_mm {
            ensure!((1..=128).contains(&paths.len()), "Use 1-128 map curves");
            for path in paths {
                ensure!(
                    path.len() == self.sections.len(),
                    "Supply a model point for each section"
                );
                for &v in path {
                    coord(v)?;
                }
                s.budget += path.len();
            }
        }
        Ok(())
    }
}
impl Coil {
    pub(super) fn options(&self) -> Result<()> {
        ensure!(
            self.operation != Operation::NewBody,
            "Unsupported coil operation"
        );
        let count = [self.pitch_mm, self.height_mm, self.turns]
            .into_iter()
            .flatten()
            .count();
        ensure!(
            count == 2,
            "Choose exactly two of pitch_mm, turns, height_mm"
        );
        if let Some(p) = self.pitch_mm {
            positive(p)?;
        }
        if let Some(h) = self.height_mm {
            positive(h)?;
        }
        let turns = self
            .turns
            .unwrap_or_else(|| self.height_mm.unwrap_or_default() / self.pitch_mm.unwrap_or(1.));
        ensure!(
            turns > 0. && turns <= 1000.,
            "Coil turns must be in (0,1000]"
        );
        if self.spiral.unwrap_or(false) {
            ensure!(
                self.height_mm.is_none()
                    && self.taper_deg.is_none()
                    && self.flat_start.is_none()
                    && self.flat_end.is_none(),
                "Planar spiral requires pitch and turns only"
            );
        }
        if let Some(t) = self.taper_deg {
            taper(t)?;
        }
        let mut span = 0.;
        for flat in [&self.flat_start, &self.flat_end].into_iter().flatten() {
            ensure!(
                (0.0..=360.).contains(&flat.transition_deg)
                    && (0.0..=360.).contains(&flat.flat_deg),
                "Invalid flat end"
            );
            span += flat.transition_deg + flat.flat_deg;
        }
        ensure!(span < turns * 360., "End treatments overlap");
        Ok(())
    }
}
impl Draft {
    pub(super) fn options(&self, s: &mut Symbols) -> Result<()> {
        ensure!(
            self.plane.is_some() != self.method.is_some(),
            "Choose plane or draft method"
        );
        if let Some(name) = &self.plane {
            s.needs("plane", name)?;
        }
        if let Some(method) = &self.method {
            match method {
                DraftMethod::FixedEdges {
                    edges, pull_axis, ..
                } => {
                    indices(edges)?;
                    s.needs("axis", pull_axis)?;
                }
                DraftMethod::Parting {
                    plane,
                    pull_axis,
                    angle_two_deg,
                    ..
                } => {
                    s.needs("axis", pull_axis)?;
                    s.needs("plane", plane)?;
                    if let Some(a) = angle_two_deg {
                        taper(*a)?;
                        angle(*a)?;
                    }
                }
            }
        }
        Ok(())
    }
}
impl Ctx<'_> {
    pub(super) fn edges(&self, body: i32, ids: &[i32]) -> Result<Obj> {
        let selected = self
            .a
            .obj("TransientObjects")?
            .make("CreateEdgeCollection", vec![])?;
        let edges = self.body(body)?.obj("Edges")?;
        for &i in ids {
            selected.call("Add", vec![edges.item(i)?.as_arg()])?;
        }
        Ok(selected)
    }
    // In Inventor 2023 passing a rail through SweepDefinition and then
    // calling Add can terminate the host, even on merged fixed splines.
    // Use the direct overload with both native paths kept alive.
    pub(super) fn sweep_rail(
        &self,
        profile: V,
        path: &Obj,
        rail: &Obj,
        op: Operation,
        scaling: Scaling,
    ) -> Result<Obj> {
        let mode = match scaling {
            Scaling::Xy => 59393,
            Scaling::X => 59394,
            Scaling::None => 59395,
        };
        let feature = self.features()?.obj("SweepFeatures")?.make(
            "AddUsingPathAndGuideRail",
            vec![
                profile,
                path.as_arg(),
                rail.as_arg(),
                op.code(),
                mode.into(),
            ],
        )?;
        let def = feature.obj("Definition")?;
        ensure!(
            def.int("SweepType")? == 104450 && def.int("ProfileScaling")? == mode,
            "Unexpected guide rail mode"
        );
        Ok(feature)
    }
    pub(super) fn loft_options(&self, def: &Obj, p: &Loft) -> Result<()> {
        let path = |name: &str| {
            self.c
                .obj("Sketches3D")?
                .item(name)?
                .obj("Profiles3D")?
                .make("AddOpen", vec![])
        };
        if let Some(name) = &p.centerline {
            def.set_ref("Centerline", &path(name)?)?;
        }
        for n in p.rails.iter().flatten() {
            def.obj("LoftRails")?.call("Add", vec![path(n)?.as_arg()])?;
        }
        for (end, opt) in [("First", &p.start), ("Last", &p.end)] {
            if let Some(v) = opt {
                def.set(
                    &format!("{end}SectionCondition"),
                    match v.condition {
                        LoftCondition::Free => 34305,
                        LoftCondition::Tangent => 34306,
                        LoftCondition::Angle => 34307,
                        LoftCondition::Smooth => 34308,
                    },
                )?;
                if let Some(a) = v.angle_deg {
                    def.set(&format!("{end}SectionAngle"), a.to_radians())?;
                }
                if let Some(b) = v.reverse {
                    def.set(&format!("{end}SectionDirectionReversed"), b)?;
                }
                if let Some(i) = v.impact {
                    def.set(&format!("{end}SectionImpact"), i)?;
                }
            }
        }
        if let Some(points) = &p.map_points_mm {
            let curves = def.obj("MapPointCurves")?;
            for line in points {
                let map = curves.make("AddMapCurve", vec![])?;
                for (i, &point) in line.iter().enumerate() {
                    map.call(
                        "SetPositionUsingPoint",
                        vec![((i + 1) as i32).into(), self.p3(point)?.as_arg()],
                    )?;
                }
            }
        }
        Ok(())
    }
    pub(super) fn coil(&self, p: &Coil) -> Result<Obj> {
        let (method, a, b) = match (p.pitch_mm, p.turns, p.height_mm) {
            (Some(pitch), Some(turns), None) => (
                if p.spiral.unwrap_or(false) {
                    "AddSpiral"
                } else {
                    "AddByPitchAndRevolution"
                },
                pitch / 10.,
                turns,
            ),
            (Some(pitch), None, Some(height)) => ("AddByPitchAndHeight", pitch / 10., height / 10.),
            (None, Some(turns), Some(height)) => ("AddByRevolutionAndHeight", turns, height / 10.),
            _ => bail!("Invalid coil"),
        };
        let mut args = vec![
            self.profiles(&p.sketch, p.operation)?,
            self.axis(&p.axis)?.as_arg(),
            a.into(),
            b.into(),
            p.operation.code(),
            p.reverse.unwrap_or(false).into(),
            p.clockwise.into(),
        ];
        if !p.spiral.unwrap_or(false) {
            args.push(p.taper_deg.unwrap_or(0.).to_radians().into());
            if p.flat_start.is_some() || p.flat_end.is_some() {
                for flat in [&p.flat_start, &p.flat_end] {
                    args.push(flat.is_some().into());
                    if let Some(v) = flat {
                        args.extend([
                            v.transition_deg.to_radians().into(),
                            v.flat_deg.to_radians().into(),
                        ]);
                    } else {
                        args.extend([missing(), missing()]);
                    }
                }
            }
        }
        self.features()?.obj("CoilFeatures")?.make(method, args)
    }
    pub(super) fn draft(&self, p: &Draft) -> Result<Obj> {
        let drafts = self.features()?.obj("FaceDraftFeatures")?;
        let def = drafts.make("CreateFaceDraftDefinition", vec![])?;
        let faces = self.faces(p.body, &p.faces)?.as_arg();
        let a = p.angle_deg.to_radians().into();
        match &p.method {
            None => {
                def.call(
                    "SetFixedPlane",
                    vec![
                        faces,
                        self.plane(p.plane.as_deref().context("Missing plane")?)?
                            .as_arg(),
                        a,
                    ],
                )?;
            }
            Some(DraftMethod::FixedEdges {
                edges,
                pull_axis,
                reverse,
            }) => {
                def.call(
                    "SetFixedEdge",
                    vec![
                        faces,
                        self.edges(p.body, edges)?.as_arg(),
                        self.axis(pull_axis)?.as_arg(),
                        a,
                        reverse.unwrap_or(false).into(),
                    ],
                )?;
            }
            Some(DraftMethod::Parting {
                plane,
                pull_axis,
                angle_two_deg,
                reverse,
                cut,
            }) => {
                let kind = if angle_two_deg.is_some() {
                    108291
                } else {
                    108290
                };
                def.call(
                    "SetPartingTool",
                    vec![
                        faces,
                        self.plane(plane)?.as_arg(),
                        self.axis(pull_axis)?.as_arg(),
                        a,
                        cut.unwrap_or(true).into(),
                        missing(),
                        kind.into(),
                        angle_two_deg.map_or_else(missing, |v| v.to_radians().into()),
                        reverse.unwrap_or(false).into(),
                    ],
                )?;
            }
        }
        drafts.make("Add", vec![def.as_arg()])
    }
    pub(super) fn split(&self, p: &Split) -> Result<Obj> {
        let splits = self.features()?.obj("SplitFeatures")?;
        let tool = if let Some(n) = &p.plane {
            self.plane(n)?
        } else {
            self.c
                .obj("WorkSurfaces")?
                .item(p.work_surface.context("Missing work surface")?)?
        };
        if let Some(faces) = &p.faces {
            let picked = self.collection()?;
            let list = self.body(p.body)?.obj("Faces")?;
            for &i in faces {
                picked.call("Add", vec![list.item(i)?.as_arg()])?;
            }
            return splits.make(
                "SplitFaces",
                vec![tool.as_arg(), false.into(), picked.as_arg()],
            );
        }
        if let Some(remove) = p.remove_positive {
            return splits.make(
                "TrimSolid",
                vec![tool.as_arg(), self.body(p.body)?.as_arg(), remove.into()],
            );
        }
        splits.make(
            "SplitBody",
            vec![tool.as_arg(), self.body(p.body)?.as_arg()],
        )
    }
}

request!(SolidSweep{name:String,tool:i32,path:String,operation:Operation,affected_bodies:Vec<i32>,keep_tool:Option<bool>,twist_deg:Option<f64>});
impl SolidSweep {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        index(self.tool)?;
        indices(&self.affected_bodies)?;
        ensure!(
            self.operation == Operation::Cut && !self.affected_bodies.contains(&self.tool),
            "Use cut with a separate tool and targets"
        );
        s.needs("path", &self.path)?;
        if let Some(v) = self.twist_deg {
            ensure!(v.abs() <= 36000., "Twist exceeds 100 turns");
        }
        s.add("feature", &self.name)
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let sweeps = x.features()?.obj("SweepFeatures")?;
        let def = sweeps.make(
            "CreateSolidSweepDefinition",
            vec![
                x.body(self.tool)?.as_arg(),
                x.spatial_path(&self.path, &None)?.as_arg(),
                self.operation.code(),
                x.bodies(&self.affected_bodies)?.as_arg(),
                self.keep_tool.unwrap_or(false).into(),
            ],
        )?;
        if let Some(v) = self.twist_deg {
            def.set("TwistAngle", v.to_radians())?;
        }
        finish_feature(
            sweeps.make("AddSolidSweep", vec![def.as_arg()])?,
            &self.name,
        )
    }
}
pub(super) fn finish_feature(f: Obj, n: &str) -> Result<Value> {
    f.set("Name", n)?;
    feature_report(&f, n)
}
pub(super) fn feature_report(f: &Obj, n: &str) -> Result<Value> {
    let health = f.int("HealthStatus")?;
    ensure!(
        !matches!(health, 11780..=11783 | 11786 | 11789),
        "Feature {n} reports health {health}"
    );
    Ok(json!({"feature":f.text("Name")?,"health":health}))
}
