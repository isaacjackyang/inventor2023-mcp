use super::*;

#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum RipPoint {
    /// Vertex on the specified body.
    Vertex {
        index: i32,
    },
    WorkPoint {
        name: String,
    },
    SketchPoint {
        sketch: String,
        index: i32,
    },
    SpatialPoint {
        path: String,
        index: i32,
    },
}

impl RipPoint {
    fn check(&self, s: &mut Symbols) -> Result<(u8, String, i32)> {
        let (kind, name, i) = match self {
            Self::Vertex { index } => (0, "", *index),
            Self::WorkPoint { name } => {
                s.needs("point", name)?;
                (1, name.as_str(), 1)
            }
            Self::SketchPoint { sketch, index } => {
                s.needs("sketch", sketch)?;
                (2, sketch.as_str(), *index)
            }
            Self::SpatialPoint { path, index } => {
                s.needs("path", path)?;
                (3, path.as_str(), *index)
            }
        };
        index(i)?;
        Ok((kind, name.to_lowercase(), i))
    }
    pub(super) fn get(&self, x: &Ctx<'_>, solid: &Obj) -> Result<Obj> {
        match self {
            Self::Vertex { index } => solid.obj("Vertices")?.item(*index),
            Self::WorkPoint { name } => x.c.obj("WorkPoints")?.item(name.as_str()),
            Self::SketchPoint { sketch, index } => {
                x.sketch(sketch)?.obj("SketchPoints")?.item(*index)
            }
            Self::SpatialPoint { path, index } => {
                x.c.obj("Sketches3D")?
                    .item(path.as_str())?
                    .obj("SketchPoints3D")?
                    .item(*index)
            }
        }
    }
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum RipMode {
    FaceExtents {},
    SinglePoint {
        point: RipPoint,
        gap_mm: f64,
        side: Direction,
    },
    PointToPoint {
        from: RipPoint,
        to: RipPoint,
        gap_mm: f64,
        side: Direction,
    },
}
impl RipMode {
    pub(super) fn check(&self, s: &mut Symbols) -> Result<()> {
        match self {
            Self::FaceExtents {} => {}
            Self::SinglePoint { point, gap_mm, .. } => {
                point.check(s)?;
                positive(*gap_mm)?;
            }
            Self::PointToPoint {
                from, to, gap_mm, ..
            } => {
                ensure!(
                    from.check(s)? != to.check(s)?,
                    "Rip endpoints must be different"
                );
                positive(*gap_mm)?;
            }
        }
        Ok(())
    }
    pub(super) fn make(&self, x: &Ctx<'_>, features: &Obj, body: i32, id: i32) -> Result<Obj> {
        let all = features.obj("RipFeatures")?;
        let solid = x.body(body)?;
        let face = solid.obj("Faces")?.item(id)?;
        let def = all.make("CreateRipDefinition", vec![face.as_arg()])?;
        let expected = match self {
            Self::FaceExtents {} => {
                def.call("SetFaceExtentsRipType", vec![face.as_arg()])?;
                90883
            }
            Self::SinglePoint {
                point,
                gap_mm,
                side,
            } => {
                let pt = point.get(x, &solid)?;
                def.call(
                    "SetSinglePointRipType",
                    vec![
                        face.as_arg(),
                        pt.as_arg(),
                        (gap_mm / 10.).into(),
                        side.code(),
                    ],
                )?;
                90881
            }
            Self::PointToPoint {
                from,
                to,
                gap_mm,
                side,
            } => {
                let a = from.get(x, &solid)?;
                let b = to.get(x, &solid)?;
                ensure!(!a.same(&b)?, "Rip endpoints resolve to the same object");
                def.call(
                    "SetPointToPointRipType",
                    vec![
                        face.as_arg(),
                        a.as_arg(),
                        b.as_arg(),
                        (gap_mm / 10.).into(),
                        side.code(),
                    ],
                )?;
                90882
            }
        };
        ensure!(
            def.int("RipType")? == expected
                && def.obj("RipFace")?.int("TransientKey")? == face.int("TransientKey")?,
            "Inventor changed the rip mode or target face"
        );
        all.make("Add", vec![def.as_arg()])
    }
}
