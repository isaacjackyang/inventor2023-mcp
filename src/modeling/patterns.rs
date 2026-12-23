use super::check::{Symbols, chain, index, indices};
use super::*;
choices!(Compute {
    Optimized,
    Identical,
    Adjust
});
impl Compute {
    fn code(self) -> i32 {
        match self {
            Self::Optimized => 47363,
            Self::Identical => 47361,
            Self::Adjust => 47362,
        }
    }
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Layout {
    Linear {
        axis: String,
        count: i32,
        spacing_mm: f64,
        reverse: Option<bool>,
        symmetric: Option<bool>,
        adjust_direction: Option<bool>,
    },
    Circular {
        axis: String,
        count: i32,
        angle_deg: f64,
        reverse: Option<bool>,
        symmetric: Option<bool>,
        lock_rotation: Option<bool>,
    },
    Mirror {
        plane: String,
    },
    Sketch {
        sketch: String,
        spatial: Option<bool>,
        base_point: Option<i32>,
    },
    AlongCurve {
        route: Route,
        spacing: PathSpacing,
        reverse: Option<bool>,
        follow_tangent: Option<bool>,
    },
    /// Independent sketch points at cumulative distances from the first path point. Omit 0 from stations.
    AlongPolyline {
        points_mm: Vec<P3>,
        stations_mm: Vec<f64>,
        sketch_name: String,
    },
}
request!(AdvancedPattern{
    name:String,features:Option<Vec<String>>,bodies:Option<Vec<i32>>,operation:Option<Operation>,
    layout:Layout,compute:Option<Compute>,suppress:Option<Vec<i32>>
});
pub(super) fn stations(points: &[P3], distances: &[f64]) -> Result<Vec<P3>> {
    chain(points, 2)?;
    ensure!(
        (1..=999).contains(&distances.len()),
        "Use 1-999 additional stations"
    );
    let length = |a: P3, b: P3| {
        a.iter()
            .zip(b)
            .map(|(x, y)| (x - y).powi(2))
            .sum::<f64>()
            .sqrt()
    };
    let mut result = vec![points[0]];
    let mut prev = 0.;
    let mut walked = 0.;
    let mut i = 0;
    for &d in distances {
        ensure!(
            d > prev,
            "Stations must be positive and strictly increasing"
        );
        prev = d;
        loop {
            ensure!(
                i + 1 < points.len(),
                "Station {d} is past the end of the path"
            );
            let (a, b) = (points[i], points[i + 1]);
            let l = length(a, b);
            if d > walked + l + 1e-8 {
                walked += l;
                i += 1;
                continue;
            }
            let t = ((d - walked) / l).clamp(0., 1.);
            let p = std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t);
            ensure!(
                result.iter().all(|&q| length(q, p) > 1e-6),
                "Duplicate pattern position"
            );
            result.push(p);
            break;
        }
    }
    Ok(result)
}
impl AdvancedPattern {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        use Layout::*;
        match (&self.features, &self.bodies) {
            (Some(names), None) => {
                s.group("feature", names)?;
                ensure!(
                    self.operation.is_none(),
                    "Operation applies to body patterns only"
                );
            }
            (None, Some(ids)) => {
                indices(ids)?;
                ensure!(
                    matches!(self.operation, Some(Operation::Join | Operation::NewBody)),
                    "Choose join or new_body for solids"
                );
            }
            _ => bail!("Select features or bodies"),
        }
        let count = match &self.layout {
            Linear {
                axis,
                count,
                spacing_mm,
                ..
            } => {
                s.needs("axis", axis)?;
                positive(*spacing_mm)?;
                *count
            }
            Circular {
                axis,
                count,
                angle_deg,
                ..
            } => {
                s.needs("axis", axis)?;
                ensure!(
                    *angle_deg > 0. && *angle_deg <= 360.,
                    "Invalid sector angle"
                );
                *count
            }
            Mirror { plane } => {
                s.needs("plane", plane)?;
                ensure!(
                    self.suppress.is_none(),
                    "Cannot suppress individual mirror elements"
                );
                2
            }
            Sketch {
                sketch,
                spatial,
                base_point,
            } => {
                s.needs(
                    if spatial.unwrap_or(false) {
                        "path"
                    } else {
                        "sketch"
                    },
                    sketch,
                )?;
                if let Some(i) = base_point {
                    index(*i)?;
                }
                1000
            }
            AlongCurve { route, spacing, .. } => {
                route.validate(s)?;
                let n = spacing.validate()?;
                if let PathSpacing::Stations { distances_mm } = spacing {
                    ensure!(
                        self.suppress.is_none(),
                        "Suppress individual station features by name"
                    );
                    for i in 1..distances_mm.len() {
                        s.add("feature", &format!("{}_{}", self.name, i + 1))?;
                    }
                }
                n
            }
            AlongPolyline {
                points_mm,
                stations_mm,
                sketch_name,
            } => {
                s.add("path", sketch_name)?;
                stations(points_mm, stations_mm)?.len() as i32
            }
        };
        ensure!((2..=1000).contains(&count), "Pattern size must be 2-1000");
        s.budget += count as usize;
        if let Some(ids) = &self.suppress {
            indices(ids)?;
            ensure!(
                ids.iter().all(|i| (2..=count).contains(i)),
                "Cannot suppress seed or out-of-range instance"
            );
        }
        s.add("feature", &self.name)
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        use Layout::*;
        let parents = if let Some(names) = &self.features {
            x.parents(names)?
        } else {
            x.bodies(self.bodies.as_deref().context("Missing bodies")?)?
                .as_arg()
        };
        if let AlongCurve {
            route,
            spacing,
            reverse,
            follow_tangent,
        } = &self.layout
        {
            let entity = route.get(x)?;
            let reverse = reverse.unwrap_or(false);
            let intent = x.c.make(
                "CreateGeometryIntent",
                vec![
                    entity.as_arg(),
                    (if reverse { 57858 } else { 57857 }).into(),
                ],
            )?;
            let coll = x.features()?.obj("RectangularPatternFeatures")?;
            let mut built = vec![];
            for (i, (count, distance, kind)) in spacing.groups().into_iter().enumerate() {
                let args = vec![
                    parents.clone(),
                    intent.as_arg(),
                    (!reverse).into(),
                    count.into(),
                    distance
                        .map(|mm| (mm / 10.).into())
                        .unwrap_or_else(crate::com::missing),
                    kind.into(),
                ];
                let def = coll.make("CreateDefinition", args)?;
                def.set(
                    "OrientationMethod",
                    if follow_tangent.unwrap_or(false) {
                        33794
                    } else {
                        33793
                    },
                )?;
                if let Some(op) = self.operation {
                    def.set("Operation", op.code())?;
                }
                if let Some(compute) = self.compute {
                    def.set("ComputeType", compute.code())?;
                }
                let feature = coll.make("AddByDefinition", vec![def.as_arg()])?;
                if let Some(ids) = &self.suppress {
                    let elements = feature.obj("PatternElements")?;
                    for id in ids {
                        elements.item(*id)?.set("Suppressed", true)?;
                    }
                }
                let name = if i == 0 {
                    self.name.clone()
                } else {
                    format!("{}_{}", self.name, i + 1)
                };
                built.push(finish_feature(feature, &name)?);
            }
            let mut result = built[0].clone();
            result["patterns"] = json!(built);
            return Ok(result);
        }
        let f = x.features()?;
        let compute = self.compute.unwrap_or(Compute::Optimized).code();
        let (coll, method, def) = match &self.layout {
            AlongCurve { .. } => unreachable!(),
            Linear {
                axis,
                count,
                spacing_mm,
                reverse,
                symmetric,
                adjust_direction,
            } => {
                let c = f.obj("RectangularPatternFeatures")?;
                let d = c.make(
                    "CreateDefinition",
                    vec![
                        parents,
                        x.axis(axis)?.as_arg(),
                        (!reverse.unwrap_or(false)).into(),
                        (*count).into(),
                        (spacing_mm / 10.).into(),
                    ],
                )?;
                if let Some(v) = symmetric {
                    d.set("XDirectionMidPlanePattern", *v)?;
                }
                if let Some(v) = adjust_direction {
                    d.set("OrientationMethod", if *v { 33794 } else { 33793 })?;
                }
                (c, "AddByDefinition", d)
            }
            Circular {
                axis,
                count,
                angle_deg,
                reverse,
                symmetric,
                lock_rotation,
            } => {
                let c = f.obj("CircularPatternFeatures")?;
                let d = c.make(
                    "CreateDefinition",
                    vec![
                        parents,
                        x.axis(axis)?.as_arg(),
                        (!reverse.unwrap_or(false)).into(),
                        (*count).into(),
                        angle_deg.to_radians().into(),
                        true.into(),
                    ],
                )?;
                if let Some(v) = symmetric {
                    d.set("MidPlanePattern", *v)?;
                }
                if let Some(v) = lock_rotation {
                    d.set("LockRotation", *v)?;
                }
                (c, "AddByDefinition", d)
            }
            Mirror { plane } => {
                let c = f.obj("MirrorFeatures")?;
                let d = c.make(
                    "CreateDefinition",
                    vec![parents, x.plane(plane)?.as_arg(), compute.into()],
                )?;
                (c, "AddByDefinition", d)
            }
            Sketch {
                sketch,
                spatial,
                base_point,
            } => {
                let c = f.obj("SketchDrivenPatternFeatures")?;
                let is3 = spatial.unwrap_or(false);
                let sk = if is3 {
                    x.c.obj("Sketches3D")?.item(sketch.as_str())?
                } else {
                    x.sketch(sketch)?
                };
                let mut args = vec![parents, sk.as_arg()];
                if let Some(i) = base_point {
                    args.push(
                        sk.obj(if is3 {
                            "SketchPoints3D"
                        } else {
                            "SketchPoints"
                        })?
                        .item(*i)?
                        .as_arg(),
                    );
                }
                let d = c.make("CreateDefinition", args)?;
                (c, "Add", d)
            }
            AlongPolyline {
                points_mm,
                stations_mm,
                sketch_name,
            } => {
                let c = f.obj("SketchDrivenPatternFeatures")?;
                let sk = x.c.obj("Sketches3D")?.make("Add", vec![])?;
                sk.set("Name", sketch_name.as_str())?;
                let points = sk.obj("SketchPoints3D")?;
                let mut seed = None;
                for p in stations(points_mm, stations_mm)? {
                    let o = points.make("Add", vec![x.p3(p)?.as_arg(), true.into()])?;
                    if seed.is_none() {
                        seed = Some(o);
                    }
                }
                let d = c.make(
                    "CreateDefinition",
                    vec![parents, sk.as_arg(), seed.context("Missing seed")?.as_arg()],
                )?;
                (c, "Add", d)
            }
        };
        if let Some(op) = self.operation {
            def.set("Operation", op.code())?;
        }
        if self.compute.is_some() {
            def.set("ComputeType", compute)?;
        }
        let feature = coll.make(method, vec![def.as_arg()])?;
        if let Some(ids) = &self.suppress {
            let items = feature.obj("PatternElements")?;
            for &i in ids {
                items.item(i)?.set("Suppressed", true)?;
            }
        }
        finish_feature(feature, &self.name)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn nonuniform_spacing() {
        let points = [[0., 0., 0.], [3., 4., 0.], [3., 4., 5.]];
        assert_eq!(
            stations(&points, &[2.5, 5., 7., 10.]).unwrap(),
            [
                [0., 0., 0.],
                [1.5, 2., 0.],
                [3., 4., 0.],
                [3., 4., 2.],
                [3., 4., 5.]
            ]
        );
        assert!(stations(&points, &[5., 4.]).is_err());
        assert!(stations(&points, &[11.]).is_err());
    }
}
