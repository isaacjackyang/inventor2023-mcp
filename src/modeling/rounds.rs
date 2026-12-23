use super::*;
use check::{Symbols, index, indices};

// Inventor 2023 FilletFeatures.Add inverts this positional argument in
// both IPT and IAM. Expose the value of the regenerated feature to clients.
pub(super) fn native_smooth_argument(requested: bool) -> bool {
    !requested
}

request!(Blend{body:i32,name:String,shape:BlendShape,chain:Option<bool>,preserve:Option<bool>});
request!(
    #[derive(Clone, serde::Serialize)]
    Station {
        edge: i32,
        fraction: f64,
        radius_mm: f64
    }
);
request!(
    #[derive(Clone, serde::Serialize)]
    EdgeSetback {
        edge: i32,
        distance_mm: f64
    }
);
request!(#[derive(Clone,serde::Serialize)] Setback {
    vertex: i32,
    /// Default setback for incident edges in mm.
    distance_mm: f64,
    /// Optional per-edge distances at this vertex, using explicitly selected body edges.
    overrides: Option<Vec<EdgeSetback>>
});
impl Setback {
    pub(super) fn distance(&self, index: i32) -> f64 {
        self.overrides
            .iter()
            .flatten()
            .find(|e| e.edge == index)
            .map_or(self.distance_mm, |e| e.distance_mm)
    }
    fn configure(&self, body: &Obj, vert: &Obj, doc: &Obj) -> Result<Vec<Value>> {
        vert.set("UseSetbacks", true)?;
        vert.set("MinimalSetback", false)?;
        let count = vert.int("SetbackCount")?;
        ensure!(
            (1..=256).contains(&count),
            "Unexpected number of incident setback edges"
        );
        let mut pending = std::collections::BTreeMap::new();
        for value in self.overrides.iter().flatten() {
            let key = body.obj("Edges")?.item(value.edge)?.int("TransientKey")?;
            ensure!(
                pending.insert(key, value).is_none(),
                "Duplicate native setback edge"
            );
        }
        let verify = !pending.is_empty();
        let mut rows = vec![];
        let mut assignments = vec![];
        for j in 1..=count {
            let item = vert.indexed("SetbackItem", j)?;
            let key = if verify {
                Some(item.obj("Edge")?.int("TransientKey")?)
            } else {
                None
            };
            let matched = key.and_then(|k| pending.remove(&k));
            let distance = matched.map_or(self.distance_mm, |m| m.distance_mm);
            item.set("Setback", distance / 10.)?;
            assignments.push((j, key, matched.map(|v| v.edge), distance));
        }
        ensure!(
            pending.is_empty(),
            "Setback override edge is not incident or eligible at vertex {}",
            self.vertex
        );
        if verify {
            for (j, key, edge, expected) in assignments {
                let item = vert.indexed("SetbackItem", j)?;
                ensure!(
                    Some(item.obj("Edge")?.int("TransientKey")?) == key,
                    "Setback edge changed during configuration"
                );
                let actual = read_setback(doc, &item)?;
                ensure!(
                    (actual - expected).abs() < 1e-6,
                    "Setback value mismatch on vertex {} ({actual} vs {expected} mm)",
                    self.vertex
                );
                rows.push(json!({"vertex":self.vertex,"edge":edge,"edge_key":key,"overridden":edge.is_some(),"distance_mm":actual}));
            }
        }
        Ok(rows)
    }
}
fn read_setback(doc: &Obj, item: &Obj) -> Result<f64> {
    if let Ok(v) = item.number("Setback") {
        return Ok(10. * v);
    }
    if let Ok(v) = item.obj("Setback") {
        return Ok(10. * v.number("Value")?);
    }
    let expr = item.text("Setback")?;
    let value = doc.obj("UnitsOfMeasure")?.call(
        "GetValueFromExpression",
        vec![expr.as_str().into(), "cm".into()],
    )?;
    Ok(f64::try_from(&value)? * 10.)
}
#[derive(Clone, serde::Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum EdgeGroup {
    Constant {
        edges: Vec<i32>,
        radius_mm: f64,
        curvature: Option<bool>,
    },
    Variable {
        edges: Vec<i32>,
        start_mm: f64,
        end_mm: f64,
        stations: Option<Vec<Station>>,
        curvature: Option<bool>,
    },
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum BlendShape {
    Round {
        groups: Vec<EdgeGroup>,
        setbacks: Option<Vec<Setback>>,
        smooth: Option<bool>,
    },
    FaceRound {
        first: Vec<i32>,
        second: Vec<i32>,
        radius_mm: f64,
    },
    FullRound {
        first: Vec<i32>,
        center: Vec<i32>,
        second: Vec<i32>,
    },
    Chamfer {
        edges: Vec<i32>,
        reference_face: i32,
        distance_mm: f64,
        second_mm: Option<f64>,
        angle_deg: Option<f64>,
    },
}
impl Blend {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        use BlendShape::*;
        index(self.body)?;
        match &self.shape {
            Round {
                groups, setbacks, ..
            } => {
                ensure!((1..=128).contains(&groups.len()), "Use 1-128 fillet groups");
                let mut used = vec![];
                for group in groups {
                    let ids = match group {
                        EdgeGroup::Constant {
                            edges, radius_mm, ..
                        } => {
                            positive(*radius_mm)?;
                            edges
                        }
                        EdgeGroup::Variable {
                            edges,
                            start_mm,
                            end_mm,
                            stations,
                            ..
                        } => {
                            positive(*start_mm)?;
                            positive(*end_mm)?;
                            let mut seen = HashSet::new();
                            for v in stations.iter().flatten() {
                                ensure!(
                                    edges.contains(&v.edge)
                                        && v.fraction > 0.
                                        && v.fraction < 1.
                                        && seen.insert((v.edge, v.fraction.to_bits())),
                                    "Invalid or duplicate radius station"
                                );
                                positive(v.radius_mm)?;
                                s.budget += 1;
                            }
                            edges
                        }
                    };
                    indices(ids)?;
                    used.extend_from_slice(ids);
                }
                indices(&used)?;
                s.budget += used.len();
                if let Some(sets) = setbacks {
                    indices(&sets.iter().map(|p| p.vertex).collect::<Vec<_>>())?;
                    ensure!(sets.len() <= 128, "Use at most 128 setback vertices");
                    let mut total = 0;
                    for v in sets {
                        positive(v.distance_mm)?;
                        if let Some(overrides) = &v.overrides {
                            indices(&overrides.iter().map(|e| e.edge).collect::<Vec<_>>())?;
                            for e in overrides {
                                ensure!(
                                    used.contains(&e.edge),
                                    "Setback overrides must reference explicitly selected edges"
                                );
                                positive(e.distance_mm)?;
                                total += 1;
                            }
                        }
                    }
                    ensure!(total <= 512, "Use at most 512 setback overrides");
                    s.budget += total;
                }
            }
            FaceRound {
                first,
                second,
                radius_mm,
            } => {
                indices(first)?;
                indices(second)?;
                indices(&[first.as_slice(), second.as_slice()].concat())?;
                positive(*radius_mm)?;
            }
            FullRound {
                first,
                center,
                second,
            } => {
                indices(first)?;
                indices(second)?;
                indices(center)?;
                indices(&[first.as_slice(), second.as_slice(), center.as_slice()].concat())?;
            }
            Chamfer {
                edges,
                reference_face,
                distance_mm,
                second_mm,
                angle_deg,
            } => {
                indices(edges)?;
                index(*reference_face)?;
                positive(*distance_mm)?;
                ensure!(
                    second_mm.is_some() != angle_deg.is_some(),
                    "Choose second_mm or angle_deg"
                );
                if let Some(d) = second_mm {
                    positive(*d)?;
                }
                if let Some(a) = angle_deg {
                    ensure!(*a > 0. && *a < 90., "Chamfer angle must be in (0,90)");
                }
            }
        }
        s.add("feature", &self.name)
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        use BlendShape::*;
        let chain = self.chain.unwrap_or(false);
        let keep = self.preserve.unwrap_or(false);
        let f = x.features()?;
        if let Chamfer {
            edges,
            reference_face,
            distance_mm,
            second_mm,
            angle_deg,
        } = &self.shape
        {
            let face = x.body(self.body)?.obj("Faces")?.item(*reference_face)?;
            let (method, n) = if let Some(d) = second_mm {
                ("AddUsingTwoDistances", d / 10.)
            } else {
                (
                    "AddUsingDistanceAndAngle",
                    angle_deg.context("Missing angle")?.to_radians(),
                )
            };
            let obj=f.obj("ChamferFeatures")?.make(method,vec![x.edges(self.body,edges)?.as_arg(),face.as_arg(),(distance_mm/10.).into(),n.into(),chain.into(),keep.into()]).with_context(||format!("Chamfer edges {edges:?}: check reference face {reference_face} and available offsets"))?;
            return finish_feature(obj, &self.name);
        }
        let fillets = f.obj("FilletFeatures")?;
        let (obj, readings) = self.build_fillet(x, &fillets)?;
        let mut result = finish_feature(obj, &self.name)?;
        if !readings.is_empty() {
            result["definition_setbacks"] = json!(readings)
        }
        Ok(result)
    }
    pub(super) fn build_fillet(&self, x: &Ctx<'_>, fillets: &Obj) -> Result<(Obj, Vec<Value>)> {
        use BlendShape::*;
        let chain = self.chain.unwrap_or(false);
        let keep = self.preserve.unwrap_or(false);
        let def = fillets.make("CreateFilletDefinition", vec![])?;
        let face = |ids: &[i32]| -> Result<V> { Ok(x.faces(self.body, ids)?.as_arg()) };
        let mut smooth = true;
        let mut readings = vec![];
        match &self.shape {
            Round {
                groups,
                setbacks,
                smooth: transition,
            } => {
                smooth = transition.unwrap_or(true);
                for (i, group) in groups.iter().enumerate() {
                    self.add_group(x, &def, group)
                        .with_context(|| format!("Invalid fillet group {}", i + 1))?;
                }
                for v in setbacks.iter().flatten() {
                    let key = x
                        .body(self.body)?
                        .obj("Vertices")?
                        .item(v.vertex)?
                        .int("TransientKey")?;
                    let mut configured = false;
                    for i in 1..=def.int("SetbackVertexCount")? {
                        let vert = def.indexed("SetbackVertexItem", i)?;
                        if vert.obj("Vertex")?.int("TransientKey")? != key {
                            continue;
                        }
                        readings.extend(v.configure(&x.body(self.body)?, &vert, x.d)?);
                        configured = true;
                        break;
                    }
                    ensure!(configured, "No eligible setback at vertex {}", v.vertex);
                }
            }
            FaceRound {
                first,
                second,
                radius_mm,
            } => {
                def.call(
                    "AddFaceSet",
                    vec![
                        face(first)?,
                        face(second)?,
                        (radius_mm / 10.).into(),
                        chain.into(),
                    ],
                )?;
            }
            FullRound {
                first,
                center,
                second,
            } => {
                def.call(
                    "AddFullRoundSet",
                    vec![face(first)?, face(center)?, face(second)?, chain.into()],
                )?;
            }
            Chamfer { .. } => unreachable!(),
        }
        let native_smooth = native_smooth_argument(smooth);
        let obj=fillets.make("Add",vec![def.as_arg(),chain.into(),native_smooth.into(),false.into(),true.into(),keep.into()]).with_context(||format!("Fillet '{}' on body {} failed. Check intersections, tangency and local wall thickness.",self.name,self.body))?;
        if matches!(self.shape, BlendShape::Round { .. }) {
            ensure!(
                obj.flag("SmoothRadiusTransition")? == smooth,
                "Fillet smooth transition differs from the requested value"
            );
        }
        Ok((obj, readings))
    }
    fn add_group(&self, x: &Ctx<'_>, def: &Obj, group: &EdgeGroup) -> Result<()> {
        let (set, curvature) = match group {
            EdgeGroup::Constant {
                edges,
                radius_mm,
                curvature,
            } => (
                def.make(
                    "AddConstantRadiusEdgeSet",
                    vec![
                        x.edges(self.body, edges)?.as_arg(),
                        (radius_mm / 10.).into(),
                    ],
                )?,
                curvature,
            ),
            EdgeGroup::Variable {
                edges,
                start_mm,
                end_mm,
                stations,
                curvature,
            } => {
                let set = def.make(
                    "AddVariableRadiusEdgeSet",
                    vec![
                        x.edges(self.body, edges)?.as_arg(),
                        (start_mm / 10.).into(),
                        (end_mm / 10.).into(),
                    ],
                )?;
                for v in stations.iter().flatten() {
                    let e = x.body(self.body)?.obj("Edges")?.item(v.edge)?;
                    set.call(
                        "AddIntermediateRadius",
                        vec![e.as_arg(), (v.radius_mm / 10.).into(), v.fraction.into()],
                    )?;
                }
                (set, curvature)
            }
        };
        if let Some(c) = curvature {
            set.set("ContinuityType", if *c { 61954 } else { 61953 })?;
        }
        Ok(())
    }
}
