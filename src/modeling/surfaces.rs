use super::*;
use check::{Symbols, index, indices};
use select::{distance, dot, normal, sub};

mod rebuild;
pub use rebuild::*;
mod midwall;
pub use midwall::*;
mod coverage;
pub use coverage::*;
mod extension;
pub use extension::G2Extension;

fn reviewed_hash(fp: &str) -> Result<()> {
    ensure!(
        fp.len() == 64 && fp.bytes().all(|v| v.is_ascii_hexdigit()),
        "Supply the fingerprint returned by the corresponding plan"
    );
    Ok(())
}

request!(BodyRef{
    /// Index within WorkSurfaces when provided. Omit to use part SurfaceBodies.
    work_surface:Option<i32>,body:i32
});
impl BodyRef {
    pub(super) fn validate(&self) -> Result<()> {
        if let Some(i) = self.work_surface {
            index(i)?;
        }
        index(self.body)
    }
    pub(super) fn get(&self, c: &Obj) -> Result<Obj> {
        if let Some(i) = self.work_surface {
            return c
                .obj("WorkSurfaces")?
                .item(i)?
                .obj("SurfaceBodies")?
                .item(self.body);
        }
        c.obj("SurfaceBodies")?.item(self.body)
    }
}
choices!(JoinQuality { G0, G1, G2 });
choices!(Rule {
    Tangent,
    Normal,
    Sweep
});
request!(SculptSide{work_surface:Option<i32>,plane:Option<String>,direction:Direction});
request!(SurfaceEdit {
    edit: SurfaceAction
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum SurfaceAction {
    /// Create independent copies, cutting along separating seams, reversing or changing a trimmed surface. Use inventor_surface_rebuild_plan.
    RebuildSheet {
        rebuild: Box<SheetRebuild>,
        fingerprint: String,
    },
    /// Uniform sampled wall on freeform supports. Use inventor_freeform_mid_plan.
    FreeformMid {
        wall: Box<FreeformWall>,
        fingerprint: String,
    },
    /// Bound a native curvature-continuous extension by a closed mixed-surface contour and verify along the support edges.
    ExtendG2 { extension: G2Extension },
    Stitch {
        name: String,
        work_surfaces: Vec<i32>,
        tolerance_mm: f64,
        keep_surface: bool,
        /// Optional seam verification. With fit, tolerance_mm is an upper limit.
        fit: Option<StitchFit>,
    },
    /// Remove a named stitch feature while retaining inputs. Not a generic solid decomposer.
    Unstitch {
        feature: String,
        confirm_name: String,
    },
    DeleteFaces {
        name: String,
        target: BodyRef,
        faces: Vec<i32>,
        heal: bool,
    },
    Ruled {
        name: String,
        target: BodyRef,
        edge_face_pairs: Vec<[i32; 2]>,
        rule: Rule,
        axis: Option<String>,
        distance_mm: f64,
        flip: Option<bool>,
        draft_deg: Option<f64>,
    },
    Sculpt {
        name: String,
        boundaries: Vec<SculptSide>,
        operation: Operation,
        body: Option<i32>,
    },
    /// Create all verified regions and holes returned by inventor_patch_plan.
    MultiPatch {
        patch: PatchSpec,
        fingerprint: String,
    },
    /// Close a single verified boundary from inventor_cap_plan.
    Cap { cap: CapSpec, fingerprint: String },
    /// Build a new boundary patch from a verified inventor_bridge_plan preview.
    Bridge {
        bridge: BridgeSpec,
        fingerprint: String,
    },
    Patch {
        name: String,
        target: BodyRef,
        edges: Vec<i32>,
        continuity: JoinQuality,
        tangent_weight: Option<f64>,
    },
    Offset {
        name: String,
        target: BodyRef,
        faces: Vec<i32>,
        distance_mm: f64,
        direction: Direction,
        chain: Option<bool>,
    },
    Thicken {
        name: String,
        work_surface: i32,
        distance_mm: f64,
        direction: Direction,
        operation: Operation,
    },
    /// Offset the first trimmed face to the middle of two matched analytic supports.
    MidSurface {
        name: String,
        body: i32,
        first: i32,
        second: i32,
        near_mm: Option<P3>,
    },
    PlanarMidSurface {
        name: String,
        body: i32,
        first: i32,
        second: i32,
    },
    /// Split selected work-surface faces then remove one region at a unique point on it.
    Trim {
        name: String,
        target: BodyRef,
        faces: Vec<i32>,
        plane: String,
        discard_at_mm: P3,
    },
    Unwrap {
        name: String,
        body: i32,
        faces: Vec<i32>,
        chain: Option<bool>,
        merge: Option<bool>,
    },
}
impl SurfaceEdit {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        use SurfaceAction::*;
        let name = match &self.edit {
            Stitch {
                name,
                work_surfaces,
                tolerance_mm,
                keep_surface,
                fit,
            } => {
                indices(work_surfaces)?;
                ensure!(
                    *tolerance_mm >= 0. && *tolerance_mm <= 100.,
                    "Check stitch tolerance"
                );
                if let Some(fit) = fit {
                    fit.validate(work_surfaces, *tolerance_mm, *keep_surface)?;
                }
                name
            }
            RebuildSheet {
                rebuild,
                fingerprint,
            } => {
                reviewed_hash(fingerprint)?;
                rebuild.validate()?;
                s.budget += rebuild.names.len();
                for name in &rebuild.names {
                    s.add("feature", name)?;
                }
                return Ok(());
            }
            FreeformMid { wall, fingerprint } => {
                reviewed_hash(fingerprint)?;
                wall.validate()?;
                s.budget += wall.grid.unwrap_or(5).pow(2);
                &wall.name
            }
            ExtendG2 { extension } => {
                extension.validate()?;
                s.budget += extension.perimeter.len();
                &extension.name
            }
            Unstitch {
                feature,
                confirm_name,
            } => {
                ensure!(feature == confirm_name, "Repeat the exact stitch name");
                return s.needs("feature", feature);
            }
            DeleteFaces {
                name,
                target,
                faces,
                ..
            } => {
                target.validate()?;
                indices(faces)?;
                name
            }
            Ruled {
                name,
                target,
                edge_face_pairs,
                rule,
                axis,
                distance_mm,
                draft_deg,
                ..
            } => {
                target.validate()?;
                indices(&edge_face_pairs.iter().map(|p| p[0]).collect::<Vec<_>>())?;
                for p in edge_face_pairs {
                    index(p[1])?;
                }
                ensure!(
                    (*rule == Rule::Sweep) == axis.is_some(),
                    "Sweep rule requires an axis"
                );
                if let Some(n) = axis {
                    s.needs("axis", n)?;
                }
                positive(*distance_mm)?;
                if let Some(v) = draft_deg {
                    check::taper(*v)?;
                }
                name
            }
            Sculpt {
                name,
                boundaries,
                operation,
                body,
            } => {
                ensure!(
                    (1..=128).contains(&boundaries.len()),
                    "Supply 1-128 boundaries"
                );
                ensure!(
                    matches!(
                        operation,
                        Operation::Join | Operation::Cut | Operation::NewBody
                    ),
                    "Sculpt supports join, cut and new_body"
                );
                if let Some(i) = body {
                    index(*i)?;
                    ensure!(
                        *operation != Operation::NewBody,
                        "New body cannot target another body"
                    );
                }
                for side in boundaries {
                    ensure!(
                        side.work_surface.is_some() != side.plane.is_some(),
                        "Choose plane or work_surface"
                    );
                    if let Some(i) = side.work_surface {
                        index(i)?;
                    }
                    if let Some(n) = &side.plane {
                        s.needs("plane", n)?;
                    }
                }
                name
            }
            MultiPatch { patch, fingerprint } => {
                s.budget += patch.validate()?;
                if patch.partition.unwrap_or(false) {
                    let names = patch
                        .additional_names
                        .as_ref()
                        .context("Use additional_names returned by inventor_patch_plan")?;
                    for n in names {
                        s.add("feature", n)?;
                    }
                }
                ensure!(
                    fingerprint.len() == 64 && fingerprint.bytes().all(|b| b.is_ascii_hexdigit()),
                    "Use the fingerprint returned by inventor_patch_plan"
                );
                &patch.name
            }
            Cap { cap, fingerprint } => {
                cap.validate(true)?;
                ensure!(
                    fingerprint.len() == 64 && fingerprint.bytes().all(|b| b.is_ascii_hexdigit()),
                    "Use the fingerprint returned by inventor_cap_plan"
                );
                s.budget += 64;
                &cap.name
            }
            Bridge {
                bridge,
                fingerprint,
            } => {
                bridge.validate()?;
                ensure!(
                    fingerprint.len() == 64 && fingerprint.bytes().all(|b| b.is_ascii_hexdigit()),
                    "Use the fingerprint returned by inventor_bridge_plan"
                );
                s.budget += bridge.first.len() + bridge.second.len() + 2;
                &bridge.name
            }
            Patch {
                name,
                target,
                edges,
                continuity,
                tangent_weight,
            } => {
                target.validate()?;
                indices(edges)?;
                if let Some(w) = tangent_weight {
                    ensure!(
                        *w > 0. && *w <= 1e4 && *continuity != JoinQuality::G0,
                        "Invalid patch weight"
                    );
                }
                name
            }
            Offset {
                name,
                target,
                faces,
                distance_mm,
                ..
            } => {
                target.validate()?;
                indices(faces)?;
                if *distance_mm != 0. {
                    positive(*distance_mm)?;
                }
                name
            }
            Thicken {
                name,
                work_surface,
                distance_mm,
                operation,
                ..
            } => {
                index(*work_surface)?;
                positive(*distance_mm)?;
                ensure!(
                    *operation != Operation::Surface,
                    "Use offset for a surface result"
                );
                name
            }
            MidSurface {
                name,
                body,
                first,
                second,
                near_mm,
            } => {
                index(*body)?;
                indices(&[*first, *second])?;
                if let Some(p) = near_mm {
                    check::coord(*p)?;
                }
                name
            }
            PlanarMidSurface {
                name,
                body,
                first,
                second,
            } => {
                index(*body)?;
                indices(&[*first, *second])?;
                name
            }
            Trim {
                name,
                target,
                faces,
                plane,
                discard_at_mm,
            } => {
                target.validate()?;
                ensure!(target.work_surface.is_some(), "Trim requires work_surface");
                indices(faces)?;
                check::coord(*discard_at_mm)?;
                s.needs("plane", plane)?;
                s.add("feature", &format!("{name}_Split"))?;
                name
            }
            Unwrap {
                name, body, faces, ..
            } => {
                index(*body)?;
                indices(faces)?;
                name
            }
        };
        s.add("feature", name)
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let features = x.features()?;
        let work = |i: i32| x.c.obj("WorkSurfaces")?.item(i);
        let select = |target: &BodyRef, ids: &[i32]| -> Result<Obj> {
            let faces = target.get(x.c)?.obj("Faces")?;
            let list =
                x.a.obj("TransientObjects")?
                    .make("CreateFaceCollection", vec![])?;
            for &i in ids {
                list.call("Add", vec![faces.item(i)?.as_arg()])?;
            }
            Ok(list)
        };
        let offset = |selection: Obj, mm: f64, dir: Direction, op: Operation, chain: bool| {
            features.obj("ThickenFeatures")?.make(
                "Add",
                vec![
                    selection.as_arg(),
                    (mm / 10.).into(),
                    dir.code(),
                    op.code(),
                    chain.into(),
                ],
            )
        };
        use SurfaceAction::*;
        let (feature, name) = match &self.edit {
            Stitch {
                name,
                work_surfaces,
                tolerance_mm,
                keep_surface,
                fit,
            } => {
                let (used, details) = if let Some(fit) = fit {
                    fit.measure(x, *tolerance_mm)?
                } else {
                    (*tolerance_mm, Value::Null)
                };
                let list = x.collection()?;
                for &i in work_surfaces {
                    list.call("Add", vec![work(i)?.as_arg()])?;
                }
                let feature = features.obj("KnitFeatures")?.make(
                    "Add",
                    vec![list.as_arg(), (used / 10.).into(), (*keep_surface).into()],
                )?;
                if let Some(fit) = fit {
                    let bodies = feature.obj("SurfaceBodies")?;
                    ensure!(bodies.int("Count")? == 1, "Stitch must produce one body");
                    let solid = bodies.item(1)?.flag("IsSolid")?;
                    ensure!(
                        !fit.require_solid.unwrap_or(false) || solid,
                        "Stitch did not close into a solid"
                    );
                    let mut result = finish_feature(feature, name)?;
                    ensure!(
                        result["health"] == 11778,
                        "Stitch did not return a healthy feature"
                    );
                    result["solid"] = json!(solid);
                    result["seams"] = details;
                    result["tolerance_used_mm"] = json!(used);
                    return Ok(result);
                }
                (feature, name)
            }
            RebuildSheet {
                rebuild,
                fingerprint,
            } => return rebuild.create(x, fingerprint),
            FreeformMid { wall, fingerprint } => return wall.create(x, fingerprint),
            ExtendG2 { extension } => return extension.create(x),
            Unstitch { feature, .. } => {
                let knit = features.obj("KnitFeatures")?.item(feature.as_str())?;
                ensure!(knit.text("Name")? == *feature, "Exact stitch name required");
                knit.call("Delete", vec![true.into(), true.into(), true.into()])?;
                return Ok(json!({"removed_stitch":feature}));
            }
            DeleteFaces {
                name,
                target,
                faces,
                heal,
            } => (
                features
                    .obj("DeleteFaceFeatures")?
                    .make("Add", vec![select(target, faces)?.as_arg(), (*heal).into()])?,
                name,
            ),
            Ruled {
                name,
                target,
                edge_face_pairs,
                rule,
                axis,
                distance_mm,
                flip,
                draft_deg,
            } => {
                let coll = features.obj("RuledSurfaceFeatures")?;
                let pairs = coll.make("CreateRuledSurfaceEdgeFacePairs", vec![])?;
                let body = target.get(x.c)?;
                for &[e, f] in edge_face_pairs {
                    let edge = body.obj("Edges")?.item(e)?;
                    let face = body.obj("Faces")?.item(f)?;
                    pairs.call("Add", vec![edge.as_arg(), face.as_arg()])?;
                }
                let code = match rule {
                    Rule::Normal => 110337,
                    Rule::Tangent => 110338,
                    Rule::Sweep => 110339,
                };
                let mut args = vec![code.into(), pairs.as_arg(), (distance_mm / 10.).into()];
                if let Some(a) = axis {
                    args.push(x.axis(a)?.as_arg());
                }
                let def = coll.make("CreateDefinition", args)?;
                if let Some(v) = flip {
                    def.set("FlipExtendDirection", *v)?;
                }
                if let Some(a) = draft_deg {
                    def.set("DraftAngle", a.to_radians())?;
                }
                (coll.make("Add", vec![def.as_arg()])?, name)
            }
            Sculpt {
                name,
                boundaries,
                operation,
                body,
            } => {
                let coll = features.obj("SculptFeatures")?;
                let inputs = x.collection()?;
                for side in boundaries {
                    let o = if let Some(n) = &side.plane {
                        x.plane(n)?
                    } else {
                        work(side.work_surface.context("Missing surface")?)?
                    };
                    let surface = coll.make(
                        "CreateSculptSurface",
                        vec![o.as_arg(), side.direction.code()],
                    )?;
                    inputs.call("Add", vec![surface.as_arg()])?;
                }
                let mut args = vec![inputs.as_arg(), operation.code()];
                if let Some(i) = body {
                    args.push(x.body(*i)?.as_arg());
                }
                (coll.make("Add", args)?, name)
            }
            Bridge {
                bridge,
                fingerprint,
            } => return bridge.create(x, fingerprint),
            MultiPatch { patch, fingerprint } => return patch.create(x, fingerprint),
            Cap { cap, fingerprint } => return cap.create(x, fingerprint),
            Patch {
                name,
                target,
                edges,
                continuity,
                tangent_weight,
            } => {
                let edge_list = target.get(x.c)?.obj("Edges")?;
                let chain = x.collection()?;
                for &i in edges {
                    chain.call("Add", vec![edge_list.item(i)?.as_arg()])?;
                }
                let coll = features.obj("BoundaryPatchFeatures")?;
                let def = coll.make("CreateBoundaryPatchDefinition", vec![])?;
                let path = def
                    .obj("BoundaryPatchLoops")?
                    .make("Add", vec![chain.as_arg()])?;
                let code = match continuity {
                    JoinQuality::G0 => 63489,
                    JoinQuality::G1 => 63490,
                    JoinQuality::G2 => 63491,
                };
                for &i in edges {
                    let e = edge_list.item(i)?;
                    path.call("SetBoundaryCondition", vec![e.as_arg(), code.into()])?;
                    if let Some(w) = tangent_weight {
                        path.call("SetBoundaryTangentWeight", vec![e.as_arg(), (*w).into()])?;
                    }
                }
                (coll.make("Add", vec![def.as_arg()])?, name)
            }
            Offset {
                name,
                target,
                faces,
                distance_mm,
                direction,
                chain,
            } => (
                offset(
                    select(target, faces)?,
                    *distance_mm,
                    *direction,
                    Operation::Surface,
                    chain.unwrap_or(false),
                )?,
                name,
            ),
            Thicken {
                name,
                work_surface,
                distance_mm,
                direction,
                operation,
            } => (
                offset(
                    work(*work_surface)?,
                    *distance_mm,
                    *direction,
                    *operation,
                    false,
                )?,
                name,
            ),
            MidSurface {
                name,
                body,
                first,
                second,
                near_mm,
            } => {
                let (d, plan) = middle::middle(x.a, &x.body(*body)?, *first, *second, *near_mm)?;
                let feature = offset(
                    x.faces(*body, &[*first])?,
                    d.abs(),
                    if d > 0. {
                        Direction::Positive
                    } else {
                        Direction::Negative
                    },
                    Operation::Surface,
                    false,
                )?;
                let mut value = finish_feature(feature, name)?;
                value["plan"] = plan;
                return Ok(value);
            }
            PlanarMidSurface {
                name,
                body,
                first,
                second,
            } => {
                let faces = x.body(*body)?.obj("Faces")?;
                let f = faces.item(*first)?;
                let g = faces.item(*second)?;
                let d = plane_distance(&f, &g)?;
                ensure!(d.abs() > 1e-6, "Coincident faces");
                (
                    offset(
                        x.faces(*body, &[*first])?,
                        d.abs() / 2.,
                        if d > 0. {
                            Direction::Positive
                        } else {
                            Direction::Negative
                        },
                        Operation::Surface,
                        false,
                    )?,
                    name,
                )
            }
            Trim {
                name,
                target,
                faces,
                plane,
                discard_at_mm,
            } => {
                let list = x.collection()?;
                let source = target.get(x.c)?.obj("Faces")?;
                let at = x.p3(*discard_at_mm)?;
                let contains = |f: &Obj| -> Result<bool> {
                    Ok(distance(
                        xyz(&f.make("GetClosestPointTo", vec![at.as_arg()])?)?,
                        *discard_at_mm,
                    ) < 1e-5)
                };
                let mut hits = 0;
                for &i in faces {
                    let f = source.item(i)?;
                    hits += usize::from(contains(&f)?);
                    list.call("Add", vec![f.as_arg()])?;
                }
                ensure!(hits == 1, "Pick a point in exactly one input face");
                let split = features.obj("SplitFeatures")?.make(
                    "SplitFaces",
                    vec![x.plane(plane)?.as_arg(), false.into(), list.as_arg()],
                )?;
                finish_feature(split.clone(), &format!("{name}_Split"))?;
                let pieces = split.obj("Faces")?;
                let discard =
                    x.a.obj("TransientObjects")?
                        .make("CreateFaceCollection", vec![])?;
                for i in 1..=pieces.int("Count")? {
                    let f = pieces.item(i)?;
                    if contains(&f)? {
                        discard.call("Add", vec![f.as_arg()])?;
                    }
                }
                ensure!(
                    discard.int("Count")? == 1,
                    "No unique split region. Pick a point away from the boundary."
                );
                (
                    features
                        .obj("DeleteFaceFeatures")?
                        .make("Add", vec![discard.as_arg(), false.into()])?,
                    name,
                )
            }
            Unwrap {
                name,
                body,
                faces,
                chain,
                merge,
            } => {
                let coll = features.obj("UnwrapFeatures")?;
                let def = coll.make("CreateDefinition", vec![x.faces(*body, faces)?.as_arg()])?;
                if let Some(v) = chain {
                    def.set("AutomaticFaceChain", *v)?;
                }
                if let Some(v) = merge {
                    def.set("MergeResultBody", *v)?;
                }
                (coll.make("Add", vec![def.as_arg()])?, name)
            }
        };
        finish_feature(feature, name)
    }
}
pub(super) fn plane_distance(f: &Obj, g: &Obj) -> Result<f64> {
    ensure!(
        f.int("SurfaceType")? == 5890 && g.int("SurfaceType")? == 5890,
        "Choose planar faces"
    );
    let n = normal(f)?;
    ensure!(
        dot(n, normal(g)?).abs() > 1. - 1e-9,
        "Planes must be parallel"
    );
    Ok(dot(
        n,
        sub(xyz(&g.obj("PointOnFace")?)?, xyz(&f.obj("PointOnFace")?)?),
    ))
}
request!(SurfaceInfo{document_id:String,target:Option<BodyRef>,selection:Option<Selection>,offset:Option<u32>});
pub fn surface_info(a: &Obj, p: SurfaceInfo) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let mut out = if let Some(r) = p.target {
        r.validate()?;
        let b = r.get(&c)?;
        match p.selection.context("Choose faces or edges")? {
            Selection::Edges => inspect::page(&b.obj("Edges")?, p.offset, |e| {
                let mut v = inspect::edge(e)?;
                v["adjacent_faces"] = json!(e.obj("Faces")?.int("Count")?);
                v["tolerance_mm"] = json!(e.number("Tolerance").ok().map(|v| v * 10.));
                Ok(v)
            })?,
            Selection::Faces => inspect::page(&b.obj("Faces")?, p.offset, |f| {
                Ok(
                    json!({"type":inspect::surface(f.int("SurfaceType")?),"area_mm2":f.obj("Evaluator")?.number("Area")?*100.,"point_mm":xyz(&f.obj("PointOnFace")?)?,"reversed":f.flag("IsParamReversed")?,"plane_normal":normal(f).ok()}),
                )
            })?,
        }
    } else {
        ensure!(p.selection.is_none(), "Select a body first");
        inspect::page(&c.obj("WorkSurfaces")?, p.offset, |w| {
            let bodies = w.obj("SurfaceBodies")?;
            Ok(
                json!({"visible":w.flag("Visible")?,"suppressed":w.flag("Suppressed")?,"bodies":bodies.int("Count")?}),
            )
        })?
    };
    out["geometry_version"] = json!(c.text("ModelGeometryVersion")?);
    Ok(out)
}
mod search;
use search::ChainSearch;
request!(GapRequest{source:Source,first:BodyRef,second:Option<BodyRef>,tolerance_mm:f64,chain_search:Option<ChainSearch>});
type OpenEdge = (i32, P3, P3);
fn ends(b: &Obj) -> Result<(i32, Vec<OpenEdge>)> {
    let edges = b.obj("Edges")?;
    let n = edges.int("Count")?;
    ensure!(
        n <= 5000,
        "Use bodies with up to 5000 edges for gap screening"
    );
    let mut open = vec![];
    let mut total = 0;
    for i in 1..=n {
        let e = edges.item(i)?;
        if e.obj("Faces")?.int("Count")? != 1 {
            continue;
        }
        total += 1;
        if let (Some(a), Some(b)) = (e.optional("StartVertex")?, e.optional("StopVertex")?) {
            open.push((i, xyz(&a.obj("Point")?)?, xyz(&b.obj("Point")?)?));
        }
    }
    Ok((total, open))
}
pub fn gaps(p: GapRequest) -> Result<Value> {
    ensure!(
        p.tolerance_mm > 0. && p.tolerance_mm <= 100.,
        "Invalid gap tolerance"
    );
    p.first.validate()?;
    if let Some(r) = &p.second {
        r.validate()?;
    }
    if let Some(opt) = &p.chain_search {
        opt.validate(&p.first, p.second.as_ref())?;
    }
    p.source.read(|_,_,c|{
        let (n,a)=ends(&p.first.get(c)?)?;
        let other=p.second.as_ref().map(|r|ends(&r.get(c)?)).transpose()?;
        let (m,b)=other.as_ref().map_or((n,&a),|(count,v)|(*count,v));
        let mut matches=vec![];let mut total=0;
        for &(i,a1,a2) in &a{
            for &(j,b1,b2) in b{
                if other.is_none()&&i>=j{continue}
                let gap=distance(a1,b1).max(distance(a2,b2)).min(distance(a1,b2).max(distance(a2,b1)));
                if gap<=p.tolerance_mm{
                    total+=1;
                    if matches.len()<100{matches.push(json!({"first":i,"second":j,"max_endpoint_gap_mm":gap}));}
                }
            }
        }
        let mut result=json!({"single_face_edges":[n,m],"with_endpoints":[a.len(),b.len()],"candidates":matches,"total":total,
            "scope":"Endpoint pairs on single-face edges, including possible seams. Verify full curves before stitching."});
        if let Some(opt)=&p.chain_search {result["chain_search"]=search::screen(c,&p,&a,b,opt)?;}
        Ok(result)
    })
}
