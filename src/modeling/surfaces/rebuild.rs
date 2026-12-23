//! Cut a sheet along a separating set of seams. Rebuild native BRep copies
//! from the carrier faces, ordered loops and shared edge/vertex definitions.
//! The original feature tree is not removed or redirected to the copies.
use super::*;
use std::collections::{BTreeMap, HashMap};

request!(SupportSwap {
    face: i32,
    donor: BodyRef,
    donor_face: i32
});
request!(SheetRebuild {
    /// One name for each connected component, in lowest source face index order.
    names: Vec<String>,
    target: BodyRef,
    /// Cut all of these two-sided edges. Each must separate two components.
    cut_edges: Option<Vec<i32>>,
    /// Reverse the orientation of every output sheet.
    reverse: Option<bool>,
    /// Substitute one trimmed surface with the same boundary. Copies have no downstream links.
    replace: Option<SupportSwap>
});
request!(SurfaceRebuildPlan {
    source: Source,
    rebuild: SheetRebuild
});

#[derive(Debug, PartialEq)]
struct Piece {
    faces: Vec<i32>,
    edges: usize,
    free: usize,
}
fn partition(count: i32, adj: &[Vec<i32>], cuts: &[i32]) -> Result<Vec<Piece>> {
    ensure!(
        (1..=256).contains(&count),
        "Choose a body with 1 to 256 faces"
    );
    ensure!(adj.len() <= 1024, "Choose at most 1024 body edges");
    let mut labels: Vec<_> = (0..=count).collect();
    let mut selected = HashSet::new();
    for &edge in cuts {
        ensure!(
            (1..=adj.len() as i32).contains(&edge) && selected.insert(edge),
            "Invalid or duplicate seam"
        );
        ensure!(
            adj[edge as usize - 1].len() == 2,
            "Only seams shared by two faces can be split"
        );
    }
    for (i, row) in adj.iter().enumerate() {
        ensure!(
            (1..=2).contains(&row.len()) && row.iter().all(|f| (1..=count).contains(f)),
            "Invalid face incidence"
        );
        if let [left, right] = row.as_slice() {
            ensure!(left != right, "Periodic seam is not supported");
            if !selected.contains(&(i as i32 + 1)) {
                let a = labels[*left as usize];
                let b = labels[*right as usize];
                for label in &mut labels {
                    if *label == a || *label == b {
                        *label = a.min(b);
                    }
                }
            }
        }
    }
    let mut map = BTreeMap::new();
    for face in 1..=count {
        map.entry(labels[face as usize])
            .or_insert_with(|| Piece {
                faces: vec![],
                edges: 0,
                free: 0,
            })
            .faces
            .push(face);
    }
    for (i, row) in adj.iter().enumerate() {
        let a = labels[row[0] as usize];
        let b = labels[*row.last().unwrap() as usize];
        ensure!(
            !selected.contains(&(i as i32 + 1)) || a != b,
            "Incomplete split. Select a separating chain of two-sided edges"
        );
        let left = map.get_mut(&a).unwrap();
        left.edges += 1;
        if row.len() == 1 || a != b {
            left.free += 1;
        }
        if a != b {
            let right = map.get_mut(&b).unwrap();
            right.edges += 1;
            right.free += 1;
        }
    }
    let pieces: Vec<_> = map.into_values().collect();
    ensure!(
        pieces.len() <= 16 && pieces.iter().all(|p| p.free > 0),
        "Create 1 to 16 open sheets. A closed solid skin needs a separating cut"
    );
    Ok(pieces)
}

fn target_json(b: &BodyRef) -> Value {
    json!({"work_surface":b.work_surface,"body":b.body})
}
fn loop_match(a: &Obj, first: &Obj, second: &Obj) -> Result<()> {
    let edges = first.obj("Edges")?;
    let other = second.obj("Edges")?;
    let n = edges.int("Count")?;
    ensure!(
        (1..=128).contains(&n) && n == other.int("Count")?,
        "Replacement requires matching trim edges"
    );
    let mut seen = HashSet::new();
    for i in 1..=n {
        let eval = edges.item(i)?.obj("Evaluator")?;
        let points = eval.edge_samples(8)?;
        let probe = quality::model_point(a, points[4])?;
        let mut hit = None;
        for j in 1..=n {
            let e = other.item(j)?;
            let near = xyz(&e.make("GetClosestPointTo", vec![probe.as_arg()])?)?;
            if distance(near, points[4]) <= 1e-5 {
                ensure!(hit.is_none(), "Ambiguous edge in replacement");
                hit = Some(j);
            }
        }
        let j = hit.context("Unmatched replacement edge")?;
        ensure!(seen.insert(j), "Replacement edge reused");
        let edge = other.item(j)?;
        for point in points {
            let probe = quality::model_point(a, point)?;
            let near = xyz(&edge.make("GetClosestPointTo", vec![probe.as_arg()])?)?;
            ensure!(distance(near, point) <= 1e-5, "Changed replacement trim");
        }
    }
    Ok(())
}
struct Prepared {
    body: Obj,
    pieces: Vec<Piece>,
    donor: Option<Obj>,
    fingerprint: String,
    report: Value,
}
impl SheetRebuild {
    pub(super) fn validate(&self) -> Result<()> {
        self.target.validate()?;
        ensure!(
            (1..=16).contains(&self.names.len()),
            "Supply names in component order"
        );
        let mut names = HashSet::new();
        for n in &self.names {
            check::label(n)?;
            ensure!(
                names.insert(n.to_lowercase()),
                "Choose distinct sheet names"
            );
        }
        if let Some(edges) = &self.cut_edges {
            indices(edges)?;
        }
        if let Some(r) = &self.replace {
            index(r.face)?;
            index(r.donor_face)?;
            r.donor.validate()?;
        }
        ensure!(
            self.cut_edges.is_some() || self.reverse == Some(true) || self.replace.is_some(),
            "Choose a seam, reverse or replacement"
        );
        Ok(())
    }
    fn spec(&self) -> Value {
        json!({"names":self.names, "target":target_json(&self.target), "cut_edges":self.cut_edges,
            "reverse":self.reverse.unwrap_or(false), "replace":self.replace.as_ref().map(|r|json!({"face":r.face,"donor":target_json(&r.donor),"donor_face":r.donor_face}))})
    }
    fn prepare(&self, a: &Obj, c: &Obj, document: &str) -> Result<Prepared> {
        self.validate()?;
        let body = self.target.get(c)?;
        let faces = body.obj("Faces")?;
        let edges = body.obj("Edges")?;
        let count = faces.int("Count")?;
        ensure!(
            (1..=256).contains(&count) && edges.int("Count")? <= 1024,
            "Body outside the supported topology budget"
        );
        let mut ids = HashMap::new();
        let mut keys = vec![];
        for i in 1..=count {
            let key = faces.item(i)?.int("TransientKey")?;
            ensure!(ids.insert(key, i).is_none(), "Ambiguous face identity");
            keys.push(key);
        }
        let mut adj = vec![];
        for i in 1..=edges.int("Count")? {
            let edge = edges.item(i)?;
            keys.push(edge.int("TransientKey")?);
            let around = edge.obj("Faces")?;
            let mut row = vec![];
            for j in 1..=around.int("Count")? {
                let key = around.item(j)?.int("TransientKey")?;
                row.push(*ids.get(&key).context("Face belongs to another body")?);
            }
            ensure!(
                edge.optional("StartVertex")?.is_some() && edge.optional("StopVertex")?.is_some(),
                "Use edges with explicit vertices"
            );
            adj.push(row);
        }
        let pieces = partition(count, &adj, self.cut_edges.as_deref().unwrap_or_default())?;
        ensure!(
            self.names.len() == pieces.len(),
            "Supply exactly {} feature names for these sheets",
            pieces.len()
        );
        let donor = if let Some(r) = &self.replace {
            let old = faces.item(r.face)?;
            let other = r.donor.get(c)?.obj("Faces")?.item(r.donor_face)?;
            let donor_key = other.int("TransientKey")?;
            ensure!(
                old.int("TransientKey")? != donor_key,
                "Choose a distinct replacement"
            );
            loop_match(a, &old, &other)?;
            loop_match(a, &other, &old)?;
            keys.push(donor_key);
            Some(other)
        } else {
            None
        };
        let mut report = vec![];
        for (part, name) in pieces.iter().zip(&self.names) {
            report.push(json!({"name":name,"source_faces":part.faces,"edges":part.edges,"free_edges":part.free}));
        }
        let stamp = json!({"spec":self.spec(),"document":document,"version":c.text("ModelGeometryVersion")?,"keys":keys,"incidence":adj});
        let fingerprint = references::hash(&serde_json::to_vec(&stamp)?);
        let report = json!({"sheets":report,"source_edges":adj.len(),"faces_by_edge":adj,"reversed":self.reverse.unwrap_or(false),
            "replacement":self.spec()["replace"],"fingerprint":fingerprint,"can_apply":document!="offline",
            "scope":"Produces independent native sheet copies. Source and downstream references are left intact. Requires explicit vertices and an open output per connected component. Replacement boundaries are screened in both directions and the kernel must accept the resulting trims."});
        Ok(Prepared {
            body,
            pieces,
            donor,
            fingerprint,
            report,
        })
    }
    pub(super) fn create(&self, x: &Ctx<'_>, fp: &str) -> Result<Value> {
        let p = self.prepare(x.a, x.c, &id(x.d)?)?;
        ensure!(p.fingerprint == fp, "Stale surface rebuild plan");
        // Read all native entities before adding features invalidates transient keys.
        let mut pending = vec![];
        for part in &p.pieces {
            pending.push(
                self.reconstruct(x, &p, part)
                    .with_context(|| format!("Build sheet from faces {:?}", part.faces))?,
            );
        }
        let mut created = vec![];
        for ((part, (native, witnesses)), name) in p.pieces.iter().zip(pending).zip(&self.names) {
            let feature = x
                .features()?
                .obj("NonParametricBaseFeatures")?
                .make("Add", vec![native.as_arg()])?;
            let mut result = finish_feature(feature.clone(), name)?;
            let bodies = feature.obj("SurfaceBodies")?;
            ensure!(bodies.int("Count")? == 1, "Expected one sheet");
            let out = bodies.item(1)?;
            check_sheet(x, &out, part, &witnesses)
                .with_context(|| format!("Verify sheet feature {name}"))?;
            result["verified_faces"] = json!(part.faces.len());
            result["free_edges"] = json!(part.free);
            created.push(result);
        }
        Ok(json!({"features":created,"plan":p.report,"source_retained":true}))
    }
    fn reconstruct(&self, x: &Ctx<'_>, p: &Prepared, part: &Piece) -> Result<(Obj, Vec<Witness>)> {
        let reverse = self.reverse.unwrap_or(false);
        // An isolated, substituted face has no neighbouring orientation
        // constraint. Keep the donor's exact trimmed surface (including its
        // parameter-space curves) when no reversal was requested.
        let isolated = self
            .replace
            .as_ref()
            .is_some_and(|r| part.faces == [r.face]);
        if isolated && !reverse {
            let face = p.donor.as_ref().context("Missing donor")?;
            let point = xyz(&face.obj("PointOnFace")?)?;
            let witnesses = vec![Witness {
                point,
                normal: middle::face_normal(face, point)?,
                area: face.obj("Evaluator")?.number("Area")? * 100.,
            }];
            let sheet =
                x.a.obj("TransientBRep")?
                    .make("Copy", vec![face.as_arg()])?;
            check_sheet(x, &sheet, part, &witnesses).context("Verify isolated replacement trim")?;
            return Ok((sheet, witnesses));
        }
        let def =
            x.a.obj("TransientBRep")?
                .make("CreateSurfaceBodyDefinition", vec![])?;
        let shell = def
            .obj("LumpDefinitions")?
            .make("Add", vec![])?
            .obj("FaceShellDefinitions")?
            .make("Add", vec![])?;
        let surfaces = shell.obj("FaceDefinitions")?;
        let vertices = def.obj("VertexDefinitions")?;
        let curves = def.obj("EdgeDefinitions")?;
        let faces = p.body.obj("Faces")?;
        let mut points = HashMap::new();
        let mut cache = HashMap::new();
        let mut witnesses = vec![];
        for &i in &part.faces {
            let original = faces.item(i)?;
            let replace = self.replace.as_ref().is_some_and(|r| r.face == i);
            let face = if replace {
                p.donor.as_ref().context("Missing donor")?
            } else {
                &original
            };
            let centre = xyz(&face.obj("PointOnFace")?)?;
            let mut normal = middle::face_normal(face, centre)?;
            if replace && !isolated {
                let old = xyz(&original.obj("PointOnFace")?)?;
                let side = dot(normal, middle::face_normal(&original, old)?);
                ensure!(side.abs() > 0.2, "Donor orientation is ambiguous");
                if side < 0. {
                    normal = normal.map(|v| -v);
                }
            }
            if reverse {
                normal = normal.map(|v| -v);
            }
            let geometry = face.obj("Geometry")?;
            let raw = if face.int("SurfaceType")? == 5890 {
                inspect::vector(&geometry.obj("Normal")?)?
            } else {
                middle::face_normal(&geometry, centre)?
            };
            let sign = dot(normal, raw);
            ensure!(sign.abs() > 1. - 1e-6, "Carrier normal mismatch");
            let surface = surfaces.make("Add", vec![geometry.as_arg(), (sign < 0.).into()])?;
            let loops = if isolated { face } else { &original }.obj("EdgeLoops")?;
            let wires = surface.obj("EdgeLoopDefinitions")?;
            for j in 1..=loops.int("Count")? {
                let ring = loops.item(j)?.obj("EdgeUses")?;
                let n = ring.int("Count")?;
                let uses = wires.make("Add", vec![])?.obj("EdgeUseDefinitions")?;
                for k in 1..=n {
                    let usage = ring.item(if reverse { n + 1 - k } else { k })?;
                    let edge = usage.obj("Edge")?;
                    let key = edge.int("TransientKey")?;
                    let curve = match cache.entry(key) {
                        std::collections::hash_map::Entry::Occupied(v) => v.into_mut(),
                        std::collections::hash_map::Entry::Vacant(slot) => {
                            let start = edge.obj("StartVertex")?;
                            let stop = edge.obj("StopVertex")?;
                            let mut args = vec![];
                            for vertex in [&start, &stop] {
                                let key = vertex.int("TransientKey")?;
                                let point = match points.entry(key) {
                                    std::collections::hash_map::Entry::Occupied(v) => v.into_mut(),
                                    std::collections::hash_map::Entry::Vacant(v) => v.insert(
                                        vertices
                                            .make("Add", vec![vertex.obj("Point")?.as_arg()])?,
                                    ),
                                };
                                args.push(point.as_arg());
                            }
                            let linear = matches!(edge.int("GeometryType")?, 5122 | 5123);
                            let shape = if linear {
                                x.a.obj("TransientGeometry")?.make(
                                    "CreateLineSegment",
                                    vec![start.obj("Point")?.as_arg(), stop.obj("Point")?.as_arg()],
                                )?
                            } else {
                                edge.obj("Geometry")?
                            };
                            args.push(shape.as_arg());
                            let curve = curves.make("Add", args)?;
                            if !linear {
                                curve.set("IsParamReversed", edge.flag("IsParamReversed")?)?;
                            }
                            slot.insert(curve)
                        }
                    };
                    uses.call(
                        "Add",
                        vec![
                            curve.as_arg(),
                            (usage.flag("IsOpposedToEdge")? ^ reverse).into(),
                        ],
                    )?;
                }
            }
            witnesses.push(Witness {
                point: centre,
                normal,
                area: face.obj("Evaluator")?.number("Area")? * 100.,
            });
        }
        let options =
            x.a.obj("TransientObjects")?
                .make("CreateNameValueMap", vec![])?;
        for name in ["DoStitch", "MergeFaces"] {
            options.call("Add", vec![name.into(), false.into()])?;
        }
        let sheet = def.transient_body(&options)?;
        check_sheet(x, &sheet, part, &witnesses).context("Verify native transient sheet")?;
        Ok((sheet, witnesses))
    }
}

struct Witness {
    point: P3,
    normal: P3,
    area: f64,
}
fn check_sheet(x: &Ctx<'_>, out: &Obj, part: &Piece, witnesses: &[Witness]) -> Result<()> {
    ensure!(!out.flag("IsSolid")?, "Expected open sheet");
    let faces = out.obj("Faces")?;
    let edges = out.obj("Edges")?;
    ensure!(
        faces.int("Count")? as usize == part.faces.len()
            && edges.int("Count")? as usize == part.edges,
        "Unexpected topology"
    );
    let mut free = 0;
    for i in 1..=edges.int("Count")? {
        free += usize::from(edges.item(i)?.obj("Faces")?.int("Count")? == 1);
    }
    ensure!(free == part.free, "Unexpected free seams");
    let mut used = HashSet::new();
    for w in witnesses {
        let pt = x.p3(w.point)?;
        let mut matched = None;
        for i in 1..=faces.int("Count")? {
            if used.contains(&i) {
                continue;
            }
            let face = faces.item(i)?;
            let point = xyz(&face.make("GetClosestPointTo", vec![pt.as_arg()])?)?;
            if distance(point, w.point) <= 1e-5 {
                ensure!(matched.is_none(), "Ambiguous reconstructed face");
                ensure!(
                    dot(middle::face_normal(&face, point)?, w.normal) > 1. - 1e-6,
                    "Face normal mismatch"
                );
                let area = face.obj("Evaluator")?.number("Area")? * 100.;
                ensure!(
                    (area - w.area).abs() <= 1e-4 + w.area * 1e-5,
                    "Changed face area"
                );
                matched = Some(i);
            }
        }
        used.insert(matched.context("Missing reconstructed face")?);
    }
    Ok(())
}
pub fn surface_rebuild_plan(p: SurfaceRebuildPlan) -> Result<Value> {
    p.source.read(|a,_,c|{
        let document=p.source.document_id.as_deref();
        let result=p.rebuild.prepare(a,c,document.unwrap_or("offline"))?;
        let mut report=result.report;
        if document.is_some(){
            report["surface_input"]=json!({"edit":{"action":"rebuild_sheet","rebuild":p.rebuild.spec(),"fingerprint":result.fingerprint}});
        }
        Ok(report)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn split_is_a_cut_set_not_an_arbitrary_edge_list() -> Result<()> {
        let edges = [
            vec![1, 2],
            vec![2, 3],
            vec![3, 1],
            vec![1],
            vec![2],
            vec![3],
        ];
        assert!(partition(3, &edges, &[1]).is_err());
        assert!(partition(3, &edges, &[4]).is_err());
        assert!(partition(3, &edges, &[1, 1]).is_err());
        let result = partition(3, &edges, &[1, 3])?;
        assert_eq!(
            result,
            vec![
                Piece {
                    faces: vec![1],
                    edges: 3,
                    free: 3
                },
                Piece {
                    faces: vec![2, 3],
                    edges: 5,
                    free: 4
                }
            ]
        );
        Ok(())
    }
    #[test]
    fn closed_solid_needs_a_complete_cut() {
        let edges = [
            vec![1, 2],
            vec![1, 3],
            vec![1, 4],
            vec![2, 3],
            vec![2, 4],
            vec![3, 4],
        ];
        assert!(partition(4, &edges, &[]).is_err());
        assert!(partition(4, &edges, &[1, 2, 3]).is_ok());
        assert!(partition(4, &[vec![1, 2, 3]], &[]).is_err());
    }
}
