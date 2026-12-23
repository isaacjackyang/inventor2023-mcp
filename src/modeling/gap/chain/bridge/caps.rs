//! Find inner face loops and assemble multi-face free rims by native vertex identity.
//! A face loop on a solid is useful for measurement but never an editable opening.
use super::*;
use std::collections::{BTreeMap, BTreeSet};

request!(CapPlan {
    source: Source,
    cap: CapSpec
});
request!(CapSpec {
    name:String, target:BodyRef,
    /// Optional face index restricts discovery to the inner loops of that face.
    face:Option<i32>,
    /// Select a single opening by any one of its edges.
    seed_edge:Option<i32>,
    /// A multi-face free rim may be an exterior. Confirm one by seed after inspecting its outline.
    confirm_rim:Option<bool>,
    /// Maximum opening perimeter in mm, including gaps at joins.
    max_perimeter_mm:f64,
    /// Arc-to-chord error for the projected outline. Default 0.01 mm.
    chord_error_mm:Option<f64>,
    /// G0, G1 or G2, default G0.
    continuity:Option<JoinQuality>
});
const MAX_EDGES: usize = 64;
const MAX_LOOPS: usize = 32;
pub(super) type Graph = BTreeMap<i32, [i32; 2]>;

pub(super) fn cycles(graph: &Graph) -> Result<Vec<Vec<i32>>> {
    let mut incident = BTreeMap::<i32, Vec<i32>>::new();
    let mut unused = BTreeSet::new();
    for (&i, ends) in graph {
        unused.insert(i);
        for v in ends {
            incident.entry(*v).or_default().push(i)
        }
    }
    ensure!(
        incident.values().all(|es| es.len() == 2),
        "Open or branching rim. Each boundary vertex must have exactly two incident ends"
    );
    let mut result = Vec::new();
    while let Some(start) = unused.pop_first() {
        let [first, mut v] = graph[&start];
        let mut path = vec![start];
        while v != first {
            let i = incident[&v]
                .iter()
                .copied()
                .find(|i| unused.contains(i))
                .context("Rim revisits a vertex")?;
            unused.remove(&i);
            let [a, b] = graph[&i];
            v = if a == v { b } else { a };
            path.push(i);
        }
        result.push(path);
    }
    Ok(result)
}
pub(super) fn vertices(edge: &Obj) -> Result<[i32; 2]> {
    Ok([
        edge.obj("StartVertex")?.int("TransientKey")?,
        edge.obj("StopVertex")?.int("TransientKey")?,
    ])
}
struct Opening {
    face: Option<i32>,
    edges: Vec<i32>,
}
struct Scan {
    edges: Obj,
    solid: bool,
    outer: usize,
    openings: Vec<Opening>,
}
struct Plan<'a> {
    chain: Chain<'a>,
    edges: Vec<Obj>,
    points: Vec<P3>,
    projected: f64,
    input: Value,
    report: Value,
    fp: String,
    eligible: bool,
}
pub(super) fn free(edge: &Obj) -> Result<bool> {
    Ok(edge.obj("EdgeUses")?.int("Count")? == 1 && edge.obj("Faces")?.int("Count")? == 1)
}
fn clock(deadline: Instant) -> Result<()> {
    ensure!(
        Instant::now() < deadline,
        "Opening scan timed out. Restrict the face or select a smaller body"
    );
    Ok(())
}

impl CapSpec {
    pub(in crate::modeling) fn validate(&self, write: bool) -> Result<()> {
        check::label(&self.name)?;
        self.target.validate()?;
        if let Some(f) = self.face {
            check::index(f)?
        }
        if let Some(e) = self.seed_edge {
            check::index(e)?
        }
        ensure!(
            !write || self.seed_edge.is_some(),
            "Use a seed_edge returned by inventor_cap_plan"
        );
        if self.confirm_rim.unwrap_or(false) {
            ensure!(
                self.seed_edge.is_some() && self.face.is_none(),
                "confirm_rim requires one seed_edge and no face"
            );
        }
        ensure!(
            (1e-5..=1e7).contains(&self.max_perimeter_mm),
            "Invalid max_perimeter_mm"
        );
        ensure!(
            (1e-5..=10.).contains(&self.chord_error_mm.unwrap_or(0.01)),
            "Invalid chord_error_mm"
        );
        Ok(())
    }
    fn scan(&self, c: &Obj, deadline: Instant) -> Result<Scan> {
        let body = self.target.get(c)?;
        let solid = body.flag("IsSolid")?;
        let edges = body.obj("Edges")?;
        let faces = body.obj("Faces")?;
        let n = faces.int("Count")?;
        let m = edges.int("Count")?;
        ensure!(
            (1..=20000).contains(&m),
            "Expected a body with 1..20000 edges"
        );
        ensure!(
            self.face.is_some() || n <= 5000,
            "Select a face on bodies with more than 5000 faces"
        );
        ensure!(
            self.face.is_none_or(|f| f <= n) && self.seed_edge.is_none_or(|i| i <= m),
            "Face or seed_edge outside body"
        );
        let em = select::by_key(&edges)?;
        ensure!(em.len() == m as usize, "Ambiguous edge keys");
        let mut openings = Vec::new();
        let mut outer = 0;
        let mut multi = Graph::new();
        let mut complete = BTreeSet::new();
        let mut owners = BTreeMap::new();
        let include_rims = !solid && self.face.is_none();
        for i in self.face.unwrap_or(1)..=self.face.unwrap_or(n) {
            clock(deadline)?;
            let loops = faces.item(i)?.obj("EdgeLoops")?;
            for j in 1..=loops.int("Count")? {
                let lp = loops.item(j)?;
                let exterior = lp.flag("IsOuterEdgeLoop")?;
                if exterior {
                    outer += 1
                }
                if exterior && !include_rims {
                    continue;
                }
                let ids = select::translate(&lp.obj("Edges")?, &em)?;
                if include_rims {
                    let mut singles = Vec::new();
                    for &id in &ids {
                        let edge = edges.item(id)?;
                        if free(&edge)? {
                            singles.push((id, edge))
                        }
                    }
                    if singles.len() == ids.len() {
                        complete.extend(ids.iter().copied());
                    } else {
                        for (id, edge) in singles {
                            multi.insert(id, vertices(&edge)?);
                            owners.insert(id, i);
                        }
                    }
                }
                if exterior || self.seed_edge.is_some_and(|s| !ids.contains(&s)) {
                    continue;
                }
                ensure!(!ids.is_empty(), "Empty interior loop");
                openings.push(Opening {
                    face: Some(i),
                    edges: ids,
                });
            }
        }
        for ids in cycles(&multi)? {
            if self.seed_edge.is_some_and(|s| !ids.contains(&s)) {
                continue;
            }
            ensure!(
                !ids.iter().any(|i| complete.contains(i)),
                "Rim overlaps another loop"
            );
            if ids.iter().map(|i| owners[i]).collect::<BTreeSet<_>>().len() >= 2 {
                openings.push(Opening {
                    face: None,
                    edges: ids,
                })
            }
        }
        ensure!(
            openings.len() <= MAX_LOOPS,
            "More than 32 openings. Narrow the query by face or seed_edge"
        );
        if self.seed_edge.is_some() {
            ensure!(
                openings.len() == 1,
                "Seed must identify one inner loop or multi-face free rim. Face exteriors are excluded"
            );
        }
        Ok(Scan {
            edges,
            solid,
            outer,
            openings,
        })
    }

    fn prepare<'a>(
        &self,
        app: &'a Obj,
        c: &Obj,
        doc: Option<&str>,
        scan: &Scan,
        opening: &Opening,
        deadline: Instant,
    ) -> Result<Plan<'a>> {
        clock(deadline)?;
        ensure!(opening.edges.len() <= MAX_EDGES, "Opening exceeds 64 edges");
        ensure!(
            opening.face.is_none() || !self.confirm_rim.unwrap_or(false),
            "confirm_rim is only valid on a multi-face rim"
        );
        let mut ids = opening.edges.clone();
        if ids.len() > 1 {
            let mut graph = Graph::new();
            for &i in &ids {
                let edge = scan.edges.item(i)?;
                ensure!(
                    graph.insert(i, vertices(&edge)?).is_none(),
                    "Repeated edge in opening"
                );
            }
            let mut rings = cycles(&graph)?;
            ensure!(rings.len() == 1, "Expected one connected rim");
            ids = rings.remove(0);
        }
        let mut edges = Vec::new();
        let mut keys = Vec::new();
        let mut exposed = true;
        for &i in &ids {
            let e = scan.edges.item(i)?;
            exposed &= free(&e)?;
            keys.push(e.int("TransientKey")?);
            edges.push(e);
        }
        let chain = Chain::build(edges.iter().cloned().map(|e| Native::new(app, e)))?;
        ensure!(chain.closed, "Opening is not geometrically closed");
        let gaps: f64 = chain
            .links
            .iter()
            .zip(chain.links.iter().cycle().skip(1))
            .map(|(a, b)| distance(a.end(true), b.end(false)))
            .sum();
        let perimeter = chain.length + gaps;
        let error = self.chord_error_mm.unwrap_or(0.01);
        let mut trace = Trace::sample(&chain, error, deadline)?;
        let end = trace.points.pop().context("No samples")?;
        let deviation = trace.error + distance(end, trace.points[0]);
        let (normal, projected, depth) = geometry::boundary(&trace.points)?;
        let quality = match self.continuity.unwrap_or(JoinQuality::G0) {
            JoinQuality::G0 => "g0",
            JoinQuality::G1 => "g1",
            JoinQuality::G2 => "g2",
        };
        let confirmed = self.confirm_rim.unwrap_or(false);
        let input = json!({"name":self.name,"target":{"body":self.target.body,"work_surface":self.target.work_surface},
            "face":opening.face,"seed_edge":self.seed_edge.unwrap_or(ids[0]),"confirm_rim":confirmed,
            "chord_error_mm":error,"max_perimeter_mm":self.max_perimeter_mm,"continuity":quality});
        let mut blockers = vec![];
        if doc.is_none() {
            blockers.push("Preview the active part before applying")
        }
        if scan.solid || !exposed {
            blockers.push("Only free sheet boundaries with one edge use are editable")
        }
        if opening.face.is_none() && !confirmed {
            blockers.push("Check for an exterior and repeat with seed_edge and confirm_rim=true")
        }
        if perimeter > self.max_perimeter_mm {
            blockers.push("Opening exceeds max_perimeter_mm")
        }
        let eligible = blockers.is_empty();
        let report = json!({"kind":if opening.face.is_some(){"inner_loop"}else{"multi_face_rim"},
            "face":opening.face,"edges":ids,"free_boundary":exposed&&!scan.solid,
            "perimeter_mm":perimeter,"max_join_mm":chain.max_join,"chord_error_bound_mm":deviation,
            "normal":normal,"projected_area_mm2":projected,"max_sample_plane_distance_mm":depth,
            "outline_mm":trace.points,"sample_count":trace.points.len(),"can_apply":eligible,"blockers":blockers});
        let fp = references::hash(&serde_json::to_vec(
            &json!({"document":doc,"geometry_version":c.text("ModelGeometryVersion")?,
            "keys":keys,"cap":input,"report":report}),
        )?);
        Ok(Plan {
            chain,
            edges,
            points: trace.points,
            projected,
            input,
            report,
            fp,
            eligible,
        })
    }
    pub(in crate::modeling) fn create(&self, x: &Ctx<'_>, fingerprint: &str) -> Result<Value> {
        self.validate(true)?;
        let deadline = Instant::now() + Duration::from_secs(30);
        let scan = self.scan(x.c, deadline)?;
        let p = self.prepare(
            x.a,
            x.c,
            Some(&id(x.d)?),
            &scan,
            &scan.openings[0],
            deadline,
        )?;
        ensure!(p.eligible, "Cannot apply cap: {}", p.report["blockers"]);
        ensure!(
            p.fp == fingerprint,
            "Stale cap preview. Run inventor_cap_plan again"
        );
        let collection = x.collection()?;
        for e in &p.edges {
            collection.call("Add", vec![e.as_arg()])?;
        }
        let patches = x.features()?.obj("BoundaryPatchFeatures")?;
        let def = patches.make("CreateBoundaryPatchDefinition", vec![])?;
        let path = def
            .obj("BoundaryPatchLoops")?
            .make("Add", vec![collection.as_arg()])?;
        let code = match self.continuity.unwrap_or(JoinQuality::G0) {
            JoinQuality::G0 => 63489,
            JoinQuality::G1 => 63490,
            JoinQuality::G2 => 63491,
        };
        for e in &p.edges {
            path.call("SetBoundaryCondition", vec![e.as_arg(), code.into()])?;
            ensure!(
                i32::try_from(&path.call("GetBoundaryCondition", vec![e.as_arg()])?)? == code,
                "Cap continuity changed"
            );
        }
        let shape = native::Outline {
            outlines: vec![&p.points],
            connectors: &[],
            projected: p.projected,
            chains: vec![&p.chain],
        };
        let mut result = native::commit(x, &patches, &def, &self.name, &shape)?;
        result["preview"] = p.report;
        result["continuity"] = p.input["continuity"].clone();
        Ok(result)
    }
}

pub fn cap_plan(p: CapPlan) -> Result<Value> {
    p.cap.validate(false)?;
    p.source.read(|app,_,c|{
        let deadline=Instant::now()+Duration::from_secs(30);
        let scan=p.cap.scan(c,deadline)?;
        let mut items=vec![];
        let mut rejected=vec![];
        for op in &scan.openings{
            clock(deadline)?;
            match p.cap.prepare(app,c,p.source.document_id.as_deref(),&scan,op,deadline){
                Ok(plan)=>{
                    let mut row=plan.report;
                    row["fingerprint"]=json!(plan.fp);
                    row["cap"]=plan.input;
                    row["surface_input"]=if plan.eligible{
                        json!({"edit":{"action":"cap","cap":row["cap"],"fingerprint":plan.fp}})
                    }else{Value::Null};
                    items.push(row)
                }
                Err(e) if p.cap.seed_edge.is_none()=>rejected.push(json!({"face":op.face,"edge_count":op.edges.len(),"error":format!("{e:#}")})),
                Err(e)=>return Err(e)
            }
        }
        clock(deadline)?;
        Ok(json!({"solid":scan.solid,"outer_face_loops":scan.outer,"items":items,
            "rejected":rejected,"total":scan.openings.len(),
            "scope":"Projected outline only. Inspect multi-face rims for exteriors. Each cap creates a separate sheet. Refresh after each edit."}))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn shuffled_cycles_with_reversed_edges() {
        for n in 1..=64 {
            for seed in 0..8 {
                let mut graph = Graph::new();
                for i in 0..n {
                    let v = |k: i32| 1001 + 19 * (k % n);
                    let mut ends = [v(i), v(i + 1)];
                    if (i + seed) % 3 == 0 {
                        ends.reverse()
                    }
                    graph.insert(1 + (i * 67 + seed) % n, ends);
                }
                let rings = cycles(&graph).unwrap();
                assert_eq!(rings.len(), 1);
                let r = &rings[0];
                assert_eq!(r[0], 1);
                assert_eq!(r.iter().copied().collect::<BTreeSet<_>>().len(), n as usize);
                for (i, j) in r.iter().zip(r.iter().cycle().skip(1)) {
                    assert!(graph[i].iter().any(|v| graph[j].contains(v)));
                }
            }
        }
    }
    #[test]
    fn separate_rims_and_branch_rejection() {
        let mut graph = Graph::from([
            (5, [1, 2]),
            (2, [1, 2]),
            (1, [4, 4]),
            (9, [9, 10]),
            (7, [11, 9]),
            (8, [10, 11]),
        ]);
        assert_eq!(
            cycles(&graph).unwrap(),
            vec![vec![1], vec![2, 5], vec![7, 9, 8]]
        );
        graph.insert(10, [4, 1]);
        assert!(cycles(&graph).is_err());
        graph.remove(&10);
        graph.insert(11, [1, 1]);
        assert!(cycles(&graph).is_err());
        assert!(cycles(&Graph::from([(1, [3, 4]), (2, [4, 5])])).is_err());
    }
    #[test]
    fn rotated_closed_caps_project_concave_areas() {
        for n in 0..64 {
            let a = n as f64 * 0.1;
            let points = [
                [0., 0.],
                [10., 0.],
                [10., 10.],
                [6., 10.],
                [6., 2.],
                [4., 2.],
                [4., 10.],
                [0., 10.],
            ];
            let mut outline = points.map(|[x, y]| [20. + x * a.cos(), -70. + y, 15. + x * a.sin()]);
            let (normal, area, depth) = geometry::boundary(&outline).unwrap();
            assert!((area - 84.).abs() < 1e-9 && depth < 1e-9);
            outline.reverse();
            let (other, _, _) = geometry::boundary(&outline).unwrap();
            assert!((dot(normal, other) + 1.).abs() < 1e-9);
            outline.swap(0, 1);
            assert!(geometry::boundary(&outline).is_err());
        }
    }
}
