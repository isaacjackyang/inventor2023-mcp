//! Multiple boundary loops with independent native continuity conditions.
use super::*;
use caps::Graph;
mod network;
mod route;
mod seams;
mod sheets;
mod spans;
mod topology;
use network::{Key, Network, Owner};
pub use route::PatchRoute;
pub(in crate::modeling) use sheets::sheet_seams;
use std::collections::BTreeSet;
mod paths;
mod projection;
pub use paths::*;

request!(PatchPathsRing{
    target:BodyRef,
    /// One cycle, in any order. Integers use target. Use {target,edge} for other bodies.
    edges:Vec<Member>,
    /// G0 (default), G1 or G2 on every edge of this ring.
    continuity:Option<JoinQuality>
});
request!(PatchSpec{
    name:String,
    /// Enable even-odd nesting for islands and disjoint regions. Default false.
    partition:Option<bool>,
    /// Names after the primary region, in preview order. Defaults to Name_2 etc.
    additional_names:Option<Vec<String>>,
    /// One exterior and up to eight holes, or up to sixteen loops with partition.
    rings:Vec<PatchPathsRing>,
    /// One-based outer ring index. Default: largest area vector.
    outer_ring:Option<usize>,
    /// Total length of all paths including joint gaps.
    max_perimeter_mm:f64,
    /// Per-edge approximation target, default 0.01 mm.
    chord_error_mm:Option<f64>,
    /// Required projected clearance between distinct loops, default 0.
    min_clearance_mm:Option<f64>,
    /// Optional maximum sample distance to the exterior projection plane.
    max_plane_deviation_mm:Option<f64>
});
request!(PatchPlan {
    source: Source,
    patch: PatchSpec
});

fn address(t: &BodyRef) -> Value {
    json!({"body":t.body,"work_surface":t.work_surface})
}
struct Ring<'a> {
    ids: Vec<Value>,
    joints: usize,
    edges: Vec<Obj>,
    keys: Vec<i32>,
    chain: Chain<'a>,
    perimeter: f64,
    free: bool,
}
impl PatchPathsRing {
    fn read<'a>(&self, app: &'a Obj, c: &Obj, deadline: Instant) -> Result<Ring<'a>> {
        let requested = self
            .edges
            .iter()
            .map(|e| Key::resolve(&self.target, e))
            .collect::<Result<BTreeSet<_>>>()?;
        let network = Network::read(c, &requested, deadline)?;
        ensure!(
            network.duplicates.is_empty() && network.curves.groups.is_empty(),
            "Overlapping edges from different bodies"
        );
        let mut rings = caps::cycles(&network.graph)?;
        ensure!(
            rings.len() == 1,
            "Split disconnected cycles into separate rings"
        );
        let cycle = rings.remove(0);
        let free = network.free.len() == cycle.len();
        let mut keys = vec![];
        let mut edges = vec![];
        let mut ids = vec![];
        for i in cycle {
            let e = &network.objects[&i];
            keys.push(e.int("TransientKey")?);
            ids.push(network.keys[&i].value(&self.target));
            edges.push(e.clone())
        }
        let chain = Chain::build(edges.iter().cloned().map(|e| Native::new(app, e)))?;
        ensure!(
            chain.closed,
            "Ring is not closed at the specified tolerance"
        );
        let joints = chain
            .links
            .iter()
            .zip(chain.links.iter().cycle().skip(1))
            .map(|(a, b)| distance(a.end(true), b.end(false)))
            .sum::<f64>();
        let perimeter = chain.length + joints;
        Ok(Ring {
            ids,
            edges,
            keys,
            chain,
            perimeter,
            free,
            joints: network.joints,
        })
    }
}
struct PreparedPatch<'a> {
    rings: Vec<Ring<'a>>,
    traces: Vec<Trace>,
    input: Value,
    report: Value,
    fp: String,
    view: projection::Projection,
    names: Vec<String>,
    eligible: bool,
}
impl PatchSpec {
    pub(in crate::modeling) fn validate(&self) -> Result<usize> {
        check::label(&self.name)?;
        if self.partition.unwrap_or(false) {
            ensure!(
                (1..=16).contains(&self.rings.len()),
                "Use 1..16 rings with partition"
            );
        } else {
            ensure!((1..=9).contains(&self.rings.len()), "Use 1..9 rings");
        }
        if let Some(names) = &self.additional_names {
            ensure!(
                names.is_empty() || self.partition.unwrap_or(false),
                "additional_names requires partition"
            );
            ensure!(names.len() < self.rings.len(), "Too many region names");
            let mut known = HashSet::from([self.name.to_lowercase()]);
            for n in names {
                check::label(n)?;
                ensure!(known.insert(n.to_lowercase()), "Duplicate region name");
            }
        }
        ensure!(
            self.outer_ring
                .is_none_or(|i| (1..=self.rings.len()).contains(&i)),
            "Invalid outer_ring"
        );
        ensure!(
            (1e-5..=1e7).contains(&self.max_perimeter_mm),
            "Invalid max_perimeter_mm"
        );
        ensure!(
            (1e-5..=10.).contains(&self.chord_error_mm.unwrap_or(0.01)),
            "Invalid chord_error_mm"
        );
        ensure!(
            (0.0..=1e6).contains(&self.min_clearance_mm.unwrap_or(0.)),
            "Invalid min_clearance_mm"
        );
        ensure!(
            self.max_plane_deviation_mm
                .is_none_or(|d| (0.0..=1e6).contains(&d)),
            "Invalid max_plane_deviation_mm"
        );
        let mut seen = HashSet::new();
        for ring in &self.rings {
            ring.target.validate()?;
            ensure!(
                (1..=64).contains(&ring.edges.len()),
                "Use 1..64 edges per ring"
            );
            for e in &ring.edges {
                ensure!(
                    seen.insert(Key::resolve(&ring.target, e)?),
                    "Duplicate patch edge"
                );
            }
        }
        ensure!(seen.len() <= 128, "Use up to 128 edges in total");
        Ok(seen.len())
    }
    fn prepare<'a>(&self, app: &'a Obj, c: &Obj, doc: Option<&str>) -> Result<PreparedPatch<'a>> {
        self.validate()?;
        let deadline = Instant::now() + Duration::from_secs(30);
        let error = self.chord_error_mm.unwrap_or(0.01);
        let margin = self.min_clearance_mm.unwrap_or(0.);
        let mut rings = vec![];
        let mut traces = vec![];
        let mut requests = vec![];
        for (i, r) in self.rings.iter().enumerate() {
            let ring = r
                .read(app, c, deadline)
                .with_context(|| format!("Ring {}", i + 1))?;
            let mut t = Trace::sample(&ring.chain, error, deadline)?;
            let end = t.points.pop().context("No ring samples")?;
            t.error += distance(end, t.points[0]);
            traces.push(t);
            let quality = match r.continuity.unwrap_or(JoinQuality::G0) {
                JoinQuality::G0 => "g0",
                JoinQuality::G1 => "g1",
                JoinQuality::G2 => "g2",
            };
            requests
                .push(json!({"target":address(&r.target),"edges":ring.ids,"continuity":quality}));
            rings.push(ring);
        }
        let split = self.partition.unwrap_or(false);
        let view = projection::partition(&traces, self.outer_ring.map(|i| i - 1), margin, split)?;
        let mut names = vec![self.name.clone()];
        if let Some(extra) = &self.additional_names {
            ensure!(
                extra.len() + 1 == view.regions.len(),
                "Expected {} additional_names",
                view.regions.len() - 1
            );
            names.extend(extra.iter().cloned());
        } else {
            for i in 2..=view.regions.len() {
                let name = format!("{}_{i}", self.name);
                check::label(&name)?;
                names.push(name)
            }
        }
        let regions:Vec<_>=view.regions.iter().enumerate().map(|(i,r)|json!({
            "name":names[i],"outer_ring":r.ids[0]+1,"holes":r.ids[1..].iter().map(|k|k+1).collect::<Vec<_>>(),
            "projected_area_mm2":r.area
        })).collect();
        ensure!(Instant::now() < deadline, "Multi-loop preview time limit");
        let total = rings.iter().map(|r| r.perimeter).sum::<f64>();
        ensure!(
            total <= self.max_perimeter_mm,
            "Total perimeter {total} mm exceeds max_perimeter_mm"
        );
        let depth = view.offsets.iter().copied().fold(0., f64::max);
        ensure!(
            self.max_plane_deviation_mm
                .is_none_or(|d| depth <= d + 1e-9),
            "Samples exceed max_plane_deviation_mm ({depth} mm)"
        );
        let rows:Vec<_>=rings.iter().enumerate().map(|(i,r)|json!({
            "index":i+1,"depth":view.depth[i],"parent_ring":view.parent[i].map(|k|k+1),"role":if view.depth[i]==0{"outer"}else if view.depth[i]%2==1{"hole"}else{"island"},"ring":requests[i],
            "perimeter_mm":r.perimeter,"projected_area_mm2":view.areas[i],
            "max_sample_plane_distance_mm":view.offsets[i],"max_join_mm":r.chain.max_join,
            "free_boundary":r.free,"cross_body_joints":r.joints,"outline_mm":traces[i].points,"chord_error_bound_mm":traces[i].error})).collect();
        let mut blockers = vec![];
        if doc.is_none() {
            blockers.push("Run the preview on the active part")
        }
        if rings.iter().any(|r| !r.free) {
            blockers.push("Only exposed single-use sheet edges can create a patch")
        }
        let eligible = blockers.is_empty();
        let input = json!({"name":self.name,"partition":split,"additional_names":names[1..],"rings":requests,"outer_ring":view.outer+1,"max_perimeter_mm":self.max_perimeter_mm,
            "chord_error_mm":error,"min_clearance_mm":margin,"max_plane_deviation_mm":self.max_plane_deviation_mm});
        let report = json!({"rings":rows,"outer_ring":view.outer+1,"hole_count":rings.len()-regions.len(),"regions":regions,"region_count":regions.len(),
            "projected_area_mm2":view.net,"projected_clearance_lower_mm":view.clearance,
            "normal":view.normal,"max_sample_plane_distance_mm":depth,"perimeter_mm":total,
            "can_apply":eligible,"blockers":blockers});
        let keys: Vec<_> = rings.iter().map(|r| &r.keys).collect();
        let fp = references::hash(&serde_json::to_vec(
            &json!({"document":doc,"geometry_version":c.text("ModelGeometryVersion")?,
            "keys":keys,"input":input,"report":report}),
        )?);
        Ok(PreparedPatch {
            names,
            rings,
            traces,
            input,
            report,
            fp,
            view,
            eligible,
        })
    }

    pub(in crate::modeling) fn create(&self, x: &Ctx<'_>, fp: &str) -> Result<Value> {
        let p = self.prepare(x.a, x.c, Some(&id(x.d)?))?;
        ensure!(p.eligible, "Blocked patch: {}", p.report["blockers"]);
        ensure!(
            p.fp == fp,
            "Stale multi-loop preview. Repeat inventor_patch_plan"
        );
        let mut outputs = Vec::new();
        let mut total = 0.;
        for (k, region) in p.view.regions.iter().enumerate() {
            let result = self
                .create_region(x, &p, region, &p.names[k])
                .with_context(|| format!("Patch region {}", k + 1))?;
            total += result["body"]["area_mm2"]
                .as_f64()
                .context("Missing patch area")?;
            outputs.push(result);
        }
        let mut result = outputs[0].clone();
        result["region_count"] = json!(outputs.len());
        result["total_area_mm2"] = json!(total);
        result["created_regions"] = Value::Array(outputs);
        result["preview"] = p.report;
        Ok(result)
    }
    fn create_region(
        &self,
        x: &Ctx<'_>,
        p: &PreparedPatch<'_>,
        region: &projection::Region,
        name: &str,
    ) -> Result<Value> {
        let patches = x.features()?.obj("BoundaryPatchFeatures")?;
        let def = patches.make("CreateBoundaryPatchDefinition", vec![])?;
        let loops = def.obj("BoundaryPatchLoops")?;
        for &i in &region.ids {
            let ring = &p.rings[i];
            let objects = x.collection()?;
            for e in &ring.edges {
                objects.call("Add", vec![e.as_arg()])?;
            }
            let path = loops.make("Add", vec![objects.as_arg()])?;
            let code = match self.rings[i].continuity.unwrap_or(JoinQuality::G0) {
                JoinQuality::G0 => 63489,
                JoinQuality::G1 => 63490,
                JoinQuality::G2 => 63491,
            };
            for e in &ring.edges {
                path.call("SetBoundaryCondition", vec![e.as_arg(), code.into()])?;
                ensure!(
                    i32::try_from(&path.call("GetBoundaryCondition", vec![e.as_arg()])?)? == code,
                    "Patch condition changed on ring {}",
                    i + 1
                );
            }
        }
        let shape = native::Outline {
            outlines: region
                .ids
                .iter()
                .map(|&i| p.traces[i].points.as_slice())
                .collect(),
            connectors: &[],
            projected: region.area,
            chains: region.ids.iter().map(|&i| &p.rings[i].chain).collect(),
        };
        let mut result = native::commit(x, &patches, &def, name, &shape)?;
        ensure!(result["feature"] == name, "Unexpected patch feature name");
        result["outer_ring"] = json!(region.ids[0] + 1);
        Ok(result)
    }
}
pub fn patch_plan(p: PatchPlan) -> Result<Value> {
    p.patch.validate()?;
    p.source.read(|app,_,c|{
        let plan=p.patch.prepare(app,c,p.source.document_id.as_deref())?;
        let mut result=plan.report;
        result["fingerprint"]=json!(plan.fp);
        result["surface_input"]=if plan.eligible{json!({"edit":{"action":"multi_patch","patch":plan.input,"fingerprint":plan.fp}})}else{Value::Null};
        result["scope"]=json!("Projected area and clearance use sampled traces. Inspect all regions and holes. Each region creates a separate sheet in the same transaction.");
        Ok(result)
    })
}

// Require a bijection between the created boundary components and the input
// rings. Each edge must agree with just one candidate over its interior.
pub(super) fn verify_loops(edges: &[Native<'_>], chains: &[&Chain<'_>]) -> Result<()> {
    let mut graphs = vec![Graph::new(); chains.len()];
    let deadline = Instant::now() + Duration::from_secs(30);
    for (i, e) in edges.iter().enumerate() {
        let pts = [e.point(0.25)?, e.point(0.5)?, e.point(0.75)?];
        let mut matched = None;
        for (j, chain) in chains.iter().enumerate() {
            ensure!(
                Instant::now() < deadline,
                "Patch loop verification timed out"
            );
            let mut fits = true;
            for pt in pts {
                if chain.project(pt, 1)?.gap > 1e-4 {
                    fits = false;
                    break;
                }
            }
            if fits {
                ensure!(
                    matched.replace(j).is_none(),
                    "Ambiguous patch boundary match"
                )
            }
        }
        let g = &mut graphs[matched.context("Unexpected patch edge")?];
        let ends = if distance(e.point(0.)?, e.point(1.)?) <= JOIN {
            [0, 0]
        } else {
            caps::vertices(&e.edge)?
        };
        g.insert(i as i32, ends);
    }
    for (i, g) in graphs.iter().enumerate() {
        ensure!(
            caps::cycles(g)?.len() == 1,
            "Ring {} is missing or disconnected after patch",
            i + 1
        );
    }
    Ok(())
}
