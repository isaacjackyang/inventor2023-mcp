//! Read-only repair plans. Recompute the same candidate when confirming all rims.
//! Never bridge separated shells or infer whether a hole was intentional.
use super::*;
mod branches;
mod cap;
mod regions;
#[cfg(test)]
mod tests;

// Keep the single-shell API unchanged. Only partitioning accepts ownership.
macro_rules! mesh_request {
    ($name:ident, $($extra:tt)*) => {
        request!($name {
            input: MeshInput,
            $($extra)*
            /// Maximum perimeter of each candidate rim in mm, in (0, 1000000].
            max_perimeter_mm: f64,
            /// Maximum deviation from the rim plane, in [0, 1] mm. Default 0.001.
            planarity_mm: Option<f64>,
            /// Strictly closer, unambiguous boundary pairs only, in [0, 1] mm. Default 0 disables.
            weld_mm: Option<f64>,
            /// After preview, list every reviewed 1-based loop ID exactly once. Use [] if closed.
            fill_loops: Option<Vec<i32>>,
            /// Omit both fields for preview. Echo the fingerprint with fill_loops to get a verified shape.
            fingerprint: Option<String>
        });
    };
}
mesh_request!(MeshRepair,);
mesh_request!(MeshPartition,
    /// mesh_partition only. Explicitly group all surviving 1-based input face IDs at ambiguous branches. Each group must form one connected shell.
    region_faces: Option<Vec<Vec<usize>>>,
    /// mesh_partition only. Interpret strictly separated shells by alternating material and cavity. With infer_regions, only inferred material siblings (including islands) may share branch edges. Inspect material_plan before confirming.
    nested_voids: Option<bool>,
    /// mesh_partition only. Require exactly one disjoint assignment of branch exteriors. By default a planar rim must belong to one source branch sheet, clear of all shared vertices. Review every cap. Other shells must be closed. Set nested_voids to classify cavities or islands. No explicit region_faces.
    infer_regions: Option<bool>,
    /// Requires infer_regions. Assume one planar cap per simple boundary cycle. Permit transitions at branch vertices. Touching openings require an identical pairing in every topological assignment. Preview ownership, then confirm every rim.
    infer_mixed_rims: Option<bool>,
);
impl From<MeshRepair> for MeshPartition {
    fn from(p: MeshRepair) -> Self {
        Self {
            input: p.input,
            max_perimeter_mm: p.max_perimeter_mm,
            planarity_mm: p.planarity_mm,
            weld_mm: p.weld_mm,
            fill_loops: p.fill_loops,
            fingerprint: p.fingerprint,
            region_faces: None,
            nested_voids: None,
            infer_regions: None,
            infer_mixed_rims: None,
        }
    }
}

#[derive(serde::Serialize)]
struct Limits {
    max_perimeter_mm: f64,
    planarity_mm: f64,
    weld_mm: f64,
}

pub fn mesh_repair(p: impl Into<MeshPartition>) -> Result<Value> {
    review(p.into(), false)
}
pub fn mesh_partition(p: MeshPartition) -> Result<Value> {
    review(p, true)
}

enum Candidate {
    Single(Value),
    Separate(Vec<Shape>),
}

fn review(p: MeshPartition, partition: bool) -> Result<Value> {
    let nested = p.nested_voids.unwrap_or(false);
    let infer = p.infer_regions.unwrap_or(false);
    let mixed = p.infer_mixed_rims.unwrap_or(false);
    ensure!(!mixed || infer, "infer_mixed_rims requires infer_regions");
    ensure!(
        !infer || p.region_faces.is_none(),
        "infer_regions does not accept explicit region_faces"
    );
    ensure!(
        partition
            || (p.region_faces.is_none()
                && p.nested_voids.is_none()
                && p.infer_regions.is_none()
                && p.infer_mixed_rims.is_none()),
        "Only mesh_partition accepts region_faces, infer_regions or nested_voids"
    );
    if let Some(groups) = &p.region_faces {
        ensure!(
            (2..=64).contains(&groups.len())
                && groups.iter().all(|g| !g.is_empty())
                && groups.iter().map(Vec::len).sum::<usize>() <= 8192,
            "Select 2 to 64 nonempty regions and at most 8192 surviving faces"
        );
    }
    let limits = Limits {
        max_perimeter_mm: p.max_perimeter_mm,
        planarity_mm: p.planarity_mm.unwrap_or(0.001),
        weld_mm: p.weld_mm.unwrap_or(0.),
    };
    ensure!(
        limits.max_perimeter_mm > 0. && limits.max_perimeter_mm <= 1e6,
        "max_perimeter_mm must be in (0, 1000000]"
    );
    ensure!(
        (0.0..=1.).contains(&limits.planarity_mm) && (0.0..=1.).contains(&limits.weld_mm),
        "planarity_mm and weld_mm must be in [0, 1]"
    );
    ensure!(
        p.fill_loops.is_some() == p.fingerprint.is_some(),
        "Omit fingerprint and fill_loops for preview, then provide both for repair"
    );
    let run = |raw: Vec<Facet>, source: Value| -> Result<Value> {
        ensure!(
            (1..=16384).contains(&raw.len()),
            "Expected 1-16384 triangles"
        );
        // Include even discarded facets, their order and winding, plus source revisions.
        let version = if mixed && nested {
            "mesh-partition-mixed-voids-v1"
        } else if mixed {
            "mesh-partition-mixed-rims-v1"
        } else if infer && nested {
            "mesh-partition-branch-voids-v1"
        } else if infer {
            "mesh-partition-disjoint-v1"
        } else if nested || p.region_faces.is_some() {
            "mesh-partition-ownership-v1"
        } else if partition {
            "mesh-partition-v2"
        } else {
            "mesh-repair-v3"
        };
        let mut bytes = serde_json::to_vec(&(version, source, &limits))?;
        if nested || p.region_faces.is_some() {
            bytes.extend(serde_json::to_vec(&(nested, &p.region_faces))?);
        }
        for &v in raw.iter().flatten() {
            coord(v)?;
            for x in v {
                bytes.extend_from_slice(&x.to_le_bytes());
            }
        }
        let fingerprint = references::hash(&bytes);
        ensure!(
            p.fingerprint.as_ref().is_none_or(|x| x == &fingerprint),
            "Stale repair fingerprint. Preview this input and settings again"
        );
        let mut plan = Plan {
            infer_regions: infer,
            infer_mixed_rims: mixed,
            ..Plan::default()
        };
        let candidate = plan.analyze(&raw, &limits, partition, p.region_faces.as_deref(), nested);
        // A bare branch mesh has no detached boundary for a void. Keep
        // rejecting this combination of flags on such inputs.
        if !plan.branch_roots.is_empty() {
            ensure!(
                plan.cleanup.components > plan.branch_roots.len(),
                "Combined inference needs a separate closed cavity inside or surrounding a branch solid"
            );
        }
        if let Err(e) = &candidate {
            plan.blockers.push(format!("{e:#}"));
        }
        let mut result = json!({
            "fingerprint":fingerprint,"input_triangles":raw.len(),"limits":limits,
            "blockers":plan.blockers,"warnings":plan.warnings,
            "cleanup":plan.cleanup,"loops":plan.loops,
            "scope":"Read-only triangle geometry. Review every opening and weld. OBJ polygons use fan triangulation. Part facets approximate the native body."
        });
        if partition {
            result["partitionable"] = json!(candidate.is_ok());
            result["regions"] = Value::Array(plan.regions);
            if let Some(detail) = plan.material_plan {
                result["material_plan"] = detail;
            }
            if let Some(detail) = plan.branch_resolution {
                result["branch_resolution"] = detail;
            }
        } else {
            result["repairable"] = json!(candidate.is_ok());
        }
        if let Some(mut ids) = p.fill_loops {
            let repair = candidate?;
            ids.sort_unstable();
            ensure!(
                ids.into_iter().eq(1..=plan.loops.len() as i32),
                "fill_loops must contain every reviewed loop ID exactly once (use [] if closed)"
            );
            match repair {
                Candidate::Single(v) => result["repair"] = v,
                Candidate::Separate(shapes) => {
                    for (i, shape) in shapes.into_iter().enumerate() {
                        result["regions"][i]["shape"] = json!(shape);
                    }
                }
            }
        } else if let Ok(Candidate::Single(repair)) = candidate {
            result["preview"] = json!({"method":repair["method"],"metrics":repair["metrics"],
                "triangles_within_native_limit":repair["triangles_within_native_limit"]});
            if let Some(review) = repair.pointer("/winding_review") {
                result["preview"]["winding_review"] = review.clone();
            }
        }
        Ok(result)
    };
    match p.input {
        MeshInput::Triangles { triangles_mm } => run(triangles_mm, json!("triangles")),
        MeshInput::File { file } => {
            let (t, h) = file.facets()?;
            let mut v = run(
                t,
                json!(["file", file.path, h, file.scale_mm.unwrap_or(1.)]),
            )?;
            v["file_sha256"] = json!(h);
            Ok(v)
        }
        MeshInput::Shape { shape } => run(shape_facets(&shape)?, json!(["shape", shape])),
        MeshInput::Part {
            source,
            body,
            chord_mm,
        } => source.read(|_, _, c| {
            let chord = chord_mm.unwrap_or(0.05);
            ensure!(
                body >= 1 && (0.0001..=10.).contains(&chord),
                "Invalid body or chord"
            );
            let m = c.obj("SurfaceBodies")?.item(body)?.facets(chord)?;
            let mut v = run(
                m.tris.iter().map(|t| t.map(|i| m.pts[i])).collect(),
                json!([
                    "part",
                    source.path,
                    source.document_id,
                    c.text("ModelGeometryVersion")?,
                    body,
                    chord
                ]),
            )?;
            v["chord_mm"] = json!(chord);
            Ok(v)
        }),
    }
}

fn shape_facets(shape: &Shape) -> Result<Vec<Facet>> {
    // Raw triangle frames may be open or inconsistently wound. All edits
    // and all non-triangular recipes still go through the normal builder.
    if let Seed::Custom { vertices_mm, faces } = &shape.seed
        && shape.edits.as_ref().is_none_or(Vec::is_empty)
        && faces.iter().all(|f| f.len() == 3)
    {
        ensure!(
            vertices_mm.len() <= 8192 && faces.len() <= 8192,
            "Use at most 8192 custom vertices and faces"
        );
        let delta = shape.origin_mm.unwrap_or_default();
        coord(delta)?;
        // Seed::generate validates each one-based index before conversion.
        let mut cage = shape.seed.generate()?;
        for p in &mut cage.v {
            coord(*p)?;
            *p = add(*p, delta);
            coord(*p)?;
        }
        return Ok(exchange::triangles(&cage));
    }
    Ok(exchange::triangles(&shape.build()?.cage))
}

#[derive(Default, serde::Serialize)]
struct Cleanup {
    degenerate_faces: Vec<usize>,
    duplicate_faces: Vec<usize>,
    opposite_duplicates: Vec<usize>,
    welded_vertices: usize,
    welds: Vec<[P3; 2]>,
    nonmanifold_edges: usize,
    nonmanifold_vertices: usize,
    boundary_edges: usize,
    components: usize,
    winding_conflicts: usize,
    orientable: bool,
    flipped_faces: Vec<usize>,
    cap_triangles: usize,
    intersections: Option<usize>,
    verified_components: usize,
}
#[derive(Default)]
struct Plan {
    infer_regions: bool,
    infer_mixed_rims: bool,
    // Zero-based outer shell IDs when inferring nested branch meshes.
    branch_roots: BTreeSet<usize>,
    cleanup: Cleanup,
    blockers: Vec<String>,
    warnings: Vec<&'static str>,
    loops: Vec<Value>,
    regions: Vec<Value>,
    branch_resolution: Option<Value>,
    material_plan: Option<Value>,
}
fn degenerate(t: Facet) -> bool {
    let longest = sides(t)
        .into_iter()
        .map(|(a, b)| distance(a, b))
        .fold(0., f64::max);
    norm(normal(t)) <= (longest * EPS).max(1e-9)
}
fn key(mut t: Tri) -> Tri {
    t.sort_unstable();
    t
}
struct Soup {
    points: Vec<P3>,
    tris: Vec<Tri>,
    originals: Vec<usize>,
}
// For every unoriented edge, retain incidence and each face's traversal sense.
type Incidence = BTreeMap<Edge, Vec<(usize, bool)>>;
fn incidence(tris: &[Tri]) -> Incidence {
    let mut map = Incidence::new();
    for (i, t) in tris.iter().enumerate() {
        for (a, b) in edges(t) {
            map.entry(pair(a, b)).or_default().push((i, a < b));
        }
    }
    map
}

impl Soup {
    fn clean(raw: &[Facet], report: &mut Cleanup) -> Result<Self> {
        let mut ids = vec![];
        let mut keep = vec![];
        for (i, &t) in raw.iter().enumerate() {
            if degenerate(t) {
                report.degenerate_faces.push(i + 1);
            } else {
                ids.push(i + 1);
                keep.push(t);
            }
        }
        ensure!(!keep.is_empty(), "No nondegenerate faces remain");
        let (points, indexed) = index_soup(&keep)?;
        let mut seen = BTreeMap::new();
        let mut tris: Vec<Tri> = vec![];
        let mut originals = vec![];
        for (id, t) in ids.into_iter().zip(indexed) {
            let first = *seen.entry(key(t)).or_insert(tris.len());
            if first == tris.len() {
                tris.push(t);
                originals.push(id);
            } else {
                report.duplicate_faces.push(id);
                if !edges(&tris[first]).any(|e| e == (t[0], t[1])) {
                    report.opposite_duplicates.push(id);
                }
            }
        }
        Ok(Self {
            points,
            tris,
            originals,
        })
    }

    fn weld(&mut self, limit: f64, report: &mut Cleanup) -> Result<()> {
        let pre = incidence(&self.tris);
        let mut open = BTreeSet::new();
        for (&(a, b), group) in &pre {
            if group.len() == 1 {
                open.extend([a, b]);
            }
        }
        if open.is_empty() {
            return Ok(());
        }
        let p = &self.points;
        let mut order = open.into_iter().collect::<Vec<_>>();
        order.sort_by(|&i, &j| p[i][0].total_cmp(&p[j][0]));
        let mut map: Vec<_> = (0..p.len()).collect();
        let mut matched = BTreeSet::new();
        let mut checks = 0;
        for (k, &i) in order.iter().enumerate() {
            for &j in &order[k + 1..] {
                if p[j][0] - p[i][0] >= limit {
                    break;
                }
                checks += 1;
                ensure!(checks <= 2_000_000, "Weld candidate budget exceeded");
                if distance(p[i], p[j]) < limit {
                    ensure!(
                        matched.insert(i) && matched.insert(j),
                        "Ambiguous weld cluster. Reduce weld_mm"
                    );
                    map[i.max(j)] = i.min(j);
                }
            }
        }
        if matched.is_empty() {
            return Ok(());
        }
        // A weld must actually close a seam, without collapsing or inverting
        // any original triangle or converting an intact edge into a branch.
        let mut joined = BTreeSet::new();
        let mut unique = BTreeSet::new();
        let mut trial = Vec::with_capacity(self.tris.len());
        for &t in &self.tris {
            let u = t.map(|i| map[i]);
            let new = u.map(|i| p[i]);
            ensure!(
                !degenerate(new) && dot(normal(t.map(|i| p[i])), normal(new)) > 0.,
                "Weld would collapse or invert a triangle"
            );
            ensure!(unique.insert(key(u)), "Weld would create a duplicate face");
            trial.push(u);
        }
        let post = incidence(&trial);
        for (&(a, b), group) in &pre {
            let uses = post[&pair(map[a], map[b])].len();
            ensure!(
                uses <= 2 || uses == group.len(),
                "Weld would create or enlarge a branch edge"
            );
            if group.len() == 1 && uses == 2 {
                joined.extend([a, b]);
            }
        }
        ensure!(
            matched.is_subset(&joined),
            "Weld would join points without closing a seam"
        );
        for (i, &j) in map.iter().enumerate() {
            if i != j {
                report.welds.push([p[i], p[j]]);
            }
        }
        report.welded_vertices = report.welds.len();
        self.tris = trial;
        Ok(())
    }
}

// A manifold link is one path (boundary) or one cycle (interior). Counting
// edges alone would miss pinched vertices, including two shells at one point.
fn bad_link(link: &BTreeMap<usize, Vec<usize>>) -> bool {
    let Some(&start) = link.keys().next() else {
        return false;
    };
    if link.values().any(|n| n.len() > 2) {
        return true;
    }
    let mut stack = vec![start];
    let mut seen = BTreeSet::new();
    while let Some(i) = stack.pop() {
        if seen.insert(i) {
            stack.extend(&link[&i]);
        }
    }
    seen.len() != link.len()
}

impl Soup {
    fn vertex_links(&self) -> Vec<BTreeMap<usize, Vec<usize>>> {
        let mut links = vec![BTreeMap::<usize, Vec<usize>>::new(); self.points.len()];
        for t in &self.tris {
            for k in 0..3 {
                let (a, b) = (t[(k + 1) % 3], t[(k + 2) % 3]);
                links[t[k]].entry(a).or_default().push(b);
                links[t[k]].entry(b).or_default().push(a);
            }
        }
        links
    }
    // Cross edges with two incident facets only. This labels the maximal
    // sheets that can be reached without choosing a branch connection.
    fn components(&self, report: &mut Cleanup) -> (Vec<usize>, Vec<bool>) {
        report.nonmanifold_vertices = self.vertex_links().iter().filter(|m| bad_link(m)).count();
        let mut graph = vec![vec![]; self.tris.len()];
        for group in incidence(&self.tris).values() {
            match group[..] {
                [_] => report.boundary_edges += 1,
                [(i, a), (j, b)] => {
                    report.winding_conflicts += usize::from(a == b);
                    graph[i].push((j, a == b));
                    graph[j].push((i, a == b));
                }
                _ => report.nonmanifold_edges += 1,
            }
        }
        report.orientable = report.nonmanifold_edges == 0;
        let mut component = vec![usize::MAX; self.tris.len()];
        let mut flip = vec![false; self.tris.len()];
        for root in 0..self.tris.len() {
            if component[root] != usize::MAX {
                continue;
            }
            component[root] = report.components;
            report.components += 1;
            let mut stack = vec![root];
            while let Some(i) = stack.pop() {
                for &(j, change) in &graph[i] {
                    let expected = flip[i] ^ change;
                    if component[j] == usize::MAX {
                        component[j] = component[i];
                        flip[j] = expected;
                        stack.push(j);
                    } else if flip[j] != expected {
                        report.orientable = false;
                    }
                }
            }
        }
        (component, flip)
    }
    fn orient(&mut self, report: &mut Cleanup) -> Result<Vec<usize>> {
        let (component, flip) = self.components(report);
        ensure!(
            report.nonmanifold_edges == 0 && report.nonmanifold_vertices == 0,
            "Non-manifold edge or vertex after cleanup. Review separate solids with inventor_mesh_partition"
        );
        ensure!(report.orientable, "Non-orientable mesh");
        for (t, reverse) in self.tris.iter_mut().zip(flip) {
            if reverse {
                t.swap(1, 2);
            }
        }
        Ok(component)
    }
    fn rims(&self, component: &[usize]) -> Result<Vec<(usize, Polygon)>> {
        // Reverse each boundary half-edge to get the required cap direction.
        let mut next = BTreeMap::new();
        for ((lo, hi), group) in incidence(&self.tris) {
            if let [(face, forward)] = group[..] {
                let (a, b) = if forward { (hi, lo) } else { (lo, hi) };
                ensure!(
                    next.insert(a, (b, component[face])).is_none(),
                    "Branching boundary"
                );
            }
        }
        ensure!(
            next.len() <= 4096,
            "Too many open edges to review (4096 maximum)"
        );
        let mut rims = vec![];
        while let Some((&start, &(_, shell))) = next.first_key_value() {
            let mut ring = vec![];
            let mut i = start;
            loop {
                ring.push(i);
                let (j, id) = next.remove(&i).context("Broken boundary cycle")?;
                ensure!(id == shell, "Mixed component boundary");
                if j == start {
                    break;
                }
                i = j;
            }
            rims.push((shell, ring));
        }
        Ok(rims)
    }
    fn outward(&mut self, component: &[usize], count: usize) -> Result<()> {
        // Translate before integrating to avoid cancellation far from the origin.
        let mut origins = vec![None; count];
        let mut signed = vec![0.; count];
        for (t, &id) in self.tris.iter().zip(component) {
            let f = t.map(|i| self.points[i]);
            let origin = *origins[id].get_or_insert(f[0]);
            signed[id] += dot(sub(f[0], origin), normal(f));
        }
        ensure!(
            signed.iter().all(|v| v.abs() > 6e-8),
            "Zero or ambiguous signed volume in a component"
        );
        for (t, &id) in self.tris.iter_mut().zip(component) {
            if signed[id] < 0. {
                t.swap(1, 2);
            }
        }
        Ok(())
    }
}

struct Closed {
    facets: Vec<Facet>,
    component: Vec<usize>,
    // Zero for source triangles. Otherwise the one-based ID of the filled rim.
    caps: Vec<usize>,
}
impl Plan {
    fn close(&mut self, mut soup: Soup, limits: &Limits, region: Option<usize>) -> Result<Closed> {
        let original = soup.tris.clone();
        let mut owners = vec![0; original.len()];
        let mut local = Cleanup::default();
        let mut component = soup.orient(if region.is_some() {
            &mut local
        } else {
            &mut self.cleanup
        })?;
        ensure!(
            region.is_none() || local.components == 1,
            "Every assigned region must be one connected shell"
        );
        let cleanup = &mut self.cleanup;
        let rims = soup.rims(&component)?;
        if !rims.is_empty() && self.loops.is_empty() {
            self.warnings.push(
                "Openings may be intentional. Confirm only if every listed rim should be filled.",
            );
        }
        for (shell, ring) in rims {
            let id = self.loops.len() + 1;
            let inspect = if self.infer_regions {
                cap::inferred
            } else {
                cap::inspect
            };
            let (info, caps) = inspect(id, region.unwrap_or(shell), &ring, &soup.points, limits);
            self.loops.push(info);
            match caps {
                Ok(t) => {
                    cleanup.cap_triangles += t.len();
                    owners.extend(std::iter::repeat_n(id, t.len()));
                    component.extend(std::iter::repeat_n(shell, t.len()));
                    soup.tris.extend(t);
                }
                Err(e) => self.blockers.push(format!("Loop {id}: {e:#}")),
            }
        }
        ensure!(
            self.blockers.is_empty(),
            "Unsafe boundary. Review all loop diagnostics"
        );
        soup.outward(
            &component,
            if region.is_some() {
                1
            } else {
                cleanup.components
            },
        )?;
        for (i, t) in original.iter().enumerate() {
            if t != &soup.tris[i] {
                cleanup.flipped_faces.push(soup.originals[i]);
            }
        }
        let facets = soup
            .tris
            .iter()
            .map(|t| t.map(|i| soup.points[i]))
            .collect::<Vec<_>>();
        Ok(Closed {
            facets,
            component,
            caps: owners,
        })
    }

    fn analyze(
        &mut self,
        raw: &[Facet],
        limits: &Limits,
        partition: bool,
        assignment: Option<&[Vec<usize>]>,
        nested: bool,
    ) -> Result<Candidate> {
        let cleanup = &mut self.cleanup;
        let mut soup = Soup::clean(raw, cleanup)?;
        if !cleanup.opposite_duplicates.is_empty() {
            self.warnings.push("Opposite duplicate faces collapse to one surface. Check for intentional two-sided sheets.");
        }
        if limits.weld_mm > 0. {
            soup.weld(limits.weld_mm, cleanup)?;
            if cleanup.welded_vertices > 0 {
                self.warnings.push("Review welds, each listed as [removed, retained] in mm. Narrow gaps may be intentional.");
            }
        }
        if partition {
            return self.partition(soup, limits, assignment, nested);
        }
        let Closed {
            facets,
            component,
            caps,
        } = self.close(soup, limits, None)?;
        let cleanup = &mut self.cleanup;
        ensure!(
            facets.len() <= 8192,
            "Use at most 8192 faces after cleanup and capping"
        );
        let check = audit(facets.clone(), 0., 0, false)?;
        let count = check["intersections"]
            .as_u64()
            .context("Missing contact count")? as usize;
        cleanup.intersections = Some(count);
        ensure!(
            check["edge_defects"] == 0,
            "Caps leave open or non-manifold edges"
        );
        if count > 0 {
            ensure!(
                facets.len() <= 2048,
                "Use at most 2048 faces for winding extraction"
            );
            if cleanup.components > 1 {
                connected_material(&facets, &component, cleanup.components)?;
                if cleanup.cap_triangles > 0 {
                    regions::validate_capped(&facets, &component, &caps, cleanup)?;
                }
            }
            self.warnings.push("Positive winding merges intersecting material. Check the resulting volume and boundaries.");
            let reviewed = (cleanup.cap_triangles > 0).then_some(caps.as_slice());
            let mut repaired = inspect_soup(facets.clone(), 0., 0, true, reviewed)?;
            let result = repaired["repair"].take();
            if reviewed.is_some() {
                cleanup.verified_components = cleanup.components;
                self.warnings.push("Review each cap in winding_review. Parts of a cap may be buried inside overlapping material.");
            }
            if cleanup.components > 1 {
                regions::verify_contributions(&facets, &component, cleanup.components, &result)?;
            }
            return Ok(Candidate::Single(result));
        }
        ensure!(
            cleanup.components == 1,
            "Separated or nested shells. Isolate one connected solid instead of bridging or discarding islands"
        );
        let m = regions::closed_mesh(&facets)?;
        cleanup.verified_components = 1;
        let metrics = m.summary();
        Ok(Candidate::Single(
            json!({"method":"cleanup","metrics":metrics,"single_closed_shell":true,
            "triangles_within_native_limit":m.triangles.len()<=1024,"shape":exchange::shape(m.cage)}),
        ))
    }
}

// Do not let positive winding quietly swallow a disconnected inner island.
// This check is only needed on the <=2048-face extraction path.
fn connected_material(t: &[Facet], component: &[usize], n: usize) -> Result<()> {
    let mut group = (0..n).collect::<Vec<_>>();
    let mut remaining = n;
    let ranges = t
        .iter()
        .map(|s| [bounds(s, 0), bounds(s, 1), bounds(s, 2)])
        .collect::<Vec<_>>();
    for i in 0..t.len() {
        for j in 0..i {
            let (a, b) = (group[component[i]], group[component[j]]);
            if a == b
                || (0..3).any(|d| {
                    ranges[i][d].0 > ranges[j][d].1 + EPS || ranges[j][d].0 > ranges[i][d].1 + EPS
                })
            {
                continue;
            }
            // The audit intentionally includes pairs within EPS. Treating
            // those as connections would silently bridge narrow clearances
            // during the tolerance-based stitch. Require an actual witness.
            let [p, q] = Closest::find(t[i], t[j]).pair;
            if p == q {
                for x in &mut group {
                    if *x == b {
                        *x = a;
                    }
                }
                remaining -= 1;
                if remaining == 1 {
                    return Ok(());
                }
            }
        }
    }
    bail!("Separated or nested shell in the contact graph. Isolate the intersecting material")
}
