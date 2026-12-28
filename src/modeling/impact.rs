//! Dependency walks for ordered recipes and native Inventor model objects.
use super::*;
mod history;
mod inputs;
mod routes;
mod sources;
use std::collections::{BTreeMap, BTreeSet, VecDeque};
type Links = BTreeMap<(usize, usize), BTreeSet<String>>;

fn connect_nodes(links: &mut Links, from: usize, to: usize, why: &str) {
    if from != to {
        links.entry((from, to)).or_default().insert(why.into());
    }
}
fn paths(links: &Links, start: usize, upstream: bool) -> BTreeMap<usize, Vec<usize>> {
    let mut neighbors = BTreeMap::<usize, Vec<usize>>::new();
    for &(a, b) in links.keys() {
        let (source, target) = if upstream { (b, a) } else { (a, b) };
        neighbors.entry(source).or_default().push(target);
    }
    let mut found = BTreeMap::from([(start, vec![start])]);
    let mut todo = VecDeque::from([start]);
    while let Some(node) = todo.pop_front() {
        for &next in neighbors.get(&node).into_iter().flatten() {
            if !found.contains_key(&next) {
                let mut path = found[&node].clone();
                path.push(next);
                found.insert(next, path);
                todo.push_back(next);
            }
        }
    }
    found.remove(&start);
    if upstream {
        for path in found.values_mut() {
            path.reverse();
        }
    }
    found
}
#[derive(Default)]
pub(super) struct Trace {
    producers: BTreeMap<String, usize>,
    reads: BTreeSet<String>,
    writes: BTreeSet<String>,
    links: Links,
    rows: Vec<Value>,
}
impl Trace {
    pub(super) fn read(&mut self, kind: &str, name: &str) {
        self.reads.insert(format!("{kind}:{}", name.to_lowercase()));
    }
    pub(super) fn write(&mut self, kind: &str, name: &str) {
        self.writes
            .insert(format!("{kind}:{}", name.to_lowercase()));
    }
    pub(super) fn commit(&mut self, step: &Step) {
        let n = self.rows.len() + 1;
        match step {
            Step::SketchEdit(p) => self.write("sketch", &p.sketch),
            Step::Constraint(p) => self.write("sketch", &p.sketch),
            Step::SpaceConstraint(p) => self.write("path", &p.path),
            Step::FitHandles(p) => self.write(p.group(), &p.sketch),
            Step::FitInsert(p) => self.write(p.group(), &p.sketch),
            Step::FitSplit(p) => self.write(p.group(), &p.sketch),
            Step::ControlKnots(p) => self.write(p.group(), &p.sketch),
            Step::FixedEdit(p) => self.write(p.group(), &p.sketch),
            Step::SplineEdit(p) => self.write("path", &p.path),
            Step::SpaceCurve(p) => self.write("path", &p.name),
            Step::Revision(p)
                if !matches!(
                    p.definition,
                    Redefinition::Sweep {
                        copy_as: Some(_),
                        ..
                    } | Redefinition::Loft {
                        copy_as: Some(_),
                        ..
                    }
                ) =>
            {
                self.write("feature", &p.feature)
            }
            Step::Edit(p) if p.new_name.is_none() => self.write("feature", &p.feature),
            _ => (),
        }
        let mut parents = BTreeSet::new();
        for item in &self.reads {
            if let Some(&prior) = self.producers.get(item) {
                connect_nodes(&mut self.links, prior, n, item);
                parents.insert(prior);
            }
        }
        for item in &self.writes {
            self.producers.insert(item.clone(), n);
        }
        self.rows.push(
            json!({"step":n,"reads":self.reads,"writes":self.writes,"direct_inputs":parents}),
        );
        self.reads.clear();
        self.writes.clear();
    }
}
request!(RecipeImpact {
    recipe: Recipe,
    step: usize
});
pub fn recipe_impact(p: RecipeImpact) -> Result<Value> {
    let ops = p
        .recipe
        .steps
        .iter()
        .map(|item| item.op.clone())
        .collect::<Vec<_>>();
    ensure!((1..=ops.len()).contains(&p.step), "Unknown recipe step");
    let job = Job::parse(p.recipe)?;
    let mut trace = job.trace()?;
    let parents = paths(&trace.links, p.step, true);
    let children = paths(&trace.links, p.step, false);
    for (row, op) in trace.rows.iter_mut().zip(ops) {
        row["operation"] = json!(op);
    }
    Ok(
        json!({"step":p.step,"steps":trace.rows,"upstream_paths":parents.values().collect::<Vec<_>>(),
        "downstream_paths":children.values().collect::<Vec<_>>(),
        "scope":"Named inputs and last writer in recipe order. Body and face indices, formula text, external links and implicit material changes require document inspection."}),
    )
}
#[test]
fn directed_walks() {
    let mut links = Links::new();
    for (a, b) in [(1, 2), (1, 3), (3, 4), (4, 1), (2, 4), (5, 6)] {
        connect_nodes(&mut links, a, b, "test");
    }
    let downstream = paths(&links, 1, false);
    assert_eq!(downstream.len(), 3);
    assert_eq!(downstream[&4], vec![1, 2, 4]);
    assert_eq!(paths(&links, 1, true)[&3], vec![3, 4, 1]);
}

choices!(ImpactGroup {
    Features,
    Sketches,
    Paths,
    Planes,
    Axes,
    Points,
    Parameters,
    CoordinateSystems
});
request!(PartImpact{
    document_id:String,geometry_version:Option<String>,
    /// Collection containing the root object, e.g. features or sketches.
    group:ImpactGroup,name:String,offset:Option<usize>,
    /// Include model browser FullPath for features and sketches on this page.
    browser_paths:Option<bool>,
    /// Recover consumed inputs before their feature on a hidden temporary copy. Requires a saved, clean IPT.
    consumed_inputs:Option<bool>
});

impl ImpactGroup {
    fn collection(self) -> &'static str {
        use ImpactGroup::*;
        match self {
            Features => "Features",
            Sketches => "Sketches",
            Paths => "Sketches3D",
            Planes => "WorkPlanes",
            Axes => "WorkAxes",
            Points => "WorkPoints",
            Parameters => "Parameters",
            CoordinateSystems => "UserCoordinateSystems",
        }
    }
}
struct Node {
    kind: ImpactGroup,
    name: String,
    object: Obj,
    health: Option<i32>,
    // None is the requested active part. Never bind a root to another document by name.
    document: Option<usize>,
    collection: &'static str,
}
impl Node {
    fn row(&self, id: usize) -> Value {
        let mut row = json!({"id":id+1,"collection":self.collection,"name":self.name,"health":self.health,
            "needs_attention":self.health.is_none_or(|code|!matches!(code,11778|11784|11785))});
        if let Some(doc) = self.document {
            row["source_document"] = json!(doc + 1);
        }
        row
    }
}
fn address(o: &Obj) -> Result<usize> {
    use windows::core::Interface;
    // Compare COM identity in this STA only. The indexed objects stay alive for this entire query.
    Ok(o.identity()?.as_raw() as usize)
}
struct ModelGraph {
    nodes: Vec<Node>,
    addresses: BTreeMap<usize, usize>,
    links: Links,
    issues: Vec<Value>,
    issue_count: usize,
    owners: Vec<(usize, usize)>,
    started: std::time::Instant,
    sources: Vec<sources::Source>,
    recover_inputs: bool,
    projected: VecDeque<(usize, Obj)>,
}
impl ModelGraph {
    fn warn(&mut self, index: usize, source: &str, message: impl std::fmt::Display) {
        self.issue_count += 1;
        if self.issues.len() < 40 {
            self.issues
                .push(json!({"id":index+1,"relation":source,"message":format!("{message:#}")}));
        }
    }
    fn global_issue(&mut self, relation: &str, error: impl std::fmt::Display) {
        self.issue_count += 1;
        if self.issues.len() < 40 {
            self.issues
                .push(json!({"id":null,"relation":relation,"message":error.to_string()}));
        }
    }
    fn lookup(&self, o: &Obj) -> Result<usize> {
        self.addresses
            .get(&address(o)?)
            .copied()
            .context("Object outside indexed model collections")
    }
    fn link(&mut self, i: usize, other: &Obj, upstream: bool, relation: &str) -> Result<()> {
        let j = if let Ok(j) = self.lookup(other) {
            j
        } else if other.int("Type")? == 67119408 {
            self.lookup(&other.obj("CreatedByFeature")?)?
        } else {
            // A geometric or dimensional constraint may be returned instead of its sketch.
            let parent = other.obj("Parent")?;
            let slot = self.lookup(&parent)?;
            ensure!(
                matches!(
                    self.nodes[slot].kind,
                    ImpactGroup::Sketches | ImpactGroup::Paths
                ),
                "Parent is not a sketch"
            );
            slot
        };
        if upstream {
            connect_nodes(&mut self.links, j, i, relation);
        } else {
            connect_nodes(&mut self.links, i, j, relation);
        }
        Ok(())
    }
    fn inspect_relation(&mut self, i: usize, r: &str) -> Result<()> {
        let o = self.nodes[i].object.clone();
        match r {
            "FeatureInputs" => return self.inspect_feature_inputs(i),
            "OwnedBy" => {
                if o.flag("IsOwnedByFeature")? {
                    let owner = self.lookup(&o.obj("OwnedBy")?)?;
                    self.owners.push((owner, i));
                }
                return Ok(());
            }
            "PlanarEntity" => return self.link(i, &o.obj(r)?, true, r),
            "Origin" | "XAxis" | "YAxis" | "ZAxis" | "XYPlane" | "XZPlane" | "YZPlane" => {
                return self.link(i, &o.obj(r)?, false, r);
            }
            _ => (),
        }
        let list = o.obj(r)?;
        let count = list.int("Count")?;
        ensure!(
            (0..=4096).contains(&count),
            "Large relation skipped ({count} objects)"
        );
        for j in 1..=count {
            if self.started.elapsed().as_secs() >= 36 {
                bail!("Inspection time budget reached");
            }
            let read = (|| -> Result<()> {
                let item = list.item(j)?;
                match r {
                    "DimensionConstraints" | "DimensionConstraints3D" => {
                        let par = item.obj("Parameter")?;
                        let driven = par.int("ParameterType")? == 11522;
                        self.link(
                            i,
                            &par,
                            !driven,
                            if driven {
                                "reference_dimension"
                            } else {
                                "driving_dimension"
                            },
                        )
                    }
                    "SketchEntities" | "SketchEntities3D" => {
                        if !item.flag("Reference")? {
                            return Ok(());
                        }
                        let original = item.obj("ReferencedEntity")?;
                        if original.optional("NativeObject").ok().flatten().is_some() {
                            ensure!(
                                self.projected.len() < 4096,
                                "Too many projected proxy inputs"
                            );
                            self.projected.push_back((i, original));
                            return Ok(());
                        }
                        if original.int("Type")? == 67120176 {
                            // A projected edge may have several producing operations. Keep the evidence explicit.
                            let faces = original.obj("Faces")?;
                            ensure!(faces.int("Count")? > 0, "No generating faces");
                            for k in 1..=faces.int("Count")? {
                                self.link(
                                    i,
                                    &faces.item(k)?,
                                    true,
                                    "projected_edge_adjacent_face",
                                )?;
                            }
                            Ok(())
                        } else {
                            self.link(i, &original, true, "projected_entity")
                        }
                    }
                    "Parameters" => {
                        let derived = item.int("ParameterType")? == 11522;
                        self.link(
                            i,
                            &item,
                            !derived,
                            if derived {
                                "reference_parameter"
                            } else {
                                "feature_parameter"
                            },
                        )
                    }
                    _ => self.link(i, &item, r == "DrivenBy", r),
                }
            })();
            if let Err(e) = read {
                self.warn(i, r, format!("Item {j}: {e:#}"));
            }
        }
        Ok(())
    }
    fn inspect_node(&mut self, i: usize) {
        use ImpactGroup::*;
        let group = self.nodes[i].kind;
        let relations: &[&str] = match group {
            Features => &["OwnedBy", "Parameters", "FeatureInputs"],
            Sketches => &[
                "OwnedBy",
                "Dependents",
                "PlanarEntity",
                "DimensionConstraints",
                "SketchEntities",
            ],
            Paths => &[
                "OwnedBy",
                "Dependents",
                "DimensionConstraints3D",
                "SketchEntities3D",
            ],
            Planes | Axes | Points => &["OwnedBy", "Dependents", "DrivenBy"],
            Parameters => &["Dependents", "DrivenBy"],
            CoordinateSystems => &[
                "OwnedBy", "Origin", "XAxis", "YAxis", "ZAxis", "XYPlane", "XZPlane", "YZPlane",
            ],
        };
        for &r in relations {
            if let Err(e) = self.inspect_relation(i, r) {
                self.warn(i, r, e);
            }
        }
    }
    fn empty(recover_inputs: bool) -> Self {
        Self {
            nodes: Vec::new(),
            addresses: BTreeMap::new(),
            links: Links::new(),
            issues: vec![],
            issue_count: 0,
            owners: vec![],
            started: std::time::Instant::now(),
            sources: vec![],
            recover_inputs,
            projected: VecDeque::new(),
        }
    }
    fn collect(c: &Obj, recover_inputs: bool) -> Result<Self> {
        let mut graph = Self::empty(recover_inputs);
        graph.index_part(c, None)?;
        Ok(graph)
    }
    fn index_part(&mut self, c: &Obj, document: Option<usize>) -> Result<()> {
        use ImpactGroup::*;
        let graph = self;
        let first = graph.nodes.len();
        let mut pending = vec![];
        for kind in [
            Features,
            Sketches,
            Paths,
            Planes,
            Axes,
            Points,
            Parameters,
            CoordinateSystems,
        ] {
            let coll = c.obj(kind.collection())?;
            let n = coll.int("Count")?;
            ensure!(
                n >= 0 && n as usize + first + pending.len() <= 2048,
                "Model exceeds 2048 indexed objects"
            );
            for j in 1..=n {
                ensure!(
                    graph.started.elapsed().as_secs() < 36,
                    "Model indexing time budget reached"
                );
                let object = coll.item(j)?;
                let name = object
                    .text("Name")
                    .with_context(|| format!("{} item {j}", kind.collection()))?;
                let id = first + pending.len();
                let health = object.int("HealthStatus").ok();
                pending.push((
                    address(&object)?,
                    Node {
                        kind,
                        name,
                        object,
                        health,
                        document,
                        collection: kind.collection(),
                    },
                    id,
                ));
            }
        }
        let mut seen = BTreeSet::new();
        ensure!(
            pending
                .iter()
                .all(|(addr, _, _)| !graph.addresses.contains_key(addr) && seen.insert(*addr)),
            "Non-unique model object identity"
        );
        for (addr, node, id) in pending {
            if node.health.is_none() {
                graph.warn(id, "HealthStatus", "Unavailable");
            }
            graph.addresses.insert(addr, id);
            graph.nodes.push(node);
        }
        for i in first..graph.nodes.len() {
            if graph.started.elapsed().as_secs() >= 36 {
                graph.warn(
                    i,
                    "remaining_objects",
                    format!(
                        "Time budget reached. {} objects skipped",
                        graph.nodes.len() - i
                    ),
                );
                break;
            }
            graph.inspect_node(i);
        }
        if let Err(err) = graph.inspect_material(c) {
            graph.global_issue("SurfaceBodies", err);
        }
        Ok(())
    }
    // Model browser location is independent evidence. A node's container
    // alone does not imply a geometric dependency. Resolve only graph nodes
    // on the returned page and never activate a pane or select an object.
    fn browser_paths(&self, d: &Obj, report: &mut Value) -> Result<()> {
        let labels = report["path_nodes"]
            .as_array_mut()
            .context("Missing path nodes")?;
        for label in labels {
            if !matches!(
                label["collection"].as_str(),
                Some(
                    "Features"
                        | "Sketches"
                        | "Sketches3D"
                        | "WorkPlanes"
                        | "WorkAxes"
                        | "WorkPoints"
                        | "UserCoordinateSystems"
                        | "Occurrences"
                )
            ) {
                continue;
            }
            let id = label["id"].as_u64().context("Missing path node ID")? as usize;
            let node = &self.nodes[id - 1];
            let path = (|| -> Result<String> {
                ensure!(
                    self.started.elapsed().as_secs() < 36,
                    "Browser inspection time budget reached"
                );
                let doc = node.document.map_or(d, |n| &self.sources[n].doc);
                let model = doc.obj("BrowserPanes")?.item("Model")?;
                let b = model.make("GetBrowserNodeFromObject", vec![node.object.as_arg()])?;
                let path = b.text("FullPath")?;
                ensure!(!path.trim().is_empty(), "Empty browser path");
                // Return the native comparison independently of the display label. Labels
                // can be renamed, localized, or shared between unrelated documents.
                match b.obj("NativeObject").and_then(|o| o.same(&node.object)) {
                    Ok(matches) => label["browser_identity_match"] = json!(matches),
                    Err(e) => label["browser_identity_error"] = json!(format!("{e:#}")),
                }
                Ok(path)
            })();
            match path {
                Ok(path) => label["browser_path"] = json!(path),
                Err(e) => label["browser_error"] = json!(format!("{e:#}")),
            }
        }
        Ok(())
    }
    fn report(&self, p: &PartImpact) -> Result<Value> {
        let mut roots = self.nodes.iter().enumerate().filter(|(_, n)| {
            n.document.is_none()
                && n.kind == p.group
                && n.name.to_lowercase() == p.name.to_lowercase()
        });
        let (root, node) = roots
            .next()
            .context("Named root not found in this collection")?;
        ensure!(roots.next().is_none(), "Ambiguous root name");
        let up = paths(&self.links, root, true);
        let down = paths(&self.links, root, false);
        let ids: BTreeSet<_> = up.keys().chain(down.keys()).copied().collect();
        let mut ordered: Vec<_> = ids.iter().copied().collect();
        ordered.sort_by_key(|id| (up.get(id).or_else(|| down.get(id)).map(Vec::len), *id));
        let start = p.offset.unwrap_or(0).min(ids.len());
        let end = (start + 50).min(ids.len());
        let mut context = BTreeSet::from([root]);
        let mut rows = vec![];
        for &id in &ordered[start..end] {
            let mut row = self.nodes[id].row(id);
            for (side, map) in [("upstream", &up), ("downstream", &down)] {
                if let Some(path) = map.get(&id) {
                    context.extend(path.iter().copied());
                    row[side] = json!(path.iter().map(|i| i + 1).collect::<Vec<_>>());
                }
            }
            row["cycle_with_root"] = json!(up.contains_key(&id) && down.contains_key(&id));
            rows.push(row);
        }
        let routes = routes::alternatives(&self.links, root, &ordered[start..end], &mut context);
        let edges = self
            .links
            .iter()
            .filter(|((u, v), _)| context.contains(u) && context.contains(v))
            .map(|(&(u, v), evidence)| json!({"from":u+1,"to":v+1,"evidence":evidence}))
            .collect::<Vec<_>>();
        let owners = self
            .owners
            .iter()
            .filter(|(a, b)| *a == root || *b == root)
            .map(|&(a, b)| json!({"owner":self.nodes[a].row(a),"owned":self.nodes[b].row(b)}))
            .collect::<Vec<_>>();
        let labels = context
            .iter()
            .map(|&i| self.nodes[i].row(i))
            .collect::<Vec<_>>();
        Ok(
            json!({"root":node.row(root),"indexed":self.nodes.len(),"upstream_count":up.len(),
            "downstream_count":down.len(),"total":ids.len(),"items":rows,
            "next_offset":(end<ids.len()).then_some(end),"path_nodes":labels,"links":edges,"ownership":owners,
            "indirect_routes":routes, "external_documents":self.sources.iter().map(sources::Source::row).collect::<Vec<_>>(),
            "unresolved_count":self.issue_count,"unresolved":self.issues,
            "scope":"IDs apply to this snapshot only. Items show shortest paths. Indirect routes list simple paths of two or more links for this page, in dependency order. Browser identity, ownership, face adjacency and shared material do not establish build order. Derived sources use native reference entities. Unavailable, suppressed, unrecognized or consumed inputs may be absent. An empty result cannot establish that deletion is safe."}),
        )
    }
}
/// Downstream objects of the named features, merged across roots. Roots are
/// excluded. Returns the rows and the count of unresolved relations.
pub(super) fn downstream_of(c: &Obj, features: &[String]) -> Result<(Vec<Value>, usize)> {
    if features.is_empty() {
        return Ok((vec![], 0));
    }
    let graph = ModelGraph::collect(c, false)?;
    let mut roots = BTreeSet::new();
    for name in features {
        let root = graph
            .nodes
            .iter()
            .position(|n| n.kind == ImpactGroup::Features && n.name == *name)
            .with_context(|| format!("Feature {name} is not indexed"))?;
        roots.insert(root);
    }
    let mut ids = BTreeSet::new();
    for &root in &roots {
        ids.extend(paths(&graph.links, root, false).into_keys());
    }
    let rows = ids
        .difference(&roots)
        .map(|&i| {
            let mut r = graph.nodes[i].row(i);
            r.as_object_mut().map(|o| o.remove("id"));
            r
        })
        .collect();
    Ok((rows, graph.issue_count))
}
pub fn part_impact(a: &Obj, p: PartImpact) -> Result<Value> {
    check::label(&p.name)?;
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let v = c.text("ModelGeometryVersion")?;
    if let Some(expected) = &p.geometry_version {
        ensure!(*expected == v, "Stale geometry");
    }
    let mut graph = ModelGraph::collect(&c, p.consumed_inputs.unwrap_or(false))?;
    let recovered = if graph.recover_inputs {
        Some(graph.recover_selections(a, &d)?)
    } else {
        None
    };
    graph.follow_sources(&d);
    let mut report = graph.report(&p)?;
    if let Some(recovered) = recovered {
        report["consumed_inputs"] = recovered;
    }
    if p.browser_paths.unwrap_or(false) {
        graph.browser_paths(&d, &mut report)?;
    }
    for source in &graph.sources {
        source.verify()?;
    }
    ensure!(
        id(&active(a)?)? == p.document_id && c.text("ModelGeometryVersion")? == v,
        "Model changed during dependency inspection"
    );
    report["geometry_version"] = json!(v);
    Ok(report)
}
