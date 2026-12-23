//! File-level links in saved Inventor data and active documents.
//! Only walk native File objects supplied by Inventor. Never open a missing
//! descriptor's stored path or search the filesystem for loose matches.
mod graph;
pub mod pack;
use crate::{cad::*, com::Obj, model::request};
use anyhow::{Context, Result, bail, ensure};
use graph::{Links, bfs, cycles, path, reverse};
use rmcp::schemars;
use serde::Serialize;
use serde_json::{Value, json};

use std::collections::{HashMap, HashSet, VecDeque};

const LIMIT: usize = 4096;
const EDGES: usize = 16384;
const NATIVE: &[&str] = &["ipt", "iam", "idw", "dwg", "ipn"];
request!(ProposedLink {
    /// Existing file in the inspected graph that would hold the reference.
    parent: String,
    /// Existing file in the inspected graph that would become an input.
    child: String
});
request!(DependencyRequest{
    /// One to 32 trusted absolute IPT/IAM/IDW/Inventor DWG/IPN paths. Omit when using document_id.
    paths:Option<Vec<String>>,
    /// Active Inventor document. Mutually exclusive with paths.
    document_id:Option<String>,
    /// File path within the graph to inspect. Defaults to the first root.
    focus:Option<String>,
    /// Simulate up to 16 additional file dependencies as a set. Both files must be present.
    proposals:Option<Vec<ProposedLink>>,
    /// Zero-based paging offset shared by nodes and references, 100 rows each.
    offset:Option<usize>,
    /// Pin subsequent pages to this graph, focus and proposals.
    fingerprint:Option<String>
});

#[derive(Serialize)]
struct Node {
    path: String,
    internal_name: Option<String>,
    revision: Option<String>,
    scanned: bool,
}
#[derive(Serialize, PartialEq)]
struct Edge {
    parent: usize,
    child: usize,
    descriptor: i32,
    file_type: i32,
    reported_path: String,
    expected_internal_name: Option<String>,
    missing: bool,
    disabled: bool,
    moved: bool,
    identity_changed: bool,
    resolved: bool,
    external: bool,
}
#[derive(Default)]
struct Inventory {
    ids: HashMap<String, usize>,
    nodes: Vec<Node>,
    edges: Vec<Edge>,
    roots: Vec<usize>,
    spans: HashMap<usize, std::ops::Range<usize>>,
}

fn key(s: &str) -> String {
    s.strip_prefix(r"\\?\")
        .unwrap_or(s)
        .replace('/', r"\")
        .to_lowercase()
}
fn nonempty(v: String) -> Option<String> {
    (!v.is_empty()).then_some(v)
}
fn path_of(file: &Obj) -> Result<String> {
    nonempty(file.text("FullFileName")?).context("Empty native file path")
}
impl Inventory {
    fn lookup(&self, name: &str) -> Result<usize> {
        self.ids
            .get(&key(name))
            .copied()
            .or_else(|| {
                local(name, NATIVE)
                    .ok()
                    .and_then(|s| self.ids.get(&key(&s)).copied())
            })
            .with_context(|| format!("File not found in this dependency graph: {name}"))
    }
    fn node(&mut self, name: String) -> Result<usize> {
        ensure!(!name.is_empty(), "Descriptor returned no file name");
        let k = key(&name);
        if let Some(&id) = self.ids.get(&k) {
            return Ok(id);
        }
        let id = self.nodes.len() + 1;
        ensure!(
            id <= LIMIT,
            "More than {LIMIT} files. Inspect a smaller set of roots."
        );
        self.ids.insert(k, id);
        self.nodes.push(Node {
            path: name,
            internal_name: None,
            revision: None,
            scanned: false,
        });
        Ok(id)
    }
    fn disk(&mut self, source: &str) -> Result<()> {
        let app = Obj::apprentice().context("Apprentice 2023 unavailable")?;
        let d = app.make("Open", vec![source.into()])?;
        let result = self.scan(&d, None);
        d.call("Close", vec![])?;
        result
    }
    fn scan(&mut self, document: &Obj, active_key: Option<&str>) -> Result<()> {
        let file = document.obj("File")?;
        let root = match nonempty(file.text("FullFileName")?) {
            Some(n) => n,
            None => format!("unsaved:{}", active_key.context("Empty saved path")?),
        };
        let root_id = self.node(root)?;
        ensure!(!self.roots.contains(&root_id), "Repeated file root");
        self.roots.push(root_id);
        let mut queue = VecDeque::from([(root_id, file)]);
        let mut queued = HashSet::from([root_id]);
        while let Some((id, file)) = queue.pop_front() {
            let node = &mut self.nodes[id - 1];
            let internal = nonempty(file.text("InternalName")?);
            let rev = nonempty(file.text("RevisionId")?);
            let repeated = node.scanned;
            if repeated {
                ensure!(
                    node.internal_name == internal && node.revision == rev,
                    "Different file revisions resolved to {}",
                    node.path
                );
            }
            node.internal_name = internal;
            node.revision = rev;
            node.scanned = true;
            let refs = file.obj("ReferencedFileDescriptors")?;
            let count = refs.int("Count")?;
            ensure!(
                (0..=EDGES as i32).contains(&count),
                "Too many direct file references"
            );
            if repeated {
                ensure!(
                    self.spans[&id].len() == count as usize,
                    "Inconsistent reference counts for {}",
                    node.path
                );
            } else {
                self.spans
                    .insert(id, self.edges.len()..self.edges.len() + count as usize);
                ensure!(
                    self.edges.len() + count as usize <= EDGES,
                    "More than {EDGES} references. Inspect a smaller graph."
                );
            }
            for i in 1..=count {
                let desc = refs.item(i)?;
                let reported_path = desc.text("FullFileName")?;
                let missing = desc.flag("ReferenceMissing")?;
                let disabled = desc.flag("ReferenceDisabled")?;
                let file_type = desc.int("ReferencedFileType")?;
                let external = matches!(file_type, 56327 | 56328);
                let expected_internal_name = if external {
                    None
                } else {
                    desc.text("ReferencedFileInternalName")
                        .ok()
                        .and_then(nonempty)
                };
                let moved = desc.flag("ReferenceLocationDifferent")?;
                let identity_changed = desc.flag("ReferenceInternalNameDifferent")?;
                let native = if missing || disabled || external {
                    None
                } else {
                    desc.optional("ReferencedFile")?
                };
                let target = match &native {
                    Some(f) => path_of(f)?,
                    None => desc
                        .text("ResolvedFullFileName")
                        .ok()
                        .and_then(nonempty)
                        .unwrap_or_else(|| reported_path.clone()),
                };
                let child = self.node(target)?;
                let edge = Edge {
                    parent: id,
                    child,
                    descriptor: i,
                    file_type,
                    reported_path,
                    expected_internal_name,
                    missing,
                    disabled,
                    moved,
                    identity_changed,
                    resolved: native.is_some(),
                    external,
                };
                if repeated {
                    ensure!(
                        self.edges[self.spans[&id].start + (i as usize - 1)] == edge,
                        "Reference resolved differently across roots. Inspect the roots individually."
                    );
                } else {
                    self.edges.push(edge);
                }
                if let Some(f) = native
                    && queued.insert(child)
                {
                    queue.push_back((child, f));
                }
            }
        }
        Ok(())
    }
    fn links(&self) -> Links {
        let mut g = vec![vec![]; self.nodes.len() + 1];
        for e in &self.edges {
            if e.resolved {
                g[e.parent].push(e.child);
            }
        }
        g
    }
}
fn hops(trace: Option<graph::Visit>) -> Option<Value> {
    trace.map(|v| json!({"distance":v.distance,"via":v.previous}))
}
impl Inventory {
    fn report(&self, req: &DependencyRequest) -> Result<Value> {
        let focus = req
            .focus
            .as_deref()
            .map(|name| self.lookup(name))
            .transpose()?
            .unwrap_or(self.roots[0]);
        let mut g = self.links();
        let actual = cycles(&g);
        let inputs = bfs(&g, focus);
        let consumers = bfs(&reverse(&g), focus);
        let mut proposed = Vec::new();
        for p in req.proposals.iter().flatten() {
            let a = self.lookup(&p.parent)?;
            let b = self.lookup(&p.child)?;
            ensure!(
                self.nodes[a - 1].scanned && self.nodes[b - 1].scanned,
                "Proposed references require two resolved native files"
            );
            ensure!(!proposed.contains(&(a, b)), "Duplicate proposal");
            proposed.push((a, b));
        }
        let existing = proposed
            .iter()
            .map(|&(a, b)| g[a].contains(&b))
            .collect::<Vec<_>>();
        for &(a, b) in &proposed {
            g[a].push(b);
        }
        let projected = cycles(&g);
        let changes=proposed.iter().zip(existing).map(|(&(a,b),exists)|{
            let witness=path(&bfs(&g,b),a).map(|mut w|{w.insert(0,a);w});
            json!({"parent":a,"child":b,"already_referenced":exists,"would_form_cycle":witness.is_some(),"cycle":witness})
        }).collect::<Vec<_>>();
        let fingerprint = crate::modeling::hash(&serde_json::to_vec(&(
            &self.roots,
            &self.nodes,
            &self.edges,
            focus,
            &proposed,
        ))?);

        ensure!(
            req.fingerprint.as_ref().is_none_or(|f| *f == fingerprint),
            "Stale file dependency fingerprint. Restart the review."
        );
        let offset = req.offset.unwrap_or(0);
        let total = self.nodes.len().max(self.edges.len());
        ensure!(offset < total, "Offset outside graph");
        let next = (offset + 100 < total).then_some(offset + 100);
        let nodes=self.nodes.iter().enumerate().skip(offset).take(100).map(|(i,n)|{
            let id=i+1;
            json!({"id":id,"path":n.path,"internal_name":n.internal_name,"revision":n.revision,
                "scanned":n.scanned,"input":hops(inputs[id]),"consumer":hops(consumers[id]),
                "cycle_group":actual.membership[id],"proposed_cycle_group":projected.membership[id]})
        }).collect::<Vec<_>>();
        let references = self
            .edges
            .iter()
            .skip(offset)
            .take(100)
            .map(|e| -> Result<Value> {
                let mut v = serde_json::to_value(e)?;
                if (e.missing || e.identity_changed || !e.resolved && !e.disabled && !e.external)
                    && let Some(expected) = &e.expected_internal_name
                {
                    let ids = self
                        .nodes
                        .iter()
                        .enumerate()
                        .filter_map(|(i, n)| {
                            (n.scanned
                                && n.internal_name
                                    .as_ref()
                                    .is_some_and(|s| s.eq_ignore_ascii_case(expected))
                                && i + 1 != e.parent)
                                .then_some(i + 1)
                        })
                        .collect::<Vec<_>>();
                    v["identity_candidates"] = json!(ids.iter().take(32).collect::<Vec<_>>());
                    v["candidate_count"] = json!(ids.len());
                }
                Ok(v)
            })
            .collect::<Result<Vec<_>>>()?;
        let count = |f: fn(&Edge) -> bool| self.edges.iter().filter(|e| f(e)).count();
        let incomplete = count(|e| !e.resolved && !e.disabled && !e.external);
        let changed = count(|e| e.identity_changed);
        Ok(
            json!({"source":if req.document_id.is_some(){"active"}else{"disk"},
            "fingerprint":fingerprint,"roots":self.roots,"focus":focus,"node_count":self.nodes.len(),
            "reference_count":self.edges.len(),"nodes":nodes,"references":references,
            "offset":offset,"next_offset":next,
            "counts":{"missing":count(|e|e.missing),"disabled":count(|e|e.disabled),"external":count(|e|e.external),
                "moved":count(|e|e.moved),"identity_changed":changed,"unresolved_enabled_native":incomplete,
                "inputs":inputs.iter().flatten().count()-1,"consumers":consumers.iter().flatten().count()-1},
            "native_resolution_complete":incomplete==0,
            "cycle_count":actual.witnesses.len(),"cycles":actual.witnesses,"proposals":changes,
            "proposed_cycle_count":projected.witnesses.len(),
            "scope":"Resolved native file links, parent to input. Disabled and external links are not traversed. Impact is limited to the selected roots. Proposals simulate additions only."}),
        )
    }
}
pub fn inspect(req: DependencyRequest) -> Result<Value> {
    ensure!(
        req.proposals.as_ref().is_none_or(|p| p.len() <= 16),
        "At most 16 proposed references"
    );
    ensure!(
        req.offset.unwrap_or(0) == 0 || req.fingerprint.is_some(),
        "Supply the fingerprint for later pages"
    );
    let mut inv = Inventory::default();
    match (&req.document_id, &req.paths) {
        (Some(id), None) => {
            let app = connect()?;
            let doc = target(&app, id, &[PART, ASSEMBLY, DRAWING])?;
            inv.scan(&doc, Some(id))?;
        }
        (None, Some(paths)) => {
            ensure!((1..=32).contains(&paths.len()), "Supply 1-32 root files");
            for file in paths {
                let root = local(file, NATIVE)?;
                inv.disk(&root).with_context(|| format!("Inspect {root}"))?;
            }
        }
        _ => bail!("Specify paths or document_id exclusively"),
    }
    inv.report(&req)
}

// Before adding parent -> child, look for child -> ... -> parent. Only a
// confirmed chain is treated as a cycle. Report unresolved inputs separately.
fn preflight(inv: &Inventory, owner: &str) -> Result<Value> {
    let source = inv.roots[0];
    if let Some(&id) = inv.ids.get(&key(owner))
        && let Some(chain) = path(&bfs(&inv.links(), source), id)
    {
        let mut route = vec![owner];
        route.extend(chain.iter().map(|&i| inv.nodes[i - 1].path.as_str()));
        bail!("Circular file reference: {}", route.join(" -> "));
    }
    Ok(
        json!({"files":inv.nodes.len(),"unresolved_enabled_native":inv.edges.iter().filter(|e|!e.resolved&&!e.disabled&&!e.external).count(),
        "scope":"Resolved native file references only"}),
    )
}
pub(crate) fn check_link(app: &Obj, parent: &Obj, child: &str) -> Result<Value> {
    let owner = parent.text("FullFileName")?;
    if owner.is_empty() {
        return Ok(json!({"source":"unsaved_parent","checked":false}));
    }
    let owner = local(&owner, &["iam", "ipt"])?;
    ensure!(key(&owner) != key(child), "Self reference");
    let mut inv = Inventory::default();
    let doc = app.obj("Documents")?.indexed("ItemByName", child).ok();
    let source = if let Some(d) = doc {
        ensure!(
            key(&d.text("FullFileName")?) == key(child),
            "Source resolved to another file"
        );
        inv.scan(&typed(d)?, None)?;
        "open_document"
    } else {
        inv.disk(child)?;
        "disk"
    };
    ensure!(
        key(&inv.nodes[inv.roots[0] - 1].path) == key(child),
        "Source changed while inspecting references"
    );
    let mut report = preflight(&inv, &owner)?;
    report["source"] = json!(source);
    report["checked"] = json!(true);
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> Inventory {
        let mut inv = Inventory::default();
        inv.roots.push(1);
        for id in 1..=210 {
            inv.node(format!("C:/demo/model{id}.ipt")).unwrap();
            inv.nodes[id - 1].scanned = true;
            if id > 1 {
                inv.edges.push(Edge {
                    parent: id - 1,
                    child: id,
                    descriptor: 1,
                    file_type: 56322,
                    reported_path: inv.nodes[id - 1].path.clone(),
                    expected_internal_name: None,
                    missing: false,
                    disabled: false,
                    moved: false,
                    identity_changed: false,
                    resolved: true,
                    external: false,
                });
            }
        }
        inv
    }
    #[test]
    fn preflight_catches_transitive_cycle() {
        let mut inv = sample();
        let err = preflight(&inv, "c:/DEMO/model3.ipt").unwrap_err();
        assert!(
            err.to_string()
                .contains("model1.ipt -> C:/demo/model2.ipt -> C:/demo/model3.ipt")
        );
        inv.edges[1].resolved = false;
        inv.edges[1].missing = true;
        assert_eq!(
            preflight(&inv, "C:/demo/model3.ipt").unwrap()["unresolved_enabled_native"],
            1
        );
    }
    #[test]
    fn stable_pages_and_impact() {
        let mut inv = sample();
        let mut req: DependencyRequest =
            serde_json::from_value(json!({"focus":"C:/demo/model105.ipt"})).unwrap();
        let first = inv.report(&req).unwrap();
        assert_eq!(first["counts"]["inputs"], 105);
        assert_eq!(first["counts"]["consumers"], 104);
        assert_eq!(first["next_offset"], 100);
        assert_eq!(first["nodes"][0]["consumer"]["via"], 2);
        req.offset = Some(200);
        req.fingerprint = Some(first["fingerprint"].as_str().unwrap().into());
        let last = inv.report(&req).unwrap();
        assert_eq!(last["nodes"].as_array().unwrap().len(), 10);
        assert_eq!(last["references"].as_array().unwrap().len(), 9);
        assert_eq!(last["nodes"][9]["input"]["via"], 209);
        assert!(last["next_offset"].is_null());
        inv.nodes[0].revision = Some("changed".into());
        assert!(inv.report(&req).is_err());
    }
}
