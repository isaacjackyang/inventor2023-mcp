//! Collect and verify a portable, flat copy. Native file bytes remain unchanged.
//! Bind a missing reference by copying an explicitly selected same-ancestry
//! file to its recorded basename. Never invoke Save or ReplaceReference.
use super::*;
use crate::modeling::{digest, hash};
use std::{collections::BTreeMap, fs, io, path::Path};

request!(Binding {
    /// Exact parent path from file_dependencies.
    parent: String,
    /// One-based descriptor on that parent.
    descriptor: i32,
    /// Selected local native file with the same internal name.
    source: String
});
request!(PackSource{
    /// Root of the new copy, a saved IPT, IAM, IDW, Inventor DWG or IPN.
    path:String,
    /// Explicit choices for missing or mismatched native references only.
    bindings:Option<Vec<Binding>>
});
request!(PackPreview{
    source:PackSource,
    offset:Option<usize>,
    fingerprint:Option<String>
});
request!(PackCopy {
    source: PackSource,
    /// SHA-256 fingerprint from the reviewed pack plan.
    fingerprint: String
});

#[derive(Serialize)]
struct Member {
    source: String,
    name: String,
    internal_name: String,
    sha256: String,
    bytes: u64,
}
#[derive(Serialize, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct Connection {
    parent: String,
    descriptor: i32,
    child: String,
    file_type: i32,
}
struct Plan {
    files: Vec<Member>,
    links: Vec<Connection>,
    repairs: Vec<Value>,
    fingerprint: String,
    bytes: u64,
}

fn basename(s: &str) -> Result<String> {
    let name = Path::new(s)
        .file_name()
        .and_then(|v| v.to_str())
        .context("Invalid file name")?;
    let stem = name
        .split('.')
        .next()
        .unwrap_or_default()
        .trim_end()
        .to_ascii_uppercase();
    ensure!(
        !stem.is_empty()
            && !name.ends_with([' ', '.'])
            && !name
                .chars()
                .any(|c| c.is_control() || r#"<>:"/\|?*"#.contains(c))
            && !matches!(
                stem.as_str(),
                "AUX" | "PRN" | "NUL" | "CON" | "CONIN$" | "CONOUT$"
            )
            && !["COM", "LPT"]
                .iter()
                .any(|p| stem
                    .strip_prefix(p)
                    .is_some_and(|s| s.chars().count() == 1 && s.chars().all(char::is_numeric))),
        "Unsafe package file name {name}"
    );
    ensure!(
        NATIVE
            .iter()
            .any(|e| name.to_ascii_lowercase().ends_with(&format!(".{e}"))),
        "Expected a native Inventor file name"
    );
    Ok(name.to_owned())
}
fn extension(s: &str) -> Result<&str> {
    Path::new(s)
        .extension()
        .and_then(|s| s.to_str())
        .context("Missing file extension")
}
fn checked_path(p: &Path) -> Result<&str> {
    p.to_str().context("Invalid package path")
}

fn plan(source: PackSource) -> Result<Plan> {
    let root = local(&source.path, NATIVE)?;
    let bindings = source.bindings.unwrap_or_default();
    ensure!(bindings.len() <= 256, "Supply up to 256 explicit bindings");
    let mut inv = Inventory::default();
    inv.disk(&root)?;
    let root_id = inv.roots[0];
    let mut choices = BTreeMap::new();
    for b in bindings {
        let parent = local(&b.parent, NATIVE)?;
        let file = local(&b.source, NATIVE)?;
        ensure!(
            b.descriptor > 0
                && choices
                    .insert((key(&parent), b.descriptor), file.clone())
                    .is_none(),
            "Invalid or duplicate binding"
        );
        if !inv
            .ids
            .get(&key(&file))
            .is_some_and(|&id| inv.nodes[id - 1].scanned)
        {
            inv.disk(&file)?;
        }
    }
    let mut names = BTreeMap::from([(root_id, basename(&root)?)]);
    let mut owners = HashMap::from([(key(&names[&root_id]), root_id)]);
    let mut q = VecDeque::from([root_id]);
    let mut links = vec![];
    let mut repairs = vec![];
    let mut graph = vec![vec![]; inv.nodes.len() + 1];
    while let Some(id) = q.pop_front() {
        let parent = &inv.nodes[id - 1];
        for e in &inv.edges[inv.spans[&id].clone()] {
            ensure!(
                !e.external && !e.disabled,
                "Cannot verify an external or disabled link in {} at descriptor {}",
                parent.path,
                e.descriptor
            );
            let binding = choices.remove(&(key(&parent.path), e.descriptor));
            let needs_binding = !e.resolved || e.identity_changed;
            let (child, name) = if needs_binding {
                let selected = binding.with_context(|| {
                    format!(
                        "Provide a binding for {} descriptor {} ({})",
                        parent.path, e.descriptor, e.reported_path
                    )
                })?;
                let item = inv.lookup(&selected)?;
                let name = basename(&e.reported_path)?;
                repairs.push(json!({"parent":parent.path,"descriptor":e.descriptor,"source":selected,"name":name}));
                (item, name)
            } else {
                ensure!(binding.is_none(), "Cannot override a resolved reference");
                (e.child, basename(&inv.nodes[e.child - 1].path)?)
            };
            let node = &inv.nodes[child - 1];
            ensure!(
                node.scanned && extension(&node.path)?.eq_ignore_ascii_case(extension(&name)?),
                "File type mismatch"
            );
            let expected = e
                .expected_internal_name
                .as_ref()
                .context("Reference ancestry unavailable")?;
            ensure!(
                node.internal_name
                    .as_ref()
                    .is_some_and(|v| v.eq_ignore_ascii_case(expected)),
                "Internal name mismatch for {}",
                node.path
            );
            ensure!(
                *owners.entry(key(&name)).or_insert(child) == child,
                "Two sources require the same output name {name}"
            );
            if let Some(previous) = names.get(&child) {
                ensure!(
                    key(previous) == key(&name),
                    "One source requires conflicting output names"
                );
            } else {
                names.insert(child, name.clone());
                q.push_back(child);
            }
            graph[id].push(child);
            links.push(Connection {
                parent: key(&names[&id]),
                descriptor: e.descriptor,
                child: key(&name),
                file_type: e.file_type,
            });
        }
    }
    ensure!(
        choices.is_empty(),
        "Unused binding. Check parent path and descriptor."
    );
    ensure!(
        cycles(&graph).witnesses.is_empty(),
        "Circular package dependency"
    );
    links.sort();
    let mut files = vec![];
    let mut bytes = 0u64;
    for (id, name) in names {
        let node = &inv.nodes[id - 1];
        let path = local(&node.path, NATIVE)?;
        let len = fs::metadata(&path)?.len();
        bytes = bytes.checked_add(len).context("Package size overflow")?;
        let sha256 = digest(&path)?;
        let internal_name = node
            .internal_name
            .clone()
            .context("Missing internal file name")?;
        files.push(Member {
            source: path,
            name,
            sha256,
            internal_name,
            bytes: len,
        });
    }
    let fingerprint = hash(&serde_json::to_vec(&(&files, &links, &repairs))?);
    Ok(Plan {
        files,
        links,
        repairs,
        fingerprint,
        bytes,
    })
}
pub fn pack_plan(p: PackPreview) -> Result<Value> {
    let offset = p.offset.unwrap_or(0);
    ensure!(
        offset == 0 || p.fingerprint.is_some(),
        "Supply the fingerprint for later pages"
    );
    let plan = plan(p.source)?;
    ensure!(
        p.fingerprint
            .as_ref()
            .is_none_or(|f| f == &plan.fingerprint),
        "Stale pack fingerprint"
    );
    let n = plan.files.len();
    ensure!(offset < n, "Invalid offset");
    let end = (offset + 100).min(n);
    Ok(
        json!({"fingerprint":plan.fingerprint,"root_name":plan.files[0].name,
        "file_count":n,"reference_count":plan.links.len(),"bytes":plan.bytes,
        "files":plan.files[offset..end],"next_offset":(end<n).then_some(end),
        "repairs":plan.repairs,"layout":"flat","requires_reopen_verification":true}),
    )
}
fn verify(dir: &Path, plan: &Plan) -> Result<()> {
    let path = dir.join(&plan.files[0].name);
    let mut actual = Inventory::default();
    actual.disk(checked_path(&path)?)?;
    ensure!(
        actual.nodes.len() == plan.files.len(),
        "Reopened package file count changed"
    );
    let mut names = HashMap::new();
    for file in &plan.files {
        let copy = dir.join(&file.name);
        let path = checked_path(&copy)?;
        let id = actual.ids.get(&key(path)).copied().with_context(|| {
            format!("{} did not resolve inside the copied directory", file.name)
        })?;
        let node = &actual.nodes[id - 1];
        ensure!(
            node.scanned && node.internal_name.as_ref() == Some(&file.internal_name),
            "Unresolved or wrong file after copying {}",
            file.name
        );
        ensure!(
            file.sha256 == digest(path)? && file.sha256 == digest(&file.source)?,
            "Source or copy changed: {}",
            file.name
        );
        names.insert(id, key(&file.name));
    }
    let mut links = Vec::new();
    for edge in &actual.edges {
        ensure!(
            edge.resolved && !edge.identity_changed && !edge.external && !edge.disabled,
            "Copied reference failed verification: {}",
            edge.reported_path
        );
        links.push(Connection {
            parent: names[&edge.parent].clone(),
            descriptor: edge.descriptor,
            child: names[&edge.child].clone(),
            file_type: edge.file_type,
        });
    }
    links.sort();
    ensure!(
        plan.links == links,
        "References changed after reopening the package"
    );
    Ok(())
}
pub fn pack_copy(p: PackCopy) -> Result<Value> {
    let plan = plan(p.source)?;
    ensure!(
        plan.fingerprint == p.fingerprint,
        "Stale pack fingerprint. Review the plan again."
    );
    let folder = tempfile::Builder::new()
        .prefix("collected-")
        .tempdir_in(output_dir()?)?;
    let path = folder.path().join(&plan.files[0].name);
    for file in &plan.files {
        let mut src = fs::File::open(&file.source)?;
        let mut copy = fs::File::create_new(folder.path().join(&file.name))?;
        ensure!(
            io::copy(&mut src, &mut copy)? == file.bytes,
            "Source size changed"
        );
        copy.sync_all()?;
    }
    verify(folder.path(), &plan).context("Could not verify self-contained Inventor copy")?;
    let directory = folder.keep();
    Ok(
        json!({"directory":directory,"path":path,"fingerprint":plan.fingerprint,"file_count":plan.files.len(),
       "reference_count":plan.links.len(),"repairs":plan.repairs,"bytes":plan.bytes,"verified":true}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn copy_names() {
        for bad in [
            "CON.ipt",
            "nul .v1.iam",
            "COM1.ipt",
            "f:alternate.idw:stream",
            "A.ipt.",
            "n?.dwg",
            " .iam",
            "Lpt².ipt",
            "evil.ipt.exe",
        ] {
            assert!(basename(bad).is_err(), "{bad}");
        }
        assert_eq!(basename(r"C:\folder\支架 v2.ipt").unwrap(), "支架 v2.ipt");
    }
}
