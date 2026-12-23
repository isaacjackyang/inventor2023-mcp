//! Isolate nested configuration changes in a self-contained IAM package.
//! The same source can occur along multiple paths. Each distinct owner
//! path has its own copy, even when several owners point at one source.
use super::*;
use crate::modeling::isolation::{History, files};
use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};
mod build;
mod verify;

request!(BranchPlan{document_id:String, changes:Vec<BranchChange>});
request!(BranchEdit{document_id:String, changes:Vec<BranchChange>, fingerprint:String});
request!(BranchAudit{document_id:String, expected_identity_sha256:Option<String>});

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct BranchChange {
    /// Exact nested occurrence path, at least two levels.
    path: Vec<String>,
    /// Existing state on the chosen component. Does not require a matching parent preset.
    model_state: Option<String>,
    /// Flexible flag on the selected subassembly, stored in its private parent.
    flexible: Option<bool>,
}
type Names = Vec<String>;
type Copies = BTreeMap<Names, String>;
type Sources = BTreeMap<PathBuf, String>;

struct BranchReview {
    scene: Scene,
    sources: Sources,
    root: PathBuf,
    root_state: String,
    copies: Copies,
    report: Value,
}
fn checked_paths(changes: &[BranchChange]) -> Result<BTreeSet<Names>> {
    ensure!(
        (1..=32).contains(&changes.len()),
        "Use 1 to 32 nested configuration changes"
    );
    let mut owners = BTreeSet::new();
    let mut unique = BTreeSet::new();
    for change in changes {
        let p = &change.path;
        validate_path(p)?;
        ensure!(p.len() >= 2, "Use assembly_motion for a top-level path");
        ensure!(unique.insert(p), "Combine edits to the same occurrence");
        ensure!(
            change.model_state.is_some() || change.flexible.is_some(),
            "Provide model_state or flexible"
        );
        if let Some(state) = &change.model_state {
            check::label(state)?;
        }
        for i in 1..p.len() {
            owners.insert(p[..i].to_vec());
        }
    }
    ensure!(owners.len() <= 128, "Too many private assemblies");
    for change in changes {
        ensure!(
            change.model_state.is_none() || !owners.contains(&change.path),
            "Changing a model state can invalidate a deeper selection. Reopen the export and review that edit separately"
        );
    }
    Ok(owners)
}
fn allocate(owners: BTreeSet<Names>, sources: &Sources) -> Result<Copies> {
    let mut used = BTreeSet::new();
    for source in sources.keys() {
        ensure!(
            used.insert(files::basename(source)?.to_lowercase()),
            "Duplicate dependency filenames"
        );
    }
    let mut next = 1;
    let mut copies = BTreeMap::new();
    for owner in owners {
        loop {
            let name = format!("Branch{next:03}.iam");
            next += 1;
            if used.insert(name.to_lowercase()) {
                copies.insert(owner, name);
                break;
            }
        }
    }
    Ok(copies)
}
fn current_state(c: &Obj) -> Result<String> {
    c.obj("ModelStates")?.obj("ActiveModelState")?.text("Name")
}
fn ready(d: &Obj) -> Result<()> {
    ensure!(
        !d.flag("Dirty")? && !d.flag("RequiresUpdate")?,
        "Update and save the source assembly first"
    );
    Ok(())
}
fn review(x: &Ctx<'_>, id: &str, changes: &[BranchChange]) -> Result<BranchReview> {
    let owners = checked_paths(changes)?;
    ready(x.d)?;
    let references = source_files(x)?;
    let root = files::path(x.d, "iam")?;
    let root_state = current_state(x.c)?;
    let sources = verify::inventory(x.d)?;
    let copies = allocate(owners, &sources)?;
    let scene = Scene::read(x)?;
    let mut plan = vec![];
    let mut rows = vec![];
    for (p, file) in &copies {
        let m = scene.member(p)?;
        let o = scene.object(p)?;
        ensure!(
            !m.part && !o.flag("Adaptive")? && !o.flag("IsSubstituteOccurrence")?,
            "Use non-adaptive, non-substitute assembly owners at {p:?}"
        );
        plan.push(json!({"owner":p,"source":verify::source(m,&sources)?,"copy":file,"model_state":m.model_state,"key":m.key}));
    }
    for change in changes {
        let path = &change.path;
        let o = scene.object(path)?;
        let m = scene.member(path)?;
        verify::source(m, &sources)?;
        ensure!(
            !o.flag("Adaptive")? && !o.flag("IsSubstituteOccurrence")?,
            "Adaptive or substitute component at {path:?}"
        );
        ensure!(
            change.flexible.is_none() || !m.part,
            "Flexibility requires an assembly at {path:?}"
        );
        let states = state_names(o)?;
        if let Some(name) = &change.model_state {
            ensure!(
                states.contains(name),
                "Unknown model state {name} at {path:?}, available {states:?}"
            );
            ensure!(
                o.obj("Definition")?
                    .obj("ModelStates")?
                    .item(name.as_str())?
                    .int("ModelStateType")?
                    != 118018,
                "Substitute states are unsupported"
            );
        }
        ensure!(
            change.flexible.is_some_and(|v| Some(v) != m.flexible)
                || change
                    .model_state
                    .as_ref()
                    .is_some_and(|v| Some(v) != m.model_state.as_ref()),
            "No configuration change at {path:?}"
        );
        rows.push(json!({"before":m,"requested":change,"available_states":states,"owner_file":copies[&path[..path.len()-1]]}));
    }
    ready(x.d)?;
    verify_files(references)?;
    ensure!(
        x.c.text("ModelGeometryVersion")? == scene.version,
        "Assembly changed during review"
    );
    let mut report = json!({"document_id":id,"can_apply":true,"source":root,"root_state":root_state,
      "source_sha256":sources,"assembly_sha256":scene.signature()?,"copies":plan,"changes":rows,
      "scope":"Export an independent package. Only the listed owner occurrences are rebound. Model-state changes may alter descendants. Trial verifies the saved package and reports interference."});
    report["fingerprint"] = json!(hash(&report)?);
    Ok(BranchReview {
        scene,
        sources,
        root,
        root_state,
        copies,
        report,
    })
}
pub fn assembly_branch_plan(a: &Obj, p: BranchPlan) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    Ok(review(&Ctx { a, d: &d, c: &c }, &p.document_id, &p.changes)?.report)
}
pub fn assembly_branch_audit(a: &Obj, p: BranchAudit) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    ready(&d)?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let references = source_files(&x)?;
    let scene = Scene::read(&x)?;
    let mut result = verify::identity(&scene, &d)?;
    if let Some(want) = &p.expected_identity_sha256 {
        // The digest stays portable when an entire package is moved. Matching
        // bytes alone cannot detect Inventor resolving a part in another folder.
        let root = files::path(&d, "iam")?;
        verify::private(&d, root.parent().context("Missing package directory")?)?;
        ensure!(
            result["identity_sha256"] == *want,
            "Assembly files, keys or nested configuration changed"
        );
    }
    ready(&d)?;
    verify_files(references)?;
    ensure!(
        scene.version == c.text("ModelGeometryVersion")?,
        "Assembly changed during audit"
    );
    result["identity_compared"] = json!(p.expected_identity_sha256.is_some());
    result["package_paths_verified"] = json!(p.expected_identity_sha256.is_some());
    result["document_id"] = json!(p.document_id);
    Ok(result)
}
pub fn assembly_branch_trial(a: &Obj, p: BranchEdit) -> Result<Value> {
    execute(a, p, true)
}
pub fn assembly_branch_export(a: &Obj, p: BranchEdit) -> Result<Value> {
    execute(a, p, false)
}
fn execute(a: &Obj, p: BranchEdit, trial: bool) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let tm = a.obj("TransactionManager")?;
    ensure!(
        tm.pending_transaction()?.is_none() && d.flag("IsModifiable")?,
        "Finish active commands before exporting"
    );
    let docs = a.obj("Documents")?;
    let count = docs.int("Count")?;
    let history = History::read(&tm)?;
    let r = review(&x, &p.document_id, &p.changes)?;
    ensure!(
        r.report["fingerprint"] == p.fingerprint,
        "Stale branch plan. Review again"
    );
    let originals = source_files(&x)?;
    let silent = a.flag("SilentOperation")?;
    let scratch = tempfile::Builder::new()
        .prefix(if trial { "branch-trial-" } else { "branch-" })
        .tempdir_in(output_dir()?)?;
    a.set("SilentOperation", true)?;
    let result = build::package(a, &r, &p.changes, scratch.path(), trial);
    a.set("SilentOperation", silent)
        .context("Restore SilentOperation")?;
    ensure!(
        active(a)?.same(&d)? && docs.int("Count")? == count && tm.pending_transaction()?.is_none(),
        "Document or transaction changed during branch operation"
    );
    ready(&d)?;
    verify_files(originals)?;
    ensure!(
        verify::inventory(&d)? == r.sources
            && Scene::read(&x)?.signature()? == r.scene.signature()?,
        "A source or placement changed"
    );
    ensure!(
        history == History::read(&tm)?,
        "Undo or redo history changed during branch operation"
    );
    let mut out = result?;
    if trial {
        scratch.close()?;
        out["rollback_verified"] = json!(true);
    } else {
        out["path"] = json!(scratch.path().join(files::basename(&r.root)?));
        out["directory"] = json!(scratch.keep());
    }
    out["reopened"] = json!(true);
    out["committed"] = json!(!trial);
    out["sources_verified"] = json!(true);
    out["history_verified"] = json!(true);
    out["fingerprint"] = json!(p.fingerprint);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn selected(names: &[&str]) -> BranchChange {
        BranchChange {
            path: names.iter().map(|n| n.to_string()).collect(),
            model_state: None,
            flexible: Some(false),
        }
    }

    #[test]
    fn repeated_parents_are_distinct_but_sibling_edits_share_a_copy() -> Result<()> {
        let paths = checked_paths(&[
            selected(&["West", "A"]),
            selected(&["East", "A"]),
            selected(&["West", "B"]),
        ])?;
        let src = BTreeMap::from([(PathBuf::from("branch001.IAM"), "a".to_owned())]);
        let copies = allocate(paths, &src)?;
        assert_eq!(copies.len(), 2);
        assert_eq!(copies[&vec!["East".to_owned()]], "Branch002.iam");
        assert_eq!(copies[&vec!["West".to_owned()]], "Branch003.iam");
        Ok(())
    }
    #[test]
    fn branch_order_is_bottom_up_and_deterministic() -> Result<()> {
        let paths = checked_paths(&[
            selected(&["E", "C", "L", "Slide"]),
            selected(&["E", "C", "K", "Slide"]),
            selected(&["W", "C", "K", "Slide"]),
            selected(&["E", "C"]),
        ])?;
        assert_eq!(paths.len(), 7);
        let mut done = BTreeSet::new();
        for p in paths.iter().rev() {
            for child in paths
                .iter()
                .filter(|q| q.len() > p.len() && q.starts_with(p))
            {
                assert!(done.contains(child));
            }
            done.insert(p.clone());
        }
        Ok(())
    }
    #[test]
    fn reject_ambiguous_nested_targets() {
        assert!(checked_paths(&[]).is_err());
        assert!(checked_paths(&[selected(&["West"])]).is_err());
        assert!(checked_paths(&[selected(&["West", "A"]), selected(&["West", "A"])]).is_err());
        let mut parent = selected(&["West", "A"]);
        parent.flexible = None;
        assert!(checked_paths(std::slice::from_ref(&parent)).is_err());
        parent.model_state = Some("Service".to_string());
        assert!(checked_paths(&[parent, selected(&["West", "A", "Slide"])]).is_err());
        assert!(checked_paths(&[selected(&["Upper"; 33])]).is_err());
    }
    #[test]
    fn duplicated_filenames_are_never_silently_flattened() {
        let sources = Sources::from([
            (PathBuf::from("d1/Rail.iam"), "a".into()),
            (PathBuf::from("d2/rail.IAM"), "b".into()),
        ]);
        assert!(allocate(BTreeSet::new(), &sources).is_err());
    }
}
