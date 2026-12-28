//! Change selected iPart occurrences by rebinding to inspected linked members.
//! Build new IAM owners bottom-up. Never edit shared custom IPTs in place.
use super::*;
use crate::modeling::isolation::{History, files};
use iam::layout::{AssemblyState, Placement, placements};
use std::collections::{BTreeSet, HashMap};
mod bom;
mod build;
mod scene;
use scene::{Member, Scene};

type Route = Vec<String>;
type Sources = BTreeMap<PathBuf, String>;
type Edits = BTreeMap<Route, Member>;
type Owners = BTreeMap<Route, String>;

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct IPartRoute {
    /// Exact occurrence names, starting at the active assembly. Each segment is one level.
    path: Route,
    /// One-based row required on the destination member.
    row: i32,
    /// Existing linked IPT. Required for a custom member or a different factory.
    /// For a standard factory this defaults to the native row's existing cache file.
    member_file: Option<String>,
    /// Omit to require the original factory. To change factories specify the exact destination factory IPT as well.
    factory_file: Option<String>,
    /// Include every unsuppressed occurrence of this exact source IPT in the root, including repeated parents.
    #[serde(default)]
    all_instances: bool,
    /// If provided, must match the destination IPT's actual Part Number iProperty.
    expected_part_number: Option<String>,
}
request!(IPartRoutes {
    document_id:String,
    changes:Vec<IPartRoute>
});
request!(EditIPartRoutes {
    document_id:String,
    changes:Vec<IPartRoute>,
    /// The reviewed source assembly, member files, BOM and exact occurrence set.
    fingerprint:String
});
request!(IPartRoutesAudit {
    document_id: String
});

fn validate(changes: &[IPartRoute]) -> Result<()> {
    ensure!(
        (1..=32).contains(&changes.len()),
        "Specify 1 to 32 iPart changes"
    );
    let mut seen = BTreeSet::new();
    for v in changes {
        ensure!(
            (1..=24).contains(&v.path.len()),
            "Use 1 to 24 occurrence levels"
        );
        for seg in &v.path {
            label(seg)?;
        }
        ensure!(seen.insert(&v.path), "Duplicate selection");
        index(v.row)?;
        if let Some(n) = &v.expected_part_number {
            label(n)?;
        }
        ensure!(
            v.factory_file.is_none() || v.member_file.is_some(),
            "Explicit factory changes require a target member file"
        );
        for name in [v.factory_file.as_ref(), v.member_file.as_ref()]
            .into_iter()
            .flatten()
        {
            let p = Path::new(name);
            drive(p)?;
            ensure!(
                p.extension().is_some_and(|e| e.eq_ignore_ascii_case("ipt")),
                "Expected an IPT"
            );
        }
    }
    Ok(())
}

// Two paths through repeated occurrences may share one new subassembly only
// when their source file AND every relative leaf replacement are identical.
fn allocate(owners: &BTreeMap<Route, PathBuf>, changes: &Edits) -> Result<Owners> {
    let mut unique = BTreeMap::new();
    let mut result = Owners::new();
    let mut used = owners
        .values()
        .map(|p| Ok(files::basename(p)?.to_uppercase()))
        .collect::<Result<BTreeSet<_>>>()?;
    let mut n = 0;
    for (owner, source) in owners {
        let relative = changes
            .iter()
            .filter_map(|(path, member)| {
                path.strip_prefix(owner.as_slice())
                    .map(|suffix| (suffix, member.file.as_path()))
            })
            .collect::<Vec<_>>();
        if relative.is_empty() {
            continue;
        }
        let name = unique.entry((source, relative)).or_insert_with(|| {
            if owner.is_empty() {
                return "Switched.iam".to_owned();
            }
            loop {
                n += 1;
                let next = format!("IPartRoute{n:03}.iam");
                if used.insert(next.to_uppercase()) {
                    return next;
                }
            }
        });
        result.insert(owner.clone(), name.clone());
    }
    ensure!(
        result.contains_key(&Vec::new()) && result.len() <= 128,
        "Expected 1 to 128 affected assembly paths"
    );
    Ok(result)
}
struct Review {
    scene: Scene,
    changes: Edits,
    owners: Owners,
    sources: Sources,
    report: Value,
}
fn review(a: &Obj, d: &Obj, id: &str, changes: &[IPartRoute]) -> Result<Review> {
    validate(changes)?;
    let scene = Scene::read(d)?;
    let mut sources = scene.sources.clone();
    let mut edits = Edits::new();
    let mut jobs = Vec::new();
    let mut inspected = HashMap::new();
    for spec in changes {
        let old = scene.member(&spec.path)?;
        let file = match &spec.member_file {
            Some(v) => scene::local_ipt(v)?,
            None => {
                ensure!(!old.custom, "Supply an existing distinct linked custom IPT");
                scene::standard(a, old, spec.row)?
            }
        };
        ensure!(file != old.file, "Source and target member are identical");
        let desired = if let Some(p) = &spec.factory_file {
            scene::local_ipt(p)?
        } else {
            old.factory.clone()
        };
        let member = if let Some(existing) = scene.members.get(&file) {
            existing
        } else {
            if !inspected.contains_key(&file) {
                inspected.insert(file.clone(), scene::inspect(a, &file)?);
            }
            &inspected[&file]
        };
        ensure!(
            member.file == file && member.row == spec.row && member.factory == desired,
            "Destination row, factory or member file differs from the request"
        );
        ensure!(
            spec.expected_part_number
                .as_ref()
                .is_none_or(|n| n == &member.part_number),
            "Unexpected destination part number"
        );
        member.pin(&mut sources)?;
        let paths = scene.aliases(old);
        let selected = if spec.all_instances {
            paths.clone()
        } else {
            vec![spec.path.clone()]
        };
        for path in &selected {
            scene.editable(path)?;
            ensure!(
                edits.insert(path.clone(), member.clone()).is_none(),
                "Overlapping edits to {path:?}"
            );
        }
        ensure!(
            edits.len() <= 512,
            "Too many paths after expanding shared members"
        );
        jobs.push(json!({"path":spec.path,"all_instances":spec.all_instances,"aliases":paths,
            "selected":selected,"from":old,"to":member,"factory_changed":old.factory!=member.factory}));
    }
    let owners = allocate(&scene.owners, &edits)?;
    let plan = owners
        .iter()
        .map(|(path, name)| json!({"path":path,"assembly":scene.owners[path],"copy":name}))
        .collect::<Vec<_>>();
    let mut report = json!({"document_id":id,"geometry_version":scene.version,"source":scene.owners[&Route::new()],
        "changes":jobs,"occurrences_changed":edits.len(),"owners":plan,"source_sha256":sources,
        "layout_sha256":scene.signature()?,"bom":scene.bom,
        "scope":"New IAMs referencing existing linked IPTs. Only the listed owner paths are rebound. Shared member files and original assemblies are never edited. Keep all referenced sources available."});
    report["fingerprint"] = json!(hash(&serde_json::to_vec(&(
        "ipart-routes-v1",
        changes,
        &report
    ))?));
    Ok(Review {
        scene,
        changes: edits,
        owners,
        sources,
        report,
    })
}
fn guarded<T>(a: &Obj, id: &str, operation: impl FnOnce(&Obj) -> Result<T>) -> Result<T> {
    let d = target(a, id, &[ASSEMBLY])?;
    let manager = a.obj("TransactionManager")?;
    ensure!(
        manager.pending_transaction()?.is_none() && d.flag("IsModifiable")?,
        "Finish active edits before reviewing iPart routes"
    );
    clean(&d)?;
    let history = History::read(&manager)?;
    let docs = a.obj("Documents")?;
    let count = docs.int("Count")?;
    let silent = a.flag("SilentOperation")?;
    let version = d.obj("ComponentDefinition")?.text("ModelGeometryVersion")?;
    a.set("SilentOperation", true)?;
    let result = operation(&d);
    a.set("SilentOperation", silent)
        .context("Restore Inventor SilentOperation")?;
    ensure!(active(a)?.same(&d)?, "The active assembly changed");
    ensure!(docs.int("Count")? == count, "Open document count changed");
    ensure!(
        manager.pending_transaction()?.is_none(),
        "Unexpected active transaction"
    );
    ensure!(
        history == History::read(&manager)?,
        "Undo or redo history changed"
    );
    ensure!(
        d.obj("ComponentDefinition")?.text("ModelGeometryVersion")? == version,
        "Source geometry version changed"
    );
    clean(&d)?;
    result
}
pub fn ipart_routes_audit(a: &Obj, p: IPartRoutesAudit) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    Scene::read(&d)?.audit()
}
pub fn ipart_routes_plan(a: &Obj, p: IPartRoutes) -> Result<Value> {
    guarded(a, &p.document_id, |d| {
        let r = review(a, d, &p.document_id, &p.changes)?;
        scene::verify_files(&r.sources)?;
        Ok(r.report)
    })
}
fn apply(a: &Obj, p: EditIPartRoutes, trial: bool) -> Result<Value> {
    ensure!(
        p.fingerprint.len() == 64 && p.fingerprint.bytes().all(|c| c.is_ascii_hexdigit()),
        "Expected a plan fingerprint"
    );
    let (mut result, scratch) = guarded(a, &p.document_id, |d| {
        let r = review(a, d, &p.document_id, &p.changes)?;
        ensure!(
            r.report["fingerprint"] == p.fingerprint,
            "Stale iPart path plan. Review again"
        );
        scene::verify_files(&r.sources)?;
        let scratch = tempfile::Builder::new()
            .prefix("ipart-routes-")
            .tempdir_in(output_dir()?)?;
        let work = build::run(a, &r, scratch.path());
        scene::verify_files(&r.sources)?;
        let refreshed = Scene::read(d)?;
        ensure!(
            r.scene.signature()? == refreshed.signature()?
                && r.scene.bom == refreshed.bom
                && r.scene.sources == refreshed.sources,
            "Source assembly changed"
        );
        Ok((work?, scratch))
    })?;
    result["fingerprint"] = json!(p.fingerprint);
    result["sources_verified"] = json!(true);
    result["history_verified"] = json!(true);
    result["committed"] = json!(!trial);
    result["reopened"] = json!(true);
    if trial {
        scratch.close()?;
        result["rollback_verified"] = json!(true);
    } else {
        result["path"] = json!(scratch.path().join("Switched.iam"));
        result["directory"] = json!(scratch.keep());
    }
    Ok(result)
}
pub fn ipart_routes_trial(a: &Obj, p: EditIPartRoutes) -> Result<Value> {
    apply(a, p, true)
}
pub fn ipart_routes_export(a: &Obj, p: EditIPartRoutes) -> Result<Value> {
    apply(a, p, false)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn route(labels: &[&str]) -> Route {
        labels.iter().map(|v| v.to_string()).collect()
    }
    fn target_member(file: &str) -> Member {
        Member {
            file: file.into(),
            factory: "C.ipt".into(),
            part_number: "C01".to_owned(),
            row: 1,
            custom: true,
            name: "Thin".to_owned(),
            sha256: "1".repeat(64),
            factory_sha256: "2".repeat(64),
        }
    }
    fn owners() -> BTreeMap<Route, PathBuf> {
        BTreeMap::from([
            (vec![], "Root.iam".into()),
            (route(&["North"]), "Repeated.iam".into()),
            (route(&["South"]), "Repeated.iam".into()),
        ])
    }
    #[test]
    fn shared_leaf_and_identical_owner_edits() {
        let mut edits = Edits::from([(route(&["North", "L"]), target_member("Thin9.ipt"))]);
        let mut parents = owners();
        let mut tree = allocate(&parents, &edits).unwrap();
        assert_eq!(tree.len(), 2);
        assert_eq!(tree[&Route::new()], "Switched.iam");
        assert!(!tree.contains_key(&route(&["South"])));
        edits.insert(route(&["South", "L"]), target_member("Thin9.ipt"));
        tree = allocate(&parents, &edits).unwrap();
        assert_eq!(tree[&route(&["North"])], tree[&route(&["South"])]);
        edits.insert(route(&["South", "L"]), target_member("Thin12.ipt"));
        tree = allocate(&parents, &edits).unwrap();
        assert_ne!(tree[&route(&["North"])], tree[&route(&["South"])]);
        parents.insert(route(&["South"]), "IPartRoute001.iam".into());
        edits.insert(route(&["South", "L"]), target_member("Thin9.ipt"));
        tree = allocate(&parents, &edits).unwrap();
        assert_ne!(tree[&route(&["North"])], tree[&route(&["South"])]);
        assert!(tree.values().all(|name| name != "IPartRoute001.iam"));
    }
    #[test]
    fn repeated_owners_different_siblings_do_not_merge() {
        let edits = Edits::from([
            (route(&["North", "L"]), target_member("Thin9.ipt")),
            (route(&["South", "R"]), target_member("Thin9.ipt")),
        ]);
        let tree = allocate(&owners(), &edits).unwrap();
        assert_ne!(tree[&route(&["North"])], tree[&route(&["South"])]);
    }
    #[test]
    fn invalid_route_specs_fail_without_opening_documents() {
        let selected = |value| serde_json::from_value::<IPartRoute>(value).unwrap();
        for value in [
            json!({"path":[],"row":1}),
            json!({"path":["A"],"row":0}),
            json!({"path":["A"],"row":1,"factory_file":"C:/test/B.ipt"}),
            json!({"path":["A"],"row":1,"member_file":"other.ipt"}),
            json!({"path":["A"],"row":1,"member_file":"C:/test/file.iam"}),
            json!({"path":["A"],"row":1,"member_file":"C:/test/../file.ipt"}),
            json!({"path":vec!["branch";25],"row":1}),
        ] {
            assert!(validate(&[selected(value)]).is_err());
        }
        let make =
            || selected(json!({"path":["Root","Pin"],"row":2,"member_file":"C:/test/pin.ipt"}));
        validate(&[make()]).unwrap();
        assert!(validate(&[make(), make()]).is_err());
        assert!(validate(&[]).is_err());
    }
}
