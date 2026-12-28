//! A single ordered queue across visible, saved iPart factories. Receipts
//! remain compatible with an individual creation and with single-factory jobs.
use super::*;
use std::time::Instant;

request!(IPartMultiBatch {
    /// Ordered reviews for at least two distinct factory files. May be interleaved.
    #[schemars(length(min = 2, max = 16))]
    reviews:Vec<IPartReview>
});
request!(CreateIPartMultiBatch {
    /// Keep every item, including prior completions, in the reviewed order.
    #[schemars(length(min = 2, max = 16))]
    reviews:Vec<IPartReview>,
    /// From ipart_multi_batch_plan. Replan after a partial execution.
    fingerprint:String
});

// Compare Windows paths by component, including directories that do not exist
// yet. A planned file must also never become another member's parent folder.
fn normalized(path: &Path) -> Result<PathBuf> {
    drive(path)?;
    for part in path.components() {
        if let Component::Normal(s) = part {
            ensure!(
                !s.to_string_lossy().ends_with(['.', ' ']),
                "Ambiguous Windows path"
            );
        }
    }
    Ok(PathBuf::from(
        path.to_str()
            .context("Invalid path")?
            .replace('/', "\\")
            .to_uppercase(),
    ))
}

fn overlaps(a: &Path, b: &Path) -> bool {
    a.starts_with(b) || b.starts_with(a)
}

fn state(root: &Path, member: &Value, path: &Path, token: &str) -> Result<Option<String>> {
    let job = job_path(
        root,
        member["request_id"]
            .as_str()
            .context("Missing request ID")?,
    )?;
    safe_parent(path)?;
    ensure!(
        absent(&path.with_extension("ipt.mcp-lock"))?,
        "Destination is reserved"
    );
    batch::state(&job, path, token, |out| {
        ensure!(
            out["factory_file"] == member["factory_file"]
                && out["row"] == member["row"]
                && out["member"] == member["member"]
                && out["custom"] == member["custom_factory"]
                && out["custom_input"] == member["ordered_custom_values"],
            "Receipt does not match the reviewed factory, member or custom inputs"
        );
        Ok(())
    })
}

fn plan(root: &Path, reviews: &[IPartReview]) -> Result<Value> {
    ensure!(
        (2..=16).contains(&reviews.len()),
        "Use 2 to 16 iPart members"
    );
    let mut groups = Vec::<(&FactorySnapshot, Vec<usize>)>::new();
    let mut sources = BTreeMap::<PathBuf, usize>::new();
    let mut rows = BTreeMap::new();
    let mut ids = HashSet::new();
    let mut jobs = vec![];
    let mut outputs = Vec::<PathBuf>::new();
    let mut members = vec![];
    let (mut ready, mut verified, mut blocked) = (0, 0, 0);
    for (i, r) in reviews.iter().enumerate() {
        let item = i + 1;
        let s = &r.snapshot;
        let values = r.values()?;
        let path = r.output(root)?;
        let source = normalized(Path::new(&s.factory_file))?;
        let group = *sources.entry(source).or_insert_with(|| {
            groups.push((s, vec![]));
            groups.len() - 1
        });
        let (first, items) = &mut groups[group];
        ensure!(
            s.factory_file == first.factory_file
                && s.sha256 == first.sha256
                && s.custom_factory == first.custom_factory
                && s.cache_dir == first.cache_dir,
            "Conflicting factory path, revision or cache at item {item}"
        );
        items.push(item);
        if let Some(previous) = rows.insert((group, s.index), s) {
            ensure!(
                previous == s,
                "Conflicting snapshots of row {} at item {item}",
                s.index
            );
        }
        ensure!(
            ids.insert(r.request_id.to_ascii_lowercase()),
            "Repeated request ID at item {item}"
        );
        jobs.push(normalized(&job_path(root, &r.request_id)?)?);
        let dest = normalized(&path)?;
        ensure!(
            !outputs.iter().any(|p| overlaps(p, &dest)),
            "Duplicate or overlapping member output at item {item}"
        );
        outputs.push(dest);

        let token = fingerprint(r, &path)?;
        let mut m = json!({"item":item,"factory_file":s.factory_file,"factory_sha256":s.sha256,
            "custom_factory":s.custom_factory,"row":s.index,"member":s.member,"path":path,
            "request_id":r.request_id,"fingerprint":token,"ordered_custom_values":values,
            "native_defaults":values.is_empty()});
        match state(root, &m, &path, &token) {
            Ok(None) => {
                m["state"] = json!("ready");
                ready += 1;
            }
            Ok(Some(sha)) => {
                m["state"] = json!("verified");
                m["sha256"] = json!(sha);
                verified += 1;
            }
            Err(e) => {
                m["state"] = json!("blocked");
                m["reason"] = json!(format!("{e:#}"));
                blocked += 1;
            }
        }
        members.push(m);
    }
    ensure!(groups.len() >= 2, "Use at least two distinct factories");
    for source in sources.keys() {
        ensure!(
            !outputs.iter().chain(&jobs).any(|p| overlaps(source, p)),
            "Member output or receipt overlaps a source factory"
        );
    }
    for (i, path) in outputs.iter().enumerate() {
        let lock = path.with_extension("IPT.MCP-LOCK");
        ensure!(
            !outputs
                .iter()
                .chain(sources.keys())
                .any(|p| overlaps(p, &lock)),
            "A member lock overlaps a source or output"
        );
        for (j, job) in jobs.iter().enumerate() {
            ensure!(
                (i == j && reviews[i].snapshot.custom_factory)
                    || (!overlaps(path, job) && !overlaps(&lock, job)),
                "Member output overlaps a receipt directory"
            );
        }
    }
    let factories: Vec<_> = groups
        .into_iter()
        .map(|(s, items)| {
            json!({
                "factory_file":s.factory_file,"sha256":s.sha256,"custom_factory":s.custom_factory,
                "cache_dir":s.cache_dir,"items":items
            })
        })
        .collect();
    let token = hash(&serde_json::to_vec(&(
        "ipart-multi-batch-v1",
        root,
        &members,
    ))?);
    Ok(
        json!({"fingerprint":token,"factory_count":factories.len(),"factories":factories,
        "members":members,"ready":ready,"verified":verified,"blocked":blocked,"can_execute":blocked==0,
        "scope":"File and receipt checks only. Keep every saved, up-to-date factory visible in Inventor. Creation checks all rows before writing. Completed members persist on failure. Replan the original queue to resume."}),
    )
}

pub fn ipart_multi_batch_plan(p: IPartMultiBatch) -> Result<Value> {
    plan(&root()?, &p.reviews)
}

fn execute(
    root: &Path,
    p: CreateIPartMultiBatch,
    mut check: impl FnMut(&FactorySnapshot) -> Result<String>,
    mut write: impl FnMut(IPartCreate) -> Result<Value>,
) -> Result<Value> {
    // Use the same budget as the motion_group handler. Preflighting many
    // open factories can itself take more than a single 50-second request.
    let configured = std::env::var("INVENTOR_MCP_TIMEOUT_SECONDS").ok();
    let timeout = crate::worker::motion_timeout(
        configured.is_some(),
        crate::worker::timeout(configured.as_deref())?,
    );
    let cutoff = timeout - timeout / 5;
    let start = Instant::now();
    let preview = plan(root, &p.reviews)?;
    ensure!(
        preview["fingerprint"] == p.fingerprint,
        "Multi-factory batch or output state changed. Run ipart_multi_batch_plan again"
    );
    ensure!(
        preview["can_execute"] == true,
        "Blocked iPart multi-factory batch. Inspect ipart_multi_batch_plan"
    );
    // All distinct (factory,row) pairs, even cached ones, must be valid before
    // the first irreversible member generation or creation of a receipt.
    let mut checked = HashSet::new();
    for (i, r) in p.reviews.iter().enumerate() {
        let s = &r.snapshot;
        if checked.insert((&s.factory_file, s.index)) {
            check(s).with_context(|| {
                format!(
                    "Multi-factory preflight item {}. No members generated",
                    i + 1
                )
            })?;
        }
    }
    ensure!(
        plan(root, &p.reviews)? == preview,
        "Output state changed during preflight. Replan before creating any members"
    );
    let mut results = vec![];
    let mut created = 0;
    for (i, r) in p.reviews.into_iter().enumerate() {
        let m = &preview["members"][i];
        let item = i + 1;
        let path = r.output(root)?;
        let token = m["fingerprint"]
            .as_str()
            .context("Missing member fingerprint")?;
        let mut result = json!({"item":item,"factory_file":m["factory_file"],"row":m["row"],
            "request_id":m["request_id"],"path":path});
        if m["state"] == "verified" {
            let sha = state(root, m, &path, token)?.context("Verified member disappeared")?;
            ensure!(m["sha256"] == sha, "Member changed after preflight");
            result["state"] = json!("verified");
            result["sha256"] = json!(sha);
        } else {
            if start.elapsed() >= cutoff {
                return Ok(
                    json!({"complete":false,"factory_count":preview["factory_count"],
                    "created":created,"verified":results.len()-created,"members":results,
                    "next_item":item,"reason":"Time budget reached. Replan the original batch before resuming."}),
                );
            }
            let generate = || -> Result<Value> {
                let document_id = check(&r.snapshot)?;
                ensure!(
                    state(root, m, &path, token)?.is_none(),
                    "Destination changed after preflight"
                );
                let reply = write(IPartCreate {
                    document_id,
                    review: r,
                    fingerprint: token.to_owned(),
                })?;
                let sha = state(root, m, &path, token)?
                    .context("Missing member receipt after creation")?;
                ensure!(
                    reply["output"]["path"] == m["path"] && reply["output"]["sha256"] == sha,
                    "Member output does not match the reviewed destination"
                );
                Ok(reply)
            };
            let reply = generate().with_context(|| {
                format!("Multi-factory batch stopped at item {item}. {created} new members confirmed. Inspect this output and replan. No files rolled back")
            })?;
            let cached = reply["cached"] == true;
            created += usize::from(!cached);
            result["state"] = json!(if cached { "verified" } else { "created" });
            result["sha256"] = reply["output"]["sha256"].clone();
        }
        results.push(result);
    }
    Ok(
        json!({"complete":true,"factory_count":preview["factory_count"],"created":created,
        "verified":results.len()-created,"members":results}),
    )
}

fn idle(a: &Obj) -> Result<()> {
    ensure!(
        a.flag("Ready")?
            && a.obj("TransactionManager")?
                .pending_transaction()?
                .is_none(),
        "Finish the current Inventor command first"
    );
    Ok(())
}

fn activate(a: &Obj, d: &Obj) -> Result<()> {
    idle(a)?;
    if !active(a)?.same(d)? {
        d.call("Activate", vec![])?;
    }
    ensure!(active(a)?.same(d)?, "Unexpected active document");
    idle(a)
}

struct OpenFactory {
    doc: Obj,
    document_id: String,
}

impl OpenFactory {
    fn locate(a: &Obj, s: &FactorySnapshot) -> Result<Self> {
        let docs = a.obj("Documents")?.obj("VisibleDocuments")?;
        let path = normalized(Path::new(&s.factory_file))?;
        let mut selected = None;
        for i in 1..=docs.int("Count")? {
            let doc = docs.item(i)?;
            let name = doc.text("FullFileName")?;
            if !name.is_empty() && normalized(Path::new(&name)).is_ok_and(|p| p == path) {
                ensure!(
                    selected.is_none(),
                    "Multiple visible documents match the same factory"
                );
                ensure!(kind(&doc)? == PART, "Expected a visible IPT factory");
                let doc = typed(doc)?;
                clean(&doc)?;
                selected = Some(Self {
                    document_id: id(&doc)?,
                    doc,
                });
            }
        }
        selected.context("Open every saved iPart factory in Inventor before creating the batch")
    }

    fn check(&self, a: &Obj, s: &FactorySnapshot) -> Result<String> {
        activate(a, &self.doc)?;
        let (doc, _) = checked_factory(a, &self.document_id, s)?;
        ensure!(doc.same(&self.doc)?, "Factory document changed");
        Ok(self.document_id.clone())
    }
}

pub fn ipart_multi_batch_create(a: &Obj, p: CreateIPartMultiBatch) -> Result<Value> {
    let root = root()?;
    idle(a)?;
    let initial = active(a)?;
    let original_id = id(&initial)?;
    let mut open = BTreeMap::new();
    let result = execute(
        &root,
        p,
        |s| {
            let factory = match open.entry(s.factory_file.clone()) {
                std::collections::btree_map::Entry::Vacant(slot) => {
                    slot.insert(OpenFactory::locate(a, s)?)
                }
                std::collections::btree_map::Entry::Occupied(slot) => slot.into_mut(),
            };
            factory.check(a, s)
        },
        |req| ipart_create(a, req),
    );
    // Restore on both ordinary success and error. Retain the original failure
    // when a second error occurs while returning to the previous window.
    let restore = activate(a, &initial).and_then(|_| {
        ensure!(id(&initial)? == original_id, "Original document changed");
        Ok(())
    });
    match (result, restore) {
        (Ok(mut report), Ok(())) => {
            report["restored"] = json!(true);
            Ok(report)
        }
        (Err(e), Ok(())) => Err(e),
        (Ok(_), Err(e)) => Err(
            e.context("Member writes may have completed. Could not restore the original document")
        ),
        (Err(e), Err(restore)) => Err(e.context(format!(
            "Could not restore the original document: {restore:#}"
        ))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Standard rows A1,A2 interleaved with two custom variants of B1.
    fn queue(dir: &Path) -> Result<Vec<IPartReview>> {
        let rows = [("A", 1), ("B", 1), ("A", 2), ("B", 1)];
        rows.into_iter()
            .enumerate()
            .map(|(i, (name, row))| {
                let custom = name == "B";
                let mut review = json!({
                    "snapshot":{"factory_file":dir.join(format!("{name}.ipt")),
                    "sha256":hash(name.as_bytes()),"index":row,"member":format!("{name}{row}"),
                    "part_name":format!("{name}{row}"),"custom_factory":custom,
                    "cells":[{"heading":"Height","value":"8 mm","valid":true,"custom":custom}]},
                    "request_id":format!("member-0{i}")
                });
                if custom {
                    review["name"] = json!(format!("custom-{i}"));
                    review["overrides"] = json!([{"column":1,"value":format!("{} mm",i+8)}]);
                } else {
                    review["snapshot"]["cache_dir"] = json!(dir.join("cache"));
                }
                Ok(serde_json::from_value(review)?)
            })
            .collect()
    }

    fn request(dir: &Path) -> Result<CreateIPartMultiBatch> {
        let reviews = queue(dir)?;
        let preview = plan(dir, &reviews)?;
        Ok(CreateIPartMultiBatch {
            reviews,
            fingerprint: preview["fingerprint"]
                .as_str()
                .context("Missing fingerprint")?
                .to_owned(),
        })
    }

    fn check(s: &FactorySnapshot) -> Result<String> {
        Ok(s.factory_file.clone())
    }

    fn simulate(dir: &Path, req: IPartCreate) -> Result<Value> {
        let r = &req.review;
        let s = &r.snapshot;
        assert_eq!(req.document_id, s.factory_file);
        let path = r.output(dir)?;
        assert_eq!(req.fingerprint, fingerprint(r, &path)?);
        receipt(dir, &r.request_id, &req.fingerprint, |_| {
            fs::create_dir_all(path.parent().unwrap())?;
            save_new(&path, req.fingerprint.as_bytes())?;
            Ok(
                json!({"path":path,"sha256":hash(req.fingerprint.as_bytes()),
                "factory_file":s.factory_file,"row":s.index,"member":s.member,
                "custom":s.custom_factory,"custom_input":r.values()?,"health":11778,"linked":true}),
            )
        })
    }

    #[test]
    fn preflight_checks_both_factories_before_writing() -> Result<()> {
        let tmp = tempfile::tempdir()?;
        let dir = tmp.path();
        let mut checked = vec![];
        let stopped = execute(
            dir,
            request(dir)?,
            |s| {
                checked.push(s.member.clone());
                ensure!(s.member != "A2", "stale factory");
                check(s)
            },
            |_| panic!("Premature write"),
        );
        assert!(stopped.is_err());
        assert_eq!(checked, ["A1", "B1", "A2"]);
        assert!(fs::read_dir(dir)?.next().is_none());

        let req = request(dir)?;
        let last = req.reviews[3].output(dir)?;
        let changed = execute(
            dir,
            req,
            |s| {
                if s.member == "A2" {
                    fs::create_dir_all(last.parent().unwrap())?;
                    save_new(&last, b"external")?;
                }
                check(s)
            },
            |_| panic!("Output changed during preflight"),
        );
        assert!(changed.is_err());
        assert_eq!(fs::read(last)?, b"external");
        assert!(!dir.join("cache").exists());
        Ok(())
    }

    #[test]
    fn resumes_interleaved_jobs_without_repeating_writes() -> Result<()> {
        let tmp = tempfile::tempdir()?;
        let dir = tmp.path();
        let stale = request(dir)?;
        let mut checked = vec![];
        let err = execute(
            dir,
            request(dir)?,
            |s| {
                checked.push(s.member.clone());
                ensure!(checked.len() != 6, "Factory changed on reactivation");
                check(s)
            },
            |item| simulate(dir, item),
        )
        .unwrap_err();
        assert!(err.to_string().contains("item 3"));
        assert_eq!(checked, ["A1", "B1", "A2", "A1", "B1", "A2"]);
        assert!(!job_path(dir, "member-02")?.exists());
        assert!(execute(dir, stale, |_| panic!(), |_| panic!()).is_err());
        let after = plan(dir, &queue(dir)?)?;
        assert_eq!(after["verified"], 2);
        assert_eq!(after["ready"], 2);
        assert_eq!(
            after["members"][3]["ordered_custom_values"],
            json!(["11 mm"])
        );
        let mut order = vec![];
        let done = execute(dir, request(dir)?, check, |item| {
            order.push(item.review.request_id.clone());
            simulate(dir, item)
        })?;
        assert_eq!(order, ["member-02", "member-03"]);
        assert_eq!(done["created"], 2);
        assert_eq!(done["verified"], 2);
        assert_eq!(done["complete"], true);
        let cached = execute(dir, request(dir)?, check, |_| panic!("Duplicate write"))?;
        assert_eq!(cached["verified"], 4);
        let updated = execute(
            dir,
            request(dir)?,
            |s| {
                ensure!(s.member != "B1", "Stale cached factory");
                check(s)
            },
            |_| panic!(),
        );
        assert!(updated.is_err());
        Ok(())
    }

    #[test]
    fn rejects_planned_directories_overlapping_files_locks_and_receipts() -> Result<()> {
        let tmp = tempfile::tempdir()?;
        let dir = tmp.path();
        for folder in [
            dir.join("cache/A1.IPT"),
            dir.join("cache/a1.ipt.mcp-lock"),
            job_path(dir, "member-01")?,
            dir.join("b.ipt"),
        ] {
            let mut rows = queue(dir)?;
            rows[2].snapshot.factory_file = dir.join("C.ipt").to_string_lossy().to_string();
            rows[2].snapshot.cache_dir = Some(folder.to_string_lossy().to_string());
            assert!(plan(dir, &rows).is_err());
        }
        assert!(fs::read_dir(dir)?.next().is_none());
        Ok(())
    }
}
