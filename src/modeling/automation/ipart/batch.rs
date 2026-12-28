//! Ordered iPart writes. Each file has its own receipt, even if the batch stops.
use super::*;
use std::time::{Duration, Instant};

request!(IPartBatch {
    /// One to sixteen single-member reviews for one saved factory revision.
    reviews: Vec<IPartReview>
});
request!(CreateIPartBatch {
    document_id:String,
    reviews: Vec<IPartReview>,
    /// From the latest batch plan. Replan after any partial execution.
    fingerprint:String
});

fn regular(path: &Path, limit: u64) -> Result<()> {
    let m = fs::symlink_metadata(path)?;
    ensure!(
        m.is_file() && m.file_attributes() & 0x400 == 0 && m.len() > 0 && m.len() <= limit,
        "Invalid file or receipt {}",
        path.display()
    );
    Ok(())
}

// A failed or incomplete job cannot be retried by pretending its output is new.
pub(super) fn state(
    job: &Path,
    path: &Path,
    token: &str,
    check_output: impl FnOnce(&Value) -> Result<()>,
) -> Result<Option<String>> {
    safe_parent(job)?;
    if absent(job)? {
        ensure!(
            absent(path)?,
            "File already exists without matching receipt"
        );
        ensure!(
            absent(&path.with_extension("ipt.mcp-lock"))?,
            "Destination is reserved"
        );
        return Ok(None);
    }
    let key = job.join("fingerprint");
    safe_parent(&key)?;
    regular(&key, 256)?;
    ensure!(
        fs::read_to_string(key)? == token,
        "Request ID already used by another review"
    );
    let done = job.join("completed.json");
    regular(&done, 4 * 1024 * 1024)
        .context("No confirmed completion. Inspect the job before retrying")?;
    let record: Value = serde_json::from_slice(&fs::read(done)?)?;
    let output = &record["output"];
    ensure!(
        output["path"] == json!(path) && output["linked"] == true && output["health"] == 11778,
        "Unexpected member receipt"
    );
    check_output(output)?;
    regular(path, u64::MAX)?;
    let sha = inputs::digest(path.to_str().context("Member path")?)?;
    ensure!(output["sha256"] == sha, "Member changed since creation");
    Ok(Some(sha))
}

fn plan(root: &Path, reviews: &[IPartReview]) -> Result<Value> {
    ensure!(
        (1..=16).contains(&reviews.len()),
        "Use 1 to 16 iPart members"
    );
    let source = &reviews[0].snapshot;
    let mut ids = HashSet::new();
    let mut paths = HashSet::new();
    let mut rows = BTreeMap::new();
    let mut members = vec![];
    let (mut ready, mut verified, mut blocked) = (0, 0, 0);
    for (i, r) in reviews.iter().enumerate() {
        let s = &r.snapshot;
        ensure!(
            s.factory_file == source.factory_file
                && s.sha256 == source.sha256
                && s.custom_factory == source.custom_factory
                && s.cache_dir == source.cache_dir,
            "Item {} belongs to another factory, cache or file revision",
            i + 1
        );
        if let Some(previous) = rows.insert(s.index, s) {
            ensure!(previous == s, "Conflicting snapshots of row {}", s.index);
        }
        let job = job_path(root, &r.request_id)?;
        ensure!(
            ids.insert(&r.request_id),
            "Repeated request ID at item {}",
            i + 1
        );
        let values = r.values()?;
        let path = r.output(root)?;
        let key = path.to_string_lossy().to_uppercase();
        ensure!(
            paths.insert(key),
            "Duplicate member output at item {}",
            i + 1
        );
        let token = fingerprint(r, &path)?;
        let mut m = json!({"item":i+1,"row":s.index,"member":s.member,"path":path,
            "request_id":r.request_id,"fingerprint":token,"ordered_custom_values":values,"native_defaults":values.is_empty()});
        match state(&job, &path, &token, |_| Ok(())) {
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
    let key = hash(&serde_json::to_vec(&("ipart-batch-v1", &members))?);
    Ok(
        json!({"factory_file":source.factory_file,"sha256":source.sha256,
        "fingerprint":key,"members":members,"ready":ready,"verified":verified,
        "blocked":blocked,"can_execute":blocked==0,
        "scope":"File and receipt checks only. Execution verifies all native rows before writing. Completed members persist after failure. Replan to inspect or resume."}),
    )
}
pub fn ipart_batch_plan(reviews: &[IPartReview]) -> Result<Value> {
    plan(&root()?, reviews)
}
fn execute(
    root: &Path,
    p: CreateIPartBatch,
    mut check: impl FnMut(&FactorySnapshot) -> Result<()>,
    mut write: impl FnMut(IPartCreate) -> Result<Value>,
) -> Result<Value> {
    let start = Instant::now();
    let plan = plan(root, &p.reviews)?;
    ensure!(
        plan["fingerprint"] == p.fingerprint,
        "Batch or output state changed. Run ipart_batch_plan again"
    );
    ensure!(
        plan["can_execute"] == true,
        "Blocked iPart batch. Inspect ipart_batch_plan"
    );
    let mut checked = HashSet::new();
    for (i, r) in p.reviews.iter().enumerate() {
        if checked.insert(r.snapshot.index) {
            check(&r.snapshot)
                .with_context(|| format!("Batch preflight item {}. No members generated", i + 1))?;
        }
    }
    let mut results = vec![];
    let mut created = 0;
    for (i, r) in p.reviews.into_iter().enumerate() {
        let m = &plan["members"][i];
        if m["state"] == "verified" {
            results
                .push(json!({"item":i+1,"state":"verified","path":m["path"],"sha256":m["sha256"]}));
            continue;
        }
        // Avoid starting another native write near the 50 s STA timeout.
        if start.elapsed() >= Duration::from_secs(40) {
            return Ok(json!({"complete":false,"created":created,"members":results,
                "next_item":i+1,"reason":"Time budget reached. Replan the batch before resuming."}));
        }
        let req = IPartCreate {
            document_id: p.document_id.clone(),
            review: r,
            fingerprint: m["fingerprint"]
                .as_str()
                .context("Missing member fingerprint")?
                .to_owned(),
        };
        let result=write(req).with_context(||format!("Batch stopped at item {} ({}). {created} new members confirmed. Inspect this output and run ipart_batch_plan again. No files rolled back",i+1,m["path"]))?;
        let cached = result["cached"] == true;
        if !cached {
            created += 1;
        }
        results.push(
            json!({"item":i+1,"state":if cached{"verified"}else{"created"},
            "path":result["output"]["path"],"sha256":result["output"]["sha256"]}),
        );
    }
    Ok(
        json!({"complete":true,"created":created,"verified":results.len()-created,"members":results}),
    )
}
pub fn ipart_batch_create(a: &Obj, p: CreateIPartBatch) -> Result<Value> {
    let id = p.document_id.clone();
    execute(
        &root()?,
        p,
        |s| checked_factory(a, &id, s).map(|_| ()),
        |item| ipart_create(a, item),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    fn rows(dir: &Path) -> Vec<IPartReview> {
        (1..=3).map(|i|serde_json::from_value(json!({
              "snapshot":{"factory_file":dir.join("factory.ipt"),"sha256":"a".repeat(64),"index":i,"member":format!("Size{i}"),
              "part_name":format!("member{i}"),"cache_dir":dir,"custom_factory":false,"cells":[{"heading":"Size","value":format!("{i} mm"),"custom":false,"valid":true}]},
              "request_id":format!("ipart-id-{i}")
            })).unwrap()).collect()
    }
    fn request(dir: &Path, plan: &Value) -> CreateIPartBatch {
        CreateIPartBatch {
            reviews: rows(dir),
            document_id: "test".to_owned(),
            fingerprint: plan["fingerprint"].as_str().unwrap().to_owned(),
        }
    }
    fn write(dir: &Path, req: IPartCreate) -> Result<Value> {
        let path = req.review.output(dir)?;
        receipt(dir, &req.review.request_id, &req.fingerprint, |_| {
            save_new(&path, b"member")?;
            Ok(
                json!({"linked":true,"path":path,"health":11778,"sha256":inputs::digest(path.to_str().unwrap())?}),
            )
        })
    }
    #[test]
    fn batch_preflight_resume_and_tamper() -> Result<()> {
        let tmp = tempfile::tempdir()?;
        let dir = tmp.path();
        let preview = || plan(dir, &rows(dir));
        let before = preview()?;
        assert_eq!(before["ready"], 3);
        assert!(
            execute(
                dir,
                request(dir, &before),
                |s| {
                    ensure!(s.index != 3, "Stale");
                    Ok(())
                },
                |_| panic!("Premature write")
            )
            .is_err()
        );
        assert!(fs::read_dir(dir)?.next().is_none());
        let err = execute(
            dir,
            request(dir, &before),
            |_| Ok(()),
            |item| {
                ensure!(item.review.snapshot.index == 1, "Stop before second write");
                write(dir, item)
            },
        )
        .unwrap_err();
        assert!(err.to_string().contains("item 2"));
        let after = preview()?;
        assert_eq!(after["ready"], 2);
        assert_eq!(after["verified"], 1);
        assert!(!dir.join("member3.ipt").exists());
        assert!(execute(dir, request(dir, &before), |_| panic!(), |_| panic!()).is_err());
        let done = execute(
            dir,
            request(dir, &after),
            |_| Ok(()),
            |item| write(dir, item),
        )?;
        assert_eq!(done["created"], 2);
        assert_eq!(done["verified"], 1);
        let repeat = execute(dir, request(dir, &preview()?), |_| Ok(()), |_| panic!())?;
        assert_eq!(repeat["created"], 0);
        fs::write(dir.join("member2.ipt"), b"edited")?;
        let bad = preview()?;
        assert_eq!(bad["blocked"], 1);
        assert_eq!(bad["can_execute"], false);
        assert!(execute(dir, request(dir, &bad), |_| panic!(), |_| panic!()).is_err());
        Ok(())
    }
    #[test]
    fn failed_member_blocks_retry() -> Result<()> {
        let tmp = tempfile::tempdir()?;
        let dir = tmp.path();
        let before = plan(dir, &rows(dir))?;
        let stopped = execute(
            dir,
            request(dir, &before),
            |_| Ok(()),
            |item| {
                if item.review.snapshot.index == 1 {
                    return write(dir, item);
                }
                receipt(dir, &item.review.request_id, &item.fingerprint, |_| {
                    bail!("Native error")
                })
            },
        );
        assert!(stopped.is_err());
        let after = plan(dir, &rows(dir))?;
        assert_eq!(after["verified"], 1);
        assert_eq!(after["blocked"], 1);
        assert_eq!(after["ready"], 1);
        assert_eq!(after["can_execute"], false);
        Ok(())
    }
}
