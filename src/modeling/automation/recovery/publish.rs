//! Publish only bytes that were staged and verified. Each replacement tests
//! the actual old bytes under a write lock. On failure undo only our writes.
use super::*;

pub(super) struct Review {
    dir: PathBuf,
    manifest: Manifest,
    current: Vec<Hashes>,
    opened: Vec<bool>,
    pub(super) report: Value,
}

fn inspect(a: &Obj, p: &Pair) -> Result<(Hashes, bool, Value)> {
    let hashes = p.target.hashes()?;
    let visible = visible(a, &p.target)?;
    if let Some(d) = visible {
        let current = group_identity(&d)?;
        ensure!(
            current["internal_name"] == p.before.identity["internal_name"]
                && current["document_id"] == p.before.identity["document_id"],
            "A different model or model state is open at the target path"
        );
        Ok((hashes, true, current))
    } else {
        // Do not adopt a hidden document as our own or close it.
        let docs = a.obj("Documents")?;
        for i in 1..=docs.int("Count")? {
            ensure!(
                !docs
                    .item(i)?
                    .text("FullFileName")?
                    .eq_ignore_ascii_case(&p.target.path),
                "Hidden or referenced document is in use"
            );
        }
        Ok((hashes, false, Value::Null))
    }
}

pub(super) fn review(a: &Obj, req: &RecoveryReview) -> Result<Review> {
    limit(req.targets.len())?;
    ensure!(
        valid_digest(&req.manifest_sha256),
        "Supply the original manifest_sha256"
    );
    let dir = job(&req.run_id, false)?;
    let data = files::read(&files::child(&dir, "manifest.json")?, MAX_MANIFEST)?;
    ensure!(
        files::digest(&data) == req.manifest_sha256,
        "Recovery manifest digest mismatch"
    );
    let m: Manifest = serde_json::from_slice(&data)?;
    m.validate(req, &dir)?;
    idle(a)?;
    let mut current = Vec::new();
    let mut opened = Vec::new();
    let mut docs = vec![];
    let mut can_apply = true;
    let mut changed = false;
    for p in &m.pairs {
        let (hashes, live, identity) = inspect(a, p)?;
        let desired = p.desired(req.action)?;
        let state = p.state(&hashes);
        let blocked =
            state == "conflict" || (p.after.is_none() && !live && hashes != p.before.hashes);
        can_apply &= !blocked;
        changed |= desired.hashes != hashes;
        docs.push(
            json!({"state":state,"files":hashes,"target_files":desired.hashes,"open":live,
            "identity":identity,"desired":desired.identity,"blocked":blocked,
            "workbook":desired.output.as_ref().map(|o|&o.report["workbook"])}),
        );
        current.push(hashes);
        opened.push(live);
    }
    if changed && m.pairs[0].after.is_none() {
        for row in &mut docs {
            if row["open"] != true {
                row["blocked"] = json!(true);
                can_apply = false;
            }
        }
    }
    let sha = fingerprint(&("recovery-v1", req, &docs))?;
    let report = json!({"run_id":req.run_id,"manifest_sha256":req.manifest_sha256,"targets":req.targets,
        "documents":docs,"can_apply":can_apply,"changed":changed,"fingerprint":sha,"action":req.action,
        "kind":if m.pairs[0].after.is_some(){"group_sync"}else{"snapshot"}});
    Ok(Review {
        dir,
        manifest: m,
        current,
        opened,
        report,
    })
}

// A full snapshot can deliberately displace a newer, independently edited
// version. Save that exact version as a second, recoverable set first.
fn undo_snapshot(a: &Obj, r: &Review) -> Result<Option<(PathBuf, Value)>> {
    if r.manifest.pairs[0].after.is_some() || r.report["changed"] != true {
        return Ok(None);
    }
    let mut documents = vec![];
    for (i, p) in r.manifest.pairs.iter().enumerate() {
        ensure!(
            r.opened[i],
            "Open every snapshot part before displacing newer files"
        );
        documents.push(SnapshotItem {
            document_id: p.before.identity["document_id"]
                .as_str()
                .context("Missing document identity")?
                .to_owned(),
            workbook_path: p.target.workbook_path.clone(),
        });
    }
    let stamp = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)?
        .as_nanos();
    let run_id = format!("undo-{stamp}");
    let report = stage::snapshot(
        a,
        ModelSnapshot {
            run_id: run_id.clone(),
            documents,
        },
    )?;
    ensure!(
        report["targets"] == json!(r.manifest.targets())
            && r.current
                .iter()
                .enumerate()
                .all(|(i, prior)| report["documents"][i]["files"] == json!(prior)),
        "Snapshot destinations changed"
    );
    Ok(Some((job(&run_id, false)?, report)))
}

fn verify(a: &Obj, p: &Pair, desired: &Image, leave_open: bool) -> Result<Value> {
    ensure!(
        files::hash(Path::new(&p.target.path))? == desired.hashes.ipt,
        "Unexpected part bytes before opening"
    );
    let d = match visible(a, &p.target)? {
        Some(d) => {
            ensure!(leave_open, "Part was opened independently");
            d
        }
        None => open_exact(a, Path::new(&p.target.path))?,
    };
    let check = (|| -> Result<Value> {
        clean(&d)?;
        ensure!(
            p.target.hashes()? == desired.hashes,
            "File changed during publication"
        );
        ensure!(
            group_identity(&d)? == desired.identity,
            "Unexpected model, material or appearance after reopening"
        );
        if let Some(output) = &desired.output {
            output.verify(&d, p.target.book()?.as_deref())?;
        }
        Ok(
            json!({"state":p.state(&desired.hashes),"files":desired.hashes,"identity":desired.identity,
            "verified":true,"workbook":desired.output.as_ref().map(|o|&o.report["workbook"])}),
        )
    })();
    if !leave_open && !d.flag("Dirty")? {
        d.call("Close", vec![true.into()])?;
    }
    check
}

#[derive(Default)]
struct Progress {
    closed: bool,
    model: bool,
    book: bool,
}

fn write_pair(
    a: &Obj,
    r: &Review,
    action: RecoveryAction,
    i: usize,
    progress: &mut Progress,
) -> Result<Value> {
    idle(a)?;
    let p = &r.manifest.pairs[i];
    let from = &r.current[i];
    let desired = p.desired(action)?;
    let to = &desired.hashes;
    let after = action == RecoveryAction::Resume;
    let (actual, is_open, _) = inspect(a, p)?;
    ensure!(
        is_open == r.opened[i] && actual == *from,
        "File state changed before pair {}",
        i + 1
    );
    if from.ipt != to.ipt {
        if is_open {
            let d = visible(a, &p.target)?.context("Target closed")?;
            ensure!(
                id(&d)? == p.before.identity["document_id"],
                "Target identity changed before replacement"
            );
            d.call("Close", vec![true.into()])?;
            progress.closed = true;
        }
        files::restore(
            Path::new(&p.target.path),
            &from.ipt,
            &stored(&r.dir, i, after, false)?,
            &to.ipt,
        )?;
        progress.model = true;
    }
    if from.xlsx != to.xlsx {
        let path = p
            .target
            .workbook_path
            .as_deref()
            .context("Missing workbook path")?;
        files::restore(
            Path::new(path),
            from.xlsx.as_deref().context("Missing source workbook")?,
            &stored(&r.dir, i, after, true)?,
            to.xlsx.as_deref().context("Missing workbook image")?,
        )?;
        progress.book = true;
    }
    verify(a, p, desired, is_open)
}

fn rollback_pair(
    a: &Obj,
    r: &Review,
    undo_dir: Option<&Path>,
    action: RecoveryAction,
    i: usize,
    progress: &Progress,
) -> Result<()> {
    let p = &r.manifest.pairs[i];
    let from = &r.current[i];
    let to = &p.desired(action)?.hashes;
    let dir = undo_dir.unwrap_or(&r.dir);
    // A crash may have left a mixed pair. Locate each prior file independently.
    let mut failures = vec![];
    let mut attempt = |work: &dyn Fn() -> Result<()>| {
        if let Err(e) = work() {
            failures.push(format!("{e:#}"));
        }
    };
    attempt(&|| {
        if progress.book {
            let prev = from.xlsx.as_deref().context("No original workbook")?;
            let path = p
                .target
                .workbook_path
                .as_deref()
                .context("No workbook path")?;
            let old_after = undo_dir.is_none() && from.xlsx != p.before.hashes.xlsx;
            files::restore(
                Path::new(path),
                to.xlsx.as_deref().context("No new workbook")?,
                &stored(dir, i, old_after, true)?,
                prev,
            )?;
        }
        Ok(())
    });
    attempt(&|| {
        if progress.model {
            if let Some(d) = visible(a, &p.target)? {
                ensure!(
                    id(&d)? == p.before.identity["document_id"],
                    "Unexpected open model during rollback"
                );
                d.call("Close", vec![true.into()])?;
            }
            let old_after = undo_dir.is_none() && from.ipt != p.before.hashes.ipt;
            files::restore(
                Path::new(&p.target.path),
                &to.ipt,
                &stored(dir, i, old_after, false)?,
                &from.ipt,
            )?;
        }
        Ok(())
    });
    attempt(&|| {
        if progress.closed && visible(a, &p.target)?.is_none() {
            ensure!(
                files::hash(Path::new(&p.target.path))? == from.ipt,
                "Not reopening an unverified part"
            );
            let d = open_exact(a, Path::new(&p.target.path))?;
            clean(&d)?;
        }
        let (actual, opened, _) = inspect(a, p)?;
        ensure!(
            &actual == from && opened == r.opened[i],
            "Could not verify prior state"
        );
        Ok(())
    });
    ensure!(failures.is_empty(), "{}", failures.join(", "));
    Ok(())
}

fn publish(a: &Obj, req: &RecoveryReview, r: Review, checkpoint: Option<usize>) -> Result<Value> {
    ensure!(
        r.report["can_apply"] == true,
        "Foreign file changes or closed snapshot targets. Review before continuing"
    );
    let undo = undo_snapshot(a, &r)?;
    let mut progress = Vec::new();
    let mut docs = Vec::new();
    let count = checkpoint.unwrap_or(r.manifest.pairs.len());
    let result = (|| -> Result<()> {
        for i in 0..count {
            let mut step = Progress::default();
            let out = write_pair(a, &r, req.action, i, &mut step);
            progress.push(step);
            docs.push(out.with_context(|| format!("Publishing pair {}", i + 1))?);
        }
        // Recheck all participants including those deliberately left untouched.
        for (i, p) in r.manifest.pairs.iter().enumerate() {
            let (state, open, identity) = inspect(a, p)?;
            let expected = if i < count {
                &p.desired(req.action)?.hashes
            } else {
                &r.current[i]
            };
            ensure!(
                state == *expected && open == r.opened[i],
                "Concurrent change to pair {}",
                i + 1
            );
            if i >= count {
                docs.push(json!({"state":p.state(&state),"files":state,"identity":identity,"verified":true}));
            }
        }
        Ok(())
    })();
    if let Err(error) = result {
        let mut failures = Vec::new();
        for (i, step) in progress.iter().enumerate().rev() {
            if let Err(e) = rollback_pair(
                a,
                &r,
                undo.as_ref().map(|(dir, _)| dir.as_path()),
                req.action,
                i,
                step,
            ) {
                failures.push(format!("pair {}: {e:#}", i + 1));
            }
        }
        let outcome = if failures.is_empty() {
            "prior files restored and verified".into()
        } else {
            format!("manual review required: {}", failures.join(", "))
        };
        bail!(
            "Publication interrupted, {outcome}. Recovery set {}. Undo set {}. {error:#}",
            req.run_id,
            undo.as_ref()
                .map(|(_, v)| v["run_id"].as_str().unwrap_or_default())
                .unwrap_or("none")
        );
    }
    let phase = if checkpoint.is_some() {
        "paused"
    } else if req.action == RecoveryAction::Resume {
        "completed"
    } else {
        "restored"
    };
    Ok(
        json!({"phase":phase,"run_id":req.run_id,"targets":req.targets,"manifest_sha256":req.manifest_sha256,
        "directory":r.dir,"documents":docs,"changed":progress.iter().any(|step| step.model || step.book),"undo":undo.map(|(_,v)|v)}),
    )
}

pub(super) fn start(a: &Obj, req: &RecoveryReview, checkpoint: Option<usize>) -> Result<Value> {
    let r = review(a, req)?;
    ensure!(
        r.manifest
            .pairs
            .iter()
            .zip(&r.current)
            .all(|(p, h)| p.before.hashes == *h)
            && r.opened.iter().all(|b| *b),
        "Source files changed before publication"
    );
    publish(a, req, r, checkpoint)
}
pub(super) fn apply(
    a: &Obj,
    req: &RecoveryReview,
    sha: &str,
    checkpoint: Option<usize>,
) -> Result<Value> {
    let r = review(a, req)?;
    ensure!(r.report["fingerprint"] == sha, "Stale recovery plan");
    publish(a, req, r, checkpoint)
}
