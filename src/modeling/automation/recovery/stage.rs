//! Model edits and table reconciliation happen entirely in private copies.
use super::*;

struct Entry {
    target: RecoveryTarget,
    before: Image,
    plan: GroupPartPlan,
}
pub(super) struct Review {
    entries: Vec<Entry>,
    pub(super) report: Value,
}

fn source(
    a: &Obj,
    document: &str,
    book: Option<&str>,
    seen: &mut HashSet<String>,
) -> Result<(Obj, RecoveryTarget, Hashes)> {
    let d = find(a, document)?;
    clean(&d)?;
    let t = RecoveryTarget::new(&d.text("FullFileName")?, book)?;
    t.unique(seen)?;
    let hashes = t.hashes()?;
    Ok((d, t, hashes))
}
pub(super) fn review(a: &Obj, docs: &[GroupDocument]) -> Result<Review> {
    limit(docs.len())?;
    idle(a)?;
    let mut seen = HashSet::new();
    let mut entries = Vec::new();
    let mut reports = Vec::new();
    let mut targets = Vec::new();
    for req in docs {
        let (d, t, hashes) = source(
            a,
            &req.document_id,
            req.workbook.as_ref().map(|w| w.path.as_str()),
            &mut seen,
        )?;
        let book = t.book()?;
        ensure!(
            book.as_deref().map(files::digest) == hashes.xlsx,
            "Workbook changed during review"
        );
        let plan = GroupPartPlan::prepare(a, &d, req, book.as_deref())?;
        let mut row = plan.report.clone();
        row["files"] = json!(hashes);
        row["path"] = json!(t.path);
        reports.push(row);
        targets.push(t.clone());
        let before = Image {
            hashes,
            identity: group_identity(&d)?,
            output: Some(plan.before()?),
        };
        entries.push(Entry {
            target: t,
            before,
            plan,
        });
    }
    let changed = entries
        .iter()
        .any(|e| e.plan.model_changed || e.plan.workbook_changed);
    let ready = entries.iter().all(|e| e.plan.ready);
    let sha = fingerprint(&("design-group-v1", docs, &reports, &targets))?;
    Ok(Review {
        entries,
        report: json!({"documents":reports,"targets":targets,"ready":ready,"changed":changed,"can_apply":ready && changed,"fingerprint":sha}),
    })
}

pub(super) fn snapshot(a: &Obj, p: ModelSnapshot) -> Result<Value> {
    limit(p.documents.len())?;
    idle(a)?;
    let mut seen = HashSet::new();
    let mut pairs = vec![];
    for r in &p.documents {
        let (d, target, hashes) = source(a, &r.document_id, r.workbook_path.as_deref(), &mut seen)?;
        let before = Image {
            hashes,
            identity: group_identity(&d)?,
            output: None,
        };
        pairs.push(Pair {
            target,
            before,
            after: None,
        });
    }
    let dir = job(&p.run_id, true)?;
    let m = Manifest {
        format: FORMAT.into(),
        run_id: p.run_id,
        pairs,
    };
    for (i, pair) in m.pairs.iter().enumerate() {
        pair.target.capture(&dir, i, &pair.before.hashes)?;
    }
    for pair in &m.pairs {
        let d = visible(a, &pair.target)?.context("Source part closed during capture")?;
        ensure!(
            group_identity(&d)? == pair.before.identity
                && pair.target.hashes()? == pair.before.hashes,
            "Source changed during capture"
        );
    }
    let sha = m.seal(&dir)?;
    Ok(
        json!({"phase":"snapshot","run_id":m.run_id,"directory":dir,"manifest_sha256":sha,"targets":m.targets(),
        "documents":m.pairs.iter().map(|p|json!({"identity":p.before.identity,"files":p.before.hashes})).collect::<Vec<_>>() }),
    )
}

// Only close a part we opened at the fresh staging path ourselves.
fn with_copy<T>(a: &Obj, path: &Path, work: impl FnOnce(&Obj) -> Result<T>) -> Result<T> {
    let copy = open_exact(a, path)?;
    let result = work(&copy);
    ensure!(
        files::file(Path::new(&copy.text("FullFileName")?), "ipt")? == path,
        "Private copy moved during staging"
    );
    let closed = copy.call("Close", vec![true.into()]);
    let result = result?;
    closed.context("Close the private staging part before retrying")?;
    Ok(result)
}

impl Entry {
    fn stage(self, a: &Obj, dir: &Path, i: usize) -> Result<Pair> {
        let Self {
            target,
            before,
            plan,
        } = self;
        let part = stored(dir, i, true, false)?;
        files::copy(&stored(dir, i, false, false)?, &part, &before.hashes.ipt)?;
        let mut output = with_copy(a, &part, |copy| {
            clean(copy)?;
            ensure!(id(copy)? == id(&active(a)?)?, "Private part is not active");
            let mut out = None;
            if plan.model_changed {
                transaction(a, copy, "MCP stage material and workbook", || {
                    out = Some(plan.apply_to_copy(a, copy)?);
                    Ok(Value::Null)
                })?;
                ensure!(
                    copy.flag("Dirty")? && !copy.flag("RequiresUpdate")?,
                    "Staging edit did not rebuild"
                );
                copy.call("Save2", vec![false.into()])?;
            } else {
                out = Some(plan.apply_to_copy(a, copy)?);
            }
            clean(copy)?;
            out.context("Missing staged part")
        })?;
        let ipt = files::hash(&part)?;
        ensure!(
            (ipt != before.hashes.ipt) == plan.model_changed,
            "Unexpected model file change"
        );
        let xlsx = if let Some(original) = &before.hashes.xlsx {
            let dest = stored(dir, i, true, true)?;
            Some(if let Some(data) = output.workbook.take() {
                ensure!(data.len() <= TABLE_LIMIT, "Updated workbook too large");
                files::create(&dest, &data)?
            } else {
                files::copy(&stored(dir, i, false, true)?, &dest, original)?
            })
        } else {
            None
        };
        let bytes = if xlsx.is_some() {
            Some(files::read(&stored(dir, i, true, true)?, TABLE_LIMIT)?)
        } else {
            None
        };
        let mut identity = with_copy(a, &part, |d| {
            clean(d)?;
            output.verify_copy(d, bytes.as_deref())?;
            group_identity(d)
        })?;
        identity["document_id"] = before.identity["document_id"].clone();
        let after = Image {
            hashes: Hashes { ipt, xlsx },
            identity,
            output: Some(output),
        };
        ensure!(
            files::hash(&part)? == after.hashes.ipt,
            "Private file changed on reopen"
        );
        Ok(Pair {
            target,
            before,
            after: Some(after),
        })
    }
}

pub(super) fn sync(a: &Obj, p: GroupSync) -> Result<Value> {
    if let Some(n) = p.checkpoint_after {
        ensure!(
            n > 0 && n < p.documents.len(),
            "Pause between two document pairs"
        );
    }
    let reviewed = review(a, &p.documents)?;
    ensure!(
        reviewed.report["fingerprint"] == p.fingerprint,
        "Stale design group plan"
    );
    ensure!(
        reviewed.report["can_apply"] == true,
        "Resolve conflicts first or review unchanged parts"
    );
    let dir = job(&p.run_id, true)?;
    for (i, e) in reviewed.entries.iter().enumerate() {
        e.target.capture(&dir, i, &e.before.hashes)?;
    }
    let mut pairs = vec![];
    for (i, e) in reviewed.entries.into_iter().enumerate() {
        pairs.push(
            e.stage(a, &dir, i)
                .with_context(|| format!("Staging part {} failed before publication", i + 1))?,
        );
    }
    for pair in &pairs {
        let doc = visible(a, &pair.target)?.context("Source part closed while staging")?;
        ensure!(
            pair.target.hashes()? == pair.before.hashes,
            "Original files changed while staging"
        );
        pair.before
            .output
            .as_ref()
            .context("Missing original")?
            .verify(&doc, pair.target.book()?.as_deref())?;
    }
    let m = Manifest {
        format: FORMAT.into(),
        run_id: p.run_id,
        pairs,
    };
    let sha = m.seal(&dir)?;
    let req = RecoveryReview {
        manifest_sha256: sha,
        run_id: m.run_id.clone(),
        targets: m.targets(),
        action: RecoveryAction::Resume,
    };
    publish::start(a, &req, p.checkpoint_after).with_context(|| {
        format!(
            "Recovery set {} is sealed in {}. Review it before retrying",
            m.run_id,
            dir.display()
        )
    })
}
