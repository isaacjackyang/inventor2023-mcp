//! Session-only, atomic refresh of explicitly selected synchronized groups.
//! Never hold Inventor interfaces between polls or save any open document.
use super::*;
use crate::modeling::parameters::{DesignWatcher, WatchOptions, WatchTick, watch_idle};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant, SystemTime};

request!(FrameWatchGroup {
    prefix: String,
    /// From assembly_frame_link_plan for this synchronized prefix.
    record_sha256: String,
});

request!(FrameWatch {
    document_id: String,
    prefix: String,
    /// From assembly_frame_link_plan for this synchronized group.
    record_sha256: String,
    /// Up to seven more synchronized groups in this IAM. A conflict blocks the whole batch.
    #[serde(default)]
    additional_groups: Vec<FrameWatchGroup>,
    /// 2 to 300 seconds. A skipped or dirty poll resets confirmation.
    interval_seconds: u64,
    /// More than two intervals, at most 86400 seconds.
    duration_seconds: u64,
});

impl FrameWatch {
    fn groups(&self) -> impl Iterator<Item = (&str, &str)> {
        std::iter::once((self.prefix.as_str(), self.record_sha256.as_str())).chain(
            self.additional_groups
                .iter()
                .map(|g| (g.prefix.as_str(), g.record_sha256.as_str())),
        )
    }
    fn options(&self) -> WatchOptions {
        WatchOptions {
            interval_seconds: self.interval_seconds,
            duration_seconds: self.duration_seconds,
        }
    }
    pub fn validate(&self) -> Result<()> {
        ensure!(
            self.additional_groups.len() <= 7,
            "Watch at most eight frame groups"
        );
        let mut prefixes = BTreeSet::new();
        for (prefix, digest) in self.groups() {
            check_prefix(prefix)?;
            ensure!(
                prefixes.insert(prefix.to_lowercase()),
                "Duplicate watch prefix {prefix}"
            );
            ensure!(
                digest.len() == 64
                    && digest
                        .bytes()
                        .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase()),
                "Invalid record_sha256 for {prefix}"
            );
        }
        self.options().validate()?;
        ensure!(
            self.duration_seconds > 2 * self.interval_seconds,
            "Watch duration must allow more than two polling intervals"
        );
        Ok(())
    }
}

// Pin both paths as well as the link record. A guide's contents may change,
// but replacing its file with another copy is not a dimension change.
#[derive(PartialEq, Debug)]
struct BindingId {
    record: String,
    part: String,
    guide: Vec<String>,
}
impl BindingId {
    fn read(r: &Review) -> Result<Self> {
        let file = &r.source["source_part"];
        let path = |item: &Value| {
            item["path"]
                .as_str()
                .map(str::to_owned)
                .context("Missing guide file")
        };
        let guide = match &r.source_occurrence {
            None => Vec::new(),
            Some(GuideOwner::Top(_)) => vec![path(file)?],
            Some(GuideOwner::Nested(_)) => file["chain"]
                .as_array()
                .context("Missing guide chain")?
                .iter()
                .map(path)
                .collect::<Result<Vec<_>>>()?,
        };
        Ok(Self {
            record: r.prior.clone().context("Missing link digest")?,
            part: r.ready.part.clone(),
            guide,
        })
    }
}

#[derive(Default)]
struct Confirmation(Option<(u64, String)>);
impl Confirmation {
    fn confirm(&mut self, poll: u64, fingerprint: &str) -> bool {
        if self
            .0
            .take()
            .is_some_and(|(n, prior)| n + 1 == poll && prior == fingerprint)
        {
            return true;
        }
        self.0 = Some((poll, fingerprint.into()));
        false
    }
}

fn pause(x: &Ctx<'_>) -> Result<Option<&'static str>> {
    if !watch_idle(x)? {
        return Ok(Some("assembly_busy"));
    }
    if x.d.flag("Dirty")? || saved_sources(x)?.is_none() {
        return Ok(Some("awaiting_save"));
    }
    Ok(None)
}

struct Watched {
    prefix: String,
    expected: BindingId,
}

// Include even the currently aligned groups in the second poll, trial,
// rollback and live preflight. A change to a sibling invalidates this plan.
fn batch_fingerprint(ordered: &[(bool, String)]) -> Result<String> {
    if let [(_, single)] = ordered {
        return Ok(single.clone());
    }
    hash(&("frame_watch_v1", ordered))
}

enum Snapshot<'a> {
    Conflict(Value),
    Current,
    Changed(Vec<GroupEdit<'a>>, String),
}

fn observe<'a>(x: &Ctx<'_>, id: &str, groups: &'a [Watched]) -> Result<Snapshot<'a>> {
    ensure!(
        x.c.obj("ModelStates")?.int("Count")? == 1,
        "Watch requires one root model state"
    );
    let scene = initial_scene(x)?;
    let signature = scene.signature()?;
    let mut edits = Vec::with_capacity(groups.len());
    let mut fingerprints = Vec::with_capacity(groups.len());
    let mut keys = BTreeSet::new();
    for group in groups {
        let prefix = &group.prefix;
        let r = match existing(x, prefix, None, scene.clone()) {
            Ok(Some(r)) => r,
            Ok(None) => {
                return Ok(Snapshot::Conflict(
                    json!({"state":"unlinked","prefix":prefix}),
                ));
            }
            Err(e) => {
                return Ok(Snapshot::Conflict(
                    json!({"state":"unavailable","prefix":prefix,
                "reason":format!("{e:#}")}),
                ));
            }
        };
        let report = &r.ready.report;
        let change = match report["state"].as_str() {
            Some("current") => Change::Keep,
            Some("out_of_date") => Change::Refresh,
            _ => {
                return Ok(Snapshot::Conflict(
                    json!({"state":report["state"],"prefix":prefix,
                "reason":report["reason"]}),
                ));
            }
        };
        if BindingId::read(&r)? != group.expected {
            return Ok(Snapshot::Conflict(
                json!({"state":"binding_changed","prefix":prefix,
                "record_sha256":r.prior}),
            ));
        }
        ensure!(
            r.current.iter().all(|m| keys.insert(m.key.clone())),
            "A station belongs to more than one watched group"
        );
        fingerprints.push((
            change == Change::Refresh,
            link_fingerprint(id, prefix, &LinkAction::Refresh {}, &r, &signature)?,
        ));
        edits.push(GroupEdit {
            prefix,
            change,
            review: r,
        });
    }
    ensure!(
        scene.version == x.c.text("ModelGeometryVersion")? && !x.d.flag("RequiresUpdate")?,
        "Assembly changed during watch review"
    );
    if edits.iter().any(|e| e.change == Change::Refresh) {
        Ok(Snapshot::Changed(edits, batch_fingerprint(&fingerprints)?))
    } else {
        Ok(Snapshot::Current)
    }
}

fn checked_groups<'a>(
    x: &Ctx<'_>,
    id: &str,
    groups: &'a [Watched],
    fingerprint: &str,
) -> Result<Vec<GroupEdit<'a>>> {
    ensure!(
        !x.d.flag("Dirty")? && x.d.flag("IsModifiable")?,
        "Save the active IAM before refreshing frame groups"
    );
    match observe(x, id, groups)? {
        Snapshot::Changed(edits, current) if current == fingerprint => Ok(edits),
        Snapshot::Conflict(event) => bail!("Watched frame conflict: {event}"),
        _ => bail!("Stale watched frame plan. Inspect every selected group"),
    }
}

// Validate the full set while rollback is still possible. Publish the new
// baselines to the next poll only after the transaction actually committed.
fn next_records(groups: &[Watched], result: &Value) -> Result<Vec<String>> {
    let rows = if groups.len() == 1 {
        std::slice::from_ref(result)
    } else {
        result["groups"]
            .as_array()
            .context("Missing group results")?
            .as_slice()
    };
    ensure!(rows.len() == groups.len(), "Missing watched group result");
    groups
        .iter()
        .zip(rows)
        .map(|(g, row)| {
            ensure!(
                row["prefix"] == g.prefix && row["state"] == "current",
                "Wrong watch result for {}",
                g.prefix
            );
            let digest = row["record_sha256"]
                .as_str()
                .context("Missing updated link digest")?;
            let refreshed = groups.len() == 1 || row["refreshed"] == true;
            ensure!(
                refreshed == (digest != g.expected.record),
                "Unexpected record change for {}",
                g.prefix
            );
            Ok(digest.to_owned())
        })
        .collect()
}

struct Session {
    document_id: String,
    groups: Vec<Watched>,
    pending: Confirmation,
    deadline: Instant,
}
impl Session {
    fn tick(&mut self, stop: &AtomicBool, poll: u64) -> Result<WatchTick> {
        let id = &self.document_id;
        let a = crate::cad::connect()?;
        let d = match target(&a, id, &[ASSEMBLY]) {
            Ok(d) => d,
            Err(e) => {
                return Ok(WatchTick::Conflict(
                    json!({"state":"document_changed","error":format!("{e:#}")}),
                ));
            }
        };
        let c = d.obj("ComponentDefinition")?;
        let x = Ctx {
            a: &a,
            d: &d,
            c: &c,
        };
        if let Some(phase) = pause(&x)? {
            return Ok(WatchTick::Idle(phase));
        }
        // Native edits can intervene between reads even under the server gate.
        let version = c.text("ModelGeometryVersion")?;
        let saved = d.int("FileSaveCounter")?;
        let fingerprint = {
            let snapshot = observe(&x, id, &self.groups);
            if let Some(phase) = pause(&x)? {
                return Ok(WatchTick::Idle(phase));
            }
            if version != c.text("ModelGeometryVersion")? || saved != d.int("FileSaveCounter")? {
                return Ok(WatchTick::Idle("assembly_changed"));
            }
            match snapshot? {
                Snapshot::Conflict(event) => return Ok(WatchTick::Conflict(event)),
                Snapshot::Current => return Ok(WatchTick::Idle("up_to_date")),
                Snapshot::Changed(_, fingerprint) => fingerprint,
            }
        };
        if !self.pending.confirm(poll, &fingerprint) {
            return Ok(WatchTick::Idle("confirming_change"));
        }
        let permitted = || {
            ensure!(
                !stop.load(Ordering::Acquire) && Instant::now() < self.deadline,
                "Watch stopped or expired"
            );
            Ok(())
        };
        permitted()?;
        let trial = isolation::assembly_trial(
            &a,
            id,
            &fingerprint,
            |d, c| checked_groups(&Ctx { a: &a, d, c }, id, &self.groups, &fingerprint),
            |copy, edits| {
                ensure!(!copy.d.same(&d)?, "Link trial requires a private copy");
                permitted()?;
                write_groups(copy, &edits, true)
            },
        )?;
        ensure!(
            trial["trial_mode"] == "isolated_copy",
            "Missing isolated trial"
        );
        verify_trial(&trial)?;
        if trial["result"]["collision_free"] == false {
            return Ok(WatchTick::Conflict(
                json!({"state":"interference","trial":trial}),
            ));
        }
        validate_trial(&LinkAction::Refresh {}, &trial)?;
        permitted()?;
        ensure!(
            target(&a, id, &[ASSEMBLY])?.same(&d)?,
            "Active assembly changed during trial"
        );
        if let Some(phase) = pause(&x)? {
            return Ok(WatchTick::Idle(phase));
        }
        let edits = checked_groups(&x, id, &self.groups, &fingerprint)?;
        if let Some(phase) = pause(&x)? {
            return Ok(WatchTick::Idle(phase));
        }
        permitted()?;
        let mut next = Vec::new();
        let committed = transaction(&a, &d, "MCP refresh linked frame placements", || {
            permitted()?;
            let result = write_groups(&x, &edits, false)?;
            next = next_records(&self.groups, &result)?;
            permitted()?;
            Ok(result)
        })?;
        drop(edits);
        for (group, digest) in self.groups.iter_mut().zip(next) {
            group.expected.record = digest;
        }
        Ok(WatchTick::Written(
            json!({"trial":trial,"update":committed}),
        ))
    }
}

pub fn assembly_frame_watch(
    a: &Obj,
    p: FrameWatch,
    watcher: &DesignWatcher,
    gate: crate::worker::Gate,
) -> Result<Value> {
    p.validate()?;
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    ensure!(
        pause(&x)?.is_none() && c.obj("ModelStates")?.int("Count")? == 1,
        "Finish editing and save the single-state assembly and all references before watching"
    );
    let scene = initial_scene(&x)?;
    let saved = d.int("FileSaveCounter")?;
    let mut groups = Vec::new();
    let mut initial_groups = Vec::new();
    let mut keys = BTreeSet::new();
    for (prefix, digest) in p.groups() {
        let r = existing(&x, prefix, None, scene.clone())?
            .with_context(|| format!("Missing frame link for {prefix}"))?;
        ensure!(
            r.ready.report["state"] == "current",
            "Synchronize the frame link for {prefix} before watching"
        );
        let expected = BindingId::read(&r)?;
        ensure!(
            expected.record == digest,
            "Stale record_sha256 for {prefix}. Inspect the link again"
        );
        ensure!(
            r.current.iter().all(|m| keys.insert(m.key.clone())),
            "A station belongs to more than one watched group"
        );
        groups.push(Watched {
            prefix: prefix.into(),
            expected,
        });
        initial_groups.push(json!({"prefix":prefix,"initial_record_sha256":digest}));
    }
    ensure!(
        pause(&x)?.is_none()
            && target(a, &p.document_id, &[ASSEMBLY])?.same(&d)?
            && scene.version == c.text("ModelGeometryVersion")?
            && saved == d.int("FileSaveCounter")?,
        "Assembly changed during watch setup"
    );
    let id = hash(&(&p.document_id, &initial_groups, SystemTime::now()))?;
    let initial = json!({"watch_id":id,"document_id":p.document_id,"prefix":p.prefix,
        "initial_record_sha256":p.record_sha256,"groups":initial_groups,"interval_seconds":p.interval_seconds,
        "duration_seconds":p.duration_seconds,"running":true,"phase":"waiting","polls":0,"revisions":0});
    let options = p.options();
    let deadline = Instant::now() + Duration::from_secs(p.duration_seconds);
    let mut session = Session {
        document_id: p.document_id,
        groups,
        pending: Confirmation::default(),
        deadline,
    };
    watcher.start_loop(
        id,
        initial,
        options,
        gate,
        "inventor-frame-watch",
        move |stop, poll| session.tick(stop, poll),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn require_two_consecutive_identical_plans_after_a_skip_or_change() {
        let mut pending = Confirmation::default();
        assert!(!pending.confirm(1, "a"));
        assert!(!pending.confirm(3, "a"));
        assert!(!pending.confirm(4, "b"));
        assert!(pending.confirm(5, "b"));
        assert!(!pending.confirm(6, "b"));
    }
    #[test]
    fn exact_record_and_bounded_window() {
        let mut p = FrameWatch {
            document_id: "id".into(),
            prefix: "Rail".into(),
            record_sha256: "ab".repeat(32),
            additional_groups: vec![],
            interval_seconds: 2,
            duration_seconds: 5,
        };
        p.validate().unwrap();
        p.duration_seconds = 4;
        assert!(p.validate().is_err());
        p.interval_seconds = u64::MAX;
        assert!(p.validate().is_err());
        p.interval_seconds = 300;
        p.duration_seconds = 86400;
        p.validate().unwrap();
        p.record_sha256 = "G".repeat(64);
        assert!(p.validate().is_err());
    }

    #[test]
    fn legacy_request_and_bounded_explicit_group_list() -> Result<()> {
        let mut raw = json!({"document_id":"id","prefix":"Rail","record_sha256":"a".repeat(64),
            "interval_seconds":2,"duration_seconds":60});
        let read = |v: &Value| -> Result<FrameWatch> {
            let p: FrameWatch = serde_json::from_value(v.clone())?;
            p.validate()?;
            Ok(p)
        };
        assert_eq!(read(&raw)?.groups().count(), 1);
        let row =
            |i: usize| json!({"prefix":format!("Rail-{i}"), "record_sha256":format!("{i:064x}")});
        raw["additional_groups"] = json!((1..=7).map(row).collect::<Vec<_>>());
        assert_eq!(read(&raw)?.groups().count(), 8);
        raw["additional_groups"]
            .as_array_mut()
            .unwrap()
            .push(row(8));
        assert!(read(&raw).is_err());
        raw["additional_groups"] = json!([row(1), row(2)]);
        for (field, value) in [
            ("prefix", "rail"),
            ("prefix", "RAIL-1"),
            ("prefix", "bad/name"),
            ("record_sha256", "stale"),
            ("unrecognized", "field"),
        ] {
            let mut bad = raw.clone();
            bad["additional_groups"][1][field] = json!(value);
            assert!(read(&bad).is_err());
        }
        Ok(())
    }

    #[test]
    fn confirmation_covers_changed_and_current_siblings_in_order() -> Result<()> {
        let a = (true, "a".to_owned());
        let b = (false, "b".to_owned());
        assert_eq!(batch_fingerprint(std::slice::from_ref(&a))?, "a");
        let original = batch_fingerprint(&[a.clone(), b.clone()])?;
        let mut pending = Confirmation::default();
        assert!(!pending.confirm(1, &original));
        for (i, other) in [
            [b, a.clone()],
            [a.clone(), (true, "b".into())],
            [a, (false, "c".into())],
        ]
        .into_iter()
        .enumerate()
        {
            let hash = batch_fingerprint(&other)?;
            assert_ne!(hash, original);
            assert!(!pending.confirm(i as u64 + 2, &hash));
        }
        assert!(!pending.confirm(5, &original));
        assert!(pending.confirm(6, &original));
        Ok(())
    }

    #[test]
    fn committed_records_are_complete_ordered_and_selective() -> Result<()> {
        let watched = |name: &str, digest: &str| Watched {
            prefix: name.into(),
            expected: BindingId {
                record: digest.into(),
                part: "p".into(),
                guide: vec![],
            },
        };
        let groups = [watched("A", "aa"), watched("B", "bb")];
        let a = json!({"prefix":"A","state":"current","record_sha256":"aa","refreshed":false});
        let b = json!({"prefix":"B","state":"current","record_sha256":"bc","refreshed":true});
        let result = json!({"groups":[a,b]});
        assert_eq!(next_records(&groups, &result)?, ["aa", "bc"]);
        assert_eq!(next_records(&groups[1..], &b)?, ["bc"]);
        for bad in [
            json!({"groups":[a]}),
            json!({"groups":[b,a]}),
            json!({"groups":[a,a]}),
        ] {
            assert!(next_records(&groups, &bad).is_err());
        }
        for (i, key, value) in [
            (0, "record_sha256", json!("changed")),
            (1, "record_sha256", json!("bb")),
            (1, "record_sha256", Value::Null),
            (1, "state", json!("unlinked")),
            (1, "refreshed", json!(false)),
        ] {
            let mut bad = result.clone();
            bad["groups"][i][key] = value;
            assert!(next_records(&groups, &bad).is_err());
        }
        Ok(())
    }
}
