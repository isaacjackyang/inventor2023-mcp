//! Selected, identity-pinned links. No event handlers or COM objects survive a poll.
use super::*;
use crate::modeling::parameters::{Assignment, DesignWatcher, WatchOptions, WatchTick, set_batch};
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant, SystemTime};

request!(#[derive(Serialize)] LinkSelection{
    sketch:String,spatial:bool,index:i32,
    /// Stored output reference hash, from inventor_spline_links.
    target_key:String,
    /// Default 0. Applies separately to each free end, in mm.
    max_endpoint_move_mm:Option<f64>
});
request!(#[derive(Serialize)] LinkSync{
    document_id:String,geometry_version:String,targets:Vec<LinkSelection>,
    /// Optional assignments made in the same transaction before refresh.
    changes:Option<Vec<Assignment>>
});
request!(LinkSyncApply {
    review: LinkSync,
    fingerprint: String
});
request!(LinkWatch{document_id:String,geometry_version:String,targets:Vec<LinkSelection>,watch:WatchOptions});

pub fn spline_links(a: &Obj, p: Target) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let version = c.text("ModelGeometryVersion")?;
    let objects = d
        .obj("AttributeManager")?
        .make("FindObjects", vec![STORE.into()])?;
    let count = objects.int("Count")?;
    ensure!((0..=4096).contains(&count), "Too many linked objects");
    let mut rows = vec![];
    for i in 1..=count {
        let one = || -> Result<Value> {
            let f = objects.item(i)?;
            let spatial = match f.int("Type")? {
                83963904 => false,
                83964416 => true,
                _ => bail!("Unexpected object with spline link metadata"),
            };
            let s = f.obj("Parent")?;
            let sketch = s.text("Name")?;
            let target_key = key(&f)?;
            let index = lookup(&fixed_set(&s, spatial)?, &target_key)?;
            let selection = LinkSelection {
                sketch: sketch.clone(),
                spatial,
                index,
                target_key,
                max_endpoint_move_mm: None,
            };
            let state = spline_link_status(
                a,
                ReadNurbs {
                    document_id: p.document_id.clone(),
                    sketch,
                    spatial,
                    index,
                },
            )?;
            ensure!(
                state["record"]["target_key"] == selection.target_key,
                "Target changed during lookup"
            );
            let input = &state["input"];
            Ok(
                json!({"selection":selection,"record":state["record"],"output_intact":state["output_intact"],
                "resolved":input["resolved"],"reason":input["reason"],"source_changed":input["source_changed"],
                "topology_changed":input["topology_changed"],"needs_replacement":input["needs_replacement"]}),
            )
        };
        rows.push(one().unwrap_or_else(|e| json!({"object_index":i,"error":format!("{e:#}")})));
    }
    ensure!(
        id(&active(a)?)? == p.document_id && version == c.text("ModelGeometryVersion")?,
        "Part changed while listing links"
    );
    Ok(json!({"document_id":p.document_id,"geometry_version":version,"links":rows,"count":count}))
}

#[derive(Serialize, PartialEq, Debug)]
struct Stamp {
    binding: String,
    record: String,
    source: String,
    constraints: String,
    changed: bool,
}
impl LinkSelection {
    fn limit(&self) -> Result<f64> {
        let v = self.max_endpoint_move_mm.unwrap_or_default();
        ensure!((0.0..=1e6).contains(&v), "Invalid endpoint limit");
        Ok(v)
    }
    fn stamp(&self, x: &Ctx<'_>) -> Result<Stamp> {
        let (s, f) = live::fixed(x.c, &self.sketch, self.spatial, self.index)?;
        let saved = read(&f)?;
        ensure!(
            s.text("Name")? == self.sketch
                && s.int("HealthStatus")? == 11778
                && saved.target_key == self.target_key,
            "Stale or unhealthy target in {}",
            self.sketch
        );
        let out = live::snapshot(x, &s, &f, self.spatial, self.index)?;
        ensure!(
            output_hash(&out)? == saved.output_hash,
            "Output was edited independently"
        );
        let inputs = saved.basis.set(&s, self.spatial)?;
        let index = lookup(&inputs, &saved.source_key)?;
        ensure!(
            !record::contains(&inputs.item(index)?, STORE)?,
            "Chained link"
        );
        let input = saved.basis.inspect(
            x.a,
            &ReadNurbs {
                document_id: id(x.d)?,
                sketch: self.sketch.clone(),
                spatial: self.spatial,
                index,
            },
        )?;
        ensure!(
            input["reference_hash"] == saved.source_key && input["audit"].is_object(),
            "Invalid link source"
        );
        ensure!(
            saved.rule.edits.is_none() || topology(&input["source"])? == saved.topology,
            "Source topology changed. Review replacement rule"
        );
        let source = digest(&input["source"])?;
        Ok(Stamp {
            binding: digest(&(
                saved.basis,
                &saved.rule,
                saved.construction,
                &saved.source_key,
                &saved.target_key,
            ))?,
            record: digest(&saved)?,
            constraints: digest(&constraints(&s, self.spatial)?)?,
            changed: source != saved.source_hash,
            source,
        })
    }
    fn refresh(&self, x: &Ctx<'_>, before: &Stamp) -> Result<Value> {
        let current = self.stamp(x)?;
        ensure!(current.record == before.record, "Stored link changed");
        if !current.changed {
            return Ok(json!({"target_key":self.target_key,"updated":false}));
        }
        let limit = self.limit()?;
        let r = LinkReview {
            document_id: id(x.d)?,
            geometry_version: x.c.text("ModelGeometryVersion")?,
            sketch: self.sketch.clone(),
            spatial: self.spatial,
            action: LinkAction::Refresh {
                index: self.index,
                replacement: None,
                move_endpoints: Some(limit > 0.),
            },
        };
        let plan = r.plan(x)?;
        ensure!(
            digest(&plan.source_info["source"])? == current.source,
            "Source changed during refresh"
        );
        let row = plan.execute(x, &r)?;
        ensure!(
            row["target_key"] == self.target_key,
            "Target changed mid-refresh"
        );
        let movement: [f64; 2] =
            serde_json::from_value(row["change"]["endpoint_displacements_mm"].clone())?;
        check_movement(movement, limit)?;
        Ok(
            json!({"target_key":self.target_key,"updated":true,"source_key":row["source_key"],"change":row["change"]}),
        )
    }
}
fn check_movement(mm: [f64; 2], limit: f64) -> Result<()> {
    ensure!(
        mm.iter()
            .all(|v| v.is_finite() && *v >= 0. && *v <= if limit == 0. { 1e-6 } else { limit }),
        "Endpoint movement {mm:?} exceeds {limit} mm"
    );
    Ok(())
}
#[derive(Serialize, PartialEq)]
struct Before {
    rows: Vec<Stamp>,
    dirty: bool,
    parameters: Value,
}

impl LinkSync {
    fn validate(&self) -> Result<()> {
        ensure!((1..=32).contains(&self.targets.len()), "Select 1-32 links");
        let mut seen = HashSet::new();
        for t in &self.targets {
            t.limit()?;
            ensure!(
                t.target_key.len() == 64
                    && t.target_key.bytes().all(|b| b.is_ascii_hexdigit())
                    && seen.insert(&t.target_key),
                "Duplicate or invalid target_key"
            );
        }
        ensure!(
            self.changes
                .as_ref()
                .is_none_or(|v| (1..=256).contains(&v.len())),
            "Omit changes or specify 1-256"
        );
        Ok(())
    }
    fn rows(&self, x: &Ctx<'_>) -> Result<Vec<Stamp>> {
        self.targets
            .iter()
            .map(|t| {
                t.stamp(x)
                    .with_context(|| format!("{} #{}", t.sketch, t.index))
            })
            .collect()
    }
    fn capture(&self, x: &Ctx<'_>) -> Result<Before> {
        self.validate()?;
        ensure!(
            x.d.flag("IsModifiable")?
                && !x.d.flag("RequiresUpdate")?
                && x.c.text("ModelGeometryVersion")? == self.geometry_version,
            "Rebuild or inspect the selected part"
        );
        let mut values = vec![];
        if let Some(changes) = &self.changes {
            let params = x.c.obj("Parameters")?;
            for change in changes {
                let param = params.item(change.name.as_str())?;
                let expression = param.text("Expression")?;
                ensure!(
                    expression == change.expected,
                    "Parameter {} changed",
                    change.name
                );
                values.push(json!([
                    change.name,
                    expression,
                    param.number("ModelValue")?
                ]));
            }
        }
        let before = Before {
            rows: self.rows(x)?,
            dirty: x.d.flag("Dirty")?,
            parameters: json!(values),
        };
        ensure!(
            id(&active(x.a)?)? == self.document_id
                && x.c.text("ModelGeometryVersion")? == self.geometry_version,
            "Part changed during inspection"
        );
        Ok(before)
    }
    fn execute(&self, x: &Ctx<'_>, before: &Before) -> Result<Value> {
        ensure!(
            self.capture(x)? == *before,
            "Selected model state changed before write"
        );
        let assignments = self
            .changes
            .as_deref()
            .map(|changes| set_batch(x.d, changes))
            .transpose()?;
        let mut reports = vec![];
        for (t, b) in self.targets.iter().zip(&before.rows) {
            reports.push(
                t.refresh(x, b)
                    .with_context(|| format!("{} #{}", t.sketch, t.index))?,
            );
        }
        let after = self.rows(x)?;
        for (row, b) in after.iter().zip(&before.rows) {
            ensure!(
                !row.changed && row.binding == b.binding,
                "Links did not converge"
            );
        }
        ensure!(
            !x.d.flag("RequiresUpdate")? && id(&active(x.a)?)? == self.document_id,
            "Part changed or needs rebuilding"
        );
        Ok(
            json!({"parameters":assignments,"links":reports,"updated":reports.iter().filter(|r|r["updated"]==true).count(),
            "result_hash":digest(&after)?}),
        )
    }
    fn trial(&self, x: &Ctx<'_>, before: &Before) -> Result<Value> {
        let tm = x.a.obj("TransactionManager")?;
        ensure!(
            tm.pending_transaction()?.is_none(),
            "Finish current command"
        );
        let tx = tm.make(
            "StartTransaction",
            vec![x.d.as_arg(), "MCP preview spline updates".into()],
        )?;
        let result = self.execute(x, before);
        tx.call("Abort", vec![])
            .context("Spline update trial rollback failed. Inspect part")?;
        ensure!(
            tm.pending_transaction()?.is_none() && self.capture(x)? == *before,
            "Spline update rollback verification failed"
        );
        Ok(match result {
            Ok(trial) => {
                json!({"committed":false,"rollback_verified":true,"fits":true,"fingerprint":fingerprint(self,before,&trial)?,"trial":trial})
            }
            Err(e) => {
                json!({"committed":false,"rollback_verified":true,"fits":false,"error":format!("{e:#}")})
            }
        })
    }
    fn commit(
        &self,
        x: &Ctx<'_>,
        before: &Before,
        fp: &str,
        permitted: impl Fn() -> Result<()>,
    ) -> Result<Value> {
        ensure!(
            fp.len() == 128 && fp.starts_with(&digest(&(self, before))?),
            "Stale spline synchronization review"
        );
        permitted()?;
        transaction(x.a, x.d, "MCP synchronize linked splines", || {
            let result = self.execute(x, before)?;
            ensure!(
                fingerprint(self, before, &result)? == fp,
                "Actual result differs from trial"
            );
            permitted()?;
            Ok(result)
        })
    }
}
fn fingerprint(p: &LinkSync, b: &Before, v: &Value) -> Result<String> {
    Ok(format!("{}{}", digest(&(p, b))?, digest(v)?))
}
fn with_part(a: &Obj, doc: &str, f: impl FnOnce(&Ctx<'_>) -> Result<Value>) -> Result<Value> {
    let d = target(a, doc, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    f(&Ctx { a, d: &d, c: &c })
}
pub fn spline_sync_review(a: &Obj, p: LinkSync) -> Result<Value> {
    with_part(a, &p.document_id, |x| p.trial(x, &p.capture(x)?))
}
pub fn spline_sync_apply(a: &Obj, p: LinkSyncApply) -> Result<Value> {
    let r = p.review;
    with_part(a, &r.document_id, |x| {
        r.commit(x, &r.capture(x)?, &p.fingerprint, || Ok(()))
    })
}

use crate::modeling::parameters::watch_idle as idle;
fn records(before: &Before) -> Vec<String> {
    before.rows.iter().map(|r| r.record.clone()).collect()
}
#[derive(Debug, PartialEq)]
enum Decision {
    Conflict,
    Unchanged,
    Wait,
    Refresh,
}
fn decide(
    expected: &[String],
    before: &Before,
    signature: String,
    pending: &mut Option<String>,
) -> Decision {
    let previous = pending.take();
    if records(before) != expected {
        return Decision::Conflict;
    }
    if !before.rows.iter().any(|r| r.changed) {
        return Decision::Unchanged;
    }
    if previous.as_ref() == Some(&signature) {
        return Decision::Refresh;
    }
    *pending = Some(signature);
    Decision::Wait
}
pub fn watch_spline_links(
    a: &Obj,
    p: LinkWatch,
    watcher: &DesignWatcher,
    gate: crate::worker::Gate,
) -> Result<Value> {
    let mut r = LinkSync {
        document_id: p.document_id,
        geometry_version: p.geometry_version,
        targets: p.targets,
        changes: None,
    };
    let d = target(a, &r.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    ensure!(idle(&x)?, "Finish editing and rebuild the part first");
    let first = r.capture(&x)?;
    ensure!(
        first.rows.iter().all(|r| !r.changed),
        "Synchronize selected links before watching"
    );
    let mut expected = records(&first);
    let mut pending = None;
    let token = digest(&(&r, SystemTime::now()))?;
    let initial = json!({"watch_id":token,"document_id":r.document_id,"targets":r.targets,
        "interval_seconds":p.watch.interval_seconds,"duration_seconds":p.watch.duration_seconds,
        "running":true,"phase":"waiting","polls":0,"revisions":0});
    ensure!(
        p.watch.duration_seconds <= 86400
            && p.watch.duration_seconds > p.watch.interval_seconds.saturating_mul(2),
        "Allow more than two polling intervals, up to one day"
    );
    let deadline = Instant::now() + Duration::from_secs(p.watch.duration_seconds);
    watcher.start_loop(
        token,
        initial,
        p.watch,
        gate,
        "inventor-spline-watch",
        move |flag, _| {
            let a = crate::cad::connect()?;
            let d = target(&a, &r.document_id, &[PART])?;
            let c = d.obj("ComponentDefinition")?;
            let x = Ctx {
                a: &a,
                d: &d,
                c: &c,
            };
            let permitted = || {
                ensure!(
                    !flag.load(Ordering::Acquire) && Instant::now() < deadline,
                    "Watch stopped or expired"
                );
                Ok(())
            };
            if !idle(&x)? {
                pending = None;
                return Ok(WatchTick::Idle("part_busy"));
            }
            r.geometry_version = c.text("ModelGeometryVersion")?;
            let before = r.capture(&x)?;
            match decide(&expected, &before, digest(&(&r, &before))?, &mut pending) {
                Decision::Conflict => {
                    return Ok(WatchTick::Conflict(
                        json!({"error":"Link record changed or reverted. Review manually"}),
                    ));
                }
                Decision::Unchanged => return Ok(WatchTick::Idle("up_to_date")),
                Decision::Wait => return Ok(WatchTick::Idle("confirming_change")),
                Decision::Refresh => {}
            }
            permitted()?;
            if !idle(&x)? {
                return Ok(WatchTick::Idle("part_busy"));
            }
            let review = r.trial(&x, &before)?;
            let Some(fp) = review["fingerprint"].as_str() else {
                return Ok(WatchTick::Conflict(review));
            };
            if !idle(&x)? {
                return Ok(WatchTick::Idle("part_busy"));
            }
            let result = r.commit(&x, &before, fp, permitted)?;
            r.geometry_version = c.text("ModelGeometryVersion")?;
            let after = r
                .capture(&x)
                .context("Committed. Could not recheck links")?;
            ensure!(
                result["result"]["result_hash"] == digest(&after.rows)?,
                "Committed. Inspect links after rebuild"
            );
            expected = records(&after);
            Ok(WatchTick::Written(result))
        },
    )
}
#[cfg(test)]
mod tests {
    use super::*;
    fn setup() -> (LinkSync, Before) {
        let r = LinkSync {
            document_id: "d".into(),
            geometry_version: "1".into(),
            changes: None,
            targets: vec![LinkSelection {
                sketch: "Plane".into(),
                index: 1,
                spatial: false,
                target_key: "a".repeat(64),
                max_endpoint_move_mm: None,
            }],
        };
        let b = Before {
            dirty: false,
            parameters: json!([]),
            rows: vec![Stamp {
                binding: "b".into(),
                record: "v1".into(),
                source: "s".into(),
                constraints: "c".into(),
                changed: true,
            }],
        };
        (r, b)
    }
    #[test]
    fn watch_stability_and_undo() {
        let (_, mut b) = setup();
        let expected = records(&b);
        let mut pending = None;
        for (key, decision) in [
            ("a", Decision::Wait),
            ("b", Decision::Wait),
            ("b", Decision::Refresh),
            ("b", Decision::Wait),
        ] {
            assert_eq!(decide(&expected, &b, key.into(), &mut pending), decision);
        }
        b.rows[0].changed = false;
        assert_eq!(
            decide(&expected, &b, "b".into(), &mut pending),
            Decision::Unchanged
        );
        assert!(pending.is_none());
        b.rows[0].record = "v0".into();
        assert_eq!(
            decide(&expected, &b, "b".into(), &mut pending),
            Decision::Conflict
        );
    }
    #[test]
    fn stale_and_range_guards() -> Result<()> {
        let (mut r, mut b) = setup();
        r.validate()?;
        let v = json!({"updated":1});
        let fp = fingerprint(&r, &b, &v)?;
        assert_eq!(fp.len(), 128);
        assert_ne!(fp, fingerprint(&r, &b, &Value::Null)?);
        b.rows[0].source.push('x');
        assert_ne!(fp, fingerprint(&r, &b, &v)?);
        assert!(check_movement([0., 0.01], 0.).is_err());
        check_movement([0.02, 0.01], 0.02)?;
        assert!(check_movement([0.02, 0.03], 0.02).is_err());
        r.targets.push(setup().0.targets.remove(0));
        assert!(r.validate().is_err());
        Ok(())
    }
    #[test]
    fn worker_is_scoped_and_stoppable() -> Result<()> {
        let w = DesignWatcher::default();
        let launch = || {
            w.start_loop(
                "abc".into(),
                json!({"watch_id":"abc"}),
                WatchOptions {
                    interval_seconds: 2,
                    duration_seconds: 6,
                },
                crate::worker::Gate::default(),
                "test-watch",
                |_, _| Ok(WatchTick::Idle("test")),
            )
        };
        launch()?;
        assert!(launch().is_err());
        assert!(
            w.stop(StopDesignWatch {
                watch_id: "wrong".into()
            })
            .is_err()
        );
        w.stop(StopDesignWatch {
            watch_id: "abc".into(),
        })?;
        w.shutdown();
        assert_eq!(w.status()?["running"], false);
        Ok(())
    }
}
