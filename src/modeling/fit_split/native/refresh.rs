//! Recompute a trimmed spline's native cut points after changing the fit chain.
//! No COM identity is kept between requests. Each refresh revalidates the
//! construction spline, shared endpoints, curve order and coincident constraints.
use super::*;
use crate::modeling::parameters::{
    Assignment, DesignWatcher, WatchOptions, WatchTick, set_batch, watch_idle,
};
use serde::Serialize;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant, SystemTime};

request!(#[derive(Serialize)] StationChild {
    piece:i32, index:i32, reference_hash:String, fit_point_keys:Vec<String>
});
request!(
    #[derive(Serialize)]
    StationAttachment {
        index: usize,
        point_key: String,
        constraint_key: String
    }
);
request!(#[derive(Serialize)] StationBinding {
    sketch:String, spatial:bool, index:i32, source_key:String, source_points:Vec<String>,
    division:Division, children:Vec<StationChild>, attachments:Vec<StationAttachment>,
    /// Original input station IDs in ascending curve order.
    order:Vec<usize>
});
request!(#[derive(Serialize)] StationReview {
    document_id:String,geometry_version:String,
    /// Exact station_binding returned by split_fit_spline.
    station_binding:StationBinding,
    /// Maximum motion of each attached cut from its pre-edit position.
    max_move_mm:f64,
    /// Optional length parameter assignments before refitting.
    changes:Option<Vec<Assignment>>
});
request!(StationApply {
    review: StationReview,
    fingerprint: String
});
request!(StationWatch {
    document_id: String,
    geometry_version: String,
    station_binding: StationBinding,
    /// Maximum correction per point per automatic refresh, mm.
    max_move_mm: f64,
    watch: WatchOptions
});

fn digest(v: &impl Serialize) -> Result<String> {
    Ok(references::hash(&serde_json::to_vec(v)?))
}

struct Cut {
    point: Obj,
    prior: P3,
    target: P3,
    expanded: usize,
}
struct Observed {
    source: Snapshot,
    expanded: Expansion,
    children: Vec<Snapshot>,
    cuts: Vec<Cut>,
    stamp: String,
}
const POINT_TOL: f64 = 1e-5;
fn check_keys(proposed: &[String], seen: &mut HashSet<String>) -> Result<()> {
    for key in proposed {
        ensure!(
            key.len() == 64
                && key.bytes().all(|c| c.is_ascii_hexdigit())
                && seen.insert(key.clone()),
            "Duplicate or invalid spline key"
        );
    }
    Ok(())
}

impl StationBinding {
    fn validate(&self) -> Result<()> {
        check::label(&self.sketch)?;
        check::index(self.index)?;
        let n = self.source_points.len();
        ensure!(
            (2..=64).contains(&n)
                && (1..=32).contains(&self.attachments.len())
                && (1..=33).contains(&self.children.len())
                && self.order.len() == self.division.stations.len(),
            "Invalid number of source points, cuts or pieces"
        );
        let mut seen = HashSet::new();
        check_keys(std::slice::from_ref(&self.source_key), &mut seen)?;
        check_keys(&self.source_points, &mut seen)?;
        for cut in &self.attachments {
            ensure!(
                (1..=n + self.order.len()).contains(&cut.index),
                "Invalid expanded cut index"
            );
            check_keys(std::slice::from_ref(&cut.point_key), &mut seen)?;
            check_keys(std::slice::from_ref(&cut.constraint_key), &mut seen)?;
        }
        for child in &self.children {
            check::index(child.index)?;
            check_keys(std::slice::from_ref(&child.reference_hash), &mut seen)?;
            ensure!(
                (2..=64).contains(&child.fit_point_keys.len()),
                "Missing retained points"
            );
        }
        Ok(())
    }

    fn observe(&self, x: &Ctx<'_>) -> Result<Observed> {
        self.validate()?;
        let mut source = Snapshot::read(x, &self.sketch, self.spatial, self.index)?;
        ensure!(
            source.info["reference_hash"] == self.source_key
                && source.info["construction"] == true
                && source.info["sketch_health"] == 11778
                && matches!(
                    source.info["constraint_status"].as_i64(),
                    Some(51713 | 51714)
                )
                && source.info["fit_point_keys"] == json!(self.source_points),
            "Unhealthy, reordered or missing construction source"
        );
        let points = source
            .points
            .iter()
            .map(|p| point(p, self.spatial))
            .collect::<Result<Vec<_>>>()?;
        let parts = self.division.parts(points.len(), source.measured.closed)?;
        let retained = parts.into_iter().filter(|p| p.keep).collect::<Vec<_>>();
        ensure!(
            retained.len() == self.children.len(),
            "Retained piece count changed"
        );
        let expanded = Expansion::resolve(
            &mut source.measured,
            &points,
            self.spatial,
            &self.division.stations,
        )?;
        ensure!(
            expanded
                .placed
                .iter()
                .map(|p| p.input)
                .eq(self.order.iter().copied()),
            "Station order changed"
        );
        let n = expanded.points.len();
        let mut cuts = vec![];
        let mut links = BTreeMap::new();
        for cut in &self.attachments {
            let index = cut.index - 1;
            ensure!(
                expanded.origins[index].is_none()
                    && links.insert(index, cut.point_key.clone()).is_none(),
                "Cut is not a distinct station"
            );
            let (rule, _) = source
                .rules
                .get(&cut.constraint_key)
                .context("Station constraint is missing")?;
            let bond = rule.interface(if self.spatial {
                Dispatch::CoincidentConstraint3D
            } else {
                Dispatch::CoincidentConstraint
            })?;
            let (a, b) = (bond.obj("EntityOne")?, bond.obj("EntityTwo")?);
            let pt = if a.same(&source.curve)? {
                b
            } else {
                ensure!(b.same(&source.curve)?, "Coincident source was rebound");
                a
            };
            ensure!(key(&pt)? == cut.point_key, "Coincident point was rebound");
            cuts.push(Cut {
                prior: point(&pt, self.spatial)?,
                point: pt,
                target: expanded.points[index],
                expanded: index,
            });
        }
        let mut children = vec![];
        let mut used = HashSet::new();
        for (piece, child) in retained.iter().zip(&self.children) {
            ensure!(piece.id == child.piece, "Retained piece order changed");
            let current = Snapshot::read(x, &self.sketch, self.spatial, child.index)?;
            ensure!(
                current.info["reference_hash"] == child.reference_hash
                    && current.info["can_split"] == true
                    && !current.measured.closed
                    && current.method == source.method
                    && current.info["fit_point_keys"] == json!(child.fit_point_keys),
                "Retained spline changed, missing or unhealthy"
            );
            let expected = piece
                .indices(n)
                .map(|i| match expanded.origins[i] {
                    Some(k) => Ok(&self.source_points[k]),
                    None => {
                        used.insert(i);
                        links.get(&i).context("Missing retained station")
                    }
                })
                .collect::<Result<Vec<_>>>()?;
            ensure!(
                expected.into_iter().eq(&child.fit_point_keys),
                "Piece no longer shares all intended points"
            );
            verify_handles(
                &piece.handles(&source.measured, &expanded),
                &current.measured.handles,
            )?;
            children.push(current);
        }
        ensure!(used.len() == links.len(), "Unrelated attachment");
        let stamp = digest(&(
            &source.info,
            children.iter().map(|c| &c.info).collect::<Vec<_>>(),
        ))?;
        Ok(Observed {
            source,
            expanded,
            children,
            cuts,
            stamp,
        })
    }
}
impl Observed {
    fn synchronized(&self) -> bool {
        self.cuts
            .iter()
            .all(|cut| distance(cut.target, cut.prior) <= POINT_TOL)
    }
    fn apply(&self, x: &Ctx<'_>, review: &StationReview, initial: &Self) -> Result<Value> {
        let sel = &review.station_binding;
        let mut rows = vec![];
        for (cut, start) in self.cuts.iter().zip(&initial.cuts) {
            let correction = distance(cut.prior, cut.target);
            let movement = distance(start.prior, cut.target);
            ensure!(
                correction.max(movement) <= review.max_move_mm,
                "Cut {} exceeds max_move_mm",
                cut.expanded + 1
            );
            if correction > POINT_TOL {
                let p = if sel.spatial {
                    x.p3(cut.target)?
                } else {
                    x.p2([cut.target[0], cut.target[1]])?
                };
                cut.point.call("MoveTo", vec![p.as_arg()])?;
            }
            rows.push(json!({"index":cut.expanded+1,"initial_mm":start.prior,"before_correction_mm":cut.prior,
                "target_mm":cut.target,"movement_mm":movement,"correction_mm":correction}));
        }
        if !self.synchronized() {
            solve(x, &self.source.sketch)?
        }
        let actual = sel.observe(x)?;
        ensure!(
            self.source.info["source"] == actual.source.info["source"]
                && self.source.info["geometry"] == actual.source.info["geometry"]
                && self.source.info["constraints_hash"] == actual.source.info["constraints_hash"]
                && actual.synchronized(),
            "Source, constraints or cut coordinates changed while solving"
        );
        for ((row, cut), now) in rows.iter_mut().zip(&self.cuts).zip(&actual.cuts) {
            ensure!(
                cut.point.same(&now.point)? && distance(now.prior, cut.target) <= POINT_TOL,
                "Station identity or position changed"
            );
            row["observed_mm"] = json!(now.prior);
            row["error_mm"] = json!(distance(now.prior, cut.target));
        }
        let mut children = actual.children.into_iter();
        let analysis = analyze(
            &actual.source.measured,
            &sel.division,
            &actual.expanded,
            |_| Ok(children.next().context("Missing retained curve")?.measured),
        )?;
        ensure!(
            analysis["within_limits"] == true,
            "Refit exceeds deviation or turn limit"
        );
        Ok(json!({"stations":rows,"analysis":analysis,"corrected":!self.synchronized()}))
    }
}
// Only errors from the requested parameter or station edit represent an
// infeasible review. Copy identity, transaction and cleanup failures propagate.
#[derive(Debug)]
struct EditFailed(String);
impl std::fmt::Display for EditFailed {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for EditFailed {}

impl StationReview {
    fn capture(&self, x: &Ctx<'_>) -> Result<(Observed, String)> {
        ensure!(
            (1e-5..=1e6).contains(&self.max_move_mm),
            "Invalid max_move_mm"
        );
        ensure!(
            x.c.text("ModelGeometryVersion")? == self.geometry_version
                && x.d.flag("IsModifiable")?
                && !x.d.flag("RequiresUpdate")?,
            "Stale or non-editable part"
        );
        let mut values = vec![];
        if let Some(changes) = &self.changes {
            ensure!(
                (1..=256).contains(&changes.len()),
                "Omit changes or specify 1-256 assignments"
            );
            let params = x.c.obj("Parameters")?;
            for c in changes {
                let v = params.item(c.name.as_str())?;
                ensure!(
                    v.text("Expression")? == c.expected,
                    "Parameter {} changed",
                    c.name
                );
                values.push(v.number("ModelValue")?);
            }
        }
        let before = self.station_binding.observe(x)?;
        ensure!(
            id(&active(x.a)?)? == self.document_id
                && x.c.text("ModelGeometryVersion")? == self.geometry_version,
            "Part changed during inspection"
        );
        let fingerprint = digest(&(self, &before.stamp, values, x.d.flag("Dirty")?))?;
        Ok((before, fingerprint))
    }
    fn execute(&self, x: &Ctx<'_>, before: &Observed) -> Result<Value> {
        let document = id(x.d)?;
        let values = self
            .changes
            .as_deref()
            .map(|changes| set_batch(x.d, changes))
            .transpose()?;
        let shifted = self.station_binding.observe(x)?;
        let mut output = shifted.apply(x, self, before)?;
        ensure!(
            !x.d.flag("RequiresUpdate")? && id(&active(x.a)?)? == document,
            "Part changed or needs rebuild"
        );
        output["parameters"] = json!(values);
        Ok(output)
    }
    fn trial(&self, x: &Ctx<'_>, before: &Observed, stamp: &str) -> Result<Value> {
        // Inventor can leave a clean IPT dirty even after a successful abort.
        // SaveAs(copy=true) preserves sketch reference keys but has its own ID.
        let result =
            crate::modeling::ipt_trial::edit(x, "MCP private fit station review", false, |copy| {
                let input = self.station_binding.observe(copy)?;
                ensure!(
                    same_saved_geometry(&before.source.info, &input.source.info)
                        && input.children.len() == before.children.len()
                        && input
                            .children
                            .iter()
                            .zip(&before.children)
                            .all(|(child, original)| same_saved_geometry(
                                &original.info,
                                &child.info
                            )),
                    "Private copy differs from reviewed spline geometry or reference keys"
                );
                self.execute(copy, &input)
                    .map_err(|e| EditFailed(format!("{e:#}")).into())
            });
        ensure!(
            self.capture(x)?.1 == stamp,
            "Source changed during cut point review"
        );
        match result {
            Ok(preview) => {
                ensure!(
                    preview["isolated_copy"] == true
                        && preview["source_unchanged"] == true
                        && preview["result"]["analysis"]["within_limits"] == true,
                    "Missing private station preview verification"
                );
                let report = &preview["result"];
                Ok(
                    json!({"fingerprint":format!("{}{}",stamp,digest(report)?),"fits":true,
                    "rollback_verified":true,"isolated_copy":true,"source_unchanged":true,"trial":report}),
                )
            }
            Err(err) => match err.downcast_ref::<EditFailed>() {
                Some(reason) => Ok(json!({"fits":false,"rollback_verified":true,
                    "isolated_copy":true,"source_unchanged":true,"error":reason.0})),
                None => Err(err),
            },
        }
    }
    fn commit(
        &self,
        x: &Ctx<'_>,
        fingerprint: &str,
        permitted: impl Fn() -> Result<()>,
    ) -> Result<Value> {
        let (before, stamp) = self.capture(x)?;
        ensure!(
            fingerprint.len() == 128 && fingerprint.starts_with(&stamp),
            "Stale station review"
        );
        ensure!(
            !before.synchronized() || self.changes.is_some(),
            "Stations already synchronized"
        );
        permitted()?;
        transaction(x.a, x.d, "MCP synchronize fit stations", || {
            let (current, live) = self.capture(x)?;
            ensure!(stamp == live, "Stale cut point review");
            let output = self.execute(x, &current)?;
            ensure!(
                format!("{}{}", stamp, digest(&output)?) == fingerprint,
                "Cut result differs from review"
            );
            permitted()?;
            Ok(output)
        })
    }
}
pub fn fit_stations_review(a: &Obj, p: StationReview) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let (before, stamp) = p.capture(&x)?;
    p.trial(&x, &before, &stamp)
}
pub fn fit_stations_apply(a: &Obj, p: StationApply) -> Result<Value> {
    let d = target(a, &p.review.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    p.review
        .commit(&Ctx { a, d: &d, c: &c }, &p.fingerprint, || Ok(()))
}

pub fn watch_fit_stations(
    a: &Obj,
    p: StationWatch,
    watcher: &DesignWatcher,
    gate: crate::worker::Gate,
) -> Result<Value> {
    let mut r = StationReview {
        document_id: p.document_id,
        geometry_version: p.geometry_version,
        station_binding: p.station_binding,
        max_move_mm: p.max_move_mm,
        changes: None,
    };
    let d = target(a, &r.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    p.watch.validate()?;
    ensure!(
        p.watch.duration_seconds > p.watch.interval_seconds * 2 && watch_idle(&x)?,
        "Allow two polls and start in an idle part"
    );
    let (first, _) = r.capture(&x)?;
    ensure!(
        first.synchronized(),
        "Synchronize cut points before watching"
    );
    let mut origin = digest(&first.source.info["source"])?;
    let token = digest(&(&r, SystemTime::now()))?;
    let initial = json!({"watch_id":token,"document_id":r.document_id,"running":true,"phase":"waiting",
       "interval_seconds":p.watch.interval_seconds,"duration_seconds":p.watch.duration_seconds,
       "polls":0,"revisions":0,"binding":r.station_binding});
    let deadline = Instant::now() + Duration::from_secs(p.watch.duration_seconds);
    let mut pending = None;
    watcher.start_loop(
        token,
        initial,
        p.watch,
        gate,
        "inventor-fit-stations",
        move |stop, _| {
            let a = crate::cad::connect()?;
            let d = target(&a, &r.document_id, &[PART])?;
            let c = d.obj("ComponentDefinition")?;
            let x = Ctx {
                a: &a,
                d: &d,
                c: &c,
            };
            if !watch_idle(&x)? {
                pending = None;
                return Ok(WatchTick::Idle("part_busy"));
            }
            r.geometry_version = c.text("ModelGeometryVersion")?;
            let (before, stamp) = r.capture(&x)?;
            let current = digest(&before.source.info["source"])?;
            if before.synchronized() {
                origin = current;
                pending = None;
                return Ok(WatchTick::Idle("up_to_date"));
            }
            if current == origin {
                return Ok(WatchTick::Conflict(
                    json!({"error":"Cut moved independently of source"}),
                ));
            }
            if pending.replace(stamp.clone()) != Some(stamp.clone()) {
                return Ok(WatchTick::Idle("confirming_change"));
            }
            pending = None;
            let permitted = || -> Result<()> {
                ensure!(
                    !stop.load(Ordering::Acquire) && Instant::now() < deadline,
                    "Watch stopped or expired"
                );
                Ok(())
            };
            permitted()?;
            if !watch_idle(&x)? {
                return Ok(WatchTick::Idle("part_busy"));
            }
            let trial = r.trial(&x, &before, &stamp)?;
            let Some(fp) = trial["fingerprint"].as_str() else {
                return Ok(WatchTick::Conflict(trial));
            };
            if !watch_idle(&x)? {
                return Ok(WatchTick::Idle("part_busy"));
            }
            let result = r.commit(&x, fp, permitted)?;
            origin = current;
            Ok(WatchTick::Written(result))
        },
    )
}
