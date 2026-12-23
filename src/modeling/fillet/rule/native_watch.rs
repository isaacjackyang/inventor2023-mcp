//! Bounded, opt-in re-selection of the last independent MCP fillet.
use super::*;
use crate::modeling::parameters::{DesignWatcher, WatchOptions, WatchTick, watch_idle};
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant, SystemTime};

request!(RuleWatch {
    document_id: String,
    geometry_version: String,
    name: String,
    /// From rule_fillet_saved. Includes the feature reference and stored edge stamps.
    binding_sha256: String,
    /// Inclusive bounds apply on every replacement. The saved expected_edges is also enforced.
    edge_count: [usize; 2],
    /// Reject fewer exclusion hits, even after upstream topology changes.
    minimum_excluded: usize,
    watch: WatchOptions
});

pub(super) fn binding(f: &Obj, r: &Record) -> Result<String> {
    let key = f.read_key(0)?;
    ensure!(!key.is_empty(), "Missing fillet reference key");
    digest(&("rule-watch-v1", references::hash(&key), r))
}
fn selection_matches(range: [usize; 2], minimum_excluded: usize, plan: &Value) -> Result<()> {
    let counts = &plan["review"]["counts"];
    let read = |name: &str| counts[name].as_u64().context("Missing selection counts");
    ensure!(
        plan["review"]["eligible"] == true && plan["result"]["health"] == 11778,
        "Ineligible rule or unhealthy fillet"
    );
    ensure!(
        (range[0] as u64..=range[1] as u64).contains(&read("selected")?)
            && read("excluded")? >= minimum_excluded as u64,
        "Selection is outside the permitted edge or exclusion counts"
    );
    Ok(())
}
fn signature(plan: &Value) -> Result<String> {
    digest(&(
        &plan["review"]["baseline"],
        &plan["review"]["counts"],
        &plan["review"]["excluded"],
        &plan["review"]["exclusion_hits"],
    ))
}
fn changed(plan: &Value) -> bool {
    ["added", "removed", "regrouped"].iter().any(|k| {
        plan["review"]["changes"][k]
            .as_array()
            .is_some_and(|a| !a.is_empty())
    })
}
fn refresh(x: &Ctx<'_>, name: &str) -> Result<RuleRefresh> {
    Ok(RuleRefresh {
        document_id: id(x.d)?,
        geometry_version: x.c.text("ModelGeometryVersion")?,
        name: name.to_owned(),
        replacement: None,
    })
}
fn snapshot(x: &Ctx<'_>, name: &str) -> Result<String> {
    let (f, old) = refresh(x, name)?.check(x.c)?;
    binding(&f, &old)
}
pub fn watch_rule_fillet(
    a: &Obj,
    p: RuleWatch,
    watcher: &DesignWatcher,
    gate: crate::worker::Gate,
) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    p.watch.validate()?;
    let [lo, hi] = p.edge_count;
    ensure!(
        lo > 0
            && lo <= hi
            && hi <= 128
            && p.minimum_excluded <= 128
            && p.watch.duration_seconds > 2 * p.watch.interval_seconds,
        "Invalid selection bounds or watch duration"
    );
    ensure!(
        watch_idle(&x)? && x.d.obj("ReferencedDocuments")?.int("Count")? == 0,
        "Choose an idle independent IPT"
    );
    let mut version = x.c.text("ModelGeometryVersion")?;
    ensure!(p.geometry_version == version, "Stale model");
    let (feature, old) = refresh(&x, &p.name)?.check(&c)?;
    let mut anchor = binding(&feature, &old)?;
    ensure!(
        p.binding_sha256 == anchor && (lo..=hi).contains(&old.baseline.len()),
        "Stale binding or initial selection out of range"
    );
    let token = digest(&(&p.document_id, &anchor, SystemTime::now()))?;
    let initial = json!({"watch_id":token,"document_id":p.document_id,"name":p.name,"running":true,"phase":"waiting","polls":0,"revisions":0,"edge_count":p.edge_count,"minimum_excluded":p.minimum_excluded,
        "interval_seconds":p.watch.interval_seconds,"duration_seconds":p.watch.duration_seconds,
        "scope":"After an upstream change, rebuild the last independent MCP fillet only. Replacement changes feature identity. The watch does not save."});
    let end = Instant::now() + Duration::from_secs(p.watch.duration_seconds);
    let mut pending = None;
    watcher.start_loop(token,initial,p.watch,gate,"inventor-rule-fillet",move |stop,_|{
        let permitted=||->Result<()> {
            ensure!(!stop.load(Ordering::Acquire) && Instant::now()<end,"Watch cancelled or expired");
            Ok(())
        };
        let a=crate::cad::connect()?;
        let d=target(&a,&p.document_id,&[PART])?;
        let c=d.obj("ComponentDefinition")?;
        let x=Ctx{a:&a,d:&d,c:&c};
        if !watch_idle(&x)?{pending=None;return Ok(WatchTick::Idle("part_busy"))}
        let current=c.text("ModelGeometryVersion")?;
        if current==version {pending=None;return Ok(WatchTick::Idle("up_to_date"))}
        if pending.replace(current.clone())!=Some(current.clone()){return Ok(WatchTick::Idle("confirming_change"))}
        pending=None;
        permitted()?;
        ensure!(snapshot(&x,&p.name)?==anchor,"Fillet or rule edited independently");
        let preview=crate::modeling::ipt_trial::edit(&x,"MCP trial rule watch",false,|ctx|{
            permitted()?;
            let req=refresh(ctx,&p.name)?;
            let (_,stored)=req.check(ctx.c)?;
            ensure!(binding(&named(&c,&p.name)?,&stored)?==anchor,"Preview rule mismatch");
            req.rebuild(ctx,None)
        })?;
        let plan=&preview["result"];
        if let Err(e)=selection_matches(p.edge_count,p.minimum_excluded,plan) {
            return Ok(WatchTick::Conflict(json!({"reason":e.to_string(),"counts":plan["review"]["counts"],"blocked":plan["review"]["blocked"]})))
        }
        ensure!(snapshot(&x,&p.name)?==anchor && c.text("ModelGeometryVersion")?==current,"Rule changed during preview");
        if !changed(plan){version=current;return Ok(WatchTick::Idle("same_selection"))}
        if !watch_idle(&x)?{return Ok(WatchTick::Idle("part_busy"))}
        let fingerprint=signature(plan)?;
        permitted()?;
        let out=transaction(&a,&d,"MCP refresh watched rule fillet",||{
            let req=refresh(&x,&p.name)?;
            ensure!(req.geometry_version==current && snapshot(&x,&p.name)?==anchor,"Selection changed after preview");
            let report=req.rebuild(&x,None)?;
            selection_matches(p.edge_count,p.minimum_excluded,&report)?;
            ensure!(signature(&report)?==fingerprint,"Rebuilt selection differs from the private preview");
            let actual=report["result"]["after_mm3"].as_f64().context("Missing result volume")?;
            let expected=plan["result"]["after_mm3"].as_f64().context("Missing preview volume")?;
            ensure!((actual-expected).abs()<=1e-5+1e-6*expected.abs(),"Rebuilt volume differs from preview");
            let next=snapshot(&x,&p.name)?;
            permitted()?;
            Ok(json!({"counts":report["review"]["counts"],"changes":report["review"]["changes"],"after_mm3":actual,"binding_sha256":next,"isolated_copy":true,"source_unchanged_during_preview":true}))
        })?;
        anchor=out["result"]["binding_sha256"].as_str().context("Missing binding")?.to_owned();
        version=c.text("ModelGeometryVersion")?;
        Ok(WatchTick::Written(out))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounded_watch_stops_on_lost_exclusions_or_changed_membership() -> Result<()> {
        let mut p = json!({"review":{"eligible":true,"counts":{"selected":3,"excluded":1},"changes":{"renumbered":[1]}},"result":{"health":11778}});
        selection_matches([3, 4], 1, &p)?;
        assert!(!changed(&p));
        assert!(selection_matches([1, 2], 1, &p).is_err());
        assert!(selection_matches([1, 4], 2, &p).is_err());
        p["review"]["changes"]["added"] = json!([2]);
        assert!(changed(&p));
        p["review"]["eligible"] = json!(false);
        assert!(selection_matches([1, 4], 1, &p).is_err());
        Ok(())
    }
}
