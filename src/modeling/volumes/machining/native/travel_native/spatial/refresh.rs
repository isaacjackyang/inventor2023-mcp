//! Opt-in source refresh. A replay token binds geometry and revision.
//! A refresh token binds the previous recipe plus native object lineage.
//! Always reacquire and validate every complete source chain before returning.
use super::*;
use travel::spatial::Segment;

struct Sources {
    assembly: String,
    lineage: Vec<String>,
    revisions: Vec<String>,
    proxies: Vec<Obj>,
    proof: Vec<(String, String)>,
}

fn pin(assembly: &str, cut: &Machining, lineage: &[String]) -> Result<String> {
    ensure!(
        !assembly.is_empty() && !lineage.is_empty(),
        "Empty source lineage"
    );
    Ok(references::hash(&serde_json::to_vec(&(
        "assembly-proxy-refresh-v1",
        assembly,
        cut,
        lineage,
    ))?))
}

// A straight spine has no external geometry. Its exact origin, frame and
// length remain pinned by the full recipe. In that case the guide starts
// at index zero in the native proof, just as it does in ordered_proxy_chains.
fn source_path_count(segments: &[Segment], d: &Data) -> Result<usize> {
    ensure!(segments.len() == d.path.len(), "Mismatched path length");
    if let [Segment::Line { length_mm }] = segments {
        let path = &d.path[0];
        ensure!(
            !path.spatial
                && path.source_3d.is_none()
                && path.poles_world_mm.is_none()
                && path.mid_world_mm.is_none()
                && path.length_mm == *length_mm
                && d.rail.as_ref().is_some_and(|v| !v.is_empty()),
            "A fixed line requires an independent 3D guide"
        );
        return Ok(0);
    }
    ensure!(
        segments
            .iter()
            .all(|s| matches!(s, Segment::Bezier3d { .. })),
        "Expected a cubic chain or a fixed straight spine"
    );
    Ok(segments.len())
}

impl Sources {
    fn read(c: &Obj, cut: &Machining, tool: &Tool) -> Result<Self> {
        let d = data(tool)?;
        ensure!(
            cut.pattern.is_none()
                && d.stages.is_empty()
                && d.source.is_empty()
                && !d.path.is_empty(),
            "Refresh requires unsplit, unpatterned exact cubic sources"
        );
        let Footprint::SpatialSweep { segments, .. } = &cut.profile else {
            bail!("Not a spatial cut")
        };
        let n = source_path_count(segments, d)?;
        let mut snapshot = Self {
            assembly: c.obj("Document")?.text("InternalName")?,
            lineage: vec![],
            revisions: vec![],
            proxies: vec![],
            proof: vec![],
        };
        for leg in d.path[..n].iter().chain(d.rail.iter().flatten()) {
            ensure!(
                leg.spatial && leg.poles_world_mm.is_some(),
                "Only fully bound spatial cubics can refresh"
            );
            let binding = leg
                .source_3d
                .as_ref()
                .context("Every source must be bound")?;
            let (proxy, entity, part) = resolve_proxy(c, binding)?;
            ensure!(
                proxy.obj("NativeObject")?.same(&entity)?
                    && OccPath::native(&proxy.obj("ContainingOccurrence")?)? == binding.occurrence,
                "Changed source proxy"
            );
            let curve = entity.read_key(0)?;
            let sketch = entity.obj("Parent")?.read_key(0)?;
            ensure!(
                !curve.is_empty() && !sketch.is_empty(),
                "Missing native source keys"
            );
            let revision = part.text("ModelGeometryVersion")?;
            let owner = owner_key(&proxy)?;
            let versioned = references::hash(&serde_json::to_vec(&(&revision, &curve))?);
            let id = references::hash(&serde_json::to_vec(&(&owner, sketch, curve))?);
            snapshot.proof.push((owner, versioned));
            ensure!(!snapshot.lineage.contains(&id), "Repeated source curve");
            snapshot.lineage.push(id);
            snapshot.revisions.push(revision);
            snapshot.proxies.push(proxy);
        }
        Ok(snapshot)
    }
    // The later identity read must still match the ordered native proof
    // used for this specific preview. Never offer keys for a different owner.
    fn verified_key(&self, c: &Obj, cut: &Machining, report: &Value) -> Result<String> {
        let mut proof = self.proof.iter();
        for role in ["path", "guide"] {
            let chain = &report["ordered_proxy_chains"][role];
            if chain.is_null() {
                continue;
            }
            let keys = chain["source_keys"]
                .as_array()
                .context("Missing source keys")?;
            for (i, source) in keys.iter().enumerate() {
                let (owner, versioned) = proof.next().context("Missing source proof")?;
                ensure!(
                    chain["owner_keys"][i].as_str() == Some(owner.as_str())
                        && source.as_str() == Some(versioned.as_str()),
                    "Source changed after path verification"
                );
            }
        }
        ensure!(
            proof.next().is_none()
                && report["geometry_version"] == c.text("ModelGeometryVersion")?,
            "Incomplete or stale assembly proof"
        );
        self.key(cut)
    }
    fn key(&self, cut: &Machining) -> Result<String> {
        pin(&self.assembly, cut, &self.lineage)
    }
}

pub(in crate::modeling::volumes::machining) fn offer(c: &Obj, cut: &Machining, plan: &mut Preview) {
    // Leave existing replay hashes unchanged. Missing persistent identity
    // only disables this additional capability.
    if plan.report["proxy_binding"].is_string()
        && plan.report["can_apply"] == false
        && let Ok(key) =
            Sources::read(c, cut, &plan.tool).and_then(|s| s.verified_key(c, cut, &plan.report))
    {
        plan.report["proxy_refresh_key"] = json!(key);
    }
}

fn read_cubic(proxy: &Obj) -> Result<[P3; 4]> {
    let g = proxy.obj("Geometry")?.spline_data()?;
    let k = &g.knots;
    ensure!(
        g.order == 4
            && !g.periodic
            && !g.closed
            && g.poles_mm.len() == 4
            && k.len() == 8
            && k[0] < k[4]
            && k[..4].iter().all(|&t| t == k[0])
            && k[4..].iter().all(|&t| t == k[4])
            && g.weights
                .is_none_or(|w| w.len() == 4 && w[0] > 0. && w.iter().all(|t| *t == w[0])),
        "Expected a single open clamped polynomial cubic for refresh"
    );
    g.poles_mm
        .try_into()
        .map_err(|_| anyhow::anyhow!("Expected four spatial poles"))
}

fn revise(cut: &mut Machining, tool: &Tool, curves: &[[P3; 4]]) -> Result<Vec<Value>> {
    let Footprint::SpatialSweep {
        segments, guide, ..
    } = &mut cut.profile
    else {
        bail!("Not a spatial cut")
    };
    let d = data(tool)?;
    let n = source_path_count(segments, d)?;
    let rail = guide.as_mut().and_then(|g| g.rail.as_mut());
    ensure!(
        d.rail.as_ref().map(Vec::len) == rail.as_ref().map(|v| v.len())
            && n + d.rail.as_ref().map_or(0, Vec::len) == curves.len(),
        "Mismatched path and guide"
    );
    let mut changed = vec![];
    let mut previous = None;
    let mut revise_span = |role: &str,
                           i: usize,
                           leg: &Leg3,
                           poles: [P3; 4],
                           controls: &mut [P3; 3]|
     -> Result<()> {
        let prior = leg.poles_world_mm.context("Missing previous cubic poles")?;
        let start = if i == 0 {
            prior[0]
        } else {
            previous.context("Missing previous endpoint")?
        };
        ensure!(
            select::distance(start, poles[0]) <= 1e-7,
            "Source {} span {} no longer starts at its anchor or previous endpoint",
            role,
            i + 1
        );
        previous = Some(poles[3]);
        let delta = std::array::from_fn::<_, 4, _>(|k| select::distance(prior[k], poles[k]));
        for j in 0..3 {
            // Do not accumulate roundoff on unmodified poles at every replay.
            if delta[j + 1] > 1e-9 {
                controls[j] = tool.frame.local(poles[j + 1]);
            }
        }
        if delta.iter().any(|&v| v > 1e-9) {
            changed.push(json!({"chain":role,"span":i+1,"source_3d":leg.source_3d,
                "previous_poles_world_mm":prior,"current_poles_world_mm":poles,"pole_displacements_mm":delta}));
        }
        Ok(())
    };
    for (i, segment) in segments[..n].iter_mut().enumerate() {
        let Segment::Bezier3d { control_mm, .. } = segment else {
            bail!("Expected only cubic spans")
        };
        revise_span("path", i, &d.path[i], curves[i], control_mm)?;
    }
    if let (Some(rows), Some(legs)) = (rail, d.rail.as_ref()) {
        for (i, row) in rows.iter_mut().enumerate() {
            revise_span("guide", i, &legs[i], curves[n + i], &mut row.control_mm)?;
        }
    }
    Ok(changed)
}

fn metrics(t: &Tool) -> Result<Value> {
    let r = &t.travel.as_ref().context("Expected a spatial path")?.report;
    let d = data(t)?;
    let length = d
        .rail
        .as_ref()
        .map(|legs| legs.iter().map(|l| l.length_mm).sum::<f64>());
    Ok(
        json!({"path_length_mm":r["path_length_mm"],"guide_length_mm":length,
        "end_scale":r["end_scale"],"end_tangent":r["end_tangent"],"end_x_direction":r["end_x_direction"],
        "seed_volume_mm3":r["seed_volume_mm3"],"seed_volume_error_mm3":r["seed_volume_error_mm3"]}),
    )
}

pub(in crate::modeling::volumes::machining) fn update(
    c: &Obj,
    mut cut: Machining,
    key: &str,
    active: Option<&str>,
) -> Result<Value> {
    let old = cut.prepare(None, false)?;
    let assembly_version = c.text("ModelGeometryVersion")?;
    let prior = Sources::read(c, &cut, &old)?;
    ensure!(
        prior.key(&cut)? == key,
        "Stale proxy refresh key, changed cut, or replaced source"
    );
    let curves = prior
        .proxies
        .iter()
        .map(read_cubic)
        .collect::<Result<Vec<_>>>()?;
    let changes = revise(&mut cut, &old, &curves)?;
    let mut fresh = preview(c, &cut, active)?;
    ensure!(
        fresh.report["proxy_binding"].is_string() && fresh.report["can_apply"] == false,
        "Every refreshed proxy chain must be fully verified"
    );
    let after = Sources::read(c, &cut, &fresh.tool)?;
    ensure!(
        prior.assembly == after.assembly
            && prior.lineage == after.lineage
            && prior.revisions == after.revisions
            && assembly_version == c.text("ModelGeometryVersion")?
            && !c.obj("Document")?.flag("RequiresUpdate")?,
        "Assembly or source changed during refresh"
    );
    fresh.report["proxy_refresh_key"] = json!(after.verified_key(c, &cut, &fresh.report)?);
    fresh.report["proxy_refresh"] = json!({"changed_spans":changes,"previous":metrics(&old)?,"current":metrics(&fresh.tool)?,
       "applied":false,"scope":"Recomputed from the same native cubic sources. Preview only. No persistent IAM feature or automatic link."});
    Ok(fresh.report)
}
#[cfg(test)]
mod tests {
    use super::*;
    fn recipe() -> Result<Machining> {
        Ok(serde_json::from_value(json!({
            "name":"Twin","participants":["Stock:1"],"origin_mm":[4,7,9],
            "direction":[1,0,0],"x_direction":[0,1,0],"chord_mm":0.01,
            "profile":{"kind":"spatial_sweep","sections":[
               {"kind":"polygon","points_mm":[[-0.4,-0.8],[1,-0.8],[1,0.5],[-0.4,0.5]]}
            ],"segments":[
               {"kind":"bezier_3d","control_mm":[[0,0,2],[1,0,4],[3,1,6]]},
               {"kind":"bezier_3d","control_mm":[[5,2,8],[8,4,10],[12,8,12]]}
            ],"guide":{"offset_mm":[1,0],"scaling":"xy","rail":[
               {"spatial":true,"control_mm":[[1,0,2],[2,0,4],[4,0.875,6]]},
               {"spatial":true,"control_mm":[[6,1.75,8],[9,3.5,10],[13,7,12]]}
            ]}}
        }))?)
    }
    #[test]
    fn refresh_fixed_line_rebinds_only_the_guide() -> Result<()> {
        let mut raw = serde_json::to_value(recipe()?)?;
        raw["profile"]["segments"] = json!([{"kind":"line","length_mm":12.}]);
        raw["profile"]["guide"]["rail"] = json!([{
            "spatial":true,"control_mm":[[1,0.5,4],[2,1,8],[0.5,2,12]],
            "source_3d":{"occurrence":["Stock:1"],"sketch":"Guide","index":1,"spline":"control_point"}
        }]);
        let mut spec: Machining = serde_json::from_value(raw.clone())?;
        let original = spec.prepare(None, false)?;
        let d = data(&original)?;
        let mut poles = d.rail.as_ref().unwrap()[0].poles_world_mm.unwrap();
        let owners = ["Guide".to_owned()];
        let key = pin("iam", &spec, &owners)?;
        assert!(revise(&mut spec, &original, &[]).is_err());
        assert!(revise(&mut spec, &original, &[poles, poles]).is_err());
        assert!(revise(&mut spec, &original, &[poles])?.is_empty());
        assert_eq!(key, pin("iam", &spec, &owners)?);
        let mut loose = poles;
        loose[0][0] += 0.01;
        assert!(revise(&mut spec, &original, &[loose]).is_err());
        poles[2][2] += 0.25;
        let changed = revise(&mut spec, &original, &[poles])?;
        assert_eq!(changed.len(), 1);
        assert_eq!(changed[0]["chain"], "guide");
        assert_eq!(changed[0]["span"], 1);
        assert_ne!(key, pin("iam", &spec, &owners)?);
        let updated = spec.prepare(None, false)?;
        let a = metrics(&original)?;
        let b = metrics(&updated)?;
        assert_eq!(a["path_length_mm"], b["path_length_mm"]);
        assert_ne!(a["guide_length_mm"], b["guide_length_mm"]);
        assert_ne!(a["seed_volume_mm3"], b["seed_volume_mm3"]);
        let current = serde_json::to_value(&spec)?;
        assert_eq!(current["profile"]["segments"], raw["profile"]["segments"]);
        raw["profile"]["segments"][0]["length_mm"] = json!(13.);
        let mut altered: Machining = serde_json::from_value(raw)?;
        assert_ne!(key, pin("iam", &altered, &owners)?);
        assert!(revise(&mut altered, &original, &[poles]).is_err());
        Ok(())
    }
    #[test]
    fn refresh_retains_cut_frame_and_guide_pairing() -> Result<()> {
        let mut spec = recipe()?;
        let original = spec.prepare(None, false)?;
        let d = data(&original)?;
        let mut poles = d
            .space_legs()
            .map(|leg| leg.poles_world_mm.unwrap())
            .collect::<Vec<_>>();
        let order = vec!["path".to_string(), "guide".to_string()];
        let key = pin("iam", &spec, &order)?;
        assert_ne!(key, pin("other", &spec, &order)?);
        assert_ne!(key, pin("iam", &spec, &["guide".into(), "path".into()])?);
        assert!(revise(&mut spec, &original, &poles)?.is_empty());
        assert_eq!(key, pin("iam", &spec, &order)?);
        for i in 0..4 {
            let mut broken = poles.clone();
            broken[i][0][0] += 0.001;
            assert!(revise(&mut spec, &original, &broken).is_err());
        }
        poles[3][2][2] += 0.2;
        let changes = revise(&mut spec, &original, &poles)?;
        assert_eq!(changes.len(), 1);
        assert_eq!(changes[0]["chain"], "guide");
        assert_eq!(changes[0]["span"], 2);
        assert_ne!(key, pin("iam", &spec, &order)?);
        let revised = spec.prepare(None, false)?;
        let before = metrics(&original)?;
        let after = metrics(&revised)?;
        assert_eq!(before["path_length_mm"], after["path_length_mm"]);
        assert_ne!(before["guide_length_mm"], after["guide_length_mm"]);
        assert!((after["seed_volume_mm3"].as_f64().unwrap() - 34.69855289).abs() < 1e-6);
        let current = data(&revised)?.rail.as_ref().unwrap()[1]
            .poles_world_mm
            .unwrap();
        assert!(select::distance(current[2], poles[3][2]) < 1e-10);
        Ok(())
    }
}
