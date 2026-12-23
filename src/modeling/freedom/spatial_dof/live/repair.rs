//! In-place endpoint repairs. Preview coordinates are indexed by the original capture,
//! never by the mutable Inventor collection order during a merge.
use super::super::joints::JointPlan;
use super::*;
use std::collections::{BTreeMap, BTreeSet};
use windows::core::{IUnknown, Interface};

request!(SpatialRepair {
    document_id:String,
    path:String,
    /// Search radius in mm, default 0.1. Zero checks exact coincidences.
    max_gap_mm:Option<f64>,
    /// Original one-based open endpoint IDs as disjoint [keep, remove] pairs.
    merge_points:Option<Vec<[usize;2]>>,
    /// Add independent tangent or collinear constraints at smooth unbranched joints in this path.
    constrain_tangencies:Option<bool>
});
request!(ApplySpatialRepair {
    /// Same input as inventor_spatial_repair_plan.
    repair:SpatialRepair,
    fingerprint:String,
    /// False or omitted runs the edit inside an aborted transaction and checks restoration.
    commit:Option<bool>
});

impl SpatialRepair {
    fn pairs(&self) -> &[[usize; 2]] {
        self.merge_points.as_deref().unwrap_or_default()
    }
    fn request(&self) -> Value {
        json!({"document_id":self.document_id,"path":self.path,"max_gap_mm":self.max_gap_mm.unwrap_or(0.1),
               "merge_points":self.pairs(),"constrain_tangencies":self.constrain_tangencies.unwrap_or(false)})
    }
}

fn digest(request: &Value, sketch: &Value, guard: &Value, plan: &Value) -> String {
    references::hash(
        json!(["spatial-repair-v1", request, sketch, guard, plan])
            .to_string()
            .as_bytes(),
    )
}

// A constraint returned by Inventor may enumerate a symmetric pair in either order.
fn normalized(mut rule: SpatialRule) -> SpatialRule {
    match &mut rule {
        TangentEllipses { ellipses } => ellipses.sort(),
        TangentSplines { splines } => splines.sort(),
        EqualRadius { curves } | TangentArcs { curves } => curves.sort(),
        Parallel { lines }
        | Collinear { lines }
        | Perpendicular { lines }
        | EqualLength { lines } => lines.sort(),
        Distance { points } => points.sort(),
        _ => {}
    }
    rule
}
fn signature(rule: SpatialRule) -> String {
    json!(normalized(rule)).to_string()
}

#[derive(Default)]
struct Record {
    // IUnknown addresses are local to this STA, pinned for one operation only.
    pins: Vec<IUnknown>,
    links: BTreeMap<usize, usize>,
    rows: BTreeMap<(&'static str, usize), Value>,
    public: BTreeMap<&'static str, Vec<Value>>,
}
impl Record {
    fn add(&mut self, group: &'static str, o: &Obj, stamp: Value) -> Result<()> {
        let pin = o.identity()?;
        let key = (group, pin.as_raw() as usize);
        self.pins.push(pin);
        ensure!(
            self.rows.insert(key, stamp.clone()).is_none(),
            "Repeated object in {group}"
        );
        self.public.entry(group).or_default().push(stamp);
        Ok(())
    }
    fn entries(&self, group: &str) -> &[Value] {
        self.public
            .get(group)
            .map(Vec::as_slice)
            .unwrap_or_default()
    }
    fn count(&self, group: &str) -> usize {
        self.entries(group).len()
    }
    fn read(
        x: &Ctx<'_>,
        native: &PathObjects,
        point_map: Option<&[usize]>,
        drops: &BTreeSet<usize>,
    ) -> Result<Self> {
        let mut record = Self::default();
        let sketch = &native.sketch;
        ensure!(
            !sketch.flag("DeferUpdates")?,
            "Resume 3D sketch updates before repair"
        );
        record.add(
            "sketch",
            sketch,
            json!({"name":sketch.text("Name")?,"consumed":sketch.flag("Consumed")?,
            "owned":sketch.flag("IsOwnedByFeature")?}),
        )?;
        for entity in group(sketch, "Dependents", 8192)? {
            let health = entity.int("HealthStatus").ok();
            ensure!(
                health.is_none_or(|s| matches!(s, 11778 | 11784 | 11785)),
                "Unhealthy dependent on the path"
            );
            record.add(
                "dependents",
                &entity,
                json!({"type":entity.int("Type")?,"name":entity.text("Name").ok(),"health":health}),
            )?;
        }
        for feature in group(x.c, "Features", 8192)? {
            record.add(
                "features",
                &feature,
                json!({"type":feature.int("Type")?,"name":feature.text("Name")?,
                "health":feature.int("HealthStatus")?,"suppressed":feature.flag("Suppressed")?}),
            )?;
        }
        for (name, items) in [
            ("points", &native.points),
            ("lines", &native.lines),
            ("curves", &native.curves),
            ("ellipses", &native.ellipses),
            ("control_splines", &native.splines),
            ("fit_splines", &native.fits),
        ] {
            for (i, o) in items.iter().enumerate() {
                if name == "points" && drops.contains(&(i + 1)) {
                    continue;
                }
                let linked = o.flag("Reference")?;
                let mut row = json!({"type":o.int("Type")?,"associative_id":o.int("AssociativeID")?,
                    "reference":linked,"construction":o.flag("Construction")?});
                if name == "control_splines" {
                    let g = control::geometry(o)?;
                    for key in [
                        "closed",
                        "periodic",
                        "rational",
                        "order",
                        "pole_count",
                        "knot_count",
                    ] {
                        row[key] = g[key].clone();
                    }
                }
                if linked {
                    let source = o.obj("ReferencedEntity")?;
                    // Keep the link target alive and check the association, even when two
                    // linked objects happen to have the same coordinates.
                    let pin = source.identity()?;
                    row["source_type"] = json!(source.int("Type")?);
                    record
                        .links
                        .insert(o.identity()?.as_raw() as usize, pin.as_raw() as usize);
                    record.pins.push(pin);
                }
                record.add(name, o, row)?;
            }
        }
        for (key, group_name) in [
            ("GeometricConstraints3D", "constraints"),
            ("DimensionConstraints3D", "dimensions"),
        ] {
            for obj in group(sketch, key, 400)? {
                if let Some(id) = native.fit_binding(&obj)? {
                    record.add("fit_bindings", &obj, json!({"spline":id}))?;
                    continue;
                }
                let mut rule = native.decode(x, &obj)?;
                if let Some(ids) = point_map {
                    rule = rule.remap_points(ids)?;
                }
                let mut row = json!({"type":obj.int("Type")?,"rule":normalized(rule)});
                if group_name == "dimensions" {
                    let par = obj.obj("Parameter")?;
                    let driven = obj.flag("Driven")?;
                    let name = par.text("Name")?;
                    row["name"] = json!(name);
                    row["driven"] = json!(driven);
                    if !driven {
                        row["expression"] = json!(par.text("Expression")?);
                    }
                    record.add("parameters", &par, json!(name))?;
                }
                record.add(group_name, &obj, row)?;
            }
        }
        Ok(record)
    }
    fn verify(&self, now: &Self, added: &[SpatialRule]) -> Result<()> {
        ensure!(self.links == now.links, "External sketch reference changed");
        for (key, value) in &self.rows {
            ensure!(
                now.rows.get(key) == Some(value),
                "Repair replaced or changed an existing object in {}",
                key.0
            );
        }
        let mut extra = vec![];
        for (key, row) in &now.rows {
            if !self.rows.contains_key(key) {
                ensure!(key.0 == "constraints", "Unexpected new object in {}", key.0);
                extra.push(row["rule"].to_string());
            }
        }
        extra.sort();
        let mut expected = added.iter().copied().map(signature).collect::<Vec<_>>();
        expected.sort();
        ensure!(
            extra == expected,
            "Applied geometric constraints differ from the preview"
        );
        Ok(())
    }
}

struct Preview {
    original: PathObjects,
    expected: Record,
    plan: JointPlan,
    report: Value,
    dirty: bool,
}
fn prepare(x: &Ctx<'_>, spec: &SpatialRepair) -> Result<Preview> {
    let Capture {
        native,
        network,
        report: original,
        healthy,
        ..
    } = capture(x, &spec.path)?;
    let plan = SpatialJoints {
        network,
        max_gap_mm: spec.max_gap_mm,
        merge_points: spec.merge_points.clone(),
        constrain_tangencies: spec.constrain_tangencies,
    }
    .prepare()?;
    let mut blockers = Vec::<String>::new();
    if !healthy {
        blockers.push("Sketch or entity health requires attention".into());
    }
    if plan.report["can_create"] != true {
        blockers.push(
            "Resolve coincident points, dependent constraints or linked-source conflicts".into(),
        );
    }
    if spec.pairs().is_empty() && plan.added.is_empty() {
        blockers.push("No endpoint merge or independent constraint selected".into());
    }
    let mut drops = BTreeSet::new();
    let mut removed = vec![];
    for &[keep, drop] in spec.pairs() {
        let o = index(&native.points, drop)?;
        if o.flag("Reference")? || o.int("ConstraintStatus")? != 51714 {
            blockers.push(format!(
                "Point {drop} must be a movable local point. Check whether the pair can be reversed"
            ));
        }
        removed.push(json!({"point":drop,"id":o.int("AssociativeID")?,"keep":keep,"construction":o.flag("Construction")?}));
        drops.insert(drop);
    }
    let expected = Record::read(x, &native, Some(&plan.point_map), &drops)?;
    let request = spec.request();
    let dirty = x.d.flag("Dirty")?;
    let guard = json!({"dirty":dirty,"retained":expected.public,"removed":removed});
    let fingerprint = digest(&request, &original, &guard, &plan.report);
    ensure!(
        original["geometry_version"] == x.c.text("ModelGeometryVersion")?
            && id(x.d)? == spec.document_id
            && !x.d.flag("RequiresUpdate")?,
        "Document changed while reading repair inputs"
    );
    let report = json!({"request":request,"original":original,"proposed":plan.report,"fingerprint":fingerprint,
        "can_apply":blockers.is_empty(),"blockers":blockers,"dependents":expected.entries("dependents"),
        "feature_count":expected.count("features"),"dimensions":expected.entries("dimensions"),
        "scope":"One part sketch. Verify original segments, retained points, dimensions, geometric constraints, direct dependents and part feature health after recompute. External documents and face topology are outside this check."});
    Ok(Preview {
        original: native,
        expected,
        plan,
        report,
        dirty,
    })
}

pub fn spatial_repair_plan(a: &Obj, spec: SpatialRepair) -> Result<Value> {
    let d = target(a, &spec.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    Ok(prepare(&Ctx { a, d: &d, c: &c }, &spec)?.report)
}

fn retained_indices(count: usize, pairs: &[[usize; 2]], map: &[usize]) -> Result<Vec<usize>> {
    let dropped = pairs.iter().map(|p| p[1]).collect::<BTreeSet<_>>();
    let out = (1..=count)
        .filter(|i| !dropped.contains(i))
        .collect::<Vec<_>>();
    ensure!(
        count == map.len()
            && dropped.len() == pairs.len()
            && out.iter().enumerate().all(|(j, &i)| map[i - 1] == j + 1),
        "Invalid retained point mapping"
    );
    for &[keep, drop] in pairs {
        ensure!(
            !dropped.contains(&keep) && index(map, keep)? == index(map, drop)?,
            "Invalid merge mapping"
        );
    }
    Ok(out)
}

impl PathObjects {
    fn verify_inventory(&self, current: &Self) -> Result<()> {
        ensure!(
            self.sketch.same(&current.sketch)?,
            "Original sketch was replaced"
        );
        for (label, expected, actual) in [
            ("point", &self.points, &current.points),
            ("line", &self.lines, &current.lines),
            ("circular curve", &self.curves, &current.curves),
            ("ellipse", &self.ellipses, &current.ellipses),
            ("control spline", &self.splines, &current.splines),
            ("fit spline", &self.fits, &current.fits),
        ] {
            ensure!(expected.len() == actual.len(), "Unexpected {label} count");
            let mut ids = actual
                .iter()
                .map(|o| Ok(o.identity()?.as_raw() as usize))
                .collect::<Result<HashSet<_>>>()?;
            for o in expected {
                ensure!(
                    ids.remove(&(o.identity()?.as_raw() as usize)),
                    "Original {label} identity was lost"
                );
            }
        }
        Ok(())
    }
    fn verify_shape(&self, net: &SpatialNetwork) -> Result<()> {
        ensure!(
            self.points.len() == net.points_mm.len() && self.lines.len() == net.lines.len(),
            "Geometry count changed"
        );
        for (i, (o, &p)) in self.points.iter().zip(&net.points_mm).enumerate() {
            ensure!(
                distance(xyz(&o.obj("Geometry")?)?, p) <= 1e-5,
                "Retained point {} moved",
                i + 1
            );
        }
        for (i, (o, &ids)) in self.lines.iter().zip(&net.lines).enumerate() {
            ensure!(
                pair(o, &self.points, "StartSketchPoint", "EndSketchPoint")? == ids,
                "Line {} no longer uses its expected endpoints",
                i + 1
            );
        }
        ensure!(
            self.read_splines()? == net.splines(),
            "Spline control order, closure or construction status changed"
        );
        spline_spec::verify_fits(&self.read_fits()?, net.fits(), true)?;
        self.verify_curves(net)?;
        self.verify_ellipses(net)?;
        Ok(())
    }
}

impl Preview {
    fn apply(&self, x: &Ctx<'_>, spec: &SpatialRepair) -> Result<Value> {
        let expected = &self.plan.network;
        let solution = expected.solve()?;
        let retained = retained_indices(
            self.original.points.len(),
            spec.pairs(),
            &self.plan.point_map,
        )?;
        let mut aligned = self.original.clone();
        aligned.points = retained
            .iter()
            .map(|&i| self.original.points[i - 1].clone())
            .collect();
        for &[keep, drop] in spec.pairs() {
            let anchor = index(&self.original.points, keep)?;
            let free = index(&self.original.points, drop)?;
            free.call("ConnectTo", vec![anchor.as_arg()])
                .with_context(|| format!("Merge point {drop} into {keep}"))?;
        }
        aligned.sketch.call("Solve", vec![])?;
        aligned.verify_inventory(&PathObjects::read(aligned.sketch.clone())?)?;
        aligned.verify_shape(expected)?;
        aligned.apply(
            x,
            expected,
            &solution,
            self.plan.added.iter().copied(),
            None,
            false,
        )?;
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
            "Downstream recompute failed"
        );
        let after = capture(x, &spec.path)?;
        ensure!(after.healthy, "Rebuilt sketch or entities are unhealthy");
        aligned.verify_inventory(&after.native)?;
        aligned.verify_shape(expected)?;
        let current = Record::read(x, &aligned, None, &BTreeSet::new())?;
        self.expected.verify(&current, &self.plan.added)?;
        let checked = after.network.solve()?;
        ensure!(
            checked.dependent.is_empty() && checked.dof == solution.dof,
            "Rebuilt sketch mobility differs from the preview"
        );
        let map = self
            .plan
            .point_map
            .iter()
            .map(|&i| locate(&after.native.points, index(&aligned.points, i)?))
            .collect::<Result<Vec<_>>>()?;
        ensure!(
            !x.d.flag("RequiresUpdate")?
                && id(&active(x.a)?)? == spec.document_id
                && after.report["geometry_version"] == x.c.text("ModelGeometryVersion")?,
            "Document changed during repair verification"
        );
        Ok(
            json!({"path":spec.path,"point_map":map,"merges":spec.pairs(),"added_constraints":self.plan.added,
            "degrees_of_freedom":checked.dof,"dimensions_preserved":current.count("dimensions"),
            "constraints_preserved":self.expected.count("constraints"),"dependents_preserved":current.count("dependents"),
            "features_checked":current.count("features"),"network":after.network.snapshot()}),
        )
    }
}

// Keep the trial and commit body identical. Roll back even when verification or End fails.
// Never return a successful trial unless the original state has been verified again.
fn run_edit(
    commit: bool,
    edit: impl FnOnce() -> Result<Value>,
    end: impl FnOnce() -> Result<()>,
    abort: impl FnOnce() -> Result<()>,
    verify_restored: impl FnOnce() -> Result<()>,
) -> Result<Value> {
    let outcome = edit().and_then(|v| {
        if commit {
            end()?;
        }
        Ok(v)
    });
    if commit && let Ok(result) = outcome {
        return Ok(json!({"committed":true,"result":result}));
    }
    let reason = outcome
        .as_ref()
        .err()
        .map(|e| format!("{e:#}"))
        .unwrap_or_else(|| "trial completed".into());
    abort().with_context(|| {
        format!("Repair rollback failed after {reason}. Inspect the active part before continuing")
    })?;
    verify_restored().with_context(||format!("Could not confirm restoration after {reason}. Inspect the active part before continuing"))?;
    match outcome {
        Ok(result) => {
            Ok(json!({"committed":false,"fits":true,"rollback_verified":true,"result":result}))
        }
        Err(e) if !commit => Ok(
            json!({"committed":false,"fits":false,"rollback_verified":true,"error":format!("{e:#}")}),
        ),
        Err(e) => Err(e.context("Repair aborted. Restoration verified")),
    }
}

pub fn repair_spatial_path(a: &Obj, p: ApplySpatialRepair) -> Result<Value> {
    let spec = &p.repair;
    let d = target(a, &spec.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let tm = a.obj("TransactionManager")?;
    ensure!(
        d.flag("IsModifiable")? && tm.pending_transaction()?.is_none(),
        "Use an idle editable part"
    );
    let before = prepare(&x, spec)?;
    ensure!(
        before.report["fingerprint"] == p.fingerprint,
        "Stale repair plan. Repeat inventor_spatial_repair_plan"
    );
    ensure!(
        before.report["can_apply"] == true,
        "Repair cannot be applied. Check the plan blockers"
    );
    let commit = p.commit.unwrap_or(false);
    let tx = tm.make(
        "StartTransaction",
        vec![d.as_arg(), "MCP repair 3D path".into()],
    )?;
    let mut response = run_edit(
        commit,
        || before.apply(&x, spec),
        || {
            tx.call("End", vec![])?;
            Ok(())
        },
        || {
            tx.call("Abort", vec![])?;
            Ok(())
        },
        || {
            ensure!(
                tm.pending_transaction()?.is_none()
                    && id(&active(a)?)? == spec.document_id
                    && !d.flag("RequiresUpdate")?
                    && d.flag("Dirty")? == before.dirty,
                "Part state changed after rollback"
            );
            let restored = prepare(&x, spec)?;
            ensure!(
                restored.report["fingerprint"] == p.fingerprint,
                "Restored sketch or dependents differ from the original plan"
            );
            Ok(())
        },
    )?;
    if commit {
        response["document"] =
            summary(&d).context("Repair committed but inspection failed. Do not repeat.")?;
    }
    Ok(response)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    #[test]
    fn repair_transactions() {
        for (commit, fail, expected) in [
            (false, "", "edit,abort,verify"),
            (false, "edit", "edit,abort,verify"),
            (true, "", "edit,end"),
            (true, "edit", "edit,abort,verify"),
            (true, "end", "edit,end,abort,verify"),
            (false, "abort", "edit,abort"),
            (false, "verify", "edit,abort,verify"),
        ] {
            let events = RefCell::new(vec![]);
            let step = |label: &'static str| -> Result<()> {
                events.borrow_mut().push(label);
                ensure!(fail != label, "simulated failure");
                Ok(())
            };
            let r = run_edit(
                commit,
                || {
                    step("edit")?;
                    Ok(json!({"preserved":2}))
                },
                || step("end"),
                || step("abort"),
                || step("verify"),
            );
            assert_eq!(events.into_inner().join(","), expected);
            if fail.is_empty() || (!commit && fail == "edit") {
                let result = r.unwrap();
                assert_eq!(result["committed"], commit);
                if !commit {
                    assert_eq!(result["rollback_verified"], true);
                    assert_eq!(result["fits"], fail.is_empty());
                }
            } else {
                assert!(r.is_err());
            }
        }
    }
    #[test]
    fn remap_repair_points() -> Result<()> {
        let m = [1, 1, 2, 3, 3, 4];
        assert_eq!(retained_indices(6, &[[2, 1], [4, 5]], &m)?, [2, 3, 4, 6]);
        assert!(retained_indices(6, &[[2, 1], [4, 5]], &[1, 2, 2, 3, 3, 4]).is_err());
        assert!(retained_indices(6, &[[2, 1], [1, 5]], &m).is_err());
        for (rule, expected) in [
            (
                OnCurve { point: 4, curve: 6 },
                OnCurve { point: 3, curve: 6 },
            ),
            (
                OnEllipse {
                    point: 5,
                    ellipse: 4,
                },
                OnEllipse {
                    point: 3,
                    ellipse: 4,
                },
            ),
            (
                Midpoint { point: 3, line: 4 },
                Midpoint { point: 2, line: 4 },
            ),
            (OnLine { point: 6, line: 2 }, OnLine { point: 4, line: 2 }),
            (Distance { points: [3, 6] }, Distance { points: [2, 4] }),
            (DistanceX { point: 2 }, DistanceX { point: 1 }),
            (DistanceY { point: 4 }, DistanceY { point: 3 }),
            (DistanceZ { point: 6 }, DistanceZ { point: 4 }),
            (Ground { point: 3 }, Ground { point: 2 }),
            (
                TangentEllipse {
                    line: 2,
                    ellipse: 4,
                },
                TangentEllipse {
                    line: 2,
                    ellipse: 4,
                },
            ),
        ] {
            assert_eq!(rule.remap_points(&m)?, expected);
        }
        assert!(Ground { point: 0 }.remap_points(&m).is_err());
        Ok(())
    }
    #[test]
    fn repair_fingerprint() {
        let request =
            json!({"document_id":"one","path":"Bend","merge_points":[[4,2]],"max_gap_mm":0.03});
        let old = json!({"geometry_version":"a","points_mm":[[1,2,3]]});
        let saved = json!({"driving":"a+2 mm","dependents":["Swept"]});
        let plan = json!({"point_map":[1,3,2,3]});
        let hash = digest(&request, &old, &saved, &plan);
        assert_eq!(hash.len(), 64);
        for (key, value) in [
            ("path", json!("Other")),
            ("merge_points", json!([[2, 4]])),
            ("document_id", json!("two")),
            ("constrain_tangencies", json!(true)),
            ("max_gap_mm", json!(0.04)),
        ] {
            let mut changed = request.clone();
            changed[key] = value;
            assert_ne!(hash, digest(&changed, &old, &saved, &plan));
        }
        assert_ne!(
            hash,
            digest(&request, &json!({"geometry_version":"b"}), &saved, &plan)
        );
        assert_ne!(
            hash,
            digest(
                &request,
                &old,
                &json!({"driving":"b","dependents":["Swept"]}),
                &plan
            )
        );
        assert_ne!(hash, digest(&request, &old, &saved, &json!({})));
    }
    #[test]
    fn verify_repair_bindings() -> Result<()> {
        let sample = || {
            let mut state = Record::default();
            for (group, data) in [
                ("features", json!({"health":11778,"suppressed":false})),
                (
                    "dimensions",
                    json!({"name":"Size","expression":"30 mm","rule":{"kind":"length","line":1}}),
                ),
                ("points", json!({"associative_id":33,"reference":true})),
                ("constraints", json!({"rule":{"kind":"ground","point":1}})),
                ("dependents", json!({"name":"RodSweep"})),
            ] {
                state.rows.insert((group, 1), data);
            }
            state.links.insert(1, 10);
            state
        };
        let old = sample();
        let mut now = sample();
        let additional = Collinear { lines: [2, 1] };
        now.rows
            .insert(("constraints", 2), json!({"rule":Collinear{lines:[1,2]}}));
        old.verify(&now, &[additional])?;
        assert!(old.verify(&now, &[]).is_err());
        assert!(old.verify(&now, &[Parallel { lines: [1, 2] }]).is_err());
        for key in old.rows.keys() {
            let mut changed = sample();
            let value = changed.rows.remove(key).unwrap();
            changed.rows.insert((key.0, 3), value);
            assert!(old.verify(&changed, &[]).is_err());
        }
        for (group, key, bad) in [
            ("dimensions", "expression", json!("31 mm")),
            ("dimensions", "rule", json!({"kind":"length","line":2})),
            ("features", "health", json!(11781)),
            ("points", "reference", json!(false)),
        ] {
            let mut changed = sample();
            changed.rows.get_mut(&(group, 1)).unwrap()[key] = bad;
            assert!(old.verify(&changed, &[]).is_err());
        }
        now.links.insert(1, 12);
        assert!(old.verify(&now, &[additional]).is_err());
        Ok(())
    }
}
