use super::*;
#[path = "native_watch.rs"]
mod native_watch;
pub use native_watch::{RuleWatch, watch_rule_fillet};
const STORE: &str = "Inventor2023McpRuleV1";

request!(#[derive(Serialize)] Record{rule:FilletRule,baseline:Vec<RuleStamp>});
request!(RuleStored {
    document_id: String,
    name: String
});
request!(RuleRefresh{
 document_id:String,geometry_version:String,name:String,
 /// Omit to rerun the stored rule. Body and feature name cannot change.
 replacement:Option<FilletRule>
});
request!(RuleReplace {
    review: RuleRefresh,
    fingerprint: String
});

fn update(x: &Ctx<'_>) -> Result<()> {
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?,
        "Inventor update failed"
    );
    Ok(())
}
fn write_rule(f: &Obj, rule: &FilletRule, baseline: &[RuleStamp]) -> Result<()> {
    let data = serde_json::to_vec(&json!({"rule":rule,"baseline":baseline}))?;
    record::write(f, STORE, &data)?;
    let actual = stored(f)?;
    ensure!(
        digest(&actual.rule)? == digest(rule)? && actual.baseline == baseline,
        "Rule readback mismatch"
    );
    Ok(())
}
fn stored(f: &Obj) -> Result<Record> {
    let bytes =
        record::read(f, STORE).context("Choose a fillet created by inventor_rule_fillet")?;
    let data: Record = serde_json::from_slice(&bytes)?;
    data.rule.validate()?;
    validate_stamps(&data.baseline)?;
    ensure!(
        !data.baseline.is_empty() && data.rule.name == f.text("Name")?,
        "Rule metadata or feature name changed"
    );
    Ok(data)
}
fn named(c: &Obj, name: &str) -> Result<Obj> {
    check::label(name)?;
    c.obj("Features")?.obj("FilletFeatures")?.item(name)
}
pub fn rule_fillet_saved(a: &Obj, p: RuleStored) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let f = named(&c, &p.name)?;
    let record = stored(&f)?;
    let native_sets=(||->Result<Vec<Value>>{
        ensure!(!f.flag("Suppressed")?,"Suppressed fillet");
        let def=f.obj("FilletDefinition")?;
        let n=def.int("EdgeSetCount")?;
        ensure!((1..=128).contains(&n),"No readable constant radius sets");
        (1..=n).map(|i|{
            let set=def.indexed("EdgeSetItem",i)?;
            let side=match (set.flag("AllRounds")?,set.flag("AllFillets")?){
                (true,false)=>"convex",
                (false,true)=>"concave",
                (false,false)=>"explicit",
                _=>bail!("Conflicting propagation flags")
            };
            let r=set.obj("Radius")?.number("Value")?*10.;
            ensure!(r.is_finite()&&r>0.,"Invalid native radius");
            Ok(json!({"group":i,"selection":side,"radius_mm":r,"reported_edges":set.obj("Edges").and_then(|o|o.int("Count")).ok()}))
        }).collect()
    })().ok();
    Ok(
        json!({"geometry_version":c.text("ModelGeometryVersion")?,"binding_sha256":native_watch::binding(&f,&record)?,"record":record,"native_sets":native_sets,"health":f.int("HealthStatus")?,"suppressed":f.flag("Suppressed")?,"scope":"Selection at the last MCP build. Use rule_fillet_review to re-evaluate upstream geometry."}),
    )
}
impl FilletRule {
    fn verify(&self, f: &Obj) -> Result<()> {
        ensure!(
            f.text("Name")? == self.name
                && f.int("HealthStatus")? == 11778
                && !f.flag("Suppressed")?
                && !f.flag("AutomaticEdgeChain")?
                && f.flag("PreserveAllFeatures")? == self.preserve.unwrap_or(false)
                && f.flag("SmoothRadiusTransition")?
                    == self.smooth.unwrap_or_else(|| self.whole_side().is_none()),
            "Unexpected fillet definition: name={}, health={}, suppressed={}, chain={}, preserve={}, smooth={}",
            f.text("Name")?,
            f.int("HealthStatus")?,
            f.flag("Suppressed")?,
            f.flag("AutomaticEdgeChain")?,
            f.flag("PreserveAllFeatures")?,
            f.flag("SmoothRadiusTransition")?
        );
        let def = f.obj("FilletDefinition")?;
        ensure!(
            def.int("EdgeSetCount")? as usize == self.groups.len(),
            "Native set count mismatch"
        );
        for (i, g) in self.groups.iter().enumerate() {
            let set = def.indexed("EdgeSetItem", i as i32 + 1)?;
            let mode = self.all_side(i);
            ensure!(
                set.flag("AllRounds")? == (mode == Some(EdgeSide::Convex))
                    && set.flag("AllFillets")? == (mode == Some(EdgeSide::Concave)),
                "Native edge propagation differs in group {}",
                i + 1
            );
            if let Some(k) = g.curvature {
                ensure!(
                    set.int("ContinuityType")? == if k { 61954 } else { 61953 },
                    "Fillet continuity changed"
                );
            }
            let r = set.obj("Radius")?;
            ensure!(
                (10. * r.number("Value")? - g.radius_mm).abs() <= 1e-6,
                "Radius changed in group {}",
                i + 1
            );
        }
        Ok(())
    }
    fn create(&self, x: &Ctx<'_>, r: &Review) -> Result<Value> {
        ensure!(
            r.report["eligible"] == true,
            "Resolve rule conflicts before creating a fillet"
        );
        let body = x.body(self.body)?;
        let before = body.volume_cm3()? * 1000.;
        let all = x.features()?.obj("FilletFeatures")?;
        let count = all.int("Count")?;
        let f = if let Some(side) = self.whole_side() {
            // In 2023 AddConstantRadiusEdgeSet snapshots the current edges.
            // AddSimple requires its dedicated flags and has no smooth option.
            // No seeds: a later feature rebuild must discover the edges anew.
            let edges = body.obj(side.collection().context("Missing edge side")?)?;
            ensure!(
                edges.int("Count")? as usize == r.groups[0].len()
                    && x.c.obj("SurfaceBodies")?.int("Count")? == 1,
                "Whole-side propagation requires one verified solid"
            );
            let empty =
                x.a.obj("TransientObjects")?
                    .make("CreateEdgeCollection", vec![])?;
            all.make(
                "AddSimple",
                vec![
                    empty.as_arg(),
                    (self.groups[0].radius_mm / 10.).into(),
                    (side == EdgeSide::Concave).into(),
                    (side == EdgeSide::Convex).into(),
                    false.into(),
                    false.into(),
                    true.into(),
                    self.preserve.unwrap_or(false).into(),
                ],
            )?
        } else {
            let def = all.make("CreateFilletDefinition", vec![])?;
            for (i, g) in self.groups.iter().enumerate() {
                let edges = x.edges(self.body, &r.groups[i])?;
                ensure!(
                    edges.int("Count")? as usize == r.groups[i].len(),
                    "Native edge count changed"
                );
                let set = def.make(
                    "AddConstantRadiusEdgeSet",
                    vec![edges.as_arg(), (g.radius_mm / 10.).into()],
                )?;
                if let Some(v) = g.curvature {
                    set.set("ContinuityType", if v { 61954 } else { 61953 })?;
                }
            }
            all.make(
                "Add",
                vec![
                    def.as_arg(),
                    false.into(),
                    crate::modeling::rounds::native_smooth_argument(self.smooth.unwrap_or(true))
                        .into(),
                    false.into(),
                    true.into(),
                    self.preserve.unwrap_or(false).into(),
                ],
            )?
        };
        f.set("Name", self.name.as_str())?;
        update(x)?;
        ensure!(all.int("Count")? == count + 1, "Unexpected fillet count");
        self.verify(&f)?;
        let after = x.body(self.body)?.volume_cm3()? * 1000.;
        ensure!(
            after > 0. && f.obj("Faces")?.int("Count")? > 0,
            "No fillet faces"
        );
        write_rule(&f, self, &r.baseline)?;
        Ok(
            json!({"feature":self.name,"smooth":f.flag("SmoothRadiusTransition")?,"baseline":r.baseline,"before_mm3":before,"after_mm3":after,"health":11778,"groups":r.report["groups"]}),
        )
    }
}
impl RuleInput {
    pub(in crate::modeling) fn validate(
        &self,
        s: &mut check::Symbols,
        existing: bool,
    ) -> Result<()> {
        self.rule.validate()?;
        if existing {
            let f = self
                .fingerprint
                .as_deref()
                .context("Supply the active rule_fillet_plan fingerprint")?;
            ensure!(
                f.len() == 64 && f.bytes().all(|v| v.is_ascii_hexdigit()),
                "Invalid fingerprint"
            );
        } else {
            ensure!(
                self.fingerprint.is_none() && self.rule.expected_edges.is_some(),
                "New parts require expected_edges and no fingerprint"
            );
        }
        for n in self.rule.owners() {
            s.needs("feature", n)?;
        }
        s.budget += self.rule.selectors().count() + 128;
        s.add("feature", &self.rule.name)
    }
    fn reviewed(&self, x: &Ctx<'_>) -> Result<Review> {
        let r = self
            .rule
            .scan(x, Some(&id(x.d)?), &x.c.text("ModelGeometryVersion")?)?;
        if let Some(fp) = &self.fingerprint {
            ensure!(
                r.report["fingerprint"] == *fp,
                "Stale rule or blocked selection"
            );
        }
        ensure!(
            r.report["eligible"] == true,
            "Rule selection blocked: {}",
            r.report["blocked"]
        );
        Ok(r)
    }
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        self.rule.create(x, &self.reviewed(x)?)
    }
}
request!(RuleTrial {
    document_id: String,
    geometry_version: String,
    rule: FilletRule,
    fingerprint: String
});
pub fn rule_fillet_trial(a: &Obj, p: RuleTrial) -> Result<Value> {
    let p = EditRequest {
        document_id: p.document_id,
        geometry_version: Some(p.geometry_version),
        input: RuleInput {
            rule: p.rule,
            fingerprint: Some(p.fingerprint),
        },
    };
    p.input.validate(&mut check::Symbols::external(), true)?;
    let version = p
        .geometry_version
        .as_deref()
        .context("Supply geometry_version")?;
    let mut trials = Trials::new(a, &p.document_id, version, p.input.rule.body)?;
    let before = p.input.reviewed(&trials.ctx())?;
    trials.track(
        "Edges",
        &before.baseline.iter().map(|r| r.edge).collect::<Vec<_>>(),
    )?;
    let mut result = Value::Null;
    trials.run(|| {
        result = p.input.rule.create(&trials.ctx(), &before)?;
        Ok(())
    })??;
    p.input.reviewed(&trials.ctx())?;
    Ok(json!({"committed":false,"rollback_verified":true,"result":result}))
}

// Rebuild only this tool's own last feature. Retain every dependent on delete.
// Re-evaluate on the actual pre-fillet body inside the same transaction.
impl RuleRefresh {
    fn check(&self, c: &Obj) -> Result<(Obj, Record)> {
        ensure!(
            c.text("ModelGeometryVersion")? == self.geometry_version,
            "Refresh the current geometry version"
        );
        let f = named(c, &self.name)?;
        let record = stored(&f)?;
        let features = c.obj("Features")?;
        ensure!(
            features.item(features.int("Count")?)?.same(&f)? && !f.flag("IsOwnedByFeature")?,
            "Only the last independent feature may be rebuilt"
        );
        record.rule.verify(&f)?;
        ensure!(
            f.obj("AttributeSets")?.int("Count")? == 1,
            "Feature has additional metadata"
        );
        let drivers = f.obj("Parameters")?;
        for i in 1..=drivers.int("Count")? {
            let parameter = drivers.item(i)?;
            ensure!(
                parameter.obj("DrivenBy")?.int("Count")? == 0
                    && parameter.obj("Dependents")?.int("Count")? == 0,
                "Fillet parameter has dependencies"
            );
        }
        if let Some(other) = &self.replacement {
            other.validate()?;
            ensure!(
                other.name == self.name && other.body == record.rule.body,
                "Keep the original body and name"
            );
        }
        Ok((f, record))
    }
    fn rebuild(&self, x: &Ctx<'_>, fingerprint: Option<&str>) -> Result<Value> {
        ensure!(!x.d.flag("RequiresUpdate")?, "Update the part first");
        let (f, old) = self.check(x.c)?;
        let rule = self.replacement.as_ref().unwrap_or(&old.rule);
        let counts = Trials::counts(x.c)?;
        f.call("Delete", vec![true.into(), true.into(), true.into()])?;
        update(x)?;
        let check = Trials::counts(x.c)?;
        ensure!(
            check[0] + 1 == counts[0] && check[2] == counts[2],
            "Unexpected upstream topology"
        );
        let mut r = rule.scan(x, Some(&self.document_id), &self.geometry_version)?;
        r.report["changes"] = if r.report["eligible"] == true {
            compare(&old.baseline, &r.baseline)?
        } else {
            Value::Null
        };
        r.report
            .as_object_mut()
            .context("Invalid report")?
            .remove("fingerprint");
        let mut report = json!({"review":r.report,"previous":old,"geometry_version":self.geometry_version,"scope":"Replacement creates a new native feature identity. External drawing, assembly and model references may need rebinding."});
        if r.report["eligible"] == true {
            let key = digest(&("replace", &self.document_id, &report))?;
            if let Some(v) = fingerprint {
                ensure!(v == key, "Stale replacement plan");
            }
            report["fingerprint"] = json!(key);
            report["result"] = rule.create(x, &r)?;
            let after = Trials::counts(x.c)?;
            ensure!(
                after[0] == counts[0] && after[2] == counts[2],
                "Feature or body count changed"
            );
        } else {
            ensure!(fingerprint.is_none(), "Rule cannot be rebuilt");
        }
        Ok(report)
    }
}
pub fn rule_fillet_review(a: &Obj, p: RuleRefresh) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let (_, old) = p.check(&c)?;
    let trials = Trials::new(a, &p.document_id, &p.geometry_version, old.rule.body)?;
    let mut result = Value::Null;
    trials.run(|| {
        result = p.rebuild(&trials.ctx(), None)?;
        Ok(())
    })??;
    ensure!(
        digest(&p.check(&trials.c)?.1)? == digest(&old)?,
        "Rule not restored after review"
    );
    result["rollback_verified"] = json!(true);
    result["committed"] = json!(false);
    Ok(result)
}
pub fn rule_fillet_replace(a: &Obj, p: RuleReplace) -> Result<Value> {
    let d = target(a, &p.review.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    transaction(a, &d, "MCP replace rule fillet", || {
        let mut report = p
            .review
            .rebuild(&Ctx { a, d: &d, c: &c }, Some(&p.fingerprint))?;
        report["geometry_version"] = json!(c.text("ModelGeometryVersion")?);
        Ok(report)
    })
}
