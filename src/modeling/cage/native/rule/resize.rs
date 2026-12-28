//! Retain the original rule and its exclusion list by editing the feature's
//! own dimension. Never replace a rule with an ordinary edge set.
use super::*;

request!(RadiusChange {
    /// Exact dimension name and its reference_hash from this rule's inspection.
    parameter: String,
    parameter_hash: String,
    expected_radius_mm: f64,
    radius_mm: f64,
    /// False runs the complete edit on a private copy. True repeats it on the active IPT after that trial succeeds.
    #[serde(default)]
    commit: bool
});

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-7_f64.max(b.abs() * 1e-9)
}

fn literal_mm(expression: &str) -> Option<f64> {
    let x = expression.trim().strip_suffix("mm")?.trim();
    if x.is_empty() || !x.bytes().all(|b| b.is_ascii_digit() || b == b'.') {
        return None;
    }
    x.parse::<f64>().ok().filter(|v| v.is_finite() && *v > 0.)
}

impl RadiusChange {
    fn check(&self, state: &Value, radius: f64) -> Result<()> {
        let [p] = state["parameters"]
            .as_array()
            .context("Missing dimensions")?
            .as_slice()
        else {
            bail!("Use a single-radius rule fillet")
        };
        ensure!(
            p["parameter_type"] == 11521
                && p["name"] == self.parameter
                && p["reference_hash"] == self.parameter_hash
                && p["driven_by_count"] == 0
                && p["dependents_count"] == 0
                && p["units"] == "mm"
                && p["expression"]
                    .as_str()
                    .and_then(literal_mm)
                    .is_some_and(|r| close(r, radius))
                && p["model_value_mm"]
                    .as_f64()
                    .is_some_and(|r| close(r, radius))
                && p["value_db"]
                    .as_f64()
                    .is_some_and(|v| close(v * 10., radius)),
            "Need the original independent literal millimeter dimension and expected radius"
        );
        let faces = state["faces"].as_array().context("Missing rule output")?;
        ensure!(
            state["affected_body_count"] == 1
                && !faces.is_empty()
                && faces
                    .iter()
                    .all(|f| f["radius_mm"].as_f64().is_some_and(|r| close(r, radius))),
            "Every remaining face must exhibit the specified radius"
        );
        Ok(())
    }
    pub(super) fn run(&self, x: &Ctx<'_>, q: &RuleInspection, original: &Value) -> Result<Value> {
        ensure!(
            q.kind == NativeFilletKind::RuleFillet
                && q.reference_hash.is_some()
                && q.expected_fingerprint.is_some(),
            "Require a native rule fillet, its reference_hash and expected_fingerprint"
        );
        ensure!(
            (0.0001..=100000.).contains(&self.radius_mm)
                && !close(self.radius_mm, self.expected_radius_mm),
            "Supply a different finite radius within 0.0001..100000 mm"
        );
        ensure!(
            parameters::watch_idle(x)?
                && x.c.obj("ModelStates")?.int("Count")? == 1
                && x.d.obj("ReferencingDocuments")?.int("Count")? == 0,
            "Use an idle, independent single-state IPT"
        );
        self.check(original, self.expected_radius_mm)?;
        let lookup = |ctx: &Ctx<'_>| -> Result<_> {
            let f = ctx
                .features()?
                .obj("RuleFilletFeatures")?
                .item(q.name.as_str())?;
            let p = f.obj("Parameters")?.item(1)?;
            ensure!(
                identity(&f)? == original["reference_hash"] && identity(&p)? == self.parameter_hash,
                "Rule or dimension identity changed"
            );
            Ok((f, p))
        };
        let (feature, param) = lookup(x)?;
        let out = verified_trial(x, "MCP resize native rule fillet", self.commit, |ctx| {
            let current = ctx.d.same(x.d)?;
            let before = inspect_rule(ctx.d, ctx.c, q, current)?;
            self.check(&before, self.expected_radius_mm)?;
            ensure!(
                before["surface_counts"] == original["surface_counts"],
                "Rule result changed before trial"
            );
            let (f, p) = lookup(ctx)?;
            if current {
                ensure!(
                    feature.same(&f)? && param.same(&p)?,
                    "Rule or dimension replaced after trial"
                );
            }
            p.set("Value", self.radius_mm / 10.)?;
            ensure!(
                bool::try_from(&ctx.d.call("Update2", vec![false.into()])?)?
                    && !ctx.d.flag("RequiresUpdate")?,
                "Could not recompute rule"
            );
            let after = inspect_rule(ctx.d, ctx.c, q, false)?;
            let body_no = i32::try_from(
                after["faces"][0]["body"]
                    .as_u64()
                    .context("Missing rule body")?,
            )?;
            let body = ctx.c.obj("SurfaceBodies")?.item(body_no)?;
            ensure!(
                body.flag("IsSolid")?
                    && bool::try_from(
                        &body.call("IsEntityValid", vec![crate::com::missing(), 7.into()])?
                    )?,
                "Invalid resulting solid"
            );
            self.check(&after, self.radius_mm)?;
            let (f2, p2) = lookup(ctx)?;
            ensure!(
                f.same(&f2)? && p.same(&p2)? && before["surface_counts"] == after["surface_counts"],
                "Rule identity or fillet topology changed"
            );
            Ok(
                json!({"before":before,"after":after,"retained_rule":true,"scope":"Edited one existing rule dimension. Rule selection and exclusions are left to the native feature."}),
            )
        })?;
        if !self.commit {
            let now = inspect_rule(x.d, x.c, q, true)?;
            ensure!(
                original["fingerprint"] == now["fingerprint"],
                "Source rule changed during preview"
            );
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn disallow_replacing_formula_or_units() {
        assert_eq!(literal_mm("1.50000000 mm"), Some(1.5));
        assert_eq!(literal_mm("1 mm"), Some(1.0));
        for expr in [
            "2 cm", "2 mm / 2", "a + 2 mm", "0 mm", "NaN mm", "1.2.3 mm", "1 + 1 mm", "(1) mm",
        ] {
            assert_eq!(literal_mm(expr), None);
        }
    }
    #[test]
    fn require_entire_unchanged_single_dimension() {
        let change = RadiusChange {
            parameter: "d4".into(),
            parameter_hash: "key".into(),
            expected_radius_mm: 1.,
            radius_mm: 1.5,
            commit: false,
        };
        let valid = json!({"parameters":[{"parameter_type":11521,"name":"d4","reference_hash":"key","driven_by_count":0,"dependents_count":0,"units":"mm","expression":"1 mm","model_value_mm":1,"value_db":0.1}],"faces":[{"radius_mm":1}],"affected_body_count":1});
        change.check(&valid, 1.).unwrap();
        for (key, value) in [
            ("expression", json!("d1 + 0 mm")),
            ("dependents_count", json!(1)),
            ("reference_hash", json!("other")),
            ("value_db", json!(0.3)),
        ] {
            let mut bad = valid.clone();
            bad["parameters"][0][key] = value;
            assert!(change.check(&bad, 1.).is_err());
        }
        let mut mixed = valid;
        mixed["faces"] = json!([{"radius_mm":1},{"radius_mm":2}]);
        assert!(change.check(&mixed, 1.).is_err());
    }
}
