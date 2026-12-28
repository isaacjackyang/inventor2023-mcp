//! Resize existing plastic features through their own model parameters.
use super::*;

request!(PlasticChange {
    /// From specialized.inspect, before the change.
    expected_fingerprint:String,
    /// 1..16 literal dimensions or all readers of a supported local length.
    dimensions:Vec<PlasticDimension>,
    /// Default false. Always trial on an isolated copy before changing the source.
    #[serde(default)]
    commit:bool
});
request!(PlasticDimension {
    name: String,
    reference_hash: String,
    expected_expression: String,
    /// Exactly mm or deg, matching the current parameter.
    units: String,
    /// New value in the stated units.
    value: f64,
    /// For linked mm, supply driver.reference_hash of the literal root. Include all terminal reader_hashes. The intermediate formulas in driver.via are preserved.
    driver_hash: Option<String>
});

pub(super) fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9_f64.max(b.abs() * 1e-9)
}
impl PlasticDimension {
    fn db(&self, v: f64) -> Result<f64> {
        Ok(match self.units.as_str() {
            "mm" if (0.0..=100000.).contains(&v) => v / 10.,
            "deg" if (-360.0..=360.).contains(&v) => v.to_radians(),
            _ => bail!("Expected a bounded literal length (mm) or angle (deg)"),
        })
    }
    fn validate(&self, p: &Value, after: bool) -> Result<()> {
        if self.driver_hash.is_some() {
            return drivers::solved(self, p, after).map(|_| ());
        }
        let expr = p["expression"].as_str().context("No expression")?;
        let raw = expr
            .trim()
            .strip_suffix(&self.units)
            .context("Wrong dimension unit")?
            .trim();
        ensure!(
            !raw.is_empty()
                && raw
                    .trim_start_matches('-')
                    .bytes()
                    .all(|c| c.is_ascii_digit() || c == b'.'),
            "Literal dimensions only"
        );
        let db = self.db(raw.parse()?)?;
        let target = self.db(self.value)?;
        ensure!(
            p["name"] == self.name
                && p["reference_hash"] == self.reference_hash
                && p["parameter_type"] == 11521
                && p["units"] == self.units
                && p["driven_by_count"] == 0
                && p["dependents_count"] == 0
                && ["value_db", "model_value_db"]
                    .iter()
                    .all(|k| p[*k].as_f64().is_some_and(|v| close(v, db)))
                && if after {
                    close(db, target)
                } else {
                    expr == self.expected_expression && !close(db, target)
                },
            "Expected the exact independent literal dimension and a different value"
        );
        Ok(())
    }
}
fn volume(ctx: &Ctx<'_>) -> Result<f64> {
    let bodies = ctx.c.obj("SurfaceBodies")?;
    ensure!(bodies.int("Count")? == 1, "Require a single body");
    let body = bodies.item(1)?;
    ensure!(
        body.flag("IsSolid")?
            && bool::try_from(&body.call("IsEntityValid", vec![crate::com::missing(), 7.into()])?)?,
        "Require a valid solid"
    );
    let v = body.precise_volume_cm3()? * 1000.;
    ensure!(v.is_finite() && v > 0., "Invalid solid volume");
    Ok(v)
}
impl PlasticChange {
    fn plan(&self, state: &Value) -> Result<BTreeMap<usize, &PlasticDimension>> {
        let params = state["parameters"]
            .as_array()
            .context("No feature parameters")?;
        let mut plan = BTreeMap::new();
        ensure!(
            (1..=16).contains(&self.dimensions.len()),
            "Change 1..16 dimensions"
        );
        for d in &self.dimensions {
            let i = params
                .iter()
                .position(|p| p["name"] == d.name)
                .context("Missing plastic dimension")?;
            d.validate(&params[i], false)?;
            ensure!(plan.insert(i, d).is_none(), "Repeated dimension");
        }
        Ok(plan)
    }
    pub(super) fn run(
        &self,
        x: &Ctx<'_>,
        spec: &Specialized,
        q: &Node,
        original: &Value,
    ) -> Result<Value> {
        ensure!(
            spec.kind != Family::Freeform
                && original["fingerprint"] == self.expected_fingerprint
                && original["remaining_faces"].as_i64().is_some_and(|v| v > 0),
            "Use a visible plastic feature with a fresh fingerprint"
        );
        let plan = self.plan(original)?;
        let inputs = drivers::plan(
            original["parameters"]
                .as_array()
                .context("Missing parameters")?,
            &plan,
        )?;
        let lookup = |ctx: &Ctx<'_>| {
            ctx.features()?
                .obj(spec.kind.collection())?
                .item(q.name.as_str())
        };
        let feature = lookup(x)?;
        let out = verified_trial(x, "MCP resize plastic feature", self.commit, |ctx| {
            let live = ctx.d.same(x.d)?;
            let read = || {
                spec.inspect(
                    ctx,
                    &Node {
                        name: q.name.clone(),
                        reference_hash: q.reference_hash.clone(),
                        geometry_version: ctx.c.text("ModelGeometryVersion")?,
                        change: None,
                        probes_mm: None,
                    },
                )
            };
            let before = read()?;
            let f = lookup(ctx)?;
            ensure!(
                before["parameters"] == original["parameters"]
                    && before["surface_counts"] == original["surface_counts"]
                    && (!live
                        || (feature.same(&f)? && before["fingerprint"] == original["fingerprint"])),
                "Feature changed before application"
            );
            let v0 = volume(ctx)?;
            let params = f.obj("Parameters")?;
            let mut refs = Vec::new();
            for (&i, d) in &plan {
                let p = params.item(i as i32 + 1)?;
                ensure!(
                    p.text("Name")? == d.name && identity(&p)? == d.reference_hash,
                    "Parameter order changed"
                );
                if d.driver_hash.is_none() {
                    p.set("Value", d.db(d.value)?)?;
                }
                refs.push((i, p));
            }
            let driver_refs = drivers::write(ctx, &inputs)?;
            ensure!(
                bool::try_from(&ctx.d.call("Update2", vec![false.into()])?)?,
                "Plastic feature recompute failed"
            );
            let after = read()?;
            let v1 = volume(ctx)?;
            drivers::confirm(ctx, driver_refs)?;
            ensure!(
                f.same(&lookup(ctx)?)?
                    && before["surface_counts"] == after["surface_counts"]
                    && before["parameters"].as_array().map(Vec::len)
                        == after["parameters"].as_array().map(Vec::len)
                    && !close(v0, v1),
                "Feature identity, face counts or volume check failed"
            );
            for (i, p) in before["parameters"]
                .as_array()
                .context("No dimensions")?
                .iter()
                .enumerate()
            {
                let updated = &after["parameters"][i];
                if let Some(d) = plan.get(&i) {
                    d.validate(updated, true)?;
                    if d.driver_hash.is_some() {
                        drivers::verify_route(&p["driver"], &updated["driver"])?;
                        for field in ["name", "reader_hashes", "reference_hash"] {
                            ensure!(
                                p["driver"][field] == updated["driver"][field],
                                "Driver dependencies changed"
                            );
                        }
                    }
                } else {
                    ensure!(p == updated, "An unrequested parameter changed");
                }
            }
            for (i, p) in refs {
                ensure!(
                    p.same(&f.obj("Parameters")?.item(i as i32 + 1)?)?,
                    "Dimension replaced"
                );
            }
            Ok(
                json!({"before":before,"after":after,"volume_before_mm3":v0,"volume_after_mm3":v1,"committed":live,"saved":false}),
            )
        })?;
        if !self.commit {
            ensure!(
                spec.inspect(x, q)?["fingerprint"] == original["fingerprint"]
                    && !x.d.flag("Dirty")?,
                "Source changed during preview"
            );
        }
        Ok(out)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rejects_formulas_and_repeated_or_linked_dimensions() {
        let mut edit:PlasticChange=serde_json::from_value(json!({"expected_fingerprint":"x","dimensions":[{"name":"d5","reference_hash":"q","expected_expression":"8 mm","units":"mm","value":10}]})).unwrap();
        let mut data = json!({"parameters":[{"name":"d5","reference_hash":"q","expression":"8 mm","units":"mm","value_db":0.8,"model_value_db":0.8,"driven_by_count":0,"dependents_count":0,"parameter_type":11521}]});
        assert!(edit.plan(&data).is_ok() && !edit.commit);
        data["parameters"][0]["dependents_count"] = json!(1);
        assert!(edit.plan(&data).is_err());
        data["parameters"][0]["dependents_count"] = json!(0);
        data["parameters"][0]["expression"] = json!("4 * 2 mm");
        edit.dimensions[0].expected_expression = "4 * 2 mm".into();
        assert!(edit.plan(&data).is_err());
    }
}
