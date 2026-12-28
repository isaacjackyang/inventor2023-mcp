//! Snapshot native feature order, identities and input relationships. Compare
//! actual parameter bindings, even if a replacement has the same display name.
use super::*;

#[derive(Serialize, Clone)]
struct Driver {
    key: String,
    name: String,
    expression: String,
    value: f64,
}
#[derive(Serialize, Clone)]
struct Feature {
    name: String,
    key: String,
    kind: i32,
    inputs: Vec<String>,
    parameters: Vec<Driver>,
}

#[derive(Serialize)]
pub(super) struct History(Vec<Feature>);

pub(super) fn volume(x: &Ctx<'_>) -> Result<f64> {
    ensure!(
        x.c.obj("SurfaceBodies")?.int("Count")? == 1,
        "Use one solid body"
    );
    let body = x.body(1)?;
    ensure!(body.flag("IsSolid")?, "Use a solid part");
    let value = body.precise_volume_cm3()? * 1000.;
    ensure!(
        value.is_finite() && value > 0.,
        "Cannot measure solid volume"
    );
    Ok(value)
}

fn sketch_hole_keys(hole: &Obj) -> Result<Vec<String>> {
    let mut keys = vec![key(&hole.obj("Sketch")?)?];
    for p in group(hole, "HoleCenterPoints")? {
        keys.push(key(&p)?);
    }
    ensure!(keys.len() > 1, "Missing hole centers");
    Ok(keys)
}

fn pattern_parent(parent: &Obj, preceding: &[Feature]) -> Result<String> {
    // Some pattern definitions expose an internal kBeyondStopNodeHealth
    // copy. Resolve its consumed inputs, never its potentially stale name.
    if parent.int("Type")? == 83912192 && parent.int("HealthStatus")? == 11785 {
        let native = sketch_hole_keys(parent)?;
        let mut matches = preceding
            .iter()
            .filter(|f| f.kind == 83912192 && f.inputs.get(1..) == Some(native.as_slice()));
        let found = matches.next().context("Unresolved pattern hole seed")?;
        ensure!(matches.next().is_none(), "Ambiguous pattern hole seed");
        Ok(found.key.clone())
    } else {
        key(parent)
    }
}

fn inputs(f: &Obj, kind: i32, preceding: &[Feature]) -> Result<Vec<String>> {
    let mut keys = vec![];
    match kind {
        83912192 => {
            // Only sketch placement has native point keys. Concentric and
            // linear placements keep their own placement type in the audit.
            keys.push(format!("placement:{}", f.int("PlacementType")?));
            if f.obj("PlacementDefinition")?.int("Type")? == 83966720 {
                keys.extend(sketch_hole_keys(f)?);
            }
        }
        83910656 | 83914240 | 83916288 => {
            keys.push(key(&f.obj("Profile")?.obj("Parent")?)?);
        }
        83909632 | 83913216 | 83913728 => {
            for parent in group(f, "ParentFeatures")? {
                keys.push(pattern_parent(&parent, preceding)?);
            }
        }
        _ => (),
    }
    Ok(keys)
}
impl History {
    pub(super) fn read(x: &Ctx<'_>) -> Result<Self> {
        let features = x.features()?;
        let n = features.int("Count")?;
        ensure!((1..=512).contains(&n), "Use 1-512 healthy features");
        let mut rows = vec![];
        let mut keys = HashSet::new();
        for i in 1..=n {
            let f = features.item(i)?;
            let kind = f.int("Type")?;
            let name = f.text("Name")?;
            ensure!(
                f.int("HealthStatus")? == 11778 && !f.flag("Suppressed")?,
                "Unhealthy, suppressed or inactive feature: {name}"
            );
            let id = key(&f)?;
            ensure!(keys.insert(id.clone()), "Duplicate feature key");
            let drivers =
                group(&f, "Parameters").with_context(|| format!("Read dimensions of {name}"))?;
            let mut params = Vec::with_capacity(drivers.len());
            for p in drivers {
                params.push(Driver {
                    key: key(&p)?,
                    name: p.text("Name")?,
                    expression: p.text("Expression")?,
                    value: p.number("Value")?,
                });
            }
            params.sort_by(|a, b| a.key.cmp(&b.key));
            let inputs =
                inputs(&f, kind, &rows).with_context(|| format!("Read dependencies of {name}"))?;
            rows.push(Feature {
                name,
                key: id,
                kind,
                inputs,
                parameters: params,
            });
        }
        Ok(Self(rows))
    }
    pub(super) fn contains(&self, name: &str) -> bool {
        self.0.iter().any(|f| f.name.eq_ignore_ascii_case(name))
    }
    pub(super) fn digest(&self) -> Result<String> {
        Ok(references::hash(&serde_json::to_vec(self)?))
    }
    pub(super) fn check(
        &self,
        after: &Self,
        copied: Option<&str>,
        source: &str,
        driver_id: &str,
    ) -> Result<()> {
        ensure!(
            self.0.len() + usize::from(copied.is_some()) == after.0.len(),
            "Unexpected native feature count"
        );
        if let Some(name) = copied {
            ensure!(
                after.0.last().is_some_and(|f| f.name == name),
                "New feature must follow existing features"
            );
        }
        let mut edited = 0;
        for (original, result) in self.0.iter().zip(&after.0) {
            ensure!(
                original.name == result.name
                    && original.kind == result.kind
                    && original.key == result.key
                    && original.inputs == result.inputs
                    && original.parameters.len() == result.parameters.len(),
                "Existing identity or input changed on {}",
                original.name
            );
            for (old, new) in original.parameters.iter().zip(&result.parameters) {
                ensure!(
                    old.key == new.key && old.name == new.name,
                    "Driver replaced on {}",
                    original.name
                );
                if copied.is_none() && original.name == source && old.key == driver_id {
                    edited += 1;
                } else {
                    ensure!(
                        old.expression == new.expression
                            && (old.value - new.value).abs() <= 1e-10 * (1. + old.value.abs()),
                        "Unrequested change to {} on {}",
                        old.name,
                        original.name
                    );
                }
            }
        }
        ensure!(
            edited == usize::from(copied.is_none()),
            "Selected dimension is not unique in feature history"
        );
        Ok(())
    }
    pub(super) fn summary(&self) -> Value {
        Value::Array(
            self.0
                .iter()
                .map(|r| {
                    json!({"feature":r.name,"key":r.key,
            "type":r.kind,"input_keys":r.inputs,"parameter_count":r.parameters.len()})
                })
                .collect(),
        )
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn row(name: &str) -> Feature {
        Feature {
            name: name.to_owned(),
            key: format!("key-{name}"),
            kind: 1,
            inputs: vec!["parent".to_owned()],
            parameters: vec![Driver {
                key: format!("driver-{name}"),
                name: "d0".into(),
                expression: "2 mm".into(),
                value: 0.2,
            }],
        }
    }
    #[test]
    fn only_requested_driver_may_change() -> Result<()> {
        let before = History(vec![row("Seed"), row("Pattern"), row("Copy")]);
        let mut after = History(before.0.clone());
        let size = &mut after.0[2].parameters[0];
        size.value = 0.3;
        size.expression = "3 mm".into();
        before.check(&after, None, "Copy", "driver-Copy")?;
        after.0[0].parameters[0].expression = "2.0 mm".into();
        assert!(before.check(&after, None, "Copy", "driver-Copy").is_err());
        after.0[0].parameters[0].expression = "2 mm".into();
        after.0[1].inputs[0] = "copy-key".into();
        assert!(before.check(&after, None, "Copy", "driver-Copy").is_err());
        Ok(())
    }
    #[test]
    fn copy_preserves_prior_feature_chain() -> Result<()> {
        let before = History(vec![row("Seed"), row("Pattern")]);
        let mut after = History(before.0.clone());
        after.0.push(row("Copy"));
        before.check(&after, Some("Copy"), "Seed", "driver-Seed")?;
        after.0.swap(0, 1);
        assert!(
            before
                .check(&after, Some("Copy"), "Seed", "driver-Seed")
                .is_err()
        );
        Ok(())
    }
}
