//! Derive a new native finish or bore from the evaluated dimensions of an
//! existing feature. Only a literal, independent length may be resized.
use super::*;
use serde::Serialize;
use sketch_guard::{group, key};
use std::cell::Cell;
mod definition;
mod history;
use definition::Source;
use history::{History, volume};

request!(CopyFeature {
    document_id: String,
    geometry_version: String,
    /// Exact existing feature name, either the original or a previously saved copy.
    feature: String,
    change: CopyChange,
    /// Required to commit. Review the current parameters, remapped inputs and volume first.
    fingerprint: Option<String>,
    #[serde(default)]
    commit: bool
});
#[derive(Deserialize, JsonSchema, Serialize)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum CopyChange {
    /// Reapply the source fillet or chamfer options to distinct current edges of the only solid.
    CopyEdges {
        name: String,
        edges: Vec<i32>,
        /// Omit to copy the current radius or equal chamfer distance as a literal.
        size_mm: Option<f64>,
    },
    /// Copy the drilling direction relative to a fresh sketch on XY, XZ, YZ or a work plane.
    CopyHole {
        name: String,
        plane: String,
        centers_mm: Vec<P2>,
        /// Omit to copy the pilot diameter. Recess and depth settings are preserved.
        diameter_mm: Option<f64>,
    },
    /// Resize the selected feature in place. This changes a radius, chamfer distance or pilot diameter.
    Resize { size_mm: f64 },
}
impl CopyChange {
    fn name(&self) -> Option<&str> {
        match self {
            Self::CopyEdges { name, .. } | Self::CopyHole { name, .. } => Some(name),
            Self::Resize { .. } => None,
        }
    }
    fn size(&self) -> Option<f64> {
        match self {
            Self::CopyEdges { size_mm, .. } => *size_mm,
            Self::CopyHole { diameter_mm, .. } => *diameter_mm,
            Self::Resize { size_mm } => Some(*size_mm),
        }
    }
    fn inputs(&self, x: &Ctx<'_>) -> Result<Value> {
        match self {
            Self::Resize { .. } => Ok(Value::Null),
            Self::CopyHole {
                plane, centers_mm, ..
            } => {
                let work = x.plane(plane)?;
                Ok(json!({"plane_key":key(&work)?,"centers_mm":centers_mm}))
            }
            Self::CopyEdges { edges, .. } => {
                let all = x.body(1)?.obj("Edges")?;
                let mut rows = vec![];
                for &i in edges {
                    let e = all.item(i)?;
                    ensure!(e.obj("Faces")?.int("Count")? == 2, "Use two-sided edges");
                    // The private SaveAs may change transient keys. Check the actual
                    // positions at the reviewed indices before using this selection.
                    let eval = e.obj("Evaluator")?;
                    let points = eval
                        .edge_samples(6)?
                        .into_iter()
                        .map(|point| point.map(|v| (v * 1e7).round() as i64))
                        .collect::<Vec<_>>();
                    rows.push(json!({"index":i,"curve_type":e.int("GeometryType")?,"samples_1e_7_mm":points}));
                }
                Ok(json!(rows))
            }
        }
    }
}

impl CopyFeature {
    fn validate(&self) -> Result<()> {
        check::label(&self.feature)?;
        ensure!(
            !self.document_id.is_empty() && !self.geometry_version.is_empty(),
            "Missing document identity or geometry version"
        );
        if let Some(n) = self.change.name() {
            check::label(n)?;
            ensure!(
                !n.eq_ignore_ascii_case(&self.feature),
                "Choose a new feature name"
            );
        }
        if let Some(v) = self.change.size() {
            positive(v)?;
        }
        match &self.change {
            CopyChange::CopyEdges { edges, .. } => {
                check::indices(edges)?;
                ensure!(edges.len() <= 64, "Use at most 64 target edges");
            }
            CopyChange::CopyHole {
                plane, centers_mm, ..
            } => {
                check::label(plane)?;
                ensure!(
                    (1..=64).contains(&centers_mm.len()),
                    "Use 1-64 hole centers"
                );
                for (i, &[x, y]) in centers_mm.iter().enumerate() {
                    check::coord([x, y])?;
                    ensure!(
                        centers_mm[..i]
                            .iter()
                            .all(|[a, b]| (x - a).hypot(y - b) > 1e-6),
                        "Repeated hole center"
                    );
                }
            }
            CopyChange::Resize { .. } => (),
        }
        if self.commit || self.fingerprint.is_some() {
            let id = self
                .fingerprint
                .as_deref()
                .context("Preview before committing")?;
            ensure!(
                id.len() == 64 && id.bytes().all(|b| b.is_ascii_hexdigit()),
                "Invalid fingerprint"
            );
        }
        Ok(())
    }
    fn review(&self, x: &Ctx<'_>) -> Result<Value> {
        ensure!(
            x.c.text("ModelGeometryVersion")? == self.geometry_version,
            "Stale geometry version"
        );
        let source = Source::read(x, &self.feature)?;
        let size = source.requested(&self.change)?;
        let history = History::read(x)?;
        if let Some(n) = self.change.name() {
            ensure!(
                x.features()?.item(n).is_err() && !history.contains(n),
                "Feature name already in use"
            );
        }
        Ok(json!({
            "document_id":self.document_id,"geometry_version":self.geometry_version,
            "feature":self.feature,"source":source.report()?,
            "change":self.change,"target_size_mm":size,"target_inputs":self.change.inputs(x)?,
            "before_mm3":volume(x)?,"history_digest":history.digest()?
        }))
    }
    fn apply(
        &self,
        x: &Ctx<'_>,
        review: &Value,
        trial: &Cell<Option<f64>>,
        active: bool,
    ) -> Result<Value> {
        let before = History::read(x)?;
        let volume_before = volume(x)?;
        let current = Source::read(x, &self.feature)?;
        let source = current.report()?;
        let source_id = key(&current.feature)?;
        let driver_id = key(&current.param)?;
        let size = current.requested(&self.change)?;
        ensure!(
            source == review["source"]
                && self.change.inputs(x)? == review["target_inputs"]
                && close(
                    volume_before,
                    review["before_mm3"].as_f64().context("Missing volume")?
                ),
            "Preview input or selected geometry changed"
        );
        current.apply(x, &self.change, size)?;
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                && !x.d.flag("RequiresUpdate")?,
            "Feature update failed"
        );
        let original = Source::read(x, &self.feature)?;
        let copied = self.change.name();
        let dest = Source::read(x, copied.unwrap_or(&self.feature))?;
        let result = dest.report()?;
        let after = History::read(x)?;
        before.check(&after, copied, &self.feature, &driver_id)?;
        ensure!(
            result["definition"] == source["definition"] && (dest.size_mm - size).abs() <= 1e-6,
            "Native feature definition or requested size changed"
        );
        if let Some(n) = copied {
            ensure!(
                source == original.report()?
                    && key(&dest.feature)? != source_id
                    && key(&dest.param)? != driver_id,
                "Source changed or copied feature is linked"
            );
            dest.verify_placement(&self.change, &original)?;
            ensure!(dest.feature.text("Name")? == n, "Inventor renamed the copy");
        } else {
            ensure!(
                key(&dest.feature)? == source_id && key(&dest.param)? == driver_id,
                "Resizing replaced the feature or its driver"
            );
        }
        dest.independent()?;
        let volume_after = volume(x)?;
        ensure!(
            (volume_after - volume_before).abs() > 1e-8,
            "No measurable change to the solid"
        );
        if matches!(self.change, CopyChange::CopyHole { .. }) {
            ensure!(volume_after < volume_before, "Hole did not remove material");
        }
        if active {
            ensure!(
                close(trial.get().context("Missing isolated trial")?, volume_after),
                "Edited volume does not match the isolated trial"
            );
        } else {
            trial.set(Some(volume_after));
        }
        Ok(
            json!({"feature":copied.unwrap_or(&self.feature),"copied":copied.is_some(),
            "target":result,"before_mm3":volume_before,"after_mm3":volume_after,
            "volume_change_mm3":volume_after-volume_before,"retained":before.summary(),
            "independent_driver":true,"history_verified":true}),
        )
    }
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-5 + b.abs() * 1e-8
}

pub fn copy_feature(a: &Obj, p: CopyFeature) -> Result<Value> {
    p.validate()?;
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    ensure!(
        c.obj("ModelStates")?.int("Count")? == 1,
        "Choose a single-state part"
    );
    let review = p.review(&x)?;
    let fingerprint = references::hash(&serde_json::to_vec(&review)?);
    ensure!(
        p.fingerprint.as_ref().is_none_or(|s| s == &fingerprint),
        "Stale copy or resize fingerprint"
    );
    let trial = Cell::new(None);
    let mut result = ipt_trial::edit(&x, "MCP feature copy or resize", p.commit, |q| {
        let active = q.d.same(&d)?;
        if active {
            ensure!(
                p.review(q)? == review,
                "Source changed during isolated trial"
            );
        } else {
            Source::check_setbacks_in_trial(q, &p.feature)?;
        }
        p.apply(q, &review, &trial, active)
    })?;
    if !p.commit {
        ensure!(p.review(&x)? == review, "Preview changed source");
    }
    result["reviewed"] = review;
    result["fingerprint"] = json!(fingerprint);
    result["trial_volume_mm3"] = json!(trial.get());
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn parse(change: Value) -> Result<CopyFeature> {
        Ok(serde_json::from_value(
            json!({"document_id":"d","geometry_version":"g","feature":"Seed","change":change}),
        )?)
    }
    #[test]
    fn copy_controls_require_review_distinct_inputs_and_finite_sizes() -> Result<()> {
        let mut p = parse(json!({"action":"copy_edges","name":"New","edges":[1,2]}))?;
        p.validate()?;
        p.commit = true;
        assert!(p.validate().is_err());
        p.fingerprint = Some("a".repeat(64));
        p.validate()?;
        for bad in [
            json!({"action":"copy_edges","name":"seed","edges":[1]}),
            json!({"action":"copy_edges","name":"Copy","edges":[1,1]}),
            json!({"action":"copy_edges","name":"Copy","edges":[0]}),
            json!({"action":"copy_hole","name":"Copy","plane":"XY","centers_mm":[[0,1],[0,1]]}),
            json!({"action":"copy_hole","name":"Copy","plane":"XY","centers_mm":[]}),
            json!({"action":"resize","size_mm":0}),
        ] {
            assert!(parse(bad)?.validate().is_err());
        }
        assert!(parse(json!({"action":"resize","size_mm":2,"name":"Copy"})).is_err());
        Ok(())
    }
}
