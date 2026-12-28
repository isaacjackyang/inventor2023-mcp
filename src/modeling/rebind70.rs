//! Rebind an existing iFeature without replacing the feature or its model parameters.
use super::*;
use crate::com::Dispatch;
use sketch_guard::key;
use std::cell::RefCell;
mod mount;
mod source;
mod state;
use mount::{Mount, ReviewedFaces};
use state::State;

request!(RebindIFeature {
    document_id:String,
    geometry_version:String,
    /// Exact name in the iFeature collection.
    feature:String,
    /// Trusted original IDE path, as recorded on the native feature.
    path:String,
    /// File hash returned by inventor_ifeature_inputs.
    sha256:String,
    /// Select and check the original table member when using a table-driven IDE.
    row:Option<i32>,
    expected_member:Option<String>,
    /// A different parallel work plane or planar face. No extension flag.
    support:Boundary,
    /// Optional explicit sketch origin on the new plane, in model coordinates. The default projects the existing origin.
    origin_mm:Option<P3>,
    /// Review the preview and pass its exact fingerprint before applying changes.
    fingerprint:Option<String>,
    #[serde(default)]
    commit:bool
});

fn valid_hash(s: &str) -> bool {
    s.len() == 64 && s.bytes().all(|v| v.is_ascii_hexdigit())
}
struct Placed {
    feature: Obj,
    sketch: Obj,
    source: Value,
    mount: Mount,
    before: State,
}
fn placed(x: &Ctx<'_>, name: &str) -> Result<(Obj, Obj)> {
    let features = x.features()?.obj("iFeatures")?;
    let n = features.int("Count")?;
    ensure!(
        (1..=512).contains(&n),
        "Expected at least one and at most 512 placed iFeatures"
    );
    let mut selected = None;
    for i in 1..=n {
        let f = features.item(i)?;
        if f.text("Name")? == name {
            ensure!(selected.is_none(), "Ambiguous iFeature name");
            selected = Some(f);
        }
    }
    let f = selected.context("No iFeature with the exact requested name")?;
    ensure!(
        !f.flag("Suppressed")?
            && !f.flag("Adaptive")?
            && !f.flag("Shared")?
            && !f.flag("IsOwnedByFeature")?,
        "Use an active, independent iFeature"
    );
    let sketches = f.obj("Sketches")?;
    ensure!(
        sketches.int("Count")? == 1,
        "Expected a single planar placement sketch"
    );
    let s = sketches.item(1)?.interface(Dispatch::PlanarSketch)?;
    ensure!(
        !s.flag("Adaptive")? && !s.flag("Shared")? && !s.flag("HasReferenceComponent")?,
        "The placement sketch must not be shared, adaptive or externally driven"
    );
    Ok((f, s))
}
impl RebindIFeature {
    pub(crate) fn validate(&self) -> Result<()> {
        ensure!(
            !self.document_id.trim().is_empty() && !self.geometry_version.trim().is_empty(),
            "Provide document_id and geometry_version"
        );
        check::label(&self.feature)?;
        ensure!(
            valid_hash(&self.sha256),
            "Expected the IDE SHA-256 from inventor_ifeature_inputs"
        );
        if let Some(n) = self.row {
            check::index(n)?;
        }
        if let Some(member) = &self.expected_member {
            check::label(member)?;
            ensure!(self.row.is_some(), "expected_member requires row");
        }
        match &self.support {
            Boundary::Plane { name } => check::label(name)?,
            Boundary::Face {
                body,
                index,
                extend,
            } => {
                check::index(*body)?;
                check::index(*index)?;
                ensure!(
                    extend.is_none(),
                    "Omit extend when selecting a sketch support"
                );
            }
        }
        if let Some(p) = self.origin_mm {
            check::coord(p)?;
        }
        if self.commit || self.fingerprint.is_some() {
            ensure!(
                self.fingerprint.as_deref().is_some_and(valid_hash),
                "Preview before committing and supply its fingerprint"
            );
        }
        Ok(())
    }
    fn read(&self, x: &Ctx<'_>, faces: &ReviewedFaces) -> Result<Placed> {
        let (feature, sketch) = placed(x, &self.feature)?;
        let source =
            source::inspect(x, self, &feature).context("Check IDE and native dimensions")?;
        let before = State::read(x, &feature, &sketch).context("Read original iFeature history")?;
        let mount =
            Mount::read(x, &sketch, &feature, self, faces).context("Review iFeature placement")?;
        Ok(Placed {
            feature,
            sketch,
            source,
            mount,
            before,
        })
    }
    fn review(&self, x: &Ctx<'_>, faces: &ReviewedFaces) -> Result<(Value, ReviewedFaces)> {
        ensure!(
            x.c.text("ModelGeometryVersion")? == self.geometry_version,
            "Stale geometry version"
        );
        let current = self.read(x, faces)?;
        let mut r = current.summary()?;
        r["feature"] = json!(self.feature);
        r["document_id"] = json!(self.document_id);
        r["geometry_version"] = json!(self.geometry_version);
        r["internal_name"] = json!(x.d.text("InternalName")?);
        Ok((r, current.mount.faces))
    }
}
impl Placed {
    fn summary(&self) -> Result<Value> {
        Ok(
            json!({"feature_key":key(&self.feature)?,"sketch_key":key(&self.sketch)?,
            "template":self.source,"placement":self.mount.review,
            "history_digest":references::hash(&serde_json::to_vec(&self.before.report())?) }),
        )
    }
    fn apply(&self, x: &Ctx<'_>, p: &RebindIFeature) -> Result<Value> {
        self.mount.change(x, &self.sketch)?;
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                && !x.d.flag("RequiresUpdate")?,
            "iFeature update failed"
        );
        let (f, s) = placed(x, &p.feature)?;
        self.mount.verify(x, &s, &f)?;
        let current = source::inspect(x, p, &f)?;
        ensure!(
            current == self.source,
            "Placed parameter, IDE or source binding changed"
        );
        let after = State::read(x, &f, &s).context("Read updated iFeature history")?;
        let report = self.before.check(&after, self.mount.delta)?;
        Ok(
            json!({"feature_key":key(&f)?,"sketch_key":key(&s)?,"support_key":self.mount.token,
            "origin_mm":self.mount.destination,"delta_mm":self.mount.delta,
            "dimensions":current["dimensions"],"history_verified":true,
            "history":report,"bodies":after.report()["bodies"]}),
        )
    }
}
pub fn rebind_ifeature(a: &Obj, p: RebindIFeature) -> Result<Value> {
    p.validate()?;
    let doc = target(a, &p.document_id, &[PART])?;
    let c = doc.obj("ComponentDefinition")?;
    ensure!(
        c.obj("ModelStates")?.int("Count")? == 1,
        "Use a single-state IPT"
    );
    let x = Ctx { a, d: &doc, c: &c };
    let (review, faces) = p.review(&x, &ReviewedFaces::default())?;
    let fingerprint = references::hash(&serde_json::to_vec(&review)?);
    ensure!(
        p.fingerprint.as_ref().is_none_or(|v| v == &fingerprint),
        "Stale iFeature preview"
    );
    let trial = RefCell::new(None);
    let mut result = ipt_trial::edit(&x, "MCP rebind iFeature", p.commit, |q| {
        let active = q.d.same(&doc)?;
        if active {
            ensure!(
                q.c.text("ModelGeometryVersion")? == p.geometry_version,
                "Source version changed during trial"
            );
        }
        let current = p.read(q, &faces)?;
        let summary = current.summary()?;
        for (name, value) in summary.as_object().context("Invalid review")? {
            ensure!(
                value == &review[name],
                "iFeature trial does not match reviewed {name}"
            );
        }
        let checked = current.apply(q, &p)?;
        if active {
            ensure!(
                trial.borrow().as_ref() == Some(&checked),
                "iFeature result differs from isolated trial"
            );
        } else {
            trial.replace(Some(checked.clone()));
        }
        Ok(checked)
    })?;
    if !p.commit {
        ensure!(
            p.review(&x, &faces)?.0 == review,
            "Preview changed the source model"
        );
    }
    result["reviewed"] = review;
    result["fingerprint"] = json!(fingerprint);
    Ok(result)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reject_invalid_edits_before_contacting_inventor() -> Result<()> {
        let base = json!({"document_id":"test","geometry_version":"g","feature":"a","path":"C:/example/plate.ide","sha256":"0".repeat(64),"support":{"kind":"plane","name":"XY"}});
        serde_json::from_value::<RebindIFeature>(base.clone())?.validate()?;
        for patch in [
            json!({"commit":true}),
            json!({"sha256":"1"}),
            json!({"row":0}),
            json!({"expected_member":"x"}),
            json!({"support":{"kind":"face","body":0,"index":1}}),
            json!({"support":{"kind":"face","body":1,"index":1,"extend":false}}),
            json!({"origin_mm":[0.,0.,1e10]}),
            json!({"feature":" "}),
        ] {
            let mut req = base.clone();
            req.as_object_mut()
                .unwrap()
                .extend(patch.as_object().unwrap().clone());
            assert!(
                serde_json::from_value::<RebindIFeature>(req)?
                    .validate()
                    .is_err()
            );
        }
        Ok(())
    }
}
