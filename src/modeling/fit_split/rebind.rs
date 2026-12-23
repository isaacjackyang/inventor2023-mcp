//! Reassign the profile of a single distance extrusion. Validate the replacement
//! on a private part and compare native curve keys after the feature rebuild.
use super::*;
use crate::modeling::sketch_guard::key;

request!(ProfileRebind {
    document_id:String, geometry_version:String,
    /// Existing single-distance extrusion. The old sketch may have lost its closed loop.
    feature:String,
    /// Independent planar sketch with closed material loops and optional holes.
    sketch:String,
    /// Required final solid volume in mm^3.
    expected_volume_mm3:f64,
    /// A successful preview issues an identity for this feature, sketch and target volume.
    expected_identity:Option<String>,
    #[serde(default)]
    commit:bool
});

fn profile_entities(profile: &Obj, parent: &Obj) -> Result<Vec<(bool, Vec<String>)>> {
    ensure!(
        profile.obj("Parent")?.same(parent)?,
        "Profile belongs to a different sketch"
    );
    let loops = profile.int("Count")?;
    ensure!((1..=128).contains(&loops), "Expected 1-128 profile loops");
    let mut contours = vec![];
    let mut total = 0;
    for i in 1..=loops {
        let path = profile.item(i)?;
        let n = path.int("Count")?;
        ensure!(
            path.flag("Closed")? && !path.flag("TextBoxPath")? && (1..=4096).contains(&n),
            "Expected closed geometric profile paths"
        );
        total += n;
        ensure!(total <= 4096, "Use at most 4096 profile entities");
        let mut keys = vec![];
        for j in 1..=n {
            let entity = path.item(j)?.obj("SketchEntity")?;
            ensure!(
                !entity.flag("Construction")? && entity.obj("Parent")?.same(parent)?,
                "Wrong profile segment"
            );
            keys.push(key(&entity)?);
        }
        keys.sort();
        contours.push((path.flag("AddsMaterial")?, keys));
    }
    contours.sort();
    Ok(contours)
}

fn depth(feature: &Obj) -> Result<Value> {
    let extent = feature.obj("Extent")?;
    let distance = extent
        .obj("Distance")
        .context("Use a single distance extrusion")?;
    let direction = extent.int("Direction")?;
    ensure!(
        matches!(direction, 20993 | 20994),
        "Use a one-sided extrusion"
    );
    Ok(
        json!({"driver":distance.text("Name")?,"expression":distance.text("Expression")?,
               "direction":direction,"depth_mm":distance.number("Value")?*10.}),
    )
}
impl ProfileRebind {
    fn validate(&self) -> Result<()> {
        check::label(&self.feature)?;
        check::label(&self.sketch)?;
        ensure!(
            (1e-5..=1e18).contains(&self.expected_volume_mm3),
            "Invalid final volume"
        );
        if self.commit || self.expected_identity.is_some() {
            let digest = self
                .expected_identity
                .as_deref()
                .context("Preview and supply expected_identity before committing")?;
            ensure!(
                digest.len() == 64 && digest.bytes().all(|v| v.is_ascii_hexdigit()),
                "Invalid expected_identity"
            );
        }
        Ok(())
    }
    fn select(&self, x: &Ctx<'_>) -> Result<(Obj, Obj)> {
        let features = x.features()?;
        ensure!(features.int("Count")? == 1, "Use a single feature part");
        let ext = features
            .obj("ExtrudeFeatures")?
            .item(self.feature.as_str())?;
        let sketch = x.sketch(&self.sketch)?;
        ensure!(
            !ext.flag("Suppressed")? && sketch.int("HealthStatus")? == 11778,
            "Expected an unsuppressed extrusion and a healthy sketch"
        );
        Ok((ext, sketch))
    }
    fn identity(&self, x: &Ctx<'_>) -> Result<Value> {
        let (feature, sketch) = self.select(x)?;
        let mut entities = sketch_guard::group(&sketch, "SketchEntities")?
            .iter()
            .map(key)
            .collect::<Result<Vec<_>>>()?;
        entities.sort();
        let old = feature
            .obj("Profile")
            .and_then(|v| v.obj("Parent"))
            .and_then(|p| key(&p))
            .ok();
        Ok(
            json!({"geometry_version":x.c.text("ModelGeometryVersion")?,"feature":self.feature,"feature_key":key(&feature)?,
                  "previous_health":feature.int("HealthStatus")?,"previous_sketch_key":old,
                  "sketch":self.sketch,"sketch_key":key(&sketch)?,"sketch_entities":entities,
                  "depth":depth(&feature)?,"expected_volume_mm3":self.expected_volume_mm3}),
        )
    }
    fn apply(&self, x: &Ctx<'_>) -> Result<Value> {
        let (feature, sketch) = self.select(x)?;
        let id = key(&feature)?;
        let parent = key(&sketch)?;
        let driver = depth(&feature)?;
        let profile = x
            .profile(&self.sketch, false)
            .context("Create a solid profile on the selected sketch")?;
        let contours =
            profile_entities(&profile, &sketch).context("Read the proposed profile paths")?;
        feature
            .set_ref("Profile", &profile)
            .context("Set the extrusion profile")?;
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                && !x.d.flag("RequiresUpdate")?,
            "Profile reassignment did not rebuild"
        );
        let (updated, source) = self.select(x)?;
        ensure!(
            updated.int("HealthStatus")? == 11778
                && key(&updated)? == id
                && key(&source)? == parent
                && depth(&updated)? == driver,
            "Feature identity, health or driving distance changed"
        );
        let native = updated
            .obj("Profile")
            .context("Read the new extrusion profile")?;
        ensure!(
            profile_entities(&native, &source)? == contours,
            "Updated feature changed its profile loops"
        );
        let bodies = x.c.obj("SurfaceBodies")?;
        ensure!(bodies.int("Count")? == 1, "Expected one body");
        let body = bodies.item(1)?;
        ensure!(body.flag("IsSolid")?, "Expected a solid");
        let volume = body.precise_volume_cm3()? * 1000.;
        let wanted = self.expected_volume_mm3;
        ensure!(
            (volume - wanted).abs() <= 1e-5 + wanted * 1e-7,
            "Expected volume {wanted} mm^3, obtained {volume}"
        );
        Ok(
            json!({"feature_key":id,"sketch_key":parent,"profile_loops":contours,
            "area_mm2":native.obj("RegionProperties")?.number("Area")?*100.,
            "depth":driver,"volume_mm3":volume}),
        )
    }
}
pub fn rebind_extrusion(a: &Obj, p: ProfileRebind) -> Result<Value> {
    p.validate()?;
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let before = p.identity(&x)?;
    ensure!(
        before["geometry_version"] == p.geometry_version,
        "Stale geometry version"
    );
    let digest = references::hash(&serde_json::to_vec(&before)?);
    ensure!(
        p.expected_identity.as_ref().is_none_or(|h| h == &digest),
        "Stale feature or profile identity"
    );
    let mut result = crate::modeling::ipt_trial::edit(&x, "MCP rebind extrusion", p.commit, |q| {
        if q.d.same(&d)? {
            ensure!(before == p.identity(q)?, "Source changed during trial");
        }
        p.apply(q)
    })?;
    if !p.commit {
        ensure!(before == p.identity(&x)?, "Preview changed source");
    }
    result["reviewed"] = before;
    result["identity"] = json!(digest);
    Ok(result)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn require_review_and_nonzero_volume() -> Result<()> {
        let mut p: ProfileRebind = serde_json::from_value(
            json!({"document_id":"d","geometry_version":"g","feature":"Boss","sketch":"Profile","expected_volume_mm3":100}),
        )?;
        p.validate()?;
        p.commit = true;
        assert!(p.validate().is_err());
        p.expected_identity = Some("a".repeat(64));
        p.validate()?;
        p.expected_volume_mm3 = 0.;
        assert!(p.validate().is_err());
        Ok(())
    }
}
