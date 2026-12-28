//! Repair a lost extrusion profile in place. For cross-sketch changes the
//! consumed sketch stays attached to the extrusion; its projected curves
//! retain native references to the selected upstream geometry.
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
    let taper = feature.obj("TaperAngle")?;
    ensure!(
        matches!(direction, 20993 | 20994),
        "Use a one-sided extrusion"
    );
    Ok(
        json!({"driver_key":key(&distance)?,"operation":feature.int("Operation")?,
               "taper_driver":taper.text("Name")?,"taper_expression":taper.text("Expression")?,
               "taper_rad":taper.number("Value")?,"driver":distance.text("Name")?,"expression":distance.text("Expression")?,
               "direction":direction,"depth_mm":distance.number("Value")?*10.}),
    )
}
impl ProfileRebind {
    fn validate(&self) -> Result<()> {
        ensure!(
            !self.document_id.trim().is_empty() && !self.geometry_version.trim().is_empty(),
            "Expected document and geometry version"
        );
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
}
mod projection;
mod trial;
use crate::modeling::isolation::{History, files};

request!(ProfileRebindExport {
    document_id: String,
    geometry_version: String,
    /// Existing one-sided distance extrusion to repair.
    feature: String,
    /// The consumed sketch, or an earlier planar sketch to project from.
    sketch: String,
    /// Expected total volume of the resulting solids, in mm^3.
    expected_volume_mm3: f64,
    /// Identity issued by a successful inventor_rebind_extrusion preview.
    expected_identity: String
});

struct Binding {
    feature: Obj,
    source: Obj,
    consumed: Obj,
    cross: bool,
}
type Contours = Vec<(bool, Vec<String>)>;
type Links = Vec<(String, String)>;

fn entity_keys(sketch: &Obj) -> Result<Vec<String>> {
    let mut keys = sketch_guard::group(sketch, "SketchEntities")?
        .iter()
        .map(key)
        .collect::<Result<Vec<_>>>()?;
    keys.sort();
    ensure!(
        keys.windows(2).all(|v| v[0] != v[1]),
        "Ambiguous sketch entity keys"
    );
    Ok(keys)
}

// A failed extrusion can report a stale volume. Never use that value to
// decide whether the old profile still works or whether repairs succeeded.
fn feature_tree(x: &Ctx<'_>, healthy: bool) -> Result<Value> {
    let mut rows = vec![];
    let list = x.features()?;
    let n = list.int("Count")?;
    ensure!((1..=512).contains(&n), "Use a part with 1 to 512 features");
    for i in 1..=n {
        let f = list.item(i)?;
        let code = f.int("HealthStatus")?;
        let suppressed = f.flag("Suppressed")?;
        ensure!(
            !healthy || code == 11778 || (suppressed && code == 11784),
            "Feature {} did not rebuild (health {code})",
            f.text("Name")?
        );
        rows.push(json!({"key":key(&f)?,"name":f.text("Name")?,"type":f.int("Type")?,"suppressed":suppressed}));
    }
    Ok(json!(rows))
}
fn volume(x: &Ctx<'_>, expected: f64) -> Result<(f64, i32)> {
    let bodies = x.c.obj("SurfaceBodies")?;
    let n = bodies.int("Count")?;
    ensure!(
        (1..=256).contains(&n),
        "Expected one or more solids after the rebuild"
    );
    let mut sum = 0.;
    for i in 1..=n {
        let b = bodies.item(i)?;
        ensure!(
            b.flag("IsSolid")?
                && bool::try_from(
                    &b.call("IsEntityValid", vec![crate::com::missing(), 7.into()])?
                )?,
            "Invalid solid after repair"
        );
        let v = b.precise_volume_cm3()? * 1000.;
        ensure!(v.is_finite() && v > 0., "Invalid body volume");
        sum += v;
    }
    ensure!(
        (sum - expected).abs() <= 1e-5 + expected * 1e-7,
        "Expected volume {expected} mm^3, obtained {sum}"
    );
    Ok((sum, n))
}

impl ProfileRebind {
    fn binding(&self, x: &Ctx<'_>) -> Result<Binding> {
        let feature = x
            .features()?
            .obj("ExtrudeFeatures")?
            .item(self.feature.as_str())?;
        ensure!(
            !feature.flag("Suppressed")?
                && !feature.flag("IsTwoDirectional")?
                && feature.int("ExtentType")? == 20737,
            "Choose an unsuppressed one-sided distance extrusion"
        );
        // Even a degenerate zero-area profile can retain its parent. Never
        // guess the consumed sketch by its name or tree position alone.
        let parent = feature
            .obj("Profile")
            .or_else(|_| feature.obj("Definition")?.obj("Profile"))?
            .obj("Parent")
            .context("The original profile no longer identifies a sketch")?;
        let consumed = x.sketch(&parent.text("Name")?)?;
        ensure!(
            consumed.same(&parent)? && consumed.flag("Consumed")?,
            "Could not prove the original sketch owner"
        );
        let source = x.sketch(&self.sketch)?;
        let cross = !source.same(&consumed)?;
        if cross {
            ensure!(
                source.int("HealthStatus")? == 11778,
                "Use a healthy upstream sketch"
            );
            let sketches = x.c.obj("Sketches")?;
            let n = sketches.int("Count")?;
            ensure!((2..=1024).contains(&n), "Expected an earlier source sketch");
            let mut earlier = false;
            for i in 1..=n {
                let item = sketches.item(i)?;
                if item.same(&consumed)? {
                    break;
                }
                if item.same(&source)? {
                    earlier = true;
                    break;
                }
            }
            ensure!(
                earlier,
                "Select a sketch before the original consumed sketch"
            );
        }
        Ok(Binding {
            feature,
            source,
            consumed,
            cross,
        })
    }
    fn identity(&self, x: &Ctx<'_>) -> Result<Value> {
        let b = self.binding(x)?;
        let feature = &b.feature;
        let consumed = key(&b.consumed)?;
        let source = key(&b.source)?;
        let keys = entity_keys(&b.source)?;
        let original = if b.cross {
            entity_keys(&b.consumed)?
        } else {
            keys.clone()
        };
        Ok(
            json!({"geometry_version":x.c.text("ModelGeometryVersion")?,"feature":self.feature,
          "feature_key":key(feature)?,"previous_health":feature.int("HealthStatus")?,
          "previous_sketch_key":consumed,"consumed_sketch":b.consumed.text("Name")?,
          "previous_sketch_health":b.consumed.int("HealthStatus")?,"previous_entities":original,
          "sketch":self.sketch,"sketch_key":source,"sketch_entities":keys,
          "cross_sketch":b.cross,"depth":depth(feature)?,"feature_tree":feature_tree(x,false)?,
          "expected_volume_mm3":self.expected_volume_mm3}),
        )
    }
    fn apply(&self, x: &Ctx<'_>, before: &Value) -> Result<Value> {
        let b = self.binding(x)?;
        let (profile, links) = if b.cross {
            projection::project(x, &b.source, &b.consumed)
                .context("Project source profile into the original sketch")?
        } else {
            b.consumed.call("UpdateProfiles", vec![])?;
            (
                x.profile(&self.sketch, false)
                    .context("Create a solid profile on the original sketch")?,
                Vec::new(),
            )
        };
        let contours = profile_entities(&profile, &b.consumed)?;
        b.feature
            .set_ref("Profile", &profile)
            .context("Reassign the extrusion profile")?;
        files::update(x.d).context("Rebuild the extrusion and downstream features")?;
        self.inspect(x, before, &contours, &links)
    }
    fn inspect(
        &self,
        x: &Ctx<'_>,
        before: &Value,
        contours: &Contours,
        links: &Links,
    ) -> Result<Value> {
        let b = self.binding(x)?;
        let feature = &b.feature;
        ensure!(
            !x.d.flag("RequiresUpdate")?
                && feature.int("HealthStatus")? == 11778
                && b.consumed.int("HealthStatus")? == 11778
                && b.source.int("HealthStatus")? == 11778,
            "Expected a healthy feature and both sketches"
        );
        ensure!(
            before["feature_key"] == key(feature)?
                && before["previous_sketch_key"] == key(&b.consumed)?
                && before["sketch_key"] == key(&b.source)?
                && before["depth"] == depth(feature)?
                && before["feature_tree"] == feature_tree(x, true)?,
            "Feature keys, sketch ownership, driver or feature sequence changed"
        );
        let native = feature.obj("Profile")?;
        let actual = profile_entities(&native, &b.consumed)?;
        ensure!(
            &actual == contours,
            "Extrusion changed the selected profile paths or material flags"
        );
        if b.cross {
            ensure!(
                &projection::links(&native, &b.source, &b.consumed)? == links && !links.is_empty(),
                "Missing or changed projection reference"
            );
            let all = entity_keys(&b.consumed)?;
            let old: Vec<String> = serde_json::from_value(before["previous_entities"].clone())?;
            ensure!(
                old.iter().all(|k| all.binary_search(k).is_ok()),
                "Original sketch geometry was removed"
            );
        }
        ensure!(
            before["sketch_entities"] == json!(entity_keys(&b.source)?),
            "Source sketch entities changed"
        );
        let area = native.obj("RegionProperties")?.number("Area")? * 100.;
        ensure!(area.is_finite() && area > 0., "Invalid profile area");
        let (volume, n) = volume(x, self.expected_volume_mm3)?;
        let projections = links
            .iter()
            .map(|(s, t)| json!({"source_key":s,"projected_key":t}))
            .collect::<Vec<_>>();
        Ok(
            json!({"feature_key":before["feature_key"],"sketch_key":before["previous_sketch_key"],
            "source_sketch_key":before["sketch_key"],"cross_sketch":b.cross,
            "health":11778,"profile_loops":actual,"area_mm2":area,"depth":before["depth"],
            "volume_mm3":volume,"solid_count":n,"projections":projections}),
        )
    }
}

pub fn rebind_extrusion(a: &Obj, p: ProfileRebind) -> Result<Value> {
    trial::run(a, p, false)
}
impl From<ProfileRebindExport> for ProfileRebind {
    fn from(p: ProfileRebindExport) -> Self {
        Self {
            document_id: p.document_id,
            geometry_version: p.geometry_version,
            feature: p.feature,
            sketch: p.sketch,
            expected_volume_mm3: p.expected_volume_mm3,
            expected_identity: Some(p.expected_identity),
            commit: false,
        }
    }
}
pub fn rebind_extrusion_export(a: &Obj, p: ProfileRebindExport) -> Result<Value> {
    trial::run(a, p.into(), true)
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

    #[test]
    fn export_requires_valid_review_fields() -> Result<()> {
        let request = json!({"document_id":"d","geometry_version":"g","feature":"Boss","sketch":"Donor","expected_volume_mm3":100,"expected_identity":"f".repeat(64)});
        let valid = |v| -> Result<()> {
            let p = ProfileRebind::from(serde_json::from_value::<ProfileRebindExport>(v)?);
            ensure!(!p.commit, "Export cannot commit");
            p.validate()
        };
        valid(request.clone())?;
        for (k, v) in [
            ("feature", json!("")),
            ("sketch", json!(" ")),
            ("geometry_version", json!("")),
            ("expected_volume_mm3", json!(1e19)),
            ("expected_identity", json!("f".repeat(63))),
            ("expected_identity", json!("g".repeat(64))),
            ("commit", json!(true)),
        ] {
            let mut bad = request.clone();
            bad[k] = v;
            assert!(valid(bad).is_err(), "{k}");
        }
        Ok(())
    }
}
