//! Typed foreground handoff and readback of specialized native IPT nodes.
//! A command request is never evidence that a feature was created.
use super::*;
mod dimension;
mod drivers;
mod template;

#[derive(Deserialize, serde::Serialize, JsonSchema, Clone, Copy, Debug, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Family {
    Boss,
    Grill,
    Lip,
    Rest,
    SnapFit,
    Freeform,
}
#[derive(Deserialize, serde::Serialize, JsonSchema, Clone, Copy, Debug, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Primitive {
    Box,
    Cylinder,
    Face,
    Plane,
    Quadball,
    Sphere,
    Torus,
}
request!(Specialized {
    /// Omit begin and inspect to obtain the native inventory and its fingerprint.
    kind:Family,
    /// Opens an Inventor foreground dialog. Never commits or saves.
    begin:Option<Start>,
    /// Re-read one native node by its current feature key and exact name.
    inspect:Option<Node>,
    /// Generate a new plastic IPT using the complete active saved part as a template. Exclusive with begin and inspect.
    new_from_template:Option<template::PlasticTemplate>
});
request!(Start {
    /// Must be true. Complete or cancel the native command before continuing.
    interactive:bool,
    /// Fingerprint from the same specialized inventory and current geometry version.
    expected_fingerprint:String,
    /// Required only for a new freeform feature.
    primitive:Option<Primitive>
});
request!(Node {
    name: String,
    reference_hash: String,
    geometry_version: String,
    /// Existing plastic features only. Inspect first, then trial or commit.
    change:Option<dimension::PlasticChange>,
    /// Freeform only. [] captures face points. Pass previous samples to measure the new trimmed output in mm.
    probes_mm:Option<Vec<P3>>
});

impl Family {
    fn collection(self) -> &'static str {
        match self {
            Self::Boss => "BossFeatures",
            Self::Grill => "GrillFeatures",
            Self::Lip => "LipFeatures",
            Self::Rest => "RestFeatures",
            Self::SnapFit => "SnapFitFeatures",
            Self::Freeform => "FreeformFeatures",
        }
    }
    fn command(self, shape: Option<Primitive>) -> Result<&'static str> {
        Ok(match (self, shape) {
            (Self::Boss, None) => "PlasticFeaturesBossCmd",
            (Self::Grill, None) => "PlasticFeaturesGrillCmd",
            (Self::Lip, None) => "PlasticFeaturesLipCmd",
            (Self::Rest, None) => "PlasticFeaturesRestCmd",
            (Self::SnapFit, None) => "PlasticFeaturesSnapFitCmd",
            (Self::Freeform, Some(s)) => match s {
                Primitive::Box => "TSplineCreateBoxCmd",
                Primitive::Cylinder => "TSplineCreateCylinderCmd",
                Primitive::Face => "TSplineCreateFaceCmd",
                Primitive::Plane => "TSplineCreatePlaneCmd",
                Primitive::Quadball => "TSplineCreateQuadballCmd",
                Primitive::Sphere => "TSplineCreateSphereCmd",
                Primitive::Torus => "TSplineCreateTorusCmd",
            },
            _ => bail!("Specify a primitive only for a new freeform"),
        })
    }
}

impl Specialized {
    fn inventory(&self, x: &Ctx<'_>) -> Result<Value> {
        let version = x.c.text("ModelGeometryVersion")?;
        let name = self.kind.collection();
        let nodes = list(x.c, name, self.kind == Family::Freeform)?;
        ensure!(
            x.c.text("ModelGeometryVersion")? == version && !x.d.flag("RequiresUpdate")?,
            "Geometry changed, refresh the inventory"
        );
        let fingerprint = references::hash(&serde_json::to_vec(&(
            "native-inventory-v1",
            id(x.d)?,
            name,
            &version,
            &nodes,
        ))?);
        Ok(
            json!({"kind":self.kind,"geometry_version":version,"features":nodes,"fingerprint":fingerprint}),
        )
    }
    fn inspect(&self, x: &Ctx<'_>, q: &Node) -> Result<Value> {
        check::label(&q.name)?;
        let feature = x
            .features()?
            .obj(self.kind.collection())?
            .item(q.name.as_str())?;
        let check = || -> Result<()> {
            ensure!(
                !x.d.flag("RequiresUpdate")?
                    && x.c.text("ModelGeometryVersion")? == q.geometry_version
                    && feature.text("Name")? == q.name
                    && identity(&feature)? == q.reference_hash
                    && !feature.flag("Suppressed")?
                    && feature.int("HealthStatus")? == 11778
                    && (self.kind != Family::Freeform || !feature.flag("IsInEditMode")?),
                "Expected the exact healthy, finished native feature and current geometry"
            );
            Ok(())
        };
        check()?;
        let mut params = rule::parameters(&feature)?;
        if self.kind != Family::Freeform {
            drivers::inspect(x, &feature, &mut params)?;
        }
        let faces = feature.obj("Faces")?;
        let n = faces.int("Count")?;
        ensure!(
            (0..=512).contains(&n),
            "Select a feature with at most 512 resulting faces"
        );
        let mut types = BTreeMap::new();
        let mut area = 0.;
        let mut samples = Vec::new();
        if let Some(probes) = &q.probes_mm {
            ensure!(
                self.kind == Family::Freeform
                    && q.change.is_none()
                    && n > 0
                    && probes.len() <= 512
                    && probes.len() * n as usize <= 8192,
                "Expected Freeform output, up to 512 points and 8192 point-face pairs"
            );
        }
        for i in 1..=n {
            let f = faces.item(i)?;
            let surface = inspect::surface(f.int("SurfaceType")?);
            let a = f.obj("Evaluator")?.number("Area")? * 100.;
            ensure!(a.is_finite() && a > 0., "Invalid remaining face area");
            if q.probes_mm.is_some() {
                let p = xyz(&f.obj("PointOnFace")?)?;
                coord(p)?;
                samples.push(p);
            }
            area += a;
            *types.entry(surface).or_insert(0usize) += 1;
        }
        ensure!(area.is_finite(), "Invalid total face area");
        let fingerprint = references::hash(&serde_json::to_vec(&(
            "native-node-v1",
            id(x.d)?,
            self.kind,
            &q.name,
            &q.reference_hash,
            &q.geometry_version,
            &params,
            &types,
        ))?);
        let mut result = json!({"fingerprint":fingerprint,"kind":self.kind,"name":q.name,"reference_hash":q.reference_hash,
           "geometry_version":q.geometry_version,"type":feature.int("Type")?,"parameters":params,
           "remaining_faces":n,"surface_counts":types,"total_area_mm2":area,
           "scope":"Remaining native feature faces and parameters. A boundary surface is not a T-spline control cage."});
        if let Some(probes) = &q.probes_mm {
            let mut hits = Vec::new();
            let mut peak = 0.0_f64;
            for &p in probes {
                let point = crate::modeling::quality::model_point(x.a, p)?;
                let mut nearest = None;
                for i in 1..=n {
                    let hit = xyz(&faces
                        .item(i)?
                        .make("GetClosestPointTo", vec![point.as_arg()])?)?;
                    coord(hit)?;
                    let gap = distance(p, hit);
                    if nearest.is_none_or(|(d, _, _)| gap < d) {
                        nearest = Some((gap, i, hit));
                    }
                }
                let (gap, i, hit) = nearest.context("No remaining feature faces")?;
                peak = peak.max(gap);
                hits.push(
                    json!({"source_mm":p,"nearest_mm":hit,"distance_mm":gap,"feature_face":i}),
                );
            }
            result["output_check"] = json!({"samples_mm":samples,"hits":hits,"max_sampled_distance_mm":(!hits.is_empty()).then_some(peak),"scope":"Unsigned distances to remaining trimmed feature faces at supplied points. Not a global bound or a control cage."});
        }
        check()?;
        Ok(result)
    }
    pub(super) fn execute(self, x: &Ctx<'_>) -> Result<Value> {
        ensure!(
            [
                self.inspect.is_some(),
                self.begin.is_some(),
                self.new_from_template.is_some()
            ]
            .into_iter()
            .filter(|b| *b)
            .count()
                <= 1,
            "Choose a single native action"
        );
        if let Some(q) = &self.inspect {
            let state = self.inspect(x, q)?;
            if let Some(change) = &q.change {
                return change.run(x, &self, q, &state);
            }
            return Ok(state);
        }
        let state = self.inventory(x)?;
        if let Some(template) = &self.new_from_template {
            return template.run(x, &self, &state);
        }
        let Some(q) = &self.begin else {
            return Ok(state);
        };
        let command = self.kind.command(q.primitive)?;
        ensure!(
            q.interactive && state["fingerprint"] == q.expected_fingerprint,
            "Confirm the interactive action with a fresh inventory fingerprint"
        );
        let definition =
            x.a.obj("CommandManager")?
                .obj("ControlDefinitions")?
                .item(command)?;
        ensure!(
            x.a.flag("Visible")?
                && !x.a.flag("SilentOperation")?
                && parameters::watch_idle(x)?
                && x.d.obj("SelectSet")?.int("Count")? == 0
                && definition.text("InternalName")? == command
                && definition.flag("Enabled")?
                && self.inventory(x)? == state
                && active(x.a)?.same(x.d)?,
            "Use the same idle visible part with an empty selection and enabled command"
        );
        definition.call("Execute2", vec![false.into()])?;
        Ok(json!({"requested":true,"command":command,"before":state,
            "committed":false,"saved":false,"scope":"Finish or cancel in Inventor. Refresh document_id and list the same family again. Inspect the resulting node by name and reference hash."}))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn only_named_commands_in_the_right_editor() {
        for family in [
            Family::Boss,
            Family::Rest,
            Family::Lip,
            Family::SnapFit,
            Family::Grill,
        ] {
            assert!(family.command(None).unwrap().starts_with("PlasticFeatures"));
            assert!(family.command(Some(Primitive::Box)).is_err());
        }
        assert!(Family::Freeform.command(None).is_err());
        assert_eq!(
            Family::Freeform.command(Some(Primitive::Quadball)).unwrap(),
            "TSplineCreateQuadballCmd"
        );
        for s in [
            r#"{"kind":"arbitrary"}"#,
            r#"{"kind":"boss","begin":{"command":"custom","interactive":true,"expected_fingerprint":"x"}}"#,
        ] {
            assert!(serde_json::from_str::<Specialized>(s).is_err());
        }
    }
}
