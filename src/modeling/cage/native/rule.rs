//! Native 2023 RuleFilletFeature exposes PartFeature observations but no
//! rule editor. FilletFeature additionally has FilletDefinition. Never infer
//! an edge rule or a driving parameter solely from a measured radius.
use super::*;
mod resize;

#[derive(Deserialize, serde::Serialize, JsonSchema, Clone, Copy, Debug, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum NativeFilletKind {
    RuleFillet,
    Fillet,
}

request!(RuleInspection {
    /// Exact native collection. A saved MCP rule normally creates an ordinary fillet.
    kind:NativeFilletKind,
    name:String,
    /// Current native_forms inventory version.
    geometry_version:String,
    /// Optional feature identity from a previous inventory or inspection.
    reference_hash:Option<String>,
    /// Optional SHA-256 of the previous inspection, including its geometry version.
    expected_fingerprint:Option<String>,
    /// Optional edit of a single independent radius on an existing RuleFilletFeature. Requires both identity and fingerprint.
    resize:Option<resize::RadiusChange>
});

fn length_mm(units: &str, value: f64) -> Option<f64> {
    // ModelValue is always in database units regardless of display precision.
    match units.trim().to_ascii_lowercase().as_str() {
        "mm" | "cm" | "in" | "ft" | "m" | "um" | "µm" | "yd" => Some(value * 10.),
        _ => None,
    }
}

pub(super) fn parameters(f: &Obj) -> Result<Vec<Value>> {
    let params = f.obj("Parameters")?;
    let count = params.int("Count")?;
    ensure!(
        (0..=256).contains(&count),
        "Expected at most 256 native feature parameters"
    );
    (1..=count)
        .map(|i| {
            let p = params.item(i)?;
            let units = p.text("Units")?;
            let nominal = p.number("Value")?;
            let actual = p.number("ModelValue")?;
            ensure!(
                actual.is_finite() && nominal.is_finite(),
                "Non-finite feature parameter"
            );
            let expression = p.text("Expression")?;
            ensure!(expression.len() <= 4096, "Feature expression too long");
            Ok(
                json!({"index":i,"name":p.text("Name")?,"reference_hash":identity(&p)?,
             "units":units,"expression":expression,"value_db":nominal,"model_value_db":actual,
             "model_value_mm":length_mm(&units,actual),"parameter_type":p.int("ParameterType")?,
             "driven_by_count":p.obj("DrivenBy")?.int("Count")?,
             "dependents_count":p.obj("Dependents")?.int("Count")?}),
            )
        })
        .collect()
}

fn definition(f: &Obj) -> Result<Value> {
    let def = f.obj("FilletDefinition")?;
    let kind = def.int("FilletType")?;
    let mut groups = Vec::new();
    if kind == 61697 {
        let count = def.int("EdgeSetCount")?;
        ensure!(
            (0..=256).contains(&count),
            "Expected at most 256 fillet sets"
        );
        for i in 1..=count {
            let set = def.indexed("EdgeSetItem", i)?;
            let ty = set.int("Type")?;
            let mut row = json!({"index":i,"type":ty});
            if ty == 83927040 {
                let p = set.obj("Radius")?;
                row["constant_radius"] = json!({"parameter":p.text("Name")?,
                    "reference_hash":identity(&p)?,"radius_mm":10.*p.number("ModelValue")?,
                    "all_rounds":set.flag("AllRounds")?,"all_fillets":set.flag("AllFillets")?});
            }
            groups.push(row);
        }
    }
    Ok(json!({"fillet_type":kind,"edge_sets":groups}))
}

fn candidates(params: &[Value], radius: f64) -> Vec<&str> {
    params
        .iter()
        .filter(|p| {
            p["model_value_mm"]
                .as_f64()
                .is_some_and(|v| (v - radius).abs() <= 1e-6_f64.max(radius * 1e-8))
        })
        .filter_map(|p| p["name"].as_str())
        .collect()
}

// Only index bodies reached by the feature. A feature face ordinal and an
// ordinal in SurfaceBody.Faces are different. Use temporary keys only for
// the in-memory join, never as persistent identities.
struct Body {
    index: i32,
    faces: BTreeMap<i32, i32>,
}
fn body_index(c: &Obj, name: &str, budget: &mut i32) -> Result<Body> {
    let bodies = c.obj("SurfaceBodies")?;
    let n = bodies.int("Count")?;
    ensure!((1..=256).contains(&n), "Expected 1..256 bodies");
    for i in 1..=n {
        let body = bodies.item(i)?;
        if body.text("Name")? != name {
            continue;
        }
        let all = body.obj("Faces")?;
        let m = all.int("Count")?;
        ensure!(
            m > 0 && m <= *budget,
            "Inspect at most 4096 affected body faces"
        );
        *budget -= m;
        let mut faces = BTreeMap::new();
        for j in 1..=m {
            let key = all.item(j)?.int("TransientKey")?;
            ensure!(faces.insert(key, j).is_none(), "Ambiguous native face key");
        }
        return Ok(Body { index: i, faces });
    }
    bail!("Missing affected body")
}

fn faces(c: &Obj, f: &Obj, params: &[Value]) -> Result<Value> {
    let all = f.obj("Faces")?;
    let n = all.int("Count")?;
    ensure!(
        (0..=512).contains(&n),
        "Expected at most 512 remaining feature faces"
    );
    let mut bodies = BTreeMap::<String, Body>::new();
    let mut budget = 4096;
    let mut area = 0.;
    let mut counts = BTreeMap::new();
    let mut rows = Vec::new();
    for i in 1..=n {
        let face = all.item(i)?;
        let name = face.obj("SurfaceBody")?.text("Name")?;
        if !bodies.contains_key(&name) {
            bodies.insert(name.clone(), body_index(c, &name, &mut budget)?);
        }
        let body = bodies.get_mut(&name).context("Missing body index")?;
        let index = body
            .faces
            .remove(&face.int("TransientKey")?)
            .context("Stale or duplicate fillet face")?;
        let ty = face.int("SurfaceType")?;
        let surface = inspect::surface(ty);
        *counts.entry(surface).or_insert(0usize) += 1;
        let a = 100. * face.obj("Evaluator")?.number("Area")?;
        ensure!(a.is_finite() && a > 0., "Invalid native face area");
        area += a;
        let mut row = json!({"index":i,"body":body.index,"face":index,"body_name":name,
            "surface":surface,"area_mm2":a,"edge_count":face.obj("Edges")?.int("Count")?,
            "point_mm":xyz(&face.obj("PointOnFace")?)?});
        if matches!(ty, 5891 | 5895 | 5896) {
            let g = face.obj("Geometry")?;
            let radius = if ty == 5895 {
                row["major_radius_mm"] = json!(10. * g.number("MajorRadius")?);
                10. * g.number("MinorRadius")?
            } else {
                10. * g.number("Radius")?
            };
            ensure!(radius.is_finite() && radius > 0., "Invalid analytic radius");
            row["radius_mm"] = json!(radius);
            row["equal_length_parameters"] = json!(candidates(params, radius));
        }
        rows.push(row);
    }
    Ok(
        json!({"faces":rows,"surface_counts":counts,"remaining_faces":n,
        "affected_body_count":bodies.len(),"total_area_mm2":area}),
    )
}

fn lock(snapshot: &Value, expected: Option<&str>) -> Result<String> {
    let digest = references::hash(&serde_json::to_vec(snapshot)?);
    ensure!(
        expected.is_none_or(|s| s == digest),
        "Fillet inspection fingerprint changed"
    );
    Ok(digest)
}

pub(super) fn audit(a: &Obj, d: &Obj, c: &Obj, q: RuleInspection) -> Result<Value> {
    let state = inspect_rule(d, c, &q, true)?;
    match &q.resize {
        Some(change) => change.run(&Ctx { a, d, c }, &q, &state),
        None => Ok(state),
    }
}
fn inspect_rule(d: &Obj, c: &Obj, q: &RuleInspection, verify_source: bool) -> Result<Value> {
    let version = c.text("ModelGeometryVersion")?;
    ensure!(
        !verify_source || version == q.geometry_version,
        "Stale rule geometry"
    );
    check::label(&q.name)?;
    let current = || -> Result<bool> {
        Ok(!d.flag("RequiresUpdate")? && c.text("ModelGeometryVersion")? == version)
    };
    ensure!(current()?, "Stale or pending fillet geometry");
    let (collection, ty) = match q.kind {
        NativeFilletKind::RuleFillet => ("RuleFilletFeatures", 84004352),
        NativeFilletKind::Fillet => ("FilletFeatures", 83911680),
    };
    let f = c.obj("Features")?.obj(collection)?.item(q.name.as_str())?;
    let key = identity(&f)?;
    ensure!(
        q.reference_hash.as_ref().is_none_or(|s| s == &key),
        "Fillet reference changed"
    );
    let valid = || -> Result<bool> {
        Ok(f.int("Type")? == ty
            && f.text("Name")? == q.name
            && !f.flag("Suppressed")?
            && f.int("HealthStatus")? == 11778)
    };
    ensure!(
        valid()?,
        "Use the exact name of a healthy, unsuppressed native fillet"
    );
    let params = parameters(&f)?;
    let mut result = faces(c, &f, &params)?;
    result["parameters"] = json!(params);
    result["name"] = json!(q.name);
    result["kind"] = json!(q.kind);
    result["geometry_version"] = json!(version);
    result["reference_hash"] = json!(key);
    result["health"] = json!(f.int("HealthStatus")?);
    result["suppressed"] = json!(false);
    if result["remaining_faces"] != 0 {
        result["bounds_mm"] = inspect::bounds(&f.obj("RangeBox")?)?;
    }
    if q.kind == NativeFilletKind::Fillet {
        result["fillet_definition"] = definition(&f)?;
    }
    ensure!(
        valid()? && identity(&f)? == key && current()?,
        "Fillet changed during inspection"
    );
    result["fingerprint"] = json!(lock(
        &result,
        if verify_source {
            q.expected_fingerprint.as_deref()
        } else {
            None
        }
    )?);
    result["scope"] = json!(
        "Read-only surviving output faces, feature range box and native parameters. A torus reports its minor radius. Equal lengths are candidates only. RuleFilletFeature exposes no rule definition."
    );
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fillet_lengths_and_parameter_candidates_are_not_rule_bindings() {
        assert_eq!(length_mm("in", 0.2), Some(2.));
        assert_eq!(length_mm("deg", 0.2), None);
        let rows = [
            json!({"name":"a","model_value_mm":2.}),
            json!({"name":"b","model_value_mm":2.0000002}),
            json!({"name":"theta","model_value_mm":null}),
        ];
        assert_eq!(candidates(&rows, 2.), ["a", "b"]);
        assert!(candidates(&rows, 3.).is_empty());
    }

    #[test]
    fn fillet_lock_covers_expression_identity_and_face_scope() -> Result<()> {
        let original = json!({"reference_hash":"original","parameters":[{"expression":"2 mm"}],"remaining_faces":20});
        let hash = lock(&original, None)?;
        assert_eq!(lock(&original, Some(&hash))?, hash);
        for (k, v) in [
            ("reference_hash", json!("different")),
            ("parameters", json!([{"expression":"1 mm + 1 mm"}])),
            ("remaining_faces", json!(21)),
        ] {
            let mut changed = original.clone();
            changed[k] = v;
            assert!(lock(&changed, Some(&hash)).is_err());
        }
        Ok(())
    }
}
