//! Inventor 2023 can drop weights on SketchFixedSplines.Add and Edit.
//! An explicit set is part of the assembly request or link, never written
//! into the IPT. Lock it to the exact original pole order before reversing.
use super::*;

#[derive(Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FixedWeights {
    /// From fixed_splines for the same IPT, native curve and control net.
    pub control_sha256: String,
    /// One positive value per native pole, in reported order even for reverse traversal.
    pub weights: Vec<f64>,
}

impl FixedWeights {
    pub(super) fn validate(&self) -> Result<()> {
        ensure!(
            self.control_sha256.len() == 64
                && self
                    .control_sha256
                    .bytes()
                    .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase()),
            "Invalid fixed spline control_sha256"
        );
        ensure!(
            (2..=256).contains(&self.weights.len())
                && self.weights.iter().all(|v| (1e-9..=1e9).contains(v))
                && self.weights.iter().any(|w| *w != self.weights[0]),
            "Use 2-256 nonuniform fixed weights from 1e-9 to 1e9"
        );
        Ok(())
    }
}

pub(super) fn review(
    owner: &Value,
    id: &Value,
    shape: &mut SplineGeometry,
    native_length_mm: f64,
    explicit: Option<&FixedWeights>,
) -> Result<Value> {
    // Use the native definition frame, not an IAM pose or file revision:
    // a rigid move, a sibling sketch edit or reverse traversal is harmless.
    let data = serde_json::to_vec(&(
        "fixed_guide_controls_v1",
        &owner["internal_name"],
        &id["curve"],
        &id["start"],
        &id["end"],
        &*shape,
    ))?;
    let control_sha256 = references::hash(&data);
    let mut report = json!({
        "control_sha256":control_sha256,
        "native": &*shape,
        "native_length_mm":native_length_mm,
        "weight_source":"native"
    });
    if let Some(input) = explicit {
        ensure!(
            input.control_sha256 == control_sha256,
            "Stale fixed spline control_sha256. Inspect the native guide without fixed_weights"
        );
        shape.apply_guide_weights(&input.weights)?;
        report["weight_source"] = json!("fixed_weights");
    }
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sector() -> SplineGeometry {
        serde_json::from_value(json!({
            "order":3,"poles_mm":[[400,0,0],[400,400,0],[0,400,0]],
            "knots":[0,0,0,1,1,1],"weights":[1,1,1],"plane_normal":[0,0,1]
        }))
        .unwrap()
    }

    #[test]
    fn inspect_native_then_use_guarded_rational_quarter_circle() -> Result<()> {
        let owner = json!({"internal_name":"source"});
        let mut id = json!({"curve":"a","start":"b","end":"c","reverse":false});
        let native_length = 649.290096056191;
        let original = review(&owner, &id, &mut sector(), native_length, None)?;
        assert_eq!(original["weight_source"], "native");
        let request = FixedWeights {
            control_sha256: original["control_sha256"].as_str().unwrap().to_owned(),
            weights: vec![1., std::f64::consts::FRAC_1_SQRT_2, 1.],
        };
        request.validate()?;
        id["reverse"] = json!(true);
        let mut shape = sector();
        let report = review(&owner, &id, &mut shape, native_length, Some(&request))?;
        assert_eq!(report["native"], original["native"]);
        assert_eq!(report["weight_source"], "fixed_weights");
        assert_eq!(report["native_length_mm"], native_length);
        shape.reverse();
        let frame = Frame {
            origin: [0.; 3],
            x: [1., 0., 0.],
            y: [0., 1., 0.],
            z: [0., 0., 1.],
        };
        let start_mm = [0., 400.];
        let segments = spline_segments(&shape, &frame, start_mm, [400., 0.])?;
        let path = route::Route {
            start_mm,
            segments,
            locations: route::Locations::Equal { count: 3 },
        };
        let sample = path.sample()?;
        assert!((sample.length_mm - 200. * std::f64::consts::PI).abs() < 1e-6);
        assert!(separation(sample.points_mm[1], [200. * std::f64::consts::SQRT_2; 2]) < 1e-6);
        let mut changed = sector();
        changed.poles_mm[1][1] += 1.;
        assert!(review(&owner, &id, &mut changed, native_length, Some(&request)).is_err());
        id["curve"] = json!("replaced");
        assert!(review(&owner, &id, &mut sector(), native_length, Some(&request)).is_err());
        Ok(())
    }

    #[test]
    fn require_explicit_fixed_curve_digest_and_bounded_weights() -> Result<()> {
        let mut value = json!({"sketch":"Path","curves":[
            {"kind":"fixed_spline","index":1,"fixed_weights":{"control_sha256":"f".repeat(64),"weights":[1.,0.8,1.]}}
        ],"locations":{"kind":"equal","count":3}});
        let read = |v: &Value| -> Result<()> {
            let p = serde_json::from_value::<GuidePath>(v.clone())?;
            p.validate()
        };
        read(&value)?;
        for bad in [
            json!([]),
            json!([1, 1, 1]),
            json!([1, -1]),
            json!([0, 1]),
            json!([1, 1e10]),
            json!(vec![0.7; 257]),
        ] {
            let mut copy = value.clone();
            copy["curves"][0]["fixed_weights"]["weights"] = bad;
            assert!(read(&copy).is_err());
        }
        for bad in [
            "spline",
            "line",
            "arc",
            "control_point_spline",
            "elliptical_arc",
        ] {
            let mut copy = value.clone();
            copy["curves"][0]["kind"] = json!(bad);
            assert!(read(&copy).is_err());
        }
        value["curves"][0]["fixed_weights"]["control_sha256"] = json!("abc");
        assert!(read(&value).is_err());
        Ok(())
    }
}
