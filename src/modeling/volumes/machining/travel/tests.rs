use super::*;
use crate::modeling::volumes::tests::block;
use std::f64::consts::PI;

fn make(p: Value, chord: f64) -> Result<Tool> {
    let cut: Machining = serde_json::from_value(
        json!({"name":"Cut","participants":["Leaf"],"origin_mm":[0,0,0],"direction":[0,0,1],"x_direction":[1,0,0],"profile":p,"chord_mm":chord}),
    )?;
    cut.tool()
}
fn contains(range: [f64; 2], target: f64) {
    assert!(
        range[0] >= 0.
            && range[1] >= range[0]
            && range[0] <= target + 1e-6
            && range[1] >= target - 1e-6,
        "{range:?} vs {target}"
    );
}
fn reference(tool: &Tool) -> f64 {
    tool.travel.as_ref().unwrap().report["seed_volume_mm3"]
        .as_f64()
        .unwrap()
}
#[test]
fn full_and_signed_rotations_with_axis_and_islands() -> Result<()> {
    for angle in [45_f64, -45., 90., 180., 270., -360., 360.] {
        let v = json!({"kind":"revolve","loops_mm":[
            [[-3,0],[3,0],[3,5],[-3,5]],
            [[-2,2],[-2,4],[2,4],[2,2]],
            [[-1,2.5],[1,2.5],[1,3.5],[-1,3.5]]
        ],"angle_deg":angle});
        let t = make(v, 0.004)?;
        let expected = angle.abs().to_radians();
        assert!((reference(&t) - 57. * expected).abs() < 1e-7);
        let (_, per) = t.measure(block([-10.; 3], [10.; 3]))?;
        contains(per[0], 51. * expected);
        contains(per[1], 6. * expected);
        let (_, per) = t.measure(block([-10., -10., 0.], [10.; 3]))?;
        let pos = if angle > 0. {
            expected.min(PI)
        } else {
            (expected - PI).max(0.)
        };
        contains(per[0], 51. * pos);
        contains(per[1], 6. * pos);
    }
    Ok(())
}
#[test]
fn rotated_annulus_partial_stock_and_tolerance() -> Result<()> {
    let p = json!({"kind":"revolve","angle_deg":360,"loops_mm":[[[0,2],[4,2],[4,5],[0,5]]]});
    let mut prev = f64::INFINITY;
    for chord in [0.05, 0.002, 0.001] {
        let t = make(p.clone(), chord)?;
        let (_, v) = t.measure(block([1., 0., 0.], [3., 10., 10.]))?;
        contains(v[0], 10.5 * PI);
        assert!(v[0][1] - v[0][0] < prev);
        prev = v[0][1] - v[0][0];
        assert_eq!(t.measure(block([10.; 3], [20.; 3]))?.1[0], [0., 0.]);
    }
    Ok(())
}
#[test]
fn planar_chain_signed_bends_and_concavity() -> Result<()> {
    for angle in [90_f64, -90.] {
        let t = make(
            json!({"kind":"sweep","loops_mm":[[[0,0],[2,0],[2,1],[1,1],[1,2],[0,2]]],
            "segments":[{"kind":"line","length_mm":3},{"kind":"arc","angle_deg":angle,"radius_mm":8},{"kind":"line","length_mm":4}]}),
            0.003,
        )?;
        let volume = 3. * (7. + 4. * PI) - angle.to_radians() * 2.5;
        assert!((reference(&t) - volume).abs() < 1e-8);
        let (_, v) = t.measure(block([-50.; 3], [50.; 3]))?;
        contains(v[0], volume);
        let (_, v) = t.measure(block([-5., -4., 0.], [3., 4., 2.]))?;
        contains(v[0], 6.);
    }
    Ok(())
}
#[test]
fn reject_inverted_and_returning_paths() {
    for legs in [
        json!([{"kind":"arc","radius_mm":1,"angle_deg":45}]),
        json!([{"kind":"arc","radius_mm":10,"angle_deg":270},{"kind":"arc","radius_mm":10,"angle_deg":90}]),
        json!([{"kind":"line","length_mm":15},{"kind":"arc","radius_mm":10,"angle_deg":270},{"kind":"line","length_mm":15}]),
    ] {
        assert!(
            make(
                json!({"kind":"sweep","loops_mm":[[[-1,-1],[1,-1],[1,1],[-1,1]]],"segments":legs}),
                0.01
            )
            .is_err()
        );
    }
}

fn circle(d: f64) -> Value {
    json!({"kind":"circle","center_mm":[0,0],"diameter_mm":d})
}
fn elbow(radius: f64, angle: f64, plane: f64) -> Value {
    json!({"kind":"arc","radius_mm":radius,"angle_deg":angle,"bend_plane_deg":plane})
}
#[test]
fn spatial_transport_and_annular_rail() -> Result<()> {
    let v = json!({"kind":"spatial_sweep","sections":[circle(4.),circle(2.)],
        "segments":[{"kind":"line","length_mm":4},elbow(8.,90.,0.),elbow(10.,-90.,90.)],
        "guide":{"offset_mm":[2,0]}});
    let t = make(v, 0.02)?;
    let expected = 3. * PI * (4. + 9. * PI);
    assert!((reference(&t) - expected).abs() < 1e-7);
    let d = t.travel.as_ref().unwrap().spatial.as_ref().unwrap();
    assert!(select::distance(d.path[2].end_world_mm, [-10., 18., 12.]) < 1e-8);
    assert!(select::distance(d.rail.as_ref().unwrap()[2].end_world_mm, [-10., 20., 12.]) < 1e-8);
    contains(t.measure(block([-30.; 3], [30.; 3]))?.1[0], expected);
    contains(
        t.measure(block([-5., -4., 1.], [5., 4., 3.]))?.1[0],
        6. * PI,
    );
    Ok(())
}
#[test]
fn spatial_arc_moment_and_reversed_contour() -> Result<()> {
    for s in [-1., 1.] {
        let section = json!({"kind":"contour","start_mm":[s,0],"edges":[{"kind":"arc","mid_mm":[0,1],"end_mm":[-s,0]},{"kind":"line","end_mm":[s,0]}]});
        let t = make(
            json!({"kind":"spatial_sweep","sections":[section],"segments":[elbow(6.,90.,0.)]}),
            0.01,
        )?;
        let expected = PI / 2. * (6. * PI / 2. - 2. / 3.);
        assert!((reference(&t) - expected).abs() < 1e-8);
        contains(t.measure(block([-20.; 3], [20.; 3]))?.1[0], expected);
    }
    Ok(())
}
#[test]
fn spatial_scaled_guided_island_mirror() -> Result<()> {
    let rect = |r: f64| json!({"kind":"polygon","points_mm":[[-r,-r],[r,-r],[r,r],[-r,r]]});
    let p = json!({"kind":"spatial_sweep","sections":[rect(3.),rect(2.),rect(1.)],
        "segments":[{"kind":"line","length_mm":12}],"guide":{"offset_mm":[3,0],"end_scale":2}});
    let cut: Machining = serde_json::from_value(
        json!({"name":"MirrorTest","participants":["Leaf"],"origin_mm":[0,0,0],"direction":[0,0,1],"x_direction":[1,0,0],
        "profile":p,"pattern":{"name":"Other","layout":{"kind":"mirror","point_mm":[10,0],"axis_angle_deg":90}}}),
    )?;
    let t = cut.tool()?;
    assert!((reference(&t) - 24. * 28.).abs() < 1e-7);
    let v = t.measure(block([10., -10., 0.], [30., 10., 6.]))?.1;
    for (range, factor) in v.into_iter().zip([0., 0., 20., 4.]) {
        contains(range, factor * 9.5);
    }
    Ok(())
}
#[test]
fn spatial_reject_crossing_touching_or_invalid_rail() {
    let line = json!({"kind":"line","length_mm":10});
    let mut tangent = circle(2.);
    tangent["center_mm"] = json!([1, 0]);
    for (sections, segments, guide) in [
        (json!([circle(4.), tangent]), json!([line]), Value::Null),
        (
            json!([circle(4.)]),
            json!([line]),
            json!({"offset_mm":[1,0]}),
        ),
        (
            json!([circle(4.)]),
            json!([elbow(8., 90., 10.)]),
            json!({"offset_mm":[2,0],"end_scale":2}),
        ),
        (
            json!([circle(4.)]),
            json!([elbow(2., 90., 10.)]),
            Value::Null,
        ),
        (
            json!([circle(4.)]),
            json!([elbow(10., 270., 45.), elbow(10., 90., 45.)]),
            Value::Null,
        ),
        (
            json!([circle(4.)]),
            json!([line, elbow(10., 270., 45.), line]),
            Value::Null,
        ),
    ] {
        assert!(make(json!({"kind":"spatial_sweep","sections":sections,"segments":segments,"guide":guide}),0.02).is_err());
    }
}

fn bezier(controls: Value, plane: f64) -> Value {
    json!({"kind":"bezier","control_mm":controls,"bend_plane_deg":plane})
}
#[test]
fn spatial_bezier_length_and_offset_moment() -> Result<()> {
    let section = json!({"kind":"circle","center_mm":[0,0.6],"diameter_mm":2});
    let t = make(
        json!({"kind":"spatial_sweep","sections":[section],
        "segments":[bezier(json!([[4,0],[8,1],[12,3]]),0.)],"guide":{"offset_mm":[0.8,0]}}),
        0.005,
    )?;
    let arc = 6. * (1.25_f64.sqrt() + 2. * 0.5_f64.asinh());
    let vol = PI * (arc - 0.6 * 0.5_f64.atan());
    let r = &t.travel.as_ref().unwrap().report;
    assert!(
        (r["path_length_mm"].as_f64().unwrap() - arc).abs()
            <= r["path_length_error_mm"].as_f64().unwrap()
    );
    assert!((reference(&t) - vol).abs() < 1e-7);
    contains(t.measure(block([-20.; 3], [20.; 3]))?.1[0], vol);
    Ok(())
}
#[test]
fn spatial_bezier_chain_transports_axes_and_inflections() -> Result<()> {
    let path = json!({"kind":"spatial_sweep","sections":[circle(1.)],
        "segments":[bezier(json!([[4,0],[8,3],[12,3]]),0.),bezier(json!([[4,0],[8,-3],[12,-3]]),90.),
        elbow(6.,90.,90.)]});
    let t = make(path, 0.01)?;
    let d = t.travel.as_ref().unwrap().spatial.as_ref().unwrap();
    assert!(select::distance(d.path[1].end_world_mm, [-3., 3., 24.]) < 1e-7);
    assert!(select::distance(d.path[2].end_world_mm, [3., 3., 30.]) < 1e-7);
    assert!(d.path[1].turn_deg.abs() < 1e-7);
    contains(t.measure(block([-40.; 3], [40.; 3]))?.1[0], reference(&t));
    Ok(())
}
fn guided(rail: Value, scaling: &str) -> Value {
    json!({"kind":"spatial_sweep","sections":[{"kind":"polygon","points_mm":[[-1,-0.5],[1,-0.5],[1,0.5],[-1,0.5]]}],
       "segments":[{"kind":"line","length_mm":12}],
       "guide":{"offset_mm":[1,0],"rail":rail,"scaling":scaling}})
}
#[test]
fn independent_rail_integrates_interior_scale_and_twist() -> Result<()> {
    for (mode, vol) in [("xy", 31.2), ("none", 24.)] {
        let spec = guided(json!([{"control_mm":[[1,1,4],[1,1,8],[1,0,12]]}]), mode);
        let t = make(spec, 0.004)?;
        assert!((reference(&t) - vol).abs() < 1e-8);
        let travel = t.travel.as_ref().unwrap();
        assert_eq!(travel.spatial.as_ref().unwrap().scaled, mode == "xy");
        assert_eq!(travel.report["end_scale"], 1.);
        let frames = travel.report["frames"].as_array().unwrap();
        let mid = &frames[frames.len() / 2];
        assert!((mid["x"][1].as_f64().unwrap() - 0.6).abs() < 1e-9);
        contains(
            t.measure(block([-3., -3., 0.], [3., 3., 6.]))?.1[0],
            vol / 2.,
        );
    }
    Ok(())
}
#[test]
fn independent_rail_spans_change_plane_at_a_shared_tangent() -> Result<()> {
    let spec = guided(
        json!([{"control_mm":[[1,0.5,1],[1,1,3],[1,1,5]]},
        {"control_mm":[[1,1,6],[0,1,9],[-1,1,12]]}]),
        "xy",
    );
    let t = make(spec, 0.005)?;
    let d = t.travel.as_ref().unwrap().spatial.as_ref().unwrap();
    assert_eq!(d.rail.as_ref().unwrap().len(), 2);
    let r = &t.travel.as_ref().unwrap().report;
    assert!((r["end_scale"].as_f64().unwrap() - 2_f64.sqrt()).abs() < 1e-10);
    contains(t.measure(block([-3.; 3], [20.; 3]))?.1[0], reference(&t));
    Ok(())
}
#[test]
fn spatial_reject_invalid_free_curves_and_guides() {
    for poles in [
        json!([[1, 1], [2, 3], [3, 4]]),
        json!([[1, 0], [0, 0], [0, 0]]),
        json!([[3, 0], [-1, 0], [2, 0]]),
        json!([[1, 0], [1, 10], [2, 12]]),
    ] {
        assert!(make(json!({"kind":"spatial_sweep","sections":[circle(2.)],"segments":[bezier(poles,0.)]}),0.01).is_err());
    }
    for rail in [
        json!([{"control_mm":[[1,1,4],[1,1,8],[1,0,11]]}]),
        json!([{"control_mm":[[1,1,4],[1,1,3],[1,0,12]]}]),
        json!([{"control_mm":[[1,1,4],[2,1,8],[1,0,12]]}]),
        json!([{"control_mm":[[1,0,4],[-1,0,8],[-1,0,12]]}]),
        json!([{"control_mm":[[1,1,1],[1,1,3],[1,0,5]]},{"control_mm":[[1,1,6],[1,1,9],[1,0,12]]}]),
    ] {
        assert!(make(guided(rail, "xy"), 0.02).is_err());
    }
}

fn bent(segments: Value, rail: Value, mode: &str) -> Value {
    json!({"kind":"spatial_sweep","sections":[circle(2.)],"segments":segments,
        "guide":{"offset_mm":[1,0],"rail":rail,"scaling":mode}})
}
#[test]
fn independent_guide_offset_parabola_in_oblique_frame() -> Result<()> {
    let primary = bezier(json!([[4, 0], [8, 1], [12, 3]]), 0.);
    let spec = bent(
        json!([primary]),
        json!([{"control_mm":[[1,0,4],[1,1,8],[1,3,12]]}]),
        "xy",
    );
    let cut: Machining = serde_json::from_value(
        json!({"name":"Curve","participants":["Leaf"],"origin_mm":[3,4,5],"direction":[0,1,0],"x_direction":[0,0,1],"profile":spec,"chord_mm":0.005}),
    )?;
    let tool = cut.tool()?;
    let r = &tool.travel.as_ref().unwrap().report;
    let volume = PI * 6. * (1.25_f64.sqrt() + 2. * 0.5_f64.asinh());
    assert!((reference(&tool) - volume).abs() < 1e-7);
    let frames = r["frames"].as_array().unwrap();
    let rail = r["pairing"]["rail_points_world_mm"].as_array().unwrap();
    assert_eq!(frames.len(), rail.len());
    for (frame, p) in frames.iter().zip(rail) {
        let c: P3 = serde_json::from_value(frame["origin_mm"].clone())?;
        assert!(select::distance(add(c, [0., 0., 1.]), serde_json::from_value(p.clone())?) < 1e-7);
    }
    contains(tool.measure(block([-40.; 3], [40.; 3]))?.1[0], volume);
    Ok(())
}
#[test]
fn independent_arc_guide_matches_eccentric_revolution() -> Result<()> {
    let mut spec = bent(
        json!([elbow(10., 90., 0.)]),
        json!([{"control_mm":[[0,1,4],[0,6,8],[0,10,8]]}]),
        "none",
    );
    spec["sections"][0]["center_mm"] = json!([0, 0.25]);
    spec["sections"][0]["diameter_mm"] = json!(1.5);
    spec["guide"]["offset_mm"] = json!([0, 1]);
    let t = make(spec.clone(), 0.008)?;
    let volume = PI * 0.75_f64.powi(2) * (10. - 0.25) * PI / 2.;
    assert!((reference(&t) - volume).abs() < 1e-7);
    contains(
        t.measure(block([-2., -2., -2.], [2., 15., 15.]))?.1[0],
        volume,
    );
    spec["guide"]["scaling"] = json!("xy");
    let enlarged = make(spec, 0.008)?;
    assert!(reference(&enlarged) > volume * 2.);
    contains(
        enlarged.measure(block([-30.; 3], [30.; 3]))?.1[0],
        reference(&enlarged),
    );
    Ok(())
}
#[test]
fn curved_pair_handles_staggered_joins() -> Result<()> {
    let p = bezier(json!([[4, 0], [8, 2], [12, 2]]), 0.);
    let segments = json!([{"kind":"line","length_mm":2},p]);
    let rail = json!([{"control_mm":[[1,0,1],[1,0,3],[1,1,6]]},
        {"control_mm":[[1,2,9],[1,2,11],[1,2,14]]}]);
    let t = make(bent(segments, rail, "xy"), 0.01)?;
    let r = &t.travel.as_ref().unwrap().report;
    assert_eq!(r["pairing"]["spans"], 3);
    for (a, b) in r["frames"]
        .as_array()
        .unwrap()
        .iter()
        .zip(r["pairing"]["rail_points_world_mm"].as_array().unwrap())
    {
        let p: P3 = serde_json::from_value(a["origin_mm"].clone())?;
        let x: P3 = serde_json::from_value(a["x"].clone())?;
        let scaled = mul(x, a["scale"].as_f64().unwrap());
        assert!(select::distance(add(p, scaled), serde_json::from_value(b.clone())?) < 1e-7);
    }
    Ok(())
}
#[test]
fn independent_guide_rejects_ambiguous_or_collapsed_pairing() {
    let primary = json!([elbow(10., 90., 0.)]);
    for control in [
        json!([[1, 0, 4], [1, 6, 10], [1, 9, 10]]),
        json!([[1, 0, -3], [1, 8, 10], [1, 10, 10]]),
        json!([[1, 0, 6], [1, 11, 10], [1, 10, 10.5]]),
        json!([[1, 0, 6], [1, 8, 10], [1, 10, 10, 1]]),
        json!([[1, 0, 4], [1, 6, 0], [1, 10, 0]]),
        json!([[1, 0, 4], [2, 6, 10], [1, 10, 10]]),
    ] {
        let spec = bent(primary.clone(), json!([{"control_mm":control}]), "xy");
        assert!(make(spec.clone(), 0.01).is_err(), "{spec}");
    }
}

fn space_curve() -> Value {
    json!({"kind":"bezier_3d","control_mm":[[0,0,4],[4,0,8],[12,8,12]]})
}
fn ph_profile() -> Value {
    json!({"kind":"spatial_sweep","sections":[circle(2.)],"segments":[space_curve()]})
}
#[test]
fn nonplanar_rotation_minimizing_frame_has_closed_form() -> Result<()> {
    // C'=12(2t,2t²,1), speed=12(1+2t²), length=20.
    let t = make(ph_profile(), 0.01)?;
    let r = &t.travel.as_ref().unwrap().report;
    assert_eq!(r["space_curves"]["needs_sources"], true);
    assert!((reference(&t) - 20. * PI).abs() < 1e-7);
    let q = 2_f64.sqrt();
    for f in r["frames"].as_array().unwrap() {
        let c: P3 = serde_json::from_value(f["origin_mm"].clone())?;
        let u = c[2] / 12.;
        let d = 1. + 2. * u * u;
        let [x, y, z] = [2. * u / d, 2. * u * u / d, 1. / d];
        let (s, h) = (2. * u.atan() - q * (q * u).atan()).sin_cos();
        let k = (x * h + y * s) / (1. + z);
        let want = [h - x * k, s - y * k, -x * h - y * s];
        assert!(select::distance(want, serde_json::from_value(f["x"].clone())?) < 1e-9);
    }
    contains(t.measure(block([-20.; 3], [20.; 3]))?.1[0], 20. * PI);
    Ok(())
}
#[test]
fn split_space_cubic_preserves_eccentric_volume_and_axes() -> Result<()> {
    let mut p = ph_profile();
    p["sections"][0]["center_mm"] = json!([0.4, -0.35]);
    let a = make(p.clone(), 0.006)?;
    p["segments"] = json!([
       {"kind":"bezier_3d","control_mm":[[0,0,2],[1,0,4],[3,1,6]]},
       {"kind":"bezier_3d","control_mm":[[5,2,8],[8,4,10],[12,8,12]]}]);
    let b = make(p, 0.02)?;
    assert!((reference(&a) - reference(&b)).abs() < 1e-8);
    assert!((reference(&a) - 20. * PI).abs() > 0.01);
    for key in ["end_x_direction", "end_y_direction", "end_tangent"] {
        let get = |t: &Tool| {
            serde_json::from_value::<P3>(t.travel.as_ref().unwrap().report[key].clone()).unwrap()
        };
        assert!(select::distance(get(&a), get(&b)) < 1e-9);
    }
    Ok(())
}
#[test]
fn nonplanar_spine_and_rail_keep_both_bindings() -> Result<()> {
    let mut p = bent(
        json!([space_curve()]),
        json!([{"spatial":true,"control_mm":[[1,0,4],[5,0,8],[13,7,12]]}]),
        "xy",
    );
    let mut input =
        json!({"occurrence":["Route:1","Path:1"],"sketch":"Guide","index":1,"spline":"fixed"});
    p["segments"][0]["source_3d"] = input.clone();
    input["index"] = json!(2);
    p["guide"]["rail"][0]["source_3d"] = input.clone();
    let t = make(p, 0.02)?;
    let r = &t.travel.as_ref().unwrap().report;
    assert_eq!(r["space_curves"]["bindings"], 2);
    assert_eq!(r["rail_segments"][0]["source_3d"], input);
    assert!((r["end_scale"].as_f64().unwrap() - 2_f64.sqrt()).abs() < 1e-9);
    Ok(())
}
#[test]
fn nonplanar_rejects_invalid_sources_tangents_and_envelopes() {
    for bad in [
        json!({"occurrence":[],"sketch":"Curve","index":1,"spline":"fixed"}),
        json!({"occurrence":"S:1","sketch":"Curve","index":0,"spline":"control_point"}),
    ] {
        let mut p = ph_profile();
        p["segments"][0]["source_3d"] = bad;
        assert!(make(p, 0.02).is_err());
    }
    for poles in [
        json!([[1, 0, 4], [4, 0, 8], [12, 8, 12]]),
        json!([[0, 0, 4], [4, 0, 8], [4, 0, 8]]),
        json!([[0, 0, 0.1], [4, 0, 8], [12, 8, 12]]),
    ] {
        let mut p = ph_profile();
        p["segments"][0]["control_mm"] = poles;
        assert!(make(p, 0.02).is_err());
    }
}

#[test]
fn split_sweep_transport_and_quantity() -> Result<()> {
    let mut cut: Value = serde_json::from_str(include_str!(
        "../../../../../validation/space/ManifoldBend.json"
    ))?;
    let profile = &mut cut["cut"]["profile"];
    for sign in [-1., 1.] {
        profile["segments"][1]["angle_deg"] = json!(90. * sign);
        let tool = make(profile.clone(), 0.01)?;
        assert!((reference(&tool) - 4. * (16. + 8. * PI)).abs() < 1e-7);
        let stages = &tool
            .travel
            .as_ref()
            .unwrap()
            .spatial
            .as_ref()
            .unwrap()
            .stages;
        assert_eq!(stages.len(), 5);
        assert_eq!(stages[0].name, "Cut");
        assert_eq!(stages[4].name, "Cut_05");
        let f = stages[4].frame;
        assert!(select::distance(f.origin, [7., sign * 20., 15.]) < 1e-7);
        assert!(select::distance(f.z, [1., 0., 0.]) < 1e-7);
        assert!(select::distance(f.x, [0., -sign, 0.]) < 1e-7);
        assert!(select::distance(f.y, [0., 0., -sign]) < 1e-7);
    }
    profile["guide"] = json!({"offset_mm":[1,0]});
    assert!(make(profile.clone(), 0.01).is_err());
    Ok(())
}

#[test]
fn bounded_3d_biarc_chain() -> Result<()> {
    let cut: Value = serde_json::from_str(include_str!(
        "../../../../../validation/space/FittedChannel.json"
    ))?;
    let mut p = cut["cut"]["profile"].clone();
    for tolerance in [0.2, 0.05, 0.01, 0.005] {
        p["biarc_tolerance_mm"] = json!(tolerance);
        let tool = make(p.clone(), 0.01)?;
        let travel = tool.travel.as_ref().unwrap();
        let fit = &travel.report["biarc_fit"];
        let bound = fit["path_bound_mm"].as_f64().unwrap();
        assert!(bound <= tolerance && bound > 0.);
        assert_eq!(fit["mapping"].as_array().unwrap().len(), 2);
        let data = travel.spatial.as_ref().unwrap();
        assert!(data.path.len() >= 4 && data.path.len() <= 64);
        assert_eq!(data.stages.len(), data.path.len());
        assert!(select::distance(data.path.last().unwrap().end_world_mm, [12., 8., 12.]) < 1e-7);
        // Independent analytic cubic C(t) = (12t²,8t³,12t).
        for i in 0..=1024 {
            let t = i as f64 / 1024.;
            let point = [12. * t * t, 8. * t * t * t, 12. * t];
            let nearest = data
                .path
                .iter()
                .map(|leg| {
                    let theta = leg.turn_deg.to_radians();
                    let r = leg.length_mm / theta;
                    let d = sub(point, leg.start_world_mm);
                    let u = dot(d, leg.tangent)
                        .atan2(r - dot(d, leg.normal))
                        .clamp(0., theta);
                    select::distance(
                        d,
                        add(
                            mul(leg.tangent, r * u.sin()),
                            mul(leg.normal, r * (1. - u.cos())),
                        ),
                    )
                })
                .fold(f64::INFINITY, f64::min);
            assert!(nearest <= bound, "{nearest} > {bound} at {t}");
        }
    }
    for tol in [-1., 0., 1e-7, 11.] {
        p["biarc_tolerance_mm"] = json!(tol);
        assert!(make(p.clone(), 0.01).is_err());
    }
    p["biarc_tolerance_mm"] = json!(0.05);
    p["split_features"] = json!(false);
    assert!(make(p.clone(), 0.01).is_err());
    p["split_features"] = json!(true);
    p["segments"][1] = json!({"kind":"line","length_mm":4});
    assert!(make(p.clone(), 0.01).is_err());
    Ok(())
}
