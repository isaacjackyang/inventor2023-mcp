use super::*;

fn request_for(t: &[Facet]) -> MeshPartition {
    MeshPartition {
        input: MeshInput::Triangles {
            triangles_mm: t.to_vec(),
        },
        max_perimeter_mm: 60.,
        planarity_mm: None,
        region_faces: None,
        nested_voids: None,
        infer_regions: None,
        infer_mixed_rims: None,
        weld_mm: None,
        fill_loops: None,
        fingerprint: None,
    }
}
fn confirm(mut p: MeshPartition, v: &Value, ids: &[i32]) -> Result<Value> {
    p.fill_loops = Some(ids.to_vec());
    p.fingerprint = Some(v["fingerprint"].as_str().unwrap().to_string());
    mesh_repair(p)
}
fn cube(delta: P3) -> Vec<Facet> {
    let mut c = Seed::Box { size_mm: [10.; 3] }.generate().unwrap();
    for p in &mut c.v {
        *p = add(*p, delta);
    }
    exchange::triangles(&c)
}
fn volume(v: &Value) -> f64 {
    v["repair"]["metrics"]["volume_mm3"].as_f64().unwrap()
}

#[test]
fn review_all_original_faces_and_explicitly_close() -> Result<()> {
    let mut t = cube([0.; 3]);
    t.drain(2..4);
    t[0].swap(0, 1);
    let [a, b, c] = t[1];
    t.extend([[b, c, a], [c, b, a], [a, a, b], [a, b, mul(add(a, b), 0.5)]]);
    let preview = mesh_repair(request_for(&t))?;
    assert_eq!(preview["repairable"], true, "{preview}");
    assert!(preview.pointer("/repair").is_none() && preview.pointer("/preview/shape").is_none());
    assert_eq!(preview["cleanup"]["degenerate_faces"], json!([13, 14]));
    assert_eq!(preview["cleanup"]["duplicate_faces"], json!([11, 12]));
    assert_eq!(preview["cleanup"]["opposite_duplicates"], json!([12]));
    assert_eq!(preview["cleanup"]["flipped_faces"], json!([1]));
    assert_eq!(preview["cleanup"]["boundary_edges"], 4);
    assert_eq!(preview["loops"][0]["perimeter_mm"], 40.);
    assert_eq!(preview["loops"][0]["plane_deviation_mm"], 0.);
    assert!(!preview["warnings"].as_array().unwrap().is_empty());
    let repeated = mesh_repair(request_for(&t))?;
    assert_eq!(repeated, preview);
    for ids in [vec![], vec![1, 1], vec![0], vec![2]] {
        assert!(confirm(request_for(&t), &preview, &ids).is_err());
    }
    let v = confirm(request_for(&t), &preview, &[1])?;
    assert!((volume(&v) - 1000.).abs() < 1e-9);
    assert_eq!(v["repair"]["metrics"], preview["preview"]["metrics"]);
    assert_eq!(v["repair"]["triangles_within_native_limit"], true);
    assert_eq!(v["cleanup"]["intersections"], 0);
    Ok(())
}

#[test]
fn guard_binds_discarded_geometry_order_and_limits() -> Result<()> {
    let mut t = cube([0.; 3]);
    t.push(t[0]);
    let p = mesh_repair(request_for(&t))?;
    assert_eq!(p["loops"], json!([]));
    for i in 0..3 {
        let mut changed = request_for(&t);
        match i {
            0 => changed.max_perimeter_mm += 1.,
            1 => changed.weld_mm = Some(0.001),
            _ => changed.planarity_mm = Some(0.),
        }
        assert!(confirm(changed, &p, &[]).is_err());
    }
    let mut invalid = request_for(&t);
    invalid.fill_loops = Some(vec![]);
    assert!(mesh_repair(invalid).is_err());
    t[12] = t[1];
    assert!(confirm(request_for(&t), &p, &[]).is_err());
    t[12] = t[0];
    t.swap(0, 1);
    assert!(confirm(request_for(&t), &p, &[]).is_err());
    Ok(())
}

#[test]
fn two_rims_and_inward_shell() -> Result<()> {
    let mut t = cube([0.; 3]);
    for s in &mut t {
        s.swap(1, 2);
    }
    let closed = mesh_repair(request_for(&t))?;
    assert_eq!(
        closed["cleanup"]["flipped_faces"].as_array().unwrap().len(),
        12
    );
    assert!((volume(&confirm(request_for(&t), &closed, &[])?) - 1000.).abs() < 1e-9);
    let sleeve = &t[4..];
    let p = mesh_repair(request_for(sleeve))?;
    assert_eq!(p["loops"].as_array().unwrap().len(), 2);
    assert!(confirm(request_for(sleeve), &p, &[2]).is_err());
    assert!((volume(&confirm(request_for(sleeve), &p, &[2, 1])?) - 1000.).abs() < 1e-9);
    Ok(())
}

#[test]
fn block_large_or_warped_holes() -> Result<()> {
    let mut t = cube([0.; 3]);
    t.drain(2..4);
    let mut p = request_for(&t);
    p.max_perimeter_mm = 39.999;
    let large = mesh_repair(p)?;
    assert_eq!(large["loops"][0]["eligible"], false);
    for q in t.iter_mut().flatten() {
        if *q == [5.; 3] {
            q[2] += 0.25;
        }
    }
    let warped = mesh_repair(request_for(&t))?;
    assert_eq!(warped["repairable"], false);
    assert!(warped["loops"][0]["plane_deviation_mm"].as_f64().unwrap() > 0.001);
    assert!(confirm(request_for(&t), &warped, &[1]).is_err());
    Ok(())
}

#[test]
fn rotated_concave_rim_with_collinear_sample() -> Result<()> {
    // U shape has no valid fan from one rim vertex.
    let p = [
        [0., 0.],
        [5., 0.],
        [10., 0.],
        [10., 10.],
        [7., 10.],
        [7., 3.],
        [3., 3.],
        [3., 10.],
        [0., 10.],
    ]
    .map(|[x, y]| [0.6 * x, 0.8 * x, y]);
    let mut sides = vec![];
    let up = |p: P3| add(p, [-8., 6., 0.]);
    for (&a, &b) in p.iter().zip(p.iter().cycle().skip(1)) {
        sides.extend([[a, b, up(b)], [a, up(b), up(a)]]);
    }
    let plan = mesh_repair(request_for(&sides))?;
    assert_eq!(plan["repairable"], true, "{plan}");
    assert_eq!(plan["cleanup"]["cap_triangles"], 14);
    let out = confirm(request_for(&sides), &plan, &[1, 2])?;
    assert!((volume(&out) - 720.).abs() < 1e-9);
    Ok(())
}

#[test]
fn reject_crossing_and_backtracking_rims() {
    let limits = Limits {
        max_perimeter_mm: 100.,
        planarity_mm: 0.001,
        weld_mm: 0.,
    };
    for points in [
        [[0., 0., 0.], [6., 5., 0.], [0., 5., 0.], [3., 0., 0.]],
        [[0., 0., 0.], [6., 0., 0.], [2., 0., 0.], [0., 5., 0.]],
    ] {
        assert!(
            cap::inspect(1, 0, &[0, 1, 2, 3], &points, &limits)
                .1
                .is_err()
        );
    }
}

#[test]
fn weld_is_strict_and_requires_a_unique_seam() -> Result<()> {
    let mut t = cube([0.; 3]);
    let target = t[11][2];
    let split = add(target, [0.125, 0., 0.]);
    t[11][2] = split;
    let mut p = request_for(&t);
    p.weld_mm = Some(0.125);
    let exact = mesh_repair(p)?;
    assert_eq!(exact["cleanup"]["welded_vertices"], 0);
    assert_eq!(exact["repairable"], false);
    let mut p = request_for(&t);
    p.weld_mm = Some(0.126);
    let seam = mesh_repair(p)?;
    assert_eq!(seam["repairable"], true, "{seam}");
    assert_eq!(seam["cleanup"]["welds"], json!([[split, target]]));
    assert_eq!(seam["cleanup"]["boundary_edges"], 0);
    assert!(confirm(request_for(&t), &seam, &[]).is_err());
    t.push([add(target, [0.18, 0., 0.]), [8., 10., 3.], [12., 9., 2.]]);
    let mut p = request_for(&t);
    p.weld_mm = Some(0.126);
    let ambiguous = mesh_repair(p)?;
    assert_eq!(ambiguous["repairable"], false);
    assert!(
        ambiguous["blockers"][0]
            .as_str()
            .unwrap()
            .contains("Ambiguous weld")
    );
    Ok(())
}

#[test]
fn branching_edges_pinches_and_nonorientable_strip() -> Result<()> {
    let mut t = cube([0.; 3]);
    t.push([t[0][0], t[0][1], [11., 0., 7.]]);
    let branch = mesh_repair(request_for(&t))?;
    assert_eq!(branch["cleanup"]["nonmanifold_edges"], 1);
    assert_eq!(branch["repairable"], false);
    t.pop();
    t.extend(cube([10.; 3]));
    let pinch = mesh_repair(request_for(&t))?;
    assert_eq!(pinch["cleanup"]["nonmanifold_vertices"], 1);
    assert_eq!(pinch["repairable"], false);
    let points = [
        [0., 0., 0.],
        [0., 0., 2.],
        [2., 0., 0.],
        [2., 0., 2.],
        [0., 2., 0.],
        [0., 2., 2.],
    ];
    // Three quads joined as a strip with one end reversed.
    let strip = [
        [0, 2, 3],
        [0, 3, 1],
        [2, 4, 5],
        [2, 5, 3],
        [4, 1, 0],
        [4, 0, 5],
    ]
    .map(|s| s.map(|i| points[i]));
    let moebius = mesh_repair(request_for(&strip))?;
    assert_eq!(moebius["cleanup"]["nonmanifold_vertices"], 0);
    assert_eq!(moebius["cleanup"]["orientable"], false);
    assert_eq!(moebius["repairable"], false);
    Ok(())
}

#[test]
fn outward_intersecting_shells_never_drop_other_islands() -> Result<()> {
    let mut t = cube([0.; 3]);
    let mut second = cube([5., 4., 3.]);
    for f in &mut second {
        f.swap(1, 2);
    }
    t.extend(second);
    let plan = mesh_repair(request_for(&t))?;
    assert_eq!(plan["cleanup"]["components"], 2);
    assert_eq!(plan["preview"]["method"], "positive_winding");
    let out = confirm(request_for(&t), &plan, &[])?;
    assert!((volume(&out) - 1790.).abs() < 1e-6);
    let mut inside = cube([0.; 3]);
    for x in inside.iter_mut().flatten() {
        // Entirely inside the first shell, separated from the second at x=0.
        *x = add(mul(*x, 0.1), [-2., 0., 0.]);
    }
    t.extend(inside);
    assert_eq!(mesh_repair(request_for(&t))?["repairable"], false);
    for shift in [10. + EPS / 10., 10.0001, 15.] {
        let mut separate = cube([0.; 3]);
        separate.extend(cube([shift, 0., 0.]));
        let mut request = request_for(&separate);
        request.weld_mm = Some(0.001);
        let blocked = mesh_repair(request)?;
        assert_eq!(blocked["repairable"], false);
        assert_eq!(blocked["cleanup"]["welded_vertices"], 0);
        assert!(confirm(request_for(&separate), &blocked, &[]).is_err());
    }
    Ok(())
}

#[test]
fn tiny_hole_and_above_native_budget() -> Result<()> {
    let mut t = cube([0.; 3]);
    t.remove(2);
    for v in t.iter_mut().flatten() {
        *v = mul(*v, 0.001);
    }
    let plan = mesh_repair(request_for(&t))?;
    assert_eq!(plan["cleanup"]["cap_triangles"], 1);
    let out = confirm(request_for(&t), &plan, &[1])?;
    assert!((volume(&out) - 1e-6).abs() < 1e-15);
    let shape = Seed::Sphere {
        radius_mm: 10.,
        segments: 32,
        rings: 18,
    }
    .generate()?;
    let dense = exchange::triangles(&shape);
    let p = mesh_repair(request_for(&dense))?;
    assert_eq!(p["preview"]["triangles_within_native_limit"], false, "{p}");
    Ok(())
}

#[test]
fn reject_empty_invalid_and_all_degenerate_inputs() -> Result<()> {
    assert!(mesh_repair(request_for(&[])).is_err());
    let flat = [[[0.; 3]; 3]];
    let p = mesh_repair(request_for(&flat))?;
    assert_eq!(p["repairable"], false);
    assert_eq!(p["cleanup"]["degenerate_faces"], json!([1]));
    assert!(mesh_repair(request_for(&[[[f64::NAN; 3]; 3]])).is_err());
    let mut invalid = request_for(&flat);
    invalid.weld_mm = Some(1.001);
    assert!(mesh_repair(invalid).is_err());
    Ok(())
}

#[test]
fn open_custom_triangles_check_indices_offset_and_edits() -> Result<()> {
    let mut c = Seed::Box { size_mm: [10.; 3] }.generate()?;
    c.f.remove(1);
    c.f = c.triangles().iter().map(|t| t.to_vec()).collect();
    let mut shape = exchange::shape(c);
    shape.origin_mm = Some([0., 0., 3.]);
    let plan = mesh_repair(MeshPartition {
        input: MeshInput::Shape { shape },
        ..request_for(&[])
    })?;
    assert_eq!(plan["repairable"], true);
    assert_eq!(plan["loops"][0]["bounds_mm"]["max"], json!([5., 5., 8.]));
    for i in [0, 4] {
        let invalid = Shape {
            seed: Seed::Custom {
                vertices_mm: vec![[0.; 3]; 3],
                faces: vec![vec![1, 2, i]],
            },
            edits: None,
            origin_mm: None,
        };
        assert!(shape_facets(&invalid).is_err());
    }
    let mut frame = Seed::Box { size_mm: [10.; 3] }.generate()?;
    frame.f = frame.triangles().iter().map(|t| t.to_vec()).collect();
    let mut with_edit = exchange::shape(frame);
    with_edit.edits = Some(vec![CageEdit::MoveVertices {
        vertices: vec![99],
        delta_mm: [1.; 3],
    }]);
    assert!(shape_facets(&with_edit).is_err());
    Ok(())
}

fn split(t: &[Facet], review: &Value, loops: &[i32]) -> Result<Value> {
    let mut p = request_for(t);
    p.fill_loops = Some(loops.to_vec());
    p.fingerprint = Some(review["fingerprint"].as_str().unwrap().to_owned());
    mesh_partition(p)
}

#[test]
fn capped_components_cross_each_other_only() -> Result<()> {
    for (shift, expected) in [([5., 4., 3.], 1790.), ([5., 0., 0.], 1500.)] {
        let mut t = cube([0.; 3]);
        t.drain(2..4);
        let mut other = cube(shift);
        other.drain(2..4);
        other[3].swap(0, 1);
        t.extend(other);
        let p = mesh_repair(request_for(&t))?;
        assert_eq!(p["repairable"], true, "{p}");
        assert_eq!(p["cleanup"]["verified_components"], 2);
        assert_eq!(p["preview"]["method"], "positive_winding");
        assert_eq!(p["loops"].as_array().unwrap().len(), 2);
        assert!(confirm(request_for(&t), &p, &[1]).is_err());
        let out = confirm(request_for(&t), &p, &[2, 1])?;
        assert!((volume(&out) - expected).abs() < 1e-6);
        let partition = mesh_partition(request_for(&t))?;
        assert_eq!(partition["partitionable"], false);
        assert!(split(&t, &partition, &[1, 2]).is_err());
    }
    Ok(())
}

#[test]
fn only_source_faces_may_form_a_shared_branch() -> Result<()> {
    let [a, b, c, d, e] = [
        [-1., 0., 0.],
        [1., 0., 0.],
        [0., 1., 0.],
        [0., -1., 0.],
        [0., 0., 1.],
    ];
    let tetra = |v, p, q| [[v, b, p], [b, v, q], [v, p, q], [b, q, p]];
    let first = tetra(a, [0., 1., -1.], [0., 2., -1.]);
    let second = |v| tetra(v, [0., -1., -1.], [0., -2., -1.]);
    let mut pair = first.to_vec();
    pair.extend(second(a));
    let good = mesh_partition(request_for(&pair))?;
    assert_eq!(good["partitionable"], true, "{good}");
    assert_eq!(good["cleanup"]["nonmanifold_edges"], 1);
    split(&pair, &good, &[])?;
    // Rotating the input can choose either cap diagonal. AB would enlarge
    // the existing branch. CD would cross it in the face interiors.
    let mut pyramid = [[c, a, e], [a, d, e], [d, b, e], [b, c, e]];
    for i in 0..4 {
        let mut raw = pair.clone();
        raw.extend(pyramid);
        let plan = mesh_partition(request_for(&raw))?;
        assert_eq!(plan["partitionable"], false);
        let reason = plan["blockers"][0].as_str().unwrap();
        assert!(
            reason.contains(if i % 2 == 0 {
                "branch edge"
            } else {
                "intersect"
            }),
            "{reason}"
        );
        assert!(split(&raw, &plan, &[1]).is_err());
        pyramid.rotate_left(1);
    }
    // Closing the crack in the first tetrahedron would also weld two
    // unrelated closed edges, turning them into a new branch.
    let near = [-1., 0., 0.0001];
    let mut raw = first.to_vec();
    raw[2][0] = near;
    raw.extend(second(near));
    let mut req = request_for(&raw);
    req.weld_mm = Some(0.001);
    let plan = mesh_partition(req)?;
    assert_eq!(plan["partitionable"], false);
    assert!(
        plan["blockers"][0]
            .as_str()
            .unwrap()
            .contains("branch edge")
    );
    assert_eq!(plan["cleanup"]["welded_vertices"], 0);
    Ok(())
}

#[test]
fn branched_and_pinched_closed_solids_preserve_every_face() -> Result<()> {
    for (delta, bad_edges, bad_vertices) in [
        ([10., 10., 0.], 1, 2),
        ([10.; 3], 0, 1),
        ([13., 0., 0.], 0, 0),
    ] {
        let mut t = cube([0.; 3]);
        let mut b = cube(delta);
        for t in &mut b {
            t.swap(1, 2);
        }
        t.extend(b);
        let single = mesh_repair(request_for(&t))?;
        assert_eq!(single["repairable"], false);
        let p = mesh_partition(request_for(&t))?;
        assert_eq!(p["partitionable"], true, "{p}");
        assert_eq!(p["cleanup"]["nonmanifold_edges"], bad_edges);
        assert_eq!(p["cleanup"]["nonmanifold_vertices"], bad_vertices);
        assert_ne!(p["fingerprint"], single["fingerprint"]);
        assert!(split(&t, &single, &[]).is_err());
        assert!(confirm(request_for(&t), &p, &[]).is_err());
        assert!(split(&t, &p, &[1]).is_err());
        let output = split(&t, &p, &[])?;
        for i in 0..2 {
            assert!(p["regions"][i].pointer("/shape").is_none());
            let row = &output["regions"][i];
            assert_eq!(row["id"], i + 1);
            assert_eq!(
                row["source_faces"],
                json!(((12 * i + 1)..=(12 * i + 12)).collect::<Vec<_>>())
            );
            assert_eq!(row["metrics"], p["regions"][i]["metrics"]);
            let s: Shape = serde_json::from_value(row["shape"].clone())?;
            let m = s.build()?;
            m.check_intersections()?;
            assert!((m.volume - 1000.).abs() < 1e-6);
        }
    }
    Ok(())
}

#[test]
fn region_openings_require_a_single_global_review() -> Result<()> {
    let mut t = cube([0.; 3]);
    t.drain(2..4);
    let mut b = cube([10., 10., 0.]);
    b.drain(2..4);
    t.extend(b);
    let p = mesh_partition(request_for(&t))?;
    assert_eq!(p["partitionable"], true, "{p}");
    for i in 0usize..2 {
        assert_eq!(p["loops"][i]["component"], i + 1);
        assert_eq!(p["regions"][i]["loop_ids"], json!([i + 1]));
    }
    assert_eq!(p["cleanup"]["cap_triangles"], 4);
    for ids in [vec![], vec![1], vec![1, 1], vec![0, 1], vec![1, 2, 3]] {
        assert!(split(&t, &p, &ids).is_err());
    }
    assert_eq!(
        split(&t, &p, &[2, 1])?["regions"].as_array().unwrap().len(),
        2
    );
    t.swap(0, 1);
    assert!(split(&t, &p, &[1, 2]).is_err());
    let mut small = request_for(&t);
    small.max_perimeter_mm = 39.;
    let rejected = mesh_partition(small)?;
    assert_eq!(rejected["partitionable"], false);
    assert_eq!(rejected["loops"][0]["eligible"], false);
    Ok(())
}

#[test]
fn nested_and_unpaired_regions_are_never_returned() -> Result<()> {
    let mut t = cube([0.; 3]);
    t.extend(cube([0.; 3]).into_iter().map(|f| f.map(|v| mul(v, 0.1))));
    let nested = mesh_partition(request_for(&t))?;
    assert_eq!(nested["partitionable"], false);
    assert!(nested["blockers"][0].as_str().unwrap().contains("Nested"));
    assert!(split(&t, &nested, &[]).is_err());
    t.truncate(12);
    t.push([t[0][0], t[0][1], [20., 10., 15.]]);
    let odd = mesh_partition(request_for(&t))?;
    assert_eq!(odd["partitionable"], false);
    assert!(
        odd["blockers"][0]
            .as_str()
            .unwrap()
            .contains("Ambiguous branch")
    );
    assert!(split(&t, &odd, &[]).is_err());
    Ok(())
}

#[test]
fn tangential_hidden_solid_cannot_disappear_in_union() -> Result<()> {
    let mut t = cube([0.; 3]);
    // The smaller box touches the top face without contributing new material.
    t.extend(
        cube([0.; 3])
            .into_iter()
            .map(|f| f.map(|v| add(mul(v, 0.5), [0., 0., 2.5]))),
    );
    let p = mesh_repair(request_for(&t))?;
    assert_eq!(p["repairable"], false, "{p}");
    assert!(confirm(request_for(&t), &p, &[]).is_err());
    let q = mesh_partition(request_for(&t))?;
    assert_eq!(q["partitionable"], false);
    Ok(())
}

// A pentagram bipyramid has a doubly covered core. Its outer boundary
// meets the five radial cuts at fractions alpha and 1-alpha of each edge.
fn pentagram(split: bool) -> Vec<Facet> {
    let p = |i: usize| {
        let angle = (2 * i % 5) as f64 * TAU / 5.;
        [10. * angle.cos(), 10. * angle.sin(), 0.]
    };
    let mut faces = Vec::new();
    for i in 0..5 {
        let (a, b) = (p(i), p(i + 1));
        let mut ring = vec![a];
        if split && i == 0 {
            ring.extend([0.45, 0.55].map(|t| add(a, mul(sub(b, a), t))));
        }
        ring.push(b);
        for edge in ring.windows(2) {
            faces.extend([
                [[0., 0., 3.], edge[0], edge[1]],
                [[0., 0., -3.], edge[1], edge[0]],
            ]);
        }
    }
    faces
}

#[test]
fn self_crossing_cap_is_checked_against_the_extracted_surface() -> Result<()> {
    let mut raw = pentagram(false);
    let original = raw.remove(0);
    let area = norm(normal(original)) / 2.;
    let alpha = (3. - 5_f64.sqrt()) / 2.;
    let volume_expected = 1000. * alpha * (TAU / 10.).sin();
    for i in 0..3 {
        if i == 1 {
            raw.reverse();
            raw.iter_mut().for_each(|t| t.swap(1, 2));
        }
        if i == 2 {
            for p in raw.iter_mut().flatten() {
                let [x, y, z] = *p;
                *p = [20. + 0.6 * x - 0.8 * y, -32. + 0.8 * x + 0.6 * y, z + 4.];
            }
        }
        let plan = mesh_repair(request_for(&raw))?;
        assert_eq!(plan["repairable"], true, "{plan}");
        let review = &plan["preview"]["winding_review"];
        assert_eq!(review["max_winding"], 2);
        assert_eq!(review["euler_characteristic"], 2);
        let cap = &review["caps"][0];
        assert_eq!(cap["loop_id"], 1);
        for (k, want) in [
            ("area_mm2", area),
            ("retained_area_mm2", 2. * alpha * area),
            ("buried_area_mm2", (1. - 2. * alpha) * area),
        ] {
            assert!((cap[k].as_f64().unwrap() - want).abs() < 1e-7);
        }
        let result = confirm(request_for(&raw), &plan, &[1])?;
        assert_eq!(&result["repair"]["winding_review"], review);
        assert!((volume(&result) - volume_expected).abs() < 1e-7);
        assert!(confirm(request_for(&raw), &plan, &[]).is_err());
    }
    Ok(())
}

#[test]
fn one_visible_cap_cannot_hide_a_buried_cap_in_the_same_shell() -> Result<()> {
    for mixed in [false, true] {
        let mut raw = pentagram(true);
        if mixed {
            raw.remove(9);
        }
        raw.remove(2);
        let plan = mesh_repair(request_for(&raw))?;
        assert_eq!(plan["repairable"], false, "{plan}");
        assert!(plan["blockers"].to_string().contains("buried"), "{plan}");
        assert!(plan.pointer("/preview").is_none());
        let ids: &[i32] = if mixed { &[1, 2] } else { &[1] };
        assert!(confirm(request_for(&raw), &plan, ids).is_err());
    }
    Ok(())
}

#[test]
fn coincident_patch_has_retained_but_no_exclusive_area() -> Result<()> {
    let mut raw = cube([0.; 3]);
    let mut stem = cube([0.; 3]);
    stem.drain(2..4);
    for [x, y, z] in stem.iter_mut().flatten() {
        *x *= 0.4;
        *y *= 0.4;
        *z = (*z - 5.) * 1.3 + 5.;
    }
    raw.extend(stem);
    let plan = mesh_repair(request_for(&raw))?;
    assert_eq!(plan["repairable"], true, "{plan}");
    let result = confirm(request_for(&raw), &plan, &[1])?;
    let cap = &result["repair"]["winding_review"]["caps"][0];
    for (k, want) in [
        ("retained_area_mm2", 16.),
        ("shared_area_mm2", 16.),
        ("exclusive_area_mm2", 0.),
        ("buried_area_mm2", 0.),
    ] {
        assert!((cap[k].as_f64().unwrap() - want).abs() < 1e-8);
    }
    assert!((volume(&result) - 1048.).abs() < 1e-7);
    Ok(())
}

#[test]
fn very_shallow_crossing_cannot_be_lost_with_or_without_an_opening() -> Result<()> {
    let mut base = cube([0.; 3]);
    for [x, y, z] in base.iter_mut().flatten() {
        *x *= 40000.;
        *y *= 40000.;
        *z = (*z - 5.) * 100.;
    }
    let mut lower = cube([0.; 3]);
    lower.drain(2..4);
    for [x, y, z] in lower.iter_mut().flatten() {
        *x *= 20000.;
        *y *= 20000.;
        *z = if *z > 0. { -5e-6 } else { -2300. };
    }
    let rim = [
        [-1e5, -1e5, -5e-6],
        [1e5, -1e5, -5e-6],
        [1e5, 1e5, -5e-6],
        [-1e5, 1e5, -5e-6],
    ];
    for i in 0..4 {
        lower.push([rim[i], rim[(i + 1) % 4], [0., 0., 5e-7]]);
    }
    for drop in [0, 2] {
        let mut raw = base.clone();
        raw.extend_from_slice(&lower[drop..]);
        let mut req = request_for(&raw);
        req.max_perimeter_mm = 1e6;
        let plan = mesh_repair(req)?;
        assert_eq!(plan["repairable"], false, "{plan}");
        assert!(
            plan["blockers"].to_string().contains("near-parallel"),
            "{plan}"
        );
    }
    Ok(())
}
#[test]
fn explicit_branch_assignment_rejects_incomplete_or_swapped_ownership() -> Result<()> {
    let ring = [[-2., -2., 0.], [2., -2., 0.], [2., 2., 0.], [-2., 2., 0.]];
    let mut raw = vec![];
    for z in [3., 5., -3., -5.] {
        for i in 0..4 {
            raw.push([ring[i], ring[(i + 1) % 4], [0., 0., z]]);
        }
    }
    let plain = mesh_partition(request_for(&raw))?;
    assert_eq!(plain["partitionable"], false);
    let groups = vec![(1..=8).collect::<Vec<_>>(), (9..=16).collect()];
    let request = |groups| {
        let mut p = request_for(&raw);
        p.region_faces = Some(groups);
        p
    };
    let plan = mesh_partition(request(groups.clone()))?;
    assert_eq!(plan["partitionable"], true, "{plan}");
    assert_eq!(plan["branch_resolution"]["assignment"], "region_faces");
    assert_ne!(plain["fingerprint"], plan["fingerprint"]);
    let mut ok = request(groups.clone());
    ok.fingerprint = Some(plan["fingerprint"].as_str().unwrap().to_owned());
    ok.fill_loops = Some(vec![]);
    let saved = mesh_partition(ok)?;
    for r in saved["regions"].as_array().unwrap() {
        assert!(!r["shape"].is_null());
        assert!((r["metrics"]["volume_mm3"].as_f64().unwrap() - 32. / 3.).abs() < 1e-8);
    }
    let mut stale = request(groups.clone());
    stale.region_faces.as_mut().unwrap().reverse();
    stale.fill_loops = Some(vec![]);
    stale.fingerprint = Some(plan["fingerprint"].as_str().unwrap().to_owned());
    assert!(mesh_partition(stale).is_err());
    for change in [0, 1, 2, 3, 4] {
        let mut bad = groups.clone();
        match change {
            0 => {
                bad[0].pop();
            }
            1 => bad[1][7] = 8,
            2 => bad[1][7] = 500,
            3 => {
                bad[0][7] = 9;
                bad[1][0] = 8;
            }
            _ => {
                bad[0][4..8].copy_from_slice(&[9, 10, 11, 12]);
                bad[1][..4].copy_from_slice(&[5, 6, 7, 8]);
            }
        }
        let plan = mesh_partition(request(bad))?;
        assert_eq!(plan["partitionable"], false, "{change}: {plan}");
    }
    assert!(mesh_repair(request(groups)).is_err());
    Ok(())
}

#[test]
fn explicit_voids_keep_islands_and_subtract_only_immediate_children() -> Result<()> {
    // Deliberately put the largest shell third, reverse every other face,
    // and include two distinct cavities, one surrounding an island.
    let mut t = vec![];
    for (scale, x) in [(0.1, -2.), (0.4, -2.), (1., 0.), (0.2, 2.)] {
        for (i, mut f) in cube([0.; 3]).into_iter().enumerate() {
            if i % 2 == 0 {
                f.swap(0, 1);
            }
            t.push(f.map(|p| add(mul(p, scale), [x, 0., 0.])));
        }
    }
    let opt = |raw: &[Facet]| {
        let mut p = request_for(raw);
        p.nested_voids = Some(true);
        p
    };
    let plan = mesh_partition(opt(&t))?;
    assert_eq!(plan["partitionable"], true, "{plan}");
    let m = &plan["material_plan"];
    assert_eq!(m["containment"][0]["parent"], 2);
    assert_eq!(m["containment"][0]["depth"], 2);
    assert_eq!(m["containment"][1]["role"], "void");
    assert_eq!(m["containment"][2]["role"], "material");
    assert_eq!(m["bodies"][0]["outer"], 1);
    assert_eq!(m["bodies"][0]["subtract"], json!([]));
    assert_eq!(m["bodies"][1]["outer"], 3);
    assert_eq!(m["bodies"][1]["subtract"], json!([2, 4]));
    assert!((m["bodies"][1]["area_mm2"].as_f64().unwrap() - 720.).abs() < 1e-8);
    assert!((m["net_volume_mm3"].as_f64().unwrap() - 929.).abs() < 1e-8);
    assert!(split(&t, &plan, &[]).is_err());
    let mut ok = opt(&t);
    ok.fingerprint = Some(plan["fingerprint"].as_str().unwrap().to_owned());
    ok.fill_loops = Some(vec![]);
    let saved = mesh_partition(ok)?;
    assert_eq!(saved["material_plan"], *m);
    assert!(mesh_repair(opt(&t)).is_err());
    let mut contact = cube([0.; 3]);
    contact.extend(cube([10.; 3]));
    let refused = mesh_partition(opt(&contact))?;
    assert_eq!(refused["partitionable"], false);
    assert!(refused["material_plan"].is_null());
    Ok(())
}

#[test]
fn infer_orientation_then_disjoint_solids_only_after_complete_search() -> Result<()> {
    let ring = [[-2., -2., 0.], [2., -2., 0.], [2., 2., 0.], [-2., 2., 0.]];
    let mut raw = vec![];
    // Interleave top and bottom so the first assignment is physically wrong.
    for z in [3., -5., -3., 5.] {
        for i in 0..4 {
            let mut face = [ring[i], ring[(i + 1) % 4], [0., 0., z]];
            if i % 2 == 1 {
                face.swap(0, 1);
            }
            raw.push(face);
        }
    }
    let settings = |faces: &[Facet]| {
        let mut p = request_for(faces);
        p.infer_regions = Some(true);
        p
    };
    let v = mesh_partition(settings(&raw))?;
    assert_eq!(v["partitionable"], true, "{v}");
    assert_eq!(v["branch_resolution"]["topological_candidates"], 3);
    assert_eq!(v["branch_resolution"]["overlapping_interiors"], 2);
    assert_eq!(v["branch_resolution"]["disjoint_candidates"], 1);
    assert_eq!(
        v["regions"][0]["source_faces"],
        json!([1, 2, 3, 4, 13, 14, 15, 16])
    );
    let default = mesh_partition(request_for(&raw))?;
    assert_eq!(default["partitionable"], false);
    assert_ne!(v["fingerprint"], default["fingerprint"]);
    let mut confirm = settings(&raw);
    confirm.fingerprint = Some(v["fingerprint"].as_str().unwrap().to_owned());
    confirm.fill_loops = Some(vec![]);
    let out = mesh_partition(confirm)?;
    assert_eq!(out["branch_resolution"], v["branch_resolution"]);
    assert_eq!(out["cleanup"]["verified_components"], 2);
    assert_eq!(out["regions"][1]["shape"]["seed"]["kind"], "custom");
    assert!(mesh_repair(settings(&raw)).is_err());
    let mut conflict = settings(&raw);
    conflict.nested_voids = Some(true);
    assert!(mesh_partition(conflict).is_err());
    raw.pop();
    let open = mesh_partition(settings(&raw))?;
    assert_eq!(open["partitionable"], false);
    assert!(open["regions"].as_array().unwrap().is_empty());
    Ok(())
}

#[test]
fn branch_sheet_caps_are_fixed_before_pairing_and_reviewed_together() -> Result<()> {
    let rim = [[-2., -2., 0.], [2., -2., 0.], [2., 2., 0.], [-2., 2., 0.]];
    let mut walls = vec![];
    for z in [2., -4., -2., 4.] {
        let open = rim.map(|[x, y, _]| [x / 2., y / 2., z]);
        for i in 0..4 {
            let j = (i + 1) % 4;
            walls.push([rim[i], rim[j], open[j]]);
            walls.push([rim[i], open[i], open[j]]);
        }
    }
    let settings = |facets: &[Facet]| {
        let mut p = request_for(facets);
        p.infer_regions = Some(true);
        p
    };
    let preview = mesh_partition(settings(&walls))?;
    assert_eq!(preview["partitionable"], true, "{preview}");
    assert_eq!(preview["branch_resolution"]["source_planar_rims"], 4);
    assert_eq!(preview["branch_resolution"]["topological_candidates"], 3);
    assert_eq!(preview["branch_resolution"]["disjoint_candidates"], 1);
    assert_eq!(preview["cleanup"]["cap_triangles"], 8);
    let approve = |ids| {
        let mut p = settings(&walls);
        p.fingerprint = Some(preview["fingerprint"].as_str().unwrap().to_owned());
        p.fill_loops = Some(ids);
        mesh_partition(p)
    };
    assert!(approve(vec![1, 2, 3]).is_err());
    let reviewed = approve(vec![4, 3, 2, 1])?;
    for r in reviewed["regions"].as_array().unwrap() {
        assert_eq!(r["loop_ids"].as_array().unwrap().len(), 2);
        assert_eq!(r["source_faces"].as_array().unwrap().len(), 16);
        assert!((r["metrics"]["volume_mm3"].as_f64().unwrap() - 56. / 3.).abs() < 1e-8);
    }
    // Even an otherwise allowable planarity tolerance cannot turn a
    // warped rim into evidence of unique branch ownership.
    for p in walls.iter_mut().flatten() {
        if *p == [1., 1., 4.] {
            p[2] += 0.0001;
        }
    }
    let warped = mesh_partition(settings(&walls))?;
    assert_eq!(warped["partitionable"], false);
    assert!(warped["branch_resolution"].is_null());
    Ok(())
}

#[test]
fn branch_endpoints_can_join_two_rim_sheets_only_by_opt_in() -> Result<()> {
    // The positive half is open at both ends, the negative half is
    // already capped. The two bent prisms share two vertical seams.
    let mut raw = vec![];
    for y in [1., 2., -1., -2.] {
        for x in [-2., 2.] {
            let [a, b, c, d] = [[x, 0., -1.], [0., y, -1.], [0., y, 1.], [x, 0., 1.]];
            raw.extend([[a, b, c], [a, c, d]]);
        }
    }
    let settings = |facets: &[Facet], mixed| MeshPartition {
        infer_regions: Some(true),
        infer_mixed_rims: mixed,
        ..request_for(facets)
    };
    let ambiguous = mesh_partition(settings(&raw, Some(true)))?;
    assert_eq!(ambiguous["partitionable"], false);
    for z in [-1., 1.] {
        for x in [-2., 2.] {
            raw.push([[x, 0., z], [0., -1., z], [0., -2., z]]);
        }
    }
    let strict = mesh_partition(settings(&raw, None))?;
    assert_eq!(strict["partitionable"], false);
    let preview = mesh_partition(settings(&raw, Some(true)))?;
    assert_eq!(preview["partitionable"], true, "{preview}");
    assert_ne!(preview["fingerprint"], strict["fingerprint"]);
    assert_eq!(preview["branch_resolution"]["mixed_planar_rims"], 2);
    assert_eq!(preview["cleanup"]["cap_triangles"], 4);
    let mut p = settings(&raw, Some(true));
    p.fingerprint = Some(preview["fingerprint"].as_str().unwrap().to_owned());
    p.fill_loops = Some(vec![2, 1]);
    let reviewed = mesh_partition(p)?;
    assert_eq!(reviewed["regions"].as_array().unwrap().len(), 2);
    for region in reviewed["regions"].as_array().unwrap() {
        assert!((region["metrics"]["volume_mm3"].as_f64().unwrap() - 4.).abs() < 1e-8);
    }
    Ok(())
}

#[test]
fn inferred_branch_exteriors_allow_strict_cavities_and_islands() -> Result<()> {
    let rim = [[-2., -2., 0.], [2., -2., 0.], [2., 2., 0.], [-2., 2., 0.]];
    let mut branch = vec![];
    for z in [3., -5., -3., 5.] {
        for i in 0..4 {
            branch.push([rim[i], rim[(i + 1) % 4], [0., 0., z]]);
        }
    }
    let nested = |facets: &[Facet]| {
        let mut p = request_for(facets);
        p.infer_regions = Some(true);
        p.nested_voids = Some(true);
        p
    };
    let block = |z: f64, side: f64| {
        cube([0.; 3])
            .into_iter()
            .map(move |f| f.map(|p| add([0., 0., z], mul(p, side / 10.))))
    };
    // Island before the cavity and the touching pair, so no implicit
    // assumption about region order can give the correct parent.
    let mut raw: Vec<_> = block(4., 0.1).collect();
    raw.extend(block(4., 0.4));
    raw.extend(&branch);
    raw.extend(block(-4., 0.3));
    let plan = mesh_partition(nested(&raw))?;
    assert_eq!(plan["partitionable"], true, "{plan}");
    let proof = &plan["branch_resolution"];
    assert_eq!(proof["topological_candidates"], 3);
    assert_eq!(proof["overlapping_interiors"], 2);
    assert_eq!(proof["branch_exteriors"], json!([3, 4]));
    assert_eq!(proof["disjoint_scope"], "branch_exteriors");
    let m = &plan["material_plan"];
    assert_eq!(m["containment"][0]["parent"], 2);
    assert_eq!(m["containment"][1]["parent"], 3);
    assert_eq!(m["containment"][4]["parent"], 4);
    assert_eq!(m["bodies"][0]["subtract"], json!([]));
    assert_eq!(m["bodies"][1]["subtract"], json!([2]));
    assert_eq!(m["bodies"][2]["subtract"], json!([5]));
    let expected = 64. / 3. - 0.064 - 0.027 + 0.001;
    assert!((m["net_volume_mm3"].as_f64().unwrap() - expected).abs() < 1e-8);
    let replay = || {
        let mut p = nested(&raw);
        p.fingerprint = Some(plan["fingerprint"].as_str().unwrap().to_owned());
        p.fill_loops = Some(vec![]);
        p
    };
    let ok = mesh_partition(replay())?;
    assert_eq!(ok["material_plan"], *m);
    assert_eq!(ok["cleanup"]["verified_components"], 5);
    assert_eq!(
        ok["regions"][2]["source_faces"],
        json!([25, 26, 27, 28, 37, 38, 39, 40])
    );
    assert_eq!(ok["regions"][3]["shape"]["seed"]["kind"], "custom");
    let mut stale = replay();
    stale.nested_voids = None;
    assert!(mesh_partition(stale).is_err());

    // Two material siblings sharing a rim may sit inside a detached
    // cavity. The direct cavities of each island remain local cutters.
    let mut enclosed = raw.clone();
    enclosed.extend(block(0., 12.));
    enclosed.extend(block(0., 16.));
    let islands = mesh_partition(nested(&enclosed))?;
    assert_eq!(islands["partitionable"], true, "{islands}");
    let mm = &islands["material_plan"];
    assert_eq!(mm["branch_islands"], json!([3, 4]));
    for i in [2, 3] {
        assert_eq!(mm["containment"][i]["depth"], 2);
        assert_eq!(mm["containment"][i]["parent"], 6);
    }
    assert_eq!(mm["bodies"][3]["subtract"], json!([6]));
    assert!((mm["net_volume_mm3"].as_f64().unwrap() - (4096. - 1728. + expected)).abs() < 1e-8);
    enclosed.extend(block(0., 18.));
    let odd = mesh_partition(nested(&enclosed))?;
    assert_eq!(odd["partitionable"], false);
    assert!(odd["material_plan"].is_null());

    // A branch at odd depth, a penetrating cutter and
    // a distant shell without a cavity must not produce material plans.
    for (z, side) in [(0., 20.), (4., 1.), (8., 0.4)] {
        let mut bad = branch.clone();
        bad.extend(block(z, side));
        let blocked = mesh_partition(nested(&bad))?;
        assert_eq!(blocked["partitionable"], false, "{blocked}");
        assert!(blocked["material_plan"].is_null());
    }
    Ok(())
}
