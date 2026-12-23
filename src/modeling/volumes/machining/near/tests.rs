use super::*;

fn frame() -> Frame {
    Frame {
        origin: [10., 20., 30.],
        x: [1., 0., 0.],
        y: [0., 1., 0.],
        z: [0., 0., 1.],
    }
}

#[test]
fn rectangular_slot_axes_and_sign() -> Result<()> {
    let mut pts = vec![[2., -4.], [6., -4.], [6., 3.], [2., 3.]];
    let slot = |v| Footprint::Polygon { vertices_mm: v };
    for sign in [1., -1.] {
        let (f, [a, b], len) = rectangle(&slot(pts.clone()), &frame(), [0., sign, 0.])?;
        assert_eq!(len, 7.);
        let origin = f.world([a, 0.]);
        let opposite = add(f.world([b, 0.]), mul(f.z, len));
        assert_eq!(
            if sign > 0. {
                (origin, opposite)
            } else {
                (opposite, origin)
            },
            ([16., 16., 30.], [12., 23., 30.])
        );
        pts.reverse();
    }
    assert!(rectangle(&slot(pts.clone()), &frame(), [0., 0., 1.]).is_err());
    pts[0][0] += 0.1;
    assert!(rectangle(&slot(pts), &frame(), [0., 1., 0.]).is_err());
    Ok(())
}
#[test]
fn exact_split_distinguishes_both_branches_and_reversed_poles() {
    let mut c = [[148., 4.], [172., 4.], [172., 20.], [148., 20.]];
    for _ in 0..2 {
        let mut halves = branches(c, [151., 160.]);
        assert_eq!(halves.len(), 2);
        halves.sort_by(|a, b| a[0][1].total_cmp(&b[0][1]));
        for (i, control_mm) in halves.into_iter().enumerate() {
            let shape = Shape::Cubic { control_mm };
            for j in 0..=30 {
                let x = 151. + 9. * f64::from(j) / 30.;
                let t = (1. - (1. - (x - 148.) / 18.).sqrt()) / 2.;
                let h = 4. + 16. * t * t * (3. - 2. * t);
                let expected = if i == 0 { h } else { 24. - h };
                assert!((shape.depth(x).unwrap() - expected).abs() < 1e-8);
            }
        }
        assert!(branches(c, [150., 166.]).is_empty());
        assert!(branches(c, [147., 164.]).is_empty());
        c.reverse();
    }
}
#[test]
fn reject_skewed_and_tapered_control_nets() -> Result<()> {
    let a = [
        [148., 0., 4.],
        [172., 0., 4.],
        [172., 0., 20.],
        [148., 0., 20.],
    ];
    let mut b = a.map(|p| add(p, [0., 40., 0.]));
    assert_eq!(strip([a, b])?.0, [0., 1., 0.]);
    b[2][0] += 0.1;
    assert!(strip([a, b]).is_err());
    assert!(strip([a, a.map(|p| add(p, [0., 40., 1.]))]).is_err());
    Ok(())
}
#[test]
fn detect_interior_start_plane_contacts() {
    let circle = Shape::Circular {
        center_mm: [2., 5.],
        radius_mm: 5.,
    };
    assert!(!circle.in_front([-1., 3.]));
    assert!(circle.in_front([-1., 1.]));
    assert!(!circle.in_front([-3., 1.]));
    let arc = |height| Shape::Cubic {
        control_mm: [[0., 3.], [1., height], [2., height], [3., 3.]],
    };
    assert!(!arc(-1.).in_front([0., 3.]));
    assert!(arc(-0.99).in_front([0., 3.]));
}
#[test]
fn nearest_sphere_uses_radial_distance_in_full_3d() {
    let s = Section {
        method: "revolve",
        associative: false,
        source_occurrence: OccPath(vec!["Ball".into()]),
        source_body: 1,
        source_face: 1,
        source_face_id: "id".into(),
        surface_type: 5896,
        frame: Frame {
            origin: [0.; 3],
            x: [0., 0., 1.],
            y: [0., -1., 0.],
            z: [1., 0., 0.],
        },
        width_range_mm: [0., 4.],
        length_mm: None,
        floor: Shape::Circular {
            center_mm: [0., 10.],
            radius_mm: 5.,
        },
    };
    for p in [[4., -7., 0.], [0., -7., 4.], [2.4, -7., 3.2]] {
        assert!((s.depth(p).unwrap() - 7.).abs() < 1e-8);
    }
    assert!(s.depth([5., 0., 0.]).is_none());
}
