use super::{
    Value,
    bezier::Cell,
    interval::I,
    search::{Best, Patch, Task},
};

const UNIT: I = I { lo: 0., hi: 1. };
const V: [f64; 4] = [0., 0., 1., 1.];

fn enclosed(row: &Value, x: f64) {
    assert_eq!(row["converged"], true, "{row}");
    assert!(
        row["lower"].as_f64().unwrap() <= x && row["upper"].as_f64().unwrap() >= x,
        "{row} expected {x}"
    );
}

// A non-symmetric trough extruded along Z. The 0.375 mm minimum and the
// maximum curvature of 0.2/mm lie at t=.417, between uniform samples.
fn trough() -> Patch {
    let mut xyz = vec![];
    let s = 0.417;
    for i in 0..4 {
        let t = f64::from(i);
        let h = 0.375 + 40. * (s * s - 2. * s * t / 3. + t * (t - 1.) / 6.);
        for z in [0., 0.6] {
            xyz.extend([2. * t / 3., h / 10., z]);
        }
    }
    let cells = Cell::from_net(
        [4, 2],
        [4, 2],
        &xyz,
        &[1.; 8],
        &[vec![0., 0., 0., 0., 1., 1., 1., 1.], V.to_vec()],
        [UNIT; 2],
    )
    .unwrap();
    Patch::new(1, cells.into_iter().next().unwrap(), -1.)
}

#[test]
fn off_grid_trough() {
    let roof = trough();
    let base = Patch::new(
        2,
        Cell::plane(
            [UNIT; 2],
            [[0., 0., 0.], [0., 0., 6.], [20., 0., 0.], [20., 0., 6.]],
        ),
        1.,
    );
    for (max, expected) in [(false, 0.), (true, 0.2)] {
        let result = Best::default().solve(
            [Task::Curvature(roof.clone(), max)],
            max,
            0.0005,
            6000,
            |_| true,
        );
        enclosed(&result, expected);
    }
    let result = Best::default().solve([Task::Wall(roof, base, 0.985)], false, 0.003, 6000, |_| {
        true
    });
    enclosed(&result, 0.375);
}

#[test]
fn no_trim_witness_or_singular_jacobian_stays_unknown() {
    let none = Best::default().solve([Task::Curvature(trough(), true)], true, 0.01, 16, |_| false);
    assert!(none["lower"].is_null() && !none["converged"].as_bool().unwrap());
    let flat = Patch::new(1, Cell::plane([UNIT; 2], [[0.; 3]; 4]), 1.);
    let singular = Best::default().solve([Task::Curvature(flat, true)], true, 0.01, 16, |_| true);
    assert!(singular["upper"].is_null() && !singular["converged"].as_bool().unwrap());
    let limited = Best::default().solve([Task::Curvature(trough(), true)], true, 1e-8, 1, |_| true);
    assert!(limited["lower"].as_f64().unwrap() <= 0.2 && limited["upper"].as_f64().unwrap() >= 0.2);
    assert_eq!(limited["stop"], "budget");
    assert_eq!(limited["converged"], false);
}

#[test]
fn positive_rational_quarter_cylinder() {
    let mut xyz = vec![];
    for [x, y] in [[0.4, 0.], [0.4, 0.4], [0., 0.4]] {
        for z in [0., 0.5] {
            xyz.extend([x, y, z]);
        }
    }
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let knots = [vec![0., 0., 0., 1., 1., 1.], V.to_vec()];
    let cells = Cell::from_net(
        [3, 2],
        [3, 2],
        &xyz,
        &[1., 1., w, w, 1., 1.],
        &knots,
        [UNIT; 2],
    )
    .unwrap();
    let cell = &cells[0];
    for i in 0..=64 {
        let jet = cell.jet(Some([f64::from(i) / 64., 0.25]));
        let [a, b] = jet.curvature();
        assert!(a.between(0.) && b.between(0.25), "{a:?} {b:?}");
        let [x, y, _] = jet.position;
        assert!((x.sq() + y.sq()).between(16.));
    }
    assert!(
        Cell::from_net(
            [3, 2],
            [3, 2],
            &xyz,
            &[1., 1., 0., w, 1., 1.],
            &knots,
            [UNIT; 2]
        )
        .is_err()
    );
}

#[test]
fn clipped_nonuniform_repeated_knot_blossom() {
    // A straight ramp using degree two Greville abscissae as controls.
    let u = vec![0., 0., 0., 0.125, 0.5, 0.5, 1., 1., 1.];
    let mut xyz = vec![];
    for i in 0..6 {
        let x = (u[i + 1] + u[i + 2]) * 0.5;
        for y in [0., 1.] {
            xyz.extend([x, y, x + y]);
        }
    }
    let trim = [I { lo: 0.1, hi: 0.91 }, I { lo: 0.23, hi: 0.99 }];
    let cells = Cell::from_net([3, 2], [6, 2], &xyz, &[1.; 12], &[u, V.to_vec()], trim).unwrap();
    assert_eq!(cells.len(), 3);
    assert_eq!(cells[0].uv[0].lo, trim[0].lo);
    assert_eq!(cells[2].uv[0].hi, trim[0].hi);
    for cell in cells {
        for child in cell.bisect(0).unwrap() {
            let [x, y] = child.center();
            let jet = child.jet(Some([x, y]));
            assert!(jet.position[0].between(x * 10.) && jet.position[2].between((x + y) * 10.));
            assert!(jet.curvature().iter().all(|k| k.between(0.)));
        }
    }
}
