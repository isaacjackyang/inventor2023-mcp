use super::{
    Value,
    bezier::Cell,
    interval::I,
    search::{Best, Patch, Task},
};

const UNIT: I = I { lo: 0., hi: 1. };
const V: [f64; 4] = [0., 0., 1., 1.];

#[test]
fn rational_collapsed_edge_requires_a_noncollinear_triangle() {
    let build = |z| {
        Cell::from_net(
            [2; 2],
            [2; 2],
            &[0., 0., 0., 0., 0., 0., 1., 1., 0., 2., 2., z],
            &[1., 2., 3., 0.75],
            &[V.to_vec(), V.to_vec()],
            [UNIT; 2],
        )
        .unwrap()
        .remove(0)
    };
    let c = build(1.);
    assert!(c.regularized() && c.jet(Some([0., 0.2])).normal().is_none());
    let n = c.jet(None).normal().unwrap();
    for t in [0.001, 0.3, 0.7, 0.9999] {
        let q = c.jet(Some([t, 0.7])).normal().unwrap();
        assert!(super::interval::dot(n, q).between(1.));
    }
    assert!(c.jet(None).curvature()[1].hi < 1e-12);
    assert!(!build(0.).jet(None).curvature()[1].finite());
}

// Degree-three with two runs of equal rows. The original station
// b=3u^2-2u^3 has zero speed at BOTH ends of a curved ruled surface.
#[test]
fn stationary_rulings_have_regular_one_sided_limits() {
    let mut xyz = vec![];
    for z in [0., 0., 0.6, 0.6] {
        for [x, y] in [[0., 0.], [0.5, 0.], [1., 0.5]] {
            xyz.extend([x, y, z]);
        }
    }
    let knots = [
        vec![0., 0., 0., 0., 1., 1., 1., 1.],
        vec![0., 0., 0., 1., 1., 1.],
    ];
    let build = |w: &[f64]| {
        Cell::from_net([4, 3], [4, 3], &xyz, w, &knots, [UNIT; 2])
            .unwrap()
            .remove(0)
    };
    let cell = build(&[1.; 12]);
    assert!(cell.regularized());
    assert!(cell.jet(Some([0., 0.5])).normal().is_none());
    assert!(cell.jet(Some([1., 0.5])).normal().is_none());
    assert!(cell.jet(None).normal().is_some());
    let [left, right] = cell.bisect(0).unwrap();
    for part in [left, right] {
        assert!(part.regularized() && part.jet(None).curvature()[1].finite());
        assert!(part.jet(Some(part.center())).position[2].between(
            6. * if part.center()[0] < 0.5 {
                0.15625
            } else {
                0.84375
            }
        ));
    }
    // x=10v, y=5v^2 gives curvature max 1/10 at v=0.
    let answer = Best::default().solve(
        [Task::Curvature(Patch::new(1, cell, 1.), true)],
        true,
        0.001,
        256,
        |_| true,
    );
    enclosed(&answer, 0.1);
    let mut changed = [1.; 12];
    changed[0] = 1f64.next_up();
    let unproven = build(&changed);
    assert!(!unproven.regularized());
    assert!(!unproven.jet(None).curvature()[1].finite());
}

#[test]
fn rational_stationary_corner_survives_subdivision_and_clipping() {
    let mut xyz = vec![];
    let mut w = vec![];
    for x in [0., 0., 1.] {
        for y in [0., 1., 1.] {
            xyz.extend([x, y, 0.]);
            w.push((1. + x) * (1. + y));
        }
    }
    let knots = vec![0., 0., 0., 1., 1., 1.];
    let mut c = Cell::from_net(
        [3, 3],
        [3, 3],
        &xyz,
        &w,
        &[knots.clone(), knots],
        [I { lo: 0., hi: 0.8 }, I { lo: 0.1, hi: 1. }],
    )
    .unwrap()
    .remove(0);
    assert!(c.jet(Some([0., 1.])).normal().is_none());
    for _ in 0..4 {
        c = c.bisect(0).unwrap()[0].bisect(1).unwrap()[1].clone();
    }
    let j = c.jet(None);
    assert!(j.normal().is_some() && j.curvature()[1].hi < 1e-8);
}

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
// The untrimmed carrier peaks at .417. Only t >= .5 survives.
// Test conservative handling of an unreadable boundary separately.
#[test]
fn trimming_excludes_outside_peak_but_keeps_uncertain_cells() {
    use super::search::{Domain, Sample};
    struct Half {
        edge: Vec<[I; 3]>,
    }
    impl Domain for Half {
        fn valid(&mut self, s: Sample) -> bool {
            s.uv[0] >= 0.5
        }
        fn excludes(&mut self, p: &Patch) -> bool {
            p.misses_edges(&self.edge) && !self.valid(p.center())
        }
    }
    let solve = |edge| {
        Best::default().solve(
            [Task::Curvature(trough(), true)],
            true,
            0.0005,
            2000,
            Half { edge },
        )
    };
    let boundary = [I::out(9.9999, 10.0001), I::out(-1., 20.), I::out(-1., 7.)];
    let slope = 4. * (0.5 - 0.417);
    let truth = 0.2 / (1_f64 + slope * slope).powf(1.5);
    let result = solve(vec![boundary]);
    assert!(result["trim_exclusions"].as_u64().unwrap() > 0, "{result}");
    enclosed(&result, truth);
    for edges in [vec![], vec![[I::ANY; 3]]] {
        let r = solve(edges);
        assert_eq!(r["trim_exclusions"], 0);
        assert_eq!(r["converged"], false);
    }
}

#[test]
fn a_trimmed_wall_retains_the_boundary_minimum() {
    use super::search::{Domain, Sample};
    struct Step;
    impl Domain for Step {
        fn valid(&mut self, s: Sample) -> bool {
            s.id == 2 || s.point[0] <= 1. || s.point[2] <= 1.
        }
        fn excludes(&mut self, p: &Patch) -> bool {
            let e = I::out(0.9999, 1.0001);
            p.id == 1
                && p.misses_edges(&[[e, I::ANY, I::ANY], [I::ANY, I::ANY, e]])
                && !self.valid(p.center())
        }
    }
    let a = Patch::new(
        1,
        Cell::plane(
            [UNIT; 2],
            [[0., 1., 0.], [0., 1., 3.], [3., 1., 0.], [3., 1., 3.]],
        ),
        -1.,
    );
    let b = Patch::new(
        2,
        Cell::plane(
            [UNIT; 2],
            [[2., 0., 2.], [2., 0., 2.1], [2.1, 0., 2.], [2.1, 0., 2.1]],
        ),
        1.,
    );
    let gap = Best::default().solve([Task::Wall(a, b, 0.985)], false, 0.025, 6000, Step);
    assert!(gap["trim_exclusions"].as_u64().unwrap() > 0, "{gap}");
    enclosed(&gap, 2_f64.sqrt());
}
