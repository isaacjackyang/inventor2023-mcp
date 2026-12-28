//! Independent contact of the rigid rear tooth corner with the inside of
//! the upper bar. The in-plane point models a resultant across the width.
//! Unlike a prescribed shoulder displacement, the bar applies both a force
//! and a nonzero moment at the shoulder.
use super::*;

request!(UpperContact {
    /// Keeper displacement from its seated location, 0..100000 mm.
    offset_mm:f64,
    /// Optional positive Young's modulus in MPa (N/mm²). Omit for normalized values only.
    youngs_modulus_mpa:Option<f64>,
    /// Optionally include sliding friction in the force and moment balance.
    sliding:Option<slip::Sliding>
});

const SCOPE: &str = "Static frictionless single upper-corner estimate in 2D. The centered rigid keeper acts downward on the rigid tooth. One resultant across the width, inextensible slender Euler-Bernoulli arm, linear elastic bending only. No insertion force, local pressure, yield, stability, history or multiple-contact solution.";

// p = sin(clockwise tip angle), x = horizontal span, h = distance from
// shoulder center to the corner. At horizontal coordinate X, moment balance
// gives d(sin(theta))/dX = curvature = F/EI * (x + hp - X).
// Integrate from the built-in end, imposing sin(theta(x))=p. Thus
// F/EI = 2p/(x² + 2hpx). The tip moment is Fhp, not zero.
fn integrals(x: f64, h: f64, p: f64) -> P2 {
    let q = x / (x + 2. * h * p);
    let mut arc = 0.;
    let mut drop = 0.;
    for i in 0..16 {
        for (node, w) in [
            (0.3399810435848563, 0.6521451548625461),
            (0.8611363115940526, 0.34785484513745385),
        ] {
            for u in [-node, node] {
                let t = (2. * f64::from(i) + 1. + u) / 32.;
                let s = p * t * (1. + q * (1. - t));
                let ds = w / (1. - s * s).sqrt();
                arc += ds;
                drop += s * ds;
            }
        }
    }
    [x * arc / 32., x * drop / 32.]
}

fn state(length: f64, h: f64, p: f64) -> [f64; 3] {
    // At fixed p the arc length is strictly increasing with span x.
    let mut lo = length * (1. - p * p).sqrt();
    let mut hi = length;
    for _ in 0..52 {
        let x = lo.midpoint(hi);
        if integrals(x, h, p)[0] < length {
            lo = x;
        } else {
            hi = x;
        }
    }
    let x = lo.midpoint(hi);
    let [arc, drop] = integrals(x, h, p);
    [x, arc, drop]
}

// Independent shooting check in arc-length coordinates. State is X, drop,
// clockwise angle and curvature, with X and drop positive right and down.
fn shoot(length: f64, load: f64, root_curvature: f64, eta: f64) -> [f64; 4] {
    let rate = |z: [f64; 4]| {
        let (s, c) = z[2].sin_cos();
        [c, s, z[3], load * (eta * s - c)]
    };
    let step = length / 256.;
    let mut z = [0., 0., 0., root_curvature];
    for _ in 0..256 {
        let offset = |k: [f64; 4], a: f64| std::array::from_fn(|j| z[j] + step * k[j] * a);
        let a = rate(z);
        let b = rate(offset(a, 0.5));
        let c = rate(offset(b, 0.5));
        let d = rate(offset(c, 1.));
        z = std::array::from_fn(|j| z[j] + step * (a[j] + 2. * b[j] + 2. * c[j] + d[j]) / 6.);
    }
    z
}

pub(super) fn solve_contact(pair: &Pair, query: UpperContact) -> Result<Value> {
    let eta = query
        .sliding
        .as_ref()
        .map(slip::Sliding::signed_ratio)
        .transpose()?
        .unwrap_or(0.);
    let scope = if query.sliding.is_some() {
        "Quasi-static single upper corner, assumed Coulomb sliding along the keeper ceiling. force_n is the normal component. The sliding direction is prescribed, with no sticking, inertia, multiple contacts, stability or material failure model. Rigid tooth, slender inextensible linear elastic arm. No stroke-wide insertion force prediction."
    } else {
        SCOPE
    };
    let offset = query.offset_mm;
    let young = query.youngs_modulus_mpa;
    ensure!(
        (0.0..=100000.).contains(&offset),
        "Expected contact offset in 0..100000 mm"
    );
    ensure!(
        young.is_none_or(|e| e.is_finite() && e > 0.),
        "Young's modulus must be positive in MPa"
    );
    let unresolved = |reason: &str| -> Result<Value> {
        Ok(
            json!({"status":"unresolved","reason":reason,"offset_mm":offset,
            "force_over_ei_per_mm2":null,"force_n":null,"scope":scope}),
        )
    };
    // Require the unloaded tooth actually to obstruct the keeper. This
    // rules out reporting a forced, separated state as passive contact.
    let rest = pair.sample(
        &SnapPosition {
            lift_mm: None,
            offset_mm: offset,
            deflection_mm: 0.,
        },
        false,
    )?;
    if rest["status"] != "interference" {
        return unresolved("no_unloaded_interference");
    }
    let (a, l) = (pair.arm, pair.length);
    let h = 0.5 * a + pair.tooth;
    let tol = 1e-7 + 1e-11 * (l + h + offset + pair.depth);
    let right = 2. * a + l - pair.gap + offset;
    let left = right - pair.depth;
    let bottom = 2. * a - pair.engagement - pair.gap;
    let ceiling = 3. * a + pair.tooth - pair.engagement;
    let closure = |p: f64| state(l, h, p)[2] + h * (1. - (1. - p * p).sqrt()) - pair.engagement;
    // Restrict the search to the monotone, forward-bending branch.
    // For p<=0.6, |x'/x|<=p/(1-p²) follows by implicit differentiation
    // of the arc length. Hence d(sin(theta(t)))/dp >=
    // t*(1-p²/(4*(1-p²))) > 0 for t>0. The arc-weighted mean drop
    // increases too (its derivative integrand has factor 1-s*drop/L).
    let (mut lo, mut hi) = (0_f64, 0.6_f64);
    if closure(hi) <= 0. {
        return unresolved("outside_forward_branch");
    }
    for _ in 0..52 {
        let p = lo.midpoint(hi);
        if closure(p) < 0. {
            lo = p;
        } else {
            hi = p;
        }
    }
    let p = lo.midpoint(hi);
    let [span, arc, drop] = state(l, h, p);
    let load = 2. * p / (span * (span + 2. * h * p));
    let root_curvature = load * (span + h * p);
    let (span, drop, p, load, root_curvature) = if eta == 0. {
        (span, drop, p, load, root_curvature)
    } else {
        let Some(sol) = slip::solve(pair, eta, p.asin(), load * l * l) else {
            return unresolved("sliding_branch_unresolved");
        };
        (sol.span, sol.drop, sol.p, sol.load, sol.root)
    };
    let c = (1. - p * p).sqrt();
    let tip_curvature = load * h * (p + eta * c);
    let center = [2. * a + span, 2.5 * a - drop];
    let corner = [center[0] + h * p, center[1] + h * c];
    if !(load.is_finite() && load > 0. && root_curvature * a * 0.5 < 1. - 1e-9) {
        return unresolved("nonregular_arm");
    }
    let [x, y, theta, k] = shoot(l, load, root_curvature, eta);
    // The sliding branch integrates directly over arc length [0,L].
    let arc_error = if eta == 0. { (arc - l).abs() } else { 0. };
    let height_error = (corner[1] - ceiling).abs();
    let position_error = (span - x).hypot(drop - y);
    let angle_error = (theta - p.asin()).abs();
    let moment_error = (k - tip_curvature).abs();
    if !(arc_error <= tol
        && height_error <= tol
        && position_error <= tol
        && angle_error <= 1e-9
        && l * moment_error <= 1e-9)
    {
        return unresolved("equilibrium_residual");
    }

    // The fixed block ends at x=2a. The curved arm is regular and its
    // lower surface decreases monotonically, with minimum at the shoulder.
    // Its upper face never rises above 3a. A rigid tooth point with local
    // ordinate v>=-a/2 has y=cy-tan(theta)*(X-cx)+v/c, so the right end of
    // the bar gives a conservative lower bound for the ENTIRE overlap.
    let edge_clearance = (corner[0] - left).min(right - corner[0]);
    if edge_clearance <= tol {
        return unresolved("corner_outside_bar_interior");
    }
    let lower_arm = center[1] - 0.5 * a * c;
    let tooth_floor = (center[1] - (p * (right - center[0]) + 0.5 * a) / c)
        .max(lower_arm - (pair.flat + pair.ramp) * p);
    let lower_gap = lower_arm.min(tooth_floor) - bottom;
    if lower_gap <= tol {
        return unresolved("lower_bar_not_clear");
    }
    // All tooth vertices other than the corner lie strictly below it.
    // Linear edges then meet the ceiling only at that single corner.
    let other_vertex_drop = (pair.flat * p).min(pair.tooth * c);
    if (left - 2. * a)
        .min(pair.gap)
        .min(ceiling - 3. * a)
        .min(other_vertex_drop)
        <= tol
    {
        return unresolved("other_contact_not_excluded");
    }
    let inertia = pair.width * a.powi(3) / 12.;
    let force = young.map(|e| e * inertia * load);
    let moment = force.map(|f| f * h * (p + eta * c));
    let resultant = force.map(|f| f * eta.hypot(1.));
    ensure!(
        force.is_none_or(|v| v.is_finite() && v > 0.)
            && moment.is_none_or(f64::is_finite)
            && resultant.is_none_or(f64::is_finite),
        "Modulus outside numerical range"
    );
    let mut answer = json!({
        "status":"single_upper_corner","scope":scope,"offset_mm":offset,
        "contact_point_mm":corner,"shoulder_center_mm":center,
        "deflection_mm":drop,"clockwise_deg":p.asin().to_degrees(),
        "span_mm":span,"keeper_x_mm":[left,right],"window_y_mm":[bottom,ceiling],
        "clearances_mm":{"lower_vertical_bound":lower_gap,"upper_arm":ceiling-3.*a,
            "other_tooth_vertices":other_vertex_drop,"lateral":pair.gap,
            "corner_to_bar_end":edge_clearance,"fixed_block":left-2.*a},
        "force_over_ei_per_mm2":load,"dimensionless_reaction":load*l*l,
        "youngs_modulus_mpa":young,"second_moment_mm4":inertia,"force_n":force,
        "reaction_on_hook_y_n":force.map(|f| -f),"reaction_on_keeper_y_n":force,
        "shoulder_clockwise_moment_n_mm":moment,
        "root_curvature_per_mm":root_curvature,"tip_curvature_per_mm":tip_curvature,
        "residuals":{"arc_length_mm":arc_error,"contact_height_mm":height_error,
            "shooting_position_mm":position_error,"shooting_angle_rad":angle_error,
            "tip_moment_over_ei_per_mm":moment_error,"tolerance_mm":tol},
        "arm_length_to_thickness":l/a
    });
    if query.sliding.is_some() {
        answer["sliding"] = json!({
            "coefficient":eta.abs(),"signed_friction_ratio":eta,
            "reaction_on_hook_x_n": force.map(|f|f*eta),
            "reaction_on_keeper_x_n": force.map(|f|-f*eta),
            "tangential_over_ei_per_mm2": load*eta,
            "resultant_n":resultant
        });
    }
    Ok(answer)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pair() -> Pair {
        Pair {
            arm: 3.,
            width: 8.,
            length: 26.,
            flat: 2.,
            ramp: 7.,
            tooth: 2.5,
            engagement: 1.5,
            depth: 4.,
            gap: 0.3,
        }
    }
    fn query(offset_mm: f64, youngs_modulus_mpa: Option<f64>) -> UpperContact {
        UpperContact {
            offset_mm,
            youngs_modulus_mpa,
            sliding: None,
        }
    }

    #[test]
    fn snap_contact_includes_the_tooth_lever_arm() -> Result<()> {
        let m = pair();
        let r = solve_contact(&m, query(1., Some(2000.)))?;
        assert_eq!(r["status"], "single_upper_corner");
        let f = r["force_n"].as_f64().unwrap();
        assert!((f - 8.977475750575).abs() < 1e-9);
        assert_eq!(r["reaction_on_hook_y_n"], -f);
        assert_eq!(r["reaction_on_keeper_y_n"], f);
        let dx = r["contact_point_mm"][0].as_f64().unwrap()
            - r["shoulder_center_mm"][0].as_f64().unwrap();
        let moment = r["shoulder_clockwise_moment_n_mm"].as_f64().unwrap();
        assert!((moment - dx * f).abs() < 1e-10 && moment > 3.);
        assert!(
            (r["tip_curvature_per_mm"].as_f64().unwrap() - moment / (18. * 2000.)).abs() < 1e-12
        );
        let drop = r["deflection_mm"].as_f64().unwrap();
        let prescribed = m.sample(
            &SnapPosition {
                lift_mm: None,
                offset_mm: 1.,
                deflection_mm: drop,
            },
            false,
        )?;
        assert!(
            (prescribed["dimensionless_load"].as_f64().unwrap()
                - r["dimensionless_reaction"].as_f64().unwrap())
            .abs()
                > 1e-3
        );
        let u = solve_contact(&m, query(1., None))?;
        assert_eq!(u["force_over_ei_per_mm2"], r["force_over_ei_per_mm2"]);
        assert!(u["force_n"].is_null() && u["shoulder_clockwise_moment_n_mm"].is_null());
        Ok(())
    }

    #[test]
    fn snap_contact_requires_isolated_ceiling_contact() -> Result<()> {
        let m = pair();
        for (x, reason) in [
            (0., "no_unloaded_interference"),
            (0.5, "corner_outside_bar_interior"),
            (0.59371681280461, "corner_outside_bar_interior"),
            (4., "lower_bar_not_clear"),
            (5., "corner_outside_bar_interior"),
            (15., "no_unloaded_interference"),
        ] {
            let row = solve_contact(&m, query(x, Some(2000.)))?;
            assert_eq!(row["status"], "unresolved");
            assert_eq!(row["reason"], reason);
            assert!(row["force_n"].is_null() && row["force_over_ei_per_mm2"].is_null());
        }
        for q in [
            query(-1., None),
            query(100001., None),
            query(1., Some(0.)),
            query(1., Some(-1.)),
            query(1., Some(f64::INFINITY)),
        ] {
            assert!(solve_contact(&m, q).is_err());
        }
        Ok(())
    }

    #[test]
    fn snap_contact_scales_with_width_and_modulus() -> Result<()> {
        let m = pair();
        let base = solve_contact(&m, query(1., Some(1400.)))?;
        let mut wider = pair();
        wider.width *= 3.;
        let heavy = solve_contact(&wider, query(1., Some(2800.)))?;
        for key in [
            "span_mm",
            "deflection_mm",
            "clockwise_deg",
            "force_over_ei_per_mm2",
        ] {
            assert_eq!(base[key], heavy[key]);
        }
        for key in ["force_n", "shoulder_clockwise_moment_n_mm"] {
            assert!(
                (base[key].as_f64().unwrap() * 6. - heavy[key].as_f64().unwrap()).abs() < 1e-10
            );
        }
        Ok(())
    }
}
