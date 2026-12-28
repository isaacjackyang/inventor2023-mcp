//! Angular dimensions can use the flanking lines or the arc's own
//! start, center and end. Their value can be the turn's supplement.
use super::*;

pub(super) struct Turn {
    pub(super) parameter: Obj,
    pub(super) radial: Option<Obj>,
    pub(super) degrees: f64,
    pub(super) edited: bool,
    pub(super) identity: Value,
}

pub(super) fn minor(degrees: f64) -> Result<()> {
    ensure!(
        degrees > EPS && degrees < 180. - EPS,
        "Driven tangent turns require positive angles below 180 degrees, away from parallel lines"
    );
    Ok(())
}

fn chord(node: &Obj) -> Result<([f64; 2], [f64; 2])> {
    let entity = node.obj("SketchEntity")?;
    let p = |k| xy_mm(&entity.obj(k)?.obj("Geometry")?);
    let mut a = p("StartSketchPoint")?;
    let mut b = p("EndSketchPoint")?;
    if node.flag("OpposedToSketchEntity")? {
        std::mem::swap(&mut a, &mut b);
    }
    Ok((a, b))
}

fn delta(a: P2, b: P2) -> P2 {
    [b[0] - a[0], b[1] - a[1]]
}
fn det(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn mag(v: P2) -> f64 {
    v[0].hypot(v[1])
}

fn supplement(entry: (P2, P2), exit: (P2, P2), arc_deg: f64, value: f64, text: P2) -> Result<bool> {
    minor(arc_deg)?;
    minor(value)?;
    let u = delta(entry.0, entry.1);
    let v = delta(exit.0, exit.1);
    let cross = det(u, v);
    let theta = cross.abs().atan2(u[0] * v[0] + u[1] * v[1]).to_degrees();
    ensure!(
        mag(u) > EPS && mag(v) > EPS && (theta - arc_deg).abs() < EPS,
        "Native angle rays and arc disagree"
    );
    // A narrow sector can push the annotation outside the wedge. Prefer
    // the measured geometry whenever the two possible angles are distinct.
    let primary = (value - arc_deg).abs();
    let other = (180. - value - arc_deg).abs();
    ensure!(
        primary.min(other) < EPS,
        "Dimension disagrees with the native turn"
    );
    // Close to 90 degrees both residuals may pass the geometry tolerance.
    // Only use the text sector for ties within floating-point roundoff.
    if (primary - other).abs() > 64. * f64::EPSILON * 180. {
        return Ok(other < primary);
    }
    // At a right angle, use the annotation's sector relative to the
    // intersection of the two infinite, path-oriented lines.
    let t = det(delta(entry.0, exit.0), v) / cross;
    let d = delta([entry.0[0] + t * u[0], entry.0[1] + t * u[1]], text);
    let a = det(d, v);
    let b = det(u, d);
    ensure!(
        a.abs() > EPS * mag(v) && b.abs() > EPS * mag(u),
        "Ambiguous right-angle dimension placement"
    );
    Ok(a.signum() != b.signum())
}

pub(super) fn read(
    x: &Ctx<'_>,
    path: &Obj,
    i: usize,
    entity: &Obj,
    dim: Obj,
    arc: Arc,
    requested: Option<f64>,
) -> Result<Turn> {
    let radial = dim.int("Type")? == 83906304;
    let (a, b, one, two, incoming, outgoing) = if radial {
        let node = path.item(i as i32 + 1)?;
        let mut a = entity.obj("StartSketchPoint")?;
        let mut b = entity.obj("EndSketchPoint")?;
        if node.flag("OpposedToSketchEntity")? {
            std::mem::swap(&mut a, &mut b);
        }
        let center = entity.obj("CenterSketchPoint")?;
        ensure!(
            dim.obj("PointTwo")?.same(&center)?,
            "Angle vertex is not the arc center"
        );
        let q = xy_mm(&center.obj("Geometry")?)?;
        let u = xy_mm(&a.obj("Geometry")?)?;
        let v = xy_mm(&b.obj("Geometry")?)?;
        (
            a,
            b,
            dim.obj("PointOne")?,
            dim.obj("PointThree")?,
            (q, u),
            (q, v),
        )
    } else {
        let before = path.item(i as i32)?;
        let after = path.item(i as i32 + 2)?;
        (
            before.obj("SketchEntity")?,
            after.obj("SketchEntity")?,
            dim.obj("LineOne")?,
            dim.obj("LineTwo")?,
            chord(&before)?,
            chord(&after)?,
        )
    };
    let first = one.same(&a)?;
    ensure!(
        (first && two.same(&b)?) || (one.same(&b)? && two.same(&a)?),
        "Sweep angle endpoints changed"
    );
    let p = dim.obj("Parameter")?;
    let name = p.text("Name")?;
    let units = p.text("Units")?;
    let value = p.number("Value")?.to_degrees();
    ensure!(
        !dim.flag("Driven")?
            && p.int("Type")? == 50348544
            && p.int("ParameterType")? == 11521
            && x.c.obj("Parameters")?.item(name.as_str())?.same(&p)?
            && p.obj("DrivenBy")?.int("Count")? == 0
            && p.obj("Dependents")?.int("Count")? == 0
            && live::turn_literal(&p.text("Expression")?, &units)
                .is_some_and(|deg| (deg - value).abs() < EPS)
            && (p.number("ModelValue")?.to_degrees() - value).abs() < EPS,
        "Require an independent literal driving angle without readers"
    );
    let supplementary = supplement(
        incoming,
        outgoing,
        entity.number("SweepAngle")?.abs().to_degrees(),
        value,
        xy_mm(&dim.obj("TextPoint")?)?,
    )?;
    let theta = requested.unwrap_or(arc.angle.to_degrees());
    minor(theta)?;
    ensure!(
        (theta - arc.angle.to_degrees()).abs() < EPS,
        "Unreviewed sweep angle"
    );
    let degrees = if supplementary { 180. - theta } else { theta };
    ensure!(
        requested.is_some() || (degrees - value).abs() < EPS,
        "Unselected angle would change"
    );
    let edited = requested.is_some();
    let identity = json!({"dimension_key":key(&dim)?,"parameter_key":key(&p)?,
        "parameter":name,"units":units,"first_is_entry":first,"edited":edited,
        "supplementary":supplementary});
    Ok(Turn {
        radial: radial.then_some(dim),
        parameter: p,
        degrees,
        edited,
        identity,
    })
}

pub(super) fn aligned(old: [P2; 2], next: [P2; 2], value: f64, target: f64) -> Result<()> {
    ensure!(
        value > EPS
            && target > EPS
            && (mag(delta(old[0], old[1])) - value).abs() < EPS
            && (mag(delta(next[0], next[1])) - target).abs() < EPS,
        "Aligned distance must match the full oriented leg"
    );
    Ok(())
}

// Endpoint boxes alone miss a bulge after the tangent passes a quadrant.
// For minor arcs the two cross products test membership on the short span.
pub(super) fn bounds([a, b]: [P2; 2], center: Option<P2>) -> [P2; 2] {
    let mut low = [a[0].min(b[0]), a[1].min(b[1])];
    let mut high = [a[0].max(b[0]), a[1].max(b[1])];
    if let Some(c) = center {
        let u = delta(c, a);
        let v = delta(c, b);
        // Enclose both endpoints even when their radii differ by roundoff.
        let r = mag(u).max(mag(v));
        let sense = det(u, v).signum();
        for k in 0..2 {
            for sign in [-1., 1.] {
                let mut w = [0., 0.];
                w[k] = sign;
                if sense * det(u, w) >= 0. && sense * det(w, v) >= 0. {
                    let e = c[k] + sign * r;
                    low[k] = low[k].min(e);
                    high[k] = high[k].max(e);
                }
            }
        }
    }
    [low, high]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn included_angle_and_supplement_follow_both_turn_directions() -> Result<()> {
        let entry = ([1., -4.], [1., 2.]);
        for sign in [-1., 1.] {
            for theta in [2_f64, 27., 60., 89., 91., 110., 151., 179.] {
                let (s, c) = theta.to_radians().sin_cos();
                let exit = ([3., 4.], [3. + sign * s * 6., 4. + c * 6.]);
                // The label alone is not trustworthy when Inventor moves it.
                assert!(!supplement(entry, exit, theta, theta, [-220., 110.])?);
                assert!(supplement(entry, exit, theta, 180. - theta, [1., 0.])?);
                assert!(supplement(entry, exit, theta, 90., [1., 0.]).is_err());
                assert!(supplement(entry, exit, theta - 1., theta, [1., 0.]).is_err());
            }
            for theta in [90. - EPS * 0.4, 90. + EPS * 0.4] {
                let (s, c) = theta.to_radians().sin_cos();
                let exit = ([3., 4.], [3. + sign * s * 6., 4. + c * 6.]);
                assert!(!supplement(entry, exit, theta, theta, [1. - sign, 5.])?);
                assert!(supplement(
                    entry,
                    exit,
                    theta,
                    180. - theta,
                    [1. + sign, 5.]
                )?);
            }
            let exit = ([3., 4.], [3. + sign * 6., 4.]);
            assert!(!supplement(entry, exit, 90., 90., [1. + sign, 5.])?);
            assert!(supplement(entry, exit, 90., 90., [1. - sign, 5.])?);
            assert!(supplement(entry, exit, 90., 90., [1., 5.]).is_err());
        }
        for invalid in [
            0.,
            -1.,
            EPS,
            180. - EPS,
            180.,
            260.,
            f64::NAN,
            f64::INFINITY,
        ] {
            assert!(minor(invalid).is_err());
        }
        Ok(())
    }

    #[test]
    fn arc_envelope_contains_extrema_between_the_endpoints() {
        let c = [2., -1.];
        for degrees in [20_f64, 60., 90., 110., 155., 179.] {
            for start in [-132_f64, -91., -32., 0., 37., 84., 122., 167.] {
                let point = |fraction: f64| {
                    let (s, co) = (start + fraction * degrees).to_radians().sin_cos();
                    [c[0] + co * 3., c[1] + s * 3.]
                };
                let b = bounds([point(0.), point(1.)], Some(c));
                assert_eq!(b, bounds([point(1.), point(0.)], Some(c)));
                for i in 0..=256 {
                    let p = point(i as f64 / 256.);
                    for k in 0..2 {
                        assert!(p[k] >= b[0][k] - EPS && p[k] <= b[1][k] + EPS);
                    }
                }
            }
        }
        let b = bounds([[3., 0.], [3., -2.]], Some(c));
        assert!((b[1][0] - 2. - 2_f64.sqrt()).abs() < EPS);
    }

    #[test]
    fn aligned_exit_cannot_be_replaced_by_a_projected_length() {
        let a = [[0., 0.], [3., 4.]];
        let b = [[2., 5.], [10., -1.]];
        assert!(aligned(a, b, 5., 10.).is_ok());
        assert!(aligned(a, b, 4., 10.).is_err());
        assert!(aligned(a, b, 5., 8.).is_err());
    }
}
