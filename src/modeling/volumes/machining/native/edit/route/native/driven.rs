//! Change the independent literal driving a constrained straight path.
//! Preserve the distance, its direct formula and both endpoint constraints.
use super::*;
use crate::com::Dispatch;
use live::key;
pub(super) mod chain;

const HORIZONTAL: i32 = 83902208;
const VERTICAL: i32 = 83904000;

fn axis(kind: i32, orientation: i32) -> Result<(usize, &'static str)> {
    match (kind, orientation) {
        (HORIZONTAL, 19201) => Ok((0, "horizontal")),
        (VERTICAL, 19202) => Ok((1, "vertical")),
        _ => bail!("Sweep distance must match the horizontal or vertical line constraint"),
    }
}

// All coordinates here are in the sketch frame, not assembly XYZ. A positive
// distance must retain the existing side, even on a reversed path.
fn check_span(
    i: usize,
    origin: P2,
    end: P2,
    target: P2,
    current_mm: f64,
    requested_mm: f64,
) -> Result<()> {
    let j = 1 - i;
    let old = end[i] - origin[i];
    let new = target[i] - origin[i];
    ensure!(
        current_mm > EPS
            && requested_mm > EPS
            && (old.abs() - current_mm).abs() < EPS
            && (new.abs() - requested_mm).abs() < EPS
            && (end[j] - origin[j]).abs() < EPS
            && (target[j] - origin[j]).abs() < EPS
            && old * new > 0.,
        "Sweep dimension disagrees with the signed sketch span"
    );
    Ok(())
}

fn xy_mm(point: &Obj) -> Result<P2> {
    Ok([10. * point.number("X")?, 10. * point.number("Y")?])
}

// Plain lines continue through Chain::inspect. Once an axis constraint is
// present, there is no fallback to moving the points if verification fails.
fn axis_constraint(
    line: &Obj,
    bends: bool,
    mut links: Option<&mut BTreeSet<(String, String)>>,
) -> Result<Option<Obj>> {
    let constraints = line.obj("Constraints")?;
    let mut axis = None;
    let mut incidences = 0;
    for i in 1..=constraints.int("Count")? {
        let item = constraints.item(i)?;
        let interface = match item.int("Type")? {
            83900160 => {
                incidences += 1;
                continue;
            }
            83903744 if bends => continue,
            83906048 if bends => {
                // The first pass detects a driving sketch. The full traversal
                // consumes exactly the two incidences of every angle dimension.
                if let Some(pending) = links.as_deref_mut() {
                    ensure!(
                        pending.remove(&(key(line)?, key(&item)?)),
                        "Unmatched or repeated angle on sweep line"
                    );
                }
                continue;
            }
            HORIZONTAL => Dispatch::HorizontalConstraint,
            VERTICAL => Dispatch::VerticalConstraint,
            _ => bail!("Constrained line or arc"),
        };
        let constraint = item.interface(interface)?;
        ensure!(
            axis.is_none() && constraint.obj("Entity")?.same(line)?,
            "Expected a single axis constraint on the sweep line"
        );
        axis = Some(constraint);
    }
    ensure!(
        (axis.is_none() && links.is_none()) || incidences == 2,
        "Expected two endpoint incidences"
    );
    Ok(axis)
}

// A model distance may reference exactly one independent IAM length by
// name. Never invert a formula or write a shared driver.
fn user_driver(x: &Ctx<'_>, p: &Obj, by: &Obj) -> Result<(Obj, Value)> {
    ensure!(by.int("Count")? == 1, "Expected one input");
    let (user, identity) = local_input(x, &by.item(1)?)?;
    ensure!(
        p.obj("Dependents")?.int("Count")? == 0
            && p.text("Expression")?.trim() == user.text("Name")?,
        "Distance must reference a local IAM user length by exact name"
    );
    ensure!(
        (p.number("Value")? * 10. - user.number("Value")? * 10.).abs() < EPS,
        "User parameter and native sweep distance must agree in millimetres"
    );
    let outputs = user.obj("Dependents")?;
    ensure!(
        outputs.int("Count")? == 1 && outputs.item(1)?.same(p)?,
        "Sweep length is shared or has further dependencies"
    );
    Ok((user, identity))
}

fn local_input(x: &Ctx<'_>, input: &Obj) -> Result<(Obj, Value)> {
    let name = input.text("Name")?;
    check::label(&name)?;
    let user =
        x.c.obj("Parameters")?
            .obj("UserParameters")?
            .item(name.as_str())?;
    ensure!(
        user.same(input)?
            && user.int("Type")? == 50349056
            && user.int("ParameterType")? == 11524
            && user.text("Name")? == name,
        "Distance must reference a local IAM user length by exact name"
    );
    ensure!(
        user.obj("DrivenBy")?.int("Count")? == 0,
        "Sweep length is shared or has further dependencies"
    );
    let units = user.text("Units")?;
    let scale = f64::try_from(&x.d.obj("UnitsOfMeasure")?.call(
        "ConvertUnits",
        vec![1.0.into(), units.as_str().into(), "mm".into()],
    )?)?;
    let expression = user.text("Expression")?;
    let value_mm = user.number("Value")? * 10.;
    ensure!(
        scale.is_finite() && scale > 0. && live::sweep_literal(&expression, Some(scale), value_mm),
        "Expected an independent literal IAM user length"
    );
    let identity = json!({"name":name, "key":key(&user)?, "units":units,
        "expression":expression, "value_mm":value_mm});
    Ok((user, identity))
}

pub(super) fn apply(
    x: &Ctx<'_>,
    f: &Obj,
    path: &Obj,
    leg: &Leg,
    guard: &mut Value,
    approved: Option<&Value>,
) -> Result<bool> {
    ensure!(path.int("Count")? == 1, "Changed segment count");
    let node = path.item(1)?;
    let line = node.obj("SketchEntity")?;
    let Some(direction) = axis_constraint(&line, false, None)? else {
        return Ok(false);
    };
    let s = line.obj("Parent")?;
    let name = leg.source.planar()?;
    check_sketch(&s, &f.obj("Profile")?.obj("Parent")?, f, name)?;
    ensure!(
        leg.source.entity(x.c)?.same(&line)?
            && !line.flag("Reference")?
            && !line.flag("Construction")?
            && !s.flag("HasReferenceComponent")?
            && s.int("HealthStatus")? == 11778
            && s.int("ConstraintStatus")? == 51713
            && s.obj("SketchLines")?.int("Count")? == 1
            && s.obj("SketchPoints")?.int("Count")? == 2
            && s.obj("GeometricConstraints")?.int("Count")? == 4
            && s.obj("DimensionConstraints")?.int("Count")? == 1,
        "Expected a dedicated fully constrained single-line IAM sketch with one distance"
    );
    let reversed = node.flag("OpposedToSketchEntity")?;
    let mut a = line.obj("StartSketchPoint")?;
    let mut b = line.obj("EndSketchPoint")?;
    if reversed {
        std::mem::swap(&mut a, &mut b);
    }
    let d = s.obj("DimensionConstraints")?.item(1)?;
    ensure!(
        d.int("Type")? == 83905792,
        "Expected a two-point sweep distance"
    );
    let d = d.interface(Dispatch::TwoPointDistanceDimConstraint)?;
    let one = d.obj("PointOne")?;
    let two = d.obj("PointTwo")?;
    ensure!(
        !a.same(&b)?
            && !d.flag("Driven")?
            && ((one.same(&a)? && two.same(&b)?) || (one.same(&b)? && two.same(&a)?)),
        "Expected a driving distance between the two path endpoints"
    );
    let (index, orientation) = axis(direction.int("Type")?, d.int("Orientation")?)?;
    let mut start = Vertex::new(x, a, &line, leg.from_mm, false)?;
    let mut end = Vertex::new(x, b, &line, leg.to_mm, false)?;
    let first = start.check(Some(&d))?;
    let last = end.check(Some(&d))?;
    ensure!(
        first["key"] != last["key"] && start.reached()? && end.ground.is_none(),
        "Only the oriented start of the sweep may be grounded"
    );
    let ground = start
        .ground
        .as_ref()
        .context("Ground the oriented sweep start")?
        .interface(Dispatch::GroundConstraint)?;
    let p = d.obj("Parameter")?;
    let parameter = p.text("Name")?;
    ensure!(
        p.int("Type")? == 50348544
            && p.int("ParameterType")? == 11521
            && x.c.obj("Parameters")?.item(parameter.as_str())?.same(&p)?,
        "Expected a native IAM sweep dimension"
    );
    let by = p.obj("DrivenBy")?;
    let upstream = if by.int("Count")? == 0 {
        ensure!(
            xy::literal(&p.text("Expression")?) && p.obj("Dependents")?.int("Count")? == 0,
            "Expected an independent literal sweep length"
        );
        None
    } else {
        Some(
            user_driver(x, &p, &by)
                .context("Expected one exclusive IAM user length driving the sweep directly")?,
        )
    };
    check_span(
        index,
        xy_mm(&start.point.obj("Geometry")?)?,
        xy_mm(&end.point.obj("Geometry")?)?,
        xy_mm(&end.target)?,
        p.number("Value")? * 10.,
        leg.length_mm,
    )?;
    // live::apply compares this same guard after regeneration. Length is
    // reviewed in State and checked above against the native value each time.
    guard["path"] = json!({
        "mode":"driving_length", "scope":live::user_length_scope(x.c)?,
        "sketch_key":key(&s)?, "line_key":key(&line)?, "reversed":reversed,
        "start_key":first["key"], "end_key":last["key"],
        "ground_key":key(&ground)?, "axis_key":key(&direction)?,
        "dimension_key":key(&d)?, "orientation":orientation,
        "parameter_key":key(&p)?, "parameter":parameter, "units":p.text("Units")?
    });
    let target = if let Some((user, identity)) = &upstream {
        guard["path"]["mode"] = json!("user_length");
        guard["path"]["user"] = identity.clone();
        user
    } else {
        &p
    };
    if live::authorize_route(approved, guard)? {
        // Keep the literal in mm even with inch-based templates.
        target.set("Expression", format!("{} mm", leg.length_mm).as_str())?;
        s.call("Solve", vec![])?;
        ensure!(
            (p.number("Value")? * 10. - leg.length_mm).abs() < EPS
                && (upstream.is_none()
                    || (target.number("Value")? * 10. - leg.length_mm).abs() < EPS)
                && start.reached()?
                && end.reached()?,
            "Native solver did not retain the reviewed sweep endpoints and distance"
        );
    }
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_matching_axis_distance_can_drive_the_line() {
        assert_eq!(axis(HORIZONTAL, 19201).unwrap(), (0, "horizontal"));
        assert_eq!(axis(VERTICAL, 19202).unwrap(), (1, "vertical"));
        for (kind, dim) in [
            (HORIZONTAL, 19202),
            (VERTICAL, 19201),
            (VERTICAL, 19203),
            (83901952, 19201),
        ] {
            assert!(axis(kind, dim).is_err());
        }
    }

    #[test]
    fn signed_spans_keep_start_and_side_on_both_sketch_axes() {
        for i in 0..2 {
            for sign in [-1., 1.] {
                let start = [70., 20.];
                let mut old = start;
                let mut new = start;
                old[i] += sign * 8.;
                new[i] += sign * 12.;
                assert!(check_span(i, start, old, new, 8., 12.).is_ok());
                assert!(check_span(i, start, new, old, 12., 8.).is_ok());
                assert!(check_span(i, start, old, old, 8., 8.).is_ok());
                assert!(check_span(i, start, old, new, 9., 12.).is_err());
                assert!(check_span(i, start, old, new, 8., 11.).is_err());
                assert!(check_span(i, start, old, start, 8., 0.).is_err());
                new[i] = start[i] - sign * 12.;
                assert!(check_span(i, start, old, new, 8., 12.).is_err());
            }
        }
    }

    #[test]
    fn reject_cross_axis_motion_and_bad_values() {
        let a = [10., 20.];
        let b = [10., 12.];
        let c = [10., 8.];
        assert!(check_span(1, a, [11., 12.], c, 8., 12.).is_err());
        assert!(check_span(1, a, b, [10.01, 8.], 8., 12.).is_err());
        for bad in [-8., 0., EPS, f64::NAN, f64::INFINITY] {
            assert!(check_span(1, a, b, c, bad, 12.).is_err());
            assert!(check_span(1, a, b, c, 8., bad).is_err());
        }
    }
}
