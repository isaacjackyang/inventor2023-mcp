//! Control vertices are editable sketch points. Their order is independent of
//! the order and knot vector of the evaluated B-spline.
use super::*;
use select::{distance, norm, sub, unit};

pub(super) fn validate_loop(points: &[P3]) -> Result<()> {
    ensure!(
        points.len() >= 3,
        "A control loop needs at least three distinct points"
    );
    let dir = unit(sub(points[1], points[0]))?;
    ensure!(
        points[2..]
            .iter()
            .any(|&p| norm(cage::cross(sub(p, points[0]), dir)) > 1e-7),
        "Closed control spline requires noncollinear points"
    );
    Ok(())
}

// Older spatial_curve inputs can already use an explicit repeated coordinate.
pub(super) fn direct_input(points: &[P3], closed: Option<bool>) -> Result<(&[P3], bool)> {
    check::chain(points, 3)?;
    let repeats = points.first() == points.last();
    let looped = closed.unwrap_or(repeats);
    ensure!(
        !repeats || looped,
        "A repeated start point conflicts with closed=false"
    );
    let unique = if repeats {
        &points[..points.len() - 1]
    } else {
        points
    };
    if looped {
        for (i, &p) in unique.iter().enumerate() {
            for &q in &unique[..i] {
                check::distinct(p, q)?;
            }
        }
        validate_loop(unique)?;
    }
    Ok((unique, looped))
}

pub(super) const SPLINE_TYPE: i32 = 84018432;

// The native line collection can include the spline's polygon edges.
// A user line joining the same pair of vertices remains a separate path.
pub(super) fn is_polygon_side(line: &Obj) -> Result<bool> {
    owned_by(line, SPLINE_TYPE)
}
pub(super) fn owned_by(line: &Obj, kind: i32) -> Result<bool> {
    let Some(owners) = line.optional("OwnedBy")? else {
        return Ok(false);
    };
    let n = owners.int("Count")?;
    ensure!((0..=4096).contains(&n), "Unexpected line owner count");
    for i in 1..=n {
        if owners.item(i)?.int("Type")? == kind {
            return Ok(true);
        }
    }
    Ok(false)
}
pub(super) struct Polygon {
    pub points: Vec<Obj>,
    pub closed: bool,
    pub construction: bool,
    pub slots: i32,
}
impl Polygon {
    pub(super) fn read(o: &Obj, max: i32) -> Result<Self> {
        let closed = o.flag("IsClosed")?;
        let slots = o.int("ControlPointCount")?;
        ensure!(
            (3..=max + i32::from(closed)).contains(&slots),
            "Unsupported control point count {slots}"
        );
        let mut points = (1..=slots)
            .map(|j| o.indexed("ControlPoint", j))
            .collect::<Result<Vec<_>>>()?;
        // Only collapse a repeated reference. Two independent points at the same
        // coordinates must not be silently converted to one shared variable.
        if closed && points[0].same(&points[points.len() - 1])? {
            points.pop();
        }
        ensure!(
            (3..=max as usize).contains(&points.len()),
            "Invalid native control polygon"
        );
        Ok(Self {
            points,
            closed,
            slots,
            construction: o.flag("Construction")?,
        })
    }
    pub(super) fn coordinates(&self) -> Result<Vec<P3>> {
        self.points
            .iter()
            .map(|p| xyz(&p.obj("Geometry")?))
            .collect()
    }
}

pub(super) fn geometry(o: &Obj) -> Result<Value> {
    let g = o.obj("Geometry")?;
    let ([order, poles, knots], [rational, periodic, closed, planar]) = g.spline_header(true)?;
    let eval = g.obj("Evaluator")?;
    let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
    let (a, b) = (eval.curve_value(lo, false)?, eval.curve_value(hi, false)?);
    let gap = distance(a, b);
    let tangent = |t| eval.curve_value(t, true).and_then(unit).ok();
    let (t0, t1) = (tangent(lo), tangent(hi));
    let bend = if closed {
        t0.zip(t1).map(|(u, v)| {
            norm(cage::cross(u, v))
                .atan2(select::dot(u, v))
                .to_degrees()
        })
    } else {
        None
    };
    let mm = o.number("Length")? * 10.;
    ensure!(mm.is_finite() && mm > 0., "Invalid native spline length");
    ensure!(
        o.flag("IsClosed")? == closed && (!closed || gap <= 1e-5),
        "Native control spline closure mismatch, endpoint gap {gap} mm"
    );
    Ok(
        json!({"length_mm":mm,"closed":closed,"periodic":periodic,"planar":planar,"rational":rational,
        "order":order,"pole_count":poles,"knot_count":knots,"start_mm":a,"end_mm":b,
        "start_tangent":t0,"end_tangent":t1,"endpoint_gap_mm":gap,"seam_bend_deg":bend,
        "construction":o.flag("Construction")?}),
    )
}

pub(super) fn verify_direct(
    o: &Obj,
    requested: &[P3],
    closed: bool,
    construction: bool,
) -> Result<Value> {
    let polygon = Polygon::read(o, 256)?;
    ensure!(
        polygon.closed == closed && polygon.construction == construction,
        "Control spline flags changed"
    );
    let actual = polygon.coordinates()?;
    ensure!(
        requested.len() == actual.len()
            && requested
                .iter()
                .zip(&actual)
                .all(|(&a, &b)| distance(a, b) <= 1e-5),
        "Inventor changed control point count, order or position"
    );
    let mut report = geometry(o)?;
    report["control_points_mm"] = json!(actual);
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn explicit_and_legacy_control_seams() -> Result<()> {
        let p = [[0., 0., 0.], [3., 4., 0.], [0., 8., 1.], [0., 0., 0.]];
        assert_eq!(direct_input(&p, None)?, (&p[..3], true));
        assert_eq!(direct_input(&p[..3], Some(true))?, (&p[..3], true));
        assert_eq!(direct_input(&p[..3], None)?, (&p[..3], false));
        assert!(direct_input(&p, Some(false)).is_err());
        assert!(direct_input(&[p[0], p[1], p[0]], None).is_err());
        assert!(direct_input(&[p[0], p[1], [6., 8., 0.]], Some(true)).is_err());
        Ok(())
    }
}
