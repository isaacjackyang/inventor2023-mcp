//! Resize the existing sketch geometry in place. Rigidly carry every
//! downstream leg with the edited tangent, preserving bends and corners.
use super::*;
use select::{distance, norm};
mod native;
pub(super) use native::apply;

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SegmentSize {
    /// One-based oriented segment on the selected path or guide.
    segment: i32,
    /// New straight length. Only for lines.
    length_mm: Option<f64>,
    /// Positive radius of an existing circular arc.
    radius_mm: Option<f64>,
    /// Positive included angle, below 360. Preserves the directed turn.
    angle_deg: Option<f64>,
}

#[derive(Clone, Copy)]
struct Arc {
    center: P3,
    axis: P3,
    radial: P3,
    radius: f64,
    angle: f64,
}
fn rotate(v: P3, axis: P3, a: f64) -> P3 {
    let (s, c) = a.sin_cos();
    add(
        add(mul(v, c), mul(cross(axis, v), s)),
        mul(axis, (1. - c) * dot(axis, v)),
    )
}
impl Arc {
    fn read(leg: &Leg) -> Result<Self> {
        ensure!(leg.source.assembly_arc(), "Expected an IAM circular arc");
        let mid = leg
            .arc_mid_mm
            .context("Provide the oriented circular arc_mid_mm at half arc length")?;
        check::coord(mid)?;
        let a = leg.from_mm;
        let b = leg.to_mm;
        let chord = sub(b, a);
        let half = norm(chord) * 0.5;
        let height = sub(mid, mul(add(a, b), 0.5));
        let sag = norm(height);
        ensure!(
            sag > EPS && half > EPS && dot(height, chord).abs() <= 2. * half * EPS,
            "Invalid arc midpoint"
        );
        // The sagitta disambiguates major and minor arcs, including a half turn.
        let angle = 4. * sag.atan2(half);
        let radius = (half * half + sag * sag) / (2. * sag);
        let axis = unit(cross(height, chord))?;
        let center = sub(mid, mul(unit(height)?, radius));
        let radial = unit(sub(a, center))?;
        let arc = Self {
            center,
            axis,
            radial,
            radius,
            angle,
        };
        ensure!(
            (radius * angle - leg.length_mm).abs() < EPS
                && distance(arc.point(0.), a) < EPS
                && distance(arc.point(0.5), mid) < EPS
                && distance(arc.point(1.), b) < EPS,
            "Arc length or midpoint inconsistent with endpoints"
        );
        Ok(arc)
    }
    fn point(&self, u: f64) -> P3 {
        add(
            self.center,
            mul(rotate(self.radial, self.axis, u * self.angle), self.radius),
        )
    }
    fn report(&self) -> Value {
        json!({"center_mm":self.center,"radius_mm":self.radius,"angle_deg":self.angle.to_degrees(),"normal":self.axis})
    }
}

// A constrained bend may subtend any supported angle. Reconstruct its
// radius from the reviewed landmarks rather than assuming a quarter turn.
pub(super) fn driving_size(leg: &Leg) -> Result<f64> {
    if leg.source.assembly_arc() {
        Ok(Arc::read(leg)?.radius)
    } else {
        Ok(leg.length_mm)
    }
}

pub(super) fn validate_mid(leg: &Leg) -> Result<()> {
    if leg.arc_mid_mm.is_some() {
        Arc::read(leg)?;
    }
    Ok(())
}

pub(super) fn preview(legs: &mut [Leg], sizes: &[SegmentSize]) -> Result<Value> {
    curves::validate(legs)?;
    ensure!(
        !sizes.is_empty() && sizes.len() <= legs.len(),
        "Specify sizes for existing segments"
    );
    let mut edits = BTreeMap::new();
    for s in sizes {
        ensure!(
            (1..=legs.len() as i32).contains(&s.segment) && edits.insert(s.segment, s).is_none(),
            "Invalid or repeated segment number"
        );
    }
    let mut turns: Vec<(P3, f64)> = vec![];
    let mut points = vec![legs[0].from_mm];
    let mut start = legs[0].from_mm;
    let mut rows = vec![];
    let before = legs.iter().map(|l| l.length_mm).sum::<f64>();
    for (i, leg) in legs.iter_mut().enumerate() {
        let at = i as i32 + 1;
        let edit = edits.get(&at);
        let carry = |v: P3| {
            turns
                .iter()
                .fold(v, |v, &(axis, delta)| rotate(v, axis, delta))
        };
        let mut change = json!({"segment":at,"edited":edit.is_some(),"before_mm":leg.length_mm});
        if leg.source.assembly_line() {
            let length = if let Some(e) = edit {
                ensure!(
                    e.radius_mm.is_none() && e.angle_deg.is_none(),
                    "Line accepts only length_mm"
                );
                let l = e.length_mm.context("Specify length_mm")?;
                ensure!(
                    (EPS..=1e6).contains(&l) && (l - leg.length_mm).abs() > EPS,
                    "Unchanged or invalid line length"
                );
                l
            } else {
                leg.length_mm
            };
            let direction = carry(unit(sub(leg.to_mm, leg.from_mm))?);
            leg.to_mm = add(start, mul(direction, length));
            leg.length_mm = length;
        } else {
            let old = Arc::read(leg)?;
            let mut new = old;
            if let Some(e) = edit {
                ensure!(
                    e.length_mm.is_none() && (e.radius_mm.is_some() || e.angle_deg.is_some()),
                    "Specify radius_mm or angle_deg for a circular arc"
                );
                new.radius = e.radius_mm.unwrap_or(old.radius);
                new.angle = e.angle_deg.map(f64::to_radians).unwrap_or(old.angle);
                ensure!(
                    (EPS..=1e6).contains(&new.radius)
                        && new.angle > 1e-7
                        && new.angle < std::f64::consts::TAU - 1e-7,
                    "Use a positive radius and an angle strictly between 0 and 360 degrees"
                );
                ensure!(
                    (new.radius - old.radius).abs() > EPS || (new.angle - old.angle).abs() > 1e-8,
                    "Arc is unchanged"
                );
            }
            new.axis = carry(old.axis);
            new.radial = carry(old.radial);
            new.center = sub(start, mul(new.radial, new.radius));
            check::coord(new.center)?;
            leg.to_mm = new.point(1.);
            leg.arc_mid_mm = Some(new.point(0.5));
            leg.length_mm = new.radius * new.angle;
            change["old_arc"] = old.report();
            change["new_arc"] = new.report();
            if new.angle != old.angle {
                turns.push((new.axis, new.angle - old.angle));
            }
        }
        leg.from_mm = start;
        start = leg.to_mm;
        ensure!(
            points.iter().all(|p| distance(*p, start) > EPS),
            "Repeated vertex on resized path"
        );
        points.push(start);
        change["after_mm"] = json!(leg.length_mm);
        rows.push(change);
    }
    curves::validate(legs)?;
    let after = legs.iter().map(|l| l.length_mm).sum::<f64>();
    Ok(json!({"before_mm":before,"after_mm":after,"delta_mm":after-before,"segments":rows}))
}
