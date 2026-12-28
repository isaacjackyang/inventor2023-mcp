//! Move an IAM section and its in-sketch axis by one proper rigid transform.
//! The sector zero is the radial direction towards the area centroid.
use super::*;
use crate::modeling::sketch_guard::group;
use select::{distance, norm};

#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
pub(super) struct RevolveFrame {
    pub(super) plane: String,
    origin_mm: P3,
    x_direction: P3,
    y_direction: P3,
    pub(super) axis_start_mm: P3,
    axis_end_mm: P3,
    pub(super) centroid_mm: P3,
    pub(super) area_mm2: f64,
    points_mm: Vec<P3>,
}

const TOL: f64 = 1e-8;
impl RevolveFrame {
    pub(super) fn axes(&self) -> Result<[P3; 3]> {
        let axis = unit(sub(self.axis_end_mm, self.axis_start_mm))?;
        let c = sub(self.centroid_mm, self.axis_start_mm);
        let radius = sub(c, mul(axis, dot(c, axis)));
        ensure!(norm(radius) > EPS, "Section centroid on the rotation axis");
        let radial = unit(radius)?;
        Ok([axis, radial, cross(axis, radial)])
    }
    pub(super) fn validate(&self) -> Result<()> {
        check::label(&self.plane)?;
        ensure!(
            (2..=1024).contains(&self.points_mm.len())
                && self.area_mm2.is_finite()
                && self.area_mm2 > 1e-9,
            "Invalid section area or sketch point count"
        );
        let (x, y) = (self.x_direction, self.y_direction);
        ensure!(
            (norm(x) - 1.).abs() < TOL && (norm(y) - 1.).abs() < TOL && dot(x, y).abs() < TOL,
            "Expected orthonormal plane axes"
        );
        check::coord(self.origin_mm)?;
        let normal = cross(x, y);
        for &p in
            self.points_mm
                .iter()
                .chain(&[self.axis_start_mm, self.axis_end_mm, self.centroid_mm])
        {
            check::coord(p)?;
            ensure!(
                dot(sub(p, self.origin_mm), normal).abs() < EPS,
                "Point outside the section plane"
            );
        }
        for end in [self.axis_start_mm, self.axis_end_mm] {
            ensure!(
                self.points_mm.iter().any(|p| distance(*p, end) < EPS),
                "Missing in-sketch axis endpoint"
            );
        }
        ensure!(
            distance(self.axis_start_mm, self.axis_end_mm) > EPS,
            "Degenerate axis"
        );
        let [axis, radial, _] = self.axes()?;
        ensure!(
            dot(axis, normal).abs() < TOL && dot(radial, normal).abs() < TOL,
            "Expected an in-plane axis and section"
        );
        Ok(())
    }
    pub(super) fn same_plane(&self, b: &Self) -> bool {
        self.plane == b.plane
            && distance(self.origin_mm, b.origin_mm) < EPS
            && distance(self.x_direction, b.x_direction) < TOL
            && distance(self.y_direction, b.y_direction) < TOL
    }
    pub(super) fn matches(&self, b: &Self) -> bool {
        self.same_plane(b)
            && distance(self.axis_start_mm, b.axis_start_mm) < EPS
            && distance(self.axis_end_mm, b.axis_end_mm) < EPS
            && distance(self.centroid_mm, b.centroid_mm) < EPS
            && (self.area_mm2 - b.area_mm2).abs() < EPS.max(self.area_mm2 * 1e-8)
            && self.points_mm.len() == b.points_mm.len()
            && self
                .points_mm
                .iter()
                .zip(&b.points_mm)
                .all(|(p, q)| distance(*p, *q) < EPS)
    }
}

// Return the in-sketch ray angle and the native angle(s). A dual-parameter
// feature retains both native directions. A single one stays single.
fn position(extent: &mut Angular, from: f64, to: f64) -> Result<f64> {
    let width = to - from;
    ensure!(
        from.abs() <= 360. && to.abs() <= 360. && width > 1e-6 && width <= 360.,
        "Use increasing bounds in +/-360 degrees spanning at most one turn"
    );
    if extent.opposite_deg.is_some() {
        ensure!(
            from < -1e-6 && to > 1e-6,
            "Two native angles must straddle zero"
        );
        let (a, b) = if extent.direction == Sense::Positive {
            (to, -from)
        } else {
            (-from, to)
        };
        extent.angle_deg = a;
        extent.opposite_deg = Some(b);
        return Ok(0.);
    }
    let phase = match extent.direction {
        Sense::Positive => from,
        Sense::Negative => to,
        Sense::Symmetric => (from + to) / 2.,
        Sense::Full => {
            ensure!(width == 360., "A native full extent has no editable angle");
            from
        }
    };
    extent.angle_deg = width;
    Ok(phase)
}

pub(super) fn preview(
    frame: &mut RevolveFrame,
    extent: &mut Angular,
    change: &Change,
) -> Result<Value> {
    let Change::RevolveSector {
        from_deg: from,
        to_deg: to,
        offset_mm,
        axis_direction,
        reference_direction,
    } = *change
    else {
        bail!("Expected revolve_sector")
    };
    let [u, v, w] = frame.axes()?;
    let offset = offset_mm.unwrap_or_default();
    check::coord(offset)?;
    let a = unit(axis_direction.unwrap_or(u))?;
    ensure!(
        reference_direction.is_some() || distance(a, u) < TOL,
        "Provide a reference_direction when changing the axis"
    );
    let zero = unit(reference_direction.unwrap_or(v))?;
    ensure!(
        dot(a, zero).abs() < TOL,
        "Reference direction must be perpendicular to axis"
    );
    let side = unit(cross(a, zero))?;
    let zero = cross(side, a);
    let [pos, neg] = extent.sides()?;
    let phase = position(extent, from, to)?;
    let (sin, cos) = phase.to_radians().sin_cos();
    let b = add(mul(zero, cos), mul(side, sin));
    let c = cross(a, b);
    let rotate = |p| add(add(mul(a, dot(p, u)), mul(b, dot(p, v))), mul(c, dot(p, w)));
    let pivot = frame.axis_start_mm;
    let start = add(pivot, offset);
    let move_point = |p| add(start, rotate(sub(p, pivot)));
    let radius = dot(sub(frame.centroid_mm, pivot), v);
    frame.axis_end_mm = move_point(frame.axis_end_mm);
    frame.axis_start_mm = start;
    frame.origin_mm = move_point(frame.origin_mm);
    frame.centroid_mm = move_point(frame.centroid_mm);
    frame.x_direction = rotate(frame.x_direction);
    frame.y_direction = rotate(frame.y_direction);
    for p in &mut frame.points_mm {
        *p = move_point(*p);
    }
    let width = to - from;
    let mut effects = json!({"keeps_feature":true,"native_two_directional":extent.opposite_deg.is_some(),
        "reference_direction":zero,"section_direction":b,"section_angle_deg":phase,"axis_direction":a,
        "before_deg":pos+neg,"after_deg":width,"centroid_radius_mm":radius,
        "ideal_sweep_mm3":frame.area_mm2*radius*width.to_radians()});
    if norm(offset) < EPS && distance(a, u) < TOL {
        let phi = dot(zero, w).atan2(dot(zero, v)).to_degrees();
        let keep = (-2..=2)
            .map(|k| {
                let shift = phi + 360. * f64::from(k);
                (pos.min(to + shift) - (-neg).max(from + shift)).max(0.)
            })
            .sum::<f64>()
            .min(width)
            .min(pos + neg);
        effects["retained_deg"] = json!(keep);
        effects["added_deg"] = json!(width - keep);
        effects["removed_deg"] = json!(pos + neg - keep);
    }
    Ok(effects)
}

pub(super) fn read(f: &Obj) -> Result<Box<RevolveFrame>> {
    let profile = f.obj("Profile")?;
    let s = profile.obj("Parent")?;
    let line = f.obj("AxisEntity")?;
    let plane = s.obj("PlanarEntity")?;
    ensure!(
        line.int("Type")? == 83896064
            && line.obj("Parent")?.same(&s)?
            && plane.int("Type")? == 83887616
            && plane.int("DefinitionType")? == 12044,
        "Use a sketch line on a dedicated assembly work plane"
    );
    let def = plane.obj("Definition")?;
    let region = profile.obj("RegionProperties")?;
    let frame = RevolveFrame {
        plane: plane.text("Name")?,
        origin_mm: xyz(&def.obj("OriginPoint")?)?,
        x_direction: inspect::vector(&def.obj("XAxis")?)?,
        y_direction: inspect::vector(&def.obj("YAxis")?)?,
        axis_start_mm: xyz(&line.obj("StartSketchPoint")?.obj("Geometry3d")?)?,
        axis_end_mm: xyz(&line.obj("EndSketchPoint")?.obj("Geometry3d")?)?,
        centroid_mm: xyz(&s.make("SketchToModelSpace", vec![region.obj("Centroid")?.as_arg()])?)?,
        area_mm2: region.number("Area")? * 100.,
        points_mm: group(&s, "SketchPoints")?
            .iter()
            .map(|p| xyz(&p.obj("Geometry3d")?))
            .collect::<Result<_>>()?,
    };
    frame.validate()?;
    Ok(Box::new(frame))
}

pub(super) fn guard(c: &Obj, f: &Obj) -> Result<Value> {
    let s = f.obj("Profile")?.obj("Parent")?;
    let plane = s.obj("PlanarEntity")?;
    ensure!(
        c.obj("WorkPlanes")?
            .item(plane.text("Name")?.as_str())?
            .same(&plane)?
            && c.obj("Sketches")?
                .item(s.text("Name")?.as_str())?
                .same(&s)?
            && !s.flag("DeferUpdates")?
            && s.int("HealthStatus")? == 11778
            && !plane.flag("IsCoordinateSystemElement")?
            && !plane.flag("Adaptive")?
            && !plane.flag("IsOwnedByFeature")?
            && !plane.flag("HasReferenceComponent")?
            && matches!(plane.int("HealthStatus")?, 11778 | 11785)
            && group(&plane.obj("Definition")?, "Constraints")?.is_empty()
            && group(&s, "ProjectedCuts")?.is_empty(),
        "Expected a local unconstrained assembly work plane and solved sketch"
    );
    // Inventor also lists the unnamed internal revolution and its profile.
    for parent in [&plane, &s] {
        for dep in group(parent, "Dependents")? {
            ensure!(
                dep.same(f)?
                    || dep.same(&s)?
                    || (dep.int("Type")? == f.int("Type")? && dep.text("Name")?.is_empty())
                    || (dep.int("Type")? == 83898624 && dep.obj("Parent")?.same(&s)?),
                "Work plane or sketch also drives another feature"
            );
        }
    }
    let mut parameters = vec![];
    for name in ["Extent", "ExtentTwo"] {
        if f.int("ExtentType")? != 20738 || (name == "ExtentTwo" && !f.flag("IsTwoDirectional")?) {
            continue;
        }
        let p = f.obj(name)?.obj("Angle")?;
        ensure!(
            group(&p, "Dependents")?.is_empty(),
            "Angle drives another parameter"
        );
        parameters.push(p.text("Name")?);
    }
    let mut points = vec![];
    for p in group(&s, "SketchPoints")? {
        ensure!(!p.flag("Reference")?, "Projected sketch point");
        points.push(live::key(&p)?);
    }
    let mut curves = vec![];
    for e in group(&s, "SketchEntities")? {
        ensure!(!e.flag("Reference")?, "Projected sketch entity");
        curves.push(live::key(&e)?);
    }
    Ok(
        json!({"history":rebuild::history(c,f)?,"plane":live::key(&plane)?,
        "points":points,"entities":curves,"angle_parameters":parameters,
        "dimensions":s.obj("DimensionConstraints")?.int("Count")?,
        "constraints":s.obj("GeometricConstraints")?.int("Count")?}),
    )
}

pub(super) fn move_plane(x: &Ctx<'_>, f: &Obj, frame: &RevolveFrame) -> Result<()> {
    f.obj("Profile")?.obj("Parent")?.obj("PlanarEntity")?.call(
        "SetFixed",
        vec![
            x.p3(frame.origin_mm)?.as_arg(),
            x.unit(frame.x_direction)?.as_arg(),
            x.unit(frame.y_direction)?.as_arg(),
        ],
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn angular(direction: Sense) -> Angular {
        Angular {
            direction,
            angle_deg: 135.,
            opposite_deg: None,
        }
    }
    fn fixture() -> RevolveFrame {
        RevolveFrame {
            plane: "section".into(),
            origin_mm: [-5., 0., 0.],
            x_direction: [1., 0., 0.],
            y_direction: [0., -1., 0.],
            axis_start_mm: [0.; 3],
            axis_end_mm: [10., 0., 0.],
            centroid_mm: [-3., -1., 0.],
            area_mm2: 8.,
            points_mm: vec![[0.; 3], [10., 0., 0.], [-5., -2., 0.]],
        }
    }
    fn change(from_deg: f64, to_deg: f64) -> Change {
        Change::RevolveSector {
            from_deg,
            to_deg,
            axis_direction: None,
            offset_mm: None,
            reference_direction: None,
        }
    }

    #[test]
    fn native_angle_semantics_are_preserved() -> Result<()> {
        for (sense, phase) in [
            (Sense::Positive, -40.),
            (Sense::Negative, 70.),
            (Sense::Symmetric, 15.),
        ] {
            let mut a = angular(sense);
            assert_eq!(position(&mut a, -40., 70.)?, phase);
            assert!(a.direction == sense);
            assert_eq!(a.sides()?.into_iter().sum::<f64>(), 110.);
            assert!(a.opposite_deg.is_none());
        }
        for sense in [Sense::Negative, Sense::Positive] {
            let mut a = angular(sense);
            a.opposite_deg = Some(5.);
            assert_eq!(position(&mut a, -80., 25.)?, 0.);
            assert_eq!(a.sides()?, [25., 80.]);
            assert!(position(&mut a, 25., 30.).is_err());
        }
        let mut full = angular(Sense::Full);
        full.angle_deg = 360.;
        assert!(position(&mut full, 0., 180.).is_err());
        assert_eq!(position(&mut full, -75., 285.)?, -75.);
        Ok(())
    }

    #[test]
    fn translation_tilt_and_inverse_are_rigid() -> Result<()> {
        let mut a = angular(Sense::Positive);
        let mut frame = fixture();
        frame.validate()?;
        let report = preview(
            &mut frame,
            &mut a,
            &Change::RevolveSector {
                from_deg: -30.,
                to_deg: 60.,
                offset_mm: Some([3., 1., 7.]),
                axis_direction: Some([0., 0., 2.]),
                reference_direction: Some([2., 0., 0.]),
            },
        )?;
        frame.validate()?;
        assert!(!report["retained_deg"].is_number());
        assert!(distance(frame.centroid_mm, [3. + 3f64.sqrt() / 2., 0.5, 4.]) < 1e-8);
        assert!(distance(frame.axis_end_mm, [3., 1., 17.]) < 1e-8);
        preview(
            &mut frame,
            &mut a,
            &Change::RevolveSector {
                from_deg: 0.,
                to_deg: 135.,
                offset_mm: Some([-3., -1., -7.]),
                axis_direction: Some([1., 0., 0.]),
                reference_direction: Some([0., -1., 0.]),
            },
        )?;
        assert!(frame.matches(&fixture()));
        Ok(())
    }

    #[test]
    fn wrapping_intervals_and_one_turn() -> Result<()> {
        let mut frame = fixture();
        let mut a = angular(Sense::Positive);
        let fx = preview(&mut frame, &mut a, &change(270., 360.))?;
        assert_eq!(fx["retained_deg"], 0.);
        let fx = preview(&mut frame, &mut a, &change(-270., 90.))?;
        assert_eq!(fx["retained_deg"], 90.);
        assert_eq!(a.sides()?, [360., 0.]);
        let fx = preview(&mut frame, &mut a, &change(-10., 20.))?;
        assert_eq!(fx["retained_deg"], 30.);
        Ok(())
    }

    #[test]
    fn refuse_invalid_pose_or_bounds() {
        for (lo, hi) in [
            (90., -90.),
            (10., 10.),
            (-360., 1.),
            (-361., -90.),
            (1., f64::NAN),
        ] {
            assert!(
                preview(
                    &mut fixture(),
                    &mut angular(Sense::Positive),
                    &change(lo, hi)
                )
                .is_err()
            );
        }
        for point in [[0., 0., 1.], [1., 0., 0.], [0., f64::NAN, 0.]] {
            let mut frame = fixture();
            frame.centroid_mm = point;
            assert!(frame.validate().is_err());
        }
    }
}
