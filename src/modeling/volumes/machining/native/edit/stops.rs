//! Change the *original* radial IAM stop planes. Inventor 2023 implements
//! WorkPlane.SetFixed on these, even when reassigning the extent is unavailable.
use super::*;
use crate::modeling::sketch_guard::group;
use select::{distance, norm};

const TOL: f64 = 1e-8;

#[derive(Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct Stop {
    plane: String,
    origin_mm: P3,
    x_direction: P3,
    y_direction: P3,
    extend: bool,
}

#[derive(Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(super) struct Planes {
    section: Box<RevolveFrame>,
    from: Option<Stop>,
    to: Stop,
    minimum_solution: bool,
    /// Some Inventor plane solutions have no readable reversal flag.
    solution_direction_reversed: Option<bool>,
}

impl Stop {
    fn angle(&self, frame: &RevolveFrame) -> Result<f64> {
        check::label(&self.plane)?;
        check::coord(self.origin_mm)?;
        let [u, v, w] = frame.axes()?;
        let (x, y) = (self.x_direction, self.y_direction);
        let n = cross(x, y);
        ensure!(
            frame.plane != self.plane
                && (norm(x) - 1.).abs() < TOL
                && (norm(y) - 1.).abs() < TOL
                && dot(x, y).abs() < TOL
                && dot(n, u).abs() < TOL
                && dot(n, sub(self.origin_mm, frame.axis_start_mm)).abs() < EPS,
            "Expected a separate stop plane containing the rotation axis"
        );
        // A plane is unoriented. The short solution uses the half closest to the section.
        let a = (-dot(n, v)).atan2(dot(n, w)).to_degrees();
        Ok((a + 90.).rem_euclid(180.) - 90.)
    }

    fn rotate(&mut self, frame: &RevolveFrame, target: f64) -> Result<()> {
        let [axis, _, _] = frame.axes()?;
        let delta = target - self.angle(frame)?;
        let (s, c) = delta.to_radians().sin_cos();
        let turn = |v| {
            add(
                add(mul(v, c), mul(cross(axis, v), s)),
                mul(axis, dot(axis, v) * (1. - c)),
            )
        };
        let o = frame.axis_start_mm;
        self.origin_mm = add(o, turn(sub(self.origin_mm, o)));
        self.x_direction = turn(self.x_direction);
        self.y_direction = turn(self.y_direction);
        ensure!(
            (self.angle(frame)? - target).abs() < TOL,
            "Ambiguous plane rotation"
        );
        Ok(())
    }

    fn matches(&self, b: &Self) -> bool {
        self.plane == b.plane
            && self.extend == b.extend
            && distance(self.origin_mm, b.origin_mm) < EPS
            && distance(self.x_direction, b.x_direction) < TOL
            && distance(self.y_direction, b.y_direction) < TOL
    }

    fn read(c: &Obj, e: &Obj, side: &str, flag: &str) -> Result<Self> {
        let p = e.obj(side)?;
        let plane = p.text("Name")?;
        ensure!(
            p.int("Type")? == 83887616
                && p.int("DefinitionType")? == 12044
                && c.obj("WorkPlanes")?.item(plane.as_str())?.same(&p)?,
            "Expected original local assembly work plane"
        );
        let d = p.obj("Definition")?;
        Ok(Self {
            plane,
            origin_mm: xyz(&d.obj("OriginPoint")?)?,
            x_direction: inspect::vector(&d.obj("XAxis")?)?,
            y_direction: inspect::vector(&d.obj("YAxis")?)?,
            extend: e.flag(flag)?,
        })
    }
    fn guard(&self, c: &Obj, f: &Obj) -> Result<String> {
        let p = c.obj("WorkPlanes")?.item(self.plane.as_str())?;
        ensure!(
            !p.flag("IsCoordinateSystemElement")?
                && !p.flag("Adaptive")?
                && !p.flag("IsOwnedByFeature")?
                && !p.flag("HasReferenceComponent")?
                && !p.flag("Grounded")?
                && matches!(p.int("HealthStatus")?, 11778 | 11785)
                && group(&p, "DrivenBy")?.is_empty()
                && group(&p.obj("Definition")?, "Constraints")?.is_empty(),
            "Stop plane has external drivers or is locked"
        );
        let mut owned = false;
        for dep in group(&p, "Dependents")? {
            if dep.same(f)? {
                owned = true;
            } else {
                ensure!(
                    dep.int("Type")? == f.int("Type")? && dep.text("Name")?.is_empty(),
                    "Stop plane drives another object"
                );
            }
        }
        ensure!(owned, "Unverified stop plane dependency");
        live::key(&p)
    }
    fn write(&self, x: &Ctx<'_>) -> Result<()> {
        x.c.obj("WorkPlanes")?.item(self.plane.as_str())?.call(
            "SetFixed",
            vec![
                x.p3(self.origin_mm)?.as_arg(),
                x.unit(self.x_direction)?.as_arg(),
                x.unit(self.y_direction)?.as_arg(),
            ],
        )?;
        Ok(())
    }
}

impl Planes {
    fn range(&self) -> Result<[f64; 2]> {
        self.section.validate()?;
        let a = self
            .from
            .as_ref()
            .map(|p| p.angle(&self.section))
            .transpose()?
            .unwrap_or_default();
        let b = self.to.angle(&self.section)?;
        ensure!(
            self.minimum_solution
                && self.solution_direction_reversed != Some(true)
                && self
                    .from
                    .as_ref()
                    .is_none_or(|p| p.plane != self.to.plane && a.abs() > EPS)
                && a.abs() < 90. - EPS
                && b > EPS
                && b < 90. - EPS
                && b - a > EPS
                && b - a < 180. - EPS,
            "Use distinct radial stops within +/-90 degrees with a positive short solution"
        );
        Ok([a, b])
    }
    pub(super) fn validate(&self) -> Result<()> {
        self.range().map(|_| ())
    }
    pub(super) fn preview(&mut self, from: Option<f64>, to: f64, version: &str) -> Result<Value> {
        let before = self.range()?;
        ensure!(
            !version.trim().is_empty()
                && version.len() <= 512
                && from.is_some() == self.from.is_some(),
            "Use current geometry_version and supply from_deg exactly for a from-to extent"
        );
        if let (Some(p), Some(a)) = (&mut self.from, from) {
            p.rotate(&self.section, a)?;
        }
        self.to.rotate(&self.section, to)?;
        let after = self.range()?;
        let [_, radial, _] = self.section.axes()?;
        let radius = dot(
            radial,
            sub(self.section.centroid_mm, self.section.axis_start_mm),
        );
        Ok(
            json!({"keeps_feature":true,"keeps_stops":true,"before_deg":before,"after_deg":after,
            "ideal_sweep_mm3":radius*self.section.area_mm2*(after[1]-after[0]).to_radians()}),
        )
    }
    pub(super) fn matches(&self, b: &Self) -> bool {
        self.minimum_solution == b.minimum_solution
            && self.solution_direction_reversed == b.solution_direction_reversed
            && self.section.matches(&b.section)
            && self.to.matches(&b.to)
            && match (&self.from, &b.from) {
                (Some(p), Some(q)) => p.matches(q),
                (None, None) => true,
                _ => false,
            }
    }
    pub(super) fn read(c: &Obj, f: &Obj) -> Result<Box<Self>> {
        let kind = f.int("ExtentType")?;
        let e = f.obj("Extent")?;
        ensure!(
            matches!(kind, 20741 | 20742)
                && !f.flag("IsTwoDirectional")?
                && e.int("Direction")? == 20993,
            "Expected positive plane stops"
        );
        let stops = Self {
            section: sector::read(f)?,
            from: (kind == 20742)
                .then(|| Stop::read(c, &e, "FromFace", "ExtendFromFace"))
                .transpose()?,
            to: Stop::read(c, &e, "ToFace", "ExtendToFace")?,
            minimum_solution: e.flag("MinimumSolution")?,
            solution_direction_reversed: e.flag("SolutionDirectionReversed").ok(),
        };
        stops.validate()?;
        Ok(Box::new(stops))
    }
    pub(super) fn guard(&self, c: &Obj, f: &Obj) -> Result<Value> {
        let to = self.to.guard(c, f)?;
        let from = self.from.as_ref().map(|p| p.guard(c, f)).transpose()?;
        ensure!(from.as_ref() != Some(&to), "Aliased plane keys");
        Ok(
            json!({"from":from,"to":to,"section":sector::guard(c,f)?,"scope":live::user_length_scope(c)?}),
        )
    }
    pub(super) fn apply(&self, x: &Ctx<'_>, f: &Obj, next: &Self, approved: &Value) -> Result<()> {
        ensure!(
            self.matches(Self::read(x.c, f)?.as_ref()) && self.guard(x.c, f)? == *approved,
            "Stop planes changed before edit"
        );
        if let (Some(p), Some(q)) = (&self.from, &next.from)
            && !p.matches(q)
        {
            q.write(x)?;
        }
        if !self.to.matches(&next.to) {
            next.to.write(x)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn datum() -> Result<Planes> {
        let section: Box<RevolveFrame> = serde_json::from_value(json!({
        "plane":"Base","origin_mm":[1.,2.,3.],"x_direction":[0.,0.,1.],"y_direction":[0.,1.,0.],
        "axis_start_mm":[1.,2.,3.],"axis_end_mm":[1.,2.,5.],"centroid_mm":[1.,6.,4.],"area_mm2":4.0,
        "points_mm":[[1.,2.,3.],[1.,2.,5.]]}))?;
        section.validate()?;
        let mut to = Stop {
            plane: "End".to_owned(),
            origin_mm: [1., 7., 9.],
            x_direction: [0., -1., 0.],
            y_direction: [0., 0., -1.],
            extend: false,
        };
        to.rotate(&section, 35.)?;
        Ok(Planes {
            section,
            from: None,
            to,
            minimum_solution: true,
            solution_direction_reversed: None,
        })
    }

    #[test]
    fn off_center_stop_preserves_origin_offset_and_orientation() -> Result<()> {
        let mut state = datum()?;
        let before = state.clone();
        state.preview(None, 60., "v")?;
        assert!(distance(state.to.origin_mm, [1. - 5. * 3_f64.sqrt() / 2., 4.5, 9.]) < TOL);
        state.preview(None, 35., "v")?;
        assert!(state.matches(&before));
        Ok(())
    }
    #[test]
    fn rejects_axis_offset_alias_and_wrong_native_solution() -> Result<()> {
        let mut s = datum()?;
        s.from = Some(s.to.clone());
        assert!(s.validate().is_err());
        s.from = None;
        s.solution_direction_reversed = Some(true);
        assert!(s.validate().is_err());
        s.solution_direction_reversed = Some(false);
        s.to.origin_mm[0] += 0.5;
        assert!(s.validate().is_err());
        Ok(())
    }
}
