use super::check::Symbols;
use super::*;
request!(Relief {
    width_mm: f64,
    extra_depth_mm: f64
});
request!(ThreadFrame {
    origin_mm: P3,
    direction: P3,
    radial: P3
});
impl ThreadFrame {
    fn directions(&self) -> Result<(P3, P3)> {
        check::coord(self.origin_mm)?;
        let z = select::unit(self.direction)?;
        let r = select::unit(self.radial)?;
        ensure!(
            select::dot(z, r).abs() < 1e-8,
            "Radial reference must be perpendicular to thread axis"
        );
        Ok((z, r))
    }
    fn point(&self, r: f64, z: f64) -> Result<P3> {
        let (axis, radial) = self.directions()?;
        let p = cage::add(
            self.origin_mm,
            cage::add(cage::mul(axis, z), cage::mul(radial, r)),
        );
        check::coord(p)?;
        Ok(p)
    }
}
request!(ThreadCut{
    name:String,
    /// Single cylindrical blank or bore concentric with the specified local Z axis.
    internal:bool, major_mm:f64,minor_mm:f64,pitch_mm:f64,turns:f64,
    /// Optional thread coordinate frame. Defaults to world Z and radial +X.
    frame:Option<ThreadFrame>,
    /// Local Z at the centre of the initial groove section.
    start_z_mm:f64,clockwise:bool,
    /// Axial width of the cut at the stock surface and at the root.
    mouth_mm:f64,root_mm:f64,relief:Option<Relief>
});
impl ThreadCut {
    fn sections(&self) -> Result<(Vec<P2>, Option<Vec<P2>>)> {
        for n in [
            self.major_mm,
            self.minor_mm,
            self.pitch_mm,
            self.mouth_mm,
            self.root_mm,
        ] {
            positive(n)?;
        }
        ensure!(self.turns > 0. && self.turns <= 1000., "Invalid turn count");
        ensure!(self.major_mm - self.minor_mm >= 0.02, "Invalid diameters");
        ensure!(
            self.pitch_mm > self.mouth_mm && self.mouth_mm >= self.root_mm,
            "Require pitch > mouth >= root > 0"
        );
        let z = self.start_z_mm;
        let end = z + self.pitch_mm * self.turns;
        check::coord([z, end])?;
        let (stock, root) = if self.internal {
            (self.minor_mm / 2., self.major_mm / 2.)
        } else {
            (self.major_mm / 2., self.minor_mm / 2.)
        };
        let sign = (stock - root).signum();
        let overlap = 0.01_f64.min((stock - root).abs() * 0.05).min(stock * 0.05);
        let outside = stock + sign * overlap;
        let mouth = self.mouth_mm + (self.mouth_mm - self.root_mm) * overlap / (stock - root).abs();
        ensure!(mouth < self.pitch_mm, "Insufficient space between turns");
        let section = vec![
            [outside, z - mouth / 2.],
            [root, z - self.root_mm / 2.],
            [root, z + self.root_mm / 2.],
            [outside, z + mouth / 2.],
        ];
        let relief = if let Some(r) = &self.relief {
            positive(r.width_mm)?;
            positive(r.extra_depth_mm)?;
            let bottom = root - sign * r.extra_depth_mm;
            ensure!(
                bottom > 0. && r.width_mm >= mouth,
                "Invalid relief width or depth"
            );
            Some(vec![
                [outside, end - r.width_mm / 2.],
                [bottom, end - r.width_mm / 2.],
                [bottom, end + r.width_mm / 2.],
                [outside, end + r.width_mm / 2.],
            ])
        } else {
            None
        };
        Ok((section, relief))
    }
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        let (profile, relief) = self.sections()?;
        if let Some(frame) = &self.frame {
            s.add("axis", &format!("{}_Axis", self.name))?;
            s.add("plane", &format!("{}_Plane", self.name))?;
            for [r, z] in profile.into_iter().chain(relief.into_iter().flatten()) {
                frame.point(r, z)?;
            }
        }
        s.add("feature", &self.name)?;
        s.add("sketch", &format!("{}_Profile", self.name))?;
        if self.relief.is_some() {
            s.add("feature", &format!("{}_Relief", self.name))?;
            s.add("sketch", &format!("{}_ReliefProfile", self.name))?;
        }
        s.budget += self.turns.ceil() as usize;
        Ok(())
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        ensure!(
            x.c.obj("SurfaceBodies")?.int("Count")? == 1 && x.body(1)?.flag("IsSolid")?,
            "Use one solid concentric with the thread axis"
        );
        let (section, relief) = self.sections()?;
        let (axis, plane) = if let Some(frame) = &self.frame {
            let (dir, rad) = frame.directions()?;
            let axis = format!("{}_Axis", self.name);
            let plane = format!("{}_Plane", self.name);
            x.work(&Work::Axis {
                name: axis.clone(),
                origin_mm: frame.origin_mm,
                direction: dir,
            })?;
            x.work(&Work::FixedPlane {
                name: plane.clone(),
                origin_mm: frame.origin_mm,
                x_direction: rad,
                y_direction: dir,
            })?;
            x.axis(&axis)?.set("Visible", false)?;
            x.plane(&plane)?.set("Visible", false)?;
            (axis, plane)
        } else {
            ("Z".to_owned(), "XZ".to_owned())
        };
        let sketch = |name: &str, profile: Vec<P2>| -> Result<()> {
            let s = x.start_sketch(&Some(plane.clone()), &None)?;
            s.set("Name", name)?;
            let points = s.obj("SketchPoints")?;
            let lines = s.obj("SketchLines")?;
            let mut verts = vec![];
            for [r, z] in profile {
                let at = s.make(
                    "ModelToSketchSpace",
                    vec![
                        x.p3(match &self.frame {
                            Some(f) => f.point(r, z)?,
                            None => [r, 0., z],
                        })?
                        .as_arg(),
                    ],
                )?;
                verts.push(points.make("Add", vec![at.as_arg(), false.into()])?);
            }
            for i in 0..verts.len() {
                lines.call(
                    "AddByTwoPoints",
                    vec![verts[i].as_arg(), verts[(i + 1) % verts.len()].as_arg()],
                )?;
            }
            s.call("Solve", vec![])?;
            Ok(())
        };
        let profile = format!("{}_Profile", self.name);
        sketch(&profile, section)?;
        let cut = x.coil(&Coil {
            name: self.name.clone(),
            sketch: profile,
            axis: axis.clone(),
            pitch_mm: Some(self.pitch_mm),
            turns: Some(self.turns),
            height_mm: None,
            taper_deg: None,
            flat_start: None,
            flat_end: None,
            clockwise: self.clockwise,
            reverse: None,
            spiral: None,
            operation: Operation::Cut,
        })?;
        let mut result = finish_feature(cut, &self.name)?;
        if let Some(section) = relief {
            let relief_name = format!("{}_Relief", self.name);
            let name = format!("{relief_name}Profile");
            sketch(&name, section)?;
            let rev = x.features()?.obj("RevolveFeatures")?.make(
                "AddFull",
                vec![
                    x.profile(&name, false)?.as_arg(),
                    x.axis(&axis)?.as_arg(),
                    Operation::Cut.code(),
                ],
            )?;
            result["relief"] = finish_feature(rev, &relief_name)?;
        }
        Ok(result)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn frame_rotation() -> Result<()> {
        let mut f = ThreadFrame {
            origin_mm: [10., 20., 30.],
            direction: [0., 2., 0.],
            radial: [0., 0., -3.],
        };
        assert_eq!(f.point(4., 6.)?, [10., 26., 26.]);
        f.radial = [0., 1., 0.];
        assert!(f.directions().is_err());
        Ok(())
    }
    #[test]
    fn axial_sections() {
        let mut input = ThreadCut {
            name: "Thread".into(),
            frame: None,
            internal: false,
            major_mm: 10.,
            minor_mm: 8.,
            pitch_mm: 2.,
            turns: 4.,
            start_z_mm: 2.,
            clockwise: true,
            mouth_mm: 1.5,
            root_mm: 0.3,
            relief: Some(Relief {
                width_mm: 2.,
                extra_depth_mm: 0.5,
            }),
        };
        let (s, r) = input.sections().unwrap();
        assert!(s[0][0] > 5.);
        assert_eq!(s[1][0], 4.);
        assert_eq!(r.unwrap()[1], [3.5, 9.]);
        input.internal = true;
        let (s, r) = input.sections().unwrap();
        assert!(s[0][0] < 4.);
        assert_eq!(s[1][0], 5.);
        assert_eq!(r.unwrap()[1], [5.5, 9.]);
        input.pitch_mm = 1.5;
        assert!(input.sections().is_err());
    }
}
