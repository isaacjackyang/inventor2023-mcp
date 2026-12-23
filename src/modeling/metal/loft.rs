use super::*;
request!(FlangeSection {
    sketch:String,
    /// Ordered, connected entities on this planar sketch.
    curves:Vec<EntityRef>
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum FlangeOutput {
    DieFormed {},
    ChordTolerance { tolerance_mm: f64 },
    FacetAngle { angle_deg: f64 },
    FacetDistance { distance_mm: f64 },
}
impl FlangeOutput {
    fn native(&self) -> Result<(i32, Option<f64>)> {
        Ok(match self {
            Self::DieFormed {} => (91137, None),
            Self::ChordTolerance { tolerance_mm } => {
                ensure!(
                    tolerance_mm.is_finite() && *tolerance_mm > 0. && *tolerance_mm <= 100000.,
                    "Invalid chord tolerance"
                );
                (91138, Some(tolerance_mm / 10.))
            }
            Self::FacetAngle { angle_deg } => {
                angle(*angle_deg)?;
                (91139, Some(angle_deg.to_radians()))
            }
            Self::FacetDistance { distance_mm } => {
                positive(*distance_mm)?;
                (91140, Some(distance_mm / 10.))
            }
        })
    }
    pub(super) fn check(
        &self,
        s: &mut Symbols,
        sections: &[FlangeSection; 2],
        join_body: Option<i32>,
        thickness: Option<f64>,
    ) -> Result<()> {
        self.native()?;
        ensure!(
            sections[0].sketch.to_lowercase() != sections[1].sketch.to_lowercase(),
            "Select two distinct flange sketches"
        );
        for p in sections {
            s.needs("sketch", &p.sketch)?;
            s.budget += route::planar_curves(&p.curves)?;
        }
        if let Some(id) = join_body {
            index(id)?;
            ensure!(
                thickness.is_none(),
                "Cannot set initial thickness when joining an existing body"
            );
        }
        optional_mm(thickness)
    }
    pub(super) fn definition(
        &self,
        x: &Ctx<'_>,
        all: &Obj,
        profiles: &[FlangeSection; 2],
        join_body: Option<i32>,
        direction: Option<Direction>,
        converge: Option<bool>,
    ) -> Result<Obj> {
        let path = |p: &FlangeSection| route::planar_path(x, &p.sketch, &p.curves);
        let [a, b] = [path(&profiles[0])?, path(&profiles[1])?];
        let def = all.make("CreateLoftedFlangeDefinition", vec![a.as_arg(), b.as_arg()])?;
        if let Some(id) = join_body {
            def.set("Operation", Operation::Join.code())?;
            def.set_ref("AffectedBodies", &x.bodies(&[id])?)?;
        } else {
            def.set("Operation", Operation::NewBody.code())?;
        }
        let (kind, v) = self.native()?;
        let mut args = vec![kind.into()];
        if let Some(tol) = v {
            args.push(tol.into());
        }
        def.call("SetOutputType", args)?;
        if let Some(dir) = direction {
            def.set("ExtentDirection", dir.code())?;
        }
        if let Some(flag) = converge {
            def.set("Converge", flag)?;
        }
        ensure!(
            def.int("OutputType")? == kind,
            "Unexpected lofted flange output type"
        );
        Ok(def)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn output_types_preserve_native_length_and_angle_units() {
        for (output, id, value) in [
            (FlangeOutput::DieFormed {}, 91137, None),
            (
                FlangeOutput::ChordTolerance {
                    tolerance_mm: 0.005,
                },
                91138,
                Some(0.0005),
            ),
            (
                FlangeOutput::FacetDistance { distance_mm: 25. },
                91140,
                Some(2.5),
            ),
            (
                FlangeOutput::FacetAngle { angle_deg: 30. },
                91139,
                Some(std::f64::consts::PI / 6.),
            ),
        ] {
            assert_eq!(output.native().unwrap(), (id, value));
        }
        assert!(
            FlangeOutput::ChordTolerance {
                tolerance_mm: f64::NAN
            }
            .native()
            .is_err()
        );
    }
}
