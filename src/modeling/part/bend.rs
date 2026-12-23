use super::*;

#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum BendShape {
    ArcLengthAngle { arc_length_mm: f64, angle_deg: f64 },
    RadiusAngle { radius_mm: f64, angle_deg: f64 },
    RadiusArcLength { radius_mm: f64, arc_length_mm: f64 },
}

request!(BendPart{
    name:String,body:i32,sketch:String,
    /// 1-based SketchLines index on the bending sketch.
    line:i32,shape:BendShape,side:Direction,
    /// True bends along the sketch normal. Default true.
    normal:Option<bool>,minimum:Option<bool>
});
request!(BendPlan { shape: BendShape });

struct ArcSpec {
    mode: i32,
    one: f64,
    two: f64,
    r: f64,
    rad: f64,
    length: f64,
}
impl ArcSpec {
    fn describe(&self) -> Value {
        let half = self.rad / 2.;
        json!({"radius_mm":self.r,"arc_length_mm":self.length,"angle_deg":self.rad.to_degrees(),
            "chord_mm":2.*self.r*half.sin(),"sagitta_mm":2.*self.r*(half/2.).sin().powi(2),
            "native_type":self.mode})
    }
    fn verify(
        &self,
        f: &Obj,
        side: Option<Direction>,
        normal: Option<bool>,
        minimum: Option<bool>,
    ) -> Result<Value> {
        ensure!(
            f.int("BendPartType")? == self.mode,
            "Bend parameterization changed"
        );
        let mut out = self.describe();
        for (key, expected) in [("InputOne", self.one), ("InputTwo", self.two)] {
            let p = f.obj(key)?;
            let v = p.number("Value")?;
            ensure!(
                (v - expected).abs() <= 1e-8 * expected.abs().max(1.),
                "Bend {key} differs from request"
            );
            out[key] = json!({"parameter":p.text("Name")?,"expression":p.text("Expression")?});
        }
        out["normal"] = json!(f.flag("BendInSketchNormalDirection")?);
        out["minimum"] = json!(f.flag("BendMinimum")?);
        let direction = f.int("BendSide")?;
        if let Some(expected) = side {
            ensure!(
                direction == i32::try_from(&expected.code())?,
                "Bend side changed"
            );
        }
        ensure!(
            normal.is_none_or(|n| out["normal"] == n)
                && minimum.is_none_or(|m| out["minimum"] == m),
            "Bend options changed"
        );
        out["side"] = json!(match direction {
            20993 => "positive",
            20994 => "negative",
            20995 => "symmetric",
            _ => bail!("Unexpected bend side"),
        });
        Ok(out)
    }
}

impl BendShape {
    fn spec(&self) -> Result<ArcSpec> {
        let (mode, r, rad, length) = match *self {
            Self::ArcLengthAngle {
                arc_length_mm: l,
                angle_deg: a,
            } => (83457, l / a.to_radians(), a.to_radians(), l),
            Self::RadiusAngle {
                radius_mm: r,
                angle_deg: a,
            } => (83458, r, a.to_radians(), r * a.to_radians()),
            Self::RadiusArcLength {
                radius_mm: r,
                arc_length_mm: l,
            } => (83459, r, l / r, l),
        };
        ensure!(
            rad > 0. && rad < std::f64::consts::TAU,
            "Bend arc must be greater than 0 and less than 360 degrees"
        );
        positive(r)?;
        positive(length)?;
        Ok(ArcSpec {
            mode,
            r,
            rad,
            length,
            one: if mode == 83457 { length / 10. } else { r / 10. },
            two: if mode == 83459 { length / 10. } else { rad },
        })
    }
    pub(in crate::modeling) fn check(&self) -> Result<()> {
        self.spec().map(|_| ())
    }
    pub(in crate::modeling) fn revise(
        &self,
        f: &Obj,
        side: Option<Direction>,
        normal: Option<bool>,
        minimum: Option<bool>,
    ) -> Result<Value> {
        let spec = self.spec()?;
        ensure!(
            f.int("BendPartType")? == spec.mode,
            "Keep the existing pair of driving dimensions"
        );
        for (key, value) in [("InputOne", spec.one), ("InputTwo", spec.two)] {
            f.obj(key)?.set("Value", value)?;
        }
        if let Some(v) = side {
            f.set("BendSide", v.code())?;
        }
        if let Some(v) = normal {
            f.set("BendInSketchNormalDirection", v)?;
        }
        if let Some(v) = minimum {
            f.set("BendMinimum", v)?;
        }
        spec.verify(f, side, normal, minimum)
    }
}
pub fn bend_plan(p: BendPlan) -> Result<Value> {
    let mut v = p.shape.spec()?.describe();
    v["scope"] = json!(
        "Reference circular arc only. Stock fit, bend direction, neutral axis and body deformation require Inventor."
    );
    Ok(v)
}
impl BendPart {
    pub(in crate::modeling) fn validate(&self, s: &mut Symbols) -> Result<()> {
        index(self.body)?;
        index(self.line)?;
        self.shape.check()?;
        s.needs("sketch", &self.sketch)?;
        s.add("feature", &self.name)
    }
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let spec = self.shape.spec()?;
        let line = x
            .sketch(&self.sketch)?
            .obj("SketchLines")?
            .item(self.line)?;
        let b = checked_body(x, self.body, true)?;
        let f = x.features()?.obj("BendPartFeatures")?.make(
            "Add",
            vec![
                line.as_arg(),
                spec.mode.into(),
                spec.one.into(),
                spec.two.into(),
                self.side.code(),
                self.normal.unwrap_or(true).into(),
                b.as_arg(),
                self.minimum.unwrap_or(true).into(),
            ],
        )?;
        let details = spec.verify(
            &f,
            Some(self.side),
            Some(self.normal.unwrap_or(true)),
            Some(self.minimum.unwrap_or(true)),
        )?;
        ensure!(f.obj("BendLine")?.same(&line)?, "Bend line changed");
        finish(f, &self.name, details)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bend_dimensions_and_native_units() -> Result<()> {
        let l = 5. * std::f64::consts::PI;
        for (a, code, one, two) in [
            (
                BendShape::ArcLengthAngle {
                    arc_length_mm: l,
                    angle_deg: 90.,
                },
                83457,
                l / 10.,
                l / 10.,
            ),
            (
                BendShape::RadiusAngle {
                    radius_mm: 10.,
                    angle_deg: 90.,
                },
                83458,
                1.,
                l / 10.,
            ),
            (
                BendShape::RadiusArcLength {
                    radius_mm: 10.,
                    arc_length_mm: l,
                },
                83459,
                1.,
                l / 10.,
            ),
        ] {
            let s = a.spec()?;
            assert_eq!(s.mode, code);
            for (v, w) in [
                (s.r, 10.),
                (s.length, l),
                (s.one, one),
                (s.two, two),
                (s.rad, std::f64::consts::FRAC_PI_2),
            ] {
                assert!((v - w).abs() < 1e-10);
            }
        }
        Ok(())
    }
}
