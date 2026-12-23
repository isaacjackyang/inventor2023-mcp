use super::*;
#[derive(Deserialize, Serialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum Motion {
    Translate {
        delta_mm: P3,
    },
    Rotate {
        origin_mm: P3,
        axis: P3,
        angle_deg: f64,
    },
}
struct Transform {
    r: [P3; 3],
    offset: P3,
}
impl Transform {
    fn rotate(&self, v: P3) -> P3 {
        self.r.map(|row| dot(row, v))
    }
    fn apply(&self, p: P3) -> P3 {
        add(self.rotate(p), self.offset)
    }
}
fn axis_vector(axis: &Obj) -> Result<P3> {
    unit(inspect::vector(&axis.obj("Line")?.obj("Direction")?)?)
}
fn axis_sign(direction: P3, axis: P3) -> Option<bool> {
    let reversed = dot(direction, axis) < 0.;
    let oriented = if reversed { mul(axis, -1.) } else { axis };
    (select::distance(direction, oriented) < 1e-12).then_some(reversed)
}
impl Motion {
    fn transform(&self) -> Result<Transform> {
        let mut t = Transform {
            r: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            offset: [0.; 3],
        };
        match *self {
            Self::Translate { delta_mm } => {
                check::vector(delta_mm)?;
                t.offset = delta_mm;
            }
            Self::Rotate {
                axis,
                origin_mm,
                angle_deg,
            } => {
                check::vector(axis)?;
                check::coord(origin_mm)?;
                ensure!(
                    angle_deg.abs() > 1e-7 && angle_deg.abs() < 360.,
                    "Expected nonzero rotation below one turn"
                );
                let u = unit(axis)?;
                let (s, c) = angle_deg.to_radians().sin_cos();
                // Rows of the forward transform are inverse-rotated basis vectors.
                t.r = t.r.map(|e| {
                    add(
                        add(mul(e, c), mul(cross(e, u), s)),
                        mul(u, dot(e, u) * (1. - c)),
                    )
                });
                t.offset = sub(origin_mm, t.rotate(origin_mm));
            }
        }
        Ok(t)
    }
    pub(super) fn screen(&self, body: &Obj, indices: &[i32]) -> Result<Value> {
        check::indices(indices)?;
        ensure!(indices.len() <= 128, "Limit to 128 faces");
        let t = self.transform()?;
        let faces = body.obj("Faces")?;
        let mut rows = vec![];
        let mut changed = false;
        for &id in indices {
            let face = faces.item(id)?;
            let p = xyz(&face.obj("PointOnFace")?)?;
            let q = t.apply(p);
            check::coord(q)?;
            let n = middle::face_normal(&face, p)?;
            let m = t.rotate(n);
            let step = dot(sub(q, p), n);
            let ty = face.int("SurfaceType")?;
            let invariant = ty == 5890 && step.abs() < 1e-7 && select::distance(m, n) < 1e-8;
            changed |= !invariant;
            rows.push(json!({"face":id,"surface":inspect::surface(ty),"point_mm":p,"mapped_mm":q,"normal":n,"mapped_normal":m,"normal_shift_mm":step,"unchanged_plane":invariant,"area_mm2":face.obj("Evaluator")?.number("Area")?*100.}));
        }
        ensure!(changed, "Motion leaves all selected planes unchanged");
        Ok(
            json!({"faces":rows,"rotation":t.r,"translation_mm":t.offset,"scope":"Assembly world coordinates. Translations use a parallel origin axis or add one hidden fixed assembly axis for an oblique direction. Re-trimming, blending and self-intersection require a native trial."}),
        )
    }
    pub(super) fn create(
        &self,
        x: &Ctx<'_>,
        body: i32,
        faces: &[i32],
        blend: Option<bool>,
        all: &Obj,
    ) -> Result<Obj> {
        let def = all.make("CreateDefinition", vec![x.faces(body, faces)?.as_arg()])?;
        match *self {
            Self::Translate { delta_mm } => {
                // IAM MoveFaceFeatures.Add rejects a free translation on
                // occurrence faces. Bind the distance to an assembly axis.
                let axes = x.d.obj("ComponentDefinition")?.obj("WorkAxes")?;
                let direction = unit(delta_mm)?;
                let mut reference = None;
                for i in 1..=3 {
                    let axis = axes.item(i)?;
                    let u = axis_vector(&axis)?;
                    if let Some(reversed) = axis_sign(direction, u) {
                        reference = Some((axis, reversed));
                        break;
                    }
                }
                let (axis, reversed) = if let Some(pair) = reference {
                    pair
                } else {
                    let axis = axes.make(
                        "AddFixed",
                        vec![
                            x.p3([0.; 3])?.as_arg(),
                            x.unit(direction)?.as_arg(),
                            false.into(),
                        ],
                    )?;
                    axis.set("Visible", false)?;
                    let reversed = axis_sign(direction, axis_vector(&axis)?)
                        .context("New assembly work axis has wrong orientation")?;
                    (axis, reversed)
                };
                let distance = select::norm(delta_mm);
                def.call(
                    "SetDirectionAndDistanceMoveType",
                    vec![
                        format!("{distance} mm").as_str().into(),
                        axis.as_arg(),
                        reversed.into(),
                    ],
                )?;
            }
            Self::Rotate {
                axis,
                origin_mm,
                angle_deg,
            } => {
                let tg = x.a.obj("TransientGeometry")?;
                let m = tg.make("CreateMatrix", vec![])?;
                let v = tg.make("CreateVector", unit(axis)?.map(V::from).to_vec())?;
                m.call(
                    "SetToRotation",
                    vec![
                        angle_deg.to_radians().into(),
                        v.as_arg(),
                        x.p3(origin_mm)?.as_arg(),
                    ],
                )?;
                def.call("SetFreeMoveType", vec![m.as_arg()])?;
            }
        }
        def.set("AutomaticBlending", blend.unwrap_or(false))?;
        all.make("Add", vec![def.as_arg()])
    }
    pub(super) fn verify(&self, f: &Obj, blend: Option<bool>, count: usize) -> Result<()> {
        let def = f.obj("Definition")?;
        ensure!(
            def.flag("AutomaticBlending")? == blend.unwrap_or(false)
                && def.obj("Faces")?.int("Count")? as usize == count,
            "Move face definition mismatch"
        );
        let native = def.obj("MoveFaceTypeDefinition")?;
        if let Self::Translate { delta_mm } = *self {
            ensure!(
                def.int("MoveFaceType")? == 91393,
                "Expected direction and distance move"
            );
            let direction = axis_vector(&native.obj("Direction")?)?;
            let length = native.obj("Distance")?.number("Value")? * 10.;
            let signed = if native.flag("DirectionReversed")? {
                -length
            } else {
                length
            };
            ensure!(
                length > 0. && select::distance(mul(direction, signed), delta_mm) < 1e-6,
                "Move face displacement changed"
            );
            return Ok(());
        }
        ensure!(def.int("MoveFaceType")? == 91395, "Expected free rotation");
        let m = native.obj("Transformation")?;
        let t = self.transform()?;
        ensure!(
            iam::rotation(&m)?
                .into_iter()
                .zip(t.r)
                .all(|(a, b)| select::distance(a, b) < 1e-8)
                && select::distance(xyz(&m.obj("Translation")?)?, t.offset) < 1e-5,
            "Move face transform changed"
        );
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn directed_translation_selects_only_parallel_axes() {
        let y = [0., 1., 0.];
        assert_eq!(axis_sign(y, y), Some(false));
        assert_eq!(axis_sign([0., -1., 0.], y), Some(true));
        assert_eq!(axis_sign([1e-8, 1., 0.], y), None);
        assert_eq!(axis_sign([1., 0., 0.], y), None);
    }
    #[test]
    fn rotation_about_remote_axis() -> Result<()> {
        let t = Motion::Rotate {
            origin_mm: [10., 2., 0.],
            axis: [0., 0., 3.],
            angle_deg: 90.,
        }
        .transform()?;
        assert!(select::distance(t.apply([12., 2., 4.]), [10., 4., 4.]) < 1e-9);
        assert!(select::distance(t.rotate([1., 0., 0.]), [0., 1., 0.]) < 1e-9);
        assert!(Motion::Translate { delta_mm: [0.; 3] }.transform().is_err());
        assert!(
            Motion::Rotate {
                origin_mm: [0.; 3],
                axis: [1., 0., 0.],
                angle_deg: -360.
            }
            .transform()
            .is_err()
        );
        Ok(())
    }
}
