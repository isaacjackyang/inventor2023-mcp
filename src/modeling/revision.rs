//! Redefine existing features, retaining the native object where possible.
use super::*;
use check::{Symbols, index, label, taper};

request!(Revision {
    feature: String,
    definition: Redefinition
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum HoleLimit {
    Through {
        direction: Direction,
    },
    Blind {
        direction: Direction,
        depth_mm: f64,
        tip_deg: Option<f64>,
    },
    ToFace {
        body: i32,
        face: i32,
        extend: Option<bool>,
    },
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Redefinition {
    /// Update a native decal while retaining the target face.
    Decal(DecalRevision),
    /// Change selected inputs of a native core/cavity operation.
    CoreCavity(MoldRevision),
    BendPart {
        shape: BendShape,
        side: Option<Direction>,
        normal: Option<bool>,
        minimum: Option<bool>,
    },
    Mark {
        groups: Vec<MarkSet>,
    },
    Coil {
        pitch_mm: Option<f64>,
        height_mm: Option<f64>,
        turns: Option<f64>,
        taper_deg: Option<f64>,
        spiral: Option<bool>,
        clockwise: Option<bool>,
        reverse: Option<bool>,
    },
    Hole {
        extent: Option<HoleLimit>,
        recess: Option<Recess>,
        remove_recess: Option<bool>,
    },
    RevolutionAxis {
        axis: String,
    },
    Shell {
        side: ShellSide,
    },
    Thicken {
        direction: Direction,
    },
    /// Omit copy_as for in-place edits. A copy needs its own sketch and path.
    Sweep {
        sketch: Option<String>,
        path: Option<String>,
        twist_deg: Option<f64>,
        taper_deg: Option<f64>,
        copy_as: Option<String>,
    },
    /// Optional replacement sections in order. Supply new sections when copying.
    Loft {
        sections: Option<Vec<String>>,
        closed: Option<bool>,
        merge_tangent_faces: Option<bool>,
        copy_as: Option<String>,
    },
}
fn included(angle: f64) -> Result<()> {
    ensure!(
        angle > 0. && angle < 180.,
        "Included angle must be in (0,180) degrees"
    );
    Ok(())
}
fn coil_args(
    pitch: Option<f64>,
    height: Option<f64>,
    turns: Option<f64>,
    angle: Option<f64>,
    spiral: bool,
) -> Result<(&'static str, Vec<f64>)> {
    for v in [pitch, height, turns].into_iter().flatten() {
        positive(v)?;
    }
    taper(angle.unwrap_or(0.))?;
    let (method, a, b, count) = match (pitch, height, turns) {
        (Some(p), None, Some(t)) if spiral && angle.is_none() => ("SetSpiralExtent", p / 10., t, t),
        (Some(p), None, Some(t)) if !spiral => ("SetPitchAndRevolutionExtent", p / 10., t, t),
        (None, Some(h), Some(t)) if !spiral => ("SetRevolutionAndHeightExtent", t, h / 10., t),
        (Some(p), Some(h), None) if !spiral => ("SetPitchAndHeightExtent", p / 10., h / 10., h / p),
        _ => bail!("Choose two coil dimensions. A spiral accepts only pitch_mm and turns"),
    };
    ensure!(count > 0. && count <= 1000., "Coil turn limit exceeded");
    let mut args = vec![a, b];
    if let Some(t) = angle {
        args.push(t.to_radians());
    }
    Ok((method, args))
}
impl Revision {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        s.needs("feature", &self.feature)?;
        use Redefinition::*;
        match &self.definition {
            Decal(p) => p.validate(s)?,
            CoreCavity(p) => p.validate(s)?,
            BendPart { shape, .. } => shape.check()?,
            Mark { groups } => MarkSet::check(groups, s)?,
            RevolutionAxis { axis } => s.needs("axis", axis)?,
            Shell { .. } | Thicken { .. } => (),
            Coil {
                pitch_mm,
                height_mm,
                turns,
                taper_deg,
                spiral,
                ..
            } => {
                coil_args(
                    *pitch_mm,
                    *height_mm,
                    *turns,
                    *taper_deg,
                    spiral.unwrap_or(false),
                )?;
            }
            Hole {
                extent,
                recess,
                remove_recess,
            } => {
                let remove = remove_recess.unwrap_or(false);
                ensure!(
                    extent.is_some() || recess.is_some() || remove,
                    "No hole edit"
                );
                ensure!(
                    !remove || recess.is_none(),
                    "Choose recess or remove_recess"
                );
                match extent {
                    Some(HoleLimit::Through { direction } | HoleLimit::Blind { direction, .. }) => {
                        ensure!(
                            *direction != Direction::Symmetric,
                            "Hole requires positive or negative direction"
                        );
                    }
                    Some(HoleLimit::ToFace { body, face, .. }) => {
                        index(*body)?;
                        index(*face)?;
                    }
                    None => (),
                }
                if let Some(HoleLimit::Blind {
                    depth_mm, tip_deg, ..
                }) = extent
                {
                    positive(*depth_mm)?;
                    if let Some(t) = tip_deg {
                        included(*t)?;
                    }
                }
                match recess {
                    Some(
                        Recess::Counterbore {
                            diameter_mm,
                            depth_mm,
                        }
                        | Recess::Spotface {
                            diameter_mm,
                            depth_mm,
                        },
                    ) => {
                        positive(*diameter_mm)?;
                        positive(*depth_mm)?;
                        if let Some(HoleLimit::Blind { depth_mm: d, .. }) = extent {
                            ensure!(depth_mm < d, "Recess must be shallower than hole");
                        }
                    }
                    Some(Recess::Countersink {
                        diameter_mm,
                        angle_deg,
                    }) => {
                        positive(*diameter_mm)?;
                        included(*angle_deg)?;
                    }
                    None => (),
                }
            }
            Sweep {
                sketch,
                path,
                twist_deg,
                taper_deg,
                copy_as,
            } => {
                ensure!(
                    sketch.is_some()
                        || path.is_some()
                        || twist_deg.is_some()
                        || taper_deg.is_some(),
                    "No sweep edit"
                );
                if let Some(n) = sketch {
                    s.needs("sketch", n)?;
                }
                if let Some(n) = path {
                    s.needs("path", n)?;
                }
                if let Some(t) = taper_deg {
                    taper(*t)?;
                }
                if let Some(v) = twist_deg {
                    ensure!(v.abs() <= 360000., "Twist exceeds 1000 turns");
                }
                if let Some(n) = copy_as {
                    ensure!(
                        path.is_some() && sketch.is_some(),
                        "Copy requires sketch and path"
                    );
                    self.reserve(s, n)?;
                }
            }
            Loft {
                sections,
                closed,
                merge_tangent_faces,
                copy_as,
            } => {
                ensure!(
                    sections.is_some() || closed.is_some() || merge_tangent_faces.is_some(),
                    "No loft edit"
                );
                if let Some(names) = sections {
                    ensure!(
                        names.len() >= if closed == &Some(true) { 3 } else { 2 },
                        "Too few sections"
                    );
                    s.group("sketch", names)?;
                }
                if let Some(n) = copy_as {
                    ensure!(sections.is_some(), "Copy requires sections");
                    self.reserve(s, n)?;
                }
            }
        }
        Ok(())
    }
    fn reserve(&self, s: &mut Symbols, name: &str) -> Result<()> {
        label(name)?;
        ensure!(
            name.to_lowercase() != self.feature.to_lowercase(),
            "Choose a different copy name"
        );
        s.add("feature", name)
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        use Redefinition::*;
        let list = x.features()?.obj(match self.definition {
            Decal(_) => "DecalFeatures",
            CoreCavity(_) => "CoreCavityFeatures",
            BendPart { .. } => "BendPartFeatures",
            Mark { .. } => "MarkFeatures",
            Coil { .. } => "CoilFeatures",
            Hole { .. } => "HoleFeatures",
            Shell { .. } => "ShellFeatures",
            Thicken { .. } => "ThickenFeatures",
            Sweep { .. } => "SweepFeatures",
            Loft { .. } => "LoftFeatures",
            RevolutionAxis { .. } => "RevolveFeatures",
        })?;
        let original = list.item(self.feature.as_str())?;
        ensure!(
            !original.flag("Suppressed")?,
            "Unsuppress the feature before redefining it"
        );
        let mut result = original.clone();
        let mut apply = |def: &Obj, copy: &Option<String>| -> Result<()> {
            if let Some(name) = copy {
                result = list.make("Add", vec![def.as_arg()])?;
                result.set("Name", name.as_str())?;
            } else {
                original.set_ref("Definition", def)?;
            }
            Ok(())
        };
        let revised = |detail: Value| -> Result<Value> {
            let mut v = advanced::feature_report(&original, &self.feature)?;
            v["type"] = json!(original.int("Type")?);
            v["source_feature"] = json!(self.feature);
            v["definition"] = detail;
            Ok(v)
        };
        match &self.definition {
            BendPart {
                shape,
                side,
                normal,
                minimum,
            } => return revised(shape.revise(&original, *side, *normal, *minimum)?),
            Decal(p) => return revised(p.revise(x, &original)?),
            CoreCavity(p) => return revised(p.revise(x, &original)?),
            Mark { groups } => return revised(MarkSet::apply(x, groups, Some(&original))?.1),
            RevolutionAxis { axis } => original.set_ref("AxisEntity", &x.axis(axis)?)?,
            Shell { side } => {
                let def = original.obj("Definition")?.make("Copy", vec![])?;
                def.set(
                    "Direction",
                    match side {
                        ShellSide::Inside => 41217,
                        ShellSide::Outside => 41218,
                        ShellSide::Both => 41219,
                    },
                )?;
                apply(&def, &None)?;
            }
            Thicken { direction } => original.set("Direction", direction.code())?,
            Coil {
                pitch_mm,
                height_mm,
                turns,
                taper_deg,
                spiral,
                clockwise,
                reverse,
            } => {
                let (method, args) = coil_args(
                    *pitch_mm,
                    *height_mm,
                    *turns,
                    *taper_deg,
                    spiral.unwrap_or(false),
                )?;
                original.call(method, args.into_iter().map(V::from).collect())?;
                if let Some(v) = clockwise {
                    original.set("ClockwiseRotation", *v)?;
                }
                if let Some(v) = reverse {
                    original.set("AxisDirectionReversed", *v)?;
                }
            }
            Hole {
                extent,
                recess,
                remove_recess,
            } => {
                if remove_recess.unwrap_or(false) {
                    original.call("SetDrilled", vec![])?;
                }
                if let Some(e) = extent {
                    match e {
                        HoleLimit::Through { direction } => {
                            original.call("SetThroughAllExtent", vec![direction.drill_code()?])?
                        }
                        HoleLimit::Blind {
                            direction,
                            depth_mm,
                            tip_deg,
                        } => {
                            let mut args = vec![
                                drill_mm(*depth_mm),
                                direction.drill_code()?,
                                tip_deg.is_none().into(),
                            ];
                            if let Some(t) = tip_deg {
                                args.push(drill_deg(*t));
                            }
                            original.call("SetDistanceExtent", args)?
                        }
                        HoleLimit::ToFace { body, face, extend } => original.call(
                            "SetToFaceExtent",
                            vec![
                                x.body(*body)?.obj("Faces")?.item(*face)?.as_arg(),
                                extend.unwrap_or(false).into(),
                            ],
                        )?,
                    };
                }
                if let Some(r) = recess {
                    let mut args = vec![];
                    let prefix = r.native_args(&mut args);
                    let bore = original.obj("HoleDiameter")?.number("Value")? * 10.;
                    r.dimensions(Some(bore), None)?;
                    original.call(&format!("Set{prefix}"), args)?;
                }
            }
            Sweep {
                sketch,
                path,
                twist_deg,
                taper_deg,
                copy_as,
            } => {
                let def = original.obj("Definition")?.make("Copy", vec![])?;
                if let Some(n) = sketch {
                    def.set_ref("Profile", &x.profile(n, def.int("Operation")? == 20484)?)?;
                }
                if let Some(n) = path {
                    def.set_ref("Path", &x.spatial_path(n, &None)?)?;
                }
                if twist_deg.is_some() || taper_deg.is_some() {
                    ensure!(
                        def.int("SweepType")? == 104449,
                        "Twist and taper require a path-only sweep"
                    );
                }
                if let Some(v) = twist_deg {
                    def.set("TwistAngle", v.to_radians())?;
                }
                if let Some(v) = taper_deg {
                    def.set("TaperAngle", v.to_radians())?;
                }
                apply(&def, copy_as)?;
            }
            Loft {
                sections,
                closed,
                merge_tangent_faces,
                copy_as,
            } => {
                let def = original.obj("Definition")?.make("Copy", vec![])?;
                if let Some(names) = sections {
                    let profiles = x.collection()?;
                    let surface = def.int("Operation")? == 20484;
                    for n in names {
                        profiles.call("Add", vec![x.profile(n, surface)?.as_arg()])?;
                    }
                    def.set_ref("Sections", &profiles)?;
                }
                if let Some(v) = closed {
                    def.set("Closed", *v)?;
                }
                if let Some(v) = merge_tangent_faces {
                    def.set("MergeTangentFaces", *v)?;
                }
                apply(&def, copy_as)?;
            }
        }
        Ok(
            json!({"source_feature":self.feature,"feature":result.text("Name")?,"type":result.int("Type")?}),
        )
    }
}
#[test]
fn revision_units() -> Result<()> {
    let (m, v) = coil_args(Some(5.), None, Some(8.), Some(30.), false)?;
    assert_eq!(m, "SetPitchAndRevolutionExtent");
    assert_eq!(v, [0.5, 8., 30f64.to_radians()]);
    assert_eq!(
        coil_args(None, Some(30.), Some(4.), None, false)?.1,
        [4., 3.]
    );
    assert_eq!(
        coil_args(Some(4.), Some(20.), None, None, false)?.1,
        [0.4, 2.]
    );
    assert!(coil_args(Some(1.), Some(2000.), None, None, false).is_err());
    assert!(coil_args(Some(1.), None, Some(5.), Some(0.), true).is_err());
    Ok(())
}
