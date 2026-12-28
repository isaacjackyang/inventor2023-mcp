use super::*;

#[derive(Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Definition {
    Fillet {
        automatic_chain: bool,
        preserve: bool,
        smooth: bool,
        roll_sharp: bool,
        rolling_ball: bool,
        continuity: i32,
        inverted: bool,
    },
    Chamfer {
        automatic_chain: bool,
        preserve: bool,
        corner_setback: bool,
    },
    Hole {
        native_direction: i32,
        extend_start: bool,
        depth_mm: Option<f64>,
        tip_deg: Option<f64>,
        recess: Option<Recess>,
    },
}
pub(super) struct Source {
    pub(super) feature: Obj,
    pub(super) param: Obj,
    pub(super) size_mm: f64,
    definition: Definition,
}

fn nominal(param: &Obj) -> Result<f64> {
    let v = param.number("Value")?;
    ensure!(
        v.is_finite() && (v - param.number("ModelValue")?).abs() < 1e-8,
        "Use nominal parameter values"
    );
    Ok(v)
}

fn length_literal(expression: &str) -> bool {
    let s = expression.trim().to_lowercase();
    ["mm", "cm", "in", "ft", "m", "公釐", "英吋"]
        .iter()
        .find_map(|u| s.strip_suffix(u))
        .unwrap_or(&s)
        .trim()
        .replace(',', ".")
        .parse::<f64>()
        .is_ok_and(|v| v.is_finite() && v > 0.)
}

fn drill_direction(native: i32) -> Result<Direction> {
    // Public directions follow the work plane normal; native drilling goes into it.
    match native {
        20993 => Ok(Direction::Negative),
        20994 => Ok(Direction::Positive),
        _ => bail!("Use a one-sided hole"),
    }
}

fn hole(f: &Obj) -> Result<(Obj, Definition)> {
    ensure!(
        !f.flag("IsClearanceHole")? && !f.flag("Tapped")?,
        "Tapped and clearance holes require their own table specifications"
    );
    let mm = |name| -> Result<f64> { Ok(nominal(&f.obj(name)?)? * 10.) };
    let deg = |name| -> Result<f64> { Ok(nominal(&f.obj(name)?)?.to_degrees()) };
    let recess = match f.int("HoleType")? {
        21505 => None,
        21506 => Some(Recess::Countersink {
            diameter_mm: mm("CSinkDiameter")?,
            angle_deg: deg("CSinkAngle")?,
        }),
        21507 => Some(Recess::Counterbore {
            diameter_mm: mm("CBoreDiameter")?,
            depth_mm: mm("CBoreDepth")?,
        }),
        21508 => Some(Recess::Spotface {
            diameter_mm: mm("SpotFaceDiameter")?,
            depth_mm: mm("SpotFaceDepth")?,
        }),
        _ => bail!("Unsupported hole type"),
    };
    let extent = f.obj("Extent")?;
    let (depth_mm, tip_deg) = match f.int("ExtentType")? {
        20743 => (None, None),
        20737 => {
            let d = nominal(&extent.obj("Distance")?)? * 10.;
            positive(d)?;
            let tip = if f.flag("FlatBottom")? {
                None
            } else {
                Some(deg("BottomTipAngle")?)
            };
            (Some(d), tip)
        }
        _ => bail!("Use a blind or through-all hole"),
    };
    let native_direction = extent.int("Direction")?;
    drill_direction(native_direction)?;
    Ok((
        f.obj("HoleDiameter")?,
        Definition::Hole {
            native_direction,
            extend_start: f.flag("ExtendStart")?,
            depth_mm,
            tip_deg,
            recess,
        },
    ))
}

impl Source {
    // Existing fillets expose the candidate setback vertices only before the
    // feature. Roll back the disposable trial, never the user's feature tree.
    pub(super) fn check_setbacks_in_trial(x: &Ctx<'_>, name: &str) -> Result<()> {
        let f = x.features()?.item(name)?;
        if f.int("Type")? != 83911680 {
            return Ok(());
        }
        let id = key(&f)?;
        f.call("SetEndOfPart", vec![true.into()])?;
        let check = (|| -> Result<()> {
            let d = f.obj("FilletDefinition")?;
            let count = d.int("SetbackVertexCount")?;
            ensure!((0..=4096).contains(&count), "Unexpected setback count");
            for i in 1..=count {
                ensure!(
                    !d.indexed("SetbackVertexItem", i)?.flag("UseSetbacks")?,
                    "Cannot transfer custom fillet setbacks"
                );
            }
            Ok(())
        })();
        x.c.call("SetEndOfPartToTopOrBottom", vec![false.into()])?;
        isolation::files::update(x.d)?;
        ensure!(
            key(&x.features()?.item(name)?)? == id,
            "Fillet changed during setback inspection"
        );
        check
    }

    pub(super) fn read(x: &Ctx<'_>, name: &str) -> Result<Self> {
        let f = x
            .features()?
            .item(name)
            .with_context(|| format!("Cannot find feature {name}"))?;
        ensure!(
            f.text("Name")? == name
                && f.int("HealthStatus")? == 11778
                && !f.flag("Suppressed")?
                && !f.flag("IsOwnedByFeature")?,
            "Select a healthy, independent feature by exact name"
        );
        let (param, definition) = match f.int("Type")? {
            83909120 => {
                ensure!(
                    f.int("DefinitionType")? == 26881,
                    "Use an equal-distance chamfer"
                );
                let d = f.obj("Definition")?;
                (
                    d.obj("Distance")?,
                    Definition::Chamfer {
                        automatic_chain: f.flag("AutomaticEdgeChain")?,
                        preserve: f.flag("PreserveAllFeatures")?,
                        corner_setback: d.flag("CornerSetback")?,
                    },
                )
            }
            83911680 => {
                ensure!(
                    !record::contains(&f, "Inventor2023McpRuleV1")?,
                    "Use the rule fillet tools for a managed rule"
                );
                let d = f.obj("FilletDefinition")?;
                ensure!(
                    d.int("FilletType")? == 61697 && d.int("EdgeSetCount")? == 1,
                    "Use one constant-radius fillet edge set"
                );
                let set = d.indexed("EdgeSetItem", 1)?;
                let r = set.obj("Radius").context("Use a constant-radius fillet")?;
                ensure!(
                    !set.flag("AllFillets")? && !set.flag("AllRounds")?,
                    "Use an explicit edge selection"
                );
                (
                    r,
                    Definition::Fillet {
                        automatic_chain: f.flag("AutomaticEdgeChain")?,
                        preserve: f.flag("PreserveAllFeatures")?,
                        smooth: f.flag("SmoothRadiusTransition")?,
                        roll_sharp: f.flag("RollAlongSharpEdges")?,
                        rolling_ball: f.flag("RollingBallWherePossible")?,
                        continuity: set.int("ContinuityType")?,
                        inverted: set.flag("InvertedFillet")?,
                    },
                )
            }
            83912192 => hole(&f)?,
            _ => bail!("Choose a fillet, chamfer or hole"),
        };
        let size_mm = nominal(&param)? * 10.;
        positive(size_mm)?;
        Ok(Self {
            feature: f,
            param,
            size_mm,
            definition,
        })
    }

    pub(super) fn report(&self) -> Result<Value> {
        Ok(
            json!({"definition":self.definition,"feature_key":key(&self.feature)?,
            "parameter_key":key(&self.param)?,"parameter":self.param.text("Name")?,
            "size_mm":self.size_mm,"expression":self.param.text("Expression")?}),
        )
    }
    pub(super) fn independent(&self) -> Result<()> {
        ensure!(
            length_literal(&self.param.text("Expression")?)
                && self.param.obj("DrivenBy")?.int("Count")? == 0
                && self.param.obj("Dependents")?.int("Count")? == 0,
            "Only edit a literal length without upstream or downstream parameter links"
        );
        Ok(())
    }

    pub(super) fn requested(&self, change: &CopyChange) -> Result<f64> {
        let size = change.size().unwrap_or(self.size_mm);
        match (&self.definition, change) {
            (_, CopyChange::Resize { .. }) => {
                self.independent()?;
                ensure!((size - self.size_mm).abs() > 1e-6, "Size is unchanged");
            }
            (Definition::Hole { .. }, CopyChange::CopyHole { .. })
            | (
                Definition::Fillet { .. } | Definition::Chamfer { .. },
                CopyChange::CopyEdges { .. },
            ) => (),
            _ => bail!("Target inputs do not match this feature type"),
        }
        if let Definition::Hole {
            depth_mm,
            recess: Some(r),
            ..
        } = &self.definition
        {
            r.dimensions(Some(size), *depth_mm)?;
        }
        Ok(size)
    }

    pub(super) fn apply(self, x: &Ctx<'_>, change: &CopyChange, size: f64) -> Result<()> {
        match (self.definition, change) {
            (_, CopyChange::Resize { .. }) => {
                self.param
                    .set("Expression", format!("{size} mm").as_str())?;
            }
            (
                Definition::Chamfer {
                    automatic_chain,
                    preserve,
                    corner_setback,
                },
                CopyChange::CopyEdges { name, edges, .. },
            ) => {
                let target = x.edges(1, edges)?;
                let f = x.features()?.obj("ChamferFeatures")?.make(
                    "AddUsingDistance",
                    vec![
                        target.as_arg(),
                        drill_mm(size),
                        automatic_chain.into(),
                        corner_setback.into(),
                        preserve.into(),
                    ],
                )?;
                f.set("Name", name.as_str())?;
            }
            (
                Definition::Fillet {
                    automatic_chain,
                    preserve,
                    smooth,
                    roll_sharp,
                    rolling_ball,
                    continuity,
                    inverted,
                },
                CopyChange::CopyEdges { name, edges, .. },
            ) => {
                let all = x.features()?.obj("FilletFeatures")?;
                let d = all.make("CreateFilletDefinition", vec![])?;
                let target = x.edges(1, edges)?;
                let set = d.make(
                    "AddConstantRadiusEdgeSet",
                    vec![target.as_arg(), drill_mm(size)],
                )?;
                set.set("ContinuityType", continuity)?;
                if inverted {
                    set.set("InvertedFillet", true)?;
                }
                let f = all.make(
                    "Add",
                    vec![
                        d.as_arg(),
                        automatic_chain.into(),
                        rounds::native_smooth_argument(smooth).into(),
                        roll_sharp.into(),
                        rolling_ball.into(),
                        preserve.into(),
                    ],
                )?;
                f.set("Name", name.as_str())?;
            }
            (
                Definition::Hole {
                    native_direction,
                    depth_mm,
                    tip_deg,
                    recess,
                    extend_start,
                },
                CopyChange::CopyHole {
                    name,
                    plane,
                    centers_mm,
                    ..
                },
            ) => {
                x.run(&Step::Hole(Hole {
                    name: name.clone(),
                    plane: Some(plane.clone()),
                    face: None,
                    centers_mm: Some(centers_mm.clone()),
                    placement: None,
                    clearance: None,
                    to_face: None,
                    extend: None,
                    tip_deg,
                    diameter_mm: Some(size),
                    tap: None,
                    depth_mm,
                    direction: drill_direction(native_direction)?,
                    recess,
                }))?;
                let f = x.features()?.item(name.as_str())?;
                if f.flag("ExtendStart")? != extend_start {
                    f.set("ExtendStart", extend_start)?;
                }
            }
            _ => bail!("Mismatched target type"),
        }
        Ok(())
    }
    pub(super) fn verify_placement(&self, change: &CopyChange, source: &Source) -> Result<()> {
        ensure!(
            self.feature.obj("Faces")?.int("Count")? > 0,
            "Copy has no resulting faces"
        );
        if let CopyChange::CopyHole { centers_mm, .. } = change {
            let sketch = self.feature.obj("Sketch")?;
            if source.feature.obj("PlacementDefinition")?.int("Type")? == 83966720 {
                ensure!(
                    key(&sketch)? != key(&source.feature.obj("Sketch")?)?,
                    "Copied hole reused the original sketch"
                );
            }
            let mut points = group(&self.feature, "HoleCenterPoints")?
                .iter()
                .map(xy)
                .collect::<Result<Vec<_>>>()?;
            for [x, y] in centers_mm {
                let i = points
                    .iter()
                    .position(|[a, b]| (x - a).hypot(y - b) < 1e-6)
                    .context("Copied hole center changed")?;
                points.swap_remove(i);
            }
            ensure!(points.is_empty(), "Extra hole centers on copy");
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn refuse_formula_or_parameter_replacement() {
        for s in [
            "d5",
            "2*1 mm",
            "User + 2 mm",
            "NaN",
            "0 mm",
            "-1 mm",
            "3 deg",
        ] {
            assert!(!length_literal(s));
        }
        for s in ["2", "3.5 mm", "0,25 cm", "1 in", "2 公釐"] {
            assert!(length_literal(s));
        }
    }
    #[test]
    fn preserve_native_drilling_side() -> Result<()> {
        for value in [20993, 20994] {
            assert_eq!(
                i32::try_from(&drill_direction(value)?.drill_code()?)?,
                value
            );
        }
        assert!(drill_direction(20995).is_err());
        Ok(())
    }
}
