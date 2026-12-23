//! Explicit replacement of a patterned parent at the original feature
//! marker. The 2023 IAM setters for ParentFeatures/Definition can return
//! E_NOTIMPL. Rebuild only with the caller's specific old feature key.
use super::*;

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Rebind {
    /// Earlier hole of the same kind. With inner_kind, name an earlier parent pattern of that kind.
    pub seed: String,
    /// identities.feature from the inspection. The old pattern and its
    /// layout parameters will be replaced. Both seed features survive.
    pub replace_feature_key: String,
}

enum Reference {
    Sketch {
        sketch: Obj,
        base: Obj,
    },
    Grid {
        first: Obj,
        positive: bool,
        second: Option<(Obj, bool)>,
    },
    Ring {
        axis: Obj,
        positive: bool,
    },
}
pub(super) struct Replacement {
    pub(super) target: Target,
    pub(super) report: Value,
    pub(super) next: Seed,
    builder: Builder,
    seed: Obj,
    previous: Obj,
}
fn seed_info(f: &Obj, seed: &Seed) -> Result<Value> {
    let params = f.obj("Parameters")?;
    let mut drivers = vec![];
    for i in 1..=params.int("Count")? {
        let p = params.item(i)?;
        drivers.push((
            key(&p)?,
            p.text("Name")?,
            p.text("Expression")?,
            p.number("Value")?,
        ));
    }
    let mut info = json!({"seed":key(f)?,"name":f.text("Name")?,"seed_sketch":key(&f.obj("Sketch")?)?,
        "position_mm":seed.center,"HoleDiameter":key(&seed.bore.param)?,
        "diameter_mm":seed.bore.current,"seed_profile":seed.profile(false)?,
        "extent":f.int("ExtentType")?,"parameters":drivers,
        "participants":participants(f)?.keys().collect::<Vec<_>>()});
    seed.identities(&mut info)?;
    Ok(info)
}
// Re-evaluating a patterned hole can shift its reported center by a few
// floating-point bits. Compare only that field geometrically. Never
// normalize keys, expressions, constraints or the plan fingerprint.
fn same_seed(expected: &Value, mut actual: Value) -> Result<bool> {
    let before: P3 = serde_json::from_value(expected["position_mm"].clone())?;
    let after: P3 = serde_json::from_value(actual["position_mm"].take())?;
    actual["position_mm"] = expected["position_mm"].clone();
    Ok(select::distance(before, after) < 1e-7 && &actual == expected)
}
#[test]
fn rebind_seed_checks_identity_and_center() -> Result<()> {
    let old = json!({"position_mm":[169.99999999999986,70.,0.],"seed":"one","parameters":["5 mm"]});
    let mut now = json!({"position_mm":[170.,70.,0.],"seed":"one","parameters":["5 mm"]});
    assert!(same_seed(&old, now.clone())?);
    now["seed"] = json!("two");
    assert!(!same_seed(&old, now.clone())?);
    now["seed"] = json!("one");
    now["parameters"][0] = json!("5.0 mm");
    assert!(!same_seed(&old, now.clone())?);
    now["parameters"][0] = json!("5 mm");
    now["position_mm"][1] = json!(70.00001);
    assert!(!same_seed(&old, now)?);
    Ok(())
}
#[test]
fn countersink_rebind_must_preserve_the_included_angle_and_its_parameter() -> Result<()> {
    let saved = json!({
        "position_mm":[120.,60.,0.], "HoleDiameter":"pilot",
        "CSinkDiameter":"outer", "CSinkAngle":"angle",
        "seed_profile":{"kind":"countersink","diameter_mm":4.,"outer_diameter_mm":8.,
            "counterbore_depth_mm":null,"countersink_angle_deg":100.},
        "parameters":[["angle","d21","100 deg",100_f64.to_radians()]]
    });
    assert!(same_seed(&saved, saved.clone())?);
    for (path, value) in [
        ("/CSinkAngle", json!("replaced")),
        ("/CSinkDiameter", json!("replaced")),
        ("/seed_profile/countersink_angle_deg", json!(90.)),
        ("/parameters/0/2", json!("OtherAngle")),
    ] {
        let mut actual = saved.clone();
        *actual.pointer_mut(path).context("Missing test field")? = value;
        assert!(!same_seed(&saved, actual)?);
    }
    Ok(())
}
impl Replacement {
    pub(super) fn prepare(
        x: &Ctx<'_>,
        t: &Target,
        req: &Rebind,
        f: &Obj,
        original: &Obj,
        parent: &Seed,
        pos: &Placement,
    ) -> Result<Self> {
        check::label(&req.seed)?;
        ensure!(
            key(f)? == req.replace_feature_key,
            "replace_feature_key does not match the current pattern"
        );
        let seed =
            x.c.obj("Features")?
                .obj("HoleFeatures")?
                .item(req.seed.as_str())?;
        ensure!(!seed.same(original)?, "Choose a different existing seed");
        let next = Seed::read(x, &seed, f, None)?;
        ensure!(
            parent.same_kind(&next),
            "Use a replacement seed of the same hole type"
        );
        let history = feature_history(x.c, f)?;
        let order = history["order"]
            .as_array()
            .context("Expected feature order")?;
        let source = order
            .iter()
            .position(|item| item[0] == req.seed)
            .context("Replacement seed not in assembly history")?;
        ensure!(
            source + 1 < history["index"].as_u64().context("Missing history slot")? as usize,
            "Replacement seed must precede the pattern"
        );
        let participants = participants(f)?.into_keys().collect::<BTreeSet<_>>();
        let parts = super::participants(&seed)?
            .into_keys()
            .collect::<BTreeSet<_>>();
        ensure!(!parts.is_empty(), "New seed has no participants");
        ensure!(
            !next.recessed() || parts == participants,
            "Replacement recessed hole must cut the pattern participants"
        );
        verify_participation(&seed, &parts, &req.seed)?;
        let builder = Builder::prepare(t, f, pos, participants)?;
        let old = seed_info(original, parent)?;
        let new_info = seed_info(&seed, &next)?;
        Ok(Self {
            target: Target {
                pattern: t.pattern.clone(),
                kind: t.kind,
                seed: req.seed.clone(),
                inner_kind: None,
            },
            report: json!({"history":history,"original":old,"replacement":new_info,"old_feature":req.replace_feature_key,
                "replaced_parameters":builder.lost,"keeps_feature":false,"keeps_seeds":true,
                "warning":"The old pattern and its layout parameters will be deleted and recreated. References to them become stale. Both original and replacement holes remain in the model."}),
            next,
            builder,
            seed,
            previous: original.clone(),
        })
    }
    pub(super) fn rebuild(&self, x: &Ctx<'_>, r: &Review) -> Result<Obj> {
        self.builder
            .rebuild(x, &r.feature, &r.placement.drivers, &[&self.seed])
    }
    pub(super) fn verify(&self, x: &Ctx<'_>, r: &Review, after: &Review) -> Result<()> {
        ensure!(
            self.report["history"] == feature_history(x.c, &after.feature)?,
            "Pattern replacement affected other features, work geometry or sketch history"
        );
        let old_seed = Seed::read(x, &self.previous, &after.feature, None)?;
        let new_seed = Seed::read(x, &self.seed, &after.feature, None)?;
        ensure!(
            same_seed(
                &self.report["original"],
                seed_info(&self.previous, &old_seed)?
            )? && same_seed(
                &self.report["replacement"],
                seed_info(&self.seed, &new_seed)?
            )?,
            "A seed changed during pattern replacement"
        );
        let old = &r.report["identities"];
        let ids = &after.report["identities"];
        ensure!(
            old["feature"] != ids["feature"],
            "Expected a new feature identity"
        );
        ensure!(
            old["layout"] == ids["layout"]
                && old["pattern_participants"] == ids["pattern_participants"],
            "Changed pattern references"
        );
        for field in [
            "seed",
            "seed_sketch",
            "center",
            "HoleDiameter",
            "extent_direction",
        ]
        .into_iter()
        .chain(seed::FIXED_FIELDS)
        {
            ensure!(
                ids[field] == self.report["replacement"][field],
                "Unexpected new parent {field}"
            );
        }
        for d in r
            .placement
            .drivers
            .iter()
            .filter(|d| d.name != "HoleDiameter")
        {
            ensure!(
                ids[d.name] != old[d.name],
                "Reused pattern driver {}",
                d.name
            );
        }
        Ok(())
    }
}

// Capture all references needed to recreate a pattern at its old history
// marker. The same path is used for a hole, a pattern, or both together.
pub(super) struct Builder {
    reference: Reference,
    name: String,
    participants: BTreeSet<OccPath>,
    pub(super) lost: Vec<Value>,
}
impl Builder {
    pub(super) fn prepare(
        t: &Target,
        f: &Obj,
        pos: &Placement,
        participants: BTreeSet<OccPath>,
    ) -> Result<Self> {
        ensure!(
            !f.flag("IsOwnedByFeature")? && f.obj("AttributeSets")?.int("Count")? == 0,
            "Cannot replace owned or attributed patterns"
        );
        let reference = match t.kind {
            Family::Sketch => {
                let def = f.obj("Definition")?;
                let sketch = def.obj("Sketch")?;
                locators::dedicated(&sketch, f)?;
                Reference::Sketch {
                    sketch,
                    base: def.obj("BasePoint")?,
                }
            }
            Family::Circular => Reference::Ring {
                axis: f.obj("AxisEntity")?,
                positive: f.flag("NaturalAxisDirection")?,
            },
            Family::Rectangular => Reference::Grid {
                first: f.obj("XDirectionEntity")?,
                positive: f.flag("NaturalXDirection")?,
                second: match f.optional("YDirectionEntity")? {
                    Some(obj) => Some((obj, f.flag("NaturalYDirection")?)),
                    None => None,
                },
            },
        };
        let mut lost = vec![];
        for d in &pos.drivers {
            // Changing seeds must not silently sever driven pitch or count formulas.
            Driver::read(f, d.name, d.units, Some(d.current))?;
            ensure!(
                d.param.obj("Dependents")?.int("Count")? == 0
                    && d.param.obj("AttributeSets")?.int("Count")? == 0,
                "Cannot replace referenced or attributed parameter {}",
                d.name
            );
            lost.push(json!({"role":d.name,"key":key(&d.param)?,"name":d.param.text("Name")?,"expression":d.expression}));
        }
        Ok(Self {
            name: t.pattern.clone(),
            reference,
            participants,
            lost,
        })
    }
    pub(super) fn rebuild(
        &self,
        x: &Ctx<'_>,
        prior: &Obj,
        drivers: &[Driver],
        seeds: &[&Obj],
    ) -> Result<Obj> {
        let all = x.c.obj("Features")?;
        let parents = x.collection()?;
        for seed in seeds {
            parents.call("Add", vec![seed.as_arg()])?;
        }
        prior.call("SetEndOfPart", vec![false.into()])?;
        prior.call("Delete", vec![true.into(), true.into(), true.into()])?;
        let feature = match &self.reference {
            Reference::Sketch { sketch, base } => {
                let col = all.obj("SketchDrivenPatternFeatures")?;
                let def = col.make(
                    "CreateDefinition",
                    vec![parents.as_arg(), sketch.as_arg(), base.as_arg()],
                )?;
                def.set("ComputeType", ADJUST)?;
                let scope = x.collection()?;
                for path in &self.participants {
                    scope.call("Add", vec![path.resolve(x.c)?.as_arg()])?;
                }
                def.set_ref("AffectedOccurrences", &scope)?;
                col.make("Add", vec![def.as_arg()])?
            }
            Reference::Grid {
                first,
                positive,
                second,
            } => {
                let col = all.obj("RectangularPatternFeatures")?;
                let def = col.make(
                    "CreateDefinition",
                    vec![
                        parents.as_arg(),
                        first.as_arg(),
                        (*positive).into(),
                        (drivers[0].current as i32).into(),
                        drivers[1].expression.as_str().into(),
                    ],
                )?;
                if let Some((axis, sense)) = second {
                    def.set_ref("YDirectionEntity", axis)?;
                    def.set("NaturalYDirection", *sense)?;
                    def.set("YCount", drivers[2].current as i32)?;
                    def.set("YSpacing", drivers[3].expression.as_str())?;
                }
                def.set("ComputeType", ADJUST)?;
                col.make("AddByDefinition", vec![def.as_arg()])?
            }
            Reference::Ring { axis, positive } => all.obj("CircularPatternFeatures")?.make(
                "Add",
                vec![
                    parents.as_arg(),
                    axis.as_arg(),
                    (*positive).into(),
                    (drivers[0].current as i32).into(),
                    drivers[1].expression.as_str().into(),
                    false.into(),
                    ADJUST.into(),
                ],
            )?,
        };
        feature.set("Name", self.name.as_str())?;
        for d in drivers.iter().filter(|d| d.name != "HoleDiameter") {
            let param = feature.obj(d.name)?;
            if param.text("Expression")? != d.expression {
                param.set("Expression", d.expression.as_str())?;
            }
        }
        configure(x, &feature, &self.participants, &self.name)?;
        x.c.call("SetEndOfFeaturesToTopOrBottom", vec![false.into()])?;
        regenerate(x)?;
        Ok(feature)
    }
}
