//! Independent angular parameters on opposite sides of a single shared sketch.
//! Join the tool sectors before applying a Boolean, particularly for intersection.
use super::*;
impl Revolve {
    fn suffix(&self, s: &str) -> String {
        format!("{}_{s}", self.name)
    }
    fn boolean(&self) -> bool {
        matches!(
            self.operation,
            Operation::Join | Operation::Intersect | Operation::Cut
        )
    }
    fn result_name(&self, i: usize, n: usize) -> String {
        if i + 1 == n {
            self.name.clone()
        } else {
            self.suffix(&format!("Target{}", i + 1))
        }
    }
    pub(super) fn sector_check(&self, s: &mut check::Symbols) -> Result<()> {
        let Some(b) = self.opposite_deg else {
            return Ok(());
        };
        let a = self.angle_deg.context("opposite_deg requires angle_deg")?;
        ensure!(
            self.direction != Direction::Symmetric,
            "Choose positive or negative for a two-sided revolution"
        );
        ensure!(
            a > 1e-6 && b > 1e-6 && a + b <= 360.,
            "Both angles must be positive and total at most 360 degrees"
        );
        s.add("feature", &self.suffix("Primary"))?;
        if self.operation != Operation::Surface {
            s.add("feature", &self.suffix("Opposite"))?;
        }
        if self.boolean() {
            s.add("feature", &self.suffix("Sector"))?;
            if let Some(bodies) = &self.affected_bodies {
                ensure!(bodies.len() <= 32, "Use up to 32 target bodies");
                for i in 0..bodies.len().saturating_sub(1) {
                    s.add("feature", &self.result_name(i, bodies.len()))?;
                }
            }
        }
        Ok(())
    }
    pub(super) fn sector(&self, x: &Ctx<'_>, b: f64) -> Result<Value> {
        let a = self.angle_deg.context("Missing primary angle")?;
        let opposite = match self.direction {
            Direction::Positive => Direction::Negative,
            Direction::Negative => Direction::Positive,
            Direction::Symmetric => bail!("Choose primary direction"),
        };
        let solids = x.c.obj("SurfaceBodies")?;
        let initial = solids.int("Count")?;
        let mut targets = vec![];
        if self.boolean() {
            let ids = match &self.affected_bodies {
                Some(ids) => ids.as_slice(),
                None if initial == 1 => &[1],
                None if initial == 0 && self.operation == Operation::Join => &[],
                None => bail!(
                    "Provide affected_bodies for a Boolean two-sided revolution with multiple solids"
                ),
            };
            for &i in ids {
                let body = x.body(i)?;
                ensure!(body.flag("IsSolid")?, "Expected a solid target");
                targets.push(body.text("Name")?);
            }
        }
        let features = x.features()?;
        let rev = features.obj("RevolveFeatures")?;
        let axis = x.axis(&self.axis)?;
        let surface = self.operation == Operation::Surface;
        let mode = if surface {
            Operation::Surface
        } else {
            Operation::NewBody
        };
        let create = |angle: f64, dir: Direction, name: &str| -> Result<(Obj, Value)> {
            let profile = x.contour_profile(&self.sketch, mode, &self.contours)?;
            let feature = rev.make(
                "AddByAngle",
                vec![
                    profile.as_arg(),
                    axis.as_arg(),
                    angle.to_radians().into(),
                    dir.code(),
                    mode.code(),
                ],
            )?;
            let mut result = finish_feature(feature.clone(), name)?;
            result["angle_deg"] = json!(angle);
            let list = feature.obj("Parameters")?;
            if list.int("Count")? == 1 {
                result["angle_parameter"] = json!(list.item(1)?.text("Name")?);
            }
            Ok((feature, result))
        };
        let (first, primary) =
            create(a, self.direction, &self.suffix("Primary")).context("Primary revolution")?;
        let sketch = x.sketch(&self.sketch)?;
        if !sketch.flag("Shared")? {
            sketch.set("Shared", true)?;
        }
        let other = if surface {
            self.name.clone()
        } else {
            self.suffix("Opposite")
        };
        let (second, secondary) = create(b, opposite, &other).context("Opposite revolution")?;
        let mut report = json!({"feature":self.name,"total_deg":a+b,"primary":primary,"opposite":secondary,"construction":"paired_revolutions"});
        if surface {
            report["stitched"] = json!(false);
            return Ok(report);
        }
        ensure!(
            solids.int("Count")? == initial + 2,
            "Expected one new solid on each side"
        );
        let p = body(&first)?;
        let q = body(&second)?;
        let vp = p.volume_cm3()? * 1000.;
        let vq = q.volume_cm3()? * 1000.;
        ensure!(
            close(vp / a, vq / b),
            "Inconsistent primary and opposite volumes per degree"
        );
        let combine = features.obj("CombineFeatures")?;
        let merge = |base: &Obj,
                     tool: &Obj,
                     op: Operation,
                     keep: bool,
                     name: &str|
         -> Result<(Obj, Value)> {
            let group = x.collection()?;
            group.call("Add", vec![tool.as_arg()])?;
            let f = combine.make(
                "Add",
                vec![base.as_arg(), group.as_arg(), op.code(), keep.into()],
            )?;
            Ok((f.clone(), finish_feature(f, name)?))
        };
        let name = if targets.is_empty() {
            self.name.clone()
        } else {
            self.suffix("Sector")
        };
        let (united, info) =
            merge(&p, &q, Operation::Join, false, &name).context("Join opposite sectors")?;
        let tool = body(&united)?;
        let total = tool.volume_cm3()? * 1000.;
        ensure!(
            close(total, vp + vq),
            "Joined sector volume differs from the sum of both sectors"
        );
        report["sector"] = info;
        report["sector_volume_mm3"] = json!(total);
        let mut results = vec![];
        let tool_name = tool.text("Name")?;
        for (i, base) in targets.iter().enumerate() {
            let target = by_name(&solids, base)?;
            let current = by_name(&solids, &tool_name)?;
            ensure!(!current.same(&target)?, "Target resolved to sector tool");
            let (_, result) = merge(
                &target,
                &current,
                self.operation,
                i + 1 < targets.len(),
                &self.result_name(i, targets.len()),
            )
            .with_context(|| format!("Apply complete sector to {base}"))?;
            results.push(result);
        }
        report["boolean_results"] = json!(results);
        Ok(report)
    }
}
fn by_name(coll: &Obj, name: &str) -> Result<Obj> {
    let mut found = None;
    for i in 1..=coll.int("Count")? {
        let item = coll.item(i)?;
        if item.text("Name")? == name {
            ensure!(found.is_none(), "Ambiguous body {name}");
            found = Some(item);
        }
    }
    found.with_context(|| format!("Body {name} changed during sector operation"))
}
fn body(f: &Obj) -> Result<Obj> {
    let bodies = f.obj("SurfaceBodies")?;
    ensure!(bodies.int("Count")? == 1, "Requires a single sector solid");
    let item = bodies.item(1)?;
    ensure!(item.flag("IsSolid")?, "Expected a solid sector");
    Ok(item)
}
fn close(u: f64, v: f64) -> bool {
    u.is_finite() && v.is_finite() && u > 0. && v > 0. && (u - v).abs() <= u.max(v) * 1e-4
}
#[test]
fn asymmetric_volume() {
    let rate = std::f64::consts::PI * (20f64.powi(2) - 10f64.powi(2)) * 8. / 360.;
    assert!(close(rate * 80. + rate * 30., rate * 110.));
    assert!(!close(rate * 50., rate * 110.));
    assert!(!close(0., 0.));
}
