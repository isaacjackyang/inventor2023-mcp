//! Drive two independent assembly sketch dimensions without releasing constraints.
use super::*;
use crate::com::Dispatch;

pub(super) struct Pair {
    pub origin: P2,
    pub anchor: Obj,
    pub parameters: [Obj; 2],
}
pub(super) fn literal(s: &str) -> bool {
    parse_literal(s).is_some()
}

// Keep an explicit suffix separate from the parameter's default display units.
pub(super) fn parse_literal(s: &str) -> Option<(f64, Option<f64>)> {
    let text = s.trim().to_ascii_lowercase();
    let (number, factor) = [
        ("mm", 1.),
        ("cm", 10.),
        ("in", 25.4),
        ("ft", 304.8),
        ("m", 1000.),
        ("公釐", 1.),
        ("英吋", 25.4),
    ]
    .into_iter()
    .find_map(|(unit, scale)| text.strip_suffix(unit).map(|v| (v, Some(scale))))
    .unwrap_or((text.as_str(), None));
    let value = number.trim().replace(',', ".").parse::<f64>().ok()?;
    (value.is_finite() && value > 0.).then_some((value, factor))
}
fn point(p: &Obj) -> Result<P2> {
    let g = p.obj("Geometry")?;
    Ok([10. * g.number("X")?, 10. * g.number("Y")?])
}

impl Pair {
    pub fn inspect(p: &Obj) -> Result<Self> {
        Self::read(p, 1, false)
    }
    // A single center can participate in a larger, verified parameter graph.
    // The caller must check all native inputs and dependents before editing.
    pub(super) fn read_linked(p: &Obj, group: i32) -> Result<Self> {
        Self::read(p, group, true)
    }
    fn read(p: &Obj, group: i32, linked: bool) -> Result<Self> {
        let all = p.obj("Constraints")?;
        ensure!(
            !p.flag("Reference")?
                && p.obj("AttachedEntities")?.int("Count")? == 0
                && all.int("Count")? == 2,
            "Expected an isolated XY dimensioned center"
        );
        let mut anchor: Option<Obj> = None;
        let mut params = [None, None];
        for i in 1..=2 {
            let c = all.item(i)?;
            ensure!(c.int("Type")? == 83905792, "Expected two-point dimensions");
            let c = c.interface(Dispatch::TwoPointDistanceDimConstraint)?;
            let index = match c.int("Orientation")? {
                19201 => 0,
                19202 => 1,
                _ => bail!("Expected horizontal and vertical dimensions"),
            };
            ensure!(
                !c.flag("Driven")? && params[index].is_none(),
                "Dimensions must drive different axes"
            );
            let a = c.obj("PointOne")?;
            let b = c.obj("PointTwo")?;
            let other = if a.same(p)? {
                b
            } else {
                ensure!(b.same(p)?, "Unexpected center reference");
                a
            };
            if let Some(base) = &anchor {
                ensure!(base.same(&other)?, "Expected a common grounded point");
            } else {
                anchor = Some(other);
            }
            let param = c.obj("Parameter")?;
            ensure!(
                linked
                    || (literal(&param.text("Expression")?)
                        && param.obj("DrivenBy")?.int("Count")? == 0
                        && param.obj("Dependents")?.int("Count")? == 0),
                "Do not replace formulas or shared parameters"
            );
            params[index] = Some(param);
        }
        let anchor = anchor.context("Missing anchor")?;
        let constraints = anchor.obj("Constraints")?;
        ensure!(
            !anchor.flag("Reference")?
                && anchor.obj("AttachedEntities")?.int("Count")? == 0
                && anchor.obj("Parent")?.same(&p.obj("Parent")?)?
                && constraints.int("Count")? == 1 + 2 * group,
            "Use a dedicated grounded anchor"
        );
        let mut fixed = false;
        for i in 1..=1 + 2 * group {
            let c = constraints.item(i)?;
            if c.int("Type")? == 83901952 && c.obj("Entity")?.same(&anchor)? {
                fixed = true;
            }
        }
        ensure!(fixed, "Missing anchor ground constraint");
        let origin = point(&anchor)?;
        let xy = point(p)?;
        let [Some(x), Some(y)] = params else {
            bail!("Missing distance")
        };
        let axes = [x, y];
        for (i, param) in axes.iter().enumerate() {
            let gap = (xy[i] - origin[i]).abs();
            ensure!(
                gap > EPS && (param.number("Value")? * 10. - gap).abs() < EPS,
                "Unexpected offset"
            );
        }
        Ok(Self {
            origin,
            anchor,
            parameters: axes,
        })
    }
    pub fn drive(&self, p: &Obj, to: P2) -> Result<()> {
        let from = point(p)?;
        for (i, param) in self.parameters.iter().enumerate() {
            let gap = to[i] - self.origin[i];
            ensure!(
                gap.abs() > EPS && (from[i] - self.origin[i]) * gap > 0.,
                "Cannot cross the fixed datum"
            );
            if (from[i] - to[i]).abs() > 1e-8 {
                param.set("Value", gap.abs() / 10.)?;
            }
        }
        Ok(())
    }
}
#[test]
fn only_positive_distance_literals() {
    for s in ["0.276 in", "12 mm", "4,23 cm", "0.7", "1.1e-3 m"] {
        assert!(literal(s));
    }
    for s in [
        "d0",
        "25 mm + 1 mm",
        "-7 mm",
        "0 mm",
        "NaN",
        "2 * x",
        "90 deg",
    ] {
        assert!(!literal(s));
    }
}
