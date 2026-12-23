//! Shared sketch identities for transactional spline edits.
use super::*;
use std::collections::BTreeMap;
pub(super) fn group(o: &Obj, key: &str) -> Result<Vec<Obj>> {
    let items = o.obj(key)?;
    let n = items.int("Count")?;
    ensure!((0..=4096).contains(&n), "Unexpected {key} count");
    (1..=n).map(|i| items.item(i)).collect()
}
pub(super) fn key(o: &Obj) -> Result<String> {
    let raw = o.read_key(0)?;
    ensure!(!raw.is_empty(), "Missing sketch reference key");
    Ok(references::hash(&raw))
}
pub(super) fn point(p: &Obj, spatial: bool) -> Result<P3> {
    if spatial {
        xyz(&p.obj("Geometry")?)
    } else {
        let [x, y] = xy(p)?;
        Ok([x, y, 0.])
    }
}
pub(super) fn constraint_keys(o: &Obj, spatial: bool) -> Result<Vec<String>> {
    let mut ids = group(
        o,
        if spatial {
            "Constraints3D"
        } else {
            "Constraints"
        },
    )?
    .iter()
    .map(key)
    .collect::<Result<Vec<_>>>()?;
    ids.sort();
    Ok(ids)
}

pub(super) type RuleTable = BTreeMap<String, (Obj, Value)>;
pub(super) fn sketch_constraints(sketch: &Obj, spatial: bool) -> Result<(RuleTable, usize)> {
    let mut constraints = BTreeMap::new();
    let mut dims = 0;
    for (kind, dim) in if spatial {
        [
            ("GeometricConstraints3D", false),
            ("DimensionConstraints3D", true),
        ]
    } else {
        [
            ("GeometricConstraints", false),
            ("DimensionConstraints", true),
        ]
    } {
        for c in group(sketch, kind)? {
            let mut data = json!({"type":c.int("Type")?});
            if dim {
                dims += 1;
                let parameter = c.obj("Parameter")?;
                let driven = c.flag("Driven")?;
                data["parameter"] = json!(parameter.text("Name")?);
                data["driven"] = json!(driven);
                data["value"] = json!(parameter.number("Value")?);
                if !driven {
                    data["expression"] = json!(parameter.text("Expression")?);
                }
            }
            ensure!(
                constraints.insert(key(&c)?, (c, data)).is_none(),
                "Duplicate constraint identity"
            );
        }
    }
    Ok((constraints, dims))
}
