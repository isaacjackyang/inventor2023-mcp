//! Retain native expressions by adjusting only the reviewed user length.
use super::dimension::{PlasticDimension, close};
use super::*;
use crate::modeling::volumes::{linked_plastic_length, linked_plastic_value};

fn user(ctx: &Ctx<'_>, name: &str) -> Result<Obj> {
    ctx.c.obj("Parameters")?.obj("UserParameters")?.item(name)
}
fn literal(p: &Obj) -> Result<f64> {
    let expr = p.text("Expression")?;
    let s = expr
        .trim()
        .strip_suffix("mm")
        .context("Driver needs literal mm")?
        .trim();
    let v: f64 = s.replace(',', ".").parse()?;
    ensure!(
        v > 0.
            && v <= 100000.
            && close(p.number("Value")? * 10., v)
            && close(p.number("ModelValue")? * 10., v)
            && p.int("ParameterType")? == 11524
            && p.int("Type")? == 50349056
            && p.text("Units")? == "mm"
            && p.obj("DrivenBy")?.int("Count")? == 0,
        "Expected an independent local user length"
    );
    Ok(v)
}
// The graph is a tree rooted in a single literal user length. Every
// intermediate parameter has exactly one input. Sibling branches are
// allowed, but every leaf must be selected on this very plastic feature.
fn root(ctx: &Ctx<'_>, p: &Obj) -> Result<Obj> {
    let mut current = p.obj("DrivenBy")?.item(1)?;
    let mut seen = BTreeSet::new();
    loop {
        let name = current.text("Name")?;
        let owner = user(ctx, &name)?;
        ensure!(
            seen.len() < 16
                && seen.insert(identity(&owner)?)
                && owner.same(&current)?
                && owner.text("Name")? == name,
            "Foreign, cyclic or excessively deep driver"
        );
        let parents = current.obj("DrivenBy")?;
        match parents.int("Count")? {
            0 => return Ok(owner),
            1 => current = parents.item(1)?,
            _ => bail!("Expected one upstream user parameter"),
        }
    }
}

#[derive(Default)]
struct Tree {
    users: BTreeSet<String>,
    paths: BTreeMap<String, Vec<Value>>,
}

impl Tree {
    fn collect(
        &mut self,
        ctx: &Ctx<'_>,
        owner: &Obj,
        mm: f64,
        chain: &mut Vec<Value>,
    ) -> Result<()> {
        let hash = identity(owner)?;
        ensure!(
            self.users.len() < 16 && self.users.insert(hash.clone()),
            "Ambiguous or excessive linked lengths"
        );
        let deps = owner.obj("Dependents")?;
        let count = deps.int("Count")?;
        ensure!(
            (1..=31).contains(&count),
            "Unsupported number of dependent objects"
        );
        for i in 1..=count {
            let d = deps.item(i)?;
            let parents = d.obj("DrivenBy")?;
            ensure!(
                d.text("Units")? == "mm"
                    && parents.int("Count")? == 1
                    && parents.item(1)?.same(owner)?,
                "Unconfirmed reverse dependency"
            );
            let key = identity(&d)?;
            match d.int("ParameterType")? {
                11521 => ensure!(
                    self.paths.len() < 16
                        && d.obj("Dependents")?.int("Count")? == 0
                        && self.paths.insert(key, chain.clone()).is_none(),
                    "Expected unique terminal model dimensions"
                ),
                11524 => {
                    let name = d.text("Name")?;
                    let local = user(ctx, &name)?;
                    let expr = d.text("Expression")?;
                    let value = linked_plastic_value(&owner.text("Name")?, &expr, mm)?;
                    ensure!(
                        local.same(&d)?
                            && identity(&local)? == key
                            && d.int("Type")? == 50349056
                            && value > 0.
                            && value <= 100000.
                            && close(d.number("Value")? * 10., value)
                            && close(d.number("ModelValue")? * 10., value),
                        "Invalid intermediate user parameter"
                    );
                    chain.push(json!({"name":name,"reference_hash":key,"parent_hash":hash,
                        "expression":expr,"value_mm":value}));
                    self.collect(ctx, &local, value, chain)?;
                    chain.pop();
                }
                _ => bail!("Unexpected external reader"),
            }
        }
        Ok(())
    }
}

pub(super) fn inspect(ctx: &Ctx<'_>, f: &Obj, params: &mut [Value]) -> Result<()> {
    let mut candidates = BTreeMap::new();
    for (i, row) in params.iter().enumerate() {
        if row["units"] == "mm" && row["driven_by_count"] == 1 && row["dependents_count"] == 0 {
            let p = f.obj("Parameters")?.item(i as i32 + 1)?;
            candidates.insert(identity(&p)?, (i, p));
        }
    }
    let mut visited = BTreeSet::new();
    for (_, p) in candidates.values() {
        // Unsupported links remain inspectable. No driver means no write.
        let Ok(owner) = root(ctx, p) else { continue };
        let key = identity(&owner)?;
        if !visited.insert(key.clone()) {
            continue;
        }
        let mut tree = Tree::default();
        let Ok(mm) = literal(&owner) else { continue };
        if tree.collect(ctx, &owner, mm, &mut vec![]).is_err()
            || !tree.paths.keys().all(|k| candidates.contains_key(k))
        {
            continue;
        }
        let driver = json!({"name":owner.text("Name")?,"reference_hash":key,"value_mm":mm,
            "expression":owner.text("Expression")?,"reader_hashes":tree.paths.keys().collect::<Vec<_>>()});
        for (k, chain) in tree.paths {
            let row = &mut params[candidates[&k].0];
            row["driver"] = driver.clone();
            if !chain.is_empty() {
                row["driver"]["via"] = json!(chain);
            }
        }
    }
    Ok(())
}

fn link<'a>(row: &'a Value, field: &str) -> Result<&'a str> {
    row[field]
        .as_str()
        .context("Missing linked parameter metadata")
}

fn route(driver: &Value) -> Result<&[Value]> {
    if driver
        .as_object()
        .is_some_and(|map| map.contains_key("via"))
    {
        return driver["via"]
            .as_array()
            .map(Vec::as_slice)
            .context("Expected a list of intermediate user lengths");
    }
    Ok(&[])
}

pub(super) fn verify_route(before: &Value, after: &Value) -> Result<()> {
    let (a, b) = (route(before)?, route(after)?);
    ensure!(
        a.len() == b.len()
            && a.iter().zip(b).all(|(x, y)| {
                ["name", "reference_hash", "parent_hash", "expression"]
                    .iter()
                    .all(|k| x[*k] == y[*k])
            }),
        "Intermediate user parameter or formula changed"
    );
    Ok(())
}

pub(super) fn solved(d: &PlasticDimension, p: &Value, after: bool) -> Result<f64> {
    let driver = &p["driver"];
    let key = d.driver_hash.as_deref().context("Missing driver key")?;
    ensure!(
        p["name"] == d.name
            && p["reference_hash"] == d.reference_hash
            && p["parameter_type"] == 11521
            && p["driven_by_count"] == 1
            && p["dependents_count"] == 0
            && p["expression"] == d.expected_expression
            && p["units"] == "mm"
            && d.units == "mm"
            && driver["reference_hash"] == key
            && d.value > 0.
            && d.value <= 100000.,
        "Use the original linked metric dimension, formula and driver key"
    );
    let mut parent = driver;
    let mut mm = driver["value_mm"].as_f64().context("Missing input value")?;
    let mut seen = BTreeSet::from([key]);
    let mut edges = Vec::new();
    for node in route(driver)? {
        ensure!(
            seen.len() < 16
                && seen.insert(link(node, "reference_hash")?)
                && node["parent_hash"] == parent["reference_hash"],
            "Ambiguous driving chain"
        );
        let name = link(parent, "name")?;
        let expr = link(node, "expression")?;
        edges.push((name, expr, mm));
        mm = linked_plastic_value(name, expr, mm)?;
        ensure!(
            node["value_mm"].as_f64().is_some_and(|v| close(v, mm)),
            "Intermediate value changed"
        );
        parent = node;
    }
    let name = link(parent, "name")?;
    edges.push((name, d.expected_expression.as_str(), mm));
    let actual = linked_plastic_value(name, &d.expected_expression, mm)?;
    ensure!(
        ["model_value_db", "value_db"]
            .iter()
            .all(|k| p[*k].as_f64().is_some_and(|v| close(v * 10., actual)))
            && close(d.value, actual) == after,
        "Unexpected formula value or unchanged target"
    );
    let mut next = d.value;
    for (name, expr, current) in edges.into_iter().rev() {
        let expected = next;
        next = linked_plastic_length(name, expr, current, expected)?;
        ensure!(
            next > 0.
                && next <= 100000.
                && close(linked_plastic_value(name, expr, next)?, expected)
                && (!after || close(next, current)),
            "Invalid inverse length"
        );
    }
    Ok(next)
}

pub(super) struct Plan {
    name: String,
    value: f64,
    readers: BTreeSet<String>,
}
pub(super) fn plan(
    params: &[Value],
    selected: &BTreeMap<usize, &PlasticDimension>,
) -> Result<BTreeMap<String, Plan>> {
    let mut drivers = BTreeMap::new();
    for (&i, d) in selected {
        let Some(hash) = &d.driver_hash else { continue };
        let p = &params[i];
        let mm = solved(d, p, false)?;
        let name = p["driver"]["name"]
            .as_str()
            .context("Missing user length")?;
        let expected: BTreeSet<String> =
            serde_json::from_value(p["driver"]["reader_hashes"].clone())?;
        let entry = drivers.entry(hash.clone()).or_insert_with(|| Plan {
            name: name.into(),
            value: mm,
            readers: BTreeSet::new(),
        });
        ensure!(
            entry.name == name
                && close(entry.value, mm)
                && entry.readers.insert(d.reference_hash.clone()),
            "Conflicting lengths for a shared driver"
        );
        let named = selected
            .values()
            .filter(|v| v.driver_hash.as_ref() == Some(hash))
            .map(|v| v.reference_hash.clone())
            .collect::<BTreeSet<_>>();
        ensure!(
            named == expected,
            "Select every reader of the user parameter on this feature"
        );
    }
    Ok(drivers)
}
pub(super) fn write(ctx: &Ctx<'_>, drivers: &BTreeMap<String, Plan>) -> Result<Vec<(String, Obj)>> {
    let mut refs = Vec::new();
    for (hash, edit) in drivers {
        let p = user(ctx, &edit.name)?;
        ensure!(
            identity(&p)? == *hash && !close(literal(&p)?, edit.value),
            "Driver changed"
        );
        p.set("Value", edit.value / 10.)?;
        refs.push((edit.name.clone(), p));
    }
    Ok(refs)
}
pub(super) fn confirm(ctx: &Ctx<'_>, refs: Vec<(String, Obj)>) -> Result<()> {
    for (name, p) in refs {
        ensure!(p.same(&user(ctx, &name)?)?, "Driver replaced");
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn shared_user_length_requires_all_consistent_goals() {
        let mut rows = Vec::new();
        let mut dims = Vec::new();
        for (key, expr, v, t) in [
            ("a", "BossSize * 2 ul", 8., 10.),
            ("b", "BossSize + 1 mm", 5., 6.),
        ] {
            rows.push(json!({"name":key,"reference_hash":key,"expression":expr,"units":"mm","value_db":v/10.,"model_value_db":v/10.,"parameter_type":11521,"driven_by_count":1,"dependents_count":0,
                "driver":{"name":"BossSize","reference_hash":"k","value_mm":4.,"reader_hashes":["a","b"]}}));
            dims.push(PlasticDimension {
                name: key.into(),
                reference_hash: key.into(),
                expected_expression: expr.into(),
                units: "mm".into(),
                value: t,
                driver_hash: Some("k".into()),
            });
        }
        assert!(plan(&rows, &BTreeMap::from([(0, &dims[0])])).is_err());
        let check = |dims: &[PlasticDimension]| {
            plan(&rows, &BTreeMap::from([(0, &dims[0]), (1, &dims[1])]))
        };
        assert!(close(check(&dims).unwrap()["k"].value, 5.));
        dims[1].value = 7.;
        assert!(check(&dims).is_err());
    }

    #[test]
    fn multi_level_user_lengths_follow_exactly_the_reviewed_graph() {
        let mut row = json!({"name":"d5","reference_hash":"out","expression":"Scale * 2 ul","units":"mm","value_db":0.8,"model_value_db":0.8,
            "parameter_type":11521,"driven_by_count":1,"dependents_count":0,
            "driver":{"name":"Base","reference_hash":"root","value_mm":2.,"reader_hashes":["out"],
            "via":[{"name":"Height","reference_hash":"a","parent_hash":"root","expression":"Base * 3 ul","value_mm":6.},
             {"name":"Scale","reference_hash":"b","parent_hash":"a","expression":"Height - 2 mm","value_mm":4.}]}});
        let d = PlasticDimension {
            name: "d5".into(),
            reference_hash: "out".into(),
            expected_expression: "Scale * 2 ul".into(),
            units: "mm".into(),
            value: 14.,
            driver_hash: Some("root".into()),
        };
        assert!(close(solved(&d, &row, false).unwrap(), 3.));
        let old = row["driver"].clone();
        row["driver"]["via"][0]["parent_hash"] = json!("b");
        assert!(solved(&d, &row, false).is_err());
        row["driver"] = old.clone();
        row["driver"]["via"][0]["value_mm"] = json!(8.);
        assert!(solved(&d, &row, false).is_err());
        row["driver"] = old.clone();
        row["driver"]["via"][0]["expression"] = json!("Base + 4 mm");
        assert!(verify_route(&old, &row["driver"]).is_err());
    }
}
