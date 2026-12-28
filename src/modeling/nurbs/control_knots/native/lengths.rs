//! Discover only local user lengths whose readers are held spline dimensions.
//! The solve also checks the full bidirectional graph, before and after update.
use super::*;
use sketch_guard::RuleTable;
use std::collections::BTreeSet;

const EPS: f64 = 1e-6;
fn mm(p: &Obj) -> Result<f64> {
    let expression = p.text("Expression")?;
    let literal: f64 = expression
        .trim()
        .strip_suffix("mm")
        .context("Expected a literal millimeter length")?
        .trim()
        .replace(',', ".")
        .parse()?;
    ensure!(
        literal > EPS
            && literal <= 100000.
            && (p.number("Value")? * 10. - literal).abs() < EPS
            && (p.number("ModelValue")? * 10. - literal).abs() < EPS
            && p.int("ParameterType")? == 11524
            && p.int("Type")? == 50349056
            && p.text("Units")? == "mm"
            && p.obj("DrivenBy")?.int("Count")? == 0,
        "Expected an independent literal user length"
    );
    Ok(literal)
}

fn inspect(x: &Ctx<'_>, held: &RuleTable, source: &Obj, reader: &str) -> Result<(String, Value)> {
    let name = source.text("Name")?;
    let owner =
        x.c.obj("Parameters")?
            .obj("UserParameters")?
            .item(name.as_str())?;
    let id = key(source)?;
    ensure!(
        source.same(&owner)?
            && owner.text("Name")? == name
            && key(&owner)? == id
            && !held.contains_key(&id),
        "Foreign or ambiguous user length"
    );
    let value = mm(&owner)?;
    let deps = owner.obj("Dependents")?;
    let n = deps.int("Count")?;
    ensure!(
        (1..=64).contains(&n),
        "Unsupported number of user length readers"
    );
    let mut readers = BTreeSet::new();
    for i in 1..=n {
        let child = deps.item(i)?;
        let k = key(&child)?;
        let (obj, _) = held.get(&k).context("User length has external readers")?;
        ensure!(
            obj.same(&child)?
                && obj.int("ParameterType")? == 11521
                && obj.text("Units")? == "mm"
                && readers.insert(k),
            "Unsupported or repeated reader"
        );
    }
    ensure!(readers.contains(reader), "Missing reverse dependency");
    let row = json!({"name":name, "parameter_key":id, "expression":owner.text("Expression")?,
        "value_mm":value, "reader_keys":readers});
    Ok((id, row))
}

pub(super) fn capture(x: &Ctx<'_>, held: &RuleTable) -> RuleTable {
    // Keep unsupported links readable as ordinary point dimensions. They
    // never qualify as drivers and cannot pass the solve's graph check.
    let mut roots = RuleTable::new();
    for (_, row) in held.values() {
        let Some(reader) = row["dimension"].as_str() else {
            continue;
        };
        let Some((p, _)) = held.get(reader) else {
            continue;
        };
        let Ok(inputs) = p.obj("DrivenBy") else {
            continue;
        };
        let Ok(n @ 1..=80) = inputs.int("Count") else {
            continue;
        };
        for i in 1..=n {
            if let Ok(obj) = inputs.item(i)
                && obj.int("ParameterType").ok() == Some(11524)
                && let Ok((id, data)) = inspect(x, held, &obj, reader)
            {
                roots.insert(id, (obj, data));
            }
        }
    }
    roots
}

fn check(input: &SplineLength, row: &Value) -> Result<()> {
    ensure!(
        row["name"] == input.name
            && row["parameter_key"] == input.parameter_key
            && row["expression"] == input.expected_expression
            && row["reader_keys"] == json!(input.reader_keys)
            && !input.reader_keys.is_empty()
            && input.value_mm > EPS
            && input.value_mm <= 100000.
            && (input.value_mm - row["value_mm"].as_f64().context("Missing length")?).abs() > EPS,
        "Expected original user length identity, literal, readers and a new positive target"
    );
    Ok(())
}

pub(super) fn write(before: &State, requests: &[SplineLength]) -> Result<()> {
    for input in requests {
        let (p, row) = before
            .lengths
            .get(&input.parameter_key)
            .context("Unknown user length")?;
        check(input, row)?;
        ensure!(
            key(p)? == input.parameter_key
                && p.text("Name")? == input.name
                && p.text("Expression")? == input.expected_expression
                && row["value_mm"] == mm(p)?,
            "User length changed"
        );
    }
    for input in requests {
        before.lengths[&input.parameter_key]
            .0
            .set("Value", input.value_mm / 10.)?;
    }
    Ok(())
}

pub(super) fn confirm(
    before: &State,
    after: &State,
    requests: &[SplineLength],
) -> Result<Vec<Value>> {
    let mut changes = vec![];
    ensure!(
        before.lengths.keys().eq(after.lengths.keys()),
        "User length set changed"
    );
    for (id, (p, old)) in &before.lengths {
        let (q, now) = &after.lengths[id];
        ensure!(
            p.same(q)? && old["name"] == now["name"] && old["reader_keys"] == now["reader_keys"],
            "User length or readers replaced"
        );
        if let Some(edit) = requests.iter().find(|r| &r.parameter_key == id) {
            ensure!(
                (mm(q)? - edit.value_mm).abs() < EPS,
                "User length missed target"
            );
            changes.push(json!({"before":old, "after":now}));
        } else {
            ensure!(old == now, "Unrequested user length changed");
        }
    }
    ensure!(
        requests.len() == changes.len(),
        "Missing solved user length"
    );
    Ok(changes)
}

// Expand reachable local length formulas through both relation directions.
// Exclude all independent model drivers. Unsupported nodes remain visible to
// network(), which rejects any missing edge before the first mutation.
pub(super) fn connected(x: &Ctx<'_>, held: &RuleTable, roots: &mut RuleTable) -> Result<RuleTable> {
    let mut external = RuleTable::new();
    let mut pending = vec![];
    for (_, row) in held.values() {
        if let Some(id) = row["dimension"].as_str()
            && let Some((p, _)) = held.get(id)
        {
            pending.push(p.clone());
        }
    }
    if pending.is_empty() {
        return Ok(external);
    }
    let local_params = x.c.obj("Parameters")?;
    let mut seen = BTreeSet::new();
    while let Some(p) = pending.pop() {
        let id = key(&p)?;
        if !seen.insert(id.clone()) {
            continue;
        }
        ensure!(seen.len() <= 128, "Too many linked dimensions");
        let mut links = [BTreeSet::new(), BTreeSet::new()];
        for (set, relation) in links.iter_mut().zip(["DrivenBy", "Dependents"]) {
            let items = p.obj(relation)?;
            let n = items.int("Count")?;
            ensure!((0..=64).contains(&n), "Too many direct links");
            for i in 1..=n {
                let q = items.item(i)?;
                let k = key(&q)?;
                ensure!(set.insert(k.clone()), "Duplicate native reader");
                if !seen.contains(&k) {
                    pending.push(q);
                }
            }
        }
        if held.contains_key(&id) || roots.contains_key(&id) {
            continue;
        }
        let [inputs, readers] = links;
        let name = p.text("Name")?;
        let kind = p.int("ParameterType")?;
        ensure!(
            matches!(kind, 11521 | 11524)
                && p.text("Units")? == "mm"
                && local_params.item(name.as_str())?.same(&p)?,
            "Expected a local length"
        );
        let expression = p.text("Expression")?;
        if inputs.is_empty() {
            let value = mm(&p)?;
            let row = json!({"name":name,"parameter_key":id,"expression":expression,"value_mm":value,"reader_keys":readers});
            roots.insert(id, (p, row));
        } else {
            let value = p.number("Value")? * 10.;
            ensure!(
                value.is_finite() && (p.number("ModelValue")? * 10. - value).abs() < EPS,
                "Expected a finite untoleranced model value"
            );
            let row = json!({"name":name,"parameter_key":id,"expression":expression,"value_mm":value,
            "input_keys":inputs,"reader_keys":readers,"parameter_type":kind});
            external.insert(id, (p, row));
        }
    }
    Ok(external)
}

pub(super) fn linked_changes(
    before: &State,
    after: &State,
    requests: &[LinkedDimension],
) -> Result<Vec<Value>> {
    ensure!(
        before.linked.keys().eq(after.linked.keys()),
        "Linked dimensions changed"
    );
    let mut changes = vec![];
    for (id, (p, old)) in &before.linked {
        let (q, row) = &after.linked[id];
        let mut comparison = row.clone();
        comparison["value_mm"] = old["value_mm"].clone();
        ensure!(
            p.same(q)? && comparison == *old,
            "Linked identity, formula or connections changed"
        );
        if let Some(edit) = requests.iter().find(|r| &r.parameter_key == id) {
            ensure!(
                (row["value_mm"].as_f64().context("Missing linked value")? - edit.value_mm).abs()
                    < EPS,
                "Linked formula missed its requested value"
            );
            changes.push(json!({"before":old,"after":row}));
        } else {
            ensure!(old == row, "An unreviewed linked formula changed");
        }
    }
    ensure!(changes.len() == requests.len(), "Missing linked dimensions");
    Ok(changes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn user_lengths_require_exact_identity_expression_and_reader_set() -> Result<()> {
        let old = json!({"name":"Span","parameter_key":"driver","expression":"5 mm",
            "reader_keys":["d0","d1"], "value_mm":5.});
        let mut q = SplineLength {
            name: "Span".into(),
            parameter_key: "driver".into(),
            expected_expression: "5 mm".into(),
            reader_keys: vec!["d0".into(), "d1".into()],
            value_mm: 6.,
        };
        check(&q, &old)?;
        for field in ["name", "parameter_key", "expression", "reader_keys"] {
            let mut stale = old.clone();
            stale[field] = Value::Null;
            assert!(check(&q, &stale).is_err());
        }
        for target in [0., 5., 100001., f64::NAN] {
            q.value_mm = target;
            assert!(check(&q, &old).is_err());
        }
        Ok(())
    }
}
