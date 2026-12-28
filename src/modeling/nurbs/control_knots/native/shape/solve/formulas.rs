//! The direct parent/child graph is read in both directions. Every
//! dimension participating in an edited chain must be one of the changed
//! point distances on this spline or an explicitly reviewed user length.
//! Native expressions are never evaluated
//! by a second parser or replaced with their current numeric value.
use super::*;
use std::collections::BTreeSet;

type Edges = BTreeSet<(String, String)>;

fn validate(nodes: &BTreeMap<String, bool>, parents: &Edges, children: &Edges) -> Result<()> {
    ensure!(
        parents == children,
        "Native parameter dependency directions disagree"
    );
    let mut ready = BTreeSet::new();
    for (id, formula) in nodes {
        let has_source = parents.iter().any(|(_, to)| to == id);
        ensure!(*formula == has_source, "Unaccounted formula input");
        if !formula {
            ready.insert(id.clone());
        }
    }
    for (from, to) in parents {
        ensure!(
            nodes.contains_key(from) && nodes.contains_key(to) && from != to,
            "Specify every linked point distance. External inputs and consumers are not allowed"
        );
    }
    // Only roots are writable. Require every formula to be reachable
    // through a closed directed acyclic graph of such roots.
    while ready.len() != nodes.len() {
        let start = ready.len();
        for id in nodes.keys() {
            if !ready.contains(id)
                && parents
                    .iter()
                    .filter(|(_, to)| to == id)
                    .all(|(from, _)| ready.contains(from))
            {
                ready.insert(id.clone());
            }
        }
        ensure!(ready.len() > start, "Cyclic point-distance formulas");
    }
    Ok(())
}

pub(super) fn network(
    state: &State,
    edits: &[Change],
    drivers: &[SplineLength],
    linked: &[LinkedDimension],
) -> Result<Edges> {
    let held = state
        .attachments
        .as_ref()
        .context("Missing attachment inventory")?;
    let mut nodes = BTreeMap::new();
    let mut parents = Edges::new();
    let mut children = Edges::new();
    for c in edits.iter().filter(|c| !c.driven) {
        ensure!(
            nodes.insert(c.parameter.clone(), c.formula).is_none(),
            "Two distances share a parameter"
        );
    }
    ensure!(nodes.len() <= 64, "Limit linked point distances to 64");
    for driver in drivers {
        ensure!(
            state.lengths.contains_key(&driver.parameter_key)
                && nodes.insert(driver.parameter_key.clone(), false).is_none(),
            "Missing or duplicated user length"
        );
    }
    for r in linked {
        let (_, row) = state
            .linked
            .get(&r.parameter_key)
            .context("Unknown linked parameter")?;
        ensure!(
            row["name"] == r.name
                && row["expression"] == r.expected_expression
                && r.value_mm.is_finite()
                && nodes.insert(r.parameter_key.clone(), true).is_none(),
            "Stale or duplicated linked formula"
        );
    }
    let resolve = |id: &String| {
        held.get(id)
            .or_else(|| state.lengths.get(id))
            .or_else(|| state.linked.get(id))
    };
    for id in nodes.keys() {
        let (p, _) = resolve(id).context("Distance parameter missing")?;
        for (relation, incoming) in [("DrivenBy", true), ("Dependents", false)] {
            let refs = p.obj(relation)?;
            let n = refs.int("Count")?;
            ensure!(
                (0..=nodes.len() as i32).contains(&n),
                "Unreviewed dimension dependencies"
            );
            for i in 1..=n {
                let other = refs.item(i)?;
                let k = key(&other)?;
                ensure!(
                    nodes.contains_key(&k)
                        && resolve(&k).context("Missing parameter")?.0.same(&other)?,
                    "Specify every linked point distance. External inputs and consumers are not allowed"
                );
                let inserted = if incoming {
                    parents.insert((k, id.clone()))
                } else {
                    children.insert((id.clone(), k))
                };
                ensure!(inserted, "Duplicate native dependency");
            }
        }
    }
    validate(&nodes, &parents, &children)?;
    for d in drivers {
        let keys = children
            .iter()
            .filter(|(source, _)| source == &d.parameter_key)
            .map(|(_, k)| k)
            .collect::<Vec<_>>();
        ensure!(
            !keys.is_empty() && keys.into_iter().eq(&d.reader_keys),
            "User length reader set changed"
        );
    }
    Ok(parents)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn complete_multi_input_chain_only() -> Result<()> {
        let nodes = BTreeMap::from([("a".into(), false), ("b".into(), true), ("c".into(), true)]);
        let edges = Edges::from([
            ("a".into(), "b".into()),
            ("b".into(), "c".into()),
            ("a".into(), "c".into()),
        ]);
        validate(&nodes, &edges, &edges)?;
        assert!(validate(&nodes, &edges, &Edges::new()).is_err());
        for (a, b) in [("a", "foreign"), ("foreign", "b"), ("c", "b"), ("b", "b")] {
            let mut extended = edges.clone();
            extended.insert((a.into(), b.into()));
            assert!(validate(&nodes, &extended, &extended).is_err());
        }
        let mut disconnected = nodes.clone();
        disconnected.insert("unresolved".into(), true);
        assert!(validate(&disconnected, &edges, &edges).is_err());
        Ok(())
    }
}
