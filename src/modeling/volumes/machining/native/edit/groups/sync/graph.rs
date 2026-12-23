//! Read the transitive inputs of the bound IPT lengths, never their consumers.
//! No expression or parameter is written back to the part.
use super::*;

const MAX_LENGTHS: usize = 64;
const MAX_EDGES: usize = 256;

pub(super) struct Graph {
    pub parameters: Vec<PartLength>,
    pub upstream: Vec<PartLength>,
    pub evaluation_order: Vec<String>,
}

pub(super) fn read(users: &Obj, uom: &Obj, bindings: &[Binding]) -> Result<Graph> {
    let mut queue = Vec::new();
    for b in bindings {
        let p = users
            .item(b.source.as_str())
            .with_context(|| format!("Missing IPT user length {}", b.source))?;
        queue.push((b.source.clone(), p));
    }
    let mut rows = Vec::new();
    let mut edges = 0;
    while rows.len() < queue.len() {
        let (name, input) = queue[rows.len()].clone();
        // Resolve every incoming object back to its exact local collection
        // member. A name or a document-local reference key alone is not enough.
        let p = users
            .item(name.as_str())
            .with_context(|| format!("Non-local IPT user parameter {name}"))?;
        let parameter_type = p.int("ParameterType")?;
        ensure!(
            p.same(&input)?
                && p.text("Name")? == name
                && p.int("Type")? == 50349056
                && parameter_type == 11524,
            "Expected a user length in this IPT for {name}"
        );
        let units = p.text("Units")?;
        let scale = f64::try_from(
            &uom.call(
                "ConvertUnits",
                vec![1.0.into(), units.as_str().into(), "mm".into()],
            )
            .with_context(|| format!("Expected length units on IPT parameter {name}"))?,
        )?;
        ensure!(
            scale.is_finite() && scale > 0.,
            "Invalid IPT length unit on {name}"
        );
        let by = p.obj("DrivenBy")?;
        let driven_by = by.int("Count")?;
        ensure!(
            (0..MAX_LENGTHS as i32).contains(&driven_by),
            "Too many inputs on {name}"
        );
        edges += driven_by as usize;
        ensure!(edges <= MAX_EDGES, "Too many IPT formula references");
        let mut inputs = BTreeSet::new();
        for i in 1..=driven_by {
            let parent = by.item(i)?;
            let id = parent.text("Name")?;
            ensure!(
                inputs.insert(id.clone()),
                "Duplicate native input {id} on {name}"
            );
            if let Some((_, known)) = queue.iter().find(|(n, _)| n == &id) {
                ensure!(known.same(&parent)?, "Ambiguous native input {id}");
            } else {
                ensure!(queue.len() < MAX_LENGTHS, "Use at most 64 IPT user lengths");
                queue.push((id, parent));
            }
        }
        let expression = p.text("Expression")?;
        // Nominal Inventor lengths are stored in cm regardless of display units.
        let value_mm = p.number("Value")? * 10.;
        if driven_by == 0 {
            check_literal(&expression, scale, value_mm)
                .with_context(|| format!("Invalid IPT literal on {name}"))?;
        }
        rows.push(PartLength {
            name,
            key: live::key(&p)?,
            units,
            expression,
            value_mm,
            parameter_type,
            driven_by,
            inputs: inputs.into_iter().collect(),
        });
    }
    verify(rows, bindings)
}

fn check_literal(expression: &str, scale: f64, value_mm: f64) -> Result<()> {
    let (magnitude, explicit) =
        xy::parse_literal(expression).context("Expected a positive literal")?;
    let mm = magnitude * explicit.unwrap_or(scale);
    ensure!(
        mm.is_finite()
            && value_mm.is_finite()
            && (mm - value_mm).abs() <= EPS.max(mm.abs() * 1e-12),
        "Literal and native length disagree"
    );
    Ok(())
}

fn verify(mut rows: Vec<PartLength>, bindings: &[Binding]) -> Result<Graph> {
    ensure!(
        (1..=MAX_LENGTHS).contains(&rows.len()),
        "Use 1-64 IPT user lengths"
    );
    rows.sort_by(|a, b| a.name.cmp(&b.name));
    let roots = bindings
        .iter()
        .map(|b| b.source.as_str())
        .collect::<BTreeSet<_>>();
    let formulas = rows.iter().any(|r| !r.inputs.is_empty());
    let mut keys = BTreeSet::new();
    let mut names = BTreeSet::new();
    for row in &rows {
        ensure!(
            !row.key.is_empty()
                && keys.insert(&row.key)
                && !row.name.is_empty()
                && names.insert(row.name.to_lowercase()),
            "Duplicate or missing native source parameter identity"
        );
        ensure!(
            row.parameter_type == 11524
                && !row.units.trim().is_empty()
                && row.value_mm.is_finite()
                && row.value_mm > EPS
                && (!formulas || (row.value_mm <= 1e6 && row.expression.len() <= 1024))
                && row.driven_by as usize == row.inputs.len(),
            "Invalid source length or dependency count for {}",
            row.name
        );
        if row.inputs.is_empty() {
            ensure!(
                xy::literal(&row.expression),
                "Expected a literal IPT length for {}",
                row.name
            );
        }
    }
    let mut evaluation_order = Vec::new();
    if formulas {
        let nodes = rows
            .iter()
            .map(|r| {
                (
                    r.name.as_str(),
                    (!r.inputs.is_empty()).then_some(r.expression.as_str()),
                )
            })
            .collect::<Vec<_>>();
        let network = Network::source_lengths(&nodes)?;
        for (i, r) in rows.iter().enumerate() {
            // Both native names and expression node indices are sorted by
            // exact name. Identical values do not excuse a different parent.
            if let Some(expr) = &network.expressions[i] {
                ensure!(
                    expr.inputs.iter().map(|&j| &rows[j].name).eq(&r.inputs),
                    "Native IPT inputs disagree with the expression on {}",
                    r.name
                );
            }
            ensure!(
                roots.contains(r.name.as_str()) || !network.dependents[i].is_empty(),
                "Unrelated IPT parameter {}",
                r.name
            );
        }
        let mut values = rows.iter().map(|r| r.value_mm).collect::<Vec<_>>();
        network.solve(&mut values, true)?;
        evaluation_order = network
            .order
            .iter()
            .map(|&i| rows[i].name.clone())
            .collect();
    } else {
        ensure!(rows.len() == roots.len(), "Unrelated IPT length");
    }
    // Keep write order independent of evaluation order. Each unbound input
    // occurs exactly once in upstream, even when shared by several bindings.
    let mut all = rows
        .into_iter()
        .map(|r| (r.name.clone(), r))
        .collect::<BTreeMap<_, _>>();
    let mut parameters = Vec::new();
    for b in bindings {
        parameters.push(all.remove(&b.source).context("Missing bound IPT length")?);
    }
    Ok(Graph {
        parameters,
        upstream: all.into_values().collect(),
        evaluation_order,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bindings(names: &[&str]) -> Vec<Binding> {
        names
            .iter()
            .map(|&s| Binding {
                source: s.to_owned(),
                target: format!("IAM_{s}"),
            })
            .collect()
    }

    fn row(name: &str, value_mm: f64, expression: &str, inputs: &[&str]) -> PartLength {
        PartLength {
            name: name.to_owned(),
            key: format!("key-{name}"),
            units: if name == "MasterSpan" { "cm" } else { "mm" }.to_owned(),
            expression: expression.to_owned(),
            value_mm,
            parameter_type: 11524,
            driven_by: inputs.len() as i32,
            inputs: inputs.iter().map(|s| s.to_string()).collect(),
        }
    }

    fn sample() -> Vec<PartLength> {
        vec![
            row(
                "MasterSpan",
                16.,
                "MasterGap + BasePitch + GaugeStep",
                &["BasePitch", "GaugeStep", "MasterGap"],
            ),
            row(
                "MasterGap",
                8.,
                "BasePitch + GaugeStep",
                &["BasePitch", "GaugeStep"],
            ),
            row("GaugeStep", 2., "2 mm", &[]),
            row("BasePitch", 6., "6 mm", &[]),
        ]
    }

    #[test]
    fn shared_inputs_evaluate_once_and_bind_in_write_order() -> Result<()> {
        let order = ["BasePitch", "GaugeStep", "MasterGap", "MasterSpan"];
        let mut input = sample();
        input.reverse();
        let graph = verify(input, &bindings(&["MasterSpan", "MasterGap"]))?;
        assert_eq!(graph.evaluation_order, order);
        assert_eq!(graph.parameters[0].name, "MasterSpan");
        assert_eq!(graph.parameters[0].value_mm, 16.);
        assert_eq!(graph.parameters[1].name, "MasterGap");
        assert_eq!(graph.upstream.len(), 2);
        assert_eq!(graph.upstream[0].name, "BasePitch");
        let one = verify(sample(), &bindings(&["MasterSpan"]))?;
        assert_eq!(one.evaluation_order, order);
        assert_eq!(one.upstream.len(), 3);
        assert_eq!(one.upstream[2].inputs, ["BasePitch", "GaugeStep"]);
        let literal = verify(
            vec![row("BasePitch", 6., "0.6 cm", &[])],
            &bindings(&["BasePitch"]),
        )?;
        assert!(literal.upstream.is_empty() && literal.evaluation_order.is_empty());
        assert!(
            !json!(literal.parameters[0])
                .as_object()
                .unwrap()
                .contains_key("inputs")
        );
        Ok(())
    }

    #[test]
    fn verify_explicit_and_implicit_native_length_units() {
        for (expression, scale) in [("6 mm", 25.4), ("0,6 cm", 1.), ("0.6", 10.), ("6 公釐", 1.)]
        {
            assert!(check_literal(expression, scale, 6.000000000000001).is_ok());
        }
        assert!(check_literal("60 mm", 1., 6.).is_err());
        assert!(check_literal("6", 25.4, 6.).is_err());
        assert!(check_literal("1 ft", 1., 304.8).is_ok());
    }

    #[test]
    fn literal_only_bindings_preserve_the_previous_length_range() {
        let bound = bindings(&["LongStock"]);
        let read = |length| verify(vec![row("LongStock", length, "1000001 mm", &[])], &bound);
        assert!(read(1_000_001.).is_ok());
        for value in [f64::INFINITY, f64::NAN, 0., EPS, -1.] {
            assert!(read(value).is_err());
        }
    }

    #[test]
    fn independent_formula_checks_use_local_units_and_exact_edges() -> Result<()> {
        let bound = bindings(&["Output"]);
        let good = || {
            vec![
                row("Output", 16., "Half * 2 ul", &["Half"]),
                row("Half", 8., "Pitch + 0.2 cm", &["Pitch"]),
                row("Pitch", 6., "6 mm", &[]),
            ]
        };
        assert!(verify(good(), &bound).is_ok());
        for expr in [
            "Half * 2 mm",
            "Half / 0 ul",
            "Half * 2",
            "16 mm",
            "External * 2 ul",
            "Pitch + 10 mm",
        ] {
            let mut changed = good();
            changed[0].expression = expr.into();
            assert!(verify(changed, &bound).is_err(), "{expr}");
        }
        let mut changed = good();
        changed[1].value_mm = 9.;
        assert!(verify(changed, &bound).is_err());
        let mut changed = good();
        changed[2].expression = "4 mm + 2 mm".into();
        assert!(verify(changed, &bound).is_err());
        let mut changed = good();
        changed[1].expression = "Output / 2 ul".into();
        changed[1].inputs = vec!["Output".into()];
        assert!(verify(changed, &bound).is_err());
        Ok(())
    }

    #[test]
    fn reject_invalid_identity_lengths_counts_and_unrelated_nodes() {
        let bound = bindings(&["MasterSpan"]);
        for value in [f64::NAN, f64::INFINITY, -6., EPS, 1_000_001.] {
            let mut rows = sample();
            rows[3].value_mm = value;
            assert!(verify(rows, &bound).is_err());
        }
        let mut rows = sample();
        rows[1].key = rows[3].key.clone();
        assert!(verify(rows, &bound).is_err());
        let mut rows = sample();
        rows[1].driven_by = 1;
        assert!(verify(rows, &bound).is_err());
        let mut rows = sample();
        rows[3].parameter_type = 11521;
        assert!(verify(rows, &bound).is_err());
        let mut rows = sample();
        rows[3].expression = "6 ul".into();
        assert!(verify(rows, &bound).is_err());
        let mut rows = sample();
        rows.push(row("Unrelated", 6., "6 mm", &[]));
        assert!(verify(rows, &bound).is_err());
        let rows = (0..=MAX_LENGTHS)
            .map(|n| row(&format!("P{n}"), 6., "6 mm", &[]))
            .collect();
        assert!(verify(rows, &bound).is_err());
    }

    #[test]
    fn source_review_changes_even_if_the_bound_value_is_unchanged() -> Result<()> {
        let g = verify(sample(), &bindings(&["MasterSpan"]))?;
        let original = json!({"source":{
            "parameters":g.parameters,"upstream":g.upstream,"evaluation_order":g.evaluation_order
        }});
        let approved = fingerprint(&original)?;
        for field in ["key", "expression", "units", "value_mm", "inputs"] {
            let mut changed = original.clone();
            changed["source"]["upstream"][2][field] = json!("changed");
            assert_ne!(fingerprint(&changed)?, approved);
        }
        let mut rows = sample();
        rows[1].expression = "GaugeStep + BasePitch".into();
        let other = verify(rows, &bindings(&["MasterSpan"]))?;
        assert_eq!(json!(other.parameters), original["source"]["parameters"]);
        let mut changed = original.clone();
        changed["source"]["upstream"] = json!(other.upstream);
        assert_ne!(fingerprint(&changed)?, approved);
        Ok(())
    }
}
