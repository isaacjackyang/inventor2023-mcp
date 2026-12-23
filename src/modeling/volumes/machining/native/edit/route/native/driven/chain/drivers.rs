//! Keep the native parameter graph separate from the numerical solver.
//! Input and output collections have no guaranteed order. Verify both
//! directions by COM identity before and after every edit.
use super::*;

struct Equation {
    names: BTreeSet<String>,
    expression: String,
    target: f64,
    edited: bool,
}

impl Equation {
    fn check(&self, values: &BTreeMap<String, f64>, actual: f64) -> Result<()> {
        if self.names.len() == 1 {
            let name = self.names.first().context("Missing sweep driver")?;
            let raw = (self.expression.trim() != name).then_some(self.expression.as_str());
            return unchanged(name, raw, values[name], actual);
        }
        let args = self
            .names
            .iter()
            .map(|n| (n.clone(), values[n]))
            .collect::<Vec<_>>();
        let value = linked::system_value(&args, &self.expression)?;
        ensure!(
            (value - actual).abs() < EPS,
            "Sweep formula and measured length disagree"
        );
        Ok(())
    }
}

// Solve connected components independently. Sharing an input joins two
// equations even when one is a direct reference or only reads one variable.
fn solve(rows: &[Equation]) -> Result<BTreeMap<String, f64>> {
    let mut pending = BTreeSet::from_iter(0..rows.len());
    let mut updates = BTreeMap::new();
    while let Some(first) = pending.pop_first() {
        let mut names = rows[first].names.clone();
        let mut group = vec![first];
        while let Some(i) = pending
            .iter()
            .copied()
            .find(|&i| !rows[i].names.is_disjoint(&names))
        {
            selection(rows[first].edited, rows[i].edited)?;
            names.extend(rows[i].names.iter().cloned());
            group.push(i);
            pending.remove(&i);
        }
        if !rows[first].edited {
            continue;
        }
        let names = names.into_iter().collect::<Vec<_>>();
        let goals = group
            .iter()
            .map(|&i| (rows[i].expression.as_str(), rows[i].target))
            .collect::<Vec<_>>();
        if let [name] = names.as_slice() {
            let mm = linked::sweep_goals(
                name,
                goals
                    .iter()
                    .map(|&(raw, t)| ((raw.trim() != name).then_some(raw), t)),
            )?;
            updates.insert(name.clone(), mm);
        } else {
            let lengths = linked::sweep_system(&names, &goals)?;
            ensure!(lengths.len() == names.len(), "Incomplete sweep solution");
            updates.extend(names.into_iter().zip(lengths));
        }
    }
    Ok(updates)
}

struct Input {
    user: Obj,
    readers: BTreeSet<String>,
    identity: Value,
}

#[derive(Default)]
pub(super) struct Network {
    inputs: BTreeMap<String, Input>,
    parameters: BTreeMap<String, (Obj, usize)>,
    rows: Vec<Equation>,
}

impl Network {
    pub(super) fn add(
        &mut self,
        x: &Ctx<'_>,
        p: &Obj,
        by: &Obj,
        edited: bool,
        target: f64,
        segment: &mut Value,
    ) -> Result<()> {
        let count = by.int("Count")?;
        ensure!((1..=128).contains(&count), "Invalid sweep input count");
        let reader = p.text("Name")?;
        let expression = p.text("Expression")?;
        let mut names = BTreeSet::new();
        for j in 1..=count {
            let (user, identity) = local_input(x, &by.item(j)?).context(LENGTH_RULE)?;
            let name = user.text("Name")?;
            let input = self.inputs.entry(name.clone()).or_insert_with(|| Input {
                user: user.clone(),
                readers: BTreeSet::new(),
                identity: identity.clone(),
            });
            ensure!(
                input.user.same(&user)? && input.identity == identity,
                "Ambiguous sweep length identity"
            );
            ensure!(
                input.readers.insert(reader.clone()) && names.insert(name),
                "Duplicate sweep input"
            );
        }
        ensure!(
            self.inputs.len() <= 128,
            "Too many independent sweep inputs"
        );
        let mut users = names.iter().map(|n| self.inputs[n].identity.clone());
        if count == 1 {
            let id = users.next().context("Missing sweep input")?;
            if id["name"] != expression.trim() {
                segment["formula"] = json!(expression);
            }
            segment["user"] = id;
        } else {
            segment["users"] = Value::Array(users.collect());
            segment["formula"] = json!(expression);
        }
        ensure!(
            self.parameters
                .insert(reader, (p.clone(), self.rows.len()))
                .is_none(),
            "Duplicate length reader"
        );
        self.rows.push(Equation {
            names,
            expression,
            edited,
            target,
        });
        Ok(())
    }

    pub(super) fn prepare(&self) -> Result<BTreeMap<String, f64>> {
        let solution = solve(&self.rows)?;
        self.verify(&BTreeMap::new())?;
        Ok(solution)
    }

    pub(super) fn write(&self, solution: &BTreeMap<String, f64>) -> Result<()> {
        for (name, mm) in solution {
            let input = &self.inputs[name];
            // Do not reformat an unchanged driver's literal in a coupled edit.
            if input.identity["value_mm"].as_f64() != Some(*mm) {
                input.user.set("Expression", format!("{mm} mm").as_str())?;
            }
        }
        Ok(())
    }

    pub(super) fn verify(&self, solution: &BTreeMap<String, f64>) -> Result<()> {
        let mut values = BTreeMap::new();
        for (name, input) in &self.inputs {
            let user = &input.user;
            let measured = measured_mm(user)?;
            ensure!(
                user.text("Name")? == *name && user.obj("DrivenBy")?.int("Count")? == 0,
                "Sweep length driver is no longer independent"
            );
            let expected = solution
                .get(name)
                .copied()
                .or_else(|| input.identity["value_mm"].as_f64())
                .context("Missing user length")?;
            ensure!(
                (measured - expected).abs() < EPS,
                "Unexpected user length after solving sweep"
            );
            values.insert(name.clone(), measured);
            let outputs = user.obj("Dependents")?;
            let n = outputs.int("Count")?;
            ensure!(
                n > 0 && n as usize == input.readers.len(),
                "Shared sweep length has unreviewed dependents"
            );
            let mut remaining = input.readers.clone();
            for i in 1..=n {
                let p = outputs.item(i)?;
                let id = p.text("Name")?;
                ensure!(
                    remaining.remove(&id) && self.parameters[&id].0.same(&p)?,
                    "Shared sweep length needs distinct, reviewed distance parameters"
                );
            }
        }
        for (name, (p, id)) in &self.parameters {
            let r = &self.rows[*id];
            let by = p.obj("DrivenBy")?;
            let n = by.int("Count")?;
            ensure!(
                p.text("Name")? == *name
                    && p.text("Expression")? == r.expression
                    && n as usize == r.names.len()
                    && p.obj("Dependents")?.int("Count")? == 0,
                "Sweep formula or its dependencies changed"
            );
            let mut remaining = r.names.clone();
            for i in 1..=n {
                let driver = by.item(i)?;
                let input = driver.text("Name")?;
                ensure!(
                    remaining.remove(&input) && self.inputs[&input].user.same(&driver)?,
                    "Changed sweep formula input"
                );
            }
            r.check(&values, measured_mm(p)?)?;
            if !r.edited {
                r.check(&values, r.target)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn row(names: &[&str], raw: &str, target: f64, edited: bool) -> Equation {
        Equation {
            names: names.iter().map(|&s| s.to_owned()).collect(),
            expression: raw.to_owned(),
            target,
            edited,
        }
    }

    #[test]
    fn coupled_lengths_partition_independent_and_transitive_inputs() -> Result<()> {
        let mut rows = [
            row(&["U", "V"], "U + V", 13., true),
            row(&["W"], "W", 4., true),
            row(&["V", "W"], "V + W", 7., true),
            row(&["Q"], "Q * 2 ul", 12., true),
            row(&["Z"], "Z", 8., false),
        ];
        for _ in 0..rows.len() {
            let x = solve(&rows)?;
            assert_eq!(x.len(), 4);
            assert_eq!([x["U"], x["V"], x["W"], x["Q"]], [10., 3., 4., 6.]);
            for r in rows.iter().filter(|r| r.edited) {
                r.check(&x, r.target)?;
            }
            rows.rotate_left(1);
        }
        rows[1].edited = false;
        assert!(solve(&rows).is_err());
        rows[0].edited = false;
        rows[2].edited = false;
        assert_eq!(solve(&rows)?, BTreeMap::from([("Q".to_owned(), 6.)]));
        Ok(())
    }

    #[test]
    fn coupled_sweep_rejects_missing_negative_or_ambiguous_inputs_before_writing() -> Result<()> {
        let names = &["SpanRail", "TrimRail"];
        let mut equations = [
            row(names, "SpanRail + TrimRail", 13., true),
            row(names, "SpanRail - TrimRail", 7., true),
        ];
        let x = solve(&equations)?;
        assert_eq!([x["SpanRail"], x["TrimRail"]], [10., 3.]);
        assert!(solve(&equations[..1]).is_err());
        assert!(equations[1].check(&x, 6.).is_err());
        equations[1].edited = false;
        assert!(solve(&equations).is_err());
        equations[1].edited = true;
        for target in [13., 14.] {
            equations[1].target = target;
            assert!(solve(&equations).is_err());
        }
        equations[1] = row(names, "TrimRail + SpanRail", 13., true);
        assert!(solve(&equations).is_err());
        let wrong = row(names, "SpanRail + 3 mm", 13., true);
        assert!(wrong.check(&x, 13.).is_err());
        Ok(())
    }
}
