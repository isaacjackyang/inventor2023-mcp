//! The value vector stores center X/Y distances first, then the user parameters
//! in caller order. Formula evaluation follows dependencies, not storage order.
use super::*;
use expression::Expr;

pub(in super::super) struct Network {
    xy_count: usize,
    pub names: BTreeMap<String, usize>,
    pub expressions: Vec<Option<Expr>>,
    pub dependents: Vec<BTreeSet<usize>>,
    pub order: Vec<usize>,
}
impl Network {
    pub fn compile(data: &[[Dimension; 2]]) -> Result<Self> {
        Self::build(data, &[])
    }
    pub fn with_users(data: &[[Dimension; 2]], users: &[UserParameter]) -> Result<Self> {
        if users.is_empty() {
            return Self::compile(data);
        }
        ensure!(users.len() <= 64, "Use at most 64 user parameters");
        for user in users {
            ensure!(
                user.value_mm.is_finite() && user.value_mm > EPS,
                "Expected a positive user length for {}",
                user.name
            );
        }
        Self::build(data, users)
    }
    fn build(data: &[[Dimension; 2]], users: &[UserParameter]) -> Result<Self> {
        ensure!((2..=128).contains(&data.len()), "Use 2-128 shared centers");
        let xy_count = data.len() * 2;
        let nodes = data
            .iter()
            .flatten()
            .map(|d| (d.name.as_str(), d.expression.as_deref()))
            .chain(
                users
                    .iter()
                    .map(|u| (u.name.as_str(), u.expression.as_deref())),
            )
            .collect::<Vec<_>>();
        let network = Self::compile_nodes(&nodes, xy_count)?;
        // In this acyclic graph every path ends at a leaf. Requiring every
        // leaf to be an XY dimension also rules out unrelated user chains.
        for (user, children) in users.iter().zip(&network.dependents[xy_count..]) {
            ensure!(
                !children.is_empty(),
                "User parameter {} does not drive a center",
                user.name
            );
        }
        Ok(network)
    }
    // A source IPT has no writable XY nodes. Its caller must verify all
    // leaves against the selected bindings and all inputs against DrivenBy.
    pub fn source_lengths(nodes: &[(&str, Option<&str>)]) -> Result<Self> {
        ensure!((1..=64).contains(&nodes.len()), "Use 1-64 IPT user lengths");
        Self::compile_nodes(nodes, 0)
    }
    fn compile_nodes(nodes: &[(&str, Option<&str>)], xy_count: usize) -> Result<Self> {
        let mut names = BTreeMap::new();
        for (i, &(name, _)) in nodes.iter().enumerate() {
            ensure!(
                expression::valid_name(name) && names.insert(name.to_owned(), i).is_none(),
                "Invalid or duplicate parameter name {name}"
            );
        }
        let mut dependents = vec![BTreeSet::new(); names.len()];
        let mut remaining = vec![0; names.len()];
        let mut order = vec![];
        let mut expressions = vec![];
        for (i, &(name, formula)) in nodes.iter().enumerate() {
            let expr = formula
                .map(|e| Expr::parse(e, &names))
                .transpose()
                .with_context(|| format!("Invalid formula on {name}"))?;
            if let Some(e) = &expr {
                remaining[i] = e.inputs.len();
                for &parent in &e.inputs {
                    dependents[parent].insert(i);
                }
            } else {
                order.push(i);
            }
            expressions.push(expr);
        }
        let mut n = 0;
        while n < order.len() {
            for &child in &dependents[order[n]] {
                remaining[child] -= 1;
                if remaining[child] == 0 {
                    order.push(child);
                }
            }
            n += 1;
        }
        ensure!(n == names.len(), "Cycle in parameter references");
        Ok(Self {
            xy_count,
            names,
            expressions,
            dependents,
            order,
        })
    }
    pub fn solve(&self, values: &mut [f64], check_original: bool) -> Result<()> {
        ensure!(
            values.len() == self.order.len(),
            "Incomplete parameter values"
        );
        for &id in &self.order {
            let label = || {
                if id < self.xy_count {
                    format!(
                        "center {} axis {}",
                        id / 2 + 1,
                        if id % 2 == 0 { "X" } else { "Y" }
                    )
                } else {
                    format!("user parameter {}", id - self.xy_count + 1)
                }
            };
            if let Some(expr) = &self.expressions[id] {
                let value = expr.evaluate(values)?;
                ensure!(
                    !check_original || (values[id] - value).abs() < EPS,
                    "Formula and measured distance disagree at {}",
                    label()
                );
                values[id] = value;
            }
            ensure!(
                values[id].is_finite() && values[id] > EPS,
                "Nonpositive distance at {}",
                label()
            );
        }
        Ok(())
    }
    // Legacy driver_indices is valid only for primary + signed offset.
    pub fn direct(&self, data: &[[Dimension; 2]], values: &[f64]) -> Option<Vec<[usize; 2]>> {
        if self.xy_count != self.order.len()
            || data.len() != self.xy_count / 2
            || values.len() != self.xy_count
        {
            return None;
        }
        let mut rows = vec![];
        for (i, pair) in data.iter().enumerate() {
            let mut row = [i + 1; 2];
            for (a, d) in pair.iter().enumerate() {
                let k = 2 * i + a;
                if let Some(e) = &self.expressions[k] {
                    if e.inputs.len() != 1 {
                        return None;
                    }
                    let &id = e.inputs.first()?;
                    if id % 2 != a || self.expressions[id].is_some() {
                        return None;
                    }
                    let gap = offset(d.expression.as_deref()?, &data[id / 2][a].name)?;
                    if (values[k] - values[id] - gap).abs() >= EPS {
                        return None;
                    }
                    row[a] = id / 2 + 1;
                }
            }
            rows.push(row)
        }
        Some(rows)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dimension(name: &str, formula: Option<&str>) -> Dimension {
        Dimension {
            name: name.to_owned(),
            expression: formula.map(str::to_owned),
        }
    }

    fn user(name: &str, value_mm: f64, formula: Option<&str>) -> UserParameter {
        UserParameter {
            name: name.to_owned(),
            value_mm,
            expression: formula.map(str::to_owned),
        }
    }

    fn pair(x: Option<&str>) -> [[Dimension; 2]; 2] {
        [
            [dimension("x0", x), dimension("y0", None)],
            [
                dimension("x1", Some("x0 + 3 mm")),
                dimension("y1", Some("y0")),
            ],
        ]
    }

    #[test]
    fn flattened_singletons_can_reference_later_xy_without_users() -> Result<()> {
        // The first single-center feature reads the second, then feeds it back
        // through a different axis. Only the combined parameter graph is closed.
        let mut dims = [
            [dimension("x0", Some("y1 + 3 mm")), dimension("y0", None)],
            [dimension("x1", Some("x0 + y0")), dimension("y1", None)],
        ];
        let net = Network::with_users(&dims, &[])?;
        assert_eq!(net.dependents[3], BTreeSet::from([0]));
        assert_eq!(net.dependents[0], BTreeSet::from([2]));
        let mut values = [5., 4., 9., 2.];
        net.solve(&mut values, true)?;
        values[3] = 7.;
        net.solve(&mut values, false)?;
        assert_eq!(values, [10., 4., 14., 7.]);
        assert!(net.direct(&dims, &values).is_none());
        dims[1][1].expression = Some("x1".to_owned());
        assert!(Network::with_users(&dims, &[]).is_err());
        Ok(())
    }

    #[test]
    fn user_lengths_feed_two_formula_levels_in_dependency_order() -> Result<()> {
        let dims = [
            [
                dimension("x0", Some("base")),
                dimension("y0", Some("extra")),
            ],
            [
                dimension("x1", Some("pitch + x0")),
                dimension("y1", Some("pitch - y0")),
            ],
        ];
        let users = [
            user("base", 3., None),
            user("extra", 4., None),
            user("pitch", 14., Some("span * 2 ul")),
            user("span", 7., Some("base + extra")),
        ];
        let net = Network::with_users(&dims, &users)?;
        assert_eq!(net.names["base"], 4);
        assert_eq!(net.names["span"], 7);
        assert_eq!(net.dependents[4], BTreeSet::from([0, 7]));
        assert_eq!(net.order, [4, 5, 0, 1, 7, 6, 2, 3]);
        let mut values = [3., 4., 17., 10., 3., 4., 14., 7.];
        net.solve(&mut values, true)?;
        assert!(net.direct(&dims, &values).is_none());
        values[4] = 5.;
        values[5] = 7.;
        net.solve(&mut values, false)?;
        assert_eq!(values, [5., 7., 29., 17., 5., 7., 24., 12.]);
        values[6] = 23.;
        assert!(net.solve(&mut values, true).is_err());
        assert!(net.solve(&mut values[..4], false).is_err());
        Ok(())
    }

    #[test]
    fn user_lengths_cannot_alias_duplicate_or_include_unrelated_nodes() {
        let dims = pair(Some("base"));
        for users in [
            vec![user("base", 1., None), user("x0", 3., None)],
            vec![user("base", 1., None), user("base", 2., None)],
            vec![user("base", 1., None), user("free", 2., None)],
            vec![user("base", 1., None), user("unused", 1., Some("base"))],
            vec![user("base", 1., None), user("unused", 1., Some("x0"))],
            vec![user("base", 1., Some("missing"))],
            vec![user("base", 1., Some("x1"))],
            vec![
                user("base", 1., Some("span")),
                user("span", 1., Some("base")),
            ],
        ] {
            assert!(Network::with_users(&dims, &users).is_err());
        }
        for bad in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(Network::with_users(&dims, &[user("base", bad, None)]).is_err());
        }
    }

    #[test]
    fn user_formula_can_depend_on_xy_and_must_stay_positive() -> Result<()> {
        let dims = pair(Some("span"));
        let net = Network::with_users(&dims, &[user("span", 2., Some("y0 - 2 mm"))])?;
        let mut values = [2., 4., 5., 4., 2.];
        net.solve(&mut values, true)?;
        values[1] = 2.;
        assert!(net.solve(&mut values, false).is_err());
        Ok(())
    }

    #[test]
    fn user_limit_and_legacy_direct_indices() -> Result<()> {
        let users = (0..65)
            .map(|i| UserParameter {
                name: format!("u{i:02}"),
                value_mm: 1.,
                expression: (i > 0).then(|| format!("u{:02}", i - 1)),
            })
            .collect::<Vec<_>>();
        let dims = pair(Some("u63"));
        let net = Network::with_users(&dims, &users[..64])?;
        assert_eq!(net.order.len(), 68);
        assert!(Network::with_users(&pair(Some("u64")), &users).is_err());

        // A direct reference to user 0 has the same parity as an X node,
        // but its ID cannot be used as a center index.
        let dims = pair(Some("u00"));
        let net = Network::with_users(&dims, &users[..1])?;
        assert!(net.direct(&dims, &[1., 2., 4., 2., 1.]).is_none());
        let dims = pair(None);
        let legacy = Network::compile(&dims)?;
        let values = [1., 2., 4., 2.];
        assert_eq!(legacy.direct(&dims, &values), Some(vec![[1, 1], [1, 1]]));
        assert!(legacy.direct(&dims, &values[..2]).is_none());
        assert!(legacy.direct(&dims[..1], &values).is_none());
        Ok(())
    }
}
