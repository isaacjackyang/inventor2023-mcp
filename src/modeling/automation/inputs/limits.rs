//! Inventor only returns parameter limits on a detached iFeature definition.
//! All comparisons use native database values (cm, radians, ...).
use super::*;
use windows::core::BSTR;

#[derive(serde::Serialize)]
struct Limits {
    units: String,
    #[serde(flatten)]
    rule: Rule,
}

#[derive(serde::Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Rule {
    None,
    Range {
        lower: Option<Bound>,
        upper: Option<Bound>,
    },
    List {
        expressions: Vec<String>,
        values_db: Vec<f64>,
    },
}

#[derive(serde::Serialize)]
struct Bound {
    expression: String,
    operator: String,
    inclusive: bool,
    value_db: f64,
}

// DefaultExpression supplies the IDE's units, independent of the active part.
// Ball_end_straight.ide omits them on both defaults, but specifies "0 in"
// on its active lower bounds. Never infer units from a disabled endpoint.
fn unit_suffix(s: &str) -> Option<&str> {
    let s = s.trim();
    let number = s.trim_end_matches(char::is_alphabetic);
    let suffix = &s[number.len()..];
    (!suffix.is_empty()
        && number
            .trim_end()
            .ends_with(|c: char| c.is_ascii_digit() || c == ')'))
    .then_some(suffix)
}

fn bound_spec(value: String, op: String, lower: bool) -> Result<Option<(String, String)>> {
    let op = op.trim();
    // Inventor 2023 often leaves a nonempty value for an absent upper bound.
    if op.is_empty() {
        return Ok(None);
    }
    ensure!(
        matches!((lower, op), (true, ">" | ">=") | (false, "<" | "<=")) && !value.trim().is_empty(),
        "Invalid iFeature range endpoint"
    );
    Ok(Some((value, op.to_owned())))
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 16. * f64::EPSILON * a.abs().max(b.abs())
}

impl Rule {
    /// Only list members are canonicalized. Keep valid formulas in other inputs.
    fn accept(&self, value: f64) -> Result<Option<&str>> {
        ensure!(value.is_finite(), "Nonfinite iFeature value");
        match self {
            Self::None => Ok(None),
            Self::Range { lower, upper } => {
                for (is_lower, bound) in [(true, lower), (false, upper)] {
                    if let Some(b) = bound {
                        let ok = if close(value, b.value_db) {
                            b.inclusive
                        } else if is_lower {
                            value > b.value_db
                        } else {
                            value < b.value_db
                        };
                        ensure!(
                            ok,
                            "outside iFeature range: expected {} {}",
                            b.operator,
                            b.expression
                        );
                    }
                }
                Ok(None)
            }
            Self::List {
                expressions,
                values_db,
            } => {
                let mut matching = expressions
                    .iter()
                    .zip(values_db)
                    .filter(|(_, n)| close(value, **n));
                let first = matching.next();
                ensure!(
                    first.is_some() && matching.next().is_none(),
                    "Expected a unique iFeature list entry"
                );
                Ok(first.map(|(s, _)| s.as_str()))
            }
        }
    }
}

// Inventor must parse the expression, separators and dimensional compatibility.
// Never parse a user expression with a scalar parser or convert via display units.
fn evaluate(uom: &Obj, expression: &str, units: &str) -> Result<(f64, String)> {
    let localized = uom
        .call(
            "GetLocaleCorrectedExpression",
            vec![expression.into(), units.into()],
        )
        .and_then(|v| Ok(BSTR::try_from(&v)?.to_string()))
        .unwrap_or_else(|_| expression.to_owned());
    let raw = uom
        .call(
            "GetValueFromExpression",
            vec![localized.as_str().into(), units.into()],
        )
        .with_context(|| format!("invalid iFeature expression for {units}"))?;
    let value = f64::try_from(&raw).context("invalid iFeature expression")?;
    ensure!(
        value.is_finite(),
        "invalid iFeature expression: nonfinite value"
    );
    Ok((value, localized))
}

fn read(uom: &Obj, dim: &Obj) -> Result<Limits> {
    let default = dim.text("DefaultExpression")?;
    let unit = unit_suffix(&default);
    let (units, rule) = match dim.int("LimitType")? {
        33281 => (unit.unwrap_or("ul").to_owned(), Rule::None),
        33282 => {
            let [lv, lo, ro, rv] = dim.out_strings("LimitRangeExpressions")?;
            let lower = bound_spec(lv, lo, true)?;
            let upper = bound_spec(rv, ro, false)?;
            ensure!(lower.is_some() || upper.is_some(), "Empty iFeature range");
            let units = unit
                .or_else(|| lower.iter().chain(&upper).find_map(|(s, _)| unit_suffix(s)))
                .unwrap_or("ul")
                .to_owned();
            let make = |(expression, operator): (String, String)| -> Result<Bound> {
                let value_db = evaluate(uom, &expression, &units)?.0;
                Ok(Bound {
                    inclusive: operator.ends_with('='),
                    expression,
                    operator,
                    value_db,
                })
            };
            let lower = lower.map(make).transpose()?;
            let upper = upper.map(make).transpose()?;
            if let (Some(l), Some(r)) = (&lower, &upper) {
                ensure!(
                    l.value_db < r.value_db
                        || (l.value_db == r.value_db && l.inclusive && r.inclusive),
                    "Invalid iFeature range order"
                );
            }
            (units, Rule::Range { lower, upper })
        }
        33283 => {
            let count = dim.int("LimitListCount")?;
            ensure!(
                (1..=10_000).contains(&count),
                "Invalid iFeature list length"
            );
            let expressions = (1..=count)
                .map(|i| -> Result<String> {
                    let item = dim.call("LimitListExpressions", vec![i.into()])?;
                    Ok(BSTR::try_from(&item)?.to_string())
                })
                .collect::<Result<Vec<_>>>()?;
            let units = unit
                .or_else(|| expressions.iter().find_map(|s| unit_suffix(s)))
                .unwrap_or("ul")
                .to_owned();
            let values_db = expressions
                .iter()
                .map(|s| Ok(evaluate(uom, s, &units)?.0))
                .collect::<Result<Vec<_>>>()?;
            (
                units,
                Rule::List {
                    expressions,
                    values_db,
                },
            )
        }
        code => bail!("Unsupported iFeature limit type {code}"),
    };
    Ok(Limits { units, rule })
}

pub(super) fn describe(doc: &Obj, dim: &Obj) -> Result<Value> {
    Ok(serde_json::to_value(read(
        &doc.obj("UnitsOfMeasure")?,
        dim,
    )?)?)
}

pub(super) fn placed(doc: &Obj, dim: &Obj, actual: &Obj) -> Result<Value> {
    let uom = doc.obj("UnitsOfMeasure")?;
    let limits = read(&uom, dim)?;
    let units = actual.text("Units")?;
    ensure!(
        !units.trim().is_empty()
            && bool::try_from(&uom.call(
                "CompatibleUnits",
                vec![
                    "1".into(),
                    units.as_str().into(),
                    "1".into(),
                    limits.units.as_str().into()
                ]
            )?)?,
        "Incompatible units for placed iFeature dimension"
    );
    limits.rule.accept(actual.number("Value")?)?;
    Ok(serde_json::to_value(limits)?)
}

pub(super) fn apply(doc: &Obj, dim: &Obj, requested: &str) -> Result<Value> {
    let uom = doc.obj("UnitsOfMeasure")?;
    let limits = read(&uom, dim)?;
    let (value, localized) = evaluate(&uom, requested, &limits.units)?;
    let normalized = limits.rule.accept(value)?.unwrap_or(&localized);
    // The native setter can reject a numerically equivalent spelling of a
    // list member. Pass the one original expression, then verify the result.
    dim.set("Expression", normalized)
        .context("Inventor rejected iFeature dimension")?;
    let loaded = dim.number("Value")?;
    limits.rule.accept(loaded)?;
    ensure!(
        close(loaded, value),
        "iFeature dimension readback differs from requested value"
    );
    Ok(
        json!({"expression":requested,"normalized_expression":normalized,"units":limits.units,
        "value_db":loaded}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn endpoint(v: f64, op: &str) -> Bound {
        Bound {
            expression: format!("{v} rad"),
            operator: op.to_owned(),
            inclusive: op.ends_with('='),
            value_db: v,
        }
    }

    #[test]
    fn missing_operator_disables_stale_value() -> Result<()> {
        assert!(bound_spec("0.500 in".into(), "".into(), false)?.is_none());
        assert!(bound_spec("".into(), ">".into(), true).is_err());
        assert!(bound_spec("0 in".into(), "<".into(), true).is_err());
        assert!(bound_spec("0 in".into(), "=>".into(), false).is_err());
        let range = Rule::Range {
            lower: Some(endpoint(0., ">")),
            upper: None,
        };
        assert!(range.accept(0.).is_err());
        assert!(range.accept(-1.).is_err());
        assert!(range.accept(24.)?.is_none());
        let limits = Limits {
            units: "in".into(),
            rule: range,
        };
        let value = serde_json::to_value(limits)?;
        assert_eq!(value["kind"], "range");
        assert_eq!(value["lower"]["operator"], ">");
        assert_eq!(value["lower"]["inclusive"], false);
        assert!(value["upper"].is_null());
        Ok(())
    }

    #[test]
    fn open_closed_and_one_sided_bounds() -> Result<()> {
        let low = 5_f64.to_radians();
        let high = 85_f64.to_radians();
        for lo in [">", ">="] {
            for hi in ["<", "<="] {
                let range = Rule::Range {
                    lower: Some(endpoint(low, lo)),
                    upper: Some(endpoint(high, hi)),
                };
                assert_eq!(range.accept(low).is_ok(), lo == ">=");
                assert_eq!(range.accept(high).is_ok(), hi == "<=");
                assert!(range.accept(low - 1e-9).is_err());
                assert!(range.accept(high + 1e-9).is_err());
                assert!(range.accept(30_f64.to_radians())?.is_none());
            }
        }
        let upper = Rule::Range {
            lower: None,
            upper: Some(endpoint(1., "<")),
        };
        assert!(upper.accept(-1.)?.is_none());
        assert!(upper.accept(1.).is_err());
        Ok(())
    }

    #[test]
    fn unique_list_spelling_in_database_units() -> Result<()> {
        let original = Rule::List {
            expressions: vec!["0.50 in".into(), "0.62 in".into()],
            values_db: vec![1.27, 1.5748],
        };
        assert_eq!(original.accept(12.7 / 10.)?, Some("0.50 in"));
        assert_eq!(original.accept(25.4 / 20.)?, Some("0.50 in"));
        assert!(original.accept(1.27 + 1e-8).is_err());
        assert!(original.accept(0.55 * 2.54).is_err());
        let duplicate = Rule::List {
            expressions: vec!["0.50 in".into(), "12.7 mm".into()],
            values_db: vec![1.27, 12.7 / 10.],
        };
        assert!(duplicate.accept(1.27).is_err());
        Ok(())
    }

    #[test]
    fn units_and_unrestricted_dimensions() -> Result<()> {
        assert_eq!(unit_suffix("0.500"), None);
        assert_eq!(unit_suffix("0 in"), Some("in"));
        assert_eq!(unit_suffix("-90deg"), Some("deg"));
        assert_eq!(unit_suffix("0,625 mm"), Some("mm"));
        assert_eq!(unit_suffix("(1/2) in"), Some("in"));
        assert!(Rule::None.accept(f64::NAN).is_err());
        assert!(Rule::None.accept(f64::INFINITY).is_err());
        assert!(Rule::None.accept(-100.)?.is_none());
        assert_eq!(
            serde_json::to_value(Limits {
                units: "deg".into(),
                rule: Rule::None
            })?,
            json!({"kind":"none","units":"deg"})
        );
        Ok(())
    }
}
