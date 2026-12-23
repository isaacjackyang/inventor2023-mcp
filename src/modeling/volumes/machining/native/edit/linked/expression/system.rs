//! Length systems for coupled sweep dimensions. Parse the original expression
//! once into the same bounded postfix language as the distance evaluator.
//! The linear form is used for solving only. Verify every native expression.
use super::*;

const MAX: usize = 128;
const RANK_ERROR: &str = "Singular or ill-conditioned sweep system";
const INCONSISTENT: &str = "Inconsistent sweep system";
const MAX_CONDITION: f64 = 1e8;
const ROUNDING: f64 = 64. * f64::EPSILON;

fn length(mm: f64) -> Result<()> {
    ensure!(
        mm.is_finite() && mm > EPS && mm <= 1e6,
        "Sweep driver and distance must be positive lengths within range"
    );
    Ok(())
}

fn indices<'a>(names: impl Iterator<Item = &'a str>) -> Result<BTreeMap<String, usize>> {
    let mut seen = BTreeSet::new();
    let mut result = BTreeMap::new();
    for (i, name) in names.enumerate() {
        ensure!(
            i < MAX && valid_name(name) && seen.insert(name.to_lowercase()),
            "Invalid or repeated sweep driver name"
        );
        result.insert(name.to_owned(), i);
    }
    ensure!(!result.is_empty(), "Missing sweep driver");
    Ok(result)
}

// Only an explicit positive ul literal may scale a length. Distances can
// contain negative coefficients, but never a variable product or divisor.
enum Term {
    Scale(f64),
    Length(Vec<f64>), // driver coefficients followed by the offset in mm
}

fn linear(expr: &Expr, n: usize) -> Result<Vec<f64>> {
    use Term::{Length, Scale};
    let mut stack = Vec::new();
    for &op in &expr.ops {
        let term = match op {
            Op::Read(i) => {
                let mut row = vec![0.; n + 1];
                row[i] = 1.;
                Length(row)
            }
            Op::Push(Quantity(v, 1)) => {
                let mut row = vec![0.; n + 1];
                row[n] = v;
                Length(row)
            }
            Op::Push(Quantity(v, 0)) if v.is_finite() && v > 0. => Scale(v),
            Op::Negate => {
                let Some(Length(mut row)) = stack.pop() else {
                    bail!("Expected a sweep distance")
                };
                row.iter_mut().for_each(|v| *v = -*v);
                Length(row)
            }
            Op::Binary(symbol) => {
                let b = stack.pop().context("Missing right operand")?;
                let a = stack.pop().context("Missing left operand")?;
                match (a, symbol, b) {
                    (Length(mut a), '+' | '-', Length(b)) => {
                        for (x, y) in a.iter_mut().zip(b) {
                            *x += if symbol == '+' { y } else { -y };
                        }
                        Length(a)
                    }
                    (Length(mut row), '*', Scale(k)) | (Scale(k), '*', Length(mut row)) => {
                        row.iter_mut().for_each(|v| *v *= k);
                        Length(row)
                    }
                    (Length(mut row), '/', Scale(k)) => {
                        row.iter_mut().for_each(|v| *v /= k);
                        Length(row)
                    }
                    _ => bail!("Use affine sweep distances and positive ul scales only"),
                }
            }
            _ => bail!("Unsupported operation or unit in sweep system"),
        };
        if let Length(row) = &term {
            ensure!(
                row.iter().all(|x| x.is_finite()),
                "Sweep coefficient overflow"
            );
        }
        stack.push(term);
    }
    let Some(Length(row)) = stack.pop() else {
        bail!("Expected a sweep distance")
    };
    ensure!(
        stack.is_empty() && expr.inputs.iter().all(|&i| row[i] != 0.),
        "Cancelled or missing sweep driver"
    );
    Ok(row)
}

struct Equation {
    expr: Expr,
    row: Vec<f64>,
    offset: f64,
    direct: Option<usize>,
}

impl Equation {
    fn parse(raw: &str, names: &BTreeMap<String, usize>) -> Result<Self> {
        let expr = Expr::parse(raw, names)?;
        let mut row = linear(&expr, names.len())?;
        let offset = row.pop().context("Missing sweep offset")?;
        let mut direct = None;
        // A row in a coupled component can still have just one reader.
        // Preserve the original grammar for these rows, including bare names.
        if expr.inputs.len() == 1 {
            let (name, &i) = names
                .iter()
                .find(|(_, i)| expr.inputs.contains(*i))
                .context("Missing sweep driver")?;
            if raw.trim() == name {
                direct = Some(i);
            } else {
                SweepFormula::parse(raw, name)?;
            }
        }
        Ok(Self {
            expr,
            row,
            offset,
            direct,
        })
    }

    fn value(&self, inputs: &[f64]) -> Result<f64> {
        let mm = self.expr.evaluate(inputs)?;
        length(mm)?;
        let projected = self
            .row
            .iter()
            .zip(inputs)
            .fold(self.offset, |sum, (a, x)| a.mul_add(*x, sum));
        ensure!(
            (projected - mm).abs() < EPS,
            "Sweep expression lost precision"
        );
        if self.expr.inputs.len() == 1 {
            let i = *self.expr.inputs.first().context("Missing sweep driver")?;
            ensure!(
                ((mm - self.offset) / self.row[i] - inputs[i]).abs() < EPS,
                "Sweep formula and measured driver disagree"
            );
        }
        Ok(mm)
    }
}

/// Evaluate a single reader against exactly the dependency set reported by IAM.
pub(in super::super::super) fn system_value(inputs: &[(String, f64)], raw: &str) -> Result<f64> {
    let names = indices(inputs.iter().map(|(name, _)| name.as_str()))?;
    let eq = Equation::parse(raw, &names)?;
    ensure!(
        eq.expr.inputs.len() == names.len(),
        "Unexpected sweep input set"
    );
    let values = inputs.iter().map(|&(_, v)| v).collect::<Vec<_>>();
    for &v in &values {
        length(v)?;
    }
    eq.value(&values)
}

// Complete pivoting selects independent rows from a rectangular matrix.
// Carry an identity block through elimination to estimate the infinity-norm
// condition number of the chosen basis without forming normal equations.
fn solve(equations: &[Equation], targets: &[f64], n: usize) -> Result<Vec<f64>> {
    let m = equations.len();
    let mut order = (0..n).collect::<Vec<_>>();
    let mut matrix = Vec::with_capacity(m);
    let mut norm = 0_f64;
    for (i, eq) in equations.iter().enumerate() {
        norm = norm.max(eq.row.iter().map(|x| x.abs()).sum());
        let mut row = eq.row.clone();
        row.push(targets[i] - eq.offset);
        row.resize(n + 1 + m, 0.);
        row[n + 1 + i] = 1.;
        matrix.push(row);
    }
    for k in 0..n {
        let (mut pi, mut pj, mut peak) = (k, k, 0.);
        for (i, row) in matrix.iter().enumerate().skip(k) {
            for (j, &v) in row[..n].iter().enumerate().skip(k) {
                if v.abs() > peak {
                    (pi, pj, peak) = (i, j, v.abs());
                }
            }
        }
        ensure!(
            peak.is_finite() && peak > norm / MAX_CONDITION,
            "{RANK_ERROR}"
        );
        matrix.swap(k, pi);
        order.swap(k, pj);
        for row in &mut matrix {
            row.swap(k, pj);
        }
        let divisor = matrix[k][k];
        for v in &mut matrix[k][k..] {
            *v /= divisor;
        }
        let pivot = matrix[k].clone();
        for (i, row) in matrix.iter_mut().enumerate() {
            let factor = row[k];
            if i != k && factor != 0. {
                for (v, p) in row[k..].iter_mut().zip(&pivot[k..]) {
                    *v = (-factor).mul_add(*p, *v);
                }
            }
        }
    }
    let mut values = vec![0.; n];
    for (i, row) in order.into_iter().zip(&matrix) {
        let inverse_norm: f64 = row[n + 1..].iter().map(|v| v.abs()).sum();
        ensure!(norm * inverse_norm <= MAX_CONDITION, "{RANK_ERROR}");
        values[i] = row[n];
    }
    Ok(values)
}

/// Solve one coupled component. Return millimetres in the caller's name order.
/// Additional equations must agree with the solution, never average conflicts.
pub(in super::super::super) fn sweep_system(
    names: &[String],
    goals: &[(&str, f64)],
) -> Result<Vec<f64>> {
    let n = names.len();
    ensure!(
        (2..=MAX).contains(&n) && goals.len() <= MAX,
        "Invalid sweep system size"
    );
    ensure!(goals.len() >= n, "Underdetermined sweep system");
    let map = indices(names.iter().map(String::as_str))?;
    let mut equations = Vec::with_capacity(goals.len());
    let mut targets = Vec::with_capacity(goals.len());
    let mut anchors = BTreeMap::new();
    let mut repeated = BTreeMap::new();
    for &(raw, mm) in goals {
        length(mm)?;
        let eq = Equation::parse(raw, &map)?;
        let spelling = raw.split_whitespace().collect::<String>();
        ensure!(
            repeated.insert(spelling, mm).is_none_or(|old| old == mm),
            "{INCONSISTENT}"
        );
        if let Some(i) = eq.direct {
            anchors.insert(i, mm);
        }
        equations.push(eq);
        targets.push(mm);
    }
    let mut values = solve(&equations, &targets, n)?;
    // Keep approved direct references bit-exact, even if elimination chose
    // a different row. Re-check all formulas after restoring the anchors.
    for (i, mm) in anchors {
        values[i] = mm;
    }
    for &mm in &values {
        length(mm)?;
    }
    for (eq, target) in equations.iter().zip(targets) {
        let actual = eq.value(&values)?;
        ensure!(
            (target - actual).abs() <= ROUNDING * target,
            "{INCONSISTENT}"
        );
    }
    Ok(values)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SUM: &str = "SpanRail + TrimRail";
    const DIFFERENCE: &str = "SpanRail - TrimRail";

    fn names() -> [String; 2] {
        ["SpanRail".into(), "TrimRail".into()]
    }

    fn check_error(goals: &[(&str, f64)], reason: &str) {
        let error = sweep_system(&names(), goals).unwrap_err();
        assert!(error.to_string().contains(reason), "{goals:?}: {error}");
    }

    #[test]
    fn span_and_trim_round_trip_in_requested_order() -> Result<()> {
        let mut drivers = names();
        for (sum, diff, span, trim) in [(10., 6., 8., 2.), (13., 7., 10., 3.), (10., 6., 8., 2.)] {
            let goals = [(SUM, sum), (DIFFERENCE, diff)];
            assert_eq!(sweep_system(&drivers, &goals)?, [span, trim]);
            drivers.reverse();
            assert_eq!(sweep_system(&drivers, &goals)?, [trim, span]);
            let inputs = [(drivers[0].clone(), trim), (drivers[1].clone(), span)];
            assert_eq!(system_value(&inputs, SUM)?, sum);
            assert_eq!(system_value(&inputs, DIFFERENCE)?, diff);
            drivers.reverse();
        }
        Ok(())
    }

    #[test]
    fn additional_readers_and_direct_anchors_must_all_agree() -> Result<()> {
        let goals = [
            ("2 ul * (SpanRail + TrimRail) - 0,2 cm", 24.),
            ("1 in + (SpanRail - TrimRail) / 2 ul", 28.9),
            ("TrimRail", 3.),
            ("SpanRail / 2 ul", 5.),
        ];
        assert_eq!(sweep_system(&names(), &goals)?, [10., 3.]);
        let mut inconsistent = goals;
        inconsistent[3].1 += 1e-10;
        check_error(&inconsistent, INCONSISTENT);
        let mut anchored = [(SUM, 0.3), ("SpanRail", 0.1), ("TrimRail", 0.2)];
        assert_eq!(sweep_system(&names(), &anchored)?, [0.1, 0.2]);
        anchored.reverse();
        assert_eq!(sweep_system(&names(), &anchored)?, [0.1, 0.2]);
        check_error(
            &[(SUM, 10.), ("TrimRail", 2.), (" TrimRail ", 2. + 1e-15)],
            INCONSISTENT,
        );
        check_error(
            &[
                (SUM, 10.),
                (DIFFERENCE, 6.),
                ("SpanRail+TrimRail", 10. + 2e-15),
            ],
            INCONSISTENT,
        );
        Ok(())
    }

    #[test]
    fn a_dependent_leading_pair_can_be_completed_by_later_rows() -> Result<()> {
        let drivers = ["A".into(), "B".into(), "C".into()];
        let mut goals = [
            ("A + B", 13.),
            ("2 ul * (A + B)", 26.),
            ("A - B + C", 9.),
            ("B + C * 2 ul", 7.),
            ("A + C", 12.),
        ];
        for _ in 0..goals.len() {
            let solved = sweep_system(&drivers, &goals)?;
            for (value, expected) in solved.into_iter().zip([10., 3., 2.]) {
                assert!((value - expected).abs() < 1e-12);
            }
            goals.rotate_left(1);
        }
        Ok(())
    }

    #[test]
    fn reject_missing_rank_poor_condition_and_nonpositive_drivers() {
        check_error(&[(SUM, 10.)], "Underdetermined");
        check_error(
            &[(SUM, 10.), ("2 ul * (SpanRail + TrimRail)", 20.)],
            RANK_ERROR,
        );
        check_error(&[("SpanRail", 8.), ("SpanRail + 2 mm", 10.)], RANK_ERROR);
        check_error(
            &[(SUM, 10.), ("SpanRail + 1.000000000001 ul * TrimRail", 10.)],
            RANK_ERROR,
        );
        for diff in [10., 12.] {
            check_error(&[(SUM, 10.), (DIFFERENCE, diff)], "positive lengths");
        }
        for bad in [0., -1., EPS, f64::INFINITY, f64::NAN, 1e6 + 1.] {
            check_error(&[(SUM, bad), (DIFFERENCE, 6.)], "positive lengths");
            assert!(system_value(&[("A".into(), bad), ("B".into(), 1.)], "A+B").is_err());
        }
        check_error(
            &[("SpanRail / 2 ul", 600_000.), (DIFFERENCE, 100.)],
            "positive lengths",
        );
    }

    #[test]
    fn exact_inputs_and_single_driver_grammar_are_preserved() -> Result<()> {
        let pair = [("長度".to_owned(), 8.), ("Trim".to_owned(), 2.)];
        assert_eq!(system_value(&pair, "長度 - Trim + 1 公釐")?, 7.);
        assert_eq!(system_value(&pair, "-Trim + 長度")?, 6.);
        assert_eq!(system_value(&pair[..1], " 長度 ")?, 8.);
        assert_eq!(system_value(&pair[..1], "長度 * 2 ul")?, 16.);
        for raw in [
            "長度",
            "長度 + trim",
            "長度 + Trim1",
            "長度 + Trim - Trim",
            "2 mm",
        ] {
            assert!(system_value(&pair, raw).is_err(), "{raw}");
        }
        for raw in ["長度 + 長度", "10 mm - 長度", "長度 * (1 ul + 1 ul)"] {
            assert!(system_value(&pair[..1], raw).is_err(), "{raw}");
        }
        for other in ["A", "a", "1st", "A-B", ""] {
            assert!(system_value(&[("A".into(), 1.), (other.into(), 2.)], "A+a").is_err());
        }
        assert!(system_value(&[], "A").is_err());
        assert!(sweep_system(&["A".into()], &[("A", 3.)]).is_err());
        assert!(sweep_system(&names(), &[(SUM, 10.), ("12 mm - TrimRail", 8.)]).is_err());
        Ok(())
    }

    #[test]
    fn reject_products_incompatible_units_and_masked_precision_loss() {
        let pair = [("A".into(), 8.), ("B".into(), 2.)];
        for raw in [
            "A*B / 2 mm",
            "A/(B / 2 mm)",
            "(A + B)^1 ul",
            "abs(A-B)",
            "sqrt(A*B)",
            "maxof(A;B)",
            "(A + B) * 2 mm",
            "A+B+1",
            "A + B + 1 ul",
            "A + B + 1 deg",
            "(A+B) / 0 ul",
            "A + B * -1 ul",
            "(A+B) / 2",
            "A * 1e300 ul * 1e100 ul + B",
            "A*1e-300 ul / 1e100 ul + B",
            "A + B + 1e400 mm",
            "A + 1e20 mm - 1e20 mm + B",
        ] {
            assert!(system_value(&pair, raw).is_err(), "{raw}");
        }
        // The collected coefficients are identical to SUM, the original
        // postfix expression loses the span before it adds the trim.
        assert!(
            sweep_system(
                &names(),
                &[
                    ("SpanRail + 1e20 mm - 1e20 mm + TrimRail", 10.),
                    (DIFFERENCE, 6.),
                ]
            )
            .is_err()
        );
    }

    #[test]
    fn system_bounds_apply_to_both_columns_and_rows() -> Result<()> {
        let mut drivers = (0..MAX).map(|i| format!("P{i}")).collect::<Vec<_>>();
        let mut texts = vec!["P0".to_owned()];
        texts.extend(drivers.iter().skip(1).map(|name| format!("P0 + {name}")));
        let mut goals = texts
            .iter()
            .enumerate()
            .map(|(i, raw)| (raw.as_str(), if i == 0 { 1. } else { (i + 2) as f64 }))
            .collect::<Vec<_>>();
        let result = sweep_system(&drivers, &goals)?;
        assert_eq!(result.len(), MAX);
        assert!(
            result
                .iter()
                .enumerate()
                .all(|(i, &mm)| mm == (i + 1) as f64)
        );
        goals.push(("P0", 1.));
        assert!(sweep_system(&drivers, &goals).is_err());
        drivers.push("P128".into());
        assert!(sweep_system(&drivers, &goals[..MAX]).is_err());
        Ok(())
    }
}
