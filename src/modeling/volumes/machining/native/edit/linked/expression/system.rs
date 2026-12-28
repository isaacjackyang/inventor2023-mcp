//! Length systems for coupled sweep dimensions. Invert monotone one-input
//! quadratics first. Additional rows may supply independent weighted sums
//! of squared lengths. Always verify all original native expressions.
use super::*;
mod squared;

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
    squared: Option<bool>,
    polynomial: Option<(usize, SweepFormula)>,
}

impl Equation {
    fn parse(raw: &str, names: &BTreeMap<String, usize>) -> Result<Self> {
        let expr = Expr::parse(raw, names)?;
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
                let formula = SweepFormula::parse(raw, name)?;
                if matches!(formula.inverse, Inverse::Polynomial(_)) {
                    // Replace just this row by x_i = inverse(target). Keep
                    // the original expression for the final residual check.
                    let mut row = vec![0.; names.len()];
                    row[i] = 1.;
                    return Ok(Self {
                        expr,
                        row,
                        offset: 0.,
                        direct: None,
                        squared: None,
                        polynomial: Some((i, formula)),
                    });
                }
            }
        }
        if expr.inputs.len() > 1
            && let Some((row, offset, root)) = squared::coefficients(&expr, names.len())
        {
            return Ok(Self {
                expr,
                row,
                offset,
                direct: None,
                polynomial: None,
                squared: Some(root),
            });
        }
        let mut row = linear(&expr, names.len())?;
        let offset = row.pop().context("Missing sweep offset")?;
        Ok(Self {
            expr,
            row,
            offset,
            direct,
            polynomial: None,
            squared: None,
        })
    }

    fn value(&self, inputs: &[f64]) -> Result<f64> {
        let mm = self.expr.evaluate(inputs)?;
        length(mm)?;
        if let Some((i, formula)) = &self.polynomial {
            formula.verify(inputs[*i], mm)?;
            return Ok(mm);
        }
        if let Some(root) = self.squared {
            let q = self
                .row
                .iter()
                .zip(inputs)
                .fold(self.offset, |s, (k, x)| k.mul_add(x * x, s));
            let actual = if root { q.sqrt() } else { q };
            ensure!(
                (actual - mm).abs() < EPS,
                "Square sum evaluation lost precision"
            );
            return Ok(mm);
        }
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

// For x,y>0 and positive a,b the line a*x-b*y=c has positive
// slope. Its distance to the origin increases strictly in the positive
// quadrant. Swap axes when c is negative. Compute the smaller component
// using the conjugate so near-tangency does not subtract two close roots.
fn solve_diagonal(
    equations: &[Equation],
    targets: &[f64],
    radius: f64,
    axes: [f64; 2],
) -> Result<Vec<f64>> {
    for (eq, &goal) in equations.iter().zip(targets) {
        if eq.squared.is_some() {
            continue;
        }
        let [mut a, mut b] = [eq.row[0] / axes[0], -eq.row[1] / axes[1]];
        if a == 0. || b == 0. || a.is_sign_positive() != b.is_sign_positive() {
            continue;
        }
        let mut c = goal - eq.offset;
        if a < 0. {
            a = -a;
            b = -b;
            c = -c;
        }
        let swap = c < 0.;
        if swap {
            std::mem::swap(&mut a, &mut b);
            c = -c;
        }
        let norm = a.hypot(b);
        ensure!(
            norm.is_finite() && norm > 1. / MAX_CONDITION && norm <= MAX_CONDITION,
            "{RANK_ERROR}"
        );
        a /= norm;
        b /= norm;
        c /= norm;
        ensure!(
            c.is_finite() && c < a * radius,
            "Hypotenuse and difference require a positive pair"
        );
        let projection = ((radius - c) * (radius + c)).sqrt();
        ensure!(projection > radius / MAX_CONDITION, "{RANK_ERROR}");
        let y = ((a * radius - c) * (a * radius + c)) / (a * projection + b * c);
        let x = (c + b * y) / a;
        length(x)?;
        length(y)?;
        return Ok(if swap { vec![y, x] } else { vec![x, y] });
    }
    bail!("A diagonal requires a signed difference between both drivers")
}

// Complete pivoting selects independent rows from a rectangular matrix.
// Carry an identity block through elimination to estimate the infinity-norm
// condition number of the chosen basis without forming normal equations.
fn solve(rows: Vec<(Vec<f64>, f64)>, n: usize) -> Result<Vec<f64>> {
    let m = rows.len();
    ensure!(m >= n, "{RANK_ERROR}");
    let mut order = (0..n).collect::<Vec<_>>();
    let mut matrix = Vec::with_capacity(m);
    let mut norm = 0_f64;
    for (i, (mut row, rhs)) in rows.into_iter().enumerate() {
        norm = norm.max(row.iter().map(|x| x.abs()).sum());
        row.push(rhs);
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
    let mut anchors = BTreeMap::<usize, Vec<_>>::new();
    let mut repeated = BTreeMap::new();
    for &(raw, mm) in goals {
        length(mm)?;
        let eq = Equation::parse(raw, &map)?;
        let spelling = raw.split_whitespace().collect::<String>();
        ensure!(
            repeated.insert(spelling, mm).is_none_or(|old| old == mm),
            "{INCONSISTENT}"
        );
        let target = if let Some((i, formula)) = &eq.polynomial {
            anchors.entry(*i).or_default().push((Some(raw), mm));
            formula.solve(mm)?
        } else {
            if let Some(i) = eq.direct {
                anchors.entry(i).or_default().push((None, mm));
            }
            mm
        };
        equations.push(eq);
        targets.push(target);
    }
    let mut values = if equations.iter().any(|e| e.squared.is_some()) {
        squared::solve_lengths(&equations, &targets, n)?
    } else {
        let rows = equations
            .iter()
            .zip(&targets)
            .map(|(eq, t)| (eq.row.clone(), t - eq.offset))
            .collect();
        solve(rows, n)?
    };
    // Keep direct references bit-exact. Independent inverses for the same
    // driver must agree, even if elimination chose a different row.
    for (i, readers) in anchors {
        values[i] = sweep_goals(&names[i], readers)?;
    }
    for &mm in &values {
        length(mm)?;
    }
    for (eq, &(_, target)) in equations.iter().zip(goals) {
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

    #[test]
    fn two_driver_diagonal_is_unique_only_with_checked_difference() -> Result<()> {
        let diag = "sqrt(SpanRail * SpanRail + TrimRail * TrimRail)";
        let diff = "SpanRail - TrimRail + 5 mm";
        for (x, y, r, d) in [
            (4., 3., 5., 6.),
            (8., 6., 10., 7.),
            (3., 4., 5., 4.),
            (6., 8., 10., 3.),
        ] {
            let mut pair = names();
            for _ in 0..2 {
                let vals = sweep_system(&pair, &[(diag, r), (diff, d)])?;
                let idx = usize::from(pair[0] == "TrimRail");
                assert!((vals[idx] - x).abs() < 1e-10 && (vals[1 - idx] - y).abs() < 1e-10);
                assert_eq!(vals, sweep_system(&pair, &[(diff, d), (diag, r)])?);
                pair.reverse();
            }
        }
        let pair = [("SpanRail".to_owned(), 4.), ("TrimRail".to_owned(), 3.)];
        assert_eq!(system_value(&pair, diag)?, 5.);
        for (other, d) in [(SUM, 7.), (diff, 10.), (diff, 11.), (diag, 5.)] {
            assert!(sweep_system(&names(), &[(diag, 5.), (other, d)]).is_err());
        }
        assert!(sweep_system(&names(), &[(diag, 5.), (diff, 6.), (SUM, 8.)]).is_err());
        Ok(())
    }

    #[test]
    fn nonlinear_readers_anchor_a_coupled_component() -> Result<()> {
        let curve = "SpanRail * SpanRail / 8 mm + 3 mm";
        let diag = "sqrt(TrimRail * TrimRail + 3 mm * 3 mm)";
        let mut goals = [
            (SUM, 12.),
            (curve, 11.),
            (diag, 5.),
            (DIFFERENCE, 4.),
            ("SpanRail", 8.),
        ];
        for _ in 0..goals.len() {
            assert_eq!(sweep_system(&names(), &goals)?, [8., 4.]);
            goals.rotate_left(1);
        }
        assert_eq!(
            sweep_system(&names(), &[(SUM, 12.), (curve, 11.)])?,
            [8., 4.]
        );
        assert_eq!(sweep_system(&names(), &[(SUM, 12.), (diag, 5.)])?, [8., 4.]);
        assert_eq!(system_value(&[("SpanRail".into(), 8.)], curve)?, 11.);
        for pair in [
            [(SUM, 8.), (curve, 11.)],
            [(SUM, 12.), (curve, 3.)],
            [(SUM, 12.), ("(SpanRail - 1 mm)^2 ul / 1 mm", 4.)],
            [(SUM, 12.), ("SpanRail * TrimRail / 8 mm", 4.)],
            [(curve, 11.), ("SpanRail", 8.)],
        ] {
            assert!(sweep_system(&names(), &pair).is_err());
        }
        goals[4].1 = 7.;
        assert!(sweep_system(&names(), &goals).is_err());
        goals[4].1 = 8.;
        goals[0].1 = 12.01;
        assert!(sweep_system(&names(), &goals).is_err());
        Ok(())
    }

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
