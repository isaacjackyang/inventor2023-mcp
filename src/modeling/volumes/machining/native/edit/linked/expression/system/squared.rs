//! Reduce coupled square sums in length units to a system in x_i².
//! Every coefficient is strictly positive on its declared support, every
//! x_i must be positive, and the original expressions are checked again.
use super::*;

enum Term {
    Constant(f64, i32),
    Var(usize, f64),
    Form(Vec<f64>, f64, i32),
}
impl Term {
    fn scale(self, b: f64, d: i32) -> Option<Self> {
        use Term::*;
        match self {
            Constant(a, k) if (0..=2).contains(&(d + k)) => Some(Constant(a * b, k + d)),
            Var(i, a) if d == 0 && b > 0. => Some(Var(i, a * b)),
            Form(mut v, c, k) if (1..=2).contains(&(d + k)) && b > 0. => {
                for x in &mut v {
                    *x *= b;
                }
                Some(Form(v, c * b, k + d))
            }
            _ => None,
        }
    }
}
pub(super) fn coefficients(expr: &Expr, n: usize) -> Option<(Vec<f64>, f64, bool)> {
    use Term::*;
    let root = matches!(expr.ops.last(), Some(Op::Sqrt));
    let mut stack = Vec::new();
    for &op in &expr.ops[..expr.ops.len() - usize::from(root)] {
        let item = match op {
            Op::Read(i) => Var(i, 1.),
            Op::Push(Quantity(a, k)) if a >= 0. && a.is_finite() => Constant(a, k),
            Op::Binary(symbol) => {
                let b = stack.pop()?;
                let a = stack.pop()?;
                match (a, symbol, b) {
                    (Var(i, x), '*', Var(j, y)) if i == j => {
                        let mut row = vec![0.; n];
                        row[i] = x * y;
                        Form(row, 0., 2)
                    }
                    (Var(i, x), '^', Constant(2., 0)) => {
                        let mut row = vec![0.; n];
                        row[i] = x * x;
                        Form(row, 0., 2)
                    }
                    (a, '*', Constant(x, k)) | (Constant(x, k), '*', a) => a.scale(x, k)?,
                    (a, '/', Constant(x, k)) if x > 0. => a.scale(1. / x, -k)?,
                    (Form(mut v, a, k), '+', Form(w, b, l)) if k == l => {
                        for (x, y) in v.iter_mut().zip(w) {
                            *x += y;
                        }
                        Form(v, a + b, k)
                    }
                    (Form(v, a, k), '+', Constant(b, l)) | (Constant(b, l), '+', Form(v, a, k))
                        if k == l =>
                    {
                        Form(v, a + b, k)
                    }
                    _ => return None,
                }
            }
            _ => return None,
        };
        stack.push(item);
    }
    let Form(row, offset, dimension) = stack.pop()? else {
        return None;
    };
    if !stack.is_empty()
        || dimension != if root { 2 } else { 1 }
        || !offset.is_finite()
        || !expr
            .inputs
            .iter()
            .all(|&i| row[i].is_finite() && row[i] > 0.)
    {
        return None;
    }
    Some((row, offset, root))
}

pub(super) fn solve_lengths(equations: &[Equation], targets: &[f64], n: usize) -> Result<Vec<f64>> {
    let mut rows = Vec::new();
    for (eq, &target) in equations.iter().zip(targets) {
        if let Some(root) = eq.squared {
            let rhs = if root { target * target } else { target };
            ensure!(rhs > eq.offset, "Invalid sweep square sum target");
            rows.push((eq.row.clone(), rhs - eq.offset));
        } else if eq.expr.inputs.len() == 1 {
            let i = eq.expr.inputs.first().context("Missing square anchor")?;
            let x = (target - eq.offset) / eq.row[*i];
            length(x)?;
            let mut row = vec![0.; n];
            row[*i] = 1.;
            rows.push((row, x * x));
        }
    }
    // Signed linear combinations are checked as additional constraints.
    // Do not pick one of two positive solutions for a norm plus a sum.
    if rows.len() >= n
        && let Ok(squares) = solve(rows, n)
    {
        let mut out = Vec::with_capacity(n);
        for v in squares {
            let x = v.sqrt();
            length(x)?;
            out.push(x);
        }
        return Ok(out);
    }
    // A positive ellipse and a signed difference give one possible
    // solution. Scale its axes to a circle before the existing solve.
    ensure!(n == 2, "{RANK_ERROR}");
    let (i, eq) = equations
        .iter()
        .enumerate()
        .find(|(_, eq)| eq.squared.is_some())
        .context("Missing squared distance")?;
    let rhs = if eq.squared == Some(true) {
        targets[i] * targets[i]
    } else {
        targets[i]
    };
    let axes = [eq.row[0].sqrt(), eq.row[1].sqrt()];
    let radius = (rhs - eq.offset).sqrt();
    ensure!(
        radius.is_finite()
            && radius > 0.
            && axes
                .iter()
                .all(|&x| (1. / MAX_CONDITION..=MAX_CONDITION).contains(&x)),
        "{RANK_ERROR}"
    );
    let solved = solve_diagonal(equations, targets, radius, axes)?;
    Ok(vec![solved[0] / axes[0], solved[1] / axes[1]])
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn two_nonlinear_rows_and_permutations() -> Result<()> {
        let mut ids = ["A".into(), "B".into()];
        let mut goals = [
            ("sqrt(A*A+B*B)", 10.),
            ("(3 ul*A*A + B*B) / 38 mm + 4.5 mm", 10.5),
        ];
        for _ in 0..2 {
            for _ in 0..2 {
                let solved = sweep_system(&ids, &goals)?;
                let i = usize::from(ids[0] == "B");
                assert!((solved[i] - 8.).abs() < 1e-11 && (solved[1 - i] - 6.).abs() < 1e-11);
                goals.reverse();
            }
            ids.reverse();
        }
        let ids = ["A".into(), "B".into(), "C".into()];
        let goals = [
            ("sqrt(A*A+B*B)", 5.),
            ("sqrt(B*B+C*C)", 5.),
            ("sqrt(A^2 ul+C*C)", 18_f64.sqrt()),
            ("B+C", 7.),
        ];
        let result = sweep_system(&ids, &goals)?;
        for (a, b) in result.iter().zip([3., 4., 3.]) {
            assert!((a - b).abs() < 1e-11);
        }
        assert!(sweep_system(&ids, &goals[..2]).is_err());
        Ok(())
    }
    #[test]
    fn anchors_ellipses_and_inconsistent_targets() -> Result<()> {
        let ids = ["A".into(), "B".into()];
        let goal = ("sqrt(A*A + 4 ul*B*B + 8 mm * 8 mm)", 116_f64.sqrt());
        for other in [("A", 4.), ("A-B+5 mm", 6.), ("B*B / 3 mm", 3.)] {
            let result = sweep_system(&ids, &[goal, other])?;
            assert!((result[0] - 4.).abs() < 1e-11 && (result[1] - 3.).abs() < 1e-11);
        }
        for other in [
            ("sqrt(A*A+4 ul*B*B)", 2.),
            ("A+B", 7.),
            ("A", 12.),
            ("sqrt(A*B)", 2.),
            ("sqrt(A*A+B*B)", 2.),
        ] {
            assert!(sweep_system(&ids, &[goal, other]).is_err());
        }
        Ok(())
    }
}
