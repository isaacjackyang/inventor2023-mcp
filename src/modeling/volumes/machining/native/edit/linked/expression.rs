//! Length expressions are evaluated locally. Never execute input in Inventor.
//! A parsed expression is a bounded postfix program. The integer dimension
//! tracks powers of mm, so e.g. sqrt(d1*d1+d2*d2) produces a length.
use super::*;
mod quadratic;
mod system;
pub(in super::super) use system::{sweep_system, system_value};

#[derive(Clone, Copy)]
struct Quantity(f64, i32);
#[derive(Clone, Copy)]
enum Op {
    Read(usize),
    Push(Quantity),
    Binary(char),
    Negate,
    Sqrt,
    Abs,
    Min,
    Max,
}
pub(in super::super) struct Expr {
    ops: Vec<Op>,
    pub inputs: BTreeSet<usize>,
}
impl Expr {
    pub fn parse(source: &str, names: &BTreeMap<String, usize>) -> Result<Self> {
        ensure!(
            !source.is_empty() && source.len() <= 1024,
            "Invalid expression length"
        );
        let mut parser = Parser {
            rest: source,
            names,
            expr: Self {
                ops: vec![],
                inputs: BTreeSet::new(),
            },
        };
        parser.sum(0)?;
        ensure!(
            parser.rest.trim().is_empty(),
            "Unrecognized expression suffix"
        );
        ensure!(
            !parser.expr.inputs.is_empty(),
            "Follower requires a named driving dimension"
        );
        Ok(parser.expr)
    }
    pub fn evaluate(&self, values: &[f64]) -> Result<f64> {
        let mut stack = Vec::new();
        for &op in &self.ops {
            let mut pop = || stack.pop().context("Incomplete expression");
            let q = match op {
                Op::Read(id) => Quantity(values[id], 1),
                Op::Push(q) => q,
                Op::Negate | Op::Abs | Op::Sqrt => {
                    let Quantity(v, d) = pop()?;
                    match op {
                        Op::Negate => Quantity(-v, d),
                        Op::Abs => Quantity(v.abs(), d),
                        _ => {
                            ensure!(d % 2 == 0 && v >= 0., "Invalid square root");
                            Quantity(v.sqrt(), d / 2)
                        }
                    }
                }
                _ => {
                    let Quantity(b, j) = pop()?;
                    let Quantity(a, i) = pop()?;
                    match op {
                        Op::Binary('*') => Quantity(a * b, i + j),
                        Op::Binary('/') => {
                            ensure!(b != 0., "Zero divisor");
                            Quantity(a / b, i - j)
                        }
                        Op::Binary('^') => {
                            ensure!(
                                j == 0 && b.fract() == 0. && b.abs() <= 8. && (a != 0. || b > 0.),
                                "Expected a small unitless integer power"
                            );
                            Quantity(a.powi(b as i32), i * b as i32)
                        }
                        _ => {
                            ensure!(i == j, "Mismatched expression units");
                            let value = match op {
                                Op::Min => a.min(b),
                                Op::Max => a.max(b),
                                Op::Binary('+') => a + b,
                                Op::Binary('-') => a - b,
                                _ => bail!("Unknown operator"),
                            };
                            Quantity(value, i)
                        }
                    }
                }
            };
            ensure!(q.0.is_finite() && q.1.abs() <= 16, "Expression overflow");
            stack.push(q);
        }
        ensure!(
            stack.len() == 1 && stack[0].1 == 1,
            "Expected a distance expression"
        );
        Ok(stack[0].0)
    }
}

// Invert only reviewed monotone expressions. Check the original expression
// in its original evaluation order before using an inferred driver.
struct SweepFormula {
    expr: Expr,
    inverse: Inverse,
}
enum Inverse {
    Affine { slope: f64, offset_mm: f64 },
    Polynomial(quadratic::Quadratic),
}

impl SweepFormula {
    fn parse(expression: &str, user: &str) -> Result<Self> {
        ensure!(valid_name(user), "Invalid sweep driver name");
        let expr = Expr::parse(expression, &BTreeMap::from([(user.to_owned(), 0)]))?;
        let uses = expr
            .ops
            .iter()
            .filter(|op| matches!(op, Op::Read(0)))
            .count();
        if matches!(expr.ops.last(), Some(Op::Sqrt))
            || uses > 1
            || expr.ops.iter().any(|op| matches!(op, Op::Binary('^')))
        {
            let inverse = Inverse::Polynomial(quadratic::Quadratic::parse(&expr.ops)?);
            return Ok(Self { expr, inverse });
        }
        ensure!(
            expr.ops.len() >= 3 && uses == 1,
            "Expected a formula with one use of the sweep driver"
        );
        // A bare user reference remains on the direct dependency path.
        // Each operation must pair the dependent distance with one literal.
        enum Term {
            Literal(Quantity),
            Distance(f64, f64),
        }
        let mut stack = Vec::new();
        for &op in &expr.ops {
            let term = match op {
                Op::Read(0) => Term::Distance(1., 0.),
                Op::Push(q) if q.0.is_finite() => Term::Literal(q),
                Op::Binary(symbol) => {
                    let rhs = stack.pop().context("Missing right operand")?;
                    let lhs = stack.pop().context("Missing left operand")?;
                    let (a, b) = match (lhs, symbol, rhs) {
                        (Term::Distance(a, b), '+', Term::Literal(Quantity(n, 1)))
                        | (Term::Literal(Quantity(n, 1)), '+', Term::Distance(a, b)) => (a, b + n),
                        (Term::Distance(a, b), '-', Term::Literal(Quantity(n, 1))) => (a, b - n),
                        (Term::Distance(a, b), '*', Term::Literal(Quantity(n, 0)))
                        | (Term::Literal(Quantity(n, 0)), '*', Term::Distance(a, b))
                            if n > 0. =>
                        {
                            (a * n, b * n)
                        }
                        (Term::Distance(a, b), '/', Term::Literal(Quantity(n, 0))) if n > 0. => {
                            (a / n, b / n)
                        }
                        _ => bail!(
                            "Use only length offsets and positive ul scales on the sweep driver"
                        ),
                    };
                    ensure!(
                        a.is_finite() && a > 0. && b.is_finite(),
                        "Invalid sweep formula coefficients"
                    );
                    Term::Distance(a, b)
                }
                _ => bail!("Unsupported operation in sweep formula"),
            };
            stack.push(term);
        }
        let [Term::Distance(slope, offset_mm)] = stack.as_slice() else {
            bail!("Expected a sweep length formula")
        };
        Ok(Self {
            expr,
            inverse: Inverse::Affine {
                slope: *slope,
                offset_mm: *offset_mm,
            },
        })
    }

    fn solve(&self, target_mm: f64) -> Result<f64> {
        let user_mm = match self.inverse {
            Inverse::Affine { slope, offset_mm } => (target_mm - offset_mm) / slope,
            Inverse::Polynomial(p) => p.solve(target_mm)?,
        };
        self.check(user_mm, target_mm)?;
        Ok(user_mm)
    }

    fn check(&self, user_mm: f64, distance_mm: f64) -> Result<()> {
        ensure!(
            [user_mm, distance_mm]
                .into_iter()
                .all(|v| v.is_finite() && v > EPS && v <= 1e6),
            "Sweep driver and distance must be positive lengths within range"
        );
        ensure!(
            (self.expr.evaluate(&[user_mm])? - distance_mm).abs() < EPS,
            "Sweep formula and measured length disagree"
        );
        Ok(())
    }

    fn verify(&self, user_mm: f64, distance_mm: f64) -> Result<()> {
        self.check(user_mm, distance_mm)?;
        ensure!(
            (self.solve(distance_mm)? - user_mm).abs() < EPS,
            "Sweep formula and measured driver disagree"
        );
        Ok(())
    }
}

/// Resolve one user parameter across the selected lengths and radii. A direct
/// reference fixes the exact literal. Otherwise choose the inverse with the
/// smallest worst forward error across every reader. Evaluating the original
/// expression is essential when a large offset causes cancellation.
pub(in super::super) fn sweep_goals<'a>(
    user: &str,
    goals: impl IntoIterator<Item = (Option<&'a str>, f64)>,
) -> Result<f64> {
    const ROUNDING: f64 = 16. * f64::EPSILON;
    let mut anchor = None;
    let mut roots = Vec::new();
    let mut formulas = Vec::new();
    let mut repeated = BTreeMap::new();
    for (raw, goal) in goals {
        ensure!(
            goal.is_finite() && goal > 0. && roots.len() < 128,
            "Invalid sweep goal"
        );
        let root = if let Some(expression) = raw {
            let formula = SweepFormula::parse(expression, user)?;
            let root = formula.solve(goal)?;
            let spelling = expression.split_whitespace().collect::<String>();
            ensure!(
                repeated
                    .insert(spelling, goal)
                    .is_none_or(|old| old == goal),
                "Shared sweep length requires equal targets for identical expressions"
            );
            formulas.push((formula, goal));
            root
        } else {
            ensure!(
                anchor.replace(goal).is_none_or(|other| other == goal),
                "Shared sweep length requires the same target for every direct reference"
            );
            goal
        };
        roots.push(root);
    }
    ensure!(!roots.is_empty(), "Missing sweep length readers");
    roots.sort_by(f64::total_cmp);
    roots.dedup();
    let max = roots[roots.len() - 1];
    ensure!(
        max - roots[0] <= ROUNDING * max.max(1.),
        "Shared sweep length requires all selected targets to yield the same driver value"
    );
    if let Some(exact) = anchor {
        roots.retain(|&x| x == exact);
    }
    let residual = |mm| -> Option<f64> {
        let mut worst = 0_f64;
        for (formula, goal) in &formulas {
            let actual = formula.expr.evaluate(&[mm]).ok()?;
            if !actual.is_finite() || (actual - goal).abs() >= EPS {
                return None;
            }
            worst = worst.max((actual - goal).abs() / goal);
        }
        (worst <= ROUNDING).then_some(worst)
    };
    roots
        .into_iter()
        .filter_map(|mm| Some((residual(mm)?, mm)))
        .min_by(|l, r| l.0.total_cmp(&r.0).then_with(|| l.1.total_cmp(&r.1)))
        .map(|(_, mm)| mm)
        .context("Shared sweep length cannot reproduce all requested dimensions")
}

#[cfg(test)]
/// Invert a reviewed distance using its explicit units and the exact IAM
/// user name. The returned value is for the common driver, in millimetres.
pub(in super::super) fn affine_length(expression: &str, user: &str, target_mm: f64) -> Result<f64> {
    SweepFormula::parse(expression, user)?.solve(target_mm)
}

/// Check both the current distance and its inverse. A small slope can hide
/// a large input error, and a large slope can hide a large output error.
pub(in super::super) fn check_affine_length(
    expression: &str,
    user: &str,
    user_mm: f64,
    distance_mm: f64,
) -> Result<()> {
    SweepFormula::parse(expression, user)?.verify(user_mm, distance_mm)
}

/// Re-evaluate a saved driver in the original order and require a valid inverse.
pub(in super::super) fn evaluate_affine_length(
    expression: &str,
    user: &str,
    user_mm: f64,
) -> Result<f64> {
    let formula = SweepFormula::parse(expression, user)?;
    let distance_mm = formula.expr.evaluate(&[user_mm])?;
    formula.verify(user_mm, distance_mm)?;
    Ok(distance_mm)
}

struct Parser<'a> {
    rest: &'a str,
    names: &'a BTreeMap<String, usize>,
    expr: Expr,
}
fn ident(c: char) -> bool {
    c == '_' || c.is_alphanumeric()
}
pub(super) fn valid_name(s: &str) -> bool {
    !s.is_empty()
        && s.len() <= 255
        && !s.starts_with(|c: char| c.is_ascii_digit())
        && s.chars().all(ident)
}
impl<'a> Parser<'a> {
    fn emit(&mut self, op: Op) -> Result<()> {
        ensure!(self.expr.ops.len() < 192, "Excessive formula complexity");
        self.expr.ops.push(op);
        Ok(())
    }
    fn eat(&mut self, token: char) -> bool {
        self.rest = self.rest.trim_start();
        if let Some(t) = self.rest.strip_prefix(token) {
            self.rest = t;
            true
        } else {
            false
        }
    }
    fn take(&mut self, p: impl Fn(char) -> bool) -> &'a str {
        let n = self.rest.find(|ch| !p(ch)).unwrap_or(self.rest.len());
        let (head, tail) = self.rest.split_at(n);
        self.rest = tail;
        head
    }
    fn sum(&mut self, depth: usize) -> Result<()> {
        self.product(depth)?;
        loop {
            let c = if self.eat('+') {
                '+'
            } else if self.eat('-') {
                '-'
            } else {
                break;
            };
            self.product(depth)?;
            self.emit(Op::Binary(c))?;
        }
        Ok(())
    }
    fn product(&mut self, depth: usize) -> Result<()> {
        self.factor(depth)?;
        loop {
            let c = if self.eat('*') {
                '*'
            } else if self.eat('/') {
                '/'
            } else {
                break;
            };
            self.factor(depth)?;
            self.emit(Op::Binary(c))?;
        }
        Ok(())
    }
    fn factor(&mut self, depth: usize) -> Result<()> {
        ensure!(depth <= 20, "Formula nesting limit");
        let negative = self.eat('-');
        self.atom(depth)?;
        if self.eat('^') {
            self.atom(depth)?;
            self.emit(Op::Binary('^'))?;
        }
        if negative {
            self.emit(Op::Negate)?;
        }
        Ok(())
    }
    fn atom(&mut self, depth: usize) -> Result<()> {
        if self.eat('(') {
            self.sum(depth + 1)?;
            ensure!(self.eat(')'), "Missing closing parenthesis");
            return Ok(());
        }
        if self
            .rest
            .starts_with(|c: char| c.is_ascii_digit() || c == '.' || c == ',')
        {
            let start = self.rest;
            self.take(|c| c.is_ascii_digit());
            if self.rest.starts_with(['.', ',']) {
                self.rest = &self.rest[1..];
                self.take(|c| c.is_ascii_digit());
            }
            if self.rest.starts_with(['E', 'e']) {
                self.rest = &self.rest[1..];
                if self.rest.starts_with(['+', '-']) {
                    self.rest = &self.rest[1..];
                }
                self.take(|c| c.is_ascii_digit());
            }
            let v = start[..start.len() - self.rest.len()]
                .replace(',', ".")
                .parse::<f64>()?;
            self.rest = self.rest.trim_start();
            let unit = self.take(ident).to_ascii_lowercase();
            let q = match unit.as_str() {
                "ul" => Quantity(v, 0),
                "mm" | "公釐" => Quantity(v, 1),
                "cm" => Quantity(v * 10., 1),
                "m" => Quantity(v * 1000., 1),
                "in" | "英吋" => Quantity(v * 25.4, 1),
                "ft" => Quantity(v * 304.8, 1),
                _ => bail!("Use explicit length or ul units on numbers"),
            };
            // In Inventor 2 mm^2 denotes two square millimetres.
            // Require parentheses around a literal before exponentiation.
            ensure!(
                !self.rest.trim_start().starts_with('^'),
                "Parenthesize a base with units"
            );
            return self.emit(Op::Push(q));
        }
        let name = self.take(ident);
        ensure!(valid_name(name), "Expected a distance name");
        if self.eat('(') {
            let op = match name.to_ascii_lowercase().as_str() {
                "abs" => Op::Abs,
                "sqrt" => Op::Sqrt,
                "minof" => Op::Min,
                "maxof" => Op::Max,
                _ => bail!("Unsupported function {name}"),
            };
            self.sum(depth + 1)?;
            if matches!(op, Op::Min | Op::Max) {
                ensure!(self.eat(';'), "Use a semicolon between arguments");
                self.sum(depth + 1)?;
            }
            ensure!(self.eat(')'), "Missing closing parenthesis");
            self.emit(op)
        } else {
            let &id = self
                .names
                .get(name)
                .with_context(|| format!("Parameter outside group: {name}"))?;
            self.expr.inputs.insert(id);
            self.emit(Op::Read(id))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn sweep_formulas_share_one_driver_without_equal_leg_lengths() -> Result<()> {
        let user = "DepthRail";
        let entry = "DepthRail + 4 mm";
        let exit = "DepthRail * 2 ul";
        for (driver, a, b) in [(4., 8., 8.), (6., 10., 12.)] {
            check_affine_length(entry, user, driver, a)?;
            check_affine_length(exit, user, driver, b)?;
            assert_eq!(affine_length(entry, user, a)?, driver);
            assert_eq!(affine_length(exit, user, b)?, driver);
            assert_eq!(evaluate_affine_length(entry, user, driver)?, a);
            assert_eq!(evaluate_affine_length(exit, user, driver)?, b);
        }
        // Equal requested distances can require incompatible user writes.
        let driver = affine_length(entry, user, 10.)?;
        assert!(check_affine_length(exit, user, driver, 10.).is_err());
        Ok(())
    }

    #[test]
    fn sweep_formula_offsets_and_scales_preserve_explicit_units() -> Result<()> {
        for (expr, target) in [
            ("2 ul * (長度 + 0,1 cm) - 4 mm", 10.),
            ("1 in + 長度 / 2 ul", 28.4),
            ("(長度 - 1e-3 m) * 0.5 ul", 2.5),
            ("長度 / 2 ul + 2 公釐", 5.),
        ] {
            check_affine_length(expr, "長度", 6., target)?;
            assert!((affine_length(expr, "長度", target)? - 6.).abs() < 1e-10);
        }
        Ok(())
    }

    #[test]
    fn sweep_formula_rejects_noninvertible_or_unreviewed_inputs() {
        for expr in [
            "DepthRail",
            "DepthRail + Other",
            "depthrail + 1 mm",
            "DepthRail1 + 1 mm",
            "DepthRail + DepthRail",
            "DepthRail - DepthRail + 8 mm",
            "10 mm - DepthRail",
            "-DepthRail + 12 mm",
            "DepthRail * 0 ul",
            "DepthRail / 0 ul",
            "DepthRail * -1 ul",
            "DepthRail * 2 mm",
            "DepthRail + 1 ul",
            "DepthRail + 1",
            "DepthRail / 2",
            "DepthRail * 2 deg",
            "DepthRail * (1 ul + 1 ul)",
            "1 mm / DepthRail * 2 mm",
            "abs(DepthRail - 3 mm)",
            "maxof(DepthRail;3 mm)",
            "sqrt(DepthRail * 1 mm)",
            "DepthRail ^ 1 ul",
            "DepthRail + 1e400 mm",
            "DepthRail * 1e300 ul * 1e100 ul",
            "DepthRail * 1e-300 ul / 1e100 ul",
        ] {
            assert!(affine_length(expr, "DepthRail", 8.).is_err(), "{expr}");
        }
        assert!(affine_length("a + 1 mm", "", 8.).is_err());
    }

    #[test]
    fn sweep_formula_checks_current_measurements_and_inverse_range() {
        let expr = "a + 4 mm";
        for value in [f64::NAN, f64::INFINITY, -1., 0., EPS, 1_000_001.] {
            assert!(affine_length(expr, "a", value).is_err());
            assert!(check_affine_length(expr, "a", value, 8.).is_err());
        }
        assert!(affine_length(expr, "a", 3.).is_err());
        assert!(affine_length(expr, "a", 4.).is_err());
        assert!(affine_length("a / 2 ul", "a", 600_000.).is_err());
        assert!(check_affine_length(expr, "a", 5., 8.).is_err());
        // In both cases only one of the two residuals exceeds EPS.
        assert!(check_affine_length("a / 100 ul", "a", 4.0001, 0.04).is_err());
        assert!(check_affine_length("a * 100 ul", "a", 4.000001, 400.).is_err());
        // Collapsing offsets would hide catastrophic cancellation. The
        // independent postfix evaluator must still reproduce the distance.
        assert!(affine_length("a + 1e20 mm - 1e20 mm", "a", 6.).is_err());
        assert!(evaluate_affine_length("a + 1e20 mm - 1e20 mm", "a", 6.).is_err());
        assert!(evaluate_affine_length("a * 2 ul", "a", 600_000.).is_err());
        assert!(evaluate_affine_length("a * 1e-20 ul + 4 mm", "a", 6.).is_err());
    }

    fn value(text: &str) -> Result<f64> {
        let names = BTreeMap::from([
            ("a".to_owned(), 0),
            ("d10".to_owned(), 1),
            ("長度".to_owned(), 2),
        ]);
        Expr::parse(text, &names)?.evaluate(&[3., 4., 25.4])
    }
    #[test]
    fn expression_lengths_and_units() {
        for (expr, n) in [
            ("sqrt(a*a + d10*d10)", 5.),
            ("sqrt(a^2 ul + d10^2 ul)", 5.),
            ("minof(a;d10)+maxof(a;d10)", 7.),
            ("a + abs(d10-長度)", 24.4),
            ("(d10 / a) * 0,3 cm", 4.),
            ("長度 / 1 in * 0.01 m", 10.),
            ("a - 1.5e-3 m + 2 mm", 3.5),
            ("d10 / (2 ul + 2 ul)", 1.),
        ] {
            assert!((value(expr).unwrap() - n).abs() < 1e-10, "{expr}");
        }
    }
    #[test]
    fn reject_ambiguous_or_unsafe_formulas() {
        for expr in [
            "a + d101",
            "a+",
            "a+1",
            "a+2 deg",
            "sqrt(a)",
            "a + 1 ul",
            "a/0 ul",
            "sqrt(a-d10)",
            "a/(d10-d10)",
            "2 mm",
            "a + 2 mm^2 ul",
            "a * a",
            "d10^1.5 ul",
            "a/2",
            "a);d10",
            "a^999 ul",
            "minof(a;d10;長度)",
            "a + 1e400 mm",
            "a * foo(2 ul)",
            "a+-",
            "a ** d10",
        ] {
            assert!(value(expr).is_err(), "{expr}");
        }
        assert!(value(&format!("{}a{}", "(".repeat(45), ")".repeat(45))).is_err());
        assert!(value(&"a+".repeat(2048)).is_err());
    }
}
