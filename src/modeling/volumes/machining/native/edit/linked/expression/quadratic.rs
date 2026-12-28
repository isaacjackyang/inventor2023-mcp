//! Inverse of a*x^2 + b*x + c or its square root for one positive IAM length.
//! Only construct increasing polynomials. No sampled monotonicity test.
use super::*;

#[derive(Clone, Copy)]
pub(super) struct Quadratic {
    a: f64,
    b: f64,
    c: f64,
    unit: i32,
}
impl Quadratic {
    fn product(self, y: Self) -> Result<Self> {
        ensure!(
            (self.a == 0. || y.a == 0. && y.b == 0.) && (y.a == 0. || self.a == 0. && self.b == 0.),
            "Degree above two"
        );
        Ok(Self {
            a: self.a * y.c + self.b * y.b + self.c * y.a,
            b: self.c * y.b + self.b * y.c,
            c: self.c * y.c,
            unit: self.unit + y.unit,
        })
    }
    pub(super) fn parse(ops: &[Op]) -> Result<Self> {
        let (terms, dimension) = match ops.split_last() {
            Some((Op::Sqrt, terms)) => (terms, 2),
            _ => (ops, 1),
        };
        let mut stack = Vec::<Self>::new();
        for &op in terms {
            let term = match op {
                Op::Read(0) => Self {
                    a: 0.,
                    b: 1.,
                    c: 0.,
                    unit: 1,
                },
                Op::Push(Quantity(n, d)) => Self {
                    a: 0.,
                    b: 0.,
                    c: n,
                    unit: d,
                },
                Op::Binary(symbol) => {
                    let y = stack.pop().context("Missing operand")?;
                    let x = stack.pop().context("Missing operand")?;
                    match symbol {
                        '*' => x.product(y)?,
                        '^' if y.unit == 0 && y.a == 0. && y.b == 0. && y.c == 2. => {
                            x.product(x)?
                        }
                        // A positive constant length can normalize a squared
                        // length into a direct distance. Never divide by x.
                        '/' if (y.unit == 0 || dimension == 1 && x.unit == 2 && y.unit == 1)
                            && y.a == 0.
                            && y.b == 0.
                            && y.c > 0. =>
                        {
                            Self {
                                a: x.a / y.c,
                                b: x.b / y.c,
                                c: x.c / y.c,
                                unit: x.unit - y.unit,
                            }
                        }
                        '+' if x.unit == y.unit => Self {
                            a: x.a + y.a,
                            b: x.b + y.b,
                            c: x.c + y.c,
                            unit: x.unit,
                        },
                        _ => bail!(
                            "Require positive terms with explicit units in the sweep quadratic"
                        ),
                    }
                }
                _ => bail!("Unsupported sweep quadratic"),
            };
            ensure!(
                term.unit <= 2
                    && [term.a, term.b, term.c]
                        .into_iter()
                        .all(|v| (0.0..=1e18).contains(&v)),
                "Invalid sweep quadratic term"
            );
            stack.push(term);
        }
        let [p] = stack.as_slice() else {
            bail!("Incomplete sweep quadratic")
        };
        ensure!(
            p.unit == dimension && p.a > 0.,
            "Require a positive squared driver and a final distance"
        );
        Ok(*p)
    }
    pub(super) fn solve(self, y: f64) -> Result<f64> {
        ensure!(
            y.is_finite() && y > EPS && y <= 1e6,
            "Invalid sweep distance"
        );
        let (t, scale, derivative) = if self.unit == 2 {
            (y.mul_add(y, -self.c), y * y, 2. * y)
        } else {
            (y - self.c, y, 1.)
        };
        ensure!(
            t > 64. * f64::EPSILON * scale,
            "No stable positive sweep length"
        );
        let x = 2. * t / (self.b + self.b.hypot(2. * (self.a * t).sqrt()));
        let slope = (2. * self.a * x + self.b) / derivative;
        ensure!(
            slope > 0. && 64. * f64::EPSILON * y / slope < EPS,
            "Ill-conditioned sweep inverse"
        );
        Ok(x)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn direct_quadratics_preserve_mixed_readers() -> Result<()> {
        let entry = "Rail * Rail / 8 mm + 3 mm";
        for (expr, x, y) in [
            (entry, 4., 5.),
            (entry, 8., 11.),
            ("(Rail + 2 mm)^2 ul / 0.4 cm", 4., 9.),
            ("Rail + (Rail^2 ul + 1 mm * 1 mm) / 2 mm", 3., 8.),
            ("(Rail * Rail + Rail * 2 mm) / 4 mm", 6., 12.),
        ] {
            check_affine_length(expr, "Rail", x, y)?;
            assert!((affine_length(expr, "Rail", y)? - x).abs() < 1e-10);
            assert!((evaluate_affine_length(expr, "Rail", x)? - y).abs() < 1e-10);
        }
        let diag = "sqrt(Rail*Rail + 3 mm * 3 mm)";
        assert_eq!(
            sweep_goals(
                "Rail",
                [(Some(entry), 11.), (Some(diag), 73_f64.sqrt()), (None, 8.)]
            )?,
            8.
        );
        assert!(sweep_goals("Rail", [(Some(entry), 5.), (None, 8.)]).is_err());
        assert!(check_affine_length(entry, "Rail", 5., 5.).is_err());
        for y in [2.9, 3., 3.000000000000001] {
            assert!(affine_length(entry, "Rail", y).is_err());
        }
        Ok(())
    }
    #[test]
    fn hypotenuse_and_shifted_driver() -> Result<()> {
        for (e, x, y) in [
            ("sqrt(Rail*Rail + 3 mm * 3 mm)", 4., 5.),
            ("sqrt((Rail + 1 mm)^2 ul + (0.4 cm)^2 ul)", 2., 5.),
            ("sqrt((2 ul*Rail)^2 ul + 4 mm * 4 mm)", 1.5, 5.),
            ("sqrt(Rail*Rail+Rail*2 mm+1 mm*1 mm)", 4., 5.),
        ] {
            check_affine_length(e, "Rail", x, y)?;
            assert!((affine_length(e, "Rail", y)? - x).abs() < 1e-10);
            assert!((evaluate_affine_length(e, "Rail", x)? - y).abs() < 1e-10);
        }
        let s = "sqrt(Rail*Rail + 3 mm * 3 mm)";
        assert_eq!(sweep_goals("Rail", [(None, 4.), (Some(s), 5.)])?, 4.);
        assert!(sweep_goals("Rail", [(None, 5.), (Some(s), 5.)]).is_err());
        assert!(affine_length(s, "Rail", 3.).is_err());
        assert!(affine_length(s, "Rail", 2.).is_err());
        Ok(())
    }
    #[test]
    fn reject_non_monotone_or_wrong_units() {
        for e in [
            "(Rail - 1 mm)^2 ul / 4 mm",
            "(Rail * Rail) / Rail",
            "Rail * Rail / (Rail + 1 mm)",
            "Rail * Rail / 0 mm",
            "Rail * Rail / 2 ul",
            "Rail * Rail / 4 mm + 1 ul",
            "Rail * Rail * Rail / (1 mm * 1 mm)",
            "Rail * Rail / 1e18 mm + 1 mm",
            "sqrt((Rail-2 mm)^2 ul)",
            "sqrt(4 mm * 4 mm - Rail * Rail)",
            "sqrt(Rail * Rail + 1 mm)",
            "sqrt(Rail ^ 3 ul / 1 mm)",
            "sqrt(Rail * Rail + Other * Other)",
            "sqrt(Rail * Rail / 0 ul)",
            "sqrt((Rail / Rail) * Rail * Rail)",
            "sqrt(Rail * Rail + 1e17 mm * 1e17 mm)",
            "sqrt(Rail * Rail) - 1 mm",
        ] {
            assert!(affine_length(e, "Rail", 5.).is_err(), "{e}");
        }
    }
}
