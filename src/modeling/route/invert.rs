//! Validate the native inverse against the forward arc length. Some trimmed
//! curves return approximate parameters that miss the station tolerance.
use anyhow::{Result, bail, ensure};

pub(super) fn checked_station(
    [mut lo, mut hi]: [f64; 2],
    length: f64,
    along: f64,
    prediction: f64,
    mut measure: impl FnMut(f64) -> Result<f64>,
) -> Result<f64> {
    ensure!(
        lo.is_finite()
            && hi.is_finite()
            && lo < hi
            && length.is_finite()
            && length > 0.
            && (0.0..=length).contains(&along),
        "Invalid station bounds"
    );
    let tol = 1e-5 + length * 1e-7;
    let (mut a, mut b) = (0., length);
    // Use the native value if accurate, otherwise bracket the target and
    // alternate interpolation with bisection to avoid endpoint stagnation.
    for i in 0usize..=80 {
        let t = if i == 0 && (lo..=hi).contains(&prediction) {
            prediction
        } else if !i.is_multiple_of(2) {
            lo + (hi - lo) * ((along - a) / (b - a)).clamp(0., 1.)
        } else {
            lo.midpoint(hi)
        };
        ensure!(
            t.is_finite() && (lo..=hi).contains(&t),
            "Invalid curve parameter"
        );
        let s = measure(t)?;
        ensure!(
            s.is_finite() && s >= a - tol && s <= b + tol,
            "Non-monotone curve length during station search"
        );
        if (s - along).abs() <= tol {
            return Ok(t);
        }
        if i > 0 && i.is_multiple_of(2) && (t == lo || t == hi) {
            break;
        }
        if s < along {
            lo = t;
            a = s;
        } else {
            hi = t;
            b = s;
        }
    }
    bail!("Inverse curve length did not converge at {along} mm")
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn verify_and_refine_station() -> Result<()> {
        let mut probes = 0;
        let first = checked_station([-1., 2.], 9., 4., 1., |t| {
            probes += 1;
            Ok((t + 1.).powi(2))
        })?;
        assert_eq!((first, probes), (1., 1));
        for i in 1..100 {
            let target = i as f64 / 100.;
            for guess in [-1., 0., 0.5, 0.999, 1., 2.] {
                let t = checked_station([0., 1.], 1., target, guess, |t| Ok(t.powi(16)))?;
                assert!((t.powi(16) - target).abs() <= 1.01e-5);
            }
        }
        Ok(())
    }
    #[test]
    fn reject_ambiguous_station() {
        for bad in [f64::NAN, -1., 2.] {
            assert!(checked_station([0., 1.], 1., 0.5, 0.4, |_| Ok(bad)).is_err());
        }
        assert!(
            checked_station([0., 1.], 1., 0.5, 0.4, |x| Ok(if x < 0.5 {
                0.
            } else {
                1.
            }))
            .is_err()
        );
        assert!(checked_station([0., 1.], 1., 0.5, 0.4, |_| bail!("native failure")).is_err());
    }
}
