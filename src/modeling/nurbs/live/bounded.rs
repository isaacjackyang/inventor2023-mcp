//! A rational target with a certified, polynomial Inventor representation.
//! The saved target is reusable only while its native sketch spline still
//! agrees with every coefficient of our deterministic reconstruction.
use super::*;

const STORE: &str = "Inventor2023McpRationalFixedV1";
const READBACK_MM: f64 = 1e-6;
type H = [f64; 4];

pub(super) struct Plan<const N: usize> {
    pub native: Curve<N>,
    tolerance: f64,
    pub(super) bound: f64,
}

fn binomial(n: usize, k: usize) -> f64 {
    (0..k).fold(1., |v, i| v * (n - i) as f64 / (i + 1) as f64)
}

fn point<const N: usize>(p: H) -> [f64; N] {
    std::array::from_fn(|i| p[i] / p[3])
}

// For R=X/W in degree d Bernstein form and a polynomial cubic Q, expand
// X-QW and W in degree d+3. W has positive coefficients. R-Q is a convex
// combination of the coefficient ratios, on the whole span, endpoints included.
fn approximate<const N: usize>(p: &[H]) -> Result<([[f64; N]; 4], f64)> {
    let d = p.len() - 1;
    let handle = |a: H, b: H| -> [f64; N] {
        let t = (d as f64 / 3.) * (b[3] / a[3]);
        std::array::from_fn(|i| a[i] / a[3] + t * (b[i] / b[3] - a[i] / a[3]))
    };
    let q: [[f64; N]; 4] = [
        point(p[0]),
        handle(p[0], p[1]),
        handle(p[d], p[d - 1]),
        point(p[d]),
    ];
    let mut bound = 0f64;
    for k in 0..=d + 3 {
        let mut delta = [0f64; N];
        let mut w = 0.;
        for (j, pole) in q.iter().enumerate().take(k + 1).skip(k.saturating_sub(d)) {
            let i = k - j;
            let a = binomial(d, i) * binomial(3, j) * p[i][3];
            w += a;
            for (m, x) in delta.iter_mut().enumerate() {
                *x += a * (p[i][m] / p[i][3] - pole[m]);
            }
        }
        let r = delta.iter().map(|x| x * x).sum::<f64>().sqrt() / w;
        ensure!(r.is_finite(), "Invalid rational residual");
        bound = bound.max(r);
    }
    Ok((q, bound))
}

struct Builder<const N: usize> {
    poles: Vec<[f64; N]>,
    knots: Vec<f64>,
    bound: f64,
    limit: f64,
}

impl<const N: usize> Builder<N> {
    fn span(&mut self, p: &[H], a: f64, b: f64, depth: u8) -> Result<()> {
        let (q, bound) = approximate::<N>(p)?;
        if bound > self.limit {
            let m = a + (b - a) * 0.5;
            ensure!(
                depth < 24 && a < m && m < b,
                "Cannot certify this knot span at requested tolerance"
            );
            let mut left = Vec::with_capacity(p.len());
            let mut right = Vec::with_capacity(p.len());
            let mut work = p.to_vec();
            for n in (1..=p.len()).rev() {
                left.push(work[0]);
                right.push(work[n - 1]);
                for i in 0..n - 1 {
                    work[i] = std::array::from_fn(|j| (work[i][j] + work[i + 1][j]) * 0.5);
                }
            }
            right.reverse();
            self.span(&left, a, m, depth + 1)?;
            return self.span(&right, m, b, depth + 1);
        }
        if self.poles.is_empty() {
            self.poles.push(q[0]);
            self.knots.extend([a; 4]);
        }
        ensure!(
            self.poles.len() + 3 <= 256,
            "Rational tolerance needs more than 256 native poles"
        );
        self.poles.extend_from_slice(&q[1..]);
        self.knots.extend([b; 3]);
        self.bound = self.bound.max(bound);
        Ok(())
    }
}

pub(super) fn plan<const N: usize>(
    target: &Curve<N>,
    tolerance: Option<f64>,
) -> Result<Option<Plan<N>>> {
    let Some(tolerance) = tolerance else {
        return Ok(None);
    };
    ensure!(
        (1e-5..=100.).contains(&tolerance),
        "Use rational_tolerance_mm from 0.00001 to 100"
    );
    if target.weights.iter().all(|w| *w == target.weights[0]) {
        return Ok(None);
    }
    let [a, b] = target.endpoints()?;
    ensure!(
        !target.periodic && distance(a, b) > 1e-5,
        "Bounded rational edits require an open, clamped spline"
    );
    let d = target.order - 1;
    let mut breaks = target.knots.clone();
    breaks.dedup();
    let mut bez = target.clone();
    for &u in &breaks[1..breaks.len() - 1] {
        let mult = target.knots.iter().filter(|&&k| k == u).count();
        for _ in mult..d {
            bez = bez.inserted(u)?;
        }
    }
    let mut builder = Builder::<N> {
        poles: vec![],
        knots: vec![],
        bound: 0.,
        limit: tolerance - 2. * READBACK_MM,
    };
    for (i, span) in breaks.windows(2).enumerate() {
        let p: Vec<H> = (i * d..=i * d + d)
            .map(|j| {
                let w = bez.weights[j];
                let mut h = [0., 0., 0., w];
                for (x, y) in h[..N].iter_mut().zip(bez.poles[j]) {
                    *x = w * y;
                }
                h
            })
            .collect();
        builder.span(&p, span[0], span[1], 0)?;
    }
    builder.knots.push(target.domain().1);
    // Keep literal endpoint values through the homogeneous conversion.
    builder.poles[0] = target.poles[0];
    *builder.poles.last_mut().unwrap() = *target.poles.last().unwrap();
    let native = Curve::expand(4, &builder.poles, &builder.knots, None, false)?;
    Ok(Some(Plan {
        native,
        tolerance,
        bound: builder.bound + READBACK_MM,
    }))
}

#[derive(Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
struct Saved {
    target_key: String,
    tolerance_mm: f64,
    source: Value,
}

pub(super) fn store<const N: usize>(
    f: &Obj,
    target: &Curve<N>,
    plan: Option<&Plan<N>>,
    before: &Value,
) -> Result<()> {
    let previous = before["native_source"].is_object();
    if !previous && plan.is_none() {
        return Ok(());
    }
    let key = references::hash(&f.read_key(0)?);
    ensure!(before["reference_hash"] == key, "Fixed spline key changed");
    if previous {
        f.obj("AttributeSets")?
            .item(STORE)?
            .call("Delete", vec![])?;
        ensure!(
            !record::contains(f, STORE)?,
            "Cannot clear prior rational record"
        );
    }
    if let Some(plan) = plan {
        let data = Saved {
            target_key: key,
            tolerance_mm: plan.tolerance,
            source: target.definition(),
        };
        record::write(f, STORE, &serde_json::to_vec(&data)?)?;
    }
    Ok(())
}

fn verify<const N: usize>(target: Curve<N>, mut actual: Curve<N>, tol: f64) -> Result<f64> {
    let fitted = plan(&target, Some(tol))?.context("Missing nonuniform target weights")?;
    fitted
        .native
        .matches_basis(&actual)
        .context("Rational spline has been edited outside MCP")?;
    // Match corresponding Bernstein spans. matches_basis also checks every
    // knot multiplicity and normalized knot location before this alignment.
    actual.knots.clone_from(&fitted.native.knots);
    let bound = fitted.bound + fitted.native.same_basis_bound(&actual)?;
    ensure!(bound <= tol, "Native rational error bound exceeded");
    Ok(bound)
}

fn restore_record(saved: Saved, state: &mut Value) -> Result<()> {
    ensure!(
        state["reference_hash"] == saved.target_key
            && state["rational"] == false
            && state["closed"] == false
            && state["native_periodic"] == false,
        "Copied or incompatible rational record"
    );
    let source = serde_json::from_value::<NurbsSource>(saved.source.clone())?;
    let native = serde_json::from_value::<NurbsSource>(state["source"].clone())?;
    let tol = saved.tolerance_mm;
    let bound = match (source, native) {
        (NurbsSource::Planar(a), NurbsSource::Planar(b)) if state["spatial"] == false => {
            verify(a.expand()?, b.expand()?, tol)?
        }
        (NurbsSource::Spatial(a), NurbsSource::Spatial(b)) if state["spatial"] == true => {
            verify(a.expand()?, b.expand()?, tol)?
        }
        _ => bail!("Wrong rational spline dimension"),
    };
    state["representation"] = json!("bounded_cubic");
    state["weight_source"] = json!("attribute_sets");
    state["native_rational"] = json!(false);
    state["rational_tolerance_mm"] = json!(tol);
    state["rational_bound_mm"] = json!(bound);
    let raw = state["source"].take();
    state["native_source"] = raw;
    state["source"] = saved.source;
    Ok(())
}

pub(super) fn restore(f: &Obj, state: &mut Value) -> Result<()> {
    if record::contains(f, STORE)? {
        let data = serde_json::from_slice(&record::read(f, STORE)?)?;
        restore_record(data, state)?;
    }
    Ok(())
}

pub(super) fn original<const N: usize>(source: &Curve<N>, state: &Value) -> Result<Curve<N>> {
    if !state["native_source"].is_object() {
        return Ok(source.clone());
    }
    ensure!(
        source.definition() == state["source"],
        "Expected rational definition differs from stored source"
    );
    let fitted = plan(source, state["rational_tolerance_mm"].as_f64())?
        .context("Invalid rational source")?;
    Ok(fitted.native)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_certified<const N: usize>(c: Curve<N>) -> Result<()> {
        assert!(plan(&c, None)?.is_none());
        assert!(plan(&c, Some(0.)).is_err());
        let mut uniform = c.clone();
        uniform.weights.fill(1.);
        assert!(plan(&uniform, Some(0.001))?.is_none());
        for tolerance in [0.001, 1e-5] {
            let fitted = plan(&c, Some(tolerance))?.unwrap();
            let p = &fitted.native;
            assert!(p.count() <= 256 && p.weights.iter().all(|w| *w == 1.));
            assert_eq!(c.endpoints()?, p.endpoints()?);
            let (lo, hi) = c.domain();
            for i in 0..=4096 {
                let u = lo + (hi - lo) * (i as f64 / 4096.);
                let e = distance(c.value(u)?, p.value(u)?);
                assert!(e <= fitted.bound && fitted.bound <= tolerance);
            }
            let data = serde_json::to_vec(&Saved {
                target_key: "key".to_string(),
                tolerance_mm: tolerance,
                source: c.definition(),
            })?;
            let state = || json!({"spatial":N==3,"source":p.definition(),"reference_hash":"key","rational":false,"closed":false,"native_periodic":false});
            let mut row = state();
            restore_record(serde_json::from_slice(&data)?, &mut row)?;
            assert_eq!(row["source"], c.definition());
            assert_eq!(row["native_source"], p.definition());
            assert_eq!(row["native_rational"], false);
            assert!(row["rational_bound_mm"].as_f64().unwrap() <= tolerance);
            assert_eq!(original(&c, &row)?.definition(), p.definition());
            assert!(original(&uniform, &row).is_err());
            let mut stale = state();
            stale["reference_hash"] = json!("copied");
            assert!(restore_record(serde_json::from_slice(&data)?, &mut stale).is_err());
            let mut moved = p.clone();
            moved.poles[2][0] += 0.01;
            let mut stale = state();
            stale["source"] = moved.definition();
            assert!(restore_record(serde_json::from_slice(&data)?, &mut stale).is_err());
            let mut moved = p.clone();
            for k in &mut moved.knots {
                *k = *k * 3. + 12.;
            }
            assert!(verify(c.clone(), moved, tolerance)? <= tolerance);
        }
        Ok(())
    }

    #[test]
    fn planar_and_spatial_rational_edit_round_trip() -> Result<()> {
        let k = [0., 0., 0., 0.625, 1., 1., 1.];
        let w = [1., 1.5, 1., 1.];
        let points = [[2., 2., 1.], [10., 14., 5.], [24., 9., 10.], [37., 3., 7.]];
        test_certified(Curve::expand(
            3,
            &points.map(|[x, y, _]| [x, y]),
            &k,
            Some(&w),
            false,
        )?)?;
        test_certified(Curve::expand(3, &points, &k, Some(&w), false)?)
    }

    #[test]
    fn nonuniform_cubic_spans_and_periodic_guard() -> Result<()> {
        let p = [[1., 2.], [2., 4.], [4., 3.], [7., 3.], [9., 1.], [10., 2.]];
        let w = [1., 1.05, 0.95, 1.1, 1., 1.];
        let k = [-1., -1., -1., -1., 0.3, 0.3, 1., 1., 1., 1.];
        test_certified(Curve::expand(4, &p, &k, Some(&w), false)?)?;
        let periodic = Curve::expand(4, &p, &[], Some(&w), true)?;
        assert!(plan(&periodic, Some(0.05)).is_err());
        let mut closed = p;
        closed[5] = closed[0];
        let c = Curve::expand(4, &closed, &k, Some(&w), false)?;
        assert!(plan(&c, Some(0.05)).is_err());
        Ok(())
    }
}
