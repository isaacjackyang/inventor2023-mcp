//! Contact of a fitted polynomial spline with an oriented ellipse. Intersect
//! its Bernstein spans with the ellipse plane and the full quadratic. Split
//! scalar polynomials at derivative roots so a double root cannot be skipped by
//! an endpoint sign test. Refuse to generate cuts on unresolved spans.
use super::*;
use select::{sub, unit};

request!(ContactEllipse {
    /// Centre and both semiaxis vectors in part mm (3D) or sketch mm (2D, z=0).
    center_mm: P3,
    axis_a_mm: P3,
    axis_b_mm: P3
});
request!(FitEllipseContacts {
    source:FitSource,ellipse:ContactEllipse,
    /// Bound for the retained pieces produced by fit_split_plan, mm.
    max_deviation_mm:f64,
    max_turn_deg:Option<f64>,
    /// 1-based piece numbers to retain after cutting at every interior contact.
    keep:Option<Vec<i32>>,
    /// Tolerance for detecting ambiguous spans in mm. Default 1e-5.
    tolerance_mm:Option<f64>
});

struct Frame {
    center: P3,
    a: P3,
    b: P3,
    normal: P3,
    ra: f64,
    rb: f64,
}
impl Frame {
    fn new(e: &ContactEllipse, tol: f64) -> Result<Self> {
        for p in [e.center_mm, e.axis_a_mm, e.axis_b_mm] {
            check::coord(p)?
        }
        let a = unit(e.axis_a_mm)?;
        let b = unit(e.axis_b_mm)?;
        let (ra, rb) = (norm(e.axis_a_mm), norm(e.axis_b_mm));
        ensure!(
            dot(a, b).abs() < 1e-10 && ra.min(rb) > tol * 10.,
            "Use perpendicular nonzero semiaxes longer than ten tolerances"
        );
        let normal = unit(cage::cross(a, b))?;
        Ok(Self {
            center: e.center_mm,
            a,
            b,
            normal,
            ra,
            rb,
        })
    }
    fn local(&self, p: P3) -> P3 {
        let d = sub(p, self.center);
        [
            dot(d, self.a) / self.ra,
            dot(d, self.b) / self.rb,
            dot(d, self.normal),
        ]
    }
    fn ellipse_tangent(&self, p: P3) -> Result<P3> {
        let [x, y, _] = self.local(p);
        unit(std::array::from_fn(|i| {
            self.b[i] * x * self.rb - self.a[i] * y * self.ra
        }))
    }
    fn residual(&self, p: P3) -> f64 {
        let [x, y, z] = self.local(p);
        // Distance to the point of the same ellipse angle bounds the true gap.
        let r = x.hypot(y);
        if r < 1e-15 {
            return self.ra.min(self.rb).hypot(z);
        }
        ((1. - 1. / r) * ((x * self.ra).hypot(y * self.rb))).hypot(z)
    }
}
fn combination(n: usize, k: usize) -> f64 {
    (1..=k.min(n - k)).fold(1., |v, i| v * ((n - i + 1) as f64) / (i as f64))
}
fn implicit(points: &[P3]) -> Vec<f64> {
    let n = points.len() - 1;
    let mut result = vec![-1.; 2 * n + 1];
    for (i, p) in points.iter().enumerate() {
        for (j, q) in points.iter().enumerate() {
            result[i + j] += (p[0] * q[0] + p[1] * q[1]) * combination(n, i) * combination(n, j)
                / combination(2 * n, i + j);
        }
    }
    result
}
fn evaluate(c: &[f64], t: f64) -> f64 {
    let mut p = [0.; 31];
    p[..c.len()].copy_from_slice(c);
    for k in (1..c.len()).rev() {
        for i in 0..k {
            p[i] = (1. - t) * p[i] + t * p[i + 1]
        }
    }
    p[0]
}
fn roots(c: &[f64], budget: &mut usize) -> Result<Vec<f64>> {
    ensure!((1..=31).contains(&c.len()), "Unexpected Bernstein degree");
    let scale = c.iter().map(|v| v.abs()).fold(0., f64::max);
    ensure!(scale.is_finite(), "Non-finite implicit polynomial");
    if c.len() == 1 || scale == 0. {
        return Ok(vec![]);
    }
    let eps = scale * 2e-13;
    if c.iter().all(|v| *v > eps) || c.iter().all(|v| *v < -eps) {
        return Ok(vec![]);
    }
    let derivative = c.windows(2).map(|v| v[1] - v[0]).collect::<Vec<_>>();
    let mut limits = vec![0.];
    limits.extend(
        roots(&derivative, budget)?
            .into_iter()
            .filter(|v| *v > 0. && *v < 1.),
    );
    limits.push(1.);
    let mut out = vec![];
    let mut prior = evaluate(c, 0.);
    if prior.abs() <= eps {
        out.push(0.)
    }
    for w in limits.windows(2) {
        let next = evaluate(c, w[1]);
        if prior.abs() > eps
            && next.abs() > eps
            && prior.is_sign_positive() != next.is_sign_positive()
        {
            let (mut lo, mut hi) = (w[0], w[1]);
            for _ in 0..56 {
                ensure!(*budget > 0, "Contact isolation budget exceeded");
                *budget -= 1;
                let m = (lo + hi) * 0.5;
                if m == lo || m == hi {
                    break;
                }
                let v = evaluate(c, m);
                if v == 0. {
                    lo = m;
                    hi = m;
                    break;
                }
                if v.is_sign_positive() == prior.is_sign_positive() {
                    lo = m
                } else {
                    hi = m
                }
            }
            out.push((lo + hi) * 0.5)
        }
        if next.abs() <= eps {
            out.push(w[1])
        }
        prior = next;
    }
    Ok(out)
}
#[derive(Default)]
struct Scan {
    hits: Vec<f64>,
    ambiguous: Vec<Value>,
}
impl Scan {
    fn span(
        &mut self,
        frame: &Frame,
        span: (f64, f64, &[P3]),
        tol: f64,
        budget: &mut usize,
    ) -> Result<()> {
        let (lo, hi, pts) = span;
        let local = pts.iter().map(|&p| frame.local(p)).collect::<Vec<_>>();
        let z = local.iter().map(|p| p[2]).collect::<Vec<_>>();
        let plane = z.iter().all(|v| v.abs() <= tol * 0.01);
        if !plane && (z.iter().all(|v| *v > tol) || z.iter().all(|v| *v < -tol)) {
            return Ok(());
        }
        let radial = implicit(&local);
        let err = tol / frame.ra.max(frame.rb);
        if z.iter().all(|v| v.abs() <= tol * 0.5) && radial.iter().all(|v| v.abs() <= err * 0.5) {
            self.ambiguous
                .push(json!({"range":[lo,hi],"reason":"overlap_within_tolerance"}));
            return Ok(());
        }
        let polynomial = if plane { &radial } else { &z };
        let scale = polynomial.iter().map(|v| v.abs()).fold(0., f64::max);
        let precision = if plane { err } else { tol };
        if scale * 2e-13 > precision * 0.1
            && polynomial.iter().any(|v| *v <= 0.)
            && polynomial.iter().any(|v| *v >= 0.)
        {
            self.ambiguous
                .push(json!({"range":[lo,hi],"reason":"ill_conditioned"}));
            return Ok(());
        }
        for u in roots(polynomial, budget)? {
            let r = evaluate(&radial, u);
            let gap = evaluate(&z, u);
            if r.abs() <= err && gap.abs() <= tol {
                let t = if u == 1. { hi } else { lo + u * (hi - lo) };
                if self.hits.last().copied() != Some(t) {
                    self.hits.push(t)
                }
            } else if plane || (r.abs() <= tol / frame.ra.min(frame.rb) * 2. && gap.abs() <= tol) {
                self.ambiguous
                    .push(json!({"range":[lo,hi],"reason":"uncertain_contact"}));
            }
        }
        ensure!(self.hits.len() <= 128, "Too many contacts");
        Ok(())
    }
}
impl FitEllipseContacts {
    fn solve(self) -> Result<Value> {
        let tol = self.tolerance_mm.unwrap_or(1e-5);
        ensure!(
            (1e-7..=0.01).contains(&tol)
                && (1e-7..=1e6).contains(&self.max_deviation_mm)
                && self.max_turn_deg.is_none_or(|v| (0.0..=180.).contains(&v)),
            "Invalid tolerance, deviation or turn"
        );
        let frame = Frame::new(&self.ellipse, tol)?;
        let points = self.source.points()?;
        let app = Obj::apprentice()?;
        let tg = app.obj("TransientGeometry")?;
        let mut source = self.source.fit(
            &tg,
            &points,
            self.source.closed,
            self.source.handles.clone(),
        )?;
        let basis = &source.basis;
        let mut scan = Scan::default();
        let mut budget = 500_000;
        for span in basis.bezier_spans() {
            scan.span(&frame, span, tol, &mut budget)?
        }
        // Inventor can report a tangency on a knot as both a span end
        // and a derivative root just inside the next span. Require
        // coincidence in both parameter and model space before merging.
        scan.hits.dedup_by(|a, b| {
            (*a - *b).abs() <= 1e-12 && distance(basis.at(*a), basis.at(*b)) <= 1e-8
        });
        if source.closed && scan.hits.first() == Some(&0.) && scan.hits.last() == Some(&1.) {
            scan.hits.pop();
        }
        let mut division = Division {
            cuts: vec![],
            stations: vec![],
            keep: self.keep,
            max_deviation_mm: self.max_deviation_mm,
            max_turn_deg: self.max_turn_deg,
        };
        let mut contacts = vec![];
        let mut chosen = vec![];
        for &t in &scan.hits {
            let p = basis.at(t);
            let residual = frame.residual(p);
            let [x, y, _] = frame.local(p);
            let direction = frame.ellipse_tangent(p)?;
            let mut angles = vec![];
            for left in [true, false] {
                if (t == 0. && left) || (t == 1. && !left) {
                    continue;
                }
                let tangent = basis.derivative_direction(t, left)?;
                angles.push(
                    norm(cage::cross(direction, tangent))
                        .atan2(dot(direction, tangent).abs())
                        .to_degrees(),
                );
            }
            let tangent = angles.iter().all(|v| *v <= 1e-5);
            let boundary = !source.closed && (t == 0. || t == 1.);
            if residual > tol || chosen.iter().any(|&q| distance(p, q) <= tol.max(1e-5)) {
                scan.ambiguous
                    .push(json!({"fraction":t,"reason":"unresolved_or_repeated_point"}));
            }
            chosen.push(p);
            let mut cut = Value::Null;
            if !boundary {
                if let Some(i) = basis.parameters.iter().position(|v| (v - t).abs() < 1e-12) {
                    let index = i % points.len() + 1;
                    division.cuts.push(index);
                    cut = json!({"fit_index":index});
                } else {
                    let after = basis.parameters.partition_point(|v| *v < t);
                    let (a, b) = (basis.parameters[after - 1], basis.parameters[after]);
                    let parameter_fraction = Some((t - a) / (b - a));
                    let station = FitStation {
                        after,
                        parameter_fraction,
                        distance_mm: None,
                        length_fraction: None,
                    };
                    cut = json!(station);
                    division.stations.push(station);
                }
            }
            contacts.push(json!({"fraction":t,"point_mm":p,"gap_mm":residual,"ellipse_angle_deg":y.atan2(x).to_degrees().rem_euclid(360.),
              "kind":if tangent{"tangent"}else{"crossing"},"endpoint":boundary,"angles_deg":angles,"cut":cut}));
        }
        let mut report = json!({"contacts":contacts,"ambiguous":scan.ambiguous,"tolerance_mm":tol,"can_split":false});
        let count = division.cuts.len() + division.stations.len();
        if !scan.ambiguous.is_empty() || count < if source.closed { 2 } else { 1 } || count > 32 {
            report["reason"] = json!(if scan.ambiguous.is_empty() {
                "Requires 1-32 interior contacts, at least two on a loop"
            } else {
                "Ambiguous contact or overlap"
            });
            return Ok(report);
        }
        let result = (|| -> Result<Value> {
            division.parts(points.len(), source.closed)?;
            let expansion = Expansion::resolve(
                &mut source,
                &points,
                self.source.spatial,
                &division.stations,
            )?;
            analyze(&source, &division, &expansion, |r| {
                self.source.fit(
                    &tg,
                    &r.select(&expansion.points),
                    false,
                    r.handles(&source, &expansion),
                )
            })
        })();
        match result {
            Ok(v) => {
                if v["within_limits"] == true {
                    report["can_split"] = json!(true);
                    report["division"] = json!(division);
                } else {
                    report["reason"] = json!("Deviation or turn limit exceeded")
                }
                report["analysis"] = v;
            }
            Err(e) => report["reason"] = json!(format!("{e:#}")),
        }
        Ok(report)
    }
}
pub fn fit_ellipse_contacts(p: FitEllipseContacts) -> Result<Value> {
    p.solve()
}

#[cfg(test)]
mod tests {
    use super::*;
    fn ring() -> Frame {
        Frame {
            center: [0.; 3],
            a: [1., 0., 0.],
            b: [0., 1., 0.],
            normal: [0., 0., 1.],
            ra: 5.,
            rb: 3.,
        }
    }
    #[test]
    fn tangencies_crossing_and_non_contacts() -> Result<()> {
        let frame = ring();
        for (height, want) in [(3., vec![0.5]), (0., vec![0.25, 0.75]), (3.01, vec![])] {
            let mut scan = Scan::default();
            scan.span(
                &frame,
                (0., 1., &[[-10., height, 0.], [10., height, 0.]]),
                1e-5,
                &mut 5000,
            )?;
            assert_eq!(scan.hits.len(), want.len());
            for (a, b) in scan.hits.into_iter().zip(want) {
                assert!((a - b).abs() < 1e-10)
            }
            assert!(scan.ambiguous.is_empty());
        }
        Ok(())
    }
    #[test]
    fn normal_crossing_and_contact_band() {
        let mut scan = Scan::default();
        scan.span(
            &ring(),
            (0., 0.5, &[[5., 0., -2.], [5., 0., 2.]]),
            1e-5,
            &mut 5000,
        )
        .unwrap();
        scan.span(
            &ring(),
            (0.5, 1., &[[5., 0., 0.], [5., 0.001, 0.]]),
            1e-5,
            &mut 5000,
        )
        .unwrap();
        assert_eq!(scan.hits, vec![0.25]);
        assert_eq!(scan.ambiguous.len(), 1);
    }
    #[test]
    fn interior_even_root_is_kept_with_simple_roots() -> Result<()> {
        // (u - 1/4)(u - 1/2)^2(u - 3/4) in Bernstein form.
        let c = [3., -4., 13. / 3., -4., 3.];
        let r = roots(&c, &mut 5000)?;
        assert_eq!(r.len(), 3);
        for (a, b) in r.into_iter().zip([0.25, 0.5, 0.75]) {
            assert!((a - b).abs() < 1e-11)
        }
        Ok(())
    }
}
