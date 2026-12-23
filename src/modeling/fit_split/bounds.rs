//! Match corresponding consecutive fit points, then compare complete
//! polynomial spans. A Bezier difference curve lies in its control hull.
use super::*;
use select::{distance, norm, sub};
use std::cmp::Ordering;

type Polygon = Vec<P3>;
fn blend(a: P3, b: P3, f: f64) -> P3 {
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * f)
}
fn split(p: &[P3], f: f64) -> (Polygon, Polygon) {
    let mut a = p.to_vec();
    let mut b = vec![*p.last().unwrap()];
    for k in 1..p.len() {
        for i in (k..p.len()).rev() {
            a[i] = blend(a[i - 1], a[i], f)
        }
        b.push(*a.last().unwrap());
    }
    b.reverse();
    (a, b)
}
fn elevate(mut p: Polygon, n: usize) -> Polygon {
    while p.len() < n {
        let m = p.len();
        let mut next = vec![p[0]];
        for i in 1..m {
            next.push(blend(p[i], p[i - 1], i as f64 / m as f64));
        }
        next.push(p[m - 1]);
        p = next;
    }
    p
}
struct Span {
    lo: f64,
    hi: f64,
    points: Polygon,
}
impl Span {
    fn interval(&self, a: f64, b: f64) -> Polygon {
        let frac = |x: f64| ((x - self.lo) / (self.hi - self.lo)).clamp(0., 1.);
        let (s, t) = (frac(a), frac(b));
        if s == 0. && t == 1. {
            return self.points.clone();
        }
        if s == 1. {
            return vec![*self.points.last().unwrap(); self.points.len()];
        }
        split(
            &split(&self.points, s).1,
            ((t - s) / (1. - s)).clamp(0., 1.),
        )
        .0
    }
    fn locate(&self, p: P3, best: &mut (f64, f64), depth: usize, budget: &mut usize) -> Result<()> {
        ensure!(*budget > 0, "Fit point search budget exceeded");
        *budget -= 1;
        for (i, x) in p.into_iter().enumerate() {
            if self.points.iter().all(|q| q[i] < x - best.0)
                || self.points.iter().all(|q| q[i] > x + best.0)
            {
                return Ok(());
            }
        }
        // The endpoints have already been checked by our caller. If every
        // control-point offset has the same projection sign on every
        // derivative control vector, squared distance is monotone here.
        // This also prunes near misses where an entire tiny box is within
        // the current per-coordinate error but no point improves the norm.
        let mut positive = false;
        let mut negative = false;
        'edges: for w in self.points.windows(2) {
            let direction = sub(w[1], w[0]);
            for &q in &self.points {
                let v = dot(sub(q, p), direction);
                positive |= v > 0.;
                negative |= v < 0.;
                if positive && negative {
                    break 'edges;
                }
            }
        }
        if !positive || !negative {
            return Ok(());
        }
        let (left, right) = split(&self.points, 0.5);
        let mid = (self.lo + self.hi) * 0.5;
        let error = distance(right[0], p);
        if error < best.0 {
            *best = (error, mid);
        }
        if depth < 48 && best.0 > 1e-10 && mid > self.lo && mid < self.hi {
            Self {
                lo: self.lo,
                hi: mid,
                points: left,
            }
            .locate(p, best, depth + 1, budget)?;
            Self {
                lo: mid,
                hi: self.hi,
                points: right,
            }
            .locate(p, best, depth + 1, budget)?;
        }
        Ok(())
    }
}

// On some closed Apprentice 2023 fits GetBSplineData ends just before
// the terminal clamp. Never guess missing interior or non-clamped knots.
fn complete_terminal_knots(d: &mut crate::com::SplineData, a: f64, b: f64) -> Result<bool> {
    let n = d.poles_mm.len();
    let order = d.order as usize;
    if d.knots.len() == n + order {
        return Ok(false);
    }
    ensure!(
        d.closed
            && d.periodic
            && (2..=16).contains(&order)
            && n >= order
            && d.knots.len() == n
            && d.knots[..order].iter().all(|&v| v == a)
            && d.knots[n - 1] < b
            && distance(d.poles_mm[0], d.poles_mm[n - 1]) <= 1e-5,
        "Unsupported incomplete closed spline basis"
    );
    d.knots.resize(n + order, b);
    Ok(true)
}

pub(super) struct Basis {
    spans: Vec<Span>,
    pub(super) parameters: Vec<f64>,
    pub(super) data: Value,
}
impl Basis {
    pub(super) fn bezier_spans(&self) -> impl Iterator<Item = (f64, f64, &[P3])> {
        self.spans.iter().map(|s| (s.lo, s.hi, s.points.as_slice()))
    }
    pub(super) fn read(g: &Obj, spatial: bool, points: &[P3], closed: bool) -> Result<Self> {
        let mut d = g.fixed_spline_data(spatial)?;
        let e = g.obj("Evaluator")?;
        let [a, b] = e.out_numbers::<2>("GetParamExtents")?;
        ensure!(
            a < b && a.is_finite() && b.is_finite(),
            "Invalid evaluator domain"
        );
        ensure!(d.closed == closed, "Native fit spline closure mismatch");
        let completed = complete_terminal_knots(&mut d, a, b)?;
        let mut basis = Self::new(&d, points)?;
        let n = if spatial { 3 } else { 2 };
        basis.data = json!({"order":d.order,"poles_mm":d.poles_mm.iter().map(|p|&p[..n]).collect::<Vec<_>>(),"knots":d.knots,
        "native_periodic":d.periodic,"terminal_knots_completed":completed});
        // Closed fits may provide only the leading knots. Verify at least
        // degree+1 distinct interior positions per span before accepting a
        // reconstructed basis, plus every supplied interpolation point.
        let point = |t| -> Result<P3> {
            let u = if t == 1. { b } else { a + t * (b - a) };
            if spatial {
                e.curve_value(u, false)
            } else {
                let [x, y] = e.curve_point2(u)?;
                Ok([x, y, 0.])
            }
        };
        for span in &basis.spans {
            let samples = if closed { d.order as usize } else { 1 };
            for i in 0..samples {
                let f = (i as f64 + 0.5) / samples as f64;
                let expected = split(&span.points, f).1[0];
                ensure!(
                    distance(point(span.lo + f * (span.hi - span.lo))?, expected) <= 1e-5,
                    "Spline evaluator and basis disagree"
                );
            }
        }
        for (&f, &p) in basis.parameters.iter().zip(points) {
            ensure!(
                distance(point(f)?, p) <= 1e-5,
                "Native curve misses a fit point"
            );
        }
        Ok(basis)
    }
    fn new(d: &crate::com::SplineData, points: &[P3]) -> Result<Self> {
        let n = d.poles_mm.len();
        let k = &d.knots;
        ensure!(
            (!d.periodic || d.closed)
                && (2..=16).contains(&d.order)
                && (d.order as usize..=4096).contains(&n)
                && n + d.order as usize == k.len()
                && k.windows(2).all(|p| p[1] >= p[0])
                && d.weights
                    .as_ref()
                    .is_none_or(|w| w.len() == n && w[0] > 0. && w.iter().all(|v| *v == w[0])),
            "Expected a polynomial fit spline with a complete knot vector"
        );
        let degree = d.order as usize - 1;
        let (lo, hi) = (k[degree], k[n]);
        ensure!(
            hi > lo
                && (d.closed || (k[0] == lo && k[n + degree] == hi))
                && k[degree + 1] > lo
                && k[n - 1] < hi
                && k[degree + 1..n]
                    .windows(degree + 1 + usize::from(d.closed))
                    .all(|w| w[0] < w[w.len() - 1]),
            "Invalid clamping or discontinuous fit spline"
        );
        let fraction = |x: f64| (x - lo) / (hi - lo);
        let mut spans = Vec::new();
        for i in degree..n {
            let (a, b) = (k[i], k[i + 1]);
            if a == b {
                continue;
            }
            // Blossom with degree-j copies of a followed by j copies of b.
            let mut q = Vec::new();
            for j in 0..=degree {
                let mut row = d.poles_mm[i - degree..=i].to_vec();
                for level in 1..=degree {
                    let u = if level <= degree - j { a } else { b };
                    for r in (level..=degree).rev() {
                        let l = i - degree + r;
                        let t = (u - k[l]) / (k[l + degree + 1 - level] - k[l]);
                        row[r] = blend(row[r - 1], row[r], t);
                    }
                }
                q.push(row[degree]);
            }
            ensure!(fraction(b) > fraction(a), "Knot interval too small");
            spans.push(Span {
                lo: fraction(a),
                hi: fraction(b),
                points: q,
            });
        }
        // Some closed Smooth fits return a separate, very short final
        // parameter span with full knot multiplicity. Include it in the
        // distance bound, but reject actual gaps between adjacent limits.
        ensure!(
            spans
                .windows(2)
                .all(|w| distance(*w[0].points.last().unwrap(), w[1].points[0]) <= 1e-8),
            "Discontinuous fit spline spans"
        );
        ensure!(
            distance(spans[0].points[0], points[0]) <= 1e-5
                && distance(
                    *spans.last().unwrap().points.last().unwrap(),
                    *points.last().unwrap()
                ) <= 1e-5,
            "Fit spline endpoint mismatch"
        );
        let mut parameters = vec![0.];
        let mut budget = 500000;
        for &p in &points[1..points.len() - 1] {
            let mut best = (1e-5, 0.);
            for s in &spans {
                if s.hi <= *parameters.last().unwrap() {
                    continue;
                }
                for (t, c) in [(s.lo, s.points[0]), (s.hi, *s.points.last().unwrap())] {
                    let d = distance(c, p);
                    if d < best.0 {
                        best = (d, t)
                    }
                }
                if best.0 <= 1e-10 {
                    break;
                }
                s.locate(p, &mut best, 0, &mut budget)?;
            }
            ensure!(
                best.0 < 1e-5 && best.1 > *parameters.last().unwrap() && best.1 < 1.,
                "Curve misses fit point {} by at least 0.00001 mm or has inconsistent point order. Try another fit method or cut",
                parameters.len() + 1
            );
            parameters.push(best.1);
        }
        parameters.push(1.);
        Ok(Self {
            spans,
            parameters,
            data: Value::Null,
        })
    }
    fn segment(&self, a: f64, b: f64) -> Polygon {
        let i = self
            .spans
            .partition_point(|s| s.hi <= (a + b) * 0.5)
            .min(self.spans.len() - 1);
        self.spans[i].interval(a, b)
    }
    pub(super) fn derivative_direction(&self, t: f64, from_left: bool) -> Result<P3> {
        let i = self
            .spans
            .partition_point(|s| s.hi < t || !from_left && s.hi == t);
        let span = self.spans.get(i).context("Missing tangent span")?;
        let local = ((t - span.lo) / (span.hi - span.lo)).clamp(0., 1.);
        // Drop the common positive scale degree / span width for directions.
        let polygon: Polygon = span.points.windows(2).map(|w| sub(w[1], w[0])).collect();
        select::unit(split(&polygon, local).1[0])
    }
    pub(super) fn tangent(&self, end: bool) -> Result<P3> {
        let p = if end {
            &self.spans.last().unwrap().points
        } else {
            &self.spans[0].points
        };
        let i = if end { p.len() - 1 } else { 1 };
        select::unit(sub(p[i], p[i - 1]))
    }
    pub(super) fn compare(&self, other: &Self, start: usize, limit: f64) -> Result<Deviation> {
        let mut deviation = Deviation::default();
        let mut budget = 200000;
        for (j, w) in other.parameters.windows(2).enumerate() {
            // On the return segment the original interval after parameter
            // 1 resumes at 0. No individual edge jumps across that seam.
            let i = (start + j) % (self.parameters.len() - 1);
            let (a, b) = (self.parameters[i], self.parameters[i + 1]);
            let (c, d) = (w[0], w[1]);
            let mut cuts = vec![0., 1.];
            for (basis, x, y) in [(self, a, b), (other, c, d)] {
                for s in &basis.spans {
                    if s.lo > x && s.lo < y {
                        cuts.push((s.lo - x) / (y - x));
                    }
                }
            }
            cuts.sort_by(f64::total_cmp);
            cuts.dedup();
            for pair in cuts.windows(2) {
                let map = |x: f64, y: f64| [pair[0], pair[1]].map(|f| x + f * (y - x));
                let [u, v] = map(a, b);
                let [r, s] = map(c, d);
                let left = self.segment(u, v);
                let right = other.segment(r, s);
                let n = left.len().max(right.len());
                let diff = elevate(left, n)
                    .into_iter()
                    .zip(elevate(right, n))
                    .map(|(x, y)| sub(x, y))
                    .collect::<Vec<_>>();
                deviation.bound(&diff, 0, &mut budget, limit)?;
            }
        }
        Ok(deviation)
    }
}

// Chord and control polygon bracket the arc length on every Bernstein span.
// Subdivide in local coordinates, even for a tiny native parameter range.
#[derive(Default, Clone, Copy)]
pub(super) struct ArcBounds {
    pub(super) lower: f64,
    pub(super) upper: f64,
}
impl ArcBounds {
    pub(super) fn value(self) -> f64 {
        (self.lower + self.upper) * 0.5
    }
    fn include(&mut self, pts: &[P3], eps: f64, depth: usize, budget: &mut usize) -> Result<()> {
        ensure!(
            *budget > 0 && depth <= 42,
            "Length refinement budget exceeded"
        );
        *budget -= 1;
        let lo = distance(pts[0], *pts.last().unwrap());
        let hi = pts
            .windows(2)
            .map(|w| distance(w[0], w[1]))
            .sum::<f64>()
            .max(lo);
        if hi - lo <= eps + 1e-9 * hi {
            self.lower += lo;
            self.upper += hi;
        } else {
            let (l, r) = split(pts, 0.5);
            self.include(&l, eps * 0.5, depth + 1, budget)?;
            self.include(&r, eps * 0.5, depth + 1, budget)?;
        }
        Ok(())
    }
}
impl std::iter::Sum for ArcBounds {
    fn sum<I: Iterator<Item = Self>>(iter: I) -> Self {
        iter.fold(Self::default(), |a, b| Self {
            lower: a.lower + b.lower,
            upper: a.upper + b.upper,
        })
    }
}
impl Basis {
    pub(super) fn at(&self, t: f64) -> P3 {
        let span = &self.spans[self
            .spans
            .partition_point(|s| s.hi <= t)
            .min(self.spans.len() - 1)];
        split(
            &span.points,
            ((t - span.lo) / (span.hi - span.lo)).clamp(0., 1.),
        )
        .1[0]
    }
    fn arc(&self, a: f64, b: f64, eps: f64, budget: &mut usize) -> Result<ArcBounds> {
        let mut bounds = ArcBounds::default();
        for s in &self.spans {
            if s.lo >= b {
                break;
            }
            let (u, v) = (a.max(s.lo), b.min(s.hi));
            if u < v {
                bounds.include(&s.interval(u, v), eps, 0, budget)?;
            }
        }
        Ok(bounds)
    }
    pub(super) fn station(
        &self,
        s: &FitStation,
        interval: ArcBounds,
        budget: &mut usize,
    ) -> Result<(f64, ArcBounds)> {
        let a = self.parameters[s.after - 1];
        let b = self.parameters[s.after];
        let eps = 1e-6 / self.spans.len() as f64;
        if let Some(f) = s.parameter_fraction {
            let t = a + f * (b - a);
            ensure!(a < t && t < b, "Station rounds to an endpoint");
            return Ok((t, self.arc(a, t, eps, budget)?));
        }
        let target = s
            .distance_mm
            .unwrap_or_else(|| interval.value() * s.length_fraction.unwrap());
        ensure!(
            target > 0. && target < interval.lower,
            "Distance must lie strictly within the original fit interval"
        );
        // Descend by arc length, then independently enclose the complete
        // requested prefix. Never use the raw native arc length for inversion.
        let (mut lo, mut hi, mut before) = (a, b, 0.);
        let tolerance = 2e-6 + 2e-9 * interval.upper;
        for _ in 0..60 {
            let mid = (lo + hi) * 0.5;
            if mid <= lo || mid >= hi {
                break;
            }
            let length = before + self.arc(lo, mid, eps / 16., budget)?.value();
            if (length - target).abs() <= tolerance * 0.1 {
                let prefix = self.arc(a, mid, eps, budget)?;
                ensure!(
                    prefix.lower >= target - tolerance && prefix.upper <= target + tolerance,
                    "Inconclusive station length"
                );
                return Ok((mid, prefix));
            }
            if length < target {
                lo = mid;
                before = length;
            } else {
                hi = mid;
            }
        }
        bail!("Insufficient parameter resolution at requested length")
    }
    pub(super) fn lengths(&self) -> Result<Vec<ArcBounds>> {
        let eps = 1e-5 / (self.spans.len() + self.parameters.len()) as f64;
        let mut budget = 1000000;
        let mut lengths = Vec::new();
        for w in self.parameters.windows(2) {
            let arc = self.arc(w[0], w[1], eps, &mut budget)?;
            ensure!(
                arc.upper.is_finite() && arc.lower > 0.,
                "Degenerate fit interval"
            );
            lengths.push(arc);
        }
        Ok(lengths)
    }
}

#[derive(Default)]
pub(super) struct Deviation {
    pub(super) lower: f64,
    pub(super) upper: f64,
}
impl Deviation {
    fn bound(&mut self, pts: &[P3], depth: usize, budget: &mut usize, limit: f64) -> Result<()> {
        ensure!(*budget > 0, "Deviation refinement budget exceeded");
        *budget -= 1;
        let upper = pts.iter().map(|&p| norm(p)).fold(0., f64::max);
        let (a, b) = split(pts, 0.5);
        self.lower = self
            .lower
            .max(norm(pts[0]))
            .max(norm(b[0]))
            .max(norm(*pts.last().unwrap()));
        let tolerance = if self.lower <= limit && upper > limit {
            1e-9
        } else {
            1e-6 + upper * 1e-9
        };
        if upper <= self.lower + tolerance || depth >= 30 {
            self.upper = self.upper.max(upper);
        } else {
            let (first, last) = if norm(a[0]).total_cmp(&norm(*b.last().unwrap())) == Ordering::Less
            {
                (b, a)
            } else {
                (a, b)
            };
            self.bound(&first, depth + 1, budget, limit)?;
            self.bound(&last, depth + 1, budget, limit)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::com::SplineData;
    fn shape(order: i32, poles_mm: Polygon, knots: Vec<f64>) -> SplineData {
        SplineData {
            order,
            poles_mm,
            knots,
            weights: None,
            closed: false,
            periodic: false,
            planar: true,
        }
    }
    #[test]
    fn arc_length_bounds_enclose_parabola_and_returning_line() -> Result<()> {
        let pts = [[0.; 3], [0.5, 0., 0.], [1., 1., 0.]];
        let mut arc = ArcBounds::default();
        arc.include(&pts, 1e-6, 0, &mut 100000)?;
        // Integral of sqrt(1+4x²) over [0,1].
        let exact = 5f64.sqrt() * 0.5 + 2f64.asinh() * 0.25;
        assert!(arc.lower <= exact && arc.upper >= exact && arc.upper - arc.lower < 1.01e-6);
        let mut folded = ArcBounds::default();
        folded.include(&[[0.; 3], [0., 3., 4.], [0.; 3]], 1e-6, 0, &mut 100000)?;
        assert_eq!((folded.lower, folded.upper), (5., 5.));
        Ok(())
    }
    #[test]
    fn terminal_clamp_and_wraparound_bound() {
        let [a, b, c] = [[0.; 3], [2., 0., 0.], [2., 2., 0.]];
        let mut data = shape(2, vec![a, b, c, a], vec![0., 0., 0.25, 0.75]);
        assert!(complete_terminal_knots(&mut data, 0., 1.).is_err());
        data.closed = true;
        data.periodic = true;
        assert!(complete_terminal_knots(&mut data, 0., 1.).unwrap());
        assert!(!complete_terminal_knots(&mut data, 0., 1.).unwrap());
        let orig = Basis::new(&data, &[a, b, c, a]).unwrap();
        let child = shape(2, vec![c, a, b], vec![0., 0., 0.33, 1., 1.]);
        let other = Basis::new(&child, &[c, a, b]).unwrap();
        assert!(orig.compare(&other, 2, 1e-7).unwrap().upper < 1e-12);
    }
    #[test]
    fn short_terminal_span_cannot_hide_an_excursion_or_gap() {
        let [a, b, c] = [[0.; 3], [2., 0., 0.], [1., 2., 0.]];
        let mut data = shape(
            2,
            vec![a, b, c, c, [1., 20., 0.], a],
            vec![0., 0., 0.3, 1., 1., 1.00000001, 1.00000002, 1.00000002],
        );
        data.closed = true;
        let orig = Basis::new(&data, &[a, b, c, a]).unwrap();
        let child = shape(2, vec![c, a], vec![0., 0., 1., 1.]);
        let other = Basis::new(&child, &[c, a]).unwrap();
        assert!(orig.compare(&other, 2, 1.).unwrap().lower > 18.);
        data.poles_mm[3][1] += 0.01;
        assert!(Basis::new(&data, &[a, b, c, a]).is_err());
    }
    #[test]
    fn rejects_near_miss_without_exhausting_the_search_budget() {
        let mut budget = 200;
        let span = Span {
            lo: 0.,
            hi: 1.,
            points: vec![[0.; 3], [10., 10., 0.]],
        };
        let mut best = (1e-5, 0.);
        span.locate([3., 3.000016, 0.], &mut best, 0, &mut budget)
            .unwrap();
        assert_eq!(best.0, 1e-5);
        span.locate([3., 3., 0.], &mut best, 0, &mut budget)
            .unwrap();
        assert!(best.0 < 1e-9);
    }
    #[test]
    fn measures_interior_bulge_between_equal_endpoints() {
        let [a, b] = [[0.; 3], [2., 0., 0.]];
        let curved = shape(3, vec![a, [1., 2., 0.], b], vec![2., 2., 2., 6., 6., 6.]);
        let linear = shape(2, vec![a, b], vec![0., 0., 1., 1.]);
        let delta = Basis::new(&curved, &[a, b])
            .unwrap()
            .compare(&Basis::new(&linear, &[a, b]).unwrap(), 0, 0.9)
            .unwrap();
        assert_eq!((delta.lower, delta.upper), (1., 1.));
    }
    #[test]
    fn matches_fit_intervals_across_nonuniform_knots() {
        let pts = [[0.; 3], [2., 1., 0.], [3., 0., 0.]];
        let mut d = shape(2, pts.to_vec(), vec![0., 0., 0.2, 1., 1.]);
        let curve = Basis::new(&d, &pts).unwrap();
        d.knots[2] = 0.8;
        let other = Basis::new(&d, &pts).unwrap();
        assert!(curve.compare(&other, 0, 1e-7).unwrap().upper < 1e-12);
        d.weights = Some(vec![1., 2., 1.]);
        assert!(Basis::new(&d, &pts).is_err());
        d.weights = None;
        d.periodic = true;
        assert!(Basis::new(&d, &pts).is_err());
    }
}

#[cfg(test)]
mod station_tests {
    use super::*;
    #[test]
    fn arc_length_is_not_a_parameter_fraction() -> Result<()> {
        // Quadratic Bezier x=100 t². Half length lies at sqrt(.5).
        let basis = Basis {
            spans: vec![Span {
                lo: 0.,
                hi: 1.,
                points: vec![[0.; 3], [0.; 3], [100., 0., 0.]],
            }],
            parameters: vec![0., 1.],
            data: Value::Null,
        };
        let whole = basis.lengths()?[0];
        let mut station = FitStation {
            after: 1,
            parameter_fraction: None,
            length_fraction: Some(0.5),
            distance_mm: None,
        };
        let (u, d) = basis.station(&station, whole, &mut 10000)?;
        assert!((u - 0.5_f64.sqrt()).abs() < 1e-8);
        assert!((basis.at(u)[0] - 50.).abs() < 1e-6 && (d.value() - 50.).abs() < 1e-6);
        station.length_fraction = None;
        station.parameter_fraction = Some(0.5);
        assert_eq!(basis.station(&station, whole, &mut 10000)?.1.value(), 25.);
        station.parameter_fraction = None;
        station.distance_mm = Some(100.);
        assert!(basis.station(&station, whole, &mut 10000).is_err());
        Ok(())
    }
    #[test]
    fn inverting_a_short_high_speed_span() -> Result<()> {
        let knots = [0., 0.999999, 1.];
        let x = [0., 1., 101.];
        let basis = Basis {
            spans: (0..2)
                .map(|i| Span {
                    lo: knots[i],
                    hi: knots[i + 1],
                    points: vec![[x[i], 0., 0.], [x[i + 1], 0., 0.]],
                })
                .collect(),
            parameters: vec![0., 1.],
            data: Value::Null,
        };
        let whole = basis.lengths()?[0];
        let station = FitStation {
            after: 1,
            parameter_fraction: None,
            length_fraction: None,
            distance_mm: Some(21.),
        };
        let (u, d) = basis.station(&station, whole, &mut 10000)?;
        assert!(
            u > knots[1] && (basis.at(u)[0] - 21.).abs() < 1e-6 && (d.value() - 21.).abs() < 1e-6
        );
        Ok(())
    }
}
