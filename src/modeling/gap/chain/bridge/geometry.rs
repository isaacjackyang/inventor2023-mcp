//! Screen the complete boundary, including both straight connectors.
//! A preview strip is not the Inventor kernel's interpolating patch.
use super::*;
use crate::modeling::{
    cage::cross,
    select::{norm, unit},
};

const SEGMENTS: usize = 512;
#[derive(Clone)]
pub(super) struct Trace {
    pub points: Vec<P3>,
    cuts: Vec<f64>,
    pub length: f64,
    pub error: f64,
}
impl Trace {
    pub fn build(chain: &Chain<'_>, error: f64, deadline: Instant) -> Result<Self> {
        ensure!(!chain.closed, "Each side must be an open chain");
        Self::sample(chain, error, deadline)
    }
    pub(super) fn sample(chain: &Chain<'_>, error: f64, deadline: Instant) -> Result<Self> {
        let mut points = vec![chain.links[0].end(false)];
        let mut cuts = vec![0.];
        let mut length = 0.;
        let mut deviation = 0_f64;
        for edge in &chain.links {
            let mut todo = vec![(0., 1., edge.end(false), edge.end(true))];
            while let Some((u, v, a, b)) = todo.pop() {
                ensure!(Instant::now() < deadline, "Bridge sampling time limit");
                let chord = distance(a, b);
                let arc = edge.arc(u, v)?;
                ensure!(
                    arc.is_finite() && arc > 0. && chord <= arc + 1e-8 * (1. + arc),
                    "Inconsistent arc length"
                );
                // For fraction f by arc length, the error to linear chord
                // interpolation is <= sqrt(f*(1-f)*(arc^2-chord^2)).
                let s = arc.max(chord) + 1e-9 * (1. + arc);
                let sag = if edge.native.is_none() {
                    0.
                } else {
                    0.5 * ((s - chord) * (s + chord)).sqrt()
                };
                if sag > error
                    || (chain.closed
                        && edge.native.is_some()
                        && chain.links.len() <= 2
                        && v - u > 0.25)
                {
                    let m = (u + v) * 0.5;
                    ensure!(
                        m > u && m < v && points.len() + todo.len() < SEGMENTS,
                        "Bridge requires over {SEGMENTS} segments per side. Increase chord_error_mm or shorten the chain"
                    );
                    let p = edge.point(m)?;
                    todo.push((m, v, p, b));
                    todo.push((u, m, a, p));
                    continue;
                }
                ensure!(
                    points.len() <= SEGMENTS,
                    "Bridge exceeds {SEGMENTS} segments per side"
                );
                ensure!(chord > 1e-9, "Degenerate segment on a bridge rail");
                deviation = deviation.max(sag + distance(*points.last().unwrap(), a));
                length += arc;
                cuts.push(length);
                points.push(b);
            }
        }
        ensure!(
            length.is_finite() && length > JOIN,
            "Degenerate bridge rail length"
        );
        for d in &mut cuts {
            *d /= length
        }
        ensure!(
            cuts.windows(2).all(|p| p[0] < p[1]),
            "Insufficient parameter precision"
        );
        Ok(Self {
            points,
            cuts,
            length,
            error: deviation,
        })
    }
    pub fn ends(&self) -> [P3; 2] {
        [self.points[0], *self.points.last().unwrap()]
    }
    fn flip(&mut self) {
        self.points.reverse();
        self.cuts.reverse();
        for f in &mut self.cuts {
            *f = 1. - *f
        }
    }
    fn at(&self, t: f64) -> P3 {
        if t <= 0. {
            return self.points[0];
        }
        if t >= 1. {
            return *self.points.last().unwrap();
        }
        let k = self.cuts.partition_point(|f| *f < t);
        let a = self.points[k - 1];
        let b = self.points[k];
        let f = (t - self.cuts[k - 1]) / (self.cuts[k] - self.cuts[k - 1]);
        std::array::from_fn(|i| a[i] + (b[i] - a[i]) * f)
    }
}

fn signed(a: P3, b: P3, c: P3, n: P3) -> f64 {
    dot(cross(sub(b, a), sub(c, a)), n)
}

pub(super) fn boundary(points: &[P3]) -> Result<(P3, f64, f64)> {
    let origin = points[0];
    ensure!(
        points.len() >= 3,
        "The bridge has fewer than three distinct boundary points"
    );
    let mut area = [0.; 3];
    let count = points.len();
    for i in 0..count {
        let v = cross(sub(points[i], origin), sub(points[(i + 1) % count], origin));
        area = std::array::from_fn(|j| area[j] + v[j]);
    }
    let normal = unit(area).context("Crossed or degenerate projected bridge boundary")?;
    let plane_error = points
        .iter()
        .map(|p| dot(sub(*p, origin), normal).abs())
        .fold(0., f64::max);
    let mut uv = vec![];
    let axis = if normal[0].abs() < 0.8 {
        [1., 0., 0.]
    } else {
        [0., 1., 0.]
    };
    let u = unit(cross(normal, axis))?;
    let v = cross(normal, u);
    for p in points {
        let d = sub(*p, origin);
        uv.push([dot(d, u), dot(d, v), 0.]);
    }
    for i in 0..count {
        let a = uv[i];
        let b = uv[(i + 1) % count];
        let c = uv[(i + 2) % count];
        ensure!(distance(a, b) > 1e-8, "Edge collapses in bridge projection");
        let z = [0., 0., 1.];
        ensure!(
            signed(a, b, c, z).abs() > 1e-10 || dot(sub(a, b), sub(c, b)) <= 0.,
            "Bridge doubles back at a corner"
        );
        for j in i + 2..count {
            if i == 0 && j == count - 1 {
                continue;
            }
            let p = uv[j];
            let q = uv[(j + 1) % count];
            if (0..2).any(|k| {
                a[k].max(b[k]) + 1e-9 < p[k].min(q[k]) || p[k].max(q[k]) + 1e-9 < a[k].min(b[k])
            }) {
                continue;
            }
            let same_side = |x: f64, y: f64| x.min(y) > 1e-10 || x.max(y) < -1e-10;
            ensure!(
                same_side(signed(a, b, p, z), signed(a, b, q, z))
                    || same_side(signed(p, q, a, z), signed(p, q, b, z)),
                "Projected bridge edges {} and {} intersect or touch",
                i + 1,
                j + 1
            );
        }
    }
    Ok((normal, norm(area) / 2., plane_error))
}

pub(super) struct Layout {
    pub reverse: bool,
    pub connectors: [Option<[P3; 2]>; 2],
    pub outline: Vec<P3>,
    pub projected: f64,
    pub report: Value,
    cost: f64,
}

fn evaluate(a: &Trace, b: &Trace, reverse: bool, limit: f64) -> Result<Layout> {
    let mut b = b.clone();
    if reverse {
        b.flip()
    }
    let [p, q] = a.ends();
    let [r, s] = b.ends();
    let connectors = [[q, s], [r, p]].map(|[x, y]| (distance(x, y) > JOIN).then_some([x, y]));
    let mut outline = a.points.clone();
    let start = usize::from(connectors[0].is_none());
    let end = usize::from(connectors[1].is_none());
    outline.extend(
        b.points
            .iter()
            .rev()
            .skip(start)
            .take(b.points.len() - start - end)
            .copied(),
    );
    let (normal, projected, plane_error) = boundary(&outline)?;
    let mut fractions = a.cuts.clone();
    fractions.extend(&b.cuts);
    fractions.sort_by(f64::total_cmp);
    fractions.dedup();
    let mut peak = 0.;
    let mut peak_at = 0.;
    let mut strip_area = 0.;
    let mut stations = Vec::with_capacity(fractions.len());
    for &f in &fractions {
        let x = a.at(f);
        let y = b.at(f);
        let width = distance(x, y);
        if width > peak {
            peak = width;
            peak_at = f
        }
        if f > 1e-10 && f < 1. - 1e-10 {
            ensure!(width > JOIN, "Bridge rails meet at an interior station");
        }
        stations.push([x, y]);
    }
    for pair in stations.windows(2) {
        let [[x, y], [u, v]] = [pair[0], pair[1]];
        let left = cross(sub(u, x), sub(v, x));
        let right = cross(sub(v, x), sub(y, x));
        ensure!(
            dot(left, normal) >= -1e-9 && dot(right, normal) >= -1e-9,
            "Arc-length pairing folds the preview strip"
        );
        strip_area += (norm(left) + norm(right)) * 0.5;
    }
    let upper = peak + a.error + b.error;
    ensure!(
        upper <= limit,
        "Paired span upper bound {upper} mm exceeds max_span_mm {limit}. Refine chord_error_mm or check the selection"
    );
    let cost = distance(q, s) + distance(r, p);
    let report = json!({"reverse_second":reverse,"connectors_mm":connectors,"connector_count":connectors.iter().flatten().count(),
        "rail_lengths_mm":[a.length,b.length],"connector_total_mm":cost,"sampled_max_span_mm":peak,"span_upper_mm":upper,
        "sample_peak_fraction":peak_at,"chord_error_bounds_mm":[a.error,b.error],
        "projected_area_mm2":projected,"preview_strip_area_mm2":strip_area,"normal":normal,
        "max_sample_plane_distance_mm":plane_error,"outline_mm":outline,"sample_count":fractions.len()});
    Ok(Layout {
        reverse,
        connectors,
        outline,
        projected,
        report,
        cost,
    })
}

pub(super) fn choose(a: &Trace, b: &Trace, mode: BridgePairing, limit: f64) -> Result<Layout> {
    match mode {
        BridgePairing::Forward => evaluate(a, b, false, limit),
        BridgePairing::Reverse => evaluate(a, b, true, limit),
        BridgePairing::Auto => match (evaluate(a, b, false, limit), evaluate(a, b, true, limit)) {
            (Ok(x), Ok(y)) => {
                ensure!(
                    (x.cost - y.cost).abs() > JOIN,
                    "Ambiguous bridge direction. Specify forward or reverse"
                );
                Ok(if x.cost < y.cost { x } else { y })
            }
            (Ok(v), _) | (_, Ok(v)) => Ok(v),
            (Err(f), Err(r)) => bail!("No valid bridge pairing. Forward: {f:#}. Reverse: {r:#}"),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn rail(points: &[P3]) -> Trace {
        let links = points
            .windows(2)
            .enumerate()
            .map(|(i, p)| Link {
                id: i + 1,
                native: None,
                ends: [p[0], p[1]],
                length: distance(p[0], p[1]),
                reversed: false,
            })
            .collect();
        let c = Chain::orient(links).unwrap();
        Trace::build(&c, 0.01, Instant::now() + Duration::from_secs(5)).unwrap()
    }
    #[test]
    fn skew_staggered_and_reversed_strips() {
        for n in 1..=16 {
            for m in 1..=16 {
                let base = |i: usize, total: usize, z: f64| {
                    let f = (i * i) as f64 / (total * total) as f64;
                    [17. + 18. * f, 12. + 24. * f, 6. + z]
                };
                let a = rail(&(0..=n).map(|i| base(i, n, 0.)).collect::<Vec<_>>());
                let b = rail(&(0..=m).rev().map(|i| base(i, m, 6.)).collect::<Vec<_>>());
                let g = choose(&a, &b, BridgePairing::Auto, 6.01).unwrap();
                assert!(g.reverse);
                assert_eq!(g.report["connector_count"], 2);
                assert!((g.projected - 180.).abs() < 1e-8);
                assert!((g.report["preview_strip_area_mm2"].as_f64().unwrap() - 180.).abs() < 1e-8);
                assert!(choose(&a, &b, BridgePairing::Forward, 40.).is_err());
                assert!(choose(&a, &b, BridgePairing::Reverse, 5.9).is_err());
            }
        }
    }

    #[test]
    fn shared_endpoints_do_not_create_zero_length_links() {
        let (a, b, c, d) = ([0., 0., 0.], [10., 0., 0.], [10., 6., 0.], [0., 6., 0.]);
        let one = choose(&rail(&[a, b]), &rail(&[a, d]), BridgePairing::Auto, 15.).unwrap();
        assert_eq!(one.report["connector_count"], 1);
        assert_eq!(one.projected, 30.);
        let none = choose(
            &rail(&[a, b, c]),
            &rail(&[a, d, c]),
            BridgePairing::Forward,
            20.,
        )
        .unwrap();
        assert_eq!(none.report["connector_count"], 0);
        assert_eq!(none.projected, 60.);
        assert_eq!(none.outline.len(), 4);
    }
    #[test]
    fn no_fold_or_touch_and_no_endpoint_only_limit() {
        let p = |x, y| [x, y, 0.];
        let a = rail(&[p(0., 0.), p(10., 0.)]);
        let high = rail(&[p(0., 2.), p(5., 16.), p(10., 2.)]);
        assert!(choose(&a, &high, BridgePairing::Auto, 10.).is_err());
        for pts in [
            vec![p(0., 1.), p(5., -3.), p(10., 2.)],
            vec![p(0., 1.), p(5., 0.), p(10., 2.)],
            vec![p(0., 1.), p(7., 3.), p(5., 3.), p(10., 1.)],
            vec![p(0., 1.), p(7., 1.), p(5., 1.), p(10., 1.)],
        ] {
            assert!(
                choose(&a, &rail(&pts), BridgePairing::Auto, 30.).is_err(),
                "{pts:?}"
            );
        }
    }
    #[test]
    fn nonplanar_preview_has_separate_area_estimate() {
        let a = rail(&[[0., 0., 0.], [20., 0., 0.]]);
        let b = rail(&[[0., 5., 0.], [20., 5., 3.]]);
        let layout = choose(&a, &b, BridgePairing::Auto, 6.).unwrap();
        assert!(
            layout.report["max_sample_plane_distance_mm"]
                .as_f64()
                .unwrap()
                > 0.1
        );
        assert!(layout.report["preview_strip_area_mm2"].as_f64().unwrap() > layout.projected);
        let mut approx = b;
        approx.error = 0.2;
        assert!(choose(&a, &approx, BridgePairing::Auto, 6.).is_err());
    }
}
