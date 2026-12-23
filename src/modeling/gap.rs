//! Two-sided maximum nearest-edge distance, optionally bounded between stations.
use super::*;
pub(super) mod chain;
pub use chain::bridge::*;
pub use chain::matching::*;
use chain::{Chain, Member, measure_chains};

#[derive(Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum EdgeSelection {
    Index(i32),
    Chain(Vec<Member>),
}
use select::distance;
use std::{
    cmp::Ordering,
    collections::BinaryHeap,
    time::{Duration, Instant},
};

request!(EdgeGap{
    source:Source,first:BodyRef,first_edge:EdgeSelection,second:BodyRef,second_edge:EdgeSelection,
    /// Initial intervals per edge. 2..256, default 32 for a pair or 8 for chains.
    intervals:Option<usize>,tolerance_mm:f64,
    /// Target bound width in mm (1e-6..100). Required when either edge is an array.
    max_error_mm:Option<f64>,
    /// Includes initial endpoints. Up to 4097 per direction. Requires max_error_mm.
    max_samples:Option<usize>
});

#[derive(Clone, Copy)]
struct Hit {
    point: P3,
    closest: P3,
    gap: f64,
    from: usize,
    to: usize,
    line_target: bool,
}
impl Hit {
    fn new(point: P3, closest: P3) -> Result<Self> {
        let gap = distance(point, closest);
        ensure!(gap.is_finite(), "Invalid closest point");
        Ok(Self {
            point,
            closest,
            gap,
            from: 1,
            to: 1,
            line_target: false,
        })
    }
}
#[derive(Clone, Copy)]
struct Station {
    piece: usize,
    t: f64,
    hits: [Hit; 2],
}
impl Station {
    fn paired(self) -> f64 {
        distance(self.hits[0].point, self.hits[1].point)
    }
}

#[derive(Clone)]
struct Native<'a> {
    app: &'a Obj,
    edge: Obj,
    eval: Obj,
    range: [f64; 2],
    line: bool,
}
impl<'a> Native<'a> {
    fn new(app: &'a Obj, edge: Obj) -> Result<Self> {
        let eval = edge.obj("Evaluator")?;
        let range = eval.out_numbers::<2>("GetParamExtents")?;
        ensure!(range[1] > range[0], "Empty edge interval");
        let line = matches!(edge.int("GeometryType")?, 5122 | 5123);
        Ok(Self {
            app,
            edge,
            eval,
            range,
            line,
        })
    }
    fn param(&self, t: f64) -> f64 {
        let [lo, hi] = self.range;
        if t == 0. {
            lo
        } else if t == 1. {
            hi
        } else {
            lo + (hi - lo) * t
        }
    }
    fn project(&self, p: P3) -> Result<Hit> {
        let q = model_point(self.app, p)?;
        let mut hit = Hit::new(
            p,
            xyz(&self.edge.make("GetClosestPointTo", vec![q.as_arg()])?)?,
        )?;
        hit.line_target = self.line;
        Ok(hit)
    }
    fn point(&self, t: f64) -> Result<P3> {
        self.eval.curve_value(self.param(t), false)
    }
    fn arc(&self, a: f64, b: f64) -> Result<f64> {
        let lo = self.param(a);
        let hi = self.param(b);
        self.eval.length_mm(lo.min(hi), lo.max(hi))
    }
}

struct Span {
    a: Station,
    b: Station,
    upper: f64,
}
impl PartialEq for Span {
    fn eq(&self, rhs: &Self) -> bool {
        self.cmp(rhs) == Ordering::Equal
    }
}
impl Eq for Span {}
impl PartialOrd for Span {
    fn partial_cmp(&self, rhs: &Self) -> Option<Ordering> {
        Some(self.cmp(rhs))
    }
}
impl Ord for Span {
    fn cmp(&self, rhs: &Self) -> Ordering {
        self.upper
            .total_cmp(&rhs.upper)
            .then_with(|| self.a.t.total_cmp(&rhs.a.t))
    }
}

fn span(a: Station, b: Station, lengths: [f64; 2], lines: [bool; 2]) -> Result<Span> {
    let mut directed: f64 = 0.;
    let mut matched = a.paired().max(b.paired());
    for i in 0..2 {
        let p = a.hits[i];
        let q = b.hits[i];
        let chord = distance(p.point, q.point);
        let arc = lengths[i];
        ensure!(arc.is_finite() && arc >= 0., "Invalid edge length");
        let guard = 1e-8 * (1. + arc);
        ensure!(
            chord <= arc + guard && (p.gap - q.gap).abs() <= chord + guard,
            "Native length or closest point inconsistent with chord"
        );
        ensure!(
            p.gap <= a.paired() + guard && q.gap <= b.paired() + guard,
            "Native closest point farther than paired witness"
        );
        // The arc lies in the ellipse with the two endpoints as foci.
        // Its semi-minor axis bounds both arc-to-chord and chord-to-arc distance.
        let l = arc.max(chord) + guard;
        let sag = if lines[i] {
            0.
        } else {
            0.5 * ((l - chord) * (l + chord)).sqrt()
        };
        matched += sag;
        // Distance to a fixed set changes by at most the distance travelled.
        // A straight target is convex, so the chord maximum is at an endpoint.
        let d = p.gap.max(q.gap);
        let mut u = ((p.gap + q.gap + l) * 0.5).max(d);
        if p.line_target && q.line_target && p.to == q.to {
            u = u.min(d + sag);
        }
        directed = directed.max(u);
    }
    Ok(Span {
        a,
        b,
        upper: directed.min(matched),
    })
}

struct Report {
    count: usize,
    worst: [Hit; 2],
    squares: [f64; 2],
}
impl Report {
    fn observe(&mut self, s: Station) {
        self.count += 1;
        for (i, h) in s.hits.into_iter().enumerate() {
            if h.gap > self.worst[i].gap {
                self.worst[i] = h;
            }
            self.squares[i] += h.gap * h.gap;
        }
    }
    fn lower(&self) -> f64 {
        self.worst[0].gap.max(self.worst[1].gap)
    }
    fn row(&self, i: usize) -> Value {
        let h = self.worst[i];
        json!({"samples":self.count,"worst_pair_mm":[h.point,h.closest],"max_mm":h.gap,
            "rms_mm":(self.squares[i]/self.count as f64).sqrt()})
    }
}

struct Settings {
    error: f64,
    limit: usize,
    deadline: Instant,
}
fn refine(
    report: &mut Report,
    initial: &[Station],
    settings: Settings,
    sample: impl Fn(usize, f64) -> Result<Station>,
    bound: impl Fn(Station, Station) -> Result<Span>,
) -> Result<(f64, &'static str)> {
    let mut heap = BinaryHeap::new();
    for pair in initial.windows(2) {
        if pair[0].piece == pair[1].piece {
            heap.push(bound(pair[0], pair[1])?);
        }
    }
    loop {
        let top = heap.peek().context("Missing edge spans")?;
        let upper = top.upper.max(report.lower());
        if upper - report.lower() <= settings.error {
            return Ok((upper, "precision"));
        }
        if report.count >= settings.limit {
            return Ok((upper, "sample_limit"));
        }
        if Instant::now() >= settings.deadline {
            return Ok((upper, "time_limit"));
        }
        let (a, b) = (top.a, top.b);
        let mid = (a.t + b.t) * 0.5;
        if mid <= a.t || mid >= b.t {
            return Ok((upper, "parameter_limit"));
        }
        let m = sample(a.piece, mid)?;
        report.observe(m);
        heap.pop();
        heap.push(bound(a, m)?);
        heap.push(bound(m, b)?);
    }
}

fn verdict(low: f64, high: f64, tol: f64) -> &'static str {
    if low > tol {
        "outside"
    } else if high <= tol {
        "within"
    } else {
        "unresolved"
    }
}
pub fn edge_gap(p: EdgeGap) -> Result<Value> {
    p.first.validate()?;
    p.second.validate()?;
    let a = p.first_edge.resolve(&p.first)?;
    let b = p.second_edge.resolve(&p.second)?;
    let chains = !matches!(
        (&p.first_edge, &p.second_edge),
        (EdgeSelection::Index(_), EdgeSelection::Index(_))
    );
    ensure!(
        !chains || p.max_error_mm.is_some(),
        "An edge chain requires max_error_mm"
    );
    let steps = p.intervals.unwrap_or(if chains { 8 } else { 32 });
    ensure!((2..=256).contains(&steps), "Use 2..256 intervals");
    ensure!(
        p.tolerance_mm > 0. && p.tolerance_mm <= 100.,
        "Use a positive tolerance up to 100 mm"
    );
    let limit = p.max_samples.unwrap_or(1025);
    ensure!(
        p.max_error_mm.is_some() || p.max_samples.is_none(),
        "max_samples requires max_error_mm"
    );
    if let Some(e) = p.max_error_mm {
        ensure!((1e-6..=100.).contains(&e), "Invalid max_error_mm");
        ensure!(
            limit > steps && limit <= 4097,
            "Use intervals+1 to 4097 samples"
        );
    }
    let deadline = Instant::now() + Duration::from_secs(35);
    p.source.read(|app, _, c| {
        let load =
            |&(body, i): &(&BodyRef, i32)| Native::new(app, body.get(c)?.obj("Edges")?.item(i)?);
        let options = p.max_error_mm.map(|error| Settings {
            error,
            limit,
            deadline,
        });
        if chains {
            let first = Chain::build(a.iter().map(load))?;
            let second = Chain::build(b.iter().map(load))?;
            return Ok(measure_chains(
                first,
                second,
                steps,
                p.tolerance_mm,
                options.context("Missing chain precision")?,
            )?
            .data);
        }
        Ok(scan(load(&a[0])?, load(&b[0])?, steps, p.tolerance_mm, options)?.data)
    })
}

struct GapResult {
    data: Value,
    interval: Option<(f64, f64)>,
}

fn scan(
    first: Native<'_>,
    mut second: Native<'_>,
    steps: usize,
    tolerance: f64,
    settings: Option<Settings>,
) -> Result<GapResult> {
    let left = first.eval.edge_samples(steps)?;
    let mut right = second.eval.edge_samples(steps)?;
    let cost = |flip: bool| {
        left.iter()
            .enumerate()
            .map(|(i, &x)| distance(x, right[if flip { steps - i } else { i }]))
            .sum::<f64>()
    };
    if settings.is_some() && cost(true) < cost(false) {
        right.reverse();
        second.range.reverse();
    }
    let station = |t, x, y| -> Result<Station> {
        Ok(Station {
            piece: 0,
            t,
            hits: [second.project(x)?, first.project(y)?],
        })
    };
    let mut seed = Vec::with_capacity(steps + 1);
    for (i, (a, b)) in left.into_iter().zip(right).enumerate() {
        seed.push(station(i as f64 / steps as f64, a, b)?);
    }
    let mut report = Report {
        count: 0,
        worst: seed[0].hits,
        squares: [0.; 2],
    };
    for &s in &seed {
        report.observe(s);
    }
    let mut result = json!({"scope":"Uniform curve parameter samples in both directions against native closest points, including endpoints. Local gaps between samples may be missed."});
    let mut interval = None;
    if let Some(options) = settings {
        let error = options.error;
        let (high, reason) = if first.edge.same(&second.edge)? {
            (report.lower(), "same_edge")
        } else {
            refine(
                &mut report,
                &seed,
                options,
                |_, t| station(t, first.point(t)?, second.point(t)?),
                |a, b| {
                    span(
                        a,
                        b,
                        [first.arc(a.t, b.t)?, second.arc(a.t, b.t)?],
                        [first.line, second.line],
                    )
                },
            )?
        };
        let low = report.lower();
        interval = Some((low, high));
        result = json!({"bounds_mm":[low,high],"uncertainty_mm":high-low,
                "converged":high-low<=error,"stopped_by":reason,
                "tolerance_status":verdict(low,high,tolerance),
                "scope":"Symmetric maximum nearest distance over both trimmed edges, conditional on native arc length and closest point accuracy. RMS is unweighted over adaptive stations. Use tolerance_status for the whole edges."});
    }
    result["first_to_second"] = report.row(0);
    result["second_to_first"] = report.row(1);
    result["max_sample_gap_mm"] = json!(report.lower());
    result["within_sample_tolerance"] = json!(report.lower() <= tolerance);
    Ok(GapResult {
        data: result,
        interval,
    })
}

#[derive(Deserialize, serde::Serialize, JsonSchema)]
#[serde(untagged)]
pub enum SeamSide {
    Single([i32; 2]),
    Chain(Vec<[i32; 2]>),
}
impl SeamSide {
    fn edges(&self) -> &[[i32; 2]] {
        match self {
            Self::Single(pair) => std::slice::from_ref(pair),
            Self::Chain(edges) => edges,
        }
    }
}
request!(StitchFit{
    /// Each seam has two sides. A side is [work_surface,edge] or an ordered array of up to 16 such pairs. One sheet body per surface.
    seams:Vec<[SeamSide;2]>,
    max_error_mm:f64,
    margin_mm:f64,
    require_solid:Option<bool>
});
impl StitchFit {
    pub(super) fn validate(&self, ids: &[i32], cap: f64, keep: bool) -> Result<()> {
        ensure!((1..=12).contains(&self.seams.len()), "Select 1..12 seams");
        ensure!(
            (1e-6..=cap).contains(&self.max_error_mm) && (1e-6..=cap).contains(&self.margin_mm),
            "Precision and positive margin must fit tolerance_mm"
        );
        ensure!(
            !(keep && self.require_solid.unwrap_or(false)),
            "Cannot maintain a surface and require a solid"
        );
        let mut seen = HashSet::new();
        let mut groups = Vec::new();
        for pair in &self.seams {
            let mut group = HashSet::new();
            for side in pair {
                ensure!(
                    (1..=chain::MAX).contains(&side.edges().len()),
                    "Select 1..16 edges per seam side"
                );
            }
            ensure!(
                !pair[0]
                    .edges()
                    .iter()
                    .any(|a| pair[1].edges().iter().any(|b| a[0] == b[0])),
                "Select two different work surfaces or disjoint groups of surfaces"
            );
            for side in pair {
                for &[w, e] in side.edges() {
                    ensure!(ids.contains(&w), "Unlisted work surface {w}");
                    check::index(e)?;
                    ensure!(seen.insert((w, e)), "Repeated seam edge {w}/{e}");
                    group.insert(w);
                }
            }
            groups.push(group);
        }
        let mut connected = groups[0].clone();
        for _ in &groups {
            for group in &groups {
                if !group.is_disjoint(&connected) {
                    connected.extend(group);
                }
            }
        }
        ensure!(
            ids.iter().all(|w| connected.contains(w)),
            "Seams must connect all selected surfaces"
        );
        Ok(())
    }
    pub(super) fn measure(&self, x: &Ctx<'_>, cap: f64) -> Result<(f64, Value)> {
        let deadline = Instant::now() + Duration::from_secs(30);
        let edge = |[w, e]: [i32; 2]| -> Result<Obj> {
            let bodies = x.c.obj("WorkSurfaces")?.item(w)?.obj("SurfaceBodies")?;
            ensure!(
                bodies.int("Count")? == 1,
                "Work surface {w} must have a single body"
            );
            let item = bodies.item(1)?.obj("Edges")?.item(e)?;
            ensure!(
                item.obj("Faces")?.int("Count")? == 1,
                "Not a boundary edge {w}/{e}"
            );
            Ok(item)
        };
        let mut tolerance: f64 = 0.;
        let mut rows = vec![];
        for (i, pair) in self.seams.iter().enumerate() {
            ensure!(Instant::now() < deadline, "Stitch measurement time limit");
            let options = Settings {
                error: self.max_error_mm,
                limit: 1025,
                deadline,
            };
            let load = |id: &[i32; 2]| Native::new(x.a, edge(*id)?);
            let mut joint: f64 = 0.;
            let result = if let [SeamSide::Single(a), SeamSide::Single(b)] = pair {
                scan(load(a)?, load(b)?, 8, cap - self.margin_mm, Some(options))?
            } else {
                let a = Chain::build(pair[0].edges().iter().map(load))?;
                let b = Chain::build(pair[1].edges().iter().map(load))?;
                ensure!(
                    a.closed == b.closed,
                    "Both sides of a chain seam must agree on closure"
                );
                joint = a.max_join.max(b.max_join);
                measure_chains(a, b, 8, cap - self.margin_mm, options)?
            };
            let (low, high) = result.interval.context("Missing seam bound")?;
            let needed = high.max(joint) + self.margin_mm;
            let range_mm = [low, high];
            ensure!(
                high - low <= self.max_error_mm && high <= cap - self.margin_mm && needed <= cap,
                "Seam {} bounds {range_mm:?} mm, chain joints {joint} mm, margin {} mm, limit {cap} mm. Status {}, stopped by {}",
                i + 1,
                self.margin_mm,
                result.data["tolerance_status"],
                result.data["stopped_by"]
            );
            tolerance = tolerance.max(needed);
            rows.push(json!({"seam":pair,"bounds_mm":range_mm,"samples":result.data["first_to_second"]["samples"],"max_joint_gap_mm":joint,"measurement":result.data}));
        }
        ensure!(Instant::now() < deadline, "Stitch measurement time limit");
        Ok((tolerance, json!(rows)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn tent(t: f64) -> P3 {
        [10. * t, (1. - (4. * t - 1.).abs()).max(0.), 0.]
    }
    fn sample(t: f64) -> Result<Station> {
        let p = [10. * t, 0., 0.];
        let v = tent(t);
        let q = [0., 0.25, 0.5, 1.]
            .windows(2)
            .map(|s| {
                let a = tent(s[0]);
                let d = select::sub(tent(s[1]), a);
                let u = (select::dot(select::sub(p, a), d) / select::dot(d, d)).clamp(0., 1.);
                std::array::from_fn(|i| a[i] + u * d[i])
            })
            .min_by(|a, b| distance(*a, p).total_cmp(&distance(*b, p)))
            .unwrap();
        Ok(Station {
            piece: 0,
            t,
            hits: [Hit::new(p, q)?, Hit::new(v, p)?],
        })
    }
    fn test_tent(limit: usize, expired: bool) -> Result<(f64, f64, &'static str)> {
        let seed = [sample(0.)?, sample(0.5)?, sample(1.)?];
        let mut r = Report {
            count: 0,
            worst: seed[0].hits,
            squares: [0.; 2],
        };
        for &s in &seed {
            r.observe(s);
        }
        assert_eq!(r.lower(), 0.);
        let settings = Settings {
            error: 1e-4,
            limit,
            deadline: Instant::now() + Duration::from_secs(if expired { 0 } else { 10 }),
        };
        let (u, reason) = refine(
            &mut r,
            &seed,
            settings,
            |_, t| sample(t),
            |a, b| {
                let l = if a.t < 0.25 && b.t > 0.25 {
                    distance(tent(a.t), tent(0.25)) + distance(tent(b.t), tent(0.25))
                } else {
                    distance(tent(a.t), tent(b.t))
                };
                span(a, b, [10. * (b.t - a.t), l], [true, false])
            },
        )?;
        Ok((r.lower(), u, reason))
    }
    #[test]
    fn missed_peak_and_budget() -> Result<()> {
        let (lo, hi, reason) = test_tent(3, false)?;
        assert_eq!(reason, "sample_limit");
        assert!(hi >= 1.);
        assert_eq!(verdict(lo, hi, 0.95), "unresolved");
        assert_eq!(test_tent(20, true)?.2, "time_limit");
        let (lo, hi, reason) = test_tent(100, false)?;
        assert_eq!(reason, "precision");
        assert_eq!(lo, 1.);
        assert!((1.0..=1.0001).contains(&hi));
        assert_eq!(verdict(lo, hi, 0.95), "outside");
        assert_eq!(verdict(lo, hi, 1.05), "within");
        Ok(())
    }
    #[test]
    fn paired_arc_bounds() -> Result<()> {
        let point = |t: f64| -> Result<Station> {
            let (y, x) = (t * std::f64::consts::TAU).sin_cos();
            let a = [10. * x, 10. * y, 0.];
            let b = [11. * x, 11. * y, 0.];
            Ok(Station {
                piece: 0,
                t,
                hits: [Hit::new(a, b)?, Hit::new(b, a)?],
            })
        };
        let a = point(0.)?;
        let b = point(0.02)?;
        let angle = std::f64::consts::TAU * 0.02;
        let h = span(a, b, [10. * angle, 11. * angle], [false; 2])?.upper;
        assert!((1.0..1.05).contains(&h));
        assert!(span(a, b, [1., 1.], [false; 2]).is_err());
        Ok(())
    }
}
