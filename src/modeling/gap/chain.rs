//! Symmetric distance to unions of trimmed edges. Each initial interval
//! belongs to exactly one edge on each side, including at mismatched joins.
use super::*;
pub(super) mod bridge;
pub(super) mod matching;
use select::{dot, sub};

pub(in crate::modeling) const JOIN: f64 = 1e-5;
pub(super) const MAX: usize = 16;

#[derive(Deserialize, JsonSchema)]
#[serde(untagged, deny_unknown_fields)]
pub enum Member {
    Local(i32),
    Other { target: BodyRef, edge: i32 },
}
impl EdgeSelection {
    pub(super) fn resolve<'a>(&'a self, default: &'a BodyRef) -> Result<Vec<(&'a BodyRef, i32)>> {
        let refs: Vec<_> = match self {
            Self::Index(id) => vec![(default, *id)],
            Self::Chain(items) => items
                .iter()
                .map(|m| match m {
                    Member::Local(i) => (default, *i),
                    Member::Other { target, edge } => (target, *edge),
                })
                .collect(),
        };
        ensure!(
            (1..=MAX).contains(&refs.len()),
            "Select 1..{MAX} edges per chain"
        );
        let mut seen = HashSet::new();
        for &(body, i) in &refs {
            body.validate()?;
            check::index(i)?;
            ensure!(
                seen.insert((body.work_surface, body.body, i)),
                "Repeated chain edge {i}"
            );
        }
        Ok(refs)
    }
}

// For a straight trimmed edge the segment between the evaluated endpoints
// is exact. Project analytically so large chains need no COM call per line.
#[derive(Clone)]
struct Link<'a> {
    native: Option<Native<'a>>,
    ends: [P3; 2],
    length: f64,
    id: usize,
    reversed: bool,
}
impl<'a> Link<'a> {
    fn new(n: Native<'a>, id: usize) -> Result<Self> {
        let ends = [n.point(0.)?, n.point(1.)?];
        let chord = distance(ends[0], ends[1]);
        let length = if n.line { chord } else { n.arc(0., 1.)? };
        ensure!(
            length.is_finite() && length > 1e-6 && chord <= length + 1e-8 * (1. + length),
            "Invalid length at chain member {id}"
        );
        Ok(Self {
            native: (!n.line).then_some(n),
            ends,
            length,
            id,
            reversed: false,
        })
    }
    fn end(&self, last: bool) -> P3 {
        self.ends[usize::from(last ^ self.reversed)]
    }
    fn local(&self, t: f64) -> f64 {
        if self.reversed { 1. - t } else { t }
    }
    fn point(&self, t: f64) -> Result<P3> {
        if t == 0. || t == 1. {
            return Ok(self.end(t == 1.));
        }
        let f = self.local(t);
        if let Some(n) = &self.native {
            return n.point(f);
        }
        Ok(self.lerp(f))
    }
    fn lerp(&self, t: f64) -> P3 {
        let [a, b] = self.ends;
        std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t)
    }
    fn arc(&self, a: f64, b: f64) -> Result<f64> {
        if let Some(n) = &self.native {
            let (lo, hi) = (self.local(a), self.local(b));
            if n.param(lo) == n.param(hi) {
                return Ok(0.);
            }
            return n.arc(lo, hi);
        }
        Ok(self.length * (b - a).abs())
    }
    fn project(&self, p: P3) -> Result<Hit> {
        let mut h = if let Some(n) = &self.native {
            n.project(p)?
        } else {
            let v = sub(self.ends[1], self.ends[0]);
            let t = (dot(sub(p, self.ends[0]), v) / dot(v, v)).clamp(0., 1.);
            Hit::new(p, self.lerp(t))?
        };
        h.to = self.id;
        h.line_target = self.native.is_none();
        Ok(h)
    }
}

pub(super) struct Chain<'a> {
    links: Vec<Link<'a>>,
    cuts: Vec<f64>,
    length: f64,
    pub(super) closed: bool,
    pub(super) max_join: f64,
}

pub(in crate::modeling) fn directions(ends: &[[P3; 2]]) -> Result<Vec<bool>> {
    ensure!(!ends.is_empty(), "Empty chain");
    if ends.len() == 1 {
        return Ok(vec![false]);
    }
    ensure!(
        ends.iter().all(|[a, b]| distance(*a, *b) > JOIN),
        "Closed or very short member inside a chain"
    );
    for reverse in [false, true] {
        let mut result = vec![reverse];
        let mut vertices = vec![ends[0][reverse as usize], ends[0][(!reverse) as usize]];
        for &[a, b] in &ends[1..] {
            let prev = vertices[vertices.len() - 1];
            let forward = distance(prev, a) <= JOIN;
            let backward = distance(prev, b) <= JOIN;
            if forward == backward {
                break;
            }
            let end = if backward { a } else { b };
            let last = vertices.len() == ends.len();
            if vertices[usize::from(last)..]
                .iter()
                .any(|v| distance(*v, end) <= JOIN)
            {
                break;
            }
            result.push(backward);
            vertices.push(end);
        }
        if result.len() == ends.len() {
            return Ok(result);
        }
    }
    bail!("Disconnected or branching edge chain. Check member order and joints within {JOIN} mm")
}
impl<'a> Chain<'a> {
    pub(super) fn build(edges: impl Iterator<Item = Result<Native<'a>>>) -> Result<Self> {
        let links = edges
            .enumerate()
            .map(|(i, e)| Link::new(e?, i + 1))
            .collect::<Result<Vec<_>>>()?;
        Self::orient(links)
    }
    fn orient(mut links: Vec<Link<'a>>) -> Result<Self> {
        let dirs = directions(&links.iter().map(|l| l.ends).collect::<Vec<_>>())?;
        for (s, d) in links.iter_mut().zip(dirs) {
            s.reversed = d
        }
        let max_join = links
            .windows(2)
            .map(|p| distance(p[0].end(true), p[1].end(false)))
            .fold(0., f64::max);
        let gap = distance(links[0].end(false), links[links.len() - 1].end(true));
        let closed = gap <= JOIN;
        let max_join = if closed { max_join.max(gap) } else { max_join };
        let length = links.iter().map(|l| l.length).sum();
        let mut c = Self {
            links,
            cuts: vec![],
            length,
            closed,
            max_join,
        };
        c.partition()?;
        Ok(c)
    }
    fn partition(&mut self) -> Result<()> {
        let mut acc = 0.;
        self.cuts = vec![0.];
        for l in &self.links[..self.links.len() - 1] {
            acc += l.length;
            self.cuts.push(acc / self.length);
        }
        self.cuts.push(1.);
        ensure!(
            self.cuts.windows(2).all(|c| c[0] < c[1]),
            "Insufficient chain parameter precision"
        );
        Ok(())
    }
    fn flip(&mut self) -> Result<()> {
        self.links.reverse();
        for l in &mut self.links {
            l.reversed = !l.reversed
        }
        self.partition()
    }
    fn project(&self, p: P3, from: usize) -> Result<Hit> {
        let mut best = self.links[0].project(p)?;
        for s in &self.links[1..] {
            let h = s.project(p)?;
            if h.gap < best.gap {
                best = h
            }
        }
        best.from = from;
        Ok(best)
    }
    fn section(&self, a: f64, b: f64) -> Result<Section> {
        let i = self.cuts.partition_point(|u| *u <= a) - 1;
        let lo = self.cuts[i];
        let hi = self.cuts[i + 1];
        ensure!(b <= hi && a < b, "Chain interval crosses a joint");
        Ok(Section {
            i,
            u: (a - lo) / (hi - lo),
            v: (b - lo) / (hi - lo),
        })
    }
    fn summary(&self) -> Value {
        let traversal: Vec<_> = self
            .links
            .iter()
            .map(|l| json!({"member":l.id,"reversed":l.reversed,"length_mm":l.length}))
            .collect();
        json!({"length_mm":self.length,"closed":self.closed,"max_joint_gap_mm":self.max_join,"traversal":traversal})
    }
}
struct Section {
    i: usize,
    u: f64,
    v: f64,
}
impl Section {
    fn at(&self, t: f64) -> f64 {
        if t == 1. {
            self.v
        } else {
            self.u + (self.v - self.u) * t
        }
    }
}

pub(super) fn measure_chains(
    first: Chain<'_>,
    mut second: Chain<'_>,
    steps: usize,
    tol: f64,
    settings: Settings,
) -> Result<GapResult> {
    // Pairing tightens upper bounds only. The distance at every station
    // is always to the union on the opposite side, regardless of direction.
    if first.closed && second.closed && second.links.len() > 1 {
        let origin = first.links[0].end(false);
        let (_, i) = second
            .links
            .iter()
            .enumerate()
            .map(|(i, l)| (distance(origin, l.end(false)), i))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap();
        second.links.rotate_left(i);
        second.partition()?;
    }
    let score = |other: &Chain<'_>| -> Result<f64> {
        let mut cost = 0.;
        for j in 0..=8 {
            let t = j as f64 / 8.;
            let at = |c: &Chain<'_>| -> Result<P3> {
                let i = c.cuts.partition_point(|u| *u < t).saturating_sub(1);
                c.links[i].point((t - c.cuts[i]) / (c.cuts[i + 1] - c.cuts[i]))
            };
            cost += distance(at(&first)?, at(other)?);
        }
        Ok(cost)
    };
    let forward = score(&second)?;
    second.flip()?;
    if score(&second)? >= forward {
        second.flip()?
    }
    let mut cuts = first.cuts.clone();
    cuts.extend_from_slice(&second.cuts);
    cuts.sort_by(f64::total_cmp);
    cuts.dedup();
    let sections = cuts
        .windows(2)
        .map(|p| Ok([first.section(p[0], p[1])?, second.section(p[0], p[1])?]))
        .collect::<Result<Vec<_>>>()?;
    // Seed both sides of every joint. Never infer a connecting chord over a
    // join, even when endpoints differ by less than the connectivity guard.
    let counts: Vec<_> = sections
        .iter()
        .map(|[a, b]| ((a.v - a.u).max(b.v - b.u) * steps as f64).ceil().max(1.) as usize)
        .collect();
    let count = counts.iter().map(|n| n + 1).sum::<usize>();
    ensure!(
        count <= settings.limit,
        "Chain needs {count} initial samples including joints. Increase max_samples or reduce intervals"
    );
    let sample = |piece: usize, t: f64| -> Result<Station> {
        let [a, b] = &sections[piece];
        let left = &first.links[a.i];
        let right = &second.links[b.i];
        Ok(Station {
            piece,
            t,
            hits: [
                second.project(left.point(a.at(t))?, left.id)?,
                first.project(right.point(b.at(t))?, right.id)?,
            ],
        })
    };
    let bound = |a: Station, b: Station| -> Result<Span> {
        let [x, y] = &sections[a.piece];
        let left = &first.links[x.i];
        let right = &second.links[y.i];
        span(
            a,
            b,
            [
                left.arc(x.at(a.t), x.at(b.t))?,
                right.arc(y.at(a.t), y.at(b.t))?,
            ],
            [left.native.is_none(), right.native.is_none()],
        )
    };
    let mut seed = Vec::with_capacity(count);
    for (piece, n) in counts.into_iter().enumerate() {
        for i in 0..=n {
            ensure!(
                Instant::now() < settings.deadline,
                "Chain time limit before all members could be sampled"
            );
            seed.push(sample(piece, i as f64 / n as f64)?);
        }
    }
    let mut report = Report {
        count: 0,
        worst: seed[0].hits,
        squares: [0.; 2],
    };
    for &s in &seed {
        report.observe(s)
    }
    let error = settings.error;
    let (high, reason) = refine(&mut report, &seed, settings, sample, bound)?;
    let low = report.lower();
    let row = |i: usize| {
        let mut r = report.row(i);
        let h = report.worst[i];
        r["source_member"] = json!(h.from);
        r["closest_member"] = json!(h.to);
        r
    };
    Ok(GapResult {
        interval: Some((low, high)),
        data: json!({
            "bounds_mm":[low,high],"uncertainty_mm":high-low,"converged":high-low<=error,"stopped_by":reason,
            "tolerance_status":verdict(low,high,tol),"first_to_second":row(0),"second_to_first":row(1),
            "max_sample_gap_mm":low,"within_sample_tolerance":low<=tol,"initial_samples":count,
            "first_chain":first.summary(),"second_chain":second.summary(),
            "scope":"Symmetric maximum nearest distance between trimmed edge unions. Members are one-based input positions. Both sides of every join are sampled separately. Bounds depend on native evaluator accuracy. No topology or stitch guarantee."
        }),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn lines(points: &[P3]) -> Result<Chain<'static>> {
        Chain::orient(
            points
                .windows(2)
                .enumerate()
                .map(|(i, p)| Link {
                    native: None,
                    ends: if i % 2 == 0 {
                        [p[1], p[0]]
                    } else {
                        [p[0], p[1]]
                    },
                    length: distance(p[0], p[1]),
                    reversed: false,
                    id: i + 1,
                })
                .collect(),
        )
    }
    fn settings(limit: usize) -> Settings {
        Settings {
            limit,
            error: 1e-8,
            deadline: Instant::now() + Duration::from_secs(5),
        }
    }
    #[test]
    fn uneven_subdivision_and_reversal() -> Result<()> {
        for n in 2..=16 {
            for d in [0., 0.0001, 0.25, 1.] {
                let first = lines(&[[0., 0., 0.], [96., 0., 0.]])?;
                let pts = (0..=n)
                    .rev()
                    .map(|j| [96. * (j * j) as f64 / (n * n) as f64, d, 0.])
                    .collect::<Vec<_>>();
                let r = measure_chains(first, lines(&pts)?, 3, 0.125, settings(200))?.data;
                let lower = r["bounds_mm"][0].as_f64().unwrap();
                let upper = r["bounds_mm"][1].as_f64().unwrap();
                assert!(
                    (lower - d).abs() < 1e-10 && (upper - d).abs() < 1e-10,
                    "{r}"
                );
                assert_eq!(
                    r["tolerance_status"],
                    if d > 0.125 { "outside" } else { "within" }
                );
                assert_eq!(r["first_to_second"]["samples"], r["initial_samples"]);
            }
        }
        Ok(())
    }
    #[test]
    fn both_limits_of_a_joint_are_sampled() -> Result<()> {
        let mut split = lines(&[[0., 0., 0.], [4., 0., 0.], [10., 0., 0.]])?;
        split.links[1].ends[0][1] = 0.000008;
        split.links[1].length = distance(split.links[1].ends[0], split.links[1].ends[1]);
        let right = Chain::orient(split.links)?;
        assert_eq!(right.max_join, 0.000008);
        let left = lines(&[[0., 0., 0.], [10., 0., 0.]])?;
        let r = measure_chains(left, right, 2, 0.000005, settings(128))?.data;
        assert_eq!(r["tolerance_status"], "outside");
        assert_eq!(r["second_to_first"]["source_member"], 2);
        assert_eq!(r["second_to_first"]["max_mm"], 0.000008);
        Ok(())
    }
    #[test]
    fn nonconvex_union_does_not_skip_interior_witnesses() -> Result<()> {
        // The middle of the long edge lies 4 units from a U-shaped
        // boundary. The reverse directed maximum is also exactly 4.
        let u = [[0., 0., 0.], [0., 4., 0.], [10., 4., 0.], [10., 0., 0.]];
        let s = [[0., 0., 0.], [10., 0., 0.]];
        let r = measure_chains(lines(&u)?, lines(&s)?, 3, 3.9, settings(512))?.data;
        assert_eq!(r["tolerance_status"], "outside");
        assert_eq!(r["bounds_mm"][0], 4.);
        assert_eq!(r["second_to_first"]["max_mm"], 4.);
        assert!(r["bounds_mm"][1].as_f64().unwrap() <= 4.00000001);
        assert!(measure_chains(lines(&s)?, lines(&u)?, 4, 1., settings(5)).is_err());
        Ok(())
    }
    #[test]
    fn closed_chains_rotate_but_branches_do_not_pass() -> Result<()> {
        let a = [0., 0., 0.];
        let b = [10., 0., 0.];
        let c = [10., 5., 0.];
        let d = [0., 5., 0.];
        let r = measure_chains(
            lines(&[a, b, c, d, a])?,
            lines(&[c, b, a, d, c])?,
            4,
            0.001,
            settings(128),
        )?
        .data;
        assert_eq!(r["first_chain"]["closed"], true);
        assert_eq!(r["tolerance_status"], "within");
        assert!(directions(&[[a, b], [c, d]]).is_err());
        assert!(directions(&[[a, b], [b, c], [c, d], [d, b]]).is_err());
        assert!(directions(&[[a, a], [a, b]]).is_err());
        Ok(())
    }
}
