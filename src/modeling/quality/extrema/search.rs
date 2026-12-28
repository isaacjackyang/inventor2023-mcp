//! Branch and bound over directed-rounded surface cells. The lower bound
//! includes all cells unless proven wholly outside the trim. Only validated
//! on-face witnesses can tighten the other side of an enclosure.
use super::{
    P2, P3, Value,
    bezier::{Cell, Jet},
    interval,
    interval::{I, V3},
    json,
    radial::{Boundary, Support},
};
use std::{cmp::Ordering, collections::BinaryHeap, rc::Rc};

#[derive(Clone)]
pub(super) struct Patch {
    pub id: i32,
    pub cell: Rc<Cell>,
    jet: Rc<Jet>,
    sign: f64,
    radial: Option<Rc<Support>>,
}

#[derive(Clone, Copy)]
pub(super) struct Sample {
    pub id: i32,
    pub uv: P2,
    pub point: P3,
    jet: Jet,
    pub normal: Option<V3>,
    chart: bool,
}

impl Sample {
    fn report(self) -> Value {
        if self.chart {
            json!({"face":self.id,"point_mm":self.point,"analytic_chart_uv":self.uv})
        } else {
            json!({"face":self.id,"point_mm":self.point,"uv":self.uv})
        }
    }
}

fn signed(j: Jet, s: f64) -> Option<V3> {
    j.normal().map(|n| n.map(|x| x * I::exact(s)))
}

impl Patch {
    pub fn new(id: i32, cell: Cell, sign: f64) -> Self {
        Self {
            id,
            jet: Rc::new(cell.jet(None)),
            cell: Rc::new(cell),
            sign,
            radial: None,
        }
    }
    pub fn analytic(id: i32, cell: Cell, sign: f64, support: Support) -> Self {
        let mut p = Self::new(id, cell, sign);
        p.radial = Some(Rc::new(support));
        p
    }
    fn ring_curvature(&self, uv: [I; 2]) -> Option<[I; 2]> {
        self.radial.as_ref()?.ring_curvature(uv)
    }
    fn oriented(&self, jet: Jet) -> Option<V3> {
        if let Some(s) = self.radial.as_ref() {
            Some(s.outward(jet.position, self.sign))
        } else {
            signed(jet, self.sign)
        }
    }
    pub fn at(&self, uv: P2) -> Sample {
        let jet = self.cell.jet(Some(uv));
        Sample {
            id: self.id,
            uv,
            point: jet.position.map(I::mid),
            jet,
            normal: self.oriented(jet),
            chart: self.radial.is_some(),
        }
    }
    pub fn center(&self) -> Sample {
        self.at(self.cell.center())
    }
    fn split(&self, axis: usize) -> Option<[Self; 2]> {
        self.cell.bisect(axis).map(|children| {
            children.map(|c| {
                let mut p = Self::new(self.id, c, self.sign);
                p.radial = self.radial.clone();
                p
            })
        })
    }
    fn project(&self, p: P3) -> Sample {
        // This local tangent-plane iteration *only* proposes an upper-bound
        // witness; a missed local branch never excludes a region.
        let mut uv = self.cell.center();
        for _ in 0..3 {
            let s = self.at(uv);
            let [du, dv] = s.jet.tangent.map(|v| v.map(I::mid));
            let d = super::sub(p, s.point);
            let a = super::dot(du, du);
            let b = super::dot(du, dv);
            let c = super::dot(dv, dv);
            let det = a * c - b * b;
            if det <= 0. || !det.is_finite() {
                break;
            }
            let (h, k) = (super::dot(d, du), super::dot(d, dv));
            let step = [(h * c - k * b) / det, (a * k - b * h) / det];
            if !step.iter().all(|x| x.is_finite()) || step[0].abs().max(step[1].abs()) < 1e-10 {
                break;
            }
            uv = std::array::from_fn(|i| {
                let r = self.cell.uv[i];
                (uv[i] + step[i] * (r.hi - r.lo)).clamp(r.lo, r.hi)
            });
        }
        self.at(uv)
    }
    fn projected(&self, n: V3) -> I {
        self.cell
            .points()
            .map(|p| interval::dot(p, n))
            .reduce(I::hull)
            .unwrap_or(I::ANY)
    }
}

fn possible(a: &Patch, b: &Patch, d: V3, cos: f64) -> bool {
    let (Some(n), Some(m)) = (a.oriented(*a.jet), b.oriented(*b.jet)) else {
        return true;
    };
    interval::dot(n, m).lo <= -cos && interval::dot(n, d).lo < 0. && interval::dot(m, d).hi > 0.
}

fn lower_gap(a: &Patch, b: &Patch, cos: f64) -> Option<f64> {
    let d = interval::sub(b.jet.position, a.jet.position);
    if !possible(a, b, d, cos) {
        return None;
    }
    let mut gap = interval::len2(d).sqrt().lo;
    if a.id == b.id
        && a.sign == b.sign
        && let Some(support) = &a.radial
    {
        gap = gap.max(support.opposed_chord(cos));
    }
    if let (Some(x), Some(y)) = (&a.radial, &b.radial) {
        gap = gap
            .max(x.lower(**y, b.jet.position))
            .max(y.lower(**x, a.jet.position));
    }
    // A separating direction need not be stationary. Any projected gap
    // between the two rational control hulls bounds Euclidean separation.
    for x in [a, b] {
        let [u, v] = x.jet.tangent.map(|w| w.map(I::mid));
        let n = super::cross(u, v);
        if !n.iter().all(|v| v.is_finite()) {
            continue;
        }
        if let Some(axis) = interval::normal(n.map(I::exact)) {
            gap = gap.max((a.projected(axis) - b.projected(axis)).abs().lo);
        }
    }
    Some(gap)
}

pub(super) fn candidate_gap(a: Sample, b: Sample, cos: f64) -> Option<I> {
    let (n, m) = (a.normal?, b.normal?);
    let d = interval::sub(b.jet.position, a.jet.position);
    if interval::dot(n, m).hi > -cos || interval::dot(n, d).hi >= 0. || interval::dot(m, d).lo <= 0.
    {
        return None;
    }
    let r = interval::len2(d).sqrt();
    (r.lo > 0. && r.finite()).then_some(r)
}

// The witness test alone may never erase a cell from an enclosure.
// To exclude the connected image of a UV rectangle, the whole position
// hull must miss *every* edge enclosure and its center must be off-face.
pub(super) trait Domain {
    fn valid(&mut self, p: Sample) -> bool;
    fn excludes(&mut self, _p: &Patch) -> bool {
        false
    }
}
#[cfg(test)]
impl<F: FnMut(Sample) -> bool> Domain for F {
    fn valid(&mut self, p: Sample) -> bool {
        self(p)
    }
}
impl Patch {
    #[cfg(test)]
    pub(super) fn misses_edges(&self, edges: &[V3]) -> bool {
        self.misses_trims(edges, &[])
    }
    pub(super) fn misses_trims(&self, edges: &[V3], supports: &[Option<Boundary>]) -> bool {
        let hull = self.jet.position;
        !edges.is_empty()
            && hull.iter().all(|r| r.finite())
            && self.oriented(*self.jet).is_some()
            && edges.iter().enumerate().all(|(i, e)| {
                if (0..3).any(|k| hull[k].hi < e[k].lo || hull[k].lo > e[k].hi) {
                    return true;
                }
                let Some(Some(s)) = supports.get(i) else {
                    return false;
                };
                let scale = e.iter().map(|x| x.abs().hi).fold(0_f64, f64::max);
                s.misses(hull, 2e-4 + 2e-12 * scale)
            })
    }
}
#[derive(Clone)]
pub(super) enum Task {
    Curvature(Patch, bool),
    Wall(Patch, Patch, f64),
}

impl Task {
    fn lower(&self) -> Option<f64> {
        match self {
            Self::Curvature(p, max) => {
                let k = p
                    .ring_curvature(p.cell.uv)
                    .unwrap_or_else(|| p.jet.curvature());
                Some(if *max { -k[1].hi } else { k[0].lo })
            }
            Self::Wall(a, b, c) => lower_gap(a, b, *c),
        }
    }
    fn split(&self, domain: &mut impl Domain) -> Option<[Self; 2]> {
        match self {
            Self::Curvature(p, max) => {
                let mut best = None;
                let mut bound = f64::NEG_INFINITY;
                let axis = usize::from(p.jet.lengths()[1] > p.jet.lengths()[0]);
                // A removed extremum can be constant along a generator.
                // Never let rounding noise force repeated splits along
                // that generator while the other axis isolates the trim.
                let outside_center = !domain.valid(p.center());
                let mut secondary = f64::NEG_INFINITY;
                // Choose the more informative split, especially on ruled
                // surfaces whose curvature is constant down a generator.
                for i in [axis, 1 - axis] {
                    if let Some(parts) = p.split(i) {
                        let pair = parts.map(|c| Self::Curvature(c, *max));
                        let mut score = |child: &Self| {
                            if outside_center
                                && let Self::Curvature(p, _) = child
                                && domain.excludes(p)
                            {
                                return Some(f64::INFINITY);
                            }
                            child.lower()
                        };
                        let a = score(&pair[0])?;
                        let b = score(&pair[1])?;
                        let key = a.min(b);
                        let other = a.max(b);
                        let tie = key == bound
                            || (key.is_finite()
                                && bound.is_finite()
                                && (key - bound).abs() <= 1e-10 * (1. + key.abs()));
                        if best.is_none() || (!tie && key > bound) || (tie && other > secondary) {
                            best = Some(pair);
                            bound = key;
                            secondary = other;
                        }
                    }
                }
                best
            }
            Self::Wall(a, b, c) => {
                let [u, v] = a.jet.lengths();
                let [s, t] = b.jet.lengths();
                let sizes = [u, v, s, t];
                let mut ix = [0, 1, 2, 3];
                ix.sort_by(|&i, &j| sizes[j].total_cmp(&sizes[i]));
                for k in ix {
                    if k < 2 {
                        if let Some(p) = a.split(k) {
                            return Some(p.map(|q| Self::Wall(q, b.clone(), *c)));
                        }
                    } else if let Some(p) = b.split(k - 2) {
                        return Some(p.map(|q| Self::Wall(a.clone(), q, *c)));
                    }
                }
                None
            }
        }
    }
    fn try_witness(&self, limit: &mut Best, valid: &mut impl FnMut(Sample) -> bool) {
        match self {
            Self::Curvature(p, max) => {
                let mut observe = |s: Sample| {
                    let k = p
                        .ring_curvature(s.uv.map(I::exact))
                        .unwrap_or_else(|| s.jet.curvature());
                    let hi = if *max { -k[1].lo } else { k[0].hi };
                    if hi < limit.upper && k[usize::from(*max)].finite() && valid(s) {
                        limit.upper = hi;
                        limit.at = s.report();
                    }
                };
                observe(p.center());
                if p.ring_curvature(p.cell.uv).is_some() {
                    // The zero and extremum of the parallel curvature lie
                    // on meridian-chart boundaries. Validate on the native
                    // trimmed face even for an exact analytical candidate.
                    let [u, v] = p.cell.uv;
                    for t in [v.lo, v.hi] {
                        observe(p.at([u.mid(), t]));
                    }
                }
            }
            Self::Wall(a, b, c) => {
                for (one, two) in [(a, b), (b, a)] {
                    let p = one.center();
                    let q = two.project(p.point);
                    if let Some(d) = candidate_gap(p, q, *c)
                        && d.hi < limit.upper
                        && valid(p)
                        && valid(q)
                    {
                        limit.upper = d.hi;
                        limit.at = json!({"first":p.report(),"second":q.report()});
                    }
                }
            }
        }
    }
}

struct Entry {
    lower: f64,
    serial: usize,
    task: Task,
}
impl PartialEq for Entry {
    fn eq(&self, b: &Self) -> bool {
        self.serial == b.serial
    }
}
impl Eq for Entry {}
impl PartialOrd for Entry {
    fn partial_cmp(&self, b: &Self) -> Option<Ordering> {
        Some(self.cmp(b))
    }
}
impl Ord for Entry {
    fn cmp(&self, b: &Self) -> Ordering {
        b.lower
            .total_cmp(&self.lower)
            .then_with(|| b.serial.cmp(&self.serial))
    }
}

pub(super) struct Best {
    pub lower: f64,
    pub upper: f64,
    pub at: Value,
}
impl Default for Best {
    fn default() -> Self {
        Self {
            lower: f64::INFINITY,
            upper: f64::INFINITY,
            at: Value::Null,
        }
    }
}
impl Best {
    pub fn include(&mut self, lo: f64, hi: f64, at: Value) {
        self.lower = self.lower.min(lo);
        if hi < self.upper {
            self.upper = hi;
            self.at = at
        }
    }
    // Many ring-chart pairs can have the same sharp lower bound. A
    // breadth-first tie-break may spend the entire budget outside the
    // trimmed band. Try the opposed pairs of chart centers first. This
    // seeds only an upper bound. All tasks still participate in solve().
    pub fn seed_ring_pair(
        &mut self,
        a: &[Patch],
        b: &[Patch],
        cos: f64,
        mut valid: impl FnMut(Sample) -> bool,
    ) {
        let centers = b.iter().map(Patch::center).collect::<Vec<_>>();
        for p in a.iter().map(Patch::center) {
            for &q in &centers {
                if let Some(d) = candidate_gap(p, q, cos)
                    && d.hi < self.upper
                    && valid(p)
                    && valid(q)
                {
                    self.upper = d.hi;
                    self.at = json!({"first":p.report(),"second":q.report()});
                }
            }
        }
    }
    // Start with certified opposing samples, then approach the angular
    // limit along a chart coordinate. This only supplies upper bounds.
    // The full interval search still covers both sides of every fold.
    pub fn seed_fold(
        &mut self,
        patches: &[Patch],
        cos: f64,
        mut valid: impl FnMut(Sample) -> bool,
    ) {
        let mut attempts = 0;
        for (i, first) in patches.iter().enumerate() {
            let p = first.center();
            for second in &patches[i..] {
                let q = second.center();
                let Some(gap) = candidate_gap(p, q, cos) else {
                    continue;
                };
                if attempts >= 64 {
                    return;
                }
                attempts += 1;
                let mut best = (q, gap);
                for axis in 0..2 {
                    let mut uv = q.uv;
                    let range = second.cell.uv[axis];
                    for end in [range.lo, range.hi] {
                        let (mut a, mut b) = (q.uv[axis], end);
                        for _ in 0..38 {
                            let t = (a + b) * 0.5;
                            uv[axis] = t;
                            let candidate = second.at(uv);
                            if let Some(d) = candidate_gap(p, candidate, cos) {
                                if d.hi < best.1.hi {
                                    best = (candidate, d);
                                }
                                a = t;
                            } else {
                                b = t;
                            }
                        }
                    }
                }
                for (candidate, d) in [best, (q, gap)] {
                    if d.hi < self.upper && valid(p) && valid(candidate) {
                        self.upper = d.hi;
                        self.at = json!({"first":p.report(),"second":candidate.report()});
                    }
                }
            }
        }
    }
    pub fn solve(
        mut self,
        tasks: impl IntoIterator<Item = Task>,
        max: bool,
        tolerance: f64,
        budget: usize,
        mut domain: impl Domain,
    ) -> Value {
        let mut q = BinaryHeap::new();
        let mut serial = 0;
        let mut expansions = 0;
        let mut excluded = 0usize;
        let mut stop = "exhausted";
        let push = |task: Task, q: &mut BinaryHeap<Entry>, id: &mut usize| {
            if let Some(lower) = task.lower() {
                *id += 1;
                q.push(Entry {
                    lower,
                    serial: *id,
                    task,
                })
            }
        };
        for task in tasks {
            push(task, &mut q, &mut serial)
        }
        while let Some(item) = q.pop() {
            if item.lower >= self.upper {
                break;
            }
            let outside = match &item.task {
                Task::Curvature(p, _) => domain.excludes(p),
                Task::Wall(a, b, _) => domain.excludes(a) || domain.excludes(b),
            };
            if outside {
                excluded += 1;
                continue;
            }
            item.task.try_witness(&mut self, &mut |s| domain.valid(s));
            if self.upper.is_finite() && (self.upper - item.lower).next_up() <= tolerance {
                self.lower = self.lower.min(item.lower);
                stop = "tolerance";
                break;
            }
            if expansions >= budget {
                self.lower = self.lower.min(item.lower);
                stop = "budget";
                break;
            }
            if let Some(parts) = item.task.split(&mut domain) {
                for c in parts {
                    push(c, &mut q, &mut serial)
                }
                expansions += 1;
            } else {
                self.lower = self.lower.min(item.lower);
                stop = "resolution";
            }
        }
        self.lower = self.lower.min(self.upper);
        let lower = if max { -self.upper } else { self.lower };
        let upper = if max { -self.lower } else { self.upper };
        let finite = lower.is_finite() && upper.is_finite();
        let width = if finite {
            Some((upper - lower).next_up())
        } else {
            None
        };
        json!({"lower":lower.is_finite().then_some(lower),"upper":upper.is_finite().then_some(upper),
            "converged":width.is_some_and(|v|v<=tolerance),"width":width,"tolerance":tolerance,"witness":self.at,
            "trim_exclusions":excluded,"expanded":expansions,"stop":stop,"cells_considered":serial})
    }
}
