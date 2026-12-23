//! Branch and bound over directed-rounded surface cells. The lower bound
//! always includes unresolved and clipped-outside-trim cells. Only validated
//! on-face witnesses can tighten the other side of an enclosure.
use super::{
    P2, P3, Value,
    bezier::{Cell, Jet},
    interval,
    interval::{I, V3},
    json,
};
use std::{cmp::Ordering, collections::BinaryHeap, rc::Rc};

#[derive(Clone)]
pub(super) struct Patch {
    pub id: i32,
    pub cell: Rc<Cell>,
    jet: Rc<Jet>,
    sign: f64,
}

#[derive(Clone, Copy)]
pub(super) struct Sample {
    pub id: i32,
    pub uv: P2,
    pub point: P3,
    jet: Jet,
    sign: f64,
}

impl Sample {
    fn report(self) -> Value {
        json!({"face":self.id,"point_mm":self.point,"uv":self.uv})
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
        }
    }
    pub fn at(&self, uv: P2) -> Sample {
        let jet = self.cell.jet(Some(uv));
        Sample {
            id: self.id,
            uv,
            point: jet.position.map(I::mid),
            jet,
            sign: self.sign,
        }
    }
    pub fn center(&self) -> Sample {
        self.at(self.cell.center())
    }
    fn split(&self, axis: usize) -> Option<[Self; 2]> {
        self.cell
            .bisect(axis)
            .map(|children| children.map(|c| Self::new(self.id, c, self.sign)))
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
    let (Some(n), Some(m)) = (signed(*a.jet, a.sign), signed(*b.jet, b.sign)) else {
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
    let (n, m) = (signed(a.jet, a.sign)?, signed(b.jet, b.sign)?);
    let d = interval::sub(b.jet.position, a.jet.position);
    if interval::dot(n, m).hi > -cos || interval::dot(n, d).hi >= 0. || interval::dot(m, d).lo <= 0.
    {
        return None;
    }
    let r = interval::len2(d).sqrt();
    (r.lo > 0. && r.finite()).then_some(r)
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
                let k = p.jet.curvature();
                Some(if *max { -k[1].hi } else { k[0].lo })
            }
            Self::Wall(a, b, c) => lower_gap(a, b, *c),
        }
    }
    fn split(&self) -> Option<[Self; 2]> {
        match self {
            Self::Curvature(p, max) => {
                let mut best = None;
                let mut bound = f64::NEG_INFINITY;
                let axis = usize::from(p.jet.lengths()[1] > p.jet.lengths()[0]);
                // Choose the more informative split, especially on ruled
                // surfaces whose curvature is constant down a generator.
                for i in [axis, 1 - axis] {
                    if let Some(parts) = p.split(i) {
                        let pair = parts.map(|c| Self::Curvature(c, *max));
                        let key = pair[0].lower()?.min(pair[1].lower()?);
                        if best.is_none() || key > bound {
                            best = Some(pair);
                            bound = key;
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
                let s = p.center();
                let k = s.jet.curvature();
                let hi = if *max { -k[1].lo } else { k[0].hi };
                if hi < limit.upper && k[usize::from(*max)].finite() && valid(s) {
                    limit.upper = hi;
                    limit.at = s.report();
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
    pub fn solve(
        mut self,
        tasks: impl IntoIterator<Item = Task>,
        max: bool,
        tolerance: f64,
        budget: usize,
        mut valid: impl FnMut(Sample) -> bool,
    ) -> Value {
        let mut q = BinaryHeap::new();
        let mut serial = 0;
        let mut expansions = 0;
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
            item.task.try_witness(&mut self, &mut valid);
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
            if let Some(parts) = item.task.split() {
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
            "expanded":expansions,"stop":stop,"cells_considered":serial})
    }
}
