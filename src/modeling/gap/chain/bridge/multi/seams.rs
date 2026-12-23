//! Conservative seam screening on the entire trimmed edge. Parameter origins,
//! knot spacing and traversal direction may differ between the two curves.
use super::*;
use std::collections::{BTreeMap, BTreeSet};

pub(super) const SAG: f64 = JOIN * 0.15;
const BUDGET: usize = 1_000_000;
pub(super) struct Matches {
    pub groups: Vec<Vec<i32>>,
    pub bounds: Vec<f64>,
    pub unresolved: BTreeSet<i32>,
    pub checked: usize,
}
struct Stroke {
    pts: Vec<P3>,
    bounds: [P3; 2],
    closed: bool,
}
fn lerp(a: P3, b: P3, t: f64) -> P3 {
    std::array::from_fn(|i| a[i] + t * (b[i] - a[i]))
}
impl Stroke {
    fn new(mut pts: Vec<P3>, closed: bool) -> Result<Self> {
        pts.dedup();
        ensure!(pts.len() >= 2, "Empty stroke");
        if closed {
            ensure!(
                distance(pts[0], *pts.last().unwrap()) <= 1e-8 && pts.len() >= 4,
                "Inconsistent closed stroke"
            );
            *pts.last_mut().unwrap() = pts[0];
            pts.dedup();
            ensure!(pts.len() >= 4, "Degenerate closed stroke");
        }
        let mut bounds = [pts[0]; 2];
        for p in &pts {
            for (k, &v) in p.iter().enumerate() {
                bounds[0][k] = bounds[0][k].min(v);
                bounds[1][k] = bounds[1][k].max(v);
            }
        }
        Ok(Self {
            pts,
            bounds,
            closed,
        })
    }
    fn read(e: &Obj, closed: bool) -> Result<Self> {
        let eval = e.obj("Evaluator")?;
        let [a, b] = eval.out_numbers::<2>("GetParamExtents")?;
        let mut p = eval.strokes_mm(a, b, SAG)?;
        // Some reversed edges return geometry order from GetStrokes even
        // when GetPointAtParam follows the edge's increasing parameters.
        let (start, end) = (eval.curve_value(a, false)?, eval.curve_value(b, false)?);
        let last = *p.last().unwrap();
        let forward = distance(p[0], start).max(distance(last, end));
        let backward = distance(p[0], end).max(distance(last, start));
        ensure!(forward.min(backward) <= SAG, "Stroke does not span edge");
        if backward < forward {
            p.reverse()
        }
        Self::new(p, closed)
    }
    fn align(&self, p: P3) -> Vec<P3> {
        if !self.closed {
            return self.pts.clone();
        }
        // Split a segment at the closest point to the other ring's origin.
        let mut best = (f64::INFINITY, 0, p);
        for (i, w) in self.pts.windows(2).enumerate() {
            let d = sub(w[1], w[0]);
            let t = (dot(sub(p, w[0]), d) / dot(d, d)).clamp(0., 1.);
            let q = if t == 1. { w[1] } else { lerp(w[0], w[1], t) };
            let gap = distance(q, p);
            if gap < best.0 {
                best = (gap, i, q)
            }
        }
        let (_, i, q) = best;
        let mut out = vec![q];
        out.extend_from_slice(&self.pts[i + 1..]);
        out.extend_from_slice(&self.pts[..=i]);
        out.push(q);
        out.dedup();
        out
    }
    fn matched(&self, other: &Self) -> Option<f64> {
        if self.closed != other.closed
            || self
                .bounds
                .iter()
                .flatten()
                .zip(other.bounds.iter().flatten())
                .any(|(x, y)| (x - y).abs() > JOIN)
        {
            return None;
        }
        let mut b = other.align(self.pts[0]);
        paired(&self.pts, &b).or_else(|| {
            b.reverse();
            paired(&self.pts, &b)
        })
    }
}
fn cuts(pts: &[P3]) -> Option<Vec<f64>> {
    let mut s = vec![0.];
    for pair in pts.windows(2) {
        let next = s.last()? + distance(pair[0], pair[1]);
        if next <= *s.last()? || !next.is_finite() {
            return None;
        }
        s.push(next)
    }
    let len = *s.last()?;
    if len <= JOIN {
        return None;
    }
    for x in &mut s {
        *x /= len;
    }
    s.windows(2).all(|p| p[0] < p[1]).then_some(s)
}
// On each interval between successive breakpoints of either normalized
// polyline, the separation vector is affine. Its norm peaks at an endpoint.
fn paired(a: &[P3], b: &[P3]) -> Option<f64> {
    let mut peak = distance(a[0], b[0]);
    if peak > JOIN {
        return None;
    }
    let (u, v) = (cuts(a)?, cuts(b)?);
    let (mut i, mut j) = (1, 1);
    while i < a.len() && j < b.len() {
        let t = u[i].min(v[j]);
        let p = lerp(a[i - 1], a[i], (t - u[i - 1]) / (u[i] - u[i - 1]));
        let q = lerp(b[j - 1], b[j], (t - v[j - 1]) / (v[j] - v[j - 1]));
        peak = peak.max(distance(p, q));
        if peak + 2. * SAG + 2e-8 > JOIN {
            return None;
        }
        i += usize::from(t == u[i]);
        j += usize::from(t == v[j]);
    }
    Some(peak + 2. * SAG + 2e-8)
}

impl Matches {
    fn empty() -> Self {
        Self {
            groups: vec![],
            bounds: vec![],
            unresolved: BTreeSet::new(),
            checked: 0,
        }
    }
    fn group(
        &mut self,
        strokes: &BTreeMap<i32, Stroke>,
        keys: &BTreeMap<i32, Key>,
        deadline: Instant,
    ) -> Result<()> {
        let mut links = BTreeMap::<i32, BTreeMap<i32, f64>>::new();
        for (&i, a) in strokes {
            for (&j, b) in strokes.range(..i) {
                ensure!(Instant::now() < deadline, "Seam comparison time limit");
                if keys[&i].0 == keys[&j].0 {
                    continue;
                }
                self.checked += 1;
                if let Some(bound) = a.matched(b) {
                    links.entry(i).or_default().insert(j, bound);
                    links.entry(j).or_default().insert(i, bound);
                }
            }
        }
        let mut seen = BTreeSet::new();
        for &start in links.keys() {
            if !seen.insert(start) {
                continue;
            }
            let mut component = vec![];
            let mut stack = vec![start];
            while let Some(i) = stack.pop() {
                component.push(i);
                for &j in links[&i].keys() {
                    if seen.insert(j) {
                        stack.push(j)
                    }
                }
            }
            // Do not erase A and C simply because both are close to B.
            if component
                .iter()
                .any(|i| links[i].len() + 1 != component.len())
            {
                self.unresolved.extend(component);
                continue;
            }
            component.sort_unstable();
            self.bounds.push(
                component
                    .iter()
                    .flat_map(|k| links[k].values())
                    .copied()
                    .fold(0., f64::max),
            );
            self.groups.push(component);
        }
        Ok(())
    }
}
pub(super) fn detect(
    graph: &Graph,
    keys: &BTreeMap<i32, Key>,
    objects: &BTreeMap<i32, Obj>,
    curved: impl Fn(i32) -> bool,
    deadline: Instant,
) -> Result<Matches> {
    let mut buckets = BTreeMap::<Option<[i32; 2]>, Vec<i32>>::new();
    for (&id, &[a, b]) in graph {
        if curved(id) {
            buckets
                .entry((a != b).then_some([a.min(b), a.max(b)]))
                .or_default()
                .push(id)
        }
    }
    let mut out = Matches::empty();
    let mut remaining = BUDGET;
    for (ends, ids) in buckets {
        if ids.iter().all(|k| keys[k].0 == keys[&ids[0]].0) {
            continue;
        }
        let mut strokes = BTreeMap::new();
        for &id in &ids {
            ensure!(Instant::now() < deadline, "Seam sampling time limit");
            if remaining == 0 {
                break;
            }
            if let Ok(s) = Stroke::read(&objects[&id], ends.is_none()) {
                if s.pts.len() > remaining {
                    remaining = 0;
                    break;
                }
                remaining -= s.pts.len();
                strokes.insert(id, s);
            }
        }
        if strokes.len() != ids.len() {
            out.unresolved.extend(ids);
            continue;
        }
        out.group(&strokes, keys, deadline)?;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rotated_origin_and_direction() {
        let circle = |n: usize, start: f64, sign: f64, dz: f64| {
            Stroke::new(
                (0..=n)
                    .map(|i| {
                        let t = start + sign * std::f64::consts::TAU * i as f64 / n as f64;
                        [t.cos(), t.sin(), dz]
                    })
                    .collect(),
                true,
            )
            .unwrap()
        };
        let a = circle(2200, 0., 1., 0.);
        for i in 0..40 {
            for sign in [-1., 1.] {
                let b = circle(2400 + i, 0.19 * i as f64, sign, 2e-6);
                assert!(a.matched(&b).unwrap() <= JOIN);
                assert!(b.matched(&a).unwrap() <= JOIN);
                assert!(a.matched(&circle(2500, 0., sign, JOIN * 1.1)).is_none());
            }
        }
    }
    #[test]
    fn entire_stroke_and_pairwise_groups() {
        let a = vec![
            [0., 0., 0.],
            [1., 1., 0.],
            [2., 0., 0.],
            [3., -1., 0.],
            [4., 0., 0.],
        ];
        let b = vec![
            [4., 0., 0.],
            [3., -1., 0.],
            [2., 0., 0.],
            [1.5, 0.5, 0.],
            [1., 1., 0.],
            [0., 0., 0.],
        ];
        let x = Stroke::new(a.clone(), false).unwrap();
        assert!(x.matched(&Stroke::new(b, false).unwrap()).is_some());
        let mut other = a.clone();
        other[1][0] += 0.01;
        assert!(x.matched(&Stroke::new(other, false).unwrap()).is_none());
        let mut keys = BTreeMap::new();
        let mut strokes = BTreeMap::new();
        for (k, z) in [0., 5e-6, 1e-5, 1., 1., 1.].into_iter().enumerate() {
            let id = k as i32 + 1;
            keys.insert(
                id,
                Key(
                    Owner::of(&BodyRef {
                        work_surface: Some(id),
                        body: 1,
                    }),
                    2,
                ),
            );
            strokes.insert(
                id,
                Stroke::new(a.iter().map(|p| [p[0], p[1], z]).collect(), false).unwrap(),
            );
        }
        let mut m = Matches::empty();
        m.group(&strokes, &keys, Instant::now() + Duration::from_secs(1))
            .unwrap();
        assert_eq!(m.groups, [vec![4, 5, 6]]);
        assert_eq!(m.unresolved, BTreeSet::from([1, 2, 3]));
        assert_eq!(m.checked, 15);
    }
    #[test]
    #[ignore = "Requires Inventor 2023 Apprentice and Web samples"]
    fn native_trimmed_strokes() -> Result<()> {
        let _lock = crate::com::APPRENTICE_TEST.lock().unwrap();
        let _sta = crate::com::Apartment::enter()?;
        for (file, id, closed) in [
            ("bevel_gear-1", 1, true),
            ("bevel_gear-1", 7, false),
            ("blade_main-1", 5, false),
            ("blade_top-1", 21, false),
            ("blade_main-1", 50, false),
        ] {
            let src = Source {
                document_id: None,
                path: Some(format!(
                    r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web\{file}.ipt"
                )),
                geometry_version: None,
            };
            let read = || -> Result<Stroke> {
                let mut result = None;
                src.read(|_, _, c| {
                    let e = c.obj("SurfaceBodies")?.item(1)?.obj("Edges")?.item(id)?;
                    result = Some(Stroke::read(&e, closed)?);
                    Ok(json!({}))
                })?;
                result.context("Missing stroke")
            };
            let a = read().with_context(|| format!("{file} edge {id}"))?;
            let mut b = read()?;
            b.pts.reverse();
            assert!(a.matched(&b).is_some(), "{file} edge {id}");
            if closed {
                let n = b.pts.len() - 1;
                b.pts.pop();
                b.pts.rotate_left(n / 3);
                b.pts.push(b.pts[0]);
                assert!(a.matched(&b).is_some());
            }
            let mid = b.pts.len() / 2;
            b.pts[mid][0] += 0.001;
            assert!(a.matched(&b).is_none());
        }
        Ok(())
    }
}
