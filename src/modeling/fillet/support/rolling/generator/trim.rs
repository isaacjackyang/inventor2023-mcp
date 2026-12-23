//! Clip each developed trim to the open axial range of the edge.
use super::*;
pub(super) struct Bound {
    pub width: f64,
    pub kind: &'static str,
    pub edge: Option<i32>,
    pub point: Option<P3>,
}
fn nearest([x, y]: P2, [u, v]: P2, len: f64) -> Option<P2> {
    if x.max(u) <= EPS || x.min(u) >= len - EPS || y.max(v) <= EPS {
        return None;
    }
    let mut t = [0f64, 1.];
    for (a, b) in [(x, u), (len - x, len - u), (y, v)] {
        if a < 0. && b < 0. {
            return None;
        }
        if a < 0. {
            t[0] = t[0].max(a / (a - b))
        }
        if b < 0. {
            t[1] = t[1].min(a / (a - b))
        }
    }
    if t[0] > t[1] {
        return None;
    }
    let s = t[usize::from(v < y)];
    Some([x + s * (u - x), (y + s * (v - y)).max(0.)])
}
impl Bound {
    pub(super) fn read(p: &mut Profiles, face: &Obj, key: i32, c: Chart, i: usize) -> Result<Self> {
        let r = c.section.radius.abs();
        let project = |pt| {
            if i == 0 {
                return c.frame.point(pt);
            }
            let d = sub(pt, c.frame.a);
            [
                dot(d, c.frame.u),
                r * dot(d, c.wall).atan2(r + dot(d, c.radial)),
            ]
        };
        let mut best = Self {
            width: if i == 0 { f64::INFINITY } else { PI * r },
            kind: if i == 0 { "unbounded" } else { "half_turn" },
            edge: None,
            point: None,
        };
        let all = face.obj("Edges")?;
        let count = all.int("Count")?;
        ensure!((1..=4096).contains(&count), "Invalid trim count");
        for j in 1..=count {
            ensure!(Instant::now() < p.deadline, "Support scan time limit");
            let e = all.item(j)?;
            let id = e.int("TransientKey")?;
            if id == key {
                continue;
            }
            let line = e.int("GeometryType")? == 5123;
            let pts = if line {
                vertices(&e)?.to_vec()
            } else {
                let eval = e.obj("Evaluator")?;
                let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
                let pts = eval.strokes_mm(lo, hi, SAG)?;
                p.remaining = p
                    .remaining
                    .checked_sub(pts.len())
                    .context("Support stroke budget exceeded")?;
                ensure!(pts.len() >= 2, "Missing trim strokes");
                pts
            };
            for pair in pts.windows(2) {
                let [x, y] = project(pair[0]);
                let [u, mut v] = project(pair[1]);
                let period = TAU * r;
                if i == 1 {
                    v -= period * ((v - y) / period).round()
                }
                for shift in [0., period, -period]
                    .into_iter()
                    .take(if i == 0 { 1 } else { 3 })
                {
                    if let Some([t, h]) = nearest([x, y + shift], [u, v + shift], c.frame.len) {
                        let width = if line { h } else { (h - SAG).max(0.) };
                        if width < best.width {
                            best = Self {
                                width,
                                edge: p.edge_map.get(&id).copied(),
                                kind: if line { "line" } else { "strokes" },
                                point: Some(c.world(t, h, i)),
                            };
                        }
                    }
                }
            }
        }
        Ok(best)
    }
}
#[test]
fn clip_at_ends_and_inside() {
    assert_eq!(nearest([0., 0.], [0., 2.], 5.), None);
    assert_eq!(nearest([5., 0.], [4., 2.], 5.), Some([5., 0.]));
    assert_eq!(nearest([-1., 0.], [1., 4.], 5.), Some([0., 2.]));
    assert_eq!(nearest([1., 3.], [1., 2.], 5.), Some([1., 2.]));
}
