//! Project a face's trim into azimuth and meridian travel. Exact axial
//! circles use their own sweep. Other curves are split into bounded chords.
use super::*;
#[derive(Clone, Copy)]
struct Line {
    range: P2,
    depth: P2,
    err: f64,
    pad: f64,
}
pub(super) struct Trim {
    pub(super) width: f64,
    pub(super) edge: Option<i32>,
    pub(super) point: Option<P3>,
    pub(super) kind: &'static str,
    lines: Vec<Line>,
}

impl Trim {
    #[cfg(test)]
    pub(super) fn fixture() -> Self {
        Self {
            width: 4.,
            edge: None,
            point: None,
            kind: "test",
            lines: vec![],
        }
    }
    pub(super) fn mask(&self, s: f64, end: f64, blocked: &mut Vec<P2>) {
        for l in &self.lines {
            let [mut a, mut b] = l.range;
            let [x, y] = l.depth;
            let t = s + l.err + EPS;
            if x.min(y) > t {
                continue;
            }
            if x.max(y) > t {
                let mid = a + (b - a) * ((t - x) / (y - x));
                if x > t { a = mid } else { b = mid }
            }
            blocked.push([(a - l.pad).max(0.), (b + l.pad).min(end)]);
        }
    }
    fn offer(&mut self, width: f64, point: P3, edge: Option<i32>, kind: &'static str) {
        if width < self.width {
            self.width = width.max(0.);
            self.edge = edge;
            self.point = Some(point);
            self.kind = kind;
        }
    }
    fn ring(
        &mut self,
        f: FrameOfArc,
        side: Meridian,
        depth: f64,
        arc: Option<Window>,
        index: Option<i32>,
    ) {
        if depth <= EPS {
            return;
        }
        let w = f.w;
        let (start, len) = match arc {
            None => (0., TAU),
            Some(q) => (
                w.angle(if dot(w.normal, q.normal) > 0. {
                    q.start
                } else {
                    q.ray(q.span)
                }),
                q.span,
            ),
        };
        for x in [start, start - TAU] {
            let a = x.max(0.);
            let b = (x + len).min(w.span);
            if b - a <= ANG {
                continue;
            }
            self.offer(
                depth,
                f.world(side.point(depth), w.ray(a.midpoint(b))),
                index,
                "coaxial",
            );
            self.lines.push(Line {
                range: [a, b],
                depth: [depth; 2],
                err: 0.,
                pad: 0.,
            });
        }
    }
    fn chord(&mut self, f: FrameOfArc, side: Meridian, pts: [P3; 2], index: Option<i32>, sag: f64) {
        let w = f.w;
        let [mut a, mut b] = pts.map(|p| w.angle(sub(p, f.o)));
        let [u, v] = pts.map(|p| f.local(p));
        let (mut x, mut y) = (side.travel(u), side.travel(v));
        if side.curvature != 0. {
            let period = TAU / side.curvature.abs();
            if y - x > period / 2. {
                y -= period
            }
            if x - y > period / 2. {
                x -= period
            }
            if x.max(y) <= EPS && x.min(y) < -EPS {
                x += period;
                y += period;
            }
        }
        if b - a > PI {
            b -= TAU
        }
        if a - b > PI {
            a -= TAU
        }
        if b < a {
            std::mem::swap(&mut a, &mut b);
            std::mem::swap(&mut x, &mut y);
        }
        let rad = (u[0].min(v[0]) + f.r).max(EPS);
        let pad = (sag / rad).min(1.).asin();
        let err = 2. * sag;
        for shift in [-TAU, 0., TAU] {
            let (lo, hi) = (a + shift, b + shift);
            if hi <= ANG || lo >= w.span - ANG || x.max(y) <= EPS {
                continue;
            }
            let mut t0 = 0f64;
            let mut t1 = 1f64;
            if b - a > ANG {
                t0 = t0.max(-lo / (b - a));
                t1 = t1.min((w.span - lo) / (b - a));
            }
            if x.min(y) < 0. {
                if x < 0. {
                    t0 = t0.max(-x / (y - x))
                } else {
                    t1 = t1.min(-x / (y - x))
                }
            }
            if t1 <= t0 {
                continue;
            }
            let range = [t0, t1].map(|t| (lo + t * (b - a)).clamp(0., w.span));
            let depth = [t0, t1].map(|t| (x + t * (y - x)).max(0.));
            let i = usize::from(depth[1] < depth[0]);
            self.offer(
                depth[i] - err,
                f.world(side.point(depth[i]), w.ray(range[i])),
                index,
                if sag == 0. { "line" } else { "curve_bound" },
            );
            self.lines.push(Line {
                range,
                depth,
                err,
                pad,
            });
        }
    }
    pub(super) fn read(
        profiles: &mut Profiles,
        face: &Obj,
        key: i32,
        f: FrameOfArc,
        side: Meridian,
    ) -> Result<Self> {
        let mut trim = Self {
            width: f64::INFINITY,
            point: None,
            edge: None,
            kind: "unbounded",
            lines: vec![],
        };
        if side.curvature != 0. {
            // The meridian cannot go through the axis, even if no topological
            // edge represents the isolated pole of a sphere.
            let o = mul(side.normal, -1. / side.curvature);
            let h = 1. / side.curvature.abs();
            let a = o[0] + f.r;
            if a.abs() <= h + EPS {
                let z = (h * h - a * a).max(0.).sqrt();
                for t in [o[1] - z, o[1] + z] {
                    let p = [-f.r, t, 0.];
                    trim.offer(side.forward(p), f.world(p, f.w.start), None, "pole");
                }
            }
        } else if side.tangent[0] < -EPS {
            let d = -f.r / side.tangent[0];
            trim.offer(d, f.world(side.point(d), f.w.start), None, "axis");
        }
        let edges = face.obj("Edges")?;
        let count = edges.int("Count")?;
        ensure!(
            (1..=4096).contains(&count),
            "Missing or excessive support trims"
        );
        for i in 1..=count {
            ensure!(
                Instant::now() < profiles.deadline,
                "Surface trim scan time limit"
            );
            let edge = edges.item(i)?;
            let id = edge.int("TransientKey")?;
            if id == key {
                continue;
            }
            let index = profiles.edge_map.get(&id).copied();
            let kind = edge.int("GeometryType")?;
            if kind == 5121 {
                let p = xyz(&edge.obj("StartVertex")?.obj("Point")?)?;
                ensure!(
                    (f.local(p)[0] + f.r) < 1e-5
                        && distance(p, xyz(&edge.obj("StopVertex")?.obj("Point")?)?) < 1e-5,
                    "Unrecognized singular trim"
                );
                continue;
            }
            if matches!(kind, 5124 | 5125) {
                let g = edge.obj("Geometry")?;
                let o = xyz(&g.obj("Center")?)?;
                let n = unit(inspect::vector(&g.obj("Normal")?)?)?;
                if norm(cross(sub(o, f.o), f.w.normal)) < 1e-6 && norm(cross(n, f.w.normal)) < EPS {
                    let r = g.number("Radius")? * 10.;
                    let p = [r - f.r, dot(sub(o, f.o), f.w.normal), 0.];
                    let d = side.forward(p);
                    ensure!(
                        distance(side.point(d), p) < 1e-5,
                        "Trim outside analytic support"
                    );
                    let arc = if kind == 5125 {
                        Some(Window::read(&edge, o, r)?)
                    } else {
                        None
                    };
                    trim.ring(f, side, d, arc, index);
                    continue;
                }
            }
            let eval = edge.obj("Evaluator")?;
            let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
            let pts = eval.strokes_mm(lo, hi, SAG)?;
            ensure!(pts.len() >= 2, "Empty trim strokes");
            profiles.remaining = profiles
                .remaining
                .checked_sub(pts.len())
                .context("Surface trim budget exceeded")?;
            for pts in pts.windows(2) {
                // A straight line is not generally straight in polar coordinates.
                let (a, b) = (pts[0], pts[1]);
                let h = if kind == 5123 {
                    (distance(a, b) / (8. * SAG * f.r).sqrt())
                        .ceil()
                        .clamp(1., 2048.) as usize
                } else {
                    1
                };
                if h > 1 {
                    profiles.remaining = profiles
                        .remaining
                        .checked_sub(h - 1)
                        .context("Line subdivision budget exceeded")?;
                }
                let mut prev = a;
                for j in 1..=h {
                    let next = add(a, mul(sub(b, a), j as f64 / h as f64));
                    trim.chord(f, side, [prev, next], index, SAG);
                    prev = next;
                }
            }
        }
        Ok(trim)
    }
}
