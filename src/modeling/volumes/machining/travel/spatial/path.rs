//! Parallel transport of the section frame on a G1 chain.
use super::*;
mod cubic;
mod paired;
mod rail;
mod space;
use cubic::Cubic;
pub(super) use rail::scale_bound;

#[derive(Clone, Copy)]
pub(super) struct Basis {
    pub c: P3,
    pub x: P3,
    pub y: P3,
    pub t: P3,
    pub scale: f64,
}
impl Basis {
    fn axis(self, p: P2) -> P3 {
        add(mul(self.x, p[0]), mul(self.y, p[1]))
    }
    pub fn map(self, p: P2) -> P3 {
        add(self.c, mul(self.axis(p), self.scale))
    }
    fn bend(self, n: P2, r: f64, beta: f64) -> Self {
        let normal = self.axis(n);
        let (s, c) = beta.sin_cos();
        let shift = sub(mul(normal, c - 1.), mul(self.t, s));
        Self {
            c: add(
                self.c,
                mul(
                    add(mul(self.t, s), mul(normal, 2. * (beta / 2.).sin().powi(2))),
                    r,
                ),
            ),
            t: add(mul(self.t, c), mul(normal, s)),
            x: add(self.x, mul(shift, n[0])),
            y: add(self.y, mul(shift, n[1])),
            scale: 1.,
        }
    }
}

// The end rectangles and intersections of corresponding corner tangents
// enclose a whole arc interval. Reject pairs without proven separation.
struct Cell {
    pts: Vec<P3>,
    axes: [P3; 4],
    bounds: Box3,
    pad: f64,
}
impl Cell {
    fn new(a: Basis, b: Basis, n: P2, span: f64, step: f64, r: f64) -> Self {
        let mut pts = Vec::with_capacity(12);
        let side = [n[1], -n[0]];
        for u in [-span, span] {
            for v in [-span, span] {
                let p = std::array::from_fn(|k| side[k] * u + n[k] * v);
                pts.push(a.map(p));
                pts.push(b.map(p));
                if step != 0. {
                    pts.push(add(a.map(p), mul(a.t, (r - v) * (step / 2.).tan())));
                }
            }
        }
        let bounds = Box3::from_points(&pts, 0.);
        Self {
            pts,
            axes: [a.t, b.t, a.axis(n), a.axis(side)],
            bounds,
            pad: 0.,
        }
    }
    fn range(&self, d: P3) -> P2 {
        self.pts
            .iter()
            .map(|&p| dot(p, d))
            .fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], v| {
                [lo.min(v), hi.max(v)]
            })
    }
    fn separate(&self, b: &Self) -> bool {
        self.bounds.separate(&b.bounds)
            || self.axes.iter().chain(&b.axes).any(|&d| {
                let a = self.range(d);
                let z = b.range(d);
                a[0] > z[1] + 1e-7 + self.pad + b.pad || z[0] > a[1] + 1e-7 + self.pad + b.pad
            })
    }
}
pub(super) struct Deviation {
    pub index: usize,
    pub axis: Option<P2>,
    pub area_per_width: f64,
}
#[derive(Default)]
pub(super) struct Pairing {
    pub error: f64,
    pub peak: f64,
    pub points: Vec<P3>,
    pub spans: usize,
    pub checks: usize,
}
pub(super) struct Motion3 {
    pub pairing: Pairing,
    pub deviations: Vec<Deviation>,
    pub frame_error: f64,
    pub length_error: f64,
    pub stations: Vec<Basis>,
    pub path: Vec<Leg3>,
    pub rail: Option<Vec<Leg3>>,
    pub length: f64,
    pub weight: f64,
    pub bend: P2,
    pub max_rate: f64,
    pub bands: Vec<(P2, Band)>,
    pub sag: f64,
}
impl Motion3 {
    pub fn new(
        segments: &[Segment],
        guide: Option<&Guide>,
        span: f64,
        tol: f64,
        frame: &Frame,
    ) -> Result<Self> {
        ensure!(
            (1..=64).contains(&segments.len()),
            "Use 1-64 spatial segments"
        );
        let scale = guide.and_then(|g| g.end_scale).unwrap_or(1.);
        ensure!(
            (0.001..=1000.).contains(&scale),
            "Use end_scale in 0.001..1000"
        );
        ensure!(
            scale == 1. || matches!(segments, [Segment::Line { .. }]),
            "Scaling needs one straight path"
        );
        let mut a = Basis {
            c: [0.; 3],
            x: [1., 0., 0.],
            y: [0., 1., 0.],
            t: [0., 0., 1.],
            scale: 1.,
        };
        let mut m = Self {
            pairing: Pairing::default(),
            deviations: vec![],
            frame_error: 0.,
            length_error: 0.,
            stations: vec![a],
            path: vec![],
            rail: guide.map(|_| vec![]),
            length: 0.,
            weight: 0.,
            bend: [0.; 2],
            max_rate: 0.,
            bands: vec![],
            sag: 0.,
        };
        if let Some(g) = guide
            && let Some(rail) = &g.rail
        {
            if matches!(segments, [Segment::Line { .. }]) {
                return rail::guided(m, g, rail, segments, frame, span, tol);
            }
            return paired::guided(m, g, rail, segments, frame, span, tol);
        }
        let mut cells: Vec<Cell> = vec![];
        for seg in segments {
            let (length, n, r, turn, count) = match *seg {
                Segment::Line { length_mm: h } => {
                    positive(h)?;
                    m.weight += h * (1. + scale + scale * scale) / 3.;
                    (h, [0., 1.], 0., 0., 1)
                }
                Segment::Bezier3d {
                    control_mm,
                    ref source_3d,
                } => {
                    ensure!(
                        guide.is_none(),
                        "A space cubic requires an explicit rail or no guide"
                    );
                    let mut context = cubic::Sweep {
                        motion: &mut m,
                        cells: &mut cells,
                        frame,
                        span,
                        tol,
                    };
                    a = context.space(a, control_mm, source_3d.as_ref())?;
                    continue;
                }
                Segment::Bezier {
                    control_mm,
                    bend_plane_deg,
                } => {
                    let mut context = cubic::Sweep {
                        motion: &mut m,
                        cells: &mut cells,
                        frame,
                        span,
                        tol,
                    };
                    a = context.append(a, control_mm, bend_plane_deg, guide)?;
                    continue;
                }
                Segment::Arc {
                    radius_mm: radius,
                    angle_deg,
                    bend_plane_deg,
                } => {
                    positive(radius)?;
                    ensure!(
                        radius > span + 1e-6,
                        "Section envelope reaches the bend center"
                    );
                    ensure!(
                        angle_deg.abs() >= 1e-5
                            && angle_deg.abs() < 360.
                            && bend_plane_deg.abs() <= 360.,
                        "Bad turn or bend plane"
                    );
                    let turn = angle_deg.to_radians();
                    let (x, y) = bend_plane_deg.to_radians().sin_cos();
                    let n = [x, y];
                    let r = radius * turn.signum();
                    let count = intervals(turn, radius + span, tol, 0.1);
                    let angle = turn.abs() / count as f64;
                    m.sag = m.sag.max(2. * (radius + span) * (angle / 4.).sin().powi(2));
                    m.bands.push((
                        n,
                        Band {
                            radius: r,
                            count,
                            angle,
                            outward: -turn.signum(),
                        },
                    ));
                    let length = r * turn;
                    m.weight += length;
                    m.bend[0] -= turn * x;
                    m.bend[1] -= turn * y;
                    (length, n, r, turn, count)
                }
            };
            m.length += length;
            ensure!(
                count <= 2048 && cells.len() + count <= 2048,
                "Over 2048 spatial intervals. Increase chord_mm"
            );
            let start = a;
            let at = |f: f64| {
                if turn == 0. {
                    Basis {
                        c: add(start.c, mul(start.t, length * f)),
                        scale: 1. + (scale - 1.) * f,
                        ..start
                    }
                } else {
                    start.bend(n, r, turn * f)
                }
            };
            for i in 1..=count {
                let b = at(i as f64 / count as f64);
                check::coord(b.c)?;
                let cell = Cell::new(a, b, n, span, turn / count as f64, r);
                ensure!(
                    cells.iter().rev().skip(1).all(|old| cell.separate(old)),
                    "Spatial sweep envelopes may intersect. Check bends and spacing"
                );
                cells.push(cell);
                m.stations.push(b);
                a = b;
            }
            let dir = |p: P3| {
                add(
                    add(mul(frame.x, p[0]), mul(frame.y, p[1])),
                    mul(frame.z, p[2]),
                )
            };
            let point = |p: P3| add(frame.origin, dir(p));
            let leg = |p: P2| -> Result<Leg3> {
                let from = point(start.map(p));
                let end = point(a.map(p));
                check::coord(from)?;
                check::coord(end)?;
                let mid = (turn != 0.).then(|| point(at(0.5).map(p)));
                if let Some(mid) = mid {
                    check::coord(mid)?;
                }
                let dist = if turn == 0. {
                    select::distance(from, end)
                } else {
                    (r - dot2(p, n)) * turn
                };
                ensure!(dist > 1e-6, "Collapsed path or rail");
                Ok(Leg3 {
                    spatial: false,
                    source_3d: None,
                    poles_world_mm: None,
                    start_world_mm: from,
                    end_world_mm: end,
                    mid_world_mm: mid,
                    tangent: if turn == 0. {
                        unit(sub(end, from))?
                    } else {
                        dir(start.t)
                    },
                    normal: if turn == 0. && scale != 1. && p != [0.; 2] {
                        dir(unit(start.axis([p[1], -p[0]]))?)
                    } else {
                        dir(start.axis(n))
                    },
                    length_mm: dist,
                    turn_deg: turn.to_degrees(),
                })
            };
            m.path.push(leg([0.; 2])?);
            if let (Some(g), Some(rail)) = (guide, &mut m.rail) {
                rail.push(leg(g.offset_mm)?);
            }
        }
        m.max_rate =
            m.weight + m.length_error + m.pairing.error + span * m.bend[0].hypot(m.bend[1]);
        Ok(m)
    }
}
