//! Analytic sketch topology and moments, plus an independently bounded chord approximation.
use super::*;
use crate::modeling::reconstruction::{
    infer::Disk,
    outline::{Arc, inside},
};
use std::f64::consts::{FRAC_PI_2, TAU};

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum Section {
    /// Omit the repeated closing point.
    Polygon {
        points_mm: Vec<P2>,
    },
    Circle {
        center_mm: P2,
        diameter_mm: f64,
    },
    /// Last edge ends at start_mm. Arc passes through mid_mm.
    Contour {
        start_mm: P2,
        edges: Vec<Curve>,
    },
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum Curve {
    Line { end_mm: P2 },
    Arc { mid_mm: P2, end_mm: P2 },
}
fn delta(p: P2, o: P2) -> P2 {
    [p[0] - o[0], p[1] - o[1]]
}
fn len([x, y]: P2) -> f64 {
    x.hypot(y)
}
fn det(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn arc(start: P2, mid: P2, end: P2) -> Result<Arc> {
    let (a, b) = (delta(mid, start), delta(end, start));
    let d = 2. * det(a, b);
    ensure!(d.abs() > 1e-10, "Collinear arc points");
    let (u, v) = (dot2(a, a), dot2(b, b));
    let center = [
        start[0] + (u * b[1] - v * a[1]) / d,
        start[1] + (v * a[0] - u * b[0]) / d,
    ];
    let radius = len(delta(start, center));
    ensure!((1e-6..=1e6).contains(&radius), "Invalid profile arc radius");
    let angle = |p: P2| (p[1] - center[1]).atan2(p[0] - center[0]);
    let start_rad = angle(start);
    let sweep_rad = d.signum() * ((angle(end) - start_rad) * d.signum()).rem_euclid(TAU);
    let arc = Arc {
        disk: Disk { center, radius },
        start_rad,
        sweep_rad,
    };
    ensure!(
        arc.covers(angle(mid)) && (len(delta(mid, center)) - radius).abs() < 1e-6,
        "Unstable three-point arc"
    );
    Ok(arc)
}
impl Section {
    fn wire(&self) -> Result<Vec<Edge>> {
        let mut w = vec![];
        match self {
            Self::Polygon { points_mm: p } => {
                ensure!((3..=256).contains(&p.len()), "Use 3-256 polygon points");
                for (i, &start) in p.iter().enumerate() {
                    w.push(Edge {
                        start,
                        end: p[(i + 1) % p.len()],
                        arc: None,
                    });
                }
            }
            Self::Circle {
                center_mm: c,
                diameter_mm: d,
            } => {
                positive(*d)?;
                let disk = Disk {
                    center: *c,
                    radius: *d / 2.,
                };
                for i in 0..4 {
                    let a = Arc {
                        disk,
                        start_rad: i as f64 * FRAC_PI_2,
                        sweep_rad: FRAC_PI_2,
                    };
                    w.push(Edge {
                        start: a.point(a.start_rad),
                        end: a.point(((i + 1) % 4) as f64 * FRAC_PI_2),
                        arc: Some(a),
                    });
                }
            }
            Self::Contour { start_mm, edges } => {
                ensure!((2..=256).contains(&edges.len()), "Use 2-256 contour edges");
                let mut start = *start_mm;
                for e in edges {
                    let (end, arc) = match *e {
                        Curve::Line { end_mm } => (end_mm, None),
                        Curve::Arc { mid_mm, end_mm } => {
                            (end_mm, Some(arc(start, mid_mm, end_mm)?))
                        }
                    };
                    w.push(Edge { start, end, arc });
                    start = end;
                }
                ensure!(start == *start_mm, "Close each contour at start_mm");
            }
        }
        for (i, e) in w.iter().enumerate() {
            ensure!(
                e.start.iter().all(|v| v.abs() <= 1e6) && len(delta(e.start, e.end)) > 1e-6,
                "Invalid section edge"
            );
            for (j, &b) in w[..i].iter().enumerate() {
                ensure!(
                    e.separate(b, j + 1 == i || (j == 0 && i + 1 == w.len())),
                    "Section intersects or backtracks"
                );
            }
        }
        Ok(w)
    }
}
pub(super) struct Shape {
    pub wires: Vec<Vec<Edge>>,
    pub plan: Plan,
    pub span: f64,
    pub sag: f64,
    // Signed deviations of the exact wire from its chord polygon, by loop.
    pub gaps: Vec<P2>,
}
impl Shape {
    pub fn new(sections: &[Section], tol: f64) -> Result<Self> {
        ensure!((1..=64).contains(&sections.len()), "Use 1-64 sections");
        let mut wires: Vec<Vec<Edge>> = vec![];
        let mut samples = vec![];
        let mut metrics = vec![];
        let mut gaps = vec![];
        let (mut span, mut sag) = (0_f64, 0_f64);
        let mut count = 0;
        for section in sections {
            let wire = section.wire()?;
            count += wire.len();
            ensure!(count <= 512, "Over 512 native section edges");
            for &e in &wire {
                ensure!(
                    wires.iter().flatten().all(|&b| e.separate(b, false)),
                    "Sections cross, touch or overlap"
                );
                span = span.max(e.farthest([0.; 2]));
            }
            let o = wire[0].start;
            let (mut area, mut length, mut moment, mut pts, mut gap) =
                (0., 0., [0.; 2], vec![], [0.; 2]);
            for e in &wire {
                pts.push(e.start);
                let (a, b) = (delta(e.start, o), delta(e.end, o));
                let tri = det(a, b) * 0.5;
                area += tri;
                for k in 0..2 {
                    moment[k] += tri * (a[k] + b[k]) / 3.;
                }
                if let Some(arc) = e.arc {
                    let (r, t) = (arc.disk.radius, arc.sweep_rad);
                    let n = intervals(t, r, tol, 0.4);
                    ensure!(
                        n <= 256 && pts.len() + n - 1 <= 256,
                        "Section exceeds 256 vertices. Increase chord_mm"
                    );
                    let step = t / n as f64;
                    sag = sag.max(r * (1. - (step / 2.).cos()));
                    for i in 1..n {
                        pts.push(arc.point(arc.start_rad + step * i as f64));
                    }
                    gap[usize::from(t > 0.)] += 0.5 * r * r * sector(step).abs() * n as f64;
                    let cap = 0.5 * r * r * sector(t);
                    area += cap;
                    length += r * t.abs();
                    let c = arc.disk.center;
                    let m = arc.mid();
                    for k in 0..2 {
                        moment[k] += cap * (c[k] - o[k])
                            + (m[k] - c[k]) * 2. / 3. * r * r * (t / 2.).sin().powi(3);
                    }
                } else {
                    length += len(delta(e.end, e.start));
                }
            }
            ensure!(area.abs() > 1e-9, "Degenerate curved loop");
            if area < 0. {
                gap.reverse();
            }
            gaps.push(gap);
            metrics.push((
                area.abs(),
                std::array::from_fn(|k| o[k] + moment[k] / area),
                length,
            ));
            samples.push(pts);
            wires.push(wire);
        }
        let mut plan = Plan::new(&samples)?;
        for (i, w) in wires.iter().enumerate() {
            for (j, b) in wires.iter().enumerate().filter(|(j, _)| *j != i) {
                let parents =
                    std::iter::successors(plan.rings[i].parent, |&p| plan.rings[p].parent);
                ensure!(
                    inside(b, w[0].start) == parents.into_iter().any(|k| k == j),
                    "Section chords change nesting. Reduce chord_mm"
                );
            }
        }
        plan.curve_metrics(&metrics)?;
        Ok(Self {
            plan,
            wires,
            span,
            sag,
            gaps,
        })
    }
    pub fn check_guide(&self, p: P2) -> Result<()> {
        ensure!(
            len(p) > 1e-6
                && self
                    .plan
                    .outer
                    .iter()
                    .any(|&i| self.wires[i].iter().any(|e| e.distance(p) < 1e-7)),
            "Guide must start on a filled perimeter away from the path"
        );
        Ok(())
    }
}
