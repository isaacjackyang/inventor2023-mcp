//! Analytic tests for planar lines and circular arcs. Sampling is never used
//! to decide whether a hole or pocket fits.
use super::infer::{Disk, Frame, gap, seg_dist, side};
use super::*;

#[derive(Clone, Copy, Debug, Serialize)]
pub(in crate::modeling) struct Arc {
    pub disk: Disk,
    pub start_rad: f64,
    pub sweep_rad: f64,
}
fn angle(c: P2, p: P2) -> f64 {
    (p[1] - c[1]).atan2(p[0] - c[0])
}
impl Arc {
    pub fn point(self, t: f64) -> P2 {
        let (s, c) = t.sin_cos();
        [
            self.disk.center[0] + self.disk.radius * c,
            self.disk.center[1] + self.disk.radius * s,
        ]
    }
    pub fn covers(self, t: f64) -> bool {
        ((t - self.start_rad) * self.sweep_rad.signum()).rem_euclid(TAU) <= self.sweep_rad.abs()
    }
    pub fn mid(self) -> P2 {
        self.point(self.start_rad + self.sweep_rad / 2.)
    }
    fn closest(self, p: P2) -> Option<P2> {
        let t = angle(self.disk.center, p);
        self.covers(t).then(|| self.point(t))
    }
}

#[derive(Clone, Copy, Debug, Serialize)]
pub(in crate::modeling) struct Segment {
    pub start: P2,
    pub end: P2,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub arc: Option<Arc>,
}
impl Segment {
    pub fn matches(self, other: Self) -> bool {
        let same = |p, q| gap(p, q) < EPS;
        ((same(self.start, other.start) && same(self.end, other.end))
            || (same(self.end, other.start) && same(self.start, other.end)))
            && match (self.arc, other.arc) {
                (None, None) => true,
                (Some(a), Some(b)) => same(a.mid(), b.mid()) && a.disk.same(b.disk),
                _ => false,
            }
    }
    pub fn distance(self, p: P2) -> f64 {
        match self.arc {
            None => seg_dist(p, self.start, self.end),
            Some(a) => gap(p, self.start)
                .min(gap(p, self.end))
                .min(a.closest(p).map_or(f64::INFINITY, |q| gap(p, q))),
        }
    }
    pub fn farthest(self, c: P2) -> f64 {
        let mut r = gap(c, self.start).max(gap(c, self.end));
        if let Some(a) = self.arc
            && a.covers(angle(c, a.disk.center))
        {
            r = r.max(gap(c, a.disk.center) + a.disk.radius)
        }
        r
    }
    fn crossings(self, [x, y]: P2) -> usize {
        let (a, b) = (self.start, self.end);
        let Some(arc) = self.arc else {
            return usize::from(
                (a[1] > y) != (b[1] > y) && x < a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]),
            );
        };
        // Split at the two Y extrema. Half-open intervals count a shared
        // vertex just once, including at tangencies.
        let [cx, cy] = arc.disk.center;
        let r = arc.disk.radius;
        let mut bounds = vec![(0., a[1]), (arc.sweep_rad.abs(), b[1])];
        for s in [-1., 1.] {
            let t = s * PI / 2.;
            if arc.covers(t) {
                let offset = ((t - arc.start_rad) * arc.sweep_rad.signum()).rem_euclid(TAU);
                if offset > 1e-12 && offset < arc.sweep_rad.abs() - 1e-12 {
                    bounds.push((offset, cy + s * r))
                }
            }
        }
        bounds.sort_by(|a, b| a.0.total_cmp(&b.0));
        let dx = (r * r - (y - cy).powi(2)).max(0.).sqrt();
        bounds
            .windows(2)
            .filter(|w| {
                let mid = arc.start_rad + arc.sweep_rad.signum() * (w[0].0 + w[1].0) * 0.5;
                (w[0].1 > y) != (w[1].1 > y) && x < cx + mid.cos().signum() * dx
            })
            .count()
    }
    // Test all possible interior intersections as well as end contacts.
    // Neighbouring segments may share endpoints but may not overlap.
    pub fn separate(self, b: Self, adjacent: bool) -> bool {
        let allowed = |p| {
            adjacent
                && [self.start, self.end].iter().any(|&q| gap(q, p) < EPS)
                && [b.start, b.end].iter().any(|&q| gap(q, p) < EPS)
        };
        let ok = |p| allowed(p) || self.distance(p) > EPS || b.distance(p) > EPS;
        if ![self.start, self.end, b.start, b.end].into_iter().all(ok) {
            return false;
        }
        match (self.arc, b.arc) {
            (None, None) => {
                let (a, c, d, e) = (self.start, self.end, b.start, b.end);
                (side(a, c, d) * side(a, c, e) >= 0. || side(d, e, a) * side(d, e, c) >= 0.)
                    && ok([(a[0] + c[0]) / 2., (a[1] + c[1]) / 2.])
            }
            (Some(_), None) => b.separate(self, adjacent),
            (None, Some(arc)) => {
                let c = arc.disk.center;
                let length = gap(self.start, self.end);
                let dir: P2 = std::array::from_fn(|i| (self.end[i] - self.start[i]) / length);
                let t = (c[0] - self.start[0]) * dir[0] + (c[1] - self.start[1]) * dir[1];
                let foot: P2 = std::array::from_fn(|i| self.start[i] + t * dir[i]);
                let h = (arc.disk.radius.powi(2) - gap(foot, c).powi(2))
                    .max(0.)
                    .sqrt();
                [h, -h]
                    .into_iter()
                    .all(|d| ok(std::array::from_fn(|i| foot[i] + dir[i] * d)))
            }
            (Some(a), Some(other)) => {
                let (c, d) = (a.disk.center, other.disk.center);
                let dist = gap(c, d);
                if dist < EPS {
                    return ok(a.mid()) && ok(other.mid());
                }
                let (r, s) = (a.disk.radius, other.disk.radius);
                let [u, v] = [(d[0] - c[0]) / dist, (d[1] - c[1]) / dist];
                let x = (dist * dist + r * r - s * s) / (2. * dist);
                let y = (r * r - x * x).max(0.).sqrt();
                [[x, y], [x, -y], [r, 0.], [-r, 0.]]
                    .into_iter()
                    .all(|[t, h]| ok([c[0] + t * u - h * v, c[1] + t * v + h * u]))
            }
        }
    }
}

pub(in crate::modeling) fn inside(edges: &[Segment], p: P2) -> bool {
    edges.iter().map(|s| s.crossings(p)).sum::<usize>() % 2 == 1
}
pub(super) fn signed_area(edges: &[Segment]) -> f64 {
    edges
        .iter()
        .map(|s| {
            side(edges[0].start, s.start, s.end)
                + s.arc.map_or(0., |a| {
                    a.disk.radius.powi(2) * (a.sweep_rad - a.sweep_rad.sin())
                })
        })
        .sum::<f64>()
        * 0.5
}
pub(super) fn project(edges: &[Edge], f: Frame) -> Result<Vec<Segment>> {
    let mut path = vec![];
    for (i, e) in edges.iter().enumerate() {
        let start = f.xy(e.ends().0);
        let end = f.xy(edges[(i + 1) % edges.len()].ends().0);
        ensure!(gap(start, end) > EPS, "Collapsed segment");
        let arc = if let Edge::Arc {
            center,
            mid,
            r,
            sweep,
            ..
        } = *e
        {
            let center = f.xy(center);
            let mid = f.xy(mid);
            let mut arc = Arc {
                disk: Disk { center, radius: r },
                start_rad: angle(center, start),
                sweep_rad: sweep,
            };
            if gap(arc.mid(), mid) > EPS {
                arc.sweep_rad *= -1.
            }
            ensure!(
                gap(arc.mid(), mid) < EPS
                    && gap(arc.point(arc.start_rad + arc.sweep_rad), end) < EPS
                    && gap(arc.point(arc.start_rad), start) < EPS,
                "Arc span does not match endpoints"
            );
            Some(arc)
        } else {
            None
        };
        let segment = Segment { start, end, arc };
        for (j, &p) in path.iter().enumerate() {
            ensure!(
                segment.separate(p, j + 1 == i || (j == 0 && i + 1 == edges.len())),
                "Self-intersecting mixed outline"
            );
        }
        path.push(segment)
    }
    // STEP may split just one end of an extrusion at the surface seam.
    // Merge only contiguous spans on the same oriented support circle.
    while path.len() > 2 {
        let Some(i)=(0..path.len()).find(|&i|{
            matches!((path[i].arc,path[(i+1)%path.len()].arc),(Some(a),Some(b)) if a.disk.same(b.disk)&&a.sweep_rad*b.sweep_rad>0.)
        }) else {break};
        path.rotate_left(i);
        let b = path.remove(1);
        if let (Some(a), Some(next)) = (&mut path[0].arc, b.arc) {
            a.sweep_rad += next.sweep_rad;
            ensure!(
                a.sweep_rad.abs() < TAU && gap(a.point(a.start_rad + a.sweep_rad), b.end) < EPS,
                "Invalid split arc"
            );
            path[0].end = b.end;
        }
    }
    ensure!(signed_area(&path).abs() > EPS, "Empty mixed outline");
    Ok(path)
}
