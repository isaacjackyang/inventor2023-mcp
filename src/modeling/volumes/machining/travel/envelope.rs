use super::*;
#[derive(Clone, Copy)]
pub(super) struct Box3 {
    lo: P3,
    hi: P3,
}
impl Box3 {
    pub fn empty() -> Self {
        Self {
            lo: [f64::INFINITY; 3],
            hi: [f64::NEG_INFINITY; 3],
        }
    }
    pub fn from_mesh(mesh: &Facets, pad: f64) -> Self {
        Self::from_points(&mesh.pts, pad)
    }
    pub fn from_points(points: &[P3], pad: f64) -> Self {
        let mut b = Self::empty();
        for p in points {
            for (k, &v) in p.iter().enumerate() {
                b.lo[k] = b.lo[k].min(v - pad);
                b.hi[k] = b.hi[k].max(v + pad);
            }
        }
        b
    }
    pub fn include(&mut self, b: &Self) {
        for i in 0..3 {
            self.lo[i] = self.lo[i].min(b.lo[i]);
            self.hi[i] = self.hi[i].max(b.hi[i]);
        }
    }
    pub fn separate(&self, b: &Self) -> bool {
        (0..3).any(|k| self.lo[k] > b.hi[k] + 1e-7 || b.lo[k] > self.hi[k] + 1e-7)
    }
}
// For each small bend, the two end radii and the intersection of the
// outer tangents enclose every offset between them. SAT on these convex
// bounds catches nonlocal crossings even between the sampled stations.
pub(super) struct Cell([P2; 5], P2, P2);
impl Cell {
    fn new(a: Station, b: Station, [lo, hi]: P2, radius: f64) -> Self {
        let mut pts = [a.at(lo), b.at(lo), b.at(hi), a.at(hi), a.at(lo)];
        let half = (b.beta - a.beta) / 2.;
        if half != 0. {
            let r = if radius > 0. { lo } else { hi };
            let pivot = a.at(radius);
            let d = (r - radius) / half.cos();
            let (s, c) = (a.beta + half).sin_cos();
            pts[4] = [pivot[0] + c * d, pivot[1] - s * d];
        }
        let range = |k: usize| {
            pts.iter()
                .fold([f64::INFINITY, f64::NEG_INFINITY], |[l, h], p| {
                    [l.min(p[k]), h.max(p[k])]
                })
        };
        Self(pts, range(0), range(1))
    }
    fn separate(&self, b: &Self) -> bool {
        let gap = |p: P2, q: P2| p[1] + 1e-8 < q[0] || q[1] + 1e-8 < p[0];
        if gap(self.1, b.1) || gap(self.2, b.2) {
            return true;
        }
        for c in [self, b] {
            for (j, p) in c.0.iter().enumerate() {
                for q in &c.0[..j] {
                    let (dx, dy) = (p[0] - q[0], p[1] - q[1]);
                    let len = dx.hypot(dy);
                    if len < 1e-10 {
                        continue;
                    }
                    let project = |s: &Self| {
                        s.0.iter()
                            .fold([f64::INFINITY, f64::NEG_INFINITY], |[l, h], v| {
                                let d = ((v[0] - q[0]) * dy - (v[1] - q[1]) * dx) / len;
                                [l.min(d), h.max(d)]
                            })
                    };
                    if gap(project(self), project(b)) {
                        return true;
                    }
                }
            }
        }
        false
    }
}
pub(super) fn extend(
    cells: &mut Vec<Cell>,
    a: Station,
    b: Station,
    span: P2,
    radius: f64,
) -> Result<()> {
    let cell = Cell::new(a, b, span, radius);
    ensure!(
        cells[..cells.len().saturating_sub(1)]
            .iter()
            .all(|prior| cell.separate(prior)),
        "Self-crossing or inseparable sweep envelopes. Check the bends or reduce chord_mm"
    );
    cells.push(cell);
    Ok(())
}
