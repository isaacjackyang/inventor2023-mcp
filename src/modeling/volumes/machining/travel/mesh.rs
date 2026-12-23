use super::*;
use envelope::Box3;

pub(super) struct Piece {
    pub surface: Surface,
    pub exact: f64,
    pub uncertainty: f64,
    pub excess: f64,
    pub missing: f64,
    pub range: Box3,
}
impl Piece {
    pub fn intersection(&self, stock: &Surface, limits: &Box3) -> Result<[f64; 2]> {
        if self.range.separate(limits) {
            return Ok([0.; 2]);
        }
        let (value, _) = common_volume(stock, &self.surface)?;
        let max = stock.volume.min(self.surface.volume);
        let eps = max * 1e-7 + 1e-8;
        ensure!(
            value.is_finite() && value >= -eps && value <= max + eps,
            "Inconsistent path intersection"
        );
        let common = value.clamp(0., max);
        let high = (common + self.missing)
            .min(self.exact + self.uncertainty)
            .min(stock.volume);
        let low = (common - self.excess).max(0.);
        ensure!(low <= high + eps, "Invalid swept intersection bounds");
        Ok([low.min(high), high])
    }
}

pub(super) fn build(
    motion: &Motion,
    frame: &Frame,
    pose: &pattern::Pose,
    plan: &Plan,
    outer: usize,
) -> Result<Piece> {
    let mut mesh = Facets {
        pts: vec![],
        tris: vec![],
        normals: vec![],
    };
    let m = motion.stations.len();
    let mut exact = Sum::default();
    let (mut excess, mut missing) = (Sum::default(), Sum::default());
    let reflected = pose.matrix[0][0] * pose.matrix[1][1] < pose.matrix[1][0] * pose.matrix[0][1];
    let backward = motion.length == 0. && motion.legs[0].turn > 0.;
    for id in std::iter::once(outer).chain(plan.children(outer)) {
        let hole = id != outer;
        let invert = reflected ^ backward ^ hole;
        let sign = if hole { -1. } else { 1. };
        let ring = &plan.rings[id];
        let pts = &ring.points;
        let n = pts.len();
        let base = mesh.pts.len();
        for s in &motion.stations {
            for &[x, y] in pts {
                let [v, z] = s.at(y);
                let [tx, ty] = pose.apply([x, v]);
                check::coord(add(frame.world([tx, ty]), mul(frame.z, z)))?;
                mesh.pts.push([tx, ty, z]);
            }
        }
        connect(&mut mesh, pts, base, m, motion.full, invert);
        exact.add(sign * ring.area * (motion.length + motion.y_weight * ring.center[1]));
        // For each strip, integrate the difference between a circular sector
        // and its chord over local X. The radius is affine along an edge.
        // Keep added and missing wedges separate: cancellation is not valid
        // when only a portion of the cutter intersects a workpiece.
        for band in &motion.bands {
            let a = band.angle;
            let gap = if a.abs() < 0.001 {
                a.powi(3) * (1. / 6. - a * a / 120.)
            } else {
                a - a.sin()
            };
            for j in 0..n {
                let [x0, y0] = pts[j];
                let [x1, y1] = pts[(j + 1) % n];
                let r0 = y0 - band.radius;
                let r1 = y1 - band.radius;
                let delta = sign
                    * band.outward
                    * (x0 - x1)
                    * gap
                    * band.count as f64
                    * (r0 * r0 + r0 * r1 + r1 * r1)
                    / 6.;
                if delta > 0. {
                    missing.add(delta)
                } else {
                    excess.add(-delta)
                }
            }
        }
    }
    let surface = Surface::project(&mesh, [0.; 3])?;
    ensure!(
        exact.value.is_finite()
            && exact.value > 1e-8
            && (surface.volume + missing.value - excess.value - exact.value).abs()
                <= 1e-7 * exact.value + 1e-7,
        "Swept mesh and analytical volume disagree. Inspect the profile or adjust chord_mm"
    );
    Ok(Piece {
        surface,
        exact: exact.value,
        uncertainty: 0.,
        missing: missing.value,
        excess: excess.value,
        range: Box3::from_mesh(&mesh, motion.max_sag),
    })
}

pub(super) fn connect(
    mesh: &mut Facets,
    pts: &[P2],
    base: usize,
    m: usize,
    full: bool,
    invert: bool,
) {
    let n = pts.len();
    let idx = |i: usize, j: usize| base + (i % m) * n + j % n;
    let mut push = |a, b, c| mesh.tris.push(if invert { [a, c, b] } else { [a, b, c] });
    for i in 0..m - usize::from(!full) {
        for j in 0..n {
            let a = idx(i, j);
            let b = idx(i, j + 1);
            let c = idx(i + 1, j + 1);
            let d = idx(i + 1, j);
            push(a, b, c);
            push(a, c, d);
        }
    }
    if !full {
        // Oriented cap fans also integrate concave rings. Start off the
        // axis so that collapsed edges cannot duplicate a radial diagonal.
        let pivot = (0..n)
            .max_by(|&a, &b| pts[a][1].abs().total_cmp(&pts[b][1].abs()))
            .unwrap_or(0);
        for j in 1..n - 1 {
            push(idx(0, pivot), idx(0, pivot + j + 1), idx(0, pivot + j));
            push(
                idx(m - 1, pivot),
                idx(m - 1, pivot + j),
                idx(m - 1, pivot + j + 1),
            );
        }
    }
}
