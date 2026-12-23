use super::*;
pub(super) fn build(
    m: &Motion3,
    frame: &Frame,
    pose: &pattern::Pose,
    plan: &Plan,
    outer: usize,
    gaps: &[P2],
) -> Result<Piece> {
    let mut mesh = Facets {
        pts: vec![],
        tris: vec![],
        normals: vec![],
    };
    let (mut exact, mut excess, mut missing) = (Sum::default(), Sum::default(), Sum::default());
    let mut uncertainty = 0.;
    let reflected = pose.matrix[0][0] * pose.matrix[1][1] < pose.matrix[0][1] * pose.matrix[1][0];
    for id in std::iter::once(outer).chain(plan.children(outer)) {
        let hole = id != outer;
        let sign = if hole { -1. } else { 1. };
        let ring = &plan.rings[id];
        let pts = &ring.points;
        let base = mesh.pts.len();
        for station in &m.stations {
            for &p in pts {
                let [x, y, z] = station.map(p);
                let [tx, ty] = pose.apply([x, y]);
                check::coord(add(frame.world([tx, ty]), mul(frame.z, z)))?;
                mesh.pts.push([tx, ty, z]);
            }
        }
        mesh::connect(
            &mut mesh,
            pts,
            base,
            m.stations.len(),
            false,
            reflected ^ hole,
        );
        // Integrate the Jacobian of each transported section. On a turn
        // it is affine in XY. A linear isotropic scale contributes s².
        exact.add(sign * ring.area * (m.weight + dot2(m.bend, ring.center)));
        let mut gap = gaps[id];
        if hole {
            gap.reverse();
        }
        excess.add(gap[0] * m.max_rate);
        missing.add(gap[1] * m.max_rate);
        uncertainty += ring.area * (m.length_error + m.pairing.error);
        // Integrate the homotopy from each curved side to its chord strip.
        // A diagonal triangulation of the bilinear strip adds a second gap.
        // For fixed station fraction t the discrepancy is a triangle with
        // area proportional to t(1-t), hence |det|/12 over the entire strip.
        for e in &m.deviations {
            let a = base + e.index * pts.len();
            let b = a + pts.len();
            let mut gap = 0.;
            for i in 0..pts.len() {
                let j = (i + 1) % pts.len();
                let edge = [pts[j][0] - pts[i][0], pts[j][1] - pts[i][1]];
                let width = e
                    .axis
                    .map_or_else(|| edge[0].hypot(edge[1]), |axis| dot2(axis, edge).abs());
                let o = mesh.pts[a + i];
                let u = sub(mesh.pts[a + j], o);
                let v = sub(mesh.pts[b + i], o);
                let w = sub(mesh.pts[b + j], o);
                gap += e.area_per_width * width + dot(cross(u, v), w).abs() / 12.;
            }
            excess.add(gap);
            missing.add(gap);
        }
        // Project the polygon onto the local binormal and bend direction.
        // Keep positive and negative sector wedges separate for partial cuts.
        for &(n, ref band) in &m.bands {
            let axis = [n[1], -n[0]];
            let w = sign * band.outward * sector(band.angle) * band.count as f64 / 6.;
            for (&a, &b) in pts.iter().zip(pts.iter().cycle().skip(1)) {
                let u = dot2(n, a) - band.radius;
                let v = dot2(n, b) - band.radius;
                let d = w * (dot2(axis, a) - dot2(axis, b)) * (u * u + u * v + v * v);
                if d > 0. {
                    missing.add(d)
                } else {
                    excess.add(-d)
                }
            }
        }
    }
    excess.add(uncertainty);
    missing.add(uncertainty);
    let surface = Surface::project(&mesh, [0.; 3])?;
    let exact = exact.value;
    let diff = exact - surface.volume;
    let eps = 1e-7 + exact * 1e-7;
    ensure!(
        exact.is_finite()
            && exact > 1e-8
            && diff <= missing.value + eps
            && diff >= -excess.value - eps,
        "Spatial mesh and analytical volume disagree"
    );
    Ok(Piece {
        surface,
        exact,
        uncertainty,
        missing: missing.value.min(excess.value + diff + uncertainty).max(0.),
        excess: excess.value.min(missing.value - diff + uncertainty).max(0.),
        range: Box3::from_mesh(&mesh, m.sag),
    })
}
