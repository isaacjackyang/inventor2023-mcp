//! Validate each positive-winding decision against the local oriented sheet
//! count and the final stitched surface, including cells classified as buried.
use super::*;

#[derive(Default)]
struct Patch {
    total: f64,
    retained: f64,
    buried: f64,
    shared: f64,
}

struct Cell {
    facet: usize,
    points: Vec<P3>,
    area: f64,
    retained: bool,
}

pub(super) struct Review<'a> {
    source: &'a [Facet],
    normals: Vec<P3>,
    caps: &'a [usize],
    cells: Vec<Cell>,
    covered: Vec<f64>,
    patches: BTreeMap<usize, Patch>,
    exterior_area: f64,
    volume: f64,
    highest: i32,
}

fn area(points: &[P3], n: P3) -> f64 {
    let a = points[0];
    points[1..]
        .windows(2)
        .map(|p| dot(n, normal([a, p[0], p[1]])) * 0.5)
        .sum()
}

// Clip a convex source cell to one oriented triangle on its plane. The
// resulting area is independent of the triangulation chosen at stitching.
fn overlap(cell: &[P3], t: Facet, n: P3) -> f64 {
    let mut poly = cell.to_vec();
    for (a, b) in sides(t) {
        let axis = unit(cross(n, sub(b, a)));
        let mut next = Vec::with_capacity(poly.len() + 1);
        for (&p, &q) in poly.iter().zip(poly.iter().cycle().skip(1)) {
            let (u, v) = (dot(axis, sub(p, a)), dot(axis, sub(q, a)));
            if u >= 0. {
                next.push(p);
            }
            if (u > 0. && v < 0.) || (u < 0. && v > 0.) {
                next.push(add(p, mul(sub(q, p), u / (u - v))));
            }
        }
        if next.len() < 3 {
            return 0.;
        }
        poly = next;
    }
    area(&poly, n).max(0.)
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-8_f64 * a.abs().max(b.abs()) + 1e-10_f64
}

// Only roundoff in the local dot products is admissible. In particular,
// distinct parallel, axis-aligned sheets never share a carrier just because
// they lie within the global stitching tolerance.
pub(super) fn same_plane(a: Facet, n: P3, b: Facet, m: P3) -> bool {
    let on = |f: Facet, origin: P3, axis: P3| {
        f.iter().all(|&p| {
            let d = sub(p, origin);
            let scale = (0..3).map(|k| (d[k] * axis[k]).abs()).sum::<f64>();
            dot(d, axis).abs() <= (64. * f64::EPSILON * scale).min(EPS * 0.01)
        })
    };
    on(a, b[0], m) && on(b, a[0], n)
}

impl<'a> Review<'a> {
    pub(super) fn new(source: &'a [Facet], caps: &'a [usize]) -> Result<Self> {
        ensure!(source.len() == caps.len(), "Missing cap provenance");
        Ok(Self {
            source,
            caps,
            normals: source.iter().map(|&f| unit(normal(f))).collect(),
            cells: Vec::new(),
            covered: vec![0.; source.len()],
            patches: BTreeMap::new(),
            exterior_area: 0.,
            volume: 0.,
            highest: 0,
        })
    }

    // Keep both probes clear of every other finite triangle. A parallel
    // layer closer than the former fixed probe step can otherwise be skipped
    // twice. Only a genuinely coincident, aligned carrier adds a winding jump.
    pub(super) fn clearance(&self, i: usize, center: P3, h: &mut f64) -> Result<i32> {
        let n = self.normals[i];
        let mut multiplicity = 1;
        for (j, &f) in self.source.iter().enumerate() {
            if i == j {
                continue;
            }
            let m = self.normals[j];
            let d = dot(m, sub(center, f[0]));
            if d.abs() > 3. * *h {
                continue;
            }
            let foot = sub(center, mul(m, d));
            let inside_face = inside(foot, f, m);
            let edge_distance = sides(f)
                .into_iter()
                .map(|(a, b)| distance(center, project(center, a, b)))
                .fold(f64::INFINITY, f64::min);
            if inside_face && d.abs() <= EPS * 0.01 && norm(cross(n, m)) < 1e-10 {
                ensure!(
                    dot(n, m) > 0. && edge_distance > EPS && same_plane(self.source[i], n, f, m),
                    "Conflicting or unresolved coplanar sheets on facet {}",
                    i + 1
                );
                multiplicity += 1;
                continue;
            }
            let gap = if inside_face { d.abs() } else { edge_distance };
            *h = h.min(gap / 3.);
            ensure!(
                *h >= 2. * EPS,
                "Insufficient winding clearance on facet {}",
                i + 1
            );
        }
        Ok(multiplicity)
    }

    pub(super) fn record(
        &mut self,
        i: usize,
        cell: &[P3],
        outside: i32,
        inside: i32,
    ) -> Result<()> {
        let n = self.normals[i];
        let a = area(cell, n);
        ensure!(
            a > 0. && inside > outside && outside >= 0,
            "Invalid oriented winding cell"
        );
        let retained = outside == 0;
        self.highest = self.highest.max(inside);
        self.covered[i] += a;
        if self.caps[i] != 0 {
            let patch = self.patches.entry(self.caps[i]).or_default();
            patch.total += a;
            if retained {
                patch.retained += a;
                if inside > 1 {
                    patch.shared += a;
                }
            } else {
                patch.buried += a;
            }
        }
        if retained {
            // Equal oriented coplanar layers describe the same exterior once.
            let contribution = a / f64::from(inside - outside);
            self.exterior_area += contribution;
            self.volume += contribution * dot(n, sub(cell[0], self.source[0][0])) / 3.;
        }
        self.cells.push(Cell {
            facet: i,
            points: cell.to_vec(),
            area: a,
            retained,
        });
        Ok(())
    }

    fn check_surface(&self, mesh: &Mesh) -> Result<()> {
        ensure!(
            close(self.exterior_area, mesh.area) && close(self.volume, mesh.volume),
            "Stitched area or volume disagrees with the positive-winding cells"
        );
        let output = mesh
            .triangles
            .iter()
            .map(|tri| {
                let f = tri.map(|k| mesh.cage.v[k]);
                (
                    f,
                    unit(normal(f)),
                    [bounds(&f, 0), bounds(&f, 1), bounds(&f, 2)],
                )
            })
            .collect::<Vec<_>>();
        let mut budget = 30_000_000usize;
        for cell in &self.cells {
            let i = cell.facet;
            let n = self.normals[i];
            let mut actual = 0.;
            let ranges = [0, 1, 2].map(|axis| {
                cell.points
                    .iter()
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                        (lo.min(p[axis]), hi.max(p[axis]))
                    })
            });
            for &(t, m, box_t) in &output {
                budget = budget
                    .checked_sub(1)
                    .context("Surface verification budget exceeded")?;
                if (0..3).any(|k| ranges[k].0 > box_t[k].1 + EPS || ranges[k].1 < box_t[k].0 - EPS)
                    || norm(cross(n, m)) > 1e-8
                    || t.iter()
                        .any(|&p| dot(n, sub(p, self.source[i][0])).abs() > EPS)
                {
                    continue;
                }
                budget = budget
                    .checked_sub(cell.points.len())
                    .context("Cell verification budget exceeded")?;
                if dot(n, m) < 0. {
                    // Reverse the clip polygon's normal for the signed area test.
                    let rev = [t[0], t[2], t[1]];
                    ensure!(
                        close(overlap(&cell.points, rev, n), 0.),
                        "Output reverses a source cell"
                    );
                } else {
                    actual += overlap(&cell.points, t, m);
                }
            }
            let expected = if cell.retained { cell.area } else { 0. };
            ensure!(
                close(actual, expected),
                "Output coverage mismatch on facet {}",
                i + 1
            );
        }
        Ok(())
    }

    pub(super) fn finish(self, mesh: &Mesh) -> Result<Value> {
        for (i, &tri) in self.source.iter().enumerate() {
            ensure!(
                close(self.covered[i], norm(normal(tri)) * 0.5),
                "Split failed to cover source facet {}",
                i + 1
            );
        }
        self.check_surface(mesh)?;
        let mut caps = Vec::new();
        for (&id, p) in &self.patches {
            ensure!(
                !close(p.retained, 0.),
                "Loop {id} is fully buried inside overlapping material"
            );
            caps.push(json!({
                "loop_id":id,"area_mm2":p.total,
                "retained_area_mm2":p.retained,"buried_area_mm2":p.buried,
                "shared_area_mm2":p.shared,"exclusive_area_mm2":p.retained-p.shared
            }));
        }
        let retained = self.cells.iter().filter(|c| c.retained).count();
        let euler =
            mesh.cage.v.len() as i64 - mesh.cage.topology().len() as i64 + mesh.cage.f.len() as i64;
        Ok(
            json!({"caps":caps,"max_winding":self.highest,"retained_cells":retained,
            "buried_cells":self.cells.len()-retained,"euler_characteristic":euler,
            "exterior_area_mm2":self.exterior_area,"exterior_volume_mm3":self.volume}),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plane(height: f64) -> Facet {
        [[0., 0., height], [6., 0., height], [0., 6., height]]
    }

    #[test]
    fn probes_do_not_jump_over_a_thin_parallel_layer() -> Result<()> {
        let a = plane(0.);
        let p = [1., 1., 0.];
        for gap in [4. * EPS, EPS / 1000.] {
            let layers = [a, plane(gap)];
            let r = Review::new(&layers, &[0, 1])?;
            assert!(r.clearance(0, p, &mut (16. * EPS)).is_err());
        }
        let layers = [a, plane(12. * EPS)];
        let r = Review::new(&layers, &[0, 1])?;
        let mut step = 16. * EPS;
        assert_eq!(r.clearance(0, p, &mut step)?, 1);
        assert!((step - 4. * EPS).abs() < 1e-18);
        Ok(())
    }

    #[test]
    fn overlapping_cells_account_for_oriented_sheet_count() -> Result<()> {
        let a = plane(0.);
        let b = [[0., 0., 0.], [8., 0., 0.], [0., 8., 0.]];
        let layers = [a, b];
        let r = Review::new(&layers, &[1, 0])?;
        let p = [1., 1., 0.];
        assert_eq!(r.clearance(0, p, &mut (16. * EPS))?, 2);
        let reverse = [a, [b[0], b[2], b[1]]];
        assert!(
            Review::new(&reverse, &[1, 0])?
                .clearance(0, p, &mut (16. * EPS))
                .is_err()
        );
        Ok(())
    }

    #[test]
    fn shallow_intersection_does_not_count_as_a_common_plane() {
        let a = [[0., 0., 0.], [200000., 0., 0.], [0., 200000., 0.]];
        let b = [[0., 0., 1e-6], [200000., 0., -1e-5], [0., 200000., -1e-5]];
        let (n, m) = (unit(normal(a)), unit(normal(b)));
        assert!(norm(cross(n, m)) < 1e-10);
        assert!(!same_plane(a, n, b, m));
        assert!(!same_plane(b, m, a, n));
        assert!(same_plane(b, m, b, m));
    }

    #[test]
    fn equal_global_area_and_volume_cannot_hide_moved_facets() -> Result<()> {
        let c = Seed::Box { size_mm: [6.; 3] }.generate()?;
        let source = exchange::triangles(&c);
        let ids = vec![0; source.len()];
        let mut r = Review::new(&source, &ids)?;
        for (i, f) in source.iter().enumerate() {
            r.record(i, f, 0, 1)?;
        }
        let mut shifted = c.clone();
        for v in &mut shifted.v {
            v[0] += 0.2;
        }
        let moved = exchange::shape(shifted).build()?;
        assert!(close(moved.area, r.exterior_area) && close(moved.volume, r.volume));
        assert!(r.check_surface(&moved).is_err());
        r.check_surface(&exchange::shape(c).build()?)
    }
}
