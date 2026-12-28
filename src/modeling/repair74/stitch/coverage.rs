//! Check the material on each support plane when Inventor removes redundant
//! coplanar boundaries. Keep multiplicity and direction, not just total area.
//! Sum directed endpoint events on each line: a split adds opposite events
//! at one point, as does the shared edge of two adjacent coplanar polygons.
//! The remaining events describe the full oriented boundary (hence winding
//! number at every interior point). No polygon ID or loop origin is needed.
use super::*;
use cage::cross;
use select::{distance, dot, norm, sub, unit};

type Q = [i64; 3];
type Plane = (Q, i64);
type Event = (Plane, Q, Q, Q);
#[derive(Default)]
pub(super) struct Coverage(BTreeMap<Event, i32>);

fn point(p: P3) -> Q {
    p.map(|x| (x * 1e6).round() as i64)
}
fn axis(v: P3) -> Q {
    // Coordinates are bounded by +/-1e6 mm. Rounding an axis at 1e-9
    // would make a 20 nm jog invisible on a long panel. With a 1e-13
    // grid even the full workspace diagonal incurs <1e-6 mm of drift.
    let a = v.map(|x| (x * 1e13).round() as i64);
    a.min(a.map(|x| -x))
}

// A native face can enumerate edges in either direction and in arbitrary
// order. The simple-loop proof must consume every one of them exactly once.
fn cycle(segments: &[[P3; 2]]) -> Result<Vec<P3>> {
    ensure!(
        (3..=512).contains(&segments.len()),
        "Invalid planar edge count"
    );
    let mut adjacency = BTreeMap::<Q, (P3, Vec<Q>)>::new();
    for &[a, b] in segments {
        check::coord(a)?;
        check::coord(b)?;
        ensure!(distance(a, b) > gap::chain::JOIN, "Degenerate planar trim");
        for (x, y) in [(a, b), (b, a)] {
            let entry = adjacency.entry(point(x)).or_insert_with(|| (x, Vec::new()));
            entry.1.push(point(y));
        }
    }
    ensure!(
        adjacency
            .values()
            .all(|(_, ends)| ends.len() == 2 && ends[0] != ends[1]),
        "Open or branching planar trim"
    );
    let first = point(segments[0][0]);
    let mut current = first;
    let mut previous = point(segments[0][1]);
    let mut points = Vec::with_capacity(segments.len());
    while let Some((p, ends)) = adjacency.remove(&current) {
        points.push(p);
        let next = if ends[0] == previous {
            ends[1]
        } else {
            ends[0]
        };
        previous = current;
        current = next;
    }
    ensure!(
        current == first && points.len() == segments.len(),
        "Disconnected planar trim"
    );
    Ok(points)
}

fn pairs(points: &[P3]) -> impl Iterator<Item = (P3, P3)> + '_ {
    points
        .iter()
        .copied()
        .zip(points.iter().copied().cycle().skip(1))
}

impl Coverage {
    fn polygon(&mut self, points: &[P3], area: f64) -> Result<()> {
        ensure!((3..=512).contains(&points.len()), "Missing planar contour");
        let origin = points[0];
        let mut vector = [0.; 3];
        for (a, b) in pairs(points) {
            check::coord(a)?;
            ensure!(distance(a, b) > gap::chain::JOIN, "Collapsed planar edge");
            let term = cross(sub(a, origin), sub(b, origin));
            for i in 0..3 {
                vector[i] += term[i];
            }
        }
        ensure!(
            area.is_finite() && area > 0. && close(norm(vector) * 0.5, area),
            "Planar area mismatch"
        );
        let normal = unit(vector)?;
        ensure!(
            points
                .iter()
                .all(|&p| dot(normal, sub(p, origin)).abs() <= gap::chain::JOIN),
            "Non-planar trim"
        );
        let key = axis(normal);
        let sign = if dot(normal, key.map(|v| v as f64)) > 0. {
            1
        } else {
            -1
        };
        let h = (sign as f64 * dot(normal, origin) * 1e6).round() as i64;
        for (a, b) in pairs(points) {
            let line = axis(unit(sub(b, a))?);
            // A sequence of tiny offsets can drift across many panels.
            // Match the Plücker moment as well as direction at each event.
            let moment = point(cross(a, line.map(|v| v as f64 * 1e-13)));
            *self
                .0
                .entry(((key, h), line, moment, point(a)))
                .or_default() += sign;
            *self
                .0
                .entry(((key, h), line, moment, point(b)))
                .or_default() -= sign;
        }
        Ok(())
    }

    pub(super) fn read(bodies: &[Obj]) -> Result<Option<Self>> {
        let mut proof = Self::default();
        let mut budget = 4096;
        for body in bodies {
            let faces = body.obj("Faces")?;
            for i in 1..=faces.int("Count")? {
                let f = faces.item(i)?;
                if f.int("SurfaceType")? != 5890 || f.obj("EdgeLoops")?.int("Count")? != 1 {
                    return Ok(None);
                }
                let edges = f.obj("Edges")?;
                let n = edges.int("Count")?;
                if n > 512 || n > budget {
                    return Ok(None);
                }
                budget -= n;
                let mut segments = Vec::new();
                for j in 1..=n {
                    let e = edges.item(j)?;
                    if !matches!(e.int("GeometryType")?, 5122 | 5123) {
                        return Ok(None);
                    }
                    // Read the shared native vertex, not two independent
                    // parameter evaluations straddling a rounding boundary.
                    let vertex = |key| xyz(&e.obj(key)?.obj("Point")?);
                    segments.push([vertex("StartVertex")?, vertex("StopVertex")?]);
                }
                let points = cycle(&segments)?;
                proof.polygon(&points, f.obj("Evaluator")?.number("Area")? * 100.)?;
            }
        }
        Ok(Some(proof))
    }
    pub(super) fn complete(
        mut self,
        openings: &[rim::Opening],
        groups: &[Vec<usize>],
    ) -> Result<Option<String>> {
        if groups.is_empty() || groups.iter().any(|g| g.len() != 1) {
            return Ok(None);
        }
        for group in groups {
            let row = &openings[group[0]].report;
            if row["kind"] != "polygon" {
                return Ok(None);
            }
            let points: Vec<P3> = serde_json::from_value(row["points_mm"].clone())?;
            self.polygon(
                &points,
                row["area_mm2"]
                    .as_f64()
                    .context("Missing planar cap area")?,
            )?;
        }
        Ok(Some(self.digest()?))
    }
    pub(super) fn digest(&self) -> Result<String> {
        let events = self.0.iter().filter(|(_, n)| **n != 0).collect::<Vec<_>>();
        ensure!(!events.is_empty(), "Empty planar coverage");
        Ok(references::hash(&serde_json::to_vec(&events)?))
    }
    pub(super) fn body_digest(body: &Obj) -> Result<String> {
        Self::read(std::slice::from_ref(body))?
            .context("Expected single-loop planar faces after merging")?
            .digest()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn panel(a: f64, b: f64, z: f64) -> Vec<P3> {
        vec![[a, 0., z], [b, 0., z], [b, 3., z], [a, 3., z]]
    }
    #[test]
    fn coplanar_boundary_ignores_subdivision_and_winding() -> Result<()> {
        let mut single = Coverage::default();
        let mut split = Coverage::default();
        single.polygon(&panel(0., 5., 0.), 15.)?;
        let mut right = panel(2., 5., 0.);
        right.insert(4, [2., 1.5, 0.]);
        right.reverse();
        split.polygon(&right, 9.)?;
        split.polygon(&panel(0., 2., 0.), 6.)?;
        assert_eq!(single.digest()?, split.digest()?);
        Ok(())
    }
    #[test]
    fn long_edges_do_not_cancel_opposite_bends_above_join_tolerance() -> Result<()> {
        let mut flat = Coverage::default();
        let mut notched = Coverage::default();
        let mut edge = panel(0., 400_000., 0.);
        flat.polygon(&edge, 1_200_000.)?;
        edge.splice(1..1, [[100_000., 0.000_02, 0.], [300_000., -0.000_02, 0.]]);
        notched.polygon(&edge, 1_200_000.)?;
        assert_ne!(flat.digest()?, notched.digest()?);
        Ok(())
    }

    #[test]
    fn parallel_tracks_cannot_accumulate_small_station_offsets() -> Result<()> {
        use super::super::analytic::Proof;
        let mut expected = Coverage::default();
        let mut drift = Coverage::default();
        let (mut free, mut actual) = (Proof::default(), Proof::default());
        expected.polygon(
            &[
                [0., 0., 0.],
                [400., 400., 0.],
                [400., 410., 0.],
                [0., 10., 0.],
            ],
            4000.,
        )?;
        free.line([[0.; 3], [400., 400., 0.]])?;
        let u = 4290. / 4294967296.;
        for i in 0..40 {
            let s = if i < 20 { 1. } else { -1. };
            let j = i.min(40 - i) as f64;
            let t = 10. * i as f64;
            let a = [t - 0.25 * s * u, t + (j + 0.25 * s) * u, 0.];
            let b = [t + 10. + 0.25 * s * u, t + 10. + (j + 0.75 * s) * u, 0.];
            let up = |[x, y, z]: P3| [x, y + 10., z];
            drift.polygon(&[a, b, up(b), up(a)], 10. * (b[0] - a[0]))?;
            actual.line([a, b])?;
        }
        assert_ne!(expected.digest()?, drift.digest()?);
        assert_ne!(free.digest()?, actual.digest()?);
        Ok(())
    }
    #[test]
    fn shifted_openings_on_the_same_plane_stay_distinct() -> Result<()> {
        let frame = |x| -> Result<String> {
            let mut cover = Coverage::default();
            cover.polygon(&panel(0., x, 0.), 3. * x)?;
            cover.polygon(&panel(x + 1., 10., 0.), 3. * (9. - x))?;
            cover.digest()
        };
        assert_ne!(frame(4.)?, frame(4.000_02)?);
        Ok(())
    }

    #[test]
    fn equal_area_and_bounds_cannot_hide_double_coverage_and_a_gap() -> Result<()> {
        let mut expected = Coverage::default();
        expected.polygon(&panel(0., 5., 0.), 15.)?;
        let mut duplicate = Coverage::default();
        duplicate.polygon(&panel(0., 1., 0.), 3.)?;
        duplicate.polygon(&panel(0., 1., 0.), 3.)?;
        duplicate.polygon(&panel(2., 5., 0.), 9.)?;
        assert_ne!(duplicate.digest()?, expected.digest()?);
        let mut displaced = Coverage::default();
        displaced.polygon(&panel(0., 2., 0.), 6.)?;
        displaced.polygon(&panel(2., 5., 0.0001), 9.)?;
        assert_ne!(displaced.digest()?, expected.digest()?);
        Ok(())
    }
    #[test]
    fn tilted_polygons_reverse_and_distinguish_a_bent_panel() -> Result<()> {
        let tile = |a, b| {
            panel(a, b, 0.)
                .into_iter()
                .map(|[x, y, _]| [x, y, x + y])
                .collect::<Vec<_>>()
        };
        let mut full = Coverage::default();
        let mut split = Coverage::default();
        let scale = 3_f64.sqrt();
        full.polygon(&tile(0., 4.), 12. * scale)?;
        split.polygon(&tile(0., 1.), 3. * scale)?;
        split.polygon(&tile(1., 4.), 9. * scale)?;
        assert_eq!(full.digest()?, split.digest()?);
        let mut bent = tile(0., 4.);
        bent[0][2] += 0.1;
        assert!(split.polygon(&bent, 12. * scale).is_err());
        Ok(())
    }
    #[test]
    fn native_edge_order_is_not_the_boundary_walk() -> Result<()> {
        let [a, b, c, d] = <[P3; 4]>::try_from(panel(0., 2., 1.)).unwrap();
        assert_eq!(cycle(&[[a, b], [d, c], [a, d], [c, b]])?, [a, d, c, b]);
        assert!(cycle(&[[a, b], [d, c], [a, d], [c, a]]).is_err());
        let [p, q, r, _] = <[P3; 4]>::try_from(panel(3., 5., 1.)).unwrap();
        assert!(cycle(&[[a, b], [b, c], [c, a], [p, q], [q, r], [r, p]]).is_err());
        Ok(())
    }
}
