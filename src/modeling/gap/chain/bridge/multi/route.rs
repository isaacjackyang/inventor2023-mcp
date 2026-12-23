//! Optional point-in-plane routing. Inspect every cycle surviving the plane
//! cut, including shared-edge alternatives. Never break ties using edge IDs.
use super::*;
use crate::modeling::{cage::cross, select::unit};

request!(PatchRoute {
    /// Interior probe in model coordinates. Also defines the plane origin.
    point_mm:P3,
    /// Plane normal, either sign. Need not be normalized.
    normal:P3,
    /// Maximum distance from the plane, including stroke error. Default 0.05 mm.
    plane_tolerance_mm:Option<f64>,
    /// Minimum distance from the probe to the projected boundary. Default 0.
    min_clearance_mm:Option<f64>,
    /// Chord approximation target per edge, default 0.01 mm.
    chord_error_mm:Option<f64>,
    /// Reject a non-unique shortest perimeter within this margin. Default 0.00001 mm.
    tie_mm:Option<f64>
});
pub(super) struct Plane {
    origin: P3,
    n: P3,
    u: P3,
    v: P3,
    tol: f64,
    margin: f64,
    error: f64,
    tie: f64,
}
impl PatchRoute {
    pub(super) fn plane(&self) -> Result<Plane> {
        check::coord(self.point_mm)?;
        check::vector(self.normal)?;
        let n = unit(self.normal)?;
        let basis = if n[0].abs() < 0.8 {
            [1., 0., 0.]
        } else {
            [0., 1., 0.]
        };
        let u = unit(cross(n, basis))?;
        let tol = self.plane_tolerance_mm.unwrap_or(0.05);
        let error = self.chord_error_mm.unwrap_or(0.01);
        let margin = self.min_clearance_mm.unwrap_or(0.);
        let tie = self.tie_mm.unwrap_or(JOIN);
        ensure!((1e-5..=1e5).contains(&tol), "Invalid plane_tolerance_mm");
        ensure!((0.0..=1e6).contains(&margin), "Invalid min_clearance_mm");
        ensure!((1e-5..=10.).contains(&error), "Invalid chord_error_mm");
        ensure!((1e-7..=1e6).contains(&tie), "Invalid tie_mm");
        Ok(Plane {
            origin: self.point_mm,
            n,
            u,
            v: cross(n, u),
            tol,
            margin,
            error,
            tie,
        })
    }
}
struct Score {
    status: &'static str,
    length: f64,
    clearance: Option<f64>,
    depth: f64,
    area: Option<f64>,
}
impl Plane {
    fn depth(&self, p: P3) -> f64 {
        dot(sub(p, self.origin), self.n).abs()
    }
    pub(super) fn accepts(&self, ends: &[P3; 2]) -> bool {
        ends.iter().all(|p| self.depth(*p) <= self.tol + JOIN)
    }
    fn classify(&self, points: &[P3], error: f64, length: f64) -> Score {
        let depth = points.iter().map(|&p| self.depth(p)).fold(0., f64::max);
        let mut s = Score {
            status: "off_plane",
            length,
            clearance: None,
            depth: depth + error,
            area: None,
        };
        if depth > self.tol {
            return s;
        }
        let polygon = points
            .iter()
            .map(|&p| {
                let d = sub(p, self.origin);
                [dot(d, self.u), dot(d, self.v), 0.]
            })
            .collect::<Vec<_>>();
        let Ok((_, area, _)) = geometry::boundary(&polygon) else {
            s.status = "invalid_projection";
            return s;
        };
        let d = polygon
            .iter()
            .zip(polygon.iter().cycle().skip(1))
            .map(|(&a, &b)| projection::segment(a, b, [0.; 3]))
            .fold(f64::INFINITY, f64::min);
        s.area = Some(area);
        s.clearance = Some((d - error).max(0.));
        s.status = if d <= error + 1e-7 {
            "on_boundary"
        } else if !projection::inside(&polygon, [0.; 3]) {
            "outside"
        } else if d + error <= self.margin {
            "insufficient_clearance"
        } else if d - error <= self.margin || s.depth > self.tol {
            "refine"
        } else {
            "eligible"
        };
        s
    }
    fn evaluate(&self, app: &Obj, net: &Network, path: &[i32], deadline: Instant) -> Result<Score> {
        let chain = Chain::build(
            path.iter()
                .map(|id| Native::new(app, net.objects[id].clone())),
        )?;
        ensure!(chain.closed, "Expected a closed boundary");
        let mut trace = Trace::sample(&chain, self.error, deadline)?;
        let end = trace.points.pop().context("Empty outline")?;
        let gaps = chain
            .links
            .iter()
            .zip(chain.links.iter().cycle().skip(1))
            .map(|(a, b)| distance(a.end(true), b.end(false)))
            .sum::<f64>();
        Ok(self.classify(
            &trace.points,
            trace.error + distance(end, trace.points[0]),
            chain.length + gaps,
        ))
    }
    pub(super) fn choose(
        &self,
        app: &Obj,
        net: &Network,
        paths: &[Vec<i32>],
        truncated: bool,
        deadline: Instant,
    ) -> Result<Value> {
        let mut candidates = vec![];
        let mut details = vec![];
        let mut uncertain = !net.curves.unresolved.is_empty();
        for (i, path) in paths.iter().enumerate() {
            ensure!(Instant::now() < deadline, "Route evaluation timed out");
            match self.evaluate(app, net, path, deadline) {
                Ok(s) => {
                    if s.status == "eligible" {
                        candidates.push((s.length, i + 1))
                    }
                    uncertain |= matches!(s.status, "on_boundary" | "refine");
                    details.push(json!({"index":i+1,"status":s.status,"perimeter_mm":s.length,"projected_area_mm2":s.area,
                        "clearance_lower_mm":s.clearance,"plane_distance_upper_mm":s.depth}));
                }
                Err(err) => {
                    uncertain = true;
                    details.push(
                        json!({"index":i+1,"status":"unresolved","reason":format!("{err:#}")}),
                    );
                }
            }
        }
        ensure!(Instant::now() < deadline, "Route evaluation timed out");
        let (status, index) = decide(&mut candidates, truncated, uncertain, self.tie);
        Ok(
            json!({"status":status,"selected_index":index,"candidates":details,"eligible_count":candidates.len(),
            "point_mm":self.origin,"normal":self.n,"plane_tolerance_mm":self.tol,"chord_error_mm":self.error,"tie_mm":self.tie,"min_clearance_mm":self.margin}),
        )
    }
}
fn decide(
    candidates: &mut [(f64, usize)],
    truncated: bool,
    uncertain: bool,
    tie: f64,
) -> (&'static str, Option<usize>) {
    candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
    if truncated {
        ("incomplete_search", None)
    } else if uncertain {
        ("needs_review", None)
    } else if candidates.is_empty() {
        ("no_match", None)
    } else if candidates.len() > 1 && candidates[1].0 - candidates[0].0 <= tie {
        ("ambiguous", None)
    } else {
        ("selected", Some(candidates[0].1))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn route_policy() {
        let mut a = [(12., 1), (10., 2), (11., 3)];
        assert_eq!(decide(&mut a, false, false, 0.1), ("selected", Some(2)));
        assert_eq!(decide(&mut a, false, false, 1.), ("ambiguous", None));
        assert_eq!(
            decide(&mut a, true, false, 0.1),
            ("incomplete_search", None)
        );
        assert_eq!(decide(&mut a, false, true, 0.1), ("needs_review", None));
        assert_eq!(decide(&mut [], false, false, 0.1), ("no_match", None));
    }
    #[test]
    fn concavity_and_clearance() {
        for k in 0..72 {
            let (s, c) = (k as f64 * 0.13).sin_cos();
            let at = |x: f64, y: f64, z: f64| [10. + c * x - s * z, 4. + y, -3. + s * x + c * z];
            let t = vec![
                at(0., 0., 0.),
                at(6., 0., 0.),
                at(6., 2., 0.),
                at(2., 2., 0.),
                at(2., 6., 0.),
                at(0., 6., 0.),
            ];
            for (x, y, z, g, status) in [
                (1., 1., 0., 0.98, "eligible"),
                (4., 4., 0., 0., "outside"),
                (2., 3., 0., 0., "on_boundary"),
                (1., 4., 0., 1.02, "insufficient_clearance"),
                (1., 4., 0., 1., "refine"),
                (1., 4., 0.045, 0., "refine"),
                (1., 4., 0.06, 0., "off_plane"),
            ] {
                let plane = PatchRoute {
                    normal: [s * 3., 0., -c * 3.],
                    point_mm: at(x, y, z),
                    min_clearance_mm: Some(g),
                    chord_error_mm: None,
                    tie_mm: None,
                    plane_tolerance_mm: None,
                }
                .plane()
                .unwrap();
                let row = plane.classify(&t, 0.01, 24.);
                assert_eq!(row.status, status);
                if let Some(a) = row.area {
                    assert!((a - 20.).abs() < 1e-9)
                }
            }
        }
    }
}
