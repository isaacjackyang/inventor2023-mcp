//! Simple closed contours shared by part profiles and assembly machining.
//! Orientations are normalized only after checking every edge and containment.
use super::*;
type Point = [f64; 2];

request!(RegionPlan {
    /// Polygon loops, without repeated closing vertices. Order and winding are immaterial.
    loops_mm: Vec<Vec<Point>>,
    /// Optional signed extrusion on XY. Mutually exclusive with angle_deg.
    depth_mm: Option<f64>,
    /// Optional rotation about X. Requires every vertex to have nonnegative Y.
    angle_deg: Option<f64>
});

pub(crate) struct Ring {
    pub points: Vec<Point>,
    pub parent: Option<usize>,
    pub depth: usize,
    pub area: f64,
    pub(crate) center: Point,
    length: f64,
}
pub(crate) struct Plan {
    pub rings: Vec<Ring>,
    pub outer: Vec<usize>,
    area: f64,
    center: Point,
    length: f64,
}
fn cross(a: Point, b: Point, c: Point) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}
fn edges(v: &[Point]) -> impl Iterator<Item = (Point, Point)> + '_ {
    v.iter().copied().zip(v.iter().copied().cycle().skip(1))
}
fn near(a: Point, b: Point, q: Point) -> bool {
    let [x, y] = [b[0] - a[0], b[1] - a[1]];
    let t = (((q[0] - a[0]) * x + (q[1] - a[1]) * y) / (x * x + y * y)).clamp(0., 1.);
    (a[0] + x * t - q[0]).hypot(a[1] + y * t - q[1]) <= 1e-7
}
fn contact(a: Point, b: Point, c: Point, d: Point) -> bool {
    intersects(a, b, c, d) || near(a, b, c) || near(a, b, d) || near(c, d, a) || near(c, d, b)
}
impl Ring {
    fn new(v: &[Point]) -> Result<Self> {
        ensure!(
            (3..=256).contains(&v.len()) && v.iter().flatten().all(|a| a.abs() <= 1e6),
            "Use 3-256 finite vertices per loop within +/-1000000 mm"
        );
        let mut length = 0.;
        for (a, b) in edges(v) {
            let d = (a[0] - b[0]).hypot(a[1] - b[1]);
            ensure!(
                d > 1e-7,
                "Repeated or indistinguishable adjacent vertices. Omit the closing point"
            );
            length += d;
        }
        let mut area2 = 0.;
        let mut moment = [0., 0.];
        let o = v[0];
        for (i, (a, b)) in edges(v).enumerate() {
            let c = v[(i + 2) % v.len()];
            ensure!(
                !near(a, b, c) && !near(b, c, a),
                "Backtracking polygon edge"
            );
            for (j, (c, d)) in edges(v).enumerate().skip(i + 2) {
                if i == 0 && j == v.len() - 1 {
                    continue;
                }
                ensure!(
                    !contact(a, b, c, d),
                    "Self-intersecting or touching polygon edges {} and {}",
                    i + 1,
                    j + 1
                );
            }
            let det = cross(o, a, b);
            area2 += det;
            for k in 0..2 {
                moment[k] += det * ((a[k] - o[k]) + (b[k] - o[k]));
            }
        }
        ensure!(area2.abs() > 1e-10, "Degenerate outline");
        let center = std::array::from_fn(|k| o[k] + moment[k] / (3. * area2));
        let mut points = v.to_vec();
        if area2 < 0. {
            points.reverse();
        }
        Ok(Self {
            points,
            parent: None,
            depth: 0,
            area: area2.abs() / 2.,
            center,
            length,
        })
    }
    fn contains(&self, p: Point) -> bool {
        // Intersections between rings are already excluded, so no boundary tie.
        edges(&self.points).fold(false, |inside, (a, b)| {
            let spans = (a[1] > p[1]) != (b[1] > p[1]);
            inside ^ (spans && (cross(a, b, p) > 0.) == (b[1] > a[1]))
        })
    }
}
impl Plan {
    pub fn new(loops: &[Vec<Point>]) -> Result<Self> {
        ensure!(
            (1..=64).contains(&loops.len()) && loops.iter().map(Vec::len).sum::<usize>() <= 1024,
            "Use 1-64 loops with up to 1024 vertices in total"
        );
        let mut rings = vec![];
        for (i, v) in loops.iter().enumerate() {
            let ring = Ring::new(v).with_context(|| format!("Loop {}", i + 1))?;
            for (j, other) in loops[..i].iter().enumerate() {
                for (a, b) in edges(v) {
                    ensure!(
                        !edges(other).any(|(c, d)| contact(a, b, c, d)),
                        "Loops {} and {} cross, touch or overlap",
                        j + 1,
                        i + 1
                    );
                }
            }
            rings.push(ring);
        }
        let mut outer = vec![];
        let mut length = 0.;
        let mut area = 0.;
        let mut moment = [0., 0.];
        let o = rings[0].points[0];
        for i in 0..rings.len() {
            let p = rings[i].points[0];
            let containers = rings
                .iter()
                .enumerate()
                .filter(|(j, r)| *j != i && r.contains(p))
                .collect::<Vec<_>>();
            let depth = containers.len();
            let parent = containers
                .into_iter()
                .min_by(|(_, a), (_, b)| a.area.total_cmp(&b.area))
                .map(|(j, _)| j);
            let r = &mut rings[i];
            r.parent = parent;
            r.depth = depth;
            let signed = if depth.is_multiple_of(2) {
                outer.push(i);
                r.area
            } else {
                -r.area
            };
            length += r.length;
            area += signed;
            for k in 0..2 {
                moment[k] += signed * (r.center[k] - o[k]);
            }
        }
        ensure!(area > 1e-10, "Empty net region");
        let center = std::array::from_fn(|k| o[k] + moment[k] / area);
        Ok(Self {
            rings,
            outer,
            area,
            center,
            length,
        })
    }
    // Replace chord integrals only after the analytic nesting agrees with the polygon plan.
    pub(crate) fn curve_metrics(&mut self, metrics: &[(f64, Point, f64)]) -> Result<()> {
        ensure!(self.rings.len() == metrics.len(), "Missing curve metrics");
        self.area = 0.;
        self.length = 0.;
        let o = self.rings[0].points[0];
        let mut moment = [0.; 2];
        for (ring, &(area, center, length)) in self.rings.iter_mut().zip(metrics) {
            (ring.area, ring.center, ring.length) = (area, center, length);
            let sign = if ring.depth.is_multiple_of(2) {
                1.
            } else {
                -1.
            };
            self.area += sign * area;
            self.length += length;
            for k in 0..2 {
                moment[k] += sign * area * (center[k] - o[k]);
            }
        }
        ensure!(self.area > 1e-10, "Empty curved region");
        self.center = std::array::from_fn(|k| o[k] + moment[k] / self.area);
        Ok(())
    }
    pub fn children(&self, i: usize) -> impl Iterator<Item = usize> + '_ {
        self.rings
            .iter()
            .enumerate()
            .filter_map(move |(j, r)| (r.parent == Some(i)).then_some(j))
    }
    pub fn report(&self) -> Value {
        let loops=self.rings.iter().enumerate().map(|(i,r)|json!({
            "loop":i+1,"depth":r.depth,"parent":r.parent.map(|p|p+1),"filled":r.depth.is_multiple_of(2),
            "area_mm2":r.area,"perimeter_mm":r.length,"centroid_mm":r.center
        })).collect::<Vec<_>>();
        let regions=self.outer.iter().enumerate().map(|(j,&i)|{
            let inner=self.children(i).collect::<Vec<_>>();
            let net=self.rings[i].area-inner.iter().map(|&k|self.rings[k].area).sum::<f64>();
            json!({"profile":j+1,"outer_loop":i+1,"inner_loops":inner.iter().map(|k|k+1).collect::<Vec<_>>(),"area_mm2":net})
        }).collect::<Vec<_>>();
        json!({"area_mm2":self.area,"perimeter_mm":self.length,"centroid_mm":self.center,
            "regions":regions,"loops":loops})
    }
    pub fn sweep(&self, depth: Option<f64>, angle: Option<f64>) -> Result<Option<f64>> {
        match (depth, angle) {
            (Some(h), None) => {
                positive(h.abs())?;
                Ok(Some(h.abs() * self.area))
            }
            (None, Some(deg)) => {
                ensure!(
                    deg > 0.
                        && deg <= 360.
                        && self
                            .rings
                            .iter()
                            .all(|r| r.points.iter().all(|p| p[1] >= 0.)),
                    "Use 0 < angle <= 360 and nonnegative Y"
                );
                Ok(Some(deg.to_radians() * self.center[1] * self.area))
            }
            (None, None) => Ok(None),
            _ => anyhow::bail!("Choose depth_mm or angle_deg, not both"),
        }
    }
    // Build shared vertices. Compare native path membership by sketch-line
    // identities, since Inventor can reorder loops and reverse their edges.
    pub fn sketch_profile(
        &self,
        sketch: &Obj,
        mut create: impl FnMut(Point) -> Result<Obj>,
    ) -> Result<Obj> {
        let lines = sketch.obj("SketchLines")?;
        let mut ids = vec![];
        for (i, ring) in self.rings.iter().enumerate() {
            let pts = ring
                .points
                .iter()
                .copied()
                .map(&mut create)
                .collect::<Result<Vec<_>>>()?;
            for j in 0..pts.len() {
                let line = lines.make(
                    "AddByTwoPoints",
                    vec![pts[j].as_arg(), pts[(j + 1) % pts.len()].as_arg()],
                )?;
                ids.push((line.identity()?, i));
            }
        }
        self.verify_profile(sketch, ids, |i| self.rings[i].points.len())
    }
    pub(crate) fn verify_profile(
        &self,
        sketch: &Obj,
        mut ids: Vec<(windows::core::IUnknown, usize)>,
        count_for: impl Fn(usize) -> usize,
    ) -> Result<Obj> {
        sketch.call("Solve", vec![])?;
        let profile = sketch
            .obj("Profiles")?
            .make("AddForSolid", vec![true.into()])?;
        ensure!(
            profile.int("Count")? as usize == self.rings.len(),
            "Native profile path count changed"
        );
        let mut seen = vec![false; self.rings.len()];
        for i in 1..=profile.int("Count")? {
            let path = profile.item(i)?;
            ensure!(path.flag("Closed")?, "Unexpected open profile");
            let count = path.int("Count")?;
            let mut owner = None;
            for j in 1..=count {
                let id = path.item(j)?.obj("SketchEntity")?.identity()?;
                let at = ids
                    .iter()
                    .position(|(k, _)| *k == id)
                    .context("Unexpected or repeated profile edge")?;
                let (_, loop_id) = ids.swap_remove(at);
                ensure!(
                    *owner.get_or_insert(loop_id) == loop_id,
                    "Inventor merged different loops"
                );
            }
            let k = owner.context("Empty profile path")?;
            let ring = &self.rings[k];
            ensure!(
                !seen[k]
                    && count as usize == count_for(k)
                    && path.flag("AddsMaterial")? == ring.depth.is_multiple_of(2),
                "Native profile changed material assignment of loop {}",
                k + 1
            );
            seen[k] = true;
        }
        let props = profile.obj("RegionProperties")?;
        let actual = 100. * props.number("Area")?;
        ensure!(
            ids.is_empty() && (actual - self.area).abs() <= 1e-6 + self.area * 1e-7,
            "Profile area mismatch, expected {} mm², got {actual} mm²",
            self.area
        );
        Ok(profile)
    }
}

pub fn region_plan(p: RegionPlan) -> Result<Value> {
    let plan = Plan::new(&p.loops_mm)?;
    let mut report = plan.report();
    report["swept_volume_mm3"] = json!(plan.sweep(p.depth_mm, p.angle_deg)?);
    report["scope"] = json!(
        "Even-odd fill. Swept volume before interaction with existing solids. Indices start at 1."
    );
    Ok(report)
}
