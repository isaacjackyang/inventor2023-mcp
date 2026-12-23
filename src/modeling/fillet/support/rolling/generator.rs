//! Rolling along a straight generator. Retain the original axial extent.
//! A clipped end may still be blendable by Inventor's corner solver.
use super::*;
mod peers;
mod section;
mod trim;
use self::section::{Contact, Section};
use self::trim::Bound;
const TOL: f64 = 1e-6;
#[derive(Clone, Copy)]
struct Chart {
    frame: Frame,
    n: P3,
    radial: P3,
    wall: P3,
    section: Section,
    sign: f64,
}
impl Chart {
    fn world(&self, x: f64, y: f64, i: usize) -> P3 {
        if i == 0 {
            return self.frame.world([x, y]);
        }
        let r = self.section.radius.abs();
        let (s, c) = (y / r).sin_cos();
        add(
            self.frame.world([x, 0.]),
            add(mul(self.radial, r * (c - 1.)), mul(self.wall, r * s)),
        )
    }
    fn depths(&self, r: f64) -> Option<P2> {
        let q = self.section.solve(self.sign * r)?;
        Some([norm(q.plane), q.arc])
    }
    fn limit(&self, width: P2) -> Option<f64> {
        if width.into_iter().any(|v| v <= EPS) {
            return Some(0.);
        }
        let ok = |r| {
            self.depths(r)
                .is_some_and(|[a, b]| a < width[0] && b < width[1])
        };
        let (mut lo, mut hi) = (0f64, self.section.radius.abs());
        while ok(hi) {
            if hi > 1e10 {
                return None;
            }
            hi *= 2.;
        }
        for _ in 0..64 {
            let m = lo.midpoint(hi);
            if ok(m) { lo = m } else { hi = m }
        }
        Some(hi)
    }
}
struct Probe<'a> {
    geo: &'a Obj,
    faces: [&'a Obj; 2],
    deadline: Instant,
}
impl Probe<'_> {
    fn test(&self, p: P3, q: &Contact) -> Result<char> {
        ensure!(Instant::now() < self.deadline, "Support scan time limit");
        let valid = |i: usize, d: P3| -> Result<bool> {
            let pt = add(p, d);
            let arg = self
                .geo
                .make("CreatePoint", pt.map(|v| (v / 10.).into()).to_vec())?;
            let nearest = self.faces[i].make("GetClosestPointTo", vec![arg.as_arg()])?;
            Ok(distance(xyz(&nearest)?, pt) < TOL)
        };
        Ok(match (valid(0, q.plane)?, valid(1, q.wall)?) {
            (true, true) => '+',
            (true, false) => 'C',
            (false, true) => 'P',
            _ => 'X',
        })
    }
    fn case(&self, c: Chart, r: f64, width: P2) -> Result<Value> {
        let Some(q) = c.section.solve(c.sign * r) else {
            return Ok(
                json!({"radius_mm":r,"status":"outside_rolling_branch","supported_fraction":0.,"supported_length_mm":0.,"spans":[]}),
            );
        };
        let len = c.frame.len;
        let at = |t: f64| c.frame.world([len * t, 0.]);
        let mut stations = String::new();
        for j in 0..=32 {
            stations.push(self.test(at(j as f64 / 32.), &q)?)
        }
        let mask = stations.bytes().map(|v| v == b'+').collect::<Vec<_>>();
        let ranges = section::spans(&mask, len, |t| self.test(at(t), &q).map(|v| v == '+'))?;
        let fraction = ranges.iter().map(|[a, b]| b - a).sum::<f64>().clamp(0., 1.);
        let spans=ranges.iter().map(|range|{
            let ends=|v|range.map(|t|add(at(t),v));
            json!({"fractions":range,"plane_ends_mm":ends(q.plane),"wall_ends_mm":ends(q.wall),"center_ends_mm":ends(q.center)})
        }).collect::<Vec<_>>();
        let setbacks = [norm(q.plane), q.arc];
        let left = [0, 1].map(|i| width[i] - setbacks[i]);
        let status = if spans.is_empty() {
            "outside_trims"
        } else if mask.iter().all(|b| *b) {
            "inside_trims"
        } else {
            "partial"
        };
        Ok(
            json!({"radius_mm":r,"status":status,"stations":stations,"supported_fraction":fraction,
            "supported_length_mm":fraction*len,"spans":spans,"setbacks_mm":setbacks,"remaining_mm":left}),
        )
    }
}
pub(super) struct Generator {
    index: i32,
    faces: [i32; 2],
    indices: [Option<i32>; 2],
    chart: Chart,
    radii: P2,
    limit: Option<f64>,
    row: Value,
}
impl Group {
    pub(in crate::modeling::fillet) fn generator(
        &mut self,
        p: &mut Profiles,
        mut faces: [&Obj; 2],
        index: i32,
        [a, b]: [P3; 2],
        radii: P2,
        key: i32,
    ) -> Result<()> {
        if faces[0].int("SurfaceType")? != 5890 {
            faces.swap(0, 1)
        }
        let [plane, wall] = faces;
        let axis = unit(sub(b, a))?;
        let mid = add(a, mul(sub(b, a), 0.5));
        let (n, u) = (
            middle::face_normal(plane, mid)?,
            middle::face_normal(wall, mid)?,
        );
        let g = wall.obj("Geometry")?;
        let z = unit(inspect::vector(&g.obj("AxisVector")?)?)?;
        let r = dot(sub(mid, xyz(&g.obj("BasePoint")?)?), u);
        ensure!(
            (r.abs() - g.number("Radius")? * 10.).abs() < TOL
                && dot(n, axis).abs() < EPS
                && dot(u, axis).abs() < EPS
                && norm(cross(axis, z)) < EPS,
            "Edge does not follow cylinder axis"
        );
        let section = Section::new(n, u, r).context("No distinct cylinder corner")?;
        let trial = (1e-4 / section.factor()).min(0.01 * r.abs());
        let probe = Probe {
            geo: &p.geo,
            faces,
            deadline: p.deadline,
        };
        let mut branches = vec![];
        for sign in [-1., 1.] {
            if let Some(q) = section.solve(sign * trial)
                && probe.test(mid, &q)? == '+'
            {
                branches.push(sign)
            }
        }
        ensure!(branches.len() == 1, "Ambiguous material side");
        let sign = branches[0];
        let frame = Frame {
            a,
            u: axis,
            v: mul(unit(sub(u, mul(n, dot(u, n))))?, sign),
            len: distance(a, b),
        };
        let chart = Chart {
            frame,
            n,
            radial: mul(u, r.signum()),
            wall: mul(unit(sub(n, mul(u, dot(n, u))))?, sign),
            section,
            sign,
        };
        let boundaries = [
            Bound::read(p, plane, key, chart, 0)?,
            Bound::read(p, wall, key, chart, 1)?,
        ];
        let width = boundaries.each_ref().map(|b| b.width);
        let limit = chart.limit(width);
        let probe = Probe {
            geo: &p.geo,
            faces,
            deadline: p.deadline,
        };
        let mut cases = vec![probe.case(chart, radii[0], width)?];
        if radii[1] != radii[0] {
            cases.push(probe.case(chart, radii[1], width)?)
        }
        let ids = [plane.int("TransientKey")?, wall.int("TransientKey")?];
        let indices = ids.map(|k| p.face_map.get(&k).copied());
        let supports=[0,1].map(|i|{
            let b=&boundaries[i];
            json!({"face":indices[i],"face_key":ids[i],"support_kind":inspect::surface(5890+i as i32),
            "width_mm":b.width,"boundary_kind":b.kind,"boundary_edge":b.edge,"boundary_point_mm":b.point})
        });
        let row = json!({"edge":index,"normal_angle_deg":factor(n,u)?.0,"supports":supports,
            "generator_support":{"length_mm":frame.len,"start_mm":a,"axis":axis,"signed_radius_mm":r,"convex":sign<0.,
            "cases":cases,"trim_limit_mm":limit,"trim_tolerance_mm":SAG,"point_tolerance_mm":TOL,
            "scope":"Original axial span. Projected trim widths and 33 contact samples per control extremum. Small intervening gaps may escape sampling. Probe corner relief and propagation in Inventor."}});
        self.generators.push(Generator {
            index,
            faces: ids,
            indices,
            chart,
            radii,
            limit,
            row,
        });
        Ok(())
    }
}
