//! Circular edges bounded by two vertices. Angles increase in native
//! evaluator order. A material ray is usable up to the first trim that
//! crosses it, including holes and multiple disjoint boundary intervals.
use super::*;
use std::f64::consts::{PI, TAU};
mod scan;
use scan::Scan;
pub(in crate::modeling::fillet::support) mod contact;

use super::super::window::{ANG, Window, free};
pub(super) struct ArcData {
    window: Window,
    travel: P2,
    blocked: [Vec<P2>; 2],
}
impl Rim {
    pub(in crate::modeling::fillet::support) fn window(&self) -> Option<Window> {
        self.arc.as_ref().map(|a| a.window)
    }
    fn arc_section(&self, s: f64) -> (P3, f64) {
        let c = self.circle;
        if self.wall {
            c.section(s)
        } else {
            (c.center, c.radius + c.sign() * s)
        }
    }
    pub(in crate::modeling::fillet) fn arc_report(&self, other: &Self) -> Option<Value> {
        let a = self.arc.as_ref()?;
        let b = other.arc.as_ref()?;
        let w = a.window;
        let cases=(0..=usize::from(a.travel[0]!=a.travel[1])).map(|i|{
            let (o1,r1)=self.arc_section(a.travel[i]);
            let (o2,r2)=other.arc_section(b.travel[i]);
            let ranges=if r1.min(r2)<=EPS {vec![]}else{
                free(w.span,a.blocked[i].iter().chain(&b.blocked[i]).copied().collect())
            };
            let supported=ranges.iter().map(|r|r[1]-r[0]).sum::<f64>();
            let ends=|o:P3,r:f64,range:P2|range.map(|t|add(o,mul(w.ray(t),r)));
            let spans=ranges.iter().take(32).map(|&range|{
                json!({"angles_deg":range.map(f64::to_degrees),"first_ends_mm":ends(o1,r1,range),"second_ends_mm":ends(o2,r2,range)})
            }).collect::<Vec<_>>();
            json!({"setback_mm":a.travel[i],"supported_deg":supported.to_degrees(),
            "supported_fraction":(supported/w.span).clamp(0.,1.),"span_count":ranges.len(),"truncated":ranges.len()>32,
            "spans":spans,"tangent_radii_mm":[r1.max(0.),r2.max(0.)],"tangent_centers_mm":[o1,o2]})
        }).collect::<Vec<_>>();
        Some(
            json!({"center_mm":self.circle.center,"radius_mm":self.circle.radius,
            "start_radial":w.start,"sweep_normal":w.normal,"sweep_deg":w.span.to_degrees(),"cases":cases,
            "scope":"Untrimmed support sectors at constant control radii. Spans exclude boundary crossings, before competition with other selected edges. End blends and tangent propagation need a native trial."}),
        )
    }
}

impl Profile {
    fn arc_expands(&self, key: i32, w: Window, c: Circle) -> Result<bool> {
        ensure!(
            self.edges.iter().filter(|e| e.key == key).count() == 1,
            "Arc missing from plane"
        );
        ensure!(norm(cross(w.normal, self.normal)) < EPS, "Oblique plane");
        for f in [0.5, 0.237, 0.783] {
            let v = w.ray(f * w.span);
            let frame = Frame {
                a: c.point(v, 0.),
                u: cross(w.normal, v),
                v,
                len: 0.,
            };
            // On a major arc the source itself can cross the opposite ray.
            let back = usize::from(w.contains(mul(v, -1.)));
            if let Ok(s) = self.crossings(frame, key, 0., back) {
                return Ok(s > 0.);
            }
        }
        bail!("Cannot determine material side of arc")
    }
}

impl Profiles {
    pub(in crate::modeling::fillet) fn partial_rims(
        &mut self,
        e: &Obj,
        key: i32,
        faces: [&Obj; 2],
        index: i32,
        radii: P2,
    ) -> Result<Candidate> {
        let [a, b] = faces;
        let (a, b) = if b.int("SurfaceType")? == 5890 {
            (b, a)
        } else {
            (a, b)
        };
        let g = e.obj("Geometry")?;
        let center = xyz(&g.obj("Center")?)?;
        let radius = g.number("Radius")? * 10.;
        ensure!(radius.is_finite() && radius > EPS, "Invalid arc radius");
        let w = Window::read(e, center, radius)?;
        let mut c = Circle::wall_geometry(b, center, radius, w.normal)?;
        let u = w.ray(w.span / 2.);
        let plane = a.int("SurfaceType")? == 5890;
        let (left, tangent, normal) = if plane {
            let p = self.profile(a)?;
            c.expands = p.arc_expands(key, w, c)?;
            // A partially trimmed wall may extend behind the plane elsewhere.
            // Its local material direction follows the normal of this plane.
            let outward = c.expands != c.bore;
            if (dot(c.axial, p.normal) > 0.) != outward {
                c.axial = mul(c.axial, -1.);
                c.tilt = -c.tilt;
            }
            (c, mul(u, c.sign()), p.normal)
        } else {
            let mut wall = Circle::wall_geometry(a, center, radius, w.normal)?;
            // PointOnFace may lie on the opposite side of the arc's plane.
            // Follow each face's own loop to orient its generator locally.
            let uses = e.obj("EdgeUses")?;
            ensure!(uses.int("Count")? == 2, "Expected two oriented edge uses");
            let origin = xyz(&e.obj("StartVertex")?.obj("Point")?)?;
            let forward = distance(origin, add(center, mul(w.start, radius))) < 1e-6;
            ensure!(
                forward || distance(origin, add(center, mul(w.ray(w.span), radius))) < 1e-6,
                "Mismatched arc start vertex"
            );
            let mut seen = [false; 2];
            for i in 1..=2 {
                let edge_use = uses.item(i)?;
                let owner = edge_use.obj("EdgeLoop")?.obj("Face")?.int("TransientKey")?;
                let (side, j) = if owner == a.int("TransientKey")? {
                    (&mut wall, 0)
                } else {
                    ensure!(owner == b.int("TransientKey")?, "Unexpected edge use owner");
                    (&mut c, 1)
                };
                seen[j] = true;
                let aligned = forward != edge_use.flag("IsOpposedToEdge")?;
                let inside = cross(side.outward(u), cross(w.normal, u));
                if (dot(side.generator(u), inside) > 0.) != aligned {
                    side.axial = mul(side.axial, -1.);
                    side.tilt = -side.tilt;
                }
            }
            ensure!(seen == [true, true], "Missing arc face orientation");
            (wall, wall.generator(u), wall.outward(u))
        };
        let (_, k) = factor(normal, c.outward(u))?;
        let travel = radii.map(|r| r * k);
        let first = if plane {
            let p = self.profile(a)?;
            let mut scan = Scan::new(left, w, false, travel);
            for edge in p.edges.iter().filter(|x| x.key != key) {
                scan.boundary(edge)?;
            }
            scan.finish(p.key, p.index, Some(p.holes))?
        } else {
            self.arc_wall(a, key, left, w, travel)?
        };
        let second = self.arc_wall(b, key, c, w, travel)?;
        join_rims(index, first, second, tangent, normal, u)
    }
    fn arc_wall(&mut self, f: &Obj, key: i32, c: Circle, w: Window, travel: P2) -> Result<Rim> {
        let face = f.int("TransientKey")?;
        let edges = f.obj("Edges")?;
        let count = edges.int("Count")?;
        ensure!(
            (2..=4096).contains(&count),
            "Missing or excessive wall trims"
        );
        let mut scan = Scan::new(c, w, true, travel);
        for i in 1..=count {
            ensure!(Instant::now() < self.deadline, "Arc scan time limit");
            let e = edges.item(i)?;
            let id = e.int("TransientKey")?;
            if id == key {
                continue;
            }
            let edge = self.edge_map.get(&id).copied();
            let kind = e.int("GeometryType")?;
            let stop = Stop {
                key: Some(id),
                index: edge,
                inner: None,
                point: c.center,
                kind: "line",
            };
            // A collapsed cone pole has no curve evaluator. It is already
            // covered by the analytic apex limit, even on a trimmed face.
            if kind == 5121 && c.tilt.abs() > EPS {
                let tip = c.section(-c.radius / c.tilt.sin()).0;
                let vertex = e.obj("StartVertex")?;
                ensure!(
                    vertex.int("TransientKey")? == e.obj("StopVertex")?.int("TransientKey")?
                        && distance(xyz(&vertex.obj("Point")?)?, tip) < 1e-5,
                    "Unidentified singular edge on cone"
                );
                continue;
            }
            if kind == 5123 {
                scan.segment(vertices(&e)?, 0., stop);
                continue;
            }
            if matches!(kind, 5124 | 5125) {
                let g = e.obj("Geometry")?;
                let o = xyz(&g.obj("Center")?)?;
                let depth = dot(sub(o, c.center), c.axial) / c.tilt.cos();
                let (expected, r) = c.section(depth);
                if distance(expected, o) < 1e-5 && (r - g.number("Radius")? * 10.).abs() < 1e-5 {
                    let arc = if kind == 5124 {
                        None
                    } else {
                        Some(Window::read(&e, o, r)?)
                    };
                    scan.coaxial(depth, arc, stop);
                    continue;
                }
            }
            let eval = e.obj("Evaluator")?;
            let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
            let pts = eval.strokes_mm(lo, hi, SAG)?;
            self.remaining = self
                .remaining
                .checked_sub(pts.len())
                .context("Support stroke budget exceeded")?;
            for pair in pts.windows(2) {
                scan.segment([pair[0], pair[1]], SAG, stop);
            }
        }
        scan.finish(face, self.face_map.get(&face).copied(), None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn span(start: f64, len: f64) -> Window {
        Window {
            start: [start.cos(), start.sin(), 0.],
            normal: [0., 0., 1.],
            span: len,
        }
    }
    fn circle(radius: f64, expands: bool) -> Circle {
        Circle {
            radius,
            expands,
            center: [0.; 3],
            axial: [0., 0., 1.],
            bore: expands,
            tilt: 0.,
        }
    }
    fn stop() -> Stop {
        Stop {
            key: Some(9),
            index: Some(2),
            inner: None,
            point: [0.; 3],
            kind: "arc",
        }
    }
    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-6, "{a} vs {b}");
    }
    fn wall(c: Circle, w: Window, width: f64) -> Result<Rim> {
        let mut scan = Scan::new(c, w, true, [1., 3.]);
        scan.coaxial(width, None, stop());
        scan.finish(1, None, None)
    }
    #[test]
    fn major_arc_hole_splits_tangent() -> Result<()> {
        let c = circle(12., false);
        let w = span(PI * 0.25, PI * 1.5);
        let mut face = Scan::new(c, w, false, [1., 6.]);
        face.boundary(&Boundary {
            key: 5,
            index: Some(5),
            inner: true,
            shape: Shape::Circle([-8., 0., 0.], 2.),
        })?;
        let a = face.finish(4, None, Some(1))?;
        close(a.width, 2.);
        let mut barrel = Scan::new(c, w, true, [1., 6.]);
        barrel.coaxial(9., None, stop());
        let report = a.arc_report(&barrel.finish(8, None, None)?).unwrap();
        let v = &report["cases"];
        assert_eq!(v[0]["span_count"], 1);
        assert_eq!(v[1]["span_count"], 2);
        close(
            v[1]["supported_deg"].as_f64().unwrap(),
            270. - 2. * 0.25f64.asin().to_degrees(),
        );
        Ok(())
    }
    #[test]
    fn trimmed_wall_overlap_and_reversal() -> Result<()> {
        let c = circle(10., true);
        let d = Circle {
            center: [0., 0., 6.],
            axial: [0., 0., -1.],
            ..c
        };
        let a = wall(c, span(-0.4, 0.8), 6.)?;
        let outside = wall(d, span(0.5, 1.), 6.)?;
        assert!(a.meeting(&outside, [1., 2.], 2).is_none());
        let w = Window {
            normal: [0., 0., -1.],
            ..span(0.25, 0.5)
        };
        let b = wall(d, w, 6.)?;
        let hit = a.meeting(&b, [1., 2.], 2).unwrap();
        close(hit.scale, 2.);
        close(distance(hit.point, [10., 0., 2.]), 0.);
        Ok(())
    }
    #[test]
    fn bounded_arc_near_oblique_line() -> Result<()> {
        let c = circle(5., true);
        let w = span(0., PI / 2.);
        let mut scan = Scan::new(c, w, false, [2., 4.]);
        scan.segment([[8., -20., 0.], [8., 20., 0.]], 0., stop());
        scan.segment([[-6., 0., 0.], [-6., 10., 0.]], 0., stop());
        let ring = scan.finish(5, None, None)?;
        close(ring.width, 3.);
        let mut wall_scan = Scan::new(c, w, true, [2., 4.]);
        wall_scan.coaxial(7., None, stop());
        let info = ring.arc_report(&wall_scan.finish(8, None, None)?).unwrap();
        close(info["cases"][0]["supported_deg"].as_f64().unwrap(), 90.);
        close(
            info["cases"][1]["spans"][0]["angles_deg"][0]
                .as_f64()
                .unwrap(),
            (8f64 / 9.).acos().to_degrees(),
        );
        Ok(())
    }
    #[test]
    fn concentric_sector_meeting() -> Result<()> {
        let w = span(PI, PI / 3.);
        let c = circle(10., true);
        let mut s = Scan::new(c, w, false, [1.; 2]);
        s.boundary(&Boundary {
            key: 1,
            index: None,
            inner: false,
            shape: Shape::Circle(c.center, 20.),
        })?;
        let inner = s.finish(8, None, None)?;
        let outer = |ww| Scan::new(circle(20., false), ww, false, [2.; 2]).finish(8, None, None);
        assert!(
            inner
                .meeting(&outer(span(0., PI / 2.))?, [1., 2.], 2)
                .is_none()
        );
        let m = inner.meeting(&outer(w)?, [1., 3.], 2).unwrap();
        close(m.scale, 2.5);
        close(norm(m.point), 12.5);
        assert!(w.contains(m.point));
        Ok(())
    }
}
