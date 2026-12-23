//! Recover a closed planar core and restore exact cylindrical flanks and bores.
//! Chords exist only in the intermediate base feature. A cap is accepted only
//! when the other cap, wall sweep, first moment and side edges agree.
use super::*;
mod edit;
pub(in crate::modeling::reconstruction) mod inclined;
pub(in crate::modeling::reconstruction) mod trim;
mod write;
#[derive(Clone, Copy)]
struct Rim {
    c: P3,
    r: f64,
    p: P3,
    q: P3,
    mid: P3,
    sweep: f64,
}
#[derive(Clone, Copy)]
struct Patch {
    clip: Option<inclined::Clip>,
    rim: Rim,
    end: P3,
    cut: bool,
}
#[derive(Clone, Copy)]
struct End {
    c: P3,
    r: f64,
    normal: P3,
    opening: bool,
    panel: usize,
}
#[derive(Default)]
struct Core {
    base: Body,
    rims: Vec<Rim>,
    ends: Vec<End>,
    patches: Vec<Patch>,
    drills: Vec<Wall>,
    slopes: BTreeMap<usize, inclined::Slope>,
    tapers: Vec<Wall>,
    volume: f64,
    area: f64,
}
impl Core {
    fn cap(&mut self, face: &Plane, reference: P3, bands: &[Wall]) -> Result<()> {
        let f = Frame::new(face.n, None)?;
        let mut loops = vec![];
        let mut areas = vec![];
        let mut circles = vec![];
        let mut origin = None;
        for wire in &face.loops {
            match wire {
                Boundary3::Circle(c, r) => {
                    origin = Some(*c);
                    circles.push((*c, *r));
                    areas.push(PI * r * r)
                }
                Boundary3::Polygon(points) => {
                    origin = Some(points[0]);
                    areas.push(infer::area(
                        &points.iter().map(|p| f.xy(*p)).collect::<Vec<_>>(),
                    )?);
                    loops.push(wire.clone())
                }
                Boundary3::Mixed(path) => {
                    let edges = outline::project(path, f)?;
                    areas.push(outline::signed_area(&edges).abs());
                    let z = dot(path[0].ends().0, f.z);
                    let world = |v| f.world(v, z);
                    let mut ring = vec![];
                    for e in &edges {
                        ring.push(world(e.start));
                        if let Some(a) = e.arc {
                            // Divide major arcs so each restoration has a simple minor
                            // segment. A two-edge cap also needs a nondegenerate base.
                            let cuts =
                                trim::cuts(a, f, world(a.disk.center), bands, edges.len() == 2);
                            for (n, pair) in cuts.windows(2).enumerate() {
                                let t = pair[0];
                                let d = pair[1] - t;
                                let p = world(a.point(t));
                                if n > 0 {
                                    ring.push(p)
                                }
                                self.rims.push(Rim {
                                    c: world(a.disk.center),
                                    r: a.disk.radius,
                                    p,
                                    q: world(a.point(t + d)),
                                    mid: world(a.point(t + d / 2.)),
                                    sweep: d.abs(),
                                });
                            }
                        }
                    }
                    origin = Some(ring[0]);
                    loops.push(Boundary3::Polygon(ring));
                }
            }
        }
        let outer = areas.iter().copied().fold(0., f64::max);
        let area = 2. * outer - areas.iter().sum::<f64>();
        ensure!(area > EPS, "Invalid cap area");
        self.area += area;
        self.volume += area * dot(sub(origin.context("Missing face")?, reference), face.n) / 3.;
        if loops.is_empty() {
            ensure!(
                circles.len() <= 2 && circles.iter().all(|e| close(e.0, circles[0].0)),
                "Expected a blind floor or concentric shoulder"
            );
        }
        for (c, r) in circles {
            let opening = PI * r * r < outer;
            ensure!(
                opening || loops.is_empty(),
                "An outer cylinder with noncircular cutouts is unsupported"
            );
            self.ends.push(End {
                c,
                r,
                normal: face.n,
                opening,
                panel: self.base.planes.len(),
            });
        }
        if !loops.is_empty() {
            self.base.planes.push(Plane { n: face.n, loops });
        }
        Ok(())
    }
    fn bore(&mut self, mut w: Wall, z: P3) -> Result<()> {
        ensure!(
            w.inward && select::norm(w.moment) < EPS,
            "Expected a complete inward cylinder"
        );
        let mut ends = vec![];
        for c in [w.a, w.b] {
            let i = self
                .ends
                .iter()
                .position(|v| close(v.c, c) && (v.r - w.r).abs() < EPS && parallel(v.normal, z))
                .context("Missing bore rim")?;
            ends.push(self.ends.swap_remove(i))
        }
        for (i, e) in ends.iter().enumerate() {
            ensure!(
                (dot(e.normal, z) < 0.) == (e.opening == (i == 0)),
                "Incorrect bore end orientation"
            );
        }
        // Prefer entering via an opening rather than starting on a blind floor.
        if !ends[0].opening && ends[1].opening {
            std::mem::swap(&mut w.a, &mut w.b);
        }
        self.drills.push(w);
        Ok(())
    }
    fn flank(&mut self, w: Wall, vertices: &[P3]) -> Result<()> {
        let delta = sub(w.b, w.a);
        let mut sweep = 0.;
        let mut moment = [0.; 3];
        while let Some(i) = self
            .rims
            .iter()
            .position(|v| close(v.c, w.a) && (v.r - w.r).abs() < EPS)
        {
            let a = self.rims.swap_remove(i);
            let j = self
                .rims
                .iter()
                .position(|v| {
                    close(v.c, w.b)
                        && (v.r - w.r).abs() < EPS
                        && close(add(a.mid, delta), v.mid)
                        && (a.sweep - v.sweep).abs() < 1e-7
                        && ((close(add(a.p, delta), v.p) && close(add(a.q, delta), v.q))
                            || (close(add(a.p, delta), v.q) && close(add(a.q, delta), v.p)))
                })
                .context("No matching cylindrical cap arc")?;
            self.rims.swap_remove(j);
            let radial = unit(sub(a.mid, a.c))?;
            sweep += a.sweep;
            moment = add(moment, mul(radial, 2. * (a.sweep / 2.).sin()));
            let mut ring = vec![a.p, a.q];
            // An adjoining panel can stop part way along a generator.
            // Preserve every such station in the chord face.
            for (start, dir) in [(a.q, delta), (add(a.p, delta), mul(delta, -1.))] {
                let mut inside = vec![];
                for &pt in vertices {
                    let t = dot(sub(pt, start), dir) / dot(dir, dir);
                    if t > 0.
                        && t < 1.
                        && close(pt, add(start, mul(dir, t)))
                        && !close(pt, start)
                        && !close(pt, add(start, dir))
                    {
                        inside.push((t, pt))
                    }
                }
                inside.sort_by(|a, b| a.0.total_cmp(&b.0));
                inside.dedup_by(|a, b| close(a.1, b.1));
                ring.extend(inside.into_iter().map(|(_, pt)| pt));
                if close(start, a.q) {
                    ring.extend([add(a.q, delta), add(a.p, delta)])
                }
            }
            self.base.planes.push(Plane {
                n: if w.inward { mul(radial, -1.) } else { radial },
                loops: vec![Boundary3::Polygon(ring)],
            });
            self.patches.push(Patch {
                clip: None,
                rim: a,
                end: w.b,
                cut: w.inward,
            });
        }
        ensure!(
            (sweep - w.sweep).abs() < 1e-6 && distance(w.moment, moment) < 1e-6,
            "Wall angular coverage mismatch"
        );
        Ok(())
    }
    fn cone(&mut self, w: Wall, reference: P3) -> Result<()> {
        ensure!(
            w.inward && w.r > EPS && (w.sweep - TAU).abs() < 1e-6 && select::norm(w.moment) < EPS,
            "Expected a complete conical recess"
        );
        let z = unit(sub(w.b, w.a))?;
        let j = self
            .ends
            .iter()
            .position(|v| {
                v.opening && close(v.c, w.b) && (v.r - w.end_r).abs() < EPS && close(v.normal, z)
            })
            .context("Missing countersink mouth")?;
        self.ends.swap_remove(j);
        // The narrow rim shared by a cone and cylinder has no planar face.
        self.ends.push(End {
            c: w.a,
            r: w.r,
            normal: z,
            opening: true,
            panel: usize::MAX,
        });
        let h = distance(w.a, w.b);
        let dr = w.end_r - w.r;
        self.area += PI * (w.r + w.end_r) * h.hypot(dr);
        self.volume += PI * (w.r + w.end_r) * (dr * dot(sub(w.a, reference), z) - h * w.r) / 3.;
        self.tapers.push(w);
        Ok(())
    }
    fn read(b: &Body) -> Result<Self> {
        let walls = b.walls.iter().chain(&b.bands).copied().collect::<Vec<_>>();
        ensure!(
            !walls.is_empty() && walls.len() <= 192,
            "Hybrid requires 1..192 cylindrical walls"
        );
        let reference = walls[0].a;
        let mut core = Self::default();
        for f in &b.planes {
            core.cap(f, reference, &b.bands)?
        }
        ensure!(
            core.rims.len() <= 384 && core.ends.len() <= 384,
            "Too many hybrid rims"
        );
        core.split_caps(&b.bands)?;
        let vertices = core
            .base
            .planes
            .iter()
            .flat_map(|f| &f.loops)
            .flat_map(|v| match v {
                Boundary3::Polygon(pts) => pts.as_slice(),
                _ => &[],
            })
            .copied()
            .collect::<Vec<_>>();
        ensure!(vertices.len() <= 16384, "Core too complex");
        for &w in walls.iter().filter(|w| w.r != w.end_r) {
            core.cone(w, reference)?
        }
        for &w in walls.iter().filter(|w| w.r == w.end_r) {
            ensure!(
                w.r == w.end_r && w.sweep > 0. && w.sweep < TAU + 1e-6,
                "Expected cylindrical flanks"
            );
            let z = unit(sub(w.b, w.a))?;
            let h = distance(w.a, w.b);
            core.area += w.sweep * w.r * h;
            // Divergence theorem on the original curved surface, independent of
            // the volume of the computed core and the feature operations.
            core.volume += if w.inward { -1. } else { 1. }
                * w.r
                * h
                * (w.sweep * w.r + dot(sub(w.a, reference), w.moment))
                / 3.;
            if (w.sweep - TAU).abs() < 1e-6 {
                core.bore(w, z)?
            } else {
                core.flank(w, &vertices)?
            }
        }
        ensure!(
            core.rims.is_empty() && core.ends.is_empty(),
            "Unpaired hybrid rims"
        );
        if let Some(raw) = b.volume {
            ensure!(
                (raw - core.volume).abs() < 0.001 + raw * 1e-5,
                "Curved source volume mismatch"
            )
        }
        ensure!(core.volume > EPS, "Invalid source volume");
        Ok(core)
    }
}
pub(in crate::modeling::reconstruction) fn plan(body: &Body, p: &Reconstruct) -> Result<Value> {
    let core = Core::read(body)?;
    write::recipe(&core, body.volume, p)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn inconsistent_stepped_rims() {
        let levels = vec![
            ([0., 0., 0.], TAU, [0.; 3]),
            ([0., 0., 1.], PI, [2., 0., 0.]),
            ([0., 0., 2.], PI, [0., 2., 0.]),
        ];
        assert!(trim::split(levels, 2., true).is_err());
    }
}
