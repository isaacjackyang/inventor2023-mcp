//! Only true 3D STEP edges are used. Pcurves do not determine incidence.
use super::*;
use polyhedron::hybrid::inclined::Trace;
impl<'a> Reader<'a> {
    pub(super) fn conic(&self, key: Id, e: &Record<'a>) -> Result<Trace> {
        let mut g = self.get(
            e.link(3)?,
            &["SURFACE_CURVE", "SEAM_CURVE", "LINE", "CIRCLE", "ELLIPSE"],
        )?;
        if matches!(g.name, "SURFACE_CURVE" | "SEAM_CURVE") {
            g = self.get(g.link(1)?, &["LINE", "CIRCLE", "ELLIPSE"])?;
        }
        if g.name == "LINE" {
            let (a, b) = self.edge(e)?.ends();
            return Ok(Trace {
                key,
                curved: false,
                pts: vec![a, b],
            });
        }
        let (base, z) = self.frame(g.link(1)?)?;
        let placement = self.get(g.link(1)?, &["AXIS2_PLACEMENT_3D"])?;
        let u = if placement.at(3)? == "$" {
            ensure!(g.name == "CIRCLE", "Missing ellipse major axis");
            None
        } else {
            Some(self.direction(placement.link(3)?)?)
        };
        let f = infer::Frame::new(z, u)?;
        let a = number(g.at(2)?)? * self.scale;
        let b = if g.name == "CIRCLE" {
            a
        } else {
            number(g.at(3)?)? * self.scale
        };
        ensure!(a >= b && b > EPS, "Invalid conic radii");
        let point = |t: f64| add(base, f.world([a * t.cos(), b * t.sin()], 0.));
        let angle = |id| -> Result<f64> {
            let p = self.vertex(id)?;
            let [x, y] = f.xy(sub(p, base));
            let t = (y / b).atan2(x / a);
            ensure!(close(p, point(t)), "STEP trim leaves conic #{key}");
            Ok(t)
        };
        let start = angle(e.link(1)?)?;
        let stop = angle(e.link(2)?)?;
        let sign = if flag(e.at(4)?)? { 1. } else { -1. };
        let length = if e.link(1)? == e.link(2)? {
            TAU
        } else {
            ((stop - start) * sign).rem_euclid(TAU)
        };
        ensure!(length > 1e-8, "Empty conic");
        let pts = (0..=16)
            .map(|i| point(start + sign * length * i as f64 / 16.))
            .collect();
        Ok(Trace {
            key,
            curved: true,
            pts,
        })
    }
}
