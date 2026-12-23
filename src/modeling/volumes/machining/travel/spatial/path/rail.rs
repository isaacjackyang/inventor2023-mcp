//! Independent guide through planes normal to a line. Cubics can be
//! nonuniform in Z. Pair stations by height, never by arc-length fraction.
use super::*;
use select::norm;

fn xy(p: P3) -> P2 {
    [p[0], p[1]]
}
fn radial(p: P3) -> f64 {
    p[0].hypot(p[1])
}
pub(in crate::modeling::volumes::machining::travel::spatial) fn scale_bound(
    guide: Option<&Guide>,
    segments: &[Segment],
) -> Result<f64> {
    let Some(g) = guide else { return Ok(1.) };
    let Some(rail) = &g.rail else {
        ensure!(g.scaling.is_none(), "scaling requires an independent rail");
        return Ok(g.end_scale.unwrap_or(1.).max(1.));
    };
    ensure!(
        g.end_scale.is_none(),
        "Independent rails cannot be combined with end_scale"
    );
    ensure!((1..=64).contains(&rail.len()), "Use 1-64 guide spans");
    let r = g.offset_mm[0].hypot(g.offset_mm[1]);
    ensure!(r > 1e-6, "Guide starts on the axis");
    let mut max = 1_f64;
    for p in rail.iter().flat_map(|s| s.control_mm) {
        check::coord(p)?;
        if g.scaling != Some(RailScaling::None) && matches!(segments, [Segment::Line { .. }]) {
            max = max.max(radial(p) / r);
        }
    }
    ensure!(max <= 1000., "Guide scale exceeds 1000");
    Ok(max)
}

struct Transport {
    radius: f64,
    initial: P2,
    resize: bool,
    span: f64,
    tol: f64,
}
impl Transport {
    fn at(&self, p: P3) -> Basis {
        let r = radial(p);
        let [u, v] = self.initial;
        let c = (u * p[0] + v * p[1]) / r;
        let s = (u * p[1] - v * p[0]) / r;
        Basis {
            c: [0., 0., p[2]],
            x: [c, s, 0.],
            y: [-s, c, 0.],
            t: [0., 0., 1.],
            scale: if self.resize { r / self.radius } else { 1. },
        }
    }
    fn refine(&self, m: &mut Motion3, curve: Cubic, depth: u32) -> Result<()> {
        ensure!(
            depth <= 22 && m.stations.len() <= 2048,
            "Rail touches the axis, changes direction too quickly or exceeds 2048 intervals"
        );
        let p = curve.0;
        let r = radial(p[0]);
        ensure!(
            r > 1e-6 && radial(p[3]) > 1e-6,
            "Rail intersects the primary path"
        );
        let low = p
            .iter()
            .map(|&q| dot2(xy(p[0]), xy(q)) / r)
            .fold(f64::INFINITY, f64::min);
        let high = p.map(radial).into_iter().fold(0., f64::max);
        let (v, a) = curve.derivatives();
        let h = p[3][2] - p[0][2];
        let dz = v.iter().map(|v| v[2]).fold(f64::INFINITY, f64::min);
        let speed = v.map(radial).into_iter().fold(0., f64::max);
        let accel = radial(a[0]).max(radial(a[1]));
        let az = a[0][2].abs().max(a[1][2].abs());
        // Bounds for the rail's XY derivatives with respect to physical Z.
        let d = speed / dz;
        let dd = (accel + d * az) / (dz * dz);
        let rate = if self.resize {
            dd / self.radius
        } else {
            (dd + 3. * d * d / low.max(1e-10)) / low.max(1e-10)
        };
        let sag = self.span * rate * h * h / 8.;
        if low < 1e-6_f64.max(self.radius * 0.001) || speed > 0.1 * low || sag > self.tol {
            for part in curve.split() {
                self.refine(m, part, depth + 1)?;
            }
            return Ok(());
        }
        let factor = if self.resize { high / self.radius } else { 1. };
        m.sag = m.sag.max(sag);
        m.deviations.push(Deviation {
            index: m.stations.len() - 1,
            axis: None,
            area_per_width: 2. / 3. * sag * factor * h,
        });
        m.stations.push(self.at(p[3]));
        Ok(())
    }
    // q(z) acts by complex multiplication. |q|² z' has degree <= 8
    // in the cubic parameter. Five-point Gauss integrates it exactly.
    fn weight(&self, curve: Cubic) -> f64 {
        let [a, b, c, d] = curve.0;
        if !self.resize {
            return d[2] - a[2];
        }
        let f = |x: f64| {
            let u = (x + 1.) * 0.5;
            let t = 1. - u;
            let p = add(
                add(mul(a, t * t * t), mul(b, 3. * t * t * u)),
                add(mul(c, 3. * t * u * u), mul(d, u * u * u)),
            );
            let dz =
                3. * ((b[2] - a[2]) * t * t + 2. * (c[2] - b[2]) * t * u + (d[2] - c[2]) * u * u);
            0.5 * dz * dot2(xy(p), xy(p)) / (self.radius * self.radius)
        };
        let pair = |x| f(x) + f(-x);
        0.5688888888888889 * f(0.)
            + 0.47862867049936647 * pair(0.5384693101056831)
            + 0.23692688505618908 * pair(0.906179845938664)
    }
}
pub(super) fn guided(
    mut m: Motion3,
    g: &Guide,
    rail: &[RailSpan],
    segments: &[Segment],
    frame: &Frame,
    span: f64,
    tol: f64,
) -> Result<Motion3> {
    let [Segment::Line { length_mm: h }] = segments else {
        bail!("Expected a line for guided sweep")
    };
    positive(*h)?;
    let [x, y] = g.offset_mm;
    let radius = x.hypot(y);
    let transport = Transport {
        initial: [x / radius, y / radius],
        radius,
        resize: g.scaling != Some(RailScaling::None),
        span,
        tol,
    };
    let mut prev = [x, y, 0.];
    let mut last = None;
    let mut legs = Vec::new();
    for s in rail {
        let [b, c, d] = s.control_mm;
        let curve = Cubic([prev, b, c, d]);
        ensure!(
            curve.0.windows(2).all(|p| p[1][2] - p[0][2] > 1e-7),
            "Guide control heights must strictly increase"
        );
        let normal = plane(curve, &mut last)?;
        transport.refine(&mut m, curve, 0)?;
        let [length, _] = curve.length()?;
        legs.push(curve.as_leg(
            frame,
            normal,
            length,
            0.,
            s.spatial == Some(true),
            s.source_3d.as_ref(),
        )?);
        m.weight += transport.weight(curve);
        prev = d;
    }
    ensure!(prev[2] == *h, "Guide must end at the primary path height");
    m.length = *h;
    m.max_rate = m.weight;
    m.rail = Some(legs);
    m.path.push(Leg3 {
        spatial: false,
        source_3d: None,
        start_world_mm: frame.origin,
        end_world_mm: add(frame.origin, mul(frame.z, *h)),
        mid_world_mm: None,
        poles_world_mm: None,
        tangent: frame.z,
        normal: frame.y,
        length_mm: *h,
        turn_deg: 0.,
    });
    Ok(m)
}

pub(super) fn plane(curve: Cubic, last: &mut Option<P3>) -> Result<P3> {
    let [prev, b, c, d] = curve.0;
    let tangent = unit(sub(b, prev))?;
    if let Some(t) = *last {
        ensure!(
            select::distance(tangent, t) < 1e-7,
            "Rail spans must share a tangent"
        );
    }
    *last = Some(unit(sub(d, c))?);
    let normal = [c, d]
        .map(|p| sub(sub(p, prev), mul(tangent, dot(sub(p, prev), tangent))))
        .into_iter()
        .max_by(|a, b| norm(*a).total_cmp(&norm(*b)))
        .context("Missing rail plane")?;
    let normal = if norm(normal) > 1e-8 {
        normal
    } else if tangent[0].abs() < 0.8 {
        [1., 0., 0.]
    } else {
        [0., 1., 0.]
    };

    Ok(normal)
}
