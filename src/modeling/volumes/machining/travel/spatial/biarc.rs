//! G1 biarc approximation for explicit IAM machining tolerances.
//! The requested cubic and the manufactured arc chain have different
//! volume predictions. All intersection and cutting checks use the latter.
use super::*;
use select::{distance, norm};

#[derive(Clone, Copy, Debug)]
struct Arc {
    start: P3,
    tangent: P3,
    normal: P3,
    angle: f64,
    radius: f64, // for a straight arc this is its length
}
impl Arc {
    fn new(start: P3, tangent: P3, end: P3) -> Option<Self> {
        let v = sub(end, start);
        let forward = dot(v, tangent);
        if forward <= 1e-6 {
            return None;
        }
        let side = sub(v, mul(tangent, forward));
        let h = norm(side);
        if h < 1e-12 {
            return Some(Self {
                start,
                tangent,
                normal: [0.; 3],
                angle: 0.,
                radius: forward,
            });
        }
        let angle = 2. * h.atan2(forward);
        let radius = dot(v, v) / (2. * h);
        if !(1e-6..=1e7).contains(&radius) || angle.to_degrees() < 1e-5 {
            return None;
        }
        Some(Self {
            start,
            tangent,
            normal: mul(side, 1. / h),
            angle,
            radius,
        })
    }
    fn point(self, t: f64) -> P3 {
        if self.angle == 0. {
            return add(self.start, mul(self.tangent, self.radius * t));
        }
        let beta = self.angle * t;
        add(
            self.start,
            add(
                mul(self.tangent, self.radius * beta.sin()),
                mul(self.normal, 2. * self.radius * (beta / 2.).sin().powi(2)),
            ),
        )
    }
    fn end_direction(self) -> P3 {
        add(
            mul(self.tangent, self.angle.cos()),
            mul(self.normal, self.angle.sin()),
        )
    }
    fn closest(self, p: P3) -> f64 {
        let d = sub(p, self.start);
        if self.angle == 0. {
            return (dot(d, self.tangent) / self.radius).clamp(0., 1.);
        }
        (dot(d, self.tangent).atan2(self.radius - dot(d, self.normal)) / self.angle).clamp(0., 1.)
    }
    fn segment(self, x: &mut P3, y: &mut P3) -> Segment {
        if self.angle == 0. {
            return Segment::Line {
                length_mm: self.radius,
            };
        }
        let a = dot(self.normal, *x);
        let b = dot(self.normal, *y);
        let change = sub(
            mul(self.normal, self.angle.cos() - 1.),
            mul(self.tangent, self.angle.sin()),
        );
        *x = add(*x, mul(change, a));
        *y = add(*y, mul(change, b));
        Segment::Arc {
            radius_mm: self.radius,
            angle_deg: self.angle.to_degrees(),
            bend_plane_deg: a.atan2(b).to_degrees(),
        }
    }
}

type Poles = [P3; 4];
fn mix(a: P3, b: P3, t: f64) -> P3 {
    add(a, mul(sub(b, a), t))
}
fn split_at([a, b, c, d]: Poles, t: f64) -> [Poles; 2] {
    let (u, v, w) = (mix(a, b, t), mix(b, c, t), mix(c, d, t));
    let (l, r) = (mix(u, v, t), mix(v, w, t));
    let m = mix(l, r, t);
    [[a, u, l, m], [m, r, w, d]]
}
// Equal tangent distances give the positive root of
// 2(1-u.v)d^2 + 2(chord.(u+v))d - |chord|^2 = 0.
fn pair(c: Poles) -> Option<([Arc; 2], f64)> {
    let [a, b, g, h] = c;
    let u = unit(sub(b, a)).ok()?;
    let v = unit(sub(h, g)).ok()?;
    let chord = sub(h, a);
    let len2 = dot(chord, chord);
    let k = dot(chord, add(u, v));
    if k <= 0. {
        return None;
    }
    let d = len2 / (k + (k * k + dot(sub(u, v), sub(u, v)) * len2).sqrt());
    let mid = add(mix(a, h, 0.5), mul(sub(u, v), d * 0.5));
    let first = Arc::new(a, u, mid)?;
    let axis = first.end_direction();
    let second = Arc::new(mid, axis, h)?;
    if distance(second.end_direction(), v) > 1e-9 {
        return None;
    }
    // Select a matching cubic parameter on the joint normal plane.
    if !c.windows(2).all(|w| dot(sub(w[1], w[0]), axis) > 0.) {
        return None;
    }
    let (mut lo, mut hi) = (0., 1.);
    for _ in 0..48 {
        let t = (lo + hi) / 2.;
        if dot(sub(split_at(c, t)[0][3], mid), axis) < 0. {
            lo = t;
        } else {
            hi = t;
        }
    }
    Some(([first, second], (lo + hi) / 2.))
}

// Match the endpoints of every subinterval in order. Linear interpolation
// bounds the difference of their chords by the larger endpoint error.
// Each curve's deviation from its chord is <= max |C''| / 8 on [0,1].
// This proves a two-way distance bound even between the tested stations.
fn bound(c: Poles, a: Arc, from: f64, to: f64, tol: f64, depth: usize) -> Option<f64> {
    let gap = distance(c[0], a.point(from)).max(distance(c[3], a.point(to)));
    if gap > tol {
        return None;
    }
    let cubic = c
        .windows(3)
        .map(|p| norm(sub(sub(p[2], p[1]), sub(p[1], p[0]))))
        .fold(0., f64::max)
        * 0.75;
    let circle = a.radius * (a.angle * (to - from)).powi(2) / 8.;
    let error = gap + cubic + circle;
    if error <= tol {
        return Some(error);
    }
    if depth >= 12 {
        return None;
    }
    let [left, right] = split_at(c, 0.5);
    let t = a.closest(left[3]).clamp(from, to);
    let e = bound(left, a, from, t, tol, depth + 1)?;
    Some(e.max(bound(right, a, t, to, tol, depth + 1)?))
}

fn fit(p: Poles, tol: f64, depth: usize, out: &mut Vec<Arc>) -> Result<f64> {
    ensure!(
        depth < 14 && out.len() < 64,
        "Cannot meet biarc tolerance within 64 native sweeps"
    );
    if let Some((arcs, t)) = pair(p) {
        let portions = split_at(p, t);
        if let (Some(first), Some(second)) = (
            bound(portions[0], arcs[0], 0., 1., tol, 0),
            bound(portions[1], arcs[1], 0., 1., tol, 0),
        ) {
            out.extend(arcs);
            return Ok(first.max(second));
        }
    }
    let [a, b] = split_at(p, 0.5);
    let left = fit(a, tol, depth + 1, out)?;
    Ok(left.max(fit(b, tol, depth + 1, out)?))
}

pub(in crate::modeling::volumes::machining) fn convert(
    segments: &[Segment],
    tol: f64,
) -> Result<(Vec<Segment>, Value)> {
    ensure!(
        tol.is_finite() && (1e-5..=10.).contains(&tol),
        "Use a biarc path tolerance of 0.00001 to 10 mm"
    );
    let mut origin = [0.; 3];
    let mut arcs = vec![];
    let mut rows = vec![];
    let mut worst = 0_f64;
    for (index, segment) in segments.iter().enumerate() {
        let Segment::Bezier3d {
            control_mm: [b, c, d],
            ..
        } = *segment
        else {
            bail!("Use only bezier_3d segments for biarc fitting")
        };
        let start = arcs.len();
        let guard = 1e-8 + 1e-12 * [origin, b, c, d].into_iter().map(norm).fold(0., f64::max);
        ensure!(guard < tol, "Insufficient precision for path tolerance");
        let error = guard + fit([origin, b, c, d], tol - guard, 0, &mut arcs)?;
        worst = worst.max(error);
        rows.push(json!({"source":index+1,"first_feature":start+1,"count":arcs.len()-start,"path_bound_mm":error}));
        origin = d;
    }
    let (mut x, mut y) = ([1., 0., 0.], [0., 1., 0.]);
    let mut chain = vec![];
    for a in arcs {
        ensure!(
            distance(cross(x, y), a.tangent) < 1e-8,
            "Fitted path tangent mismatch"
        );
        chain.push(a.segment(&mut x, &mut y));
    }
    Ok((
        chain,
        json!({"method":"tangent_biarcs","tolerance_mm":tol,"path_bound_mm":worst,
        "mapping":rows,"associative":false,"scope":"Two-way centerline deviation only. Section twist and volume are not bounded by this tolerance. Estimates and native features use the fitted path."}),
    ))
}
