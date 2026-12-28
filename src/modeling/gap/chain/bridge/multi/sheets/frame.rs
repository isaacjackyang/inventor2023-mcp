//! Recover signed sweeps in aligned 3D angular bases without relying on the
//! parameter origin or sense of a curve. Full circles deliberately lack ends.
use super::arcs::{self, Trim};
use std::{collections::BTreeMap, f64::consts::TAU};
type Point = [f64; 3];
type Checked<T> = Result<T, &'static str>;

#[derive(Clone, Copy, Debug)]
pub struct Circle {
    pub source: i32,
    pub owner: usize,
    pub center: Point,
    pub axis: Point,
    pub radius: f64,
    pub length: f64,
    // endpoints in native vertex order; one sample halfway along trim
    pub ends: Option<([i32; 2], [Point; 3])>,
}
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    u: Point,
    v: Point,
    n: Point,
}
#[derive(Default)]
pub struct Partition {
    pub frames: BTreeMap<i32, Frame>,
    pub trims: BTreeMap<i32, Trim>,
    pub split: arcs::Split,
}
fn dot(a: Point, b: Point) -> f64 {
    a.into_iter().zip(b).map(|(v, w)| v * w).sum()
}
fn plus(a: Point, b: Point) -> Point {
    std::array::from_fn(|k| a[k] + b[k])
}
fn sub(a: Point, b: Point) -> Point {
    std::array::from_fn(|k| a[k] - b[k])
}
fn scale(a: Point, w: f64) -> Point {
    a.map(|v| v * w)
}
fn cross(a: Point, b: Point) -> Point {
    let [x, y, z] = a;
    let [i, j, k] = b;
    [y * k - z * j, z * i - x * k, x * j - y * i]
}
fn len(a: Point) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}
fn unit(a: Point) -> Checked<Point> {
    let s = len(a);
    if !s.is_finite() || s < 1e-14 {
        return Err("Zero axis");
    };
    Ok(scale(a, 1. / s))
}
fn same_axis(a: Point, b: Point) -> Point {
    if dot(a, b) < 0. { scale(b, -1.) } else { b }
}

impl Frame {
    pub fn new(axis: Point) -> Checked<Self> {
        // The first source can be a circle. Reversing the CAD support
        // normal must not reverse that circle's cut numbering or origin.
        let mut n = unit(axis)?;
        let main = (0..3)
            .max_by(|&i, &j| n[i].abs().total_cmp(&n[j].abs()))
            .unwrap();
        if n[main] < 0. {
            n = scale(n, -1.);
        }
        let i = (0..3)
            .min_by(|&i, &j| n[i].abs().total_cmp(&n[j].abs()))
            .unwrap();
        let mut e = [0.; 3];
        e[i] = 1.;
        let u = unit(cross(e, n))?;
        Ok(Self {
            u,
            v: cross(n, u),
            n,
        })
    }
    // Rotate the reference basis onto the neighbouring support plane via
    // the shortest rotation. A point of radius r moves at most |n-n'|r.
    fn transfer(self, axis: Point) -> Checked<Self> {
        let n = same_axis(self.n, unit(axis)?);
        let k = cross(self.n, n);
        let u = unit(plus(
            plus(self.u, cross(k, self.u)),
            scale(cross(k, cross(k, self.u)), 1. / (1. + dot(n, self.n))),
        ))?;
        Ok(Self {
            u,
            v: cross(n, u),
            n,
        })
    }
    pub fn point(self, c: Point, r: f64, t: f64) -> Point {
        plus(
            c,
            plus(scale(self.u, r * t.cos()), scale(self.v, r * t.sin())),
        )
    }
    // The maximum displacement on a unit circle is the largest singular
    // value of [du dv], independent of the particular trim angles.
    fn drift(self, other: Self) -> f64 {
        let u = sub(self.u, other.u);
        let v = sub(self.v, other.v);
        let (a, b, c) = (dot(u, u), dot(u, v), dot(v, v));
        (0.5 * (a + c + (a - c).hypot(2. * b))).sqrt()
    }
    fn angle(self, c: Point, p: Point) -> f64 {
        let v = sub(p, c);
        dot(v, self.v).atan2(dot(v, self.u))
    }
    fn recover(self, a: Circle, tol: f64) -> Checked<Trim> {
        let mut t = Trim {
            source: a.source,
            owner: a.owner,
            center_mm: a.center,
            radius_mm: a.radius,
            vertices: None,
            start_rad: 0.,
            sweep_rad: TAU,
        };
        if let Some((ids, [p, q, r])) = a.ends {
            let start = self.angle(a.center, p);
            let stop = self.angle(a.center, r);
            let forward = (stop - start).rem_euclid(TAU);
            let mut candidates = [forward, forward - TAU].into_iter().filter(|&span| {
                let point = |dt| self.point(a.center, a.radius, start + span * dt);
                let error = len(sub(p, point(0.)))
                    .max(len(sub(q, point(0.5))))
                    .max(len(sub(r, point(1.))));
                error <= tol && (span.abs() * a.radius - a.length).abs() <= tol
            });
            t.start_rad = start;
            t.sweep_rad = candidates
                .next()
                .ok_or("Arc length or midpoint is inconsistent")?;
            if candidates.next().is_some() {
                return Err("Arc sense ambiguous");
            }
            t.vertices = Some(ids);
        } else if (a.radius * TAU - a.length).abs() > tol {
            return Err("Vertex-free edge is not a full circle");
        }
        Ok(t)
    }
}

// No chain of nearly coaxial supports may grow the error budget. Treat
// angular mismatch and residual endpoint reconstruction as part of tol.
fn compatible(a: Circle, b: Circle, tol: f64) -> bool {
    let direction = len(sub(a.axis, same_axis(a.axis, b.axis)));
    len(sub(a.center, b.center)) + (a.radius - b.radius).abs() + a.radius.max(b.radius) * direction
        <= tol
}

// Check the reconstructed and native end points, including cuts on
// different support planes. A chain of nearly touching points is unsafe.
fn validate_vertices(input: &[Circle], out: &Partition, tol: f64) -> Checked<()> {
    let mut points: Vec<(i32, Point)> = vec![];
    let mut add = |id: i32, point: Point| -> Checked<()> {
        for &(j, other) in &points {
            let distance = len(sub(other, point));
            if !distance.is_finite() || (id == j) != (distance <= tol) {
                return Err("Ambiguous projected arc vertex");
            }
        }
        points.push((id, point));
        Ok(())
    };
    for &a in input.iter().filter(|a| out.trims.contains_key(&a.source)) {
        if let Some(([v, w], [p, _, q])) = a.ends {
            add(v, p)?;
            add(w, q)?;
        }
    }
    for (&id, parts) in &out.split.per_source {
        let t = out.trims[&id];
        let f = out.frames[&id];
        for seg in parts {
            if let Some([v, w]) = seg.vertices {
                let point = |s| f.point(t.center_mm, t.radius_mm, s);
                add(v, point(seg.start_rad))?;
                add(w, point(seg.start_rad + seg.sweep_rad))?;
            }
        }
    }
    Ok(())
}

pub(super) fn project(input: &[Circle], tol: f64, cuts_only: bool) -> Checked<Partition> {
    if !(tol.is_finite() && tol > 0.) || input.len() > 512 {
        return Err("Unsupported arc budget");
    }
    let mut remaining = BTreeMap::new();
    for mut a in input.iter().copied() {
        if !a.center.iter().all(|x| x.is_finite() && x.abs() <= 1e6)
            || !a.radius.is_finite()
            || a.radius <= tol
            || !a.length.is_finite()
            || a.length <= tol
            || a.ends.is_some_and(|(_, p)| {
                p.into_iter()
                    .flatten()
                    .any(|v| !v.is_finite() || v.abs() > 1e6)
            })
        {
            return Err("Invalid native arc data");
        }
        if a.ends.is_some_and(|(_, [p, _, r])| len(sub(p, r)) <= tol) {
            return Err("Collapsed native arc chord");
        }
        a.axis = unit(a.axis)?;
        if remaining.insert(a.source, a).is_some() {
            return Err("Repeated source edge");
        }
    }
    let mut out = Partition::default();
    while let Some((_, first)) = remaining.pop_first() {
        let mut group = vec![first];
        let mut at = 0;
        while at < group.len() {
            let a = group[at];
            remaining.retain(|_, b| {
                if compatible(a, *b, tol) {
                    group.push(*b);
                    false
                } else {
                    true
                }
            });
            at += 1;
        }
        // No internal cut is possible when every interval has the same
        // unordered ends (including all-full-circle components). Preserve
        // the original whole-curve comparison for these components.
        let labels = |c: &Circle| {
            c.ends.map(|(mut ids, _)| {
                ids.sort_unstable();
                ids
            })
        };
        if cuts_only && group.iter().all(|c| labels(c) == labels(&first)) {
            continue;
        }
        let base = Frame::new(first.axis)?;
        let precision = tol / 32.;
        let max_r = group.iter().map(|a| a.radius).fold(0., f64::max);
        let mut drift = 0f64;
        let mut normalized = vec![];
        for (i, &a) in group.iter().enumerate() {
            if !group[..i].iter().all(|&b| compatible(a, b, tol)) {
                return Err("Non-transitive support match");
            }
            let frame = base.transfer(a.axis)?;
            for prev in &group[..i] {
                drift = drift.max(max_r * frame.drift(out.frames[&prev.source]));
            }
            let trim = frame.recover(a, precision)?;
            out.frames.insert(a.source, frame);
            out.trims.insert(a.source, trim);
            normalized.push(trim);
        }
        let room = tol - drift - 2. * precision;
        if room <= 0. {
            return Err("Arc normals exhaust positional budget");
        }
        // Never silently separate trims that appeared coincident before
        // allowance for angular drift and floating-point reconstruction.
        let split = arcs::split(&normalized, room)?;
        if split != arcs::split(&normalized, tol)? {
            return Err("Marginal circular overlap");
        }
        out.split.per_source.extend(split.per_source);
        out.split.pairs.extend(split.pairs);
        out.split.unpaired.extend(split.unpaired);
    }
    if out.split.per_source.values().map(Vec::len).sum::<usize>() > 512 {
        return Err("Too many circular pieces");
    }
    out.split.pairs.sort_unstable();
    out.split.unpaired.sort_unstable();
    validate_vertices(input, &out, tol)?;
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    const T: f64 = 1e-5;
    fn project(input: &[Circle], tol: f64) -> Checked<Partition> {
        super::project(input, tol, false)
    }
    fn circle(axis: Point) -> Circle {
        Circle {
            source: 1,
            owner: 1,
            center: [0.1, -7.2, 18.],
            axis,
            radius: 6.,
            length: 6. * TAU,
            ends: None,
        }
    }
    #[test]
    fn reverse_axis_and_cross_zero() -> Checked<()> {
        for axis in [[1., 2., 3.], [0., 0., -1.], [1., -1., 0.]] {
            let c = circle(axis);
            let f = Frame::new(c.axis)?;
            let pt = |theta| f.point(c.center, c.radius, theta);
            let p = 2. * PI / 3.;
            let arc = Circle {
                source: 2,
                owner: 2,
                axis: scale(c.axis, -1.),
                length: p * c.radius,
                ends: Some(([2, 1], [pt(p / 2.), pt(0.), pt(-p / 2.)])),
                ..c
            };
            let major = Circle {
                source: 3,
                owner: 3,
                length: (TAU - p) * c.radius,
                ends: Some(([2, 1], [pt(p / 2.), pt(PI), pt(-p / 2.)])),
                ..c
            };
            let v = project(&[arc, c, major], T)?;
            assert_eq!(v.split.pairs.len(), 2);
            assert!(v.split.unpaired.is_empty());
            assert_eq!(v.split.per_source[&1].len(), 2);
            let t = v.trims[&3];
            assert!((t.sweep_rad - 4. * PI / 3.).abs() < 1e-12);
            let fake = Circle {
                length: p * c.radius,
                ..major
            };
            assert!(project(&[fake, c, arc], T).is_err());
        }
        Ok(())
    }
    #[test]
    fn distinguish_perpendicular_and_nearly_parallel_circles() -> Checked<()> {
        let c = circle([0., 0., 1.]);
        let other = |axis| Circle {
            source: 2,
            owner: 2,
            axis,
            ..c
        };
        assert_eq!(
            project(&[c, other([0., 1., 0.])], T)?.split.unpaired.len(),
            2
        );
        assert_eq!(
            project(&[c, other([0., 1e-8, 1.])], T)?.split.pairs.len(),
            1
        );
        assert_eq!(
            project(&[c, other([0., 1e-6, 1.])], T)?.split.pairs.len(),
            1
        );
        assert!(project(&[c, other([0., 1.6e-6, 1.])], T).is_err());
        Ok(())
    }
    #[test]
    fn stable_full_circle_pieces_after_axis_reversal() -> Checked<()> {
        for axis in [[0., 0., 1.], [1., -1., 0.], [-1., -1., 1.], [2., 5., 1.]] {
            let c = circle(axis);
            let f = Frame::new(axis)?;
            let points = [0., PI / 2., PI].map(|t| f.point(c.center, c.radius, t));
            let half = Circle {
                source: 2,
                owner: 2,
                length: PI * c.radius,
                ends: Some(([1, 2], points)),
                ..c
            };
            let flipped = Circle {
                axis: scale(axis, -1.),
                ..c
            };
            let a = project(&[c, half], T)?;
            let b = project(&[half, flipped], T)?;
            assert_eq!(a.split, b.split);
            assert_eq!(a.split.pairs[0][0].part, 1);
            assert_eq!(a.split.unpaired[0].part, 2);
        }
        Ok(())
    }
    #[test]
    fn symmetric_tilts_share_a_single_angular_budget() -> Checked<()> {
        let c = Circle {
            center: [0.; 3],
            radius: 10.,
            length: 10. * TAU,
            ..circle([0., 0., 1.])
        };
        let half = |owner, angle: f64, side: f64| {
            let (s, k) = angle.sin_cos();
            Circle {
                owner,
                axis: [0., -s, k],
                length: 10. * PI,
                ends: Some((
                    [1, 2],
                    [
                        [10., 0., 0.],
                        [0., side * 10. * k, side * 10. * s],
                        [-10., 0., 0.],
                    ],
                )),
                ..c
            }
        };
        let a = half(2, 3e-7, 1.);
        let b = half(3, -3e-7, -1.);
        for mut input in [[a, b, c], [b, c, a], [c, a, b]] {
            for (i, t) in input.iter_mut().enumerate() {
                t.source = i as i32 + 1;
            }
            let p = project(&input, T)?;
            assert_eq!(p.split.pairs.len(), 2);
            assert!(p.split.unpaired.is_empty());
        }
        Ok(())
    }
    #[test]
    fn new_circle_cut_must_not_extend_a_tolerance_chain() {
        let c = Circle {
            source: 3,
            owner: 3,
            center: [0., 0., 0.9 * T],
            radius: 10.,
            length: 10. * TAU,
            ..circle([0., 0., 1.])
        };
        let mid = 5. * 2f64.sqrt();
        let z = -0.9 * T;
        let a = Circle {
            source: 1,
            owner: 1,
            center: [0.; 3],
            length: 5. * PI,
            ends: Some(([1, 2], [[10., 0., 0.], [mid, mid, 0.], [0., 10., 0.]])),
            ..c
        };
        let b = Circle {
            source: 2,
            owner: 2,
            center: [20., 0., z],
            ends: Some(([1, 3], [[10., 0., z], [20. - mid, -mid, z], [20., -10., z]])),
            ..a
        };
        assert!(project(&[a, b], T).is_ok());
        assert!(project(&[a, c], T).is_ok());
        assert_eq!(
            project(&[a, b, c], T).err(),
            Some("Ambiguous projected arc vertex")
        );
    }
    #[test]
    fn raw_chord_cannot_collapse_before_reprojection() {
        let r = 1.25 * T;
        let theta = 2. * (1.01 * T / (2. * r)).asin();
        let p = |s: f64, r: f64| [r * s.cos(), r * s.sin(), 0.];
        let ends = [p(0., 0.98 * r), p(theta / 2., r), p(theta, 0.98 * r)];
        let a = Circle {
            center: [0.; 3],
            length: r * theta,
            radius: r,
            ends: Some(([1, 2], ends)),
            ..circle([0., 0., 1.])
        };
        assert_eq!(project(&[a], T).err(), Some("Collapsed native arc chord"));
    }
    #[test]
    fn different_supports_must_agree_on_shared_vertices() {
        let c = Circle {
            center: [0.; 3],
            radius: 1.,
            length: PI,
            ends: Some(([1, 2], [[1., 0., 0.], [0., 1., 0.], [-1., 0., 0.]])),
            ..circle([0., 0., 1.])
        };
        let mut b = Circle {
            axis: [0., 1., 0.],
            source: 2,
            owner: 2,
            ends: Some(([1, 2], [[1., 0., 0.], [0., 0., 1.], [-1., 0., 0.]])),
            ..c
        };
        assert!(project(&[b, c], T).is_ok());
        b.ends.as_mut().unwrap().0 = [1, 3];
        assert_eq!(
            project(&[b, c], T).err(),
            Some("Ambiguous projected arc vertex")
        );
        b.ends.as_mut().unwrap().0 = [2, 1];
        assert_eq!(
            project(&[b, c], T).err(),
            Some("Ambiguous projected arc vertex")
        );
    }
    #[test]
    fn rejects_nonfinite_and_missing_endpoint_cases() {
        let c = circle([0., 0., 1.]);
        for bad in [
            Circle {
                length: f64::NAN,
                ..c
            },
            Circle { axis: [0.; 3], ..c },
            Circle { length: 18., ..c },
            Circle { radius: 0., ..c },
        ] {
            assert!(project(&[bad], T).is_err());
        }
    }
}
