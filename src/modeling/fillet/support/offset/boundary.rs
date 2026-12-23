//! The continuation of a trimmed surface can have different derivatives
//! outside the trim. Solve on the actual boundary instead of extending it.
//! A boundary point X fixes the center C=X+d*N. The second support gives
//! one scalar equation along the trim. A second scalar solve then locates
//! C in a normal section of the selected edge inside the measured bracket.
use super::*;
use solve::Contact;
use surface::Foot;

pub(super) struct Crossing {
    pub side: usize,
    pub key: i32,
    pub parameter: f64,
    pub fraction: f64,
    pub center: P3,
    pub points: [P3; 2],
    pub residual: f64,
    pub within: bool,
}

fn seed(samples: &[P3], target: P3) -> Result<f64> {
    let mut best = None;
    for (i, segment) in samples.windows(2).enumerate() {
        let v = sub(segment[1], segment[0]);
        let l2 = dot(v, v);
        if l2 <= 1e-20 {
            continue;
        }
        let t = (dot(sub(target, segment[0]), v) / l2).clamp(0., 1.);
        let err = distance(target, add(segment[0], mul(v, t)));
        if best.is_none_or(|(e, _)| err < e) {
            best = Some((err, (i as f64 + t) / (samples.len() - 1) as f64))
        }
    }
    Ok(best.context("Degenerate trim edge")?.1)
}

fn solve_trim(mut t: f64, mut value: impl FnMut(f64) -> Result<f64>) -> Result<f64> {
    for _ in 0..12 {
        let y = value(t)?;
        let h = if t < 0.5 { 1e-6 } else { -1e-6 };
        let slope = (value(t + h)? - y) / h;
        ensure!(
            slope.is_finite() && slope.abs() > 1e-8,
            "Singular boundary contact"
        );
        if y.abs() < 1e-8 {
            return Ok(t);
        }
        let next = t - y / slope;
        ensure!(
            (-1e-10..=1. + 1e-10).contains(&next) && (next - t).abs() < 0.25,
            "Boundary contact left trim edge"
        );
        t = next.clamp(0., 1.);
    }
    bail!("Boundary contact did not converge")
}

fn section([mut a, mut b]: P2, mut value: impl FnMut(f64) -> Result<f64>) -> Result<f64> {
    let mut x = value(a)?;
    let mut y = value(b)?;
    ensure!(
        x.is_finite() && y.is_finite() && (x - y).abs() > 1e-9,
        "Ambiguous normal section"
    );
    for _ in 0..32 {
        if x.abs() < 1e-8 {
            return Ok(a);
        }
        if y.abs() < 1e-8 {
            return Ok(b);
        }
        ensure!(
            x.signum() != y.signum(),
            "Boundary contact outside station bracket"
        );
        let f = a + (b - a) * (x / (x - y)).clamp(0.1, 0.9);
        let z = value(f)?;
        if z.signum() == x.signum() {
            a = f;
            x = z
        } else {
            b = f;
            y = z
        }
    }
    bail!("Normal section did not converge")
}

impl Edge<'_> {
    fn trim_edge(&self, side: usize, p: P3) -> Result<Obj> {
        let surface = &self.sides[side];
        let nearest = surface.nearest(p)?;
        let point = surface
            .geo
            .make("CreatePoint", nearest.map(|v| (v / 10.).into()).to_vec())?;
        let edges = surface.face.obj("Edges")?;
        let n = edges.int("Count")?;
        ensure!((1..=512).contains(&n), "No bounded trim search");
        let mut found = None;
        for j in 1..=n {
            ensure!(Instant::now() < self.deadline, "Support scan time limit");
            let e = edges.item(j)?;
            if e.int("GeometryType")? == 5121 {
                // Imported cones may expose a zero-length edge with no
                // evaluator at the apex. Do not ignore other unknown edges.
                let a = xyz(&e.obj("StartVertex")?.obj("Point")?)?;
                let b = xyz(&e.obj("StopVertex")?.obj("Point")?)?;
                if distance(a, b) < TOL && surface.is_apex(a) && distance(nearest, a) > 1e-4 {
                    continue;
                }
            }
            let q = xyz(&e.make("GetClosestPointTo", vec![point.as_arg()])?)?;
            // Face and edge closest-point queries can disagree by
            // several nanometres on imported trims. Only widen candidate
            // discovery. Tangency and both face checks below still use TOL.
            if distance(nearest, q) < 1e-4 {
                ensure!(found.is_none(), "Ambiguous boundary at a vertex");
                found = Some(e);
            }
        }
        found.context("Nearest point is not on a unique trim")
    }

    fn on_trim(&self, side: usize, bracket: P2, ends: [Contact; 2], d: f64) -> Result<Crossing> {
        let [inside, outside] = ends;
        let edge = self.trim_edge(side, outside.feet[side].point)?;
        let eval = edge.obj("Evaluator")?;
        let [a, b] = eval.out_numbers::<2>("GetParamExtents")?;
        ensure!(a < b, "Invalid boundary interval");
        let start = seed(&eval.edge_samples(16)?, outside.feet[side].point)?;
        let at = |t: f64| -> Result<(P3, [Foot; 2], f64)> {
            ensure!(Instant::now() < self.deadline, "Support scan time limit");
            let p = eval.curve_value(a + t * (b - a), false)?;
            let n = self.sides[side].on_edge(p)?;
            let c = add(p, mul(n, d));
            let other = self.sides[1 - side].project(c)?;
            let err = dot(sub(c, other.point), other.normal) - d;
            let mut pair = [other; 2];
            pair[side] = Foot {
                point: p,
                normal: n,
                carrier: None,
            };
            Ok((c, pair, err))
        };
        let parameter = solve_trim(start, |t| Ok(at(t)?.2))?;
        let (center, feet, _) = at(parameter)?;
        let frame = |f: f64| -> Result<(P3, P3)> {
            ensure!(Instant::now() < self.deadline, "Support scan time limit");
            let [lo, hi] = self.range;
            let t = lo + f * (hi - lo);
            Ok((
                self.eval.curve_value(t, false)?,
                unit(self.eval.curve_value(t, true)?)?,
            ))
        };
        let plane = |f: f64| -> Result<f64> {
            let (p, t) = frame(f)?;
            Ok(dot(sub(center, p), t))
        };
        // The trimmed face's own modeling tolerance may accept points
        // slightly beyond its edge. Search one width toward the inside
        // only when that witness lies close to this very same trim.
        let (fraction, within) = match section(bracket, plane) {
            Ok(f) => (f, true),
            Err(error) => {
                let p = inside.feet[side].point;
                let arg = self.sides[side]
                    .geo
                    .make("CreatePoint", p.map(|x| (x / 10.).into()).to_vec())?;
                let q = xyz(&edge.make("GetClosestPointTo", vec![arg.as_arg()])?)?;
                if distance(q, p) > 1e-4 {
                    return Err(error);
                }
                let lo = (2. * bracket[0] - bracket[1]).clamp(0., 1.);
                (section([lo, bracket[0]], plane)?, false)
            }
        };
        let station = self.station(fraction)?;
        if !within {
            let check = station.solve(d, &self.sides, self.deadline)?;
            ensure!(
                distance(check.center, center) < 5. * TOL
                    && check
                        .feet
                        .iter()
                        .zip(feet)
                        .all(|(a, b)| distance(a.point, b.point) < 5. * TOL),
                "Boundary outside bracket disagrees with direct contact"
            );
        }
        let orient = |ns: [P3; 2]| dot(ns[0], cross(ns[1], station.t));
        let det = orient(feet.map(|w| w.normal));
        ensure!(
            det.abs() > EPS && det * orient(station.normals) > 0.,
            "Reversed boundary contact"
        );
        let mut residual = plane(fraction)?.abs();
        for (i, foot) in feet.iter().enumerate() {
            let err = norm(sub(sub(center, foot.point), mul(foot.normal, d)));
            residual = residual.max(err).max(self.sides[i].error(foot.point)?);
            for end in ends {
                ensure!(
                    dot(foot.normal, end.feet[i].normal) > 0.5
                        && distance(center, end.center)
                            <= 2. * distance(inside.center, outside.center) + 5. * TOL,
                    "Boundary contact on another branch"
                );
            }
        }
        ensure!(residual < TOL, "Boundary contact failed trimmed face check");
        Ok(Crossing {
            side,
            key: edge.int("TransientKey")?,
            parameter,
            fraction,
            center,
            points: feet.map(|q| q.point),
            residual,
            within,
        })
    }

    pub(super) fn crossing(&self, bracket: P2, ends: [Contact; 2], d: f64) -> Result<Crossing> {
        let side = match ends[1].trim.map(|v| v >= TOL) {
            [true, false] => 0,
            [false, true] => 1,
            [true, true] => bail!("Both trim boundaries crossed"),
            _ => bail!("Missing outside witness"),
        };
        self.on_trim(side, bracket, ends, d)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seed_includes_endpoints_and_skips_zero_chords() {
        let edge = [[1., 0., 0.], [1., 0., 0.], [1., 2., 0.]];
        assert_eq!(seed(&edge, [1., 1., 3.]).unwrap(), 0.75);
        assert_eq!(seed(&edge, [0., 3., 1.]).unwrap(), 1.);
        assert!(seed(&edge[..2], [0.; 3]).is_err());
    }

    #[test]
    fn trim_root_must_be_on_a_regular_bounded_curve() {
        let root = solve_trim(0.7, |t| Ok(t * t - 0.25)).unwrap();
        assert!((root - 0.5).abs() < 1e-8);
        assert!(solve_trim(0.9, |t| Ok(t - 1.02)).is_err());
        assert!(solve_trim(0.2, |_| Ok(0.)).is_err());
        assert!(solve_trim(0.2, |_| Ok(f64::NAN)).is_err());
        assert_eq!(solve_trim(1., |t| Ok(t - 1.)).unwrap(), 1.);
    }

    #[test]
    fn section_handles_reversal_and_rejects_external_or_ambiguous_roots() {
        for bracket in [[0.01, 0.5], [0.5, 0.01]] {
            let t = section(bracket, |f| Ok(4. * f * f - 0.25)).unwrap();
            assert!((t - 0.25).abs() < 1e-8);
            assert!(section(bracket, |f| Ok(f - 0.75)).is_err());
            assert!(section(bracket, |_| Ok(0.)).is_err());
            assert!(section(bracket, |_| Ok(f64::NAN)).is_err());
        }
    }
}
