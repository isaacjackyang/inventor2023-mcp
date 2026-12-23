//! Advance intersecting offsets from the original edge, constrained to
//! the plane normal to its tangent. Reject a branch reversal at a fold.
use super::*;
use surface::Foot;

#[derive(Clone, Copy)]
pub(super) struct Station {
    pub p: P3,
    pub t: P3,
    pub normals: [P3; 2],
}
#[derive(Clone, Copy)]
pub(super) struct Contact {
    pub center: P3,
    pub feet: [Foot; 2],
    pub error: f64,
    pub trim: P2,
    pub edge_seeded: bool,
}
impl Contact {
    pub fn valid(self) -> bool {
        self.trim.into_iter().all(|e| e < TOL)
    }
}
fn step([u, v]: [P3; 2], t: P3, [a, b]: P2, orientation: f64) -> Result<P3> {
    let det = dot(u, cross(v, t));
    ensure!(
        det.abs() > EPS && det * orientation > 0.,
        "Singular or reversed offset branch"
    );
    Ok(mul(sub(mul(cross(v, t), a), mul(cross(u, t), b)), 1. / det))
}
impl Station {
    fn sense(self) -> f64 {
        dot(self.normals[0], cross(self.normals[1], self.t))
    }
    fn speed(self) -> Result<P3> {
        step(self.normals, self.t, [1.; 2], self.sense())
    }
    pub fn branch(self, sides: &[Side; 2]) -> Result<f64> {
        let v = self.speed()?;
        let trial = 1e-4 / norm(v);
        // A wrong sign can converge on the same untrimmed carriers.
        // Both contacts must lie on the material at the small trial.
        // Some imported trims accept both trial points inside the native
        // tolerance. Increase the probe only for that ambiguity. A missing
        // branch instead gets a smaller probe, never the opposite sign.
        let mut scale = 1.;
        for _ in 0..3 {
            let mut matches = [false; 2];
            for (k, s) in [-1., 1.].into_iter().enumerate() {
                let d = s * trial * scale;
                let c = add(self.p, mul(v, d));
                let a = sides[0].error(sub(c, mul(self.normals[0], d)))?;
                let b = sides[1].error(sub(c, mul(self.normals[1], d)))?;
                matches[k] = a.max(b) < TOL;
            }
            match matches {
                [true, false] => return Ok(-1.),
                [false, true] => return Ok(1.),
                [true, true] if scale >= 1. => scale *= 4.,
                [false, false] if scale <= 1. => scale *= 0.25,
                _ => break,
            }
        }
        bail!("No unique material side at trial offset")
    }
    fn correct(
        self,
        mut c: P3,
        d: f64,
        project: &impl Fn(P3) -> Result<[Foot; 2]>,
    ) -> Result<Contact> {
        for _ in 0..12 {
            let feet = project(c)?;
            let normals = feet.map(|q| q.normal);
            let residual = feet.map(|q| sub(sub(c, q.point), mul(q.normal, d)));
            let error = norm(residual[0]).max(norm(residual[1]));
            let delta = step(
                normals,
                self.t,
                [0, 1].map(|i| dot(residual[i], normals[i])),
                self.sense(),
            )?;
            if error < TOL {
                ensure!(
                    dot(sub(c, self.p), self.t).abs() < TOL,
                    "Normal section drift"
                );
                return Ok(Contact {
                    center: c,
                    feet,
                    error,
                    trim: [0.; 2],
                    edge_seeded: false,
                });
            }
            ensure!(
                norm(delta) > 1e-10,
                "Offset stalled at a trim or singularity"
            );
            ensure!(norm(delta) < 100. * d.abs(), "Offset step too large");
            c = sub(c, delta);
        }
        bail!("Offset did not converge")
    }
    fn trace(
        self,
        d: f64,
        adaptive: bool,
        project: impl Fn(P3) -> Result<[Foot; 2]>,
    ) -> Result<Contact> {
        let mut speed = self.speed()?;
        let mut c = self.p;
        let mut last = 0.;
        let mut previous = self.normals;
        let mut retries = 0;
        // Near opposing normals the initial center velocity can exceed
        // 100 times the radial velocity. Start within a micron of the edge,
        // then grow the offset geometrically before the regular stations.
        let mut fraction = 0.1f64;
        if norm(speed) > 5. {
            fraction = fraction.min(0.001 / (d.abs() * norm(speed)));
        }
        for _ in 0..64 {
            let f = fraction;
            let h = f * d;
            let predict = add(c, mul(speed, h - last));
            let advance = || -> Result<(Contact, P3)> {
                let q = self.correct(predict, h, &project)?;
                let normals = q.feet.map(|p| p.normal);
                let next = step(normals, self.t, [1.; 2], self.sense())?;
                ensure!(dot(next, speed) > 0., "Abrupt change of offset direction");
                if adaptive {
                    // A distant sheet can satisfy the two tangency equations.
                    // Follow the original branch by limiting predictor error
                    // and rotation of each normal at every accepted step.
                    ensure!(
                        distance(q.center, predict) <= norm(speed) * (h - last).abs() + 2. * TOL
                            && norm(next) <= 3. * norm(speed)
                            && normals
                                .into_iter()
                                .zip(previous)
                                .all(|(a, b)| dot(a, b) > 0.5),
                        "Carrier contact left local offset branch"
                    );
                }
                Ok((q, next))
            };
            let (q, next) = match advance() {
                Ok(value) => value,
                Err(_) if adaptive && retries < 6 && (h - last).abs() > 10. * TOL => {
                    retries += 1;
                    fraction = (last / d).midpoint(f);
                    continue;
                }
                Err(e) => return Err(e),
            };
            previous = q.feet.map(|p| p.normal);
            if f == 1. {
                return Ok(q);
            }
            fraction = if f < 0.1 {
                (2. * f).min(0.1)
            } else if f < 0.5 {
                0.5
            } else {
                1.
            };
            last = h;
            speed = next;
            c = q.center;
        }
        bail!("Offset continuation budget exceeded")
    }
    pub(super) fn anchored(self, d: f64, sides: &[Side; 2], deadline: Instant) -> Result<Contact> {
        let a = sides[0].edge_seed(self.p, self.normals[0])?;
        let b = sides[1].edge_seed(self.p, self.normals[1])?;
        let mut q = self.trace(d, true, |c| {
            ensure!(Instant::now() < deadline, "Support scan time limit");
            Ok([
                sides[0].project_seeded(c, a)?,
                sides[1].project_seeded(c, b)?,
            ])
        })?;
        q.edge_seeded = true;
        q.trim = [
            sides[0].error(q.feet[0].point)?,
            sides[1].error(q.feet[1].point)?,
        ];
        Ok(q)
    }
    pub fn solve(self, d: f64, sides: &[Side; 2], deadline: Instant) -> Result<Contact> {
        self.solve_with_retry(d, sides, deadline, true)
    }
    pub fn solve_with_retry(
        self,
        d: f64,
        sides: &[Side; 2],
        deadline: Instant,
        retry: bool,
    ) -> Result<Contact> {
        let spline = sides.iter().any(Side::is_spline);
        let direct = self.trace(d, spline, |c| {
            ensure!(Instant::now() < deadline, "Support scan time limit");
            Ok([sides[0].project(c)?, sides[1].project(c)?])
        });
        let mut q = match direct {
            Ok(contact) => contact,
            Err(first) if retry && spline && Instant::now() < deadline => {
                return self.anchored(d, sides, deadline).with_context(|| {
                    format!("Initial projection failed ({first:#}), edge-seeded retry failed")
                });
            }
            Err(e) => return Err(e),
        };
        q.trim = [
            sides[0].error(q.feet[0].point)?,
            sides[1].error(q.feet[1].point)?,
        ];
        Ok(q)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const X: P3 = [1., 0., 0.];
    const Y: P3 = [0., 1., 0.];
    const Z: P3 = [0., 0., 1.];
    #[test]
    fn offset_intersection_and_reversal() {
        for angle in 1..180 {
            let (s, c) = (angle as f64).to_radians().sin_cos();
            let v = [c, s, 0.];
            let result = step([X, v], Z, [0.4, -0.2], s).unwrap();
            assert!((dot(result, X) - 0.4).abs() < 1e-9);
            assert!((dot(result, v) + 0.2).abs() < 1e-9);
            assert_eq!(result[2], 0.);
            assert!(step([X, v], Z, [0.4, -0.2], -s).is_err());
        }
        assert!(step([X, X], Z, [1.; 2], 1.).is_err())
    }
    #[test]
    fn offset_ball_and_plane_match_independent_radius() {
        let s = Station {
            p: mul(X, 10.),
            t: Z,
            normals: [X, Y],
        };
        let project = |c| -> Result<[Foot; 2]> {
            let n = unit(c)?;
            Ok([
                Foot {
                    carrier: None,
                    normal: n,
                    point: mul(n, 10.),
                },
                Foot {
                    carrier: None,
                    normal: Y,
                    point: sub(c, mul(Y, dot(c, Y))),
                },
            ])
        };
        for d in [-4., -1., 0.25, 5.] {
            let q = s.trace(d, true, project).unwrap();
            let x = (100. + 20. * d).sqrt();
            assert!(distance(q.center, [x, d, 0.]) < 2e-6);
            assert!((norm(q.feet[0].point) - 10.).abs() < TOL)
        }
        assert!(s.trace(-5.1, true, project).is_err())
    }
    #[test]
    fn almost_opposed_planes_start_with_a_short_step() {
        use std::cell::Cell;
        let (sin, cos) = (179.6f64.to_radians()).sin_cos();
        let v = [cos, sin, 0.];
        let st = Station {
            p: [0.; 3],
            t: Z,
            normals: [X, v],
        };
        let first = Cell::new(None);
        let q = st
            .trace(0.1, false, |c| {
                if first.get().is_none() {
                    first.set(Some(norm(c)))
                }
                Ok([X, v].map(|normal| Foot {
                    carrier: None,
                    normal,
                    point: sub(c, mul(normal, dot(c, normal))),
                }))
            })
            .unwrap();
        assert!(first.get().unwrap() <= 0.001000001);
        assert!((dot(q.center, v) - 0.1).abs() < 1e-9 && (q.center[0] - 0.1).abs() < 1e-9)
    }
    #[test]
    fn reject_jump_to_remote_parallel_sheet() {
        let st = Station {
            p: [0.; 3],
            t: Z,
            normals: [X, Y],
        };
        let remote = |c: P3| {
            let origin = if c[0] > 0.07 { 3. } else { 0. };
            Ok([
                Foot {
                    point: [origin, c[1], 0.],
                    normal: X,
                    carrier: None,
                },
                Foot {
                    point: [c[0], 0., 0.],
                    normal: Y,
                    carrier: None,
                },
            ])
        };
        assert!(st.trace(0.1, true, remote).is_err());
        assert!(st.trace(0.05, true, remote).is_ok())
    }
    #[test]
    fn clamped_projection_cannot_pass_on_signed_distance_alone() {
        let s = Station {
            p: [0.; 3],
            t: Z,
            normals: [X, Y],
        };
        let clamped = |c: P3| {
            Ok([
                Foot {
                    carrier: None,
                    normal: X,
                    point: [0., c[1].min(0.25), 0.],
                },
                Foot {
                    carrier: None,
                    normal: Y,
                    point: [c[0], 0., 0.],
                },
            ])
        };
        assert!(s.trace(0.1, true, clamped).is_ok());
        assert!(s.trace(1., true, clamped).is_err());
    }
}
