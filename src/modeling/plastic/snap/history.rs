//! Small-displacement, quasi-static contact with multiple fixed arm stations.
//! Unit-load integration gives the complete elastic cross-compliance;
//! no station is solved as an isolated spring.
use super::*;

request!(PadContact {
    /// Distance from the built-in end along the undeformed straight arm, in (0,length_mm].
    station_mm: f64,
    /// True for a pad pressing the top down. False for a pad pressing the bottom up.
    upper: bool,
    /// Coulomb friction coefficient, 0..1.
    friction: f64
});
request!(PadStep {
    /// Absolute inward travel at each station measured from first touch. Negative denotes initial clearance.
    closure_mm:Vec<f64>,
    /// Tangential displacement of each pad in +X since the preceding step, in mm. Initial elastic displacements are zero.
    slide_mm:Vec<f64>
});
request!(ContactHistory {
    /// Young's modulus in MPa.
    youngs_modulus_mpa:f64,
    /// 1..8 distinct stations, indexed in the order supplied.
    pads:Vec<PadContact>,
    /// 1..64 quasi-static increments, each with the same pad order.
    steps:Vec<PadStep>
});

const TOL: f64 = 1e-9;
const LIMIT: usize = 2048;
const SCOPE: &str = "Prescribed flat pads at fixed material stations on the straight arm. Linear Euler-Bernoulli bending with axial extension, small deflections, end tooth unloaded. Incremental Coulomb contact at each step with zero initial elastic displacements. Results do not reconstruct the keeper geometry or certify a continuous stroke, uniqueness, strength or stability.";

impl PadContact {
    fn side(&self) -> f64 {
        if self.upper { 1. } else { -1. }
    }
}

// q = [inward normal force, +X friction force]. Each segment between
// the clamp and station x carries the unit normal moment -s*(x-u),
// tangential moment -s*h and unit axial tension for a tangential force.
#[derive(Clone, Copy)]
struct Compliance {
    nn: f64,
    nt: f64,
    tn: f64,
    tt: f64,
}

impl Compliance {
    fn apply(self, [n, t]: P2) -> P2 {
        [self.nn * n + self.nt * t, self.tn * n + self.tt * t]
    }

    // Exact single block Signorini-Coulomb solve given all other forces.
    // g = cnn*N + cnt*T - closure, residual slip = ctn*N + ctt*T - slide.
    // The positive normal denominator on both slip rays is checked first.
    fn support(self, closure: f64, slide: f64, mu: f64) -> P2 {
        if closure <= 0. {
            return [0., 0.];
        }
        let det = self.nn * self.tt - self.nt * self.tn;
        let n = (closure * self.tt - slide * self.nt) / det;
        let t = (slide * self.nn - closure * self.tn) / det;
        if t.abs() <= mu * n && n >= 0. {
            return [n, t];
        }
        let ratio = mu * t.signum();
        let normal = closure / (self.nn + ratio * self.nt);
        [normal, ratio * normal]
    }
}

struct Beam<'a> {
    pads: &'a [PadContact],
    matrix: Vec<Vec<Compliance>>,
    ei: f64,
    ea: f64,
    h: f64,
}
impl<'a> Beam<'a> {
    fn new(pair: &Pair, request: &'a ContactHistory) -> Result<Self> {
        let pads = &request.pads;
        let modulus = request.youngs_modulus_mpa;
        ensure!(
            (1..=8).contains(&pads.len())
                && (1..=64).contains(&request.steps.len())
                && (1e-6..=1e9).contains(&modulus),
            "Expected 1..8 contacts, 1..64 steps and a positive modulus in 1e-6..1e9 MPa"
        );
        let ea = modulus * pair.width * pair.arm;
        let ei = ea * pair.arm.powi(2) / 12.;
        let h = pair.arm * 0.5;
        for (i, p) in pads.iter().enumerate() {
            ensure!(
                p.station_mm > 0.
                    && p.station_mm <= pair.length
                    && (0.0..=1.).contains(&p.friction)
                    && pads[..i]
                        .iter()
                        .all(|q| (p.station_mm - q.station_mm).abs() > 1e-6),
                "Use distinct arm stations within the free length and friction in 0..1"
            );
        }
        for step in &request.steps {
            ensure!(
                step.closure_mm.len() == pads.len()
                    && step.slide_mm.len() == pads.len()
                    && step
                        .closure_mm
                        .iter()
                        .chain(&step.slide_mm)
                        .all(|v| v.abs() <= 100000.),
                "Expected one closure and slide per station within +/-100000 mm"
            );
        }
        let mut matrix = Vec::new();
        for (i, a) in pads.iter().enumerate() {
            let mut row = Vec::new();
            for b in pads {
                let (x, y) = (a.station_mm, b.station_mm);
                let z = x.min(y);
                let k = a.side() * b.side() * z / ei;
                row.push(Compliance {
                    nn: k * z * (3. * x.max(y) - z) / 6.,
                    nt: k * h * (x - z / 2.),
                    tn: k * h * (y - z / 2.),
                    tt: k * h * h + z / ea,
                });
            }
            let c = row[i];
            ensure!(
                c.nn > a.friction * c.nt.abs() && c.nn * c.tt > c.nt * c.tn,
                "Contact too close to clamp for this sliding model"
            );
            matrix.push(row);
        }
        Ok(Self {
            pads,
            matrix,
            ei,
            ea,
            h,
        })
    }

    fn deflections(&self, q: &[P2]) -> Vec<P2> {
        self.matrix
            .iter()
            .map(|row| {
                let mut sum = [0., 0.];
                for (block, &forces) in row.iter().zip(q) {
                    let [y, x] = block.apply(forces);
                    sum[0] += y;
                    sum[1] += x;
                }
                sum
            })
            .collect()
    }

    fn increment(&self, step: &PadStep, q: &mut [P2], prior: &[P2]) -> Option<Value> {
        let reference = prior
            .iter()
            .zip(&step.slide_mm)
            .map(|(v, &dx)| v[1] + dx)
            .collect::<Vec<_>>();
        for iteration in 1..=LIMIT {
            for (i, row) in self.matrix.iter().enumerate() {
                let mut target = [step.closure_mm[i], reference[i]];
                for (j, (c, &forces)) in row.iter().zip(q.iter()).enumerate() {
                    if i != j {
                        let [y, x] = c.apply(forces);
                        target[0] -= y;
                        target[1] -= x;
                    }
                }
                q[i] = row[i].support(target[0], target[1], self.pads[i].friction);
            }
            // Independent simultaneous check, including contact opening,
            // static cones, and the direction of slip on both friction rays.
            let u = self.deflections(q);
            let mut error = 0.0_f64;
            for (i, p) in self.pads.iter().enumerate() {
                let [n, t] = q[i];
                let [v, x] = u[i];
                if ![n, t, x, v].iter().all(|a| a.is_finite()) || n < 0. || t.abs() > p.friction * n
                {
                    return None;
                }
                let gap = v - step.closure_mm[i];
                let slip = x - reference[i];
                error = error.max(if n > 0. { gap.abs() } else { (-gap).max(0.) });
                if n > 0. && p.friction > 0. {
                    let mismatch = if t.abs() < p.friction * n {
                        slip.abs()
                    } else {
                        (slip * t.signum()).max(0.)
                    };
                    error = error.max(mismatch);
                }
            }
            if error > TOL {
                continue;
            }
            return Some(self.report(step, q, &u, &reference, error, iteration));
        }
        None
    }

    fn report(
        &self,
        step: &PadStep,
        q: &[P2],
        u: &[P2],
        reference: &[f64],
        error: f64,
        iteration: usize,
    ) -> Value {
        let mut pads = Vec::new();
        let mut force = [0., 0.];
        let mut moment = 0.;
        let mut energy = 0.;
        let mut dissipation = 0.;
        let mut slope = 0.;
        let mut strain = 0.;
        let mut active = 0;
        for (i, p) in self.pads.iter().enumerate() {
            let [n, t] = q[i];
            let [v, x] = u[i];
            let s = p.side();
            let slip = x - reference[i];
            let gap = v - step.closure_mm[i];
            let state = if n == 0. {
                if gap > TOL { "open" } else { "touch" }
            } else if slip.abs() <= TOL {
                "stick"
            } else if slip > 0. {
                "slide_positive"
            } else {
                "slide_negative"
            };
            active += usize::from(n > 0.);
            slope +=
                (n * p.station_mm * p.station_mm / 2. + t.abs() * self.h * p.station_mm) / self.ei;
            strain += t.abs() / self.ea;
            force[0] += t;
            force[1] -= s * n;
            moment -= s * (p.station_mm * n + self.h * t);
            energy += 0.5 * (n * v + t * x);
            let loss = if slip.abs() <= TOL {
                0.
            } else {
                (-slip * t).max(0.)
            };
            dissipation += loss;
            pads.push(
                json!({"station_mm":p.station_mm,"upper":p.upper,"state":state,
                "normal_n":n,"friction_x_n":t,"gap_mm":gap,"inward_mm":v,
                "axial_mm":x,"slip_increment_mm":slip,"friction_loss_n_mm":loss}),
            );
        }
        if slope > 0.15 || strain > 0.01 {
            return json!({"status":"unresolved","reason":"outside_small_deflection_model"});
        }
        json!({"status":"equilibrated","iterations":iteration,"max_residual_mm":error,
            "contacts":pads,"loaded_contacts":active,"force_on_arm_n":force,
            "clamp_reaction_n":[-force[0],-force[1]],"clamp_moment_n_mm":-moment,
            "stored_energy_n_mm":energy,"friction_loss_n_mm":dissipation,
            "slope_bound_rad":slope,"axial_strain_bound":strain})
    }
}

pub(super) fn solve(pair: &Pair, request: ContactHistory) -> Result<Value> {
    let beam = Beam::new(pair, &request)?;
    let mut q = vec![[0.; 2]; request.pads.len()];
    let mut results = Vec::new();
    let mut total_loss = 0.;
    for (k, step) in request.steps.iter().enumerate() {
        let previous = beam.deflections(&q);
        let row = beam.increment(step, &mut q, &previous).unwrap_or_else(
            || json!({"status":"unresolved","reason":"coupled_equilibrium_not_converged"}),
        );
        if row["status"] != "equilibrated" {
            return Ok(
                json!({"status":"unresolved","steps":results,"failed_step":k+1,
                "reason":row["reason"],"total_friction_loss_n_mm":null,"scope":SCOPE}),
            );
        }
        total_loss += row["friction_loss_n_mm"]
            .as_f64()
            .context("Missing friction loss")?;
        results.push(row);
    }
    Ok(
        json!({"status":"equilibrated","steps":results,"total_friction_loss_n_mm":total_loss,
        "youngs_modulus_mpa":request.youngs_modulus_mpa,"ei_n_mm2":beam.ei,"ea_n":beam.ea,
        "tolerance_mm":TOL,"scope":SCOPE}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coulomb_block_obeys_both_slip_directions() {
        let c = Compliance {
            nn: 2.,
            nt: 0.5,
            tn: 0.5,
            tt: 1.,
        };
        assert_eq!(c.support(-0.1, 10., 0.25), [0., 0.]);
        assert_eq!(c.support(2., 0.5, 0.25), [1., 0.]);
        for slide in [-3., 3.] {
            let q = c.support(2., slide, 0.25);
            let [v, x] = c.apply(q);
            assert!((v - 2.).abs() < 1e-10);
            assert_eq!(q[1], slide.signum() * q[0] * 0.25);
            assert!(q[1] * (x - slide) < 0.);
        }
    }

    #[test]
    fn two_centred_pad_loads_are_coupled() {
        let pair = Pair {
            arm: 2.,
            width: 6.,
            length: 30.,
            flat: 1.,
            ramp: 4.,
            tooth: 1.,
            depth: 3.,
            gap: 0.2,
            engagement: 0.5,
        };
        let ei = 2000. * 6. * 8. / 12.;
        // Two unit downward loads at 10 and 30 mm.
        let a = (1000. / 3. + 100. * (90. - 10.) / 6.) / ei;
        let b = (9000. + 100. * (90. - 10.) / 6.) / ei;
        let input = ContactHistory {
            pads: vec![
                PadContact {
                    station_mm: 10.,
                    upper: true,
                    friction: 0.,
                },
                PadContact {
                    station_mm: 30.,
                    upper: true,
                    friction: 0.,
                },
            ],
            youngs_modulus_mpa: 2000.,
            steps: vec![PadStep {
                closure_mm: vec![a, b],
                slide_mm: vec![0., 0.],
            }],
        };
        let report = solve(&pair, input).unwrap();
        assert_eq!(report["status"], "equilibrated");
        let first = &report["steps"][0];
        assert_eq!(first["loaded_contacts"], 2);
        for i in [0, 1] {
            assert!((first["contacts"][i]["normal_n"].as_f64().unwrap() - 1.).abs() < 1e-6);
        }
        assert!((first["clamp_moment_n_mm"].as_f64().unwrap() - 40.).abs() < 1e-5);
    }
}
