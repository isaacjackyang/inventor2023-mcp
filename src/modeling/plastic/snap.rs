//! Displacement-controlled cantilever screening for the parametric snap pair.
//! A slender, inextensible, uniform arm bends under a transverse end load at the
//! shoulder. The optional keeper contact problem uses a separate force and
//! end moment solution, independent of all prescribed displacements.
use super::*;
mod contact;
mod history;
mod path;
mod slip;
use contact::UpperContact;
pub use path::{SnapPath, snap_fit_path};

#[derive(Deserialize, Serialize, JsonSchema, Clone, Copy)]
#[serde(deny_unknown_fields)]
pub struct SnapPosition {
    /// Keeper displacement along hook +X from its seated location, 0..100000 mm.
    offset_mm: f64,
    /// Downward displacement of the arm center at the tooth shoulder, 0..60% of free length.
    deflection_mm: f64,
    /// Signed keeper translation in the hook's +Y direction. Omit for zero.
    #[serde(skip_serializing_if = "Option::is_none")]
    lift_mm: Option<f64>,
}
impl SnapPosition {
    fn lift(self) -> f64 {
        self.lift_mm.unwrap_or(0.)
    }
}
request!(SnapCheck {
    /// Either side of a matched snap_fit design.
    design:Plastic,
    /// Independent prescribed positions in the hook frame. Up to 64. Use [] for contact or contact_history alone.
    positions:Vec<SnapPosition>,
    /// Return the XY profile at this 1-based position. Omit for summary only.
    profile_position:Option<usize>,
    /// Separately solve a single upper tooth corner contacting the keeper ceiling.
    /// 2D estimate, frictionless by default or with specified sliding. Does not use prescribed positions as contact data.
    contact:Option<UpperContact>,
    /// Independent multi-pad contact history on the straight arm, with elastic compliance, stick/slip and lift-off. Small-displacement model with user-defined pads, separate from the geometric keeper.
    contact_history:Option<history::ContactHistory>
});

// theta'' = -lambda*cos(theta) with theta(0)=0, theta'(1)=0, arc length scaled by L.
// Integrating once and setting sin(theta)=p*(1-u^2), p=sin(theta_tip),
// removes the square-root singularity at the tip. x is linear in (1-u).
// Integrate in t=1-u using four point Gauss-Legendre quadrature.
fn integrate(p: f64, t: f64, h: f64) -> P2 {
    let (mut arc, mut drop) = (0., 0.);
    for (x, w) in [
        (0.3399810435848563, 0.6521451548625461),
        (0.8611363115940526, 0.34785484513745385),
    ] {
        for k in [-x, x] {
            let u = t + 0.5 * h * (1. + k);
            let s = p * u * (2. - u);
            let v = w / (1. - s * s).sqrt();
            arc += v;
            drop += s * v;
        }
    }
    [arc * h * 0.5, drop * h * 0.5]
}
fn integral(p: f64) -> P2 {
    let mut total = [0., 0.];
    for i in 0..16 {
        let [s, y] = integrate(p, i as f64 / 16., 1. / 16.);
        total[0] += s;
        total[1] += y;
    }
    total
}
fn solve(ratio: f64) -> Result<P2> {
    if ratio == 0. {
        return Ok([0., 1.]);
    }
    let (mut a, mut b) = (0., 0.94);
    for _ in 0..52 {
        let p = (a + b) * 0.5;
        let [s, y] = integral(p);
        if y < ratio * s {
            a = p;
        } else {
            b = p;
        }
    }
    let p = 0.5 * (a + b);
    let [s, y] = integral(p);
    ensure!(
        (y / s - ratio).abs() < 1e-11,
        "No resolved cantilever solution"
    );
    Ok([p, s])
}

fn clip(poly: &[P2], axis: usize, bound: f64, above: bool) -> Vec<P2> {
    let mut out = Vec::with_capacity(poly.len() + 1);
    let inside = |p: P2| {
        if above {
            p[axis] >= bound
        } else {
            p[axis] <= bound
        }
    };
    for (&a, &b) in poly.iter().zip(poly.iter().cycle().skip(1)) {
        if inside(a) {
            out.push(a);
        }
        if inside(a) != inside(b) {
            let t = (bound - a[axis]) / (b[axis] - a[axis]);
            let mut p = [0., 0.];
            p[axis] = bound;
            p[1 - axis] = a[1 - axis] + t * (b[1 - axis] - a[1 - axis]);
            out.push(p);
        }
    }
    out
}
fn area(poly: &[P2]) -> f64 {
    if poly.len() < 3 {
        return 0.;
    }
    let [x, y] = poly[0];
    poly[1..]
        .windows(2)
        .map(|ab| (ab[0][0] - x) * (ab[1][1] - y) - (ab[0][1] - y) * (ab[1][0] - x))
        .sum::<f64>()
        .abs()
        * 0.5
}
struct Contact {
    x: P2,
    window: P2,
    frame: P2,
    bars: P2,
    gaps: P2,
    frame_gap: f64,
}
impl Contact {
    fn add(&mut self, poly: &[P2]) {
        if poly.iter().all(|pt| pt[0] < self.x[0]) || poly.iter().all(|pt| pt[0] > self.x[1]) {
            return;
        }
        let slab = clip(&clip(poly, 0, self.x[0], true), 0, self.x[1], false);
        if slab.is_empty() {
            return;
        }
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for [_, y] in &slab {
            lo = lo.min(*y);
            hi = hi.max(*y);
        }
        self.gaps[0] = self.gaps[0].min(lo - self.window[0]);
        self.gaps[1] = self.gaps[1].min(self.window[1] - hi);
        for (i, [low, high]) in [
            [self.frame[0], self.window[0]],
            [self.window[1], self.frame[1]],
        ]
        .into_iter()
        .enumerate()
        {
            self.frame_gap = self.frame_gap.min((low - hi).max(lo - high));
            if lo < high && hi > low {
                self.bars[i] += area(&clip(&clip(&slab, 1, low, true), 1, high, false));
            }
        }
    }
}
struct Pair {
    arm: f64,
    width: f64,
    length: f64,
    flat: f64,
    ramp: f64,
    tooth: f64,
    depth: f64,
    gap: f64,
    engagement: f64,
}
struct Bent {
    tooth: [P2; 6],
    profile: Vec<P2>,
    p: f64,
    chord_error: f64,
    row: Value,
}
impl Pair {
    fn from_design(design: Plastic) -> Result<Self> {
        design.plan()?;
        let PlasticShape::SnapFit {
            arm_mm: arm,
            width_mm: width,
            length_mm: length,
            land_mm: flat,
            ramp_mm: ramp,
            tooth_mm: tooth,
            engagement_mm: engagement,
            gap_mm: gap,
            keeper_mm: depth,
            ..
        } = design.shape
        else {
            bail!("Choose a snap_fit hook or keeper")
        };
        Ok(Pair {
            arm,
            width,
            length,
            flat,
            ramp,
            tooth,
            engagement,
            gap,
            depth,
        })
    }
    fn state(&self, state: &SnapPosition) -> Result<[f64; 4]> {
        let a = self.arm;
        let l = self.length;
        ensure!(
            (0.0..=100000.).contains(&state.offset_mm)
                && (0.0..=0.6 * l).contains(&state.deflection_mm)
                && state.lift().abs() <= 100000.,
            "Expected 0..100000 mm offset and 0..60% of free arm length for deflection, lift within +/-100000 mm"
        );
        let [p, norm] = solve(state.deflection_mm / l)?;
        let span = l / norm;
        let curvature = 2. * p / span;
        ensure!(
            curvature * a * 0.5 < 1. - 1e-9,
            "Arm inner offset folds at the fixed end"
        );
        Ok([p, span, curvature, norm])
    }
    fn sample(&self, state: &SnapPosition, detail: bool) -> Result<Value> {
        let Bent {
            mut row, profile, ..
        } = self.bend(state, detail)?;
        if detail {
            row["hook_profile_mm"] = json!(profile);
        }
        Ok(row)
    }
    fn bend(&self, state: &SnapPosition, detail: bool) -> Result<Bent> {
        let [p, span, curvature, norm] = self.state(state)?;
        let a = self.arm;
        let l = self.length;
        let x1 = 2. * a + l - self.gap + state.offset_mm;
        let lift = state.lift();
        let mut contact = Contact {
            x: [x1 - self.depth, x1],
            window: [
                2. * a - self.engagement - self.gap + lift,
                3. * a + self.tooth - self.engagement + lift,
            ],
            frame: [lift, 5. * a + lift],
            bars: [0.; 2],
            gaps: [f64::INFINITY; 2],
            frame_gap: f64::INFINITY,
        };
        const N: usize = 512;
        let mut lower = Vec::with_capacity(N + 1);
        let mut upper = Vec::with_capacity(N + 1);
        let mut center = [2. * a, 2.5 * a];
        let mut prev = 0.;
        let mut error = 0_f64;
        let h = 1. / N as f64;
        for j in 0..=N {
            let t = j as f64 * h;
            if j > 0 {
                center[0] = 2. * a + t * span;
                center[1] -= span * integrate(p, t - h, h)[1];
            }
            let s = p * t * (2. - t);
            let c = (1. - s * s).sqrt();
            let at = |d: f64| [center[0] + s * d, center[1] + c * d];
            lower.push(at(-a / 2.));
            upper.push(at(a / 2.));
            if j > 0 {
                contact.add(&[lower[j - 1], lower[j], upper[j], upper[j - 1]]);
                // Both offset curves have the same monotone slope at a given t.
                // Bound deviation from the chord by delta_x * slope_range / 4.
                let dx = upper[j][0] - upper[j - 1][0];
                error = error.max(dx * (s / c - prev) * 0.25);
            }
            prev = s / c;
        }
        ensure!(
            (center[1] + state.deflection_mm - 2.5 * a).abs() < 1e-7,
            "Unresolved tip displacement"
        );
        let cos = (1. - p * p).sqrt();
        let tip = |dx: f64, dy: f64| [center[0] + dx * cos + dy * p, center[1] - dx * p + dy * cos];
        let tooth = [
            lower[N],
            tip(self.flat + self.ramp, -a / 2.),
            tip(self.flat + self.ramp, a / 2.),
            tip(self.flat, a / 2. + self.tooth),
            tip(0., a / 2. + self.tooth),
            upper[N],
        ];
        contact.add(&tooth);
        let eps = error + 1e-8;
        let sum = (contact.bars[0] + contact.bars[1]) * self.width;
        let bound = 2. * eps * self.width * self.depth;
        let status = if !contact.frame_gap.is_finite() {
            "separated"
        } else if sum > bound {
            "interference"
        } else if contact.frame_gap <= eps {
            "near_contact"
        } else if contact.gaps.iter().all(|g| *g > eps) {
            "inside_window"
        } else {
            "outside_window"
        };
        let mut row = json!({
            "offset_mm":state.offset_mm,"deflection_mm":state.deflection_mm,"shoulder_center_mm":center,
            "clockwise_deg":p.asin().to_degrees(),"root_curvature_per_mm":curvature,
            "dimensionless_load":2.*p*norm*norm,"keeper_x_mm":contact.x,"window_y_mm":contact.window,
            "frame_y_mm":contact.frame,"status":status,
            "window_gaps_mm":contact.frame_gap.is_finite().then_some(contact.gaps),
            "overlap_mm3":sum,"lower_bar_mm3":contact.bars[0]*self.width,
            "upper_bar_mm3":contact.bars[1]*self.width,"profile_chord_bound_mm":error,
            "volume_tolerance_mm3":bound
        });
        if let Some(shift) = state.lift_mm {
            row["lift_mm"] = json!(shift);
        }
        let mut path = Vec::new();
        if detail {
            path = vec![[0., 0.], [2. * a, 0.]];
            path.extend(lower);
            path.extend_from_slice(&tooth[1..5]);
            path.extend(upper.into_iter().rev());
            path.extend([[2. * a, 4. * a], [0., 4. * a]]);
        }
        Ok(Bent {
            tooth,
            profile: path,
            p,
            chord_error: error,
            row,
        })
    }
}

pub fn snap_fit_check(request: SnapCheck) -> Result<Value> {
    ensure!(
        request.positions.len() <= 64
            && (!request.positions.is_empty()
                || request.contact.is_some()
                || request.contact_history.is_some()),
        "Provide 1..64 insertion positions or use [] with contact"
    );
    if let Some(k) = request.profile_position {
        ensure!(
            (1..=request.positions.len()).contains(&k),
            "Profile position is 1-based and must refer to an input position"
        );
    }
    let pair = Pair::from_design(request.design)?;
    let width = pair.width;
    let gap = pair.gap;
    let samples = request
        .positions
        .iter()
        .enumerate()
        .map(|(i, s)| {
            pair.sample(s, request.profile_position == Some(i + 1))
                .with_context(|| format!("Position {}", i + 1))
        })
        .collect::<Result<Vec<_>>>()?;
    let mut out = json!({"positions":samples,"profile_position":request.profile_position,"arm_segments":512,
        "hook_width_mm":width,"lateral_gap_mm":gap,
        "scope":"Independent prescribed displacements. Inextensible uniform cantilever, transverse point load at shoulder, rigid tooth. Window gaps are lower then upper in the keeper span. Sampled geometric overlap only. No material, contact equilibrium, force, stress or continuous path certification."});
    if let Some(query) = request.contact {
        out["contact"] = contact::solve_contact(&pair, query)?;
        out["scope"] = json!(
            "Positions use prescribed shoulder displacements only. Their dimensionless loads are not keeper reactions. See contact for the independent equilibrium estimate."
        );
    }
    if let Some(query) = request.contact_history {
        out["contact_history"] = history::solve(&pair, query)?;
        out["scope"] = json!(
            "Separate experiments. Positions are geometric samples, contact is a single keeper-corner solution, contact_history uses explicitly supplied fixed pads and a linear arm. Do not combine their forces."
        );
    }
    Ok(out)
}
