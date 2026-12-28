//! Pairwise corrections for two centered cross-drills at one station.
use super::*;

#[derive(Clone, Copy, Default)]
pub(super) struct Correction {
    pub source: f64,
    pub source_area: f64,
    pub edited: f64,
    pub scaled_area: f64,
    pub sine: f64,
    pub samples: usize,
    pub deviation: f64,
}

// A slice normal to the shaft is the intersection of two infinite strips.
// Its area is 4*x*y / |sin(beta)|. Its four sides sweep out the patches
// removed from the two cylindrical walls. z=small*sin(t) regularizes both
// surface Jacobians at the end of the smaller cylinder.
fn overlap(radii: P2, sine: f64, section: P2, sx: f64, sz: f64) -> Result<P2> {
    let mut r = radii;
    r.sort_by(f64::total_cmp);
    let [a, b] = r;
    let reach = (a * a + b * b + 2. * a * b * (1. - sine * sine).max(0.).sqrt()).sqrt() / sine;
    ensure!(
        reach + EPS < section[1],
        "Crossing drills share an exterior opening"
    );
    if section[0] > 0. {
        ensure!(
            reach + EPS < section[0],
            "Crossing drills share a lumen opening"
        );
        return Ok([0., 0.]);
    }
    let rule = |n: usize| {
        let dt = PI / (2. * n as f64);
        let mut vol = 0.;
        let mut area = 0.;
        let d = ((b - a) * (b + a)).sqrt();
        for k in 0..=n {
            let w = if k == 0 || k == n {
                1.
            } else if k % 2 == 0 {
                2.
            } else {
                4.
            };
            let (s, c) = (dt * k as f64).sin_cos();
            let (z, x) = (a * s, a * c);
            let y = x.hypot(d);
            let ratio = if d == 0. { 1. } else { x / y };
            vol += w * x * x * y;
            area += w * (y * (sz * x).hypot(sx * z) + x * ratio * (sz * y).hypot(sx * z));
        }
        let f = 8. * dt / (3. * sine);
        [vol * f, area * f * sx]
    };
    let mut prev = rule(32);
    for n in [64, 128, 256, 512, 1024, 2048, 4096, 8192] {
        let next = rule(n);
        if (0..2).all(|i| (next[i] - prev[i]).abs() < 1e-8 + 1e-10 * next[i]) {
            return Ok(next);
        }
        prev = next;
    }
    bail!("Unresolved intersection of two drills")
}

fn verify(a: Located, b: Located, axis: P3, shared: &[&[P3]]) -> Result<(usize, f64)> {
    let (small, large) = if a.drill.radius <= b.drill.radius {
        (a, b)
    } else {
        (b, a)
    };
    let mut samples = 0;
    let mut peak = 0f64;
    // The two branches project to full circles on the smaller cylinder.
    // At equal radii they meet at the poles. Use the segment midpoint to
    // determine the branch, including at edges ending exactly at a pole.
    let mut arcs: [Vec<(f64, f64)>; 2] = Default::default();
    for &curve in shared {
        let mut prev = None;
        let mut direction = 0.;
        for &p in curve {
            let delta = sub(p, small.drill.center);
            let x = dot(delta, small.tangent);
            let y = dot(delta, large.tangent);
            let z = dot(delta, axis);
            peak = peak
                .max((x.hypot(z) - small.drill.radius).abs())
                .max((y.hypot(z) - large.drill.radius).abs());
            samples += 1;
            let angle = z.atan2(x).rem_euclid(TAU);
            if let Some((theta, v)) = prev.replace((angle, y)) {
                let sweep = (angle - theta + PI).rem_euclid(TAU) - PI;
                ensure!(
                    sweep.abs() > 1e-12 && sweep.abs() < PI / 2. && sweep * direction >= 0.,
                    "Folded cylinder intersection"
                );
                ensure!(
                    v * y >= 0. || v.abs().min(y.abs()) < EPS,
                    "Unsplit cylinder intersection"
                );
                direction = sweep.signum();
                let start = if sweep > 0. { theta } else { angle };
                let end = start + sweep.abs();
                let list = &mut arcs[usize::from(v + y > 0.)];
                list.push((start, end.min(TAU)));
                if end > TAU + 1e-12 {
                    list.push((0., end - TAU));
                }
            }
        }
    }
    for list in &mut arcs {
        coverage(list)?;
    }
    ensure!(
        peak < 0.001 && peak < small.drill.radius * 0.001,
        "Drill intersection departs from its supports"
    );
    Ok((samples, peak))
}

pub(super) struct Station<'a> {
    pub drills: &'a [Located],
    pub targets: &'a [f64],
    pub old: &'a [P2],
    pub edited: &'a [P2],
    pub axis: P3,
    pub scale: P2,
}
type Reviewed<'a> = (Vec<Vec<&'a [P3]>>, Vec<Correction>);
impl Station<'_> {
    pub(super) fn check<'a>(&self, traces: &'a [Vec<P3>]) -> Result<Reviewed<'a>> {
        let drills = self.drills;
        let mut curves = vec![vec![]; drills.len()];
        let mut shared = vec![vec![]; drills.len()];
        let mut adjustments = vec![Correction::default(); drills.len()];
        for (i, &a) in drills.iter().enumerate() {
            for (j, &b) in drills.iter().enumerate().skip(i + 1) {
                let gap = b.station - a.station;
                if gap.abs() > 1e-8 {
                    ensure!(
                        gap > a.span(self.old, a.drill.radius)
                            + b.span(self.old, b.drill.radius)
                            + EPS,
                        "Overlapping drill intervals"
                    );
                    ensure!(
                        gap > a.span(self.edited, self.targets[i])
                            + b.span(self.edited, self.targets[j])
                            + EPS,
                        "Edited radial holes touch or overlap"
                    );
                    continue;
                }
                ensure!(
                    j == i + 1 && adjustments[i].sine == 0. && adjustments[j].sine == 0.,
                    "At most two drills at one station"
                );
                ensure!(
                    [a, b]
                        .iter()
                        .all(|d| d.offset.abs() < 1e-8 && d.sin.abs() < 1e-10),
                    "Use centered radial axes at a common station"
                );
                let sine = select::norm(cross(a.drill.direction, b.drill.direction));
                ensure!(sine > 1e-6, "Parallel drills at one station");
                let old = [a.drill.radius, b.drill.radius];
                let new = [self.targets[i], self.targets[j]];
                let section = a.section(self.old, old[0].max(old[1]), false)?;
                let updated = a.section(self.edited, new[0].max(new[1]), false)?;
                let [source, source_area] = overlap(old, sine, section, 1., 1.)?;
                let [edited, scaled_area] =
                    overlap(new, sine, updated, self.scale[0], self.scale[1])?;
                adjustments[j] = Correction {
                    source,
                    source_area,
                    edited,
                    scaled_area,
                    sine,
                    ..Default::default()
                };
            }
        }
        for trace in traces {
            let p = *trace.first().context("Missing intersection")?;
            let mut matches = drills
                .iter()
                .enumerate()
                .filter(|(_, d)| {
                    let delta = sub(p, d.drill.center);
                    dot(delta, self.axis).abs() < d.span(self.old, d.drill.radius) + EPS
                        && trace.iter().all(|pt| {
                            (select::norm(cross(sub(*pt, d.drill.center), d.drill.direction))
                                - d.drill.radius)
                                .abs()
                                < 0.001
                        })
                })
                .map(|(i, _)| i);
            let i = matches.next().context("Unassigned cylinder intersection")?;
            if let Some(j) = matches.next() {
                ensure!(
                    j == i + 1 && adjustments[j].source > 0. && matches.next().is_none(),
                    "Unexpected shared intersection"
                );
                shared[j].push(trace.as_slice());
            } else {
                curves[i].push(trace.as_slice());
            }
        }
        for (j, adj) in adjustments.iter_mut().enumerate() {
            if adj.source > 0. {
                (adj.samples, adj.deviation) =
                    verify(drills[j - 1], drills[j], self.axis, &shared[j])?;
            }
        }
        Ok((curves, adjustments))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn steinmetz_and_stretched_overlap() -> Result<()> {
        for sine in [1., 0.75] {
            let [volume, area] = overlap([3., 3.], sine, [0., 15.], 1., 1.)?;
            assert!((volume - 144. / sine).abs() < 1e-8);
            assert!((area - 144. / sine).abs() < 1e-8);
        }
        assert_eq!(overlap([3., 4.], 1., [8., 15.], 1., 1.)?, [0., 0.]);
        assert!(overlap([3., 4.], 1., [5., 15.], 1., 1.).is_err());
        assert!(overlap([3., 4.], 1., [0., 5.], 1., 1.).is_err());
        Ok(())
    }
}
