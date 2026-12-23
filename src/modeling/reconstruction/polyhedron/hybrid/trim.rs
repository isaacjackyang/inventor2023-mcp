//! Cylinders trimmed to multiple axial levels. A full rim may be split
//! across several opposite rims, or an angular interval can have a different
//! length from the neighbouring one.
use super::*;
pub(in crate::modeling::reconstruction) fn split(
    mut rims: Vec<(P3, f64, P3)>,
    r: f64,
    inward: bool,
) -> Result<Vec<Wall>> {
    let mut out = vec![];
    let wall = |a, b, sweep, moment| Wall {
        a,
        b,
        r,
        end_r: r,
        sweep,
        moment,
        inward,
    };
    let half_sweep = rims.iter().map(|e| e.1).sum::<f64>() * 0.5;
    if let Some(i) = rims.iter().position(|e| (e.1 - half_sweep).abs() < 1e-6) {
        let (b, full, m) = rims.swap_remove(i);
        let mut total = 0.;
        let mut moment = [0.; 3];
        let dir = unit(sub(rims[0].0, b))?;
        for (a, sweep, v) in rims {
            ensure!(
                dot(sub(a, b), dir) > EPS && sweep < TAU - EPS,
                "Invalid split full rim"
            );
            total += sweep;
            moment = add(moment, v);
            out.push(wall(a, b, sweep, v));
        }
        ensure!(
            full <= TAU + 1e-6 && (total - full).abs() < 1e-6 && distance(m, moment) < EPS,
            "Incomplete split cylinder"
        );
    } else {
        while let Some((a, sweep, v)) = rims.pop() {
            let mut same = rims
                .iter()
                .enumerate()
                .filter(|(_, e)| (sweep - e.1).abs() < 1e-7 && distance(v, e.2) < EPS);
            let (i, _) = same.next().context("Unpaired stepped rim")?;
            ensure!(same.next().is_none(), "Ambiguous stepped rim");
            let (b, _, _) = rims.swap_remove(i);
            out.push(wall(a, b, sweep, v));
        }
    }
    Ok(out)
}
impl Core {
    pub(super) fn split_caps(&mut self, bands: &[Wall]) -> Result<()> {
        for index in (0..self.ends.len()).rev() {
            let e = self.ends[index];
            let matches = bands
                .iter()
                .filter(|w| close(w.b, e.c) && (w.r - e.r).abs() < EPS)
                .collect::<Vec<_>>();
            if matches.is_empty() {
                continue;
            }
            ensure!(e.opening && matches.len() > 1, "Missing split bore opening");
            let f = Frame::new(e.normal, None)?;
            let mut circle = vec![];
            for w in matches {
                let d = sub(e.c, w.a);
                ensure!(parallel(unit(d)?, f.z), "Invalid stepped wall axis");
                for &a in self
                    .rims
                    .iter()
                    .filter(|a| close(a.c, w.a) && (a.r - w.r).abs() < EPS)
                {
                    let (mut p, mut q) = (add(a.p, d), add(a.q, d));
                    if dot(cross(sub(p, e.c), sub(q, e.c)), f.z) < 0. {
                        std::mem::swap(&mut p, &mut q)
                    }
                    let [x, y] = f.xy(sub(a.mid, a.c));
                    circle.push((
                        y.atan2(x),
                        Rim {
                            p,
                            q,
                            c: e.c,
                            mid: add(a.mid, d),
                            ..a
                        },
                    ));
                }
            }
            circle.sort_by(|a, b| a.0.total_cmp(&b.0));
            ensure!(
                circle.len() >= 3
                    && (circle.iter().map(|e| e.1.sweep).sum::<f64>() - TAU).abs() < 1e-6
                    && circle
                        .iter()
                        .zip(circle.iter().cycle().skip(1))
                        .all(|(a, b)| close(a.1.q, b.1.p)),
                "Open or overlapping split circle"
            );
            let ring = circle.iter().map(|e| e.1.p).collect();
            self.base
                .planes
                .get_mut(e.panel)
                .context("Missing split cap")?
                .loops
                .push(Boundary3::Polygon(ring));
            self.rims.extend(circle.into_iter().map(|e| e.1));
            self.ends.swap_remove(index);
        }
        Ok(())
    }
}
// A single partial rim can span several opposite stations. Split it at
// their angular boundaries before replacing any minor segments by chords.
pub(super) fn cuts(a: outline::Arc, f: Frame, center: P3, bands: &[Wall], short: bool) -> Vec<f64> {
    let span = a.sweep_rad.abs();
    let mut cuts = vec![0., span];
    for w in bands
        .iter()
        .filter(|w| close(w.b, center) && (w.r - a.disk.radius).abs() < EPS)
    {
        if (select::norm(w.moment) - 2. * (w.sweep / 2.).sin()).abs() > EPS {
            continue;
        }
        let [x, y] = f.xy(w.moment);
        for d in [-0.5, 0.5] {
            let offset =
                ((y.atan2(x) + w.sweep * d - a.start_rad) * a.sweep_rad.signum()).rem_euclid(TAU);
            if offset > 1e-7 && offset < span - 1e-7 {
                cuts.push(offset)
            }
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
    let mut result = vec![a.start_rad];
    for interval in cuts.windows(2) {
        let length = interval[1] - interval[0];
        let pieces = (((length - 1e-7) / (PI / 2.)).ceil() as usize).max(if short { 2 } else { 1 });
        for index in 1..=pieces {
            result.push(
                a.start_rad
                    + (interval[0] + length * index as f64 / pieces as f64) * a.sweep_rad.signum(),
            );
        }
    }
    result
}
