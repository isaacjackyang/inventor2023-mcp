//! Inspect the actual face, without substituting the control law for curvature.
//! The guide is projected onto a single trimmed face on every measurement.
use super::*;
use cage::{add, mul};
use std::time::{Duration, Instant};

request!(FilletExtrema {
    source:Source, body:i32, face:i32,
    /// Choose either an ordered polyline (2..129 points) in model coordinates, or guide_edge.
    guide_mm:Option<Vec<P3>>,
    /// A native edge of the same body. Uses its normalized parameter.
    guide_edge:Option<i32>,
    /// 8..256 equal intervals. Default 64. Polyline vertices are also tested.
    intervals:Option<usize>,
    /// Desired width of each refined normalized-parameter bracket. Default 0.00001.
    fraction_tolerance:Option<f64>,
    /// Refuse measurements farther than this from the guide.
    max_projection_mm:Option<f64>,
});

enum Guide {
    Polyline(Vec<(f64, P3)>),
    Native(Obj, P2),
}
impl Guide {
    fn polyline(points: &[P3]) -> Result<Self> {
        ensure!(
            (2..=129).contains(&points.len()),
            "Choose 2..129 guide points"
        );
        let mut result = vec![];
        let mut length = 0.;
        for (i, &p) in points.iter().enumerate() {
            check::coord(p)?;
            if i > 0 {
                let span = distance(p, points[i - 1]);
                ensure!(span > 1e-7, "Duplicate guide point");
                length += span;
            }
            result.push((length, p))
        }
        for node in &mut result {
            node.0 /= length;
        }
        Ok(Self::Polyline(result))
    }
    fn at(&self, t: f64) -> Result<P3> {
        match self {
            Self::Native(eval, [a, b]) => eval.curve_value(a + (b - a) * t, false),
            Self::Polyline(nodes) => {
                let i = nodes.partition_point(|p| p.0 < t).clamp(1, nodes.len() - 1);
                let (a, p) = nodes[i - 1];
                let (b, q) = nodes[i];
                Ok(add(p, mul(sub(q, p), (t - a) / (b - a))))
            }
        }
    }
    fn stations(&self, n: usize) -> Vec<f64> {
        let mut ts = (0..=n).map(|i| i as f64 / n as f64).collect::<Vec<_>>();
        if let Self::Polyline(nodes) = self {
            ts.extend(nodes.iter().map(|p| p.0));
            ts.sort_by(f64::total_cmp);
            ts.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
        }
        ts
    }
}

#[derive(Clone, Copy)]
struct Measurement {
    t: f64,
    guide: P3,
    point: P3,
    k: P2,
    r: f64,
}
impl Measurement {
    fn report(self) -> Value {
        json!({"fraction":self.t,"guide_mm":self.guide,"point_mm":self.point,
            "projection_mm":distance(self.guide,self.point),"principal_curvature_per_mm":self.k,
            "radius_mm":self.r})
    }
}
fn refine(
    samples: [Measurement; 3],
    peak: bool,
    tol: f64,
    mut measure: impl FnMut(f64) -> Result<Measurement>,
) -> Result<(Measurement, P2)> {
    let [mut a, mut b, mut c] = samples;
    for _ in 0..64 {
        if c.t - a.t <= tol {
            break;
        }
        // Split the wider half, retaining the best observed point and both neighbors.
        let left = b.t - a.t > c.t - b.t;
        let trial = measure(b.t.midpoint(if left { a.t } else { c.t }))?;
        let better = if peak { trial.r > b.r } else { trial.r < b.r };
        match (left, better) {
            (true, true) => {
                c = b;
                b = trial;
            }
            (false, true) => {
                a = b;
                b = trial;
            }
            (true, false) => a = trial,
            (false, false) => c = trial,
        }
    }
    ensure!(c.t - a.t <= tol, "Extremum refinement stalled");
    Ok((b, [a.t, c.t]))
}

fn survey(
    ts: &[f64],
    tol: f64,
    mut measure: impl FnMut(f64) -> Result<Measurement>,
) -> Result<Value> {
    let seed = ts.iter().map(|&t| measure(t)).collect::<Result<Vec<_>>>()?;
    let mut best = seed.clone();
    let mut local = vec![];
    let mut skipped = 0;
    for window in seed.windows(3) {
        let [a, b, c] = [window[0].r, window[1].r, window[2].r];
        let delta = 1e-8 * b.max(1.);
        let peak = b >= a && b >= c && b - a.min(c) > delta;
        let valley = b <= a && b <= c && a.max(c) - b > delta;
        if !peak && !valley {
            continue;
        }
        if local.len() >= 16 {
            skipped += 1;
            continue;
        }
        let (value, range) = refine([window[0], window[1], window[2]], peak, tol, &mut measure)?;
        best.push(value);
        local.push(
            json!({"kind":if peak{"peak"}else{"valley"},"bracket":range,"value":value.report()}),
        )
    }
    let count = seed.len();
    let mut lo = best[0];
    let mut hi = best[0];
    for p in &best {
        if p.r < lo.r {
            lo = *p
        }
        if p.r > hi.r {
            hi = *p
        }
    }
    Ok(
        json!({"minimum":lo.report(),"maximum":hi.report(),"turning_points":local,
        "unrefined_turning_points":skipped,"initial_samples":count,"fraction_tolerance":tol,
        "samples":seed.iter().map(|p|[p.t,p.r]).collect::<Vec<_>>(),
        "scope":"Smaller unsigned principal radius measured on one trimmed face. Samples are [fraction,radius_mm]. The local search assumes a single extremum per bracket. Flat intervals, projection switches and narrow extrema can escape detection. No global guarantee or rolling-ball interpolation."}),
    )
}

pub fn fillet_extrema(p: FilletExtrema) -> Result<Value> {
    check::index(p.body)?;
    check::index(p.face)?;
    ensure!(
        p.guide_mm.is_some() != p.guide_edge.is_some(),
        "Specify exactly one of guide_mm and guide_edge"
    );
    if let Some(index) = p.guide_edge {
        check::index(index)?;
    }
    let n = p.intervals.unwrap_or(64);
    let tol = p.fraction_tolerance.unwrap_or(1e-5);
    ensure!(
        (8..=256).contains(&n) && (1e-8..=0.01).contains(&tol),
        "Choose 8..256 intervals and a fraction_tolerance in 1e-8..0.01"
    );
    if let Some(mm) = p.max_projection_mm {
        positive(mm)?;
    }
    p.source.read(|app, _, c| {
        let body = c.obj("SurfaceBodies")?.item(p.body)?;
        let face = body.obj("Faces")?.item(p.face)?;
        let evaluator = face.obj("Evaluator")?;
        let geo = app.obj("TransientGeometry")?;
        let guide = if let Some(index) = p.guide_edge {
            let eval = body.obj("Edges")?.item(index)?.obj("Evaluator")?;
            let range = eval.out_numbers::<2>("GetParamExtents")?;
            ensure!(range[1] > range[0], "Degenerate guide edge");
            Guide::Native(eval, range)
        } else {
            Guide::polyline(p.guide_mm.as_deref().context("Missing guide")?)?
        };
        let ts = guide.stations(n);
        let mut calls = 0;
        let deadline = Instant::now() + Duration::from_secs(35);
        let mut report = survey(&ts, tol, |t| {
            ensure!(
                Instant::now() < deadline,
                "Face measurement time budget exceeded"
            );
            calls += 1;
            let seed = guide.at(t)?;
            let q = geo.make("CreatePoint", seed.map(|x| (x / 10.).into()).to_vec())?;
            let point = xyz(&face.make("GetClosestPointTo", vec![q.as_arg()])?)?;
            if let Some(limit) = p.max_projection_mm {
                ensure!(
                    distance(seed, point) <= limit,
                    "Guide too far from face at {t}"
                );
            }
            let data = evaluator.probe_surface(mul(point, 0.1))?;
            ensure!(
                distance(mul(data.point_cm, 10.), point) < 1e-4,
                "Surface reconstruction failed at {t}"
            );
            let k = data.k_cm.map(|v| v * 0.1);
            let magnitude = k[0].abs().max(k[1].abs());
            ensure!(
                k.iter().all(|v| v.is_finite()) && magnitude > 1e-12,
                "No finite principal radius at {t}"
            );
            Ok(Measurement {
                t,
                guide: seed,
                point,
                k,
                r: 1. / magnitude,
            })
        })?;
        report["body"] = json!(p.body);
        report["face"] = json!(p.face);
        report["evaluations"] = json!(calls);
        report["parameterization"] = json!(if p.guide_edge.is_some() {
            "native_edge_parameter"
        } else {
            "polyline_distance"
        });
        Ok(report)
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn preserve_guide_corners_and_refine_an_off_grid_peak() -> Result<()> {
        let guide = Guide::polyline(&[[0.; 3], [2., 0., 0.], [2., 5., 0.]])?;
        assert_eq!(guide.at(2. / 7.)?, [2., 0., 0.]);
        let ts = guide.stations(8);
        assert_eq!(ts.len(), 10);
        let result = survey(&ts, 1e-7, |t| {
            Ok(Measurement {
                t,
                guide: guide.at(t)?,
                point: [0.; 3],
                k: [0.; 2],
                r: 4. - (t - 0.6212345).powi(2),
            })
        })?;
        assert!((result["maximum"]["fraction"].as_f64().unwrap() - 0.6212345).abs() < 1e-7);
        assert_eq!(result["minimum"]["fraction"], 0.);
        assert!(Guide::polyline(&[[0.; 3]; 2]).is_err());
        Ok(())
    }
}
