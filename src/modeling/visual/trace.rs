//! Independent point checks on the exact map used by the pixel comparator.
//! A native hit identifies the creator of the *current* surface, not the
//! editing operation that caused the change.
mod native;
use super::*;
type Pair = [f64; 4];

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TracePng {
    path: String,
    sha256: String,
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum TraceAfter {
    /// Offline accuracy and change localization only.
    Png { path: String, sha256: String },
    /// Active orthographic IPT. Must be up to date. Use part_tree for the current version.
    Viewport {
        document_id: String,
        geometry_version: String,
        /// Optional 3..32 independent [X_mm,Y_mm,Z_mm,current_x_px,current_y_px] witnesses
        /// for checking the live camera projection. Without them native hits are estimates.
        projection_checks: Option<Vec<[f64; 5]>>,
    },
}
request!(VisualTrace {
    /// Reference PNG and SHA-256 from visual_baseline. Use a 1280x960 baseline for viewport.
    before: TracePng,
    after: TraceAfter,
    options: Option<VisualOptions>,
    /// 3..32 independent [reference_x,reference_y,current_x,current_y] pixel-center pairs
    /// on stable details. Different from manual alignment landmarks. Top left (0,0), Y down.
    checkpoints: Vec<[f64; 4]>,
    /// Maximum Euclidean error of each checkpoint in pixels (0..4, default 0.5).
    max_error_px: Option<f64>,
    /// Upper bound on changed pixels located, 1..128 (default 48).
    max_samples: Option<u32>,
});

fn spread(points: &[Pair], offset: usize) -> bool {
    let n = points.len() as f64;
    let mean = |k: usize| points.iter().map(|p| p[k]).sum::<f64>() / n;
    let (x0, y0) = (mean(offset), mean(offset + 1));
    let [mut xx, mut xy, mut yy] = [0.; 3];
    for p in points {
        let (x, y) = (p[offset] - x0, p[offset + 1] - y0);
        xx += x * x;
        xy += x * y;
        yy += y * y;
    }
    xx + yy >= n * 4. && xx * yy - xy * xy > 1e-5 * (xx + yy).powi(2)
}
fn validate(points: &[Pair], fitted: &[Pair], w: usize, h: usize) -> Result<()> {
    ensure!(
        (3..=32).contains(&points.len()),
        "Provide 3..32 independent checkpoints"
    );
    for (i, p) in points.iter().enumerate() {
        for k in [0, 2] {
            ensure!(
                (0.0..=(w - 1) as f64).contains(&p[k])
                    && (0.0..=(h - 1) as f64).contains(&p[k + 1]),
                "Checkpoint outside frame"
            );
            for q in fitted.iter().chain(&points[..i]) {
                ensure!(
                    (q[k] - p[k]).hypot(q[k + 1] - p[k + 1]) >= 0.5,
                    "Checkpoints must differ from one another and from fitted landmarks"
                );
            }
        }
    }
    ensure!(
        spread(points, 0) && spread(points, 2),
        "Use spatially distributed non-collinear checkpoints"
    );
    Ok(())
}

fn accuracy(points: &[Pair], limit: f64, project: impl Fn(P2) -> P2) -> Value {
    let mut sum = 0.;
    let mut peak = 0_f64;
    let mut rows = vec![];
    for &[x, y, u, v] in points {
        let [i, j] = project([x, y]);
        let error = (i - u).hypot(j - v);
        peak = peak.max(error);
        sum += error * error;
        rows.push(
            json!({"reference_px":[x,y],"expected_px":[u,v],"observed_px":[i,j],"error_px":error}),
        );
    }
    json!({"checkpoints":rows,"rms_error_px":(sum / points.len() as f64).sqrt(),
           "peak_error_px":peak,"limit_px":limit,"verified":peak <= limit + 1e-8})
}

// Split the frame into spatial strata. Round-robin quantiles keep small,
// disconnected changes represented without casting a ray for every pixel.
fn sample(mark: &[Mark], w: usize, cap: usize) -> Vec<usize> {
    let h = mark.len() / w;
    let mut bins: [Vec<usize>; 48] = std::array::from_fn(|_| vec![]);
    for (i, m) in mark.iter().enumerate() {
        if *m == Mark::Changed {
            bins[(i / w * 6 / h) * 8 + (i % w * 8 / w)].push(i);
        }
    }
    let mut order: Vec<_> = (0..bins.len()).filter(|&i| !bins[i].is_empty()).collect();
    order.sort_by_key(|&i| std::cmp::Reverse(bins[i].len()));
    let mut n = [0; 48];
    let mut remaining = cap;
    while remaining > 0 && !order.is_empty() {
        for &i in &order {
            if remaining == 0 {
                break;
            }
            n[i] += 1;
            remaining -= 1;
        }
        order.retain(|&i| n[i] < bins[i].len());
    }
    let mut locations = vec![];
    for (bin, count) in bins.iter().zip(n) {
        for k in 0..count {
            locations.push(bin[(2 * k + 1) * bin.len() / (2 * count)]);
        }
    }
    locations
}

pub fn visual_trace(p: VisualTrace) -> Result<(Value, Vec<u8>)> {
    let limit = p.max_error_px.unwrap_or(0.5);
    let cap = p.max_samples.unwrap_or(48) as usize;
    ensure!(
        (0.0..=4.).contains(&limit) && (1..=128).contains(&cap),
        "max_error_px 0..4, max_samples 1..128"
    );
    let a = View::file(&p.before.path, Some(&p.before.sha256))?;
    let opt = p.options.as_ref();
    let fitted = match opt.and_then(|o| o.alignment.as_ref()) {
        Some(Alignment::Similarity { similarity }) => {
            similarity.pairs.as_deref().unwrap_or_default()
        }
        _ => &[],
    };
    validate(&p.checkpoints, fitted, a.w, a.h)?;
    let masks = mask(a.w, a.h, opt)?;
    for &[x, y, _, _] in &p.checkpoints {
        ensure!(
            masks[y.round() as usize * a.w + x.round() as usize] == Mark::Same,
            "A checkpoint is masked"
        );
    }
    let (b, live) = match p.after {
        TraceAfter::Png { path, sha256 } => (View::file(&path, Some(&sha256))?, None),
        TraceAfter::Viewport {
            document_id,
            geometry_version,
            projection_checks,
        } => {
            ensure!(
                (a.w, a.h) == (1280, 960),
                "Viewport reference must be 1280x960"
            );
            let (view, state) =
                native::Scene::capture(document_id, geometry_version, projection_checks, limit)?;
            (view, Some(state))
        }
    };
    let compared = difference_with(&a, &b, opt, |registration, marks, report| {
        let check = accuracy(&p.checkpoints, limit, |xy| registration.current_point(xy));
        let verified = check["verified"] == true;
        report["accuracy"] = check;
        report["pixel_pass"] = report["pass"].clone();
        if !verified {
            report["pass"] = json!(false);
            report["trace"] = json!({"status":"registration_failed","samples":[]});
            return Ok(());
        }
        let positions = sample(marks, a.w, cap)
            .into_iter()
            .map(|k| {
                let reference = [(k % a.w) as f64, (k / a.w) as f64];
                (reference, registration.current_point(reference))
            })
            .collect::<Vec<_>>();
        report["trace"] = if let Some(scene) = &live {
            let trace = scene.trace(&positions)?;
            if trace["status"] == "projection_failed" {
                report["pass"] = json!(false);
            }
            trace
        } else {
            let rows: Vec<_> = positions
                .iter()
                .map(|(r, c)| json!({"reference_px":r,"current_px":c}))
                .collect();
            json!({"status":"image_only","samples":rows})
        };
        Ok(())
    })?;
    if let Some(scene) = &live {
        scene.guard()?;
    }
    let dir = folder()?;
    let result = store_report(&a, &b, compared, dir.path())?;
    let _ = dir.keep();
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn independent_points_and_peak_gate() -> Result<()> {
        let pairs = [
            [1., 1., 1.125, 1.5],
            [15., 1., 15.125, 1.5],
            [1., 15., 1.125, 15.75],
        ];
        validate(&pairs, &[], 17, 17)?;
        assert!(validate(&pairs, &pairs[..1], 17, 17).is_err());
        assert!(validate(&pairs, &[], 16, 16).is_err());
        assert!(validate(&[[1.; 4], [5.; 4], [9.; 4]], &[], 17, 17).is_err());
        let check = accuracy(&pairs, 0.2, |[x, y]| [x + 0.125, y + 0.5]);
        assert_eq!(check["peak_error_px"], 0.25);
        assert!(check["rms_error_px"].as_f64().unwrap() < 0.2);
        assert_eq!(check["verified"], false);
        Ok(())
    }
    #[test]
    fn only_changed_points_and_limited_count() {
        for (w, h) in [(1, 1), (10, 7), (128, 64)] {
            let mut marks = vec![Mark::Changed; w * h];
            marks[0] = Mark::Ignore;
            if marks.len() > 2 {
                marks[1] = Mark::Outside;
                marks[2] = Mark::Same;
            }
            for cap in [1, 24, 48, 128] {
                let selected = sample(&marks, w, cap);
                assert!(selected.iter().all(|&i| marks[i] == Mark::Changed));
                assert_eq!(
                    selected.iter().collect::<HashSet<_>>().len(),
                    selected.len()
                );
                assert_eq!(
                    selected.len(),
                    cap.min(marks.iter().filter(|&&m| m == Mark::Changed).count())
                );
            }
        }
    }
}
