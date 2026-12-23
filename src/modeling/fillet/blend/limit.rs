//! Observe changes of native build status before refining the first pass/fail
//! bracket. Never assume that the entire kernel response is monotonic.
use super::*;

request!(BlendLimit {
    document_id:String, geometry_version:String, blend:Blend,
    /// Positive proportional scales for all blend dimensions. Maximum 100.
    minimum_scale:f64, maximum_scale:f64,
    /// Number of equal scale intervals, 2..12. Default 4.
    intervals:Option<usize>,
    /// Width of the desired scale bracket (default 0.001). Up to 14 extra trials.
    scale_tolerance:Option<f64>
});

struct Sweep {
    lo: f64,
    hi: f64,
    n: usize,
    tol: f64,
}

impl Sweep {
    fn validate(&self) -> Result<()> {
        ensure!(
            self.lo > 0. && self.hi > self.lo && self.hi <= 100.,
            "Require 0 < minimum_scale < maximum_scale <= 100"
        );
        ensure!((2..=12).contains(&self.n), "Choose 2..12 scale intervals");
        ensure!(
            self.tol.is_finite() && self.tol >= 1e-8,
            "Invalid scale_tolerance"
        );
        Ok(())
    }

    fn survey(
        &self,
        peak: f64,
        mut probe: impl FnMut(f64) -> Result<Option<String>>,
    ) -> Result<Value> {
        self.validate()?;
        let mut rows = vec![];
        let mut test = |k: f64, stage: &str| -> Result<bool> {
            let error = probe(k)?;
            let success = error.is_none();
            rows.push(json!({"scale":k,"largest_control_mm":k*peak,"success":success,"stage":stage,"error":error}));
            Ok(success)
        };
        let mut last = None;
        let mut first = None;
        let mut transitions = vec![];
        let mut reentry = false;
        for i in 0..=self.n {
            let k = if i == self.n {
                self.hi
            } else {
                self.lo + (self.hi - self.lo) * i as f64 / self.n as f64
            };
            let ok = test(k, "grid")?;
            if let Some((prev, pass)) = last
                && pass != ok
            {
                transitions.push(json!({"scales":[prev,k],"from_success":pass,"to_success":ok}));
                reentry |= ok;
            }
            if !ok && first.is_none() {
                first = Some((last.map(|(k, _)| k), k));
            }
            last = Some((k, ok));
        }
        let mut bracket = Value::Null;
        let mut resolution = false;
        if let Some((prior, mut fail)) = first {
            let mut pass = prior;
            if let Some(mut low) = prior {
                for _ in 0..14 {
                    if fail - low <= self.tol {
                        break;
                    }
                    let mid = low.midpoint(fail);
                    if test(mid, "refine")? {
                        low = mid
                    } else {
                        fail = mid
                    }
                }
                resolution = fail - low <= self.tol;
                pass = Some(low);
            }
            bracket = json!({"success_scale":pass,"failure_scale":fail,"success_control_mm":pass.map(|k|k*peak),"failure_control_mm":fail*peak,"width":pass.map(|k|fail-k)});
        }
        Ok(
            json!({"committed":false,"first_failure":bracket,"resolution_reached":resolution,
            "reentry_observed":reentry,"coarse_transitions":transitions,"trials":rows,
            "scope":"First observed native failure. A null success scale means the first trial already failed. Narrow failure or success intervals can be missed. Refined bracket assumes local monotonicity. Control radii differ from measured principal radii. Check each trial error for kernel or automation failures."}),
        )
    }
}

// Only a failed build inside the private transaction counts as an observation.
// File, transaction, copy identity and cleanup failures must stop the sweep.
#[derive(Debug)]
struct TrialFailure(String);
impl std::fmt::Display for TrialFailure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for TrialFailure {}

fn observation(preview: Result<Value>) -> Result<Option<String>> {
    match preview {
        Ok(v) => {
            ensure!(
                v["isolated_copy"] == true
                    && v["source_unchanged"] == true
                    && v["result"]["healthy"] == true,
                "Missing private trial verification"
            );
            Ok(None)
        }
        Err(e) => match e.downcast_ref::<TrialFailure>() {
            Some(reason) => Ok(Some(reason.0.clone())),
            None => Err(e),
        },
    }
}

// Transient keys belong to a document. Compare oriented samples instead when
// crossing into another IPT, and fail closed if the indices have shifted.
fn landmarks(body: &Obj, covered: &Coverage, spec: &Round<'_>) -> Result<Vec<P3>> {
    let edges = body.obj("Edges")?;
    let mut points = Vec::new();
    for &index in covered.members.keys() {
        let eval = edges.item(index)?.obj("Evaluator")?;
        let [a, b] = eval.out_numbers::<2>("GetParamExtents")?;
        for f in [0., 0.25, 0.5, 0.75, 1.] {
            points.push(eval.curve_value(a + (b - a) * f, false)?);
        }
    }
    if !spec.setbacks.is_empty() {
        let vertices = body.obj("Vertices")?;
        for s in spec.setbacks {
            points.push(xyz(&vertices.item(s.vertex)?.obj("Point")?)?);
        }
    }
    Ok(points)
}

pub fn blend_limit(a: &Obj, p: BlendLimit) -> Result<Value> {
    let sweep = Sweep {
        lo: p.minimum_scale,
        hi: p.maximum_scale,
        n: p.intervals.unwrap_or(4),
        tol: p.scale_tolerance.unwrap_or(0.001),
    };
    sweep.validate()?;
    let p = BlendProbe {
        document_id: p.document_id,
        geometry_version: p.geometry_version,
        blend: p.blend,
        scales: None,
        isolate: None,
    };
    let spec = p.blend.spec()?;
    let peak = spec.groups.iter().map(|g| g.range()[1]).fold(0., f64::max);
    let make = |scale| {
        p.make_case(
            &spec,
            &Case {
                reason: "scale",
                scale,
                only: None,
                chain: spec.chain,
                setbacks: !spec.setbacks.is_empty(),
            },
        )
    };
    make(sweep.lo).spec()?;
    make(sweep.hi).spec()?;
    let mut trials = Trials::new(a, &p.document_id, &p.geometry_version, p.blend.body)?;
    let covered = coverage(&trials.ctx().body(p.blend.body)?, &spec)?;
    ensure!(
        covered.members.values().all(|g| g.len() == 1),
        "Resolve overlapping tangent groups first"
    );
    trials.track(
        "Edges",
        &covered.members.keys().copied().collect::<Vec<_>>(),
    )?;
    trials.track(
        "Vertices",
        &spec.setbacks.iter().map(|s| s.vertex).collect::<Vec<_>>(),
    )?;
    let source = landmarks(&trials.ctx().body(p.blend.body)?, &covered, &spec)?;
    let mut result = sweep.survey(peak, |k| {
        trials.check()?;
        let preview = crate::modeling::ipt_trial::edit(
            &trials.ctx(),
            "MCP private blend trial",
            false,
            |x| {
                let body = x.body(p.blend.body)?;
                ensure!(
                    coverage(&body, &spec)?.members == covered.members,
                    "Private tangent chain changed"
                );
                let copy = landmarks(&body, &covered, &spec)?;
                ensure!(
                    source.len() == copy.len()
                        && source
                            .iter()
                            .zip(copy)
                            .all(|(&a, b)| distance(a, b) <= 1e-5),
                    "Private copy edge or vertex ordering changed"
                );
                native_check(x, make(k)).map_err(|e| TrialFailure(format!("{e:#}")))?;
                Ok(json!({"healthy":true}))
            },
        );
        trials.check()?;
        observation(preview)
    })?;
    result["isolated_copy"] = json!(true);
    result["source_unchanged"] = json!(true);
    result["geometry_version"] = json!(p.geometry_version);
    result["groups"] = json!(covered.groups);
    result["rollback_verified"] = json!(true);
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn private_failure_is_distinct_from_cleanup_or_verification_failure() -> Result<()> {
        let failed: Result<Value> = Err(TrialFailure("native build failed".into()).into());
        assert_eq!(
            observation(failed.context("Transaction aborted"))?.as_deref(),
            Some("native build failed")
        );
        assert!(observation(Err(anyhow::anyhow!("failed to close"))).is_err());
        assert!(observation(Ok(json!({"result":{"healthy":true}}))).is_err());
        assert!(
            observation(Ok(
                json!({"isolated_copy":true,"source_unchanged":true,"result":{"healthy":true}})
            ))?
            .is_none()
        );
        Ok(())
    }
    #[test]
    fn first_failure_reentry_and_uncertain_prefix() -> Result<()> {
        let sweep = Sweep {
            lo: 1.,
            hi: 5.,
            n: 4,
            tol: 0.0001,
        };
        let result = sweep.survey(5., |k| {
            Ok((2.25..4.).contains(&k).then(|| "failure".into()))
        })?;
        assert_eq!(result["first_failure"]["failure_scale"], 2.25);
        assert_eq!(result["first_failure"]["failure_control_mm"], 11.25);
        assert_eq!(result["resolution_reached"], true);
        assert_eq!(result["reentry_observed"], true);
        let failed = sweep.survey(1., |_| Ok(Some("definition rejected".into())))?;
        assert!(failed["first_failure"]["success_scale"].is_null());
        assert_eq!(failed["resolution_reached"], false);
        let pass = sweep.survey(1., |_| Ok(None))?;
        assert!(pass["first_failure"].is_null());
        let mut n = 0;
        assert!(
            sweep
                .survey(1., |_| {
                    n += 1;
                    bail!("rollback failed")
                })
                .is_err()
        );
        assert_eq!(n, 1);
        Ok(())
    }
}
