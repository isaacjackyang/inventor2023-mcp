//! An explicit, persistent relationship between independent native sketch
//! geometry and a dedicated IAM locator sketch. Inventor owns both sketches.
//! Only a reviewed refresh is allowed to move points on an attached pattern.
use super::guide_path::{GuidePath, Resolved};
use super::*;
use crate::modeling::record;
const TAG: &str = "Inventor2023McpPatternGuideV1";

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Binding {
    guide: GuidePath,
    source_sha256: String,
    locators_sha256: String,
    station_to_layout: Vec<usize>,
}
fn digest(v: &Value) -> Result<String> {
    Ok(references::hash(&serde_json::to_vec(v)?))
}

fn drift(points: &[P3], expected: &[P3], order: &[usize]) -> Result<f64> {
    let n = points.len();
    ensure!(
        (2..=64).contains(&n)
            && expected.len() == n
            && order.len() == n
            && order[0] == 1
            && order
                .iter()
                .copied()
                .collect::<BTreeSet<_>>()
                .into_iter()
                .eq(1..=n),
        "Invalid stored station map"
    );
    Ok(expected
        .iter()
        .zip(order)
        .map(|(&p, &i)| select::distance(p, points[i - 1]))
        .fold(0., f64::max))
}

enum Action {
    Attach(GuidePath),
    Keep,
    Refresh,
    Detach,
}
pub(super) struct Link {
    pub(super) effective: Option<LayoutChange>,
    pub(super) report: Value,
    base: P3,
    action: Action,
}
impl Link {
    pub(super) fn writes_metadata(&self) -> bool {
        matches!(self.action, Action::Attach(_) | Action::Detach)
    }
    pub(super) fn guard(&self, change: Option<&Change>, seed: P3) -> Result<()> {
        let Some(c) = change else { return Ok(()) };
        ensure!(
            c.rebind.is_none(),
            "Use detach_guide before replacing a linked seed"
        );
        if matches!(self.action, Action::Detach) {
            ensure!(
                c.seed_diameter_mm.is_none() && c.suppress.is_none(),
                "Use detach_guide on its own"
            );
        } else {
            ensure!(
                select::distance(seed, self.base) < EPS,
                "Guide start must align with the actual seed"
            );
            if matches!(self.action, Action::Keep) {
                ensure!(
                    self.report["state"] == "current",
                    "Use refresh_guide or detach_guide before other edits"
                );
            }
        }
        Ok(())
    }
    pub(super) fn persist(&self, f: &Obj, ids: &Value) -> Result<()> {
        match &self.action {
            Action::Attach(guide) => {
                let binding = Binding {
                    guide: guide.clone(),
                    source_sha256: digest(&self.report["source"]["identities"])?,
                    locators_sha256: digest(ids)?,
                    station_to_layout: serde_json::from_value(
                        self.report["station_to_layout"].clone(),
                    )?,
                };
                record::write(f, TAG, &serde_json::to_vec(&binding)?)?;
            }
            Action::Detach => {
                f.obj("AttributeSets")?.item(TAG)?.call("Delete", vec![])?;
            }
            _ => {}
        }
        Ok(())
    }
    pub(super) fn verify(&self, after: Option<&Self>) -> Result<()> {
        if matches!(self.action, Action::Detach) {
            ensure!(after.is_none(), "Guide link was not removed");
        } else {
            let a = &after.context("Guide link lost during regeneration")?.report;
            ensure!(
                a["state"] == "current"
                    && a["source"] == self.report["source"]
                    && a["station_to_layout"] == self.report["station_to_layout"],
                "Regenerated guide or station mapping differs from the proposal"
            );
        }
        Ok(())
    }
}

fn resolve_current(
    x: &Ctx<'_>,
    binding: &Binding,
    keys: &Value,
    points: &[P3],
) -> Result<(Resolved, f64)> {
    ensure!(
        digest(keys)? == binding.locators_sha256,
        "Linked locator keys or order changed"
    );
    let r = binding.guide.resolve(x)?;
    ensure!(
        digest(&r.identities)? == binding.source_sha256,
        "Linked sketch or curve identity changed"
    );
    let delta = drift(points, &r.points, &binding.station_to_layout)?;
    Ok((r, delta))
}
pub(super) fn prepare(
    x: &Ctx<'_>,
    f: &Obj,
    keys: &Value,
    points: &[P3],
    layout: Option<&LayoutChange>,
) -> Result<Option<Link>> {
    let base = points[0];
    let linked = record::contains(f, TAG)?;
    let scope = "Explicit MCP refresh only. The native pattern translates points. Tangent frames are provided separately for alignment.";
    if let Some(LayoutChange::SketchGuide {
        guide,
        point_sources,
    }) = layout
    {
        ensure!(!linked, "Use detach_guide before linking another guide");
        let source = guide.resolve(x)?;
        let order =
            locators::station_order(points.len(), source.points.len(), point_sources.as_deref())?;
        let report = json!({"state":"attaching","station_to_layout":order,"source":source.report,"scope":scope});
        return Ok(Some(Link {
            action: Action::Attach(guide.clone()),
            report,
            base,
            effective: Some(LayoutChange::SketchPoints {
                points_mm: source.points,
                point_sources: point_sources.clone(),
            }),
        }));
    }
    if !linked {
        ensure!(
            !matches!(
                layout,
                Some(LayoutChange::RefreshGuide {} | LayoutChange::DetachGuide {})
            ),
            "No linked guide"
        );
        return Ok(None);
    }
    let action = match layout {
        Some(LayoutChange::RefreshGuide {}) => Action::Refresh,
        Some(LayoutChange::DetachGuide {}) => Action::Detach,
        None => Action::Keep,
        _ => bail!("Use detach_guide before changing the locator layout"),
    };
    // A valid metadata record is required even for detach. Missing or replaced
    // geometry can be detached explicitly, without rebinding by collection index.
    let data = record::read(f, TAG)?;
    let b: Binding = serde_json::from_slice(&data)?;
    let mut report = json!({"guide":b.guide,"station_to_layout":b.station_to_layout,"record_sha256":references::hash(&data),"scope":scope});
    let effective = match resolve_current(x, &b, keys, points) {
        Ok((r, delta)) => {
            report["state"] = json!(if delta < EPS {
                "current"
            } else {
                "out_of_date"
            });
            report["max_drift_mm"] = json!(delta);
            report["source"] = r.report;
            if matches!(action, Action::Refresh) {
                Some(LayoutChange::SketchPoints {
                    points_mm: r.points,
                    point_sources: Some(b.station_to_layout),
                })
            } else {
                None
            }
        }
        Err(err) => {
            if matches!(action, Action::Refresh) {
                return Err(
                    err.context("Guide unavailable. Inspect the source or use detach_guide")
                );
            }
            report["state"] = json!("unavailable");
            report["reason"] = json!(format!("{err:#}"));
            None
        }
    };
    Ok(Some(Link {
        action,
        base,
        effective,
        report,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn compares_reordered_stations_including_masked_locators() -> Result<()> {
        let a = [0.; 3];
        let b = [3., 0., 0.];
        let c = [0., 4., 0.];
        let pts = [a, b, c];
        assert_eq!(drift(&pts, &[a, c, b], &[1, 3, 2])?, 0.);
        assert_eq!(drift(&pts, &[a, c, b], &[1, 2, 3])?, 5.);
        for bad in [&[1, 2][..], &[1, 3, 3], &[1, 0, 2], &[1, 4, 2], &[2, 1, 3]] {
            assert!(drift(&pts, &pts, bad).is_err());
        }
        assert!(drift(&pts, &pts[..2], &[1, 2, 3]).is_err());
        Ok(())
    }
}
