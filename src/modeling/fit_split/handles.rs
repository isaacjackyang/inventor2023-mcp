//! Tangent handles belong to fit points, not to B-spline poles. Always remap
//! by the original point when making a child or inserting stations.
use super::*;

#[derive(Clone, Debug, PartialEq, Deserialize, serde::Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FitHandle {
    /// 1-based fit point, counting the seam once.
    pub point: usize,
    /// Direction in increasing fit order. Two components in a plane or three in space.
    pub tangent: Vec<f64>,
    #[serde(default = "default_weight")]
    pub weight: f64,
}
fn default_weight() -> f64 {
    1.
}

request!(FitHandlePatch {
    point:usize,
    /// Required when activating a new handle. Omit to keep the direction.
    tangent:Option<Vec<f64>>,
    /// Positive scalar, defaults to the existing weight or 1 for a new handle.
    weight:Option<f64>,
    /// Target full length of an active 3D tangent handle, in mm. Replaces weight.
    length_mm:Option<f64>,
    /// Request a native reference dimension for this length. An existing reference must not be duplicated.
    #[serde(default)]
    add_reference:bool,
    /// Only for an active handle. Cannot be combined with tangent, weight or length.
    #[serde(default)]
    disable:bool
});
request!(HandleChange{
    /// One change per point. Unlisted handles must stay unchanged.
    changes:Vec<FitHandlePatch>,
    max_deviation_mm:f64
});
request!(
    #[derive(Clone, Debug, serde::Serialize)]
    HandleLength {
        /// 1-based active fit point.
        point: usize,
        /// Measured full 3D handle length in mm.
        length_mm: f64
    }
);
request!(FitHandlePlan {
    source: FitSource,
    change: HandleChange,
    /// Current measurements for a length edit. Required for each requested length.
    handle_lengths_mm: Option<Vec<HandleLength>>
});
request!(FitHandleEdit{
    sketch:String,spatial:bool,index:i32,
    #[serde(default)]
    closed:bool,
    change:HandleChange,
    /// Required except for fit splines tracked in this same build.
    fingerprint:Option<String>
});
request!(ProbeFitHandles{document_id:String,geometry_version:Option<String>,edit:FitHandleEdit});

fn direction(v: &[f64], spatial: bool) -> Result<P3> {
    ensure!(
        v.len() == if spatial { 3 } else { 2 },
        "Wrong tangent dimension"
    );
    select::unit([v[0], v[1], if spatial { v[2] } else { 0. }])
}
fn weight(w: f64) -> Result<()> {
    ensure!(
        w > 0. && w <= 1e5,
        "Handle weight must be positive and at most 100000"
    );
    Ok(())
}
fn length(mm: f64) -> Result<()> {
    ensure!(
        (1e-5..=1e6).contains(&mm),
        "Handle length must be in [1e-5,1e6] mm"
    );
    Ok(())
}
impl FitHandle {
    pub(super) fn vector(&self, tg: &Obj) -> Result<Obj> {
        tg.make(
            if self.tangent.len() == 3 {
                "CreateUnitVector"
            } else {
                "CreateUnitVector2d"
            },
            self.tangent.iter().map(|&v| v.into()).collect(),
        )
    }
}
pub(in crate::modeling) fn normalize(
    mut handles: Vec<FitHandle>,
    n: usize,
    spatial: bool,
    method: FitMethod,
) -> Result<Vec<FitHandle>> {
    ensure!(
        handles.is_empty() || method != FitMethod::Acad,
        "Tangent handles require sweet or smooth fitting. Acad can ignore their weights"
    );
    ensure!(handles.len() <= n, "Too many handles");
    handles.sort_by_key(|h| h.point);
    let mut prev = 0;
    for h in &mut handles {
        ensure!(
            h.point > prev && h.point <= n,
            "Invalid or repeated handle point {}",
            h.point
        );
        prev = h.point;
        weight(h.weight)?;
        let v = direction(&h.tangent, spatial)?;
        let dim = h.tangent.len();
        h.tangent.copy_from_slice(&v[..dim]);
    }
    Ok(handles)
}
pub(super) fn remap(
    handles: &[FitHandle],
    origins: impl Iterator<Item = Option<usize>>,
) -> Vec<FitHandle> {
    origins
        .enumerate()
        .filter_map(|(i, origin)| {
            let j = origin? + 1;
            let h = handles.iter().find(|h| h.point == j)?;
            Some(FitHandle {
                point: i + 1,
                ..h.clone()
            })
        })
        .collect()
}
impl Piece {
    pub(super) fn handles(self, source: &Measured, e: &Expansion) -> Vec<FitHandle> {
        remap(
            &source.handles,
            self.indices(e.points.len()).map(|i| e.origins[i]),
        )
    }
}

impl HandleChange {
    fn check(&self, n: usize, spatial: bool) -> Result<()> {
        ensure!(
            (1..=n).contains(&self.changes.len()) && (1e-7..=1e6).contains(&self.max_deviation_mm),
            "Use one change per point and a deviation limit in [1e-7,1e6] mm"
        );
        for (i, c) in self.changes.iter().enumerate() {
            ensure!(
                (1..=n).contains(&c.point) && !self.changes[..i].iter().any(|x| x.point == c.point),
                "Invalid or repeated change point {}",
                c.point
            );
            ensure!(
                c.disable != (c.tangent.is_some() || c.weight.is_some() || c.length_mm.is_some()),
                "Supply tangent, weight or length_mm, or only disable=true"
            );
            ensure!(
                !c.add_reference || c.length_mm.is_some(),
                "add_reference requires length_mm"
            );
            if let Some(mm) = c.length_mm {
                ensure!(
                    spatial && c.weight.is_none(),
                    "length_mm requires a 3D handle and cannot be combined with weight"
                );
                length(mm)?;
            }
            if let Some(v) = &c.tangent {
                direction(v, spatial)?;
            }
            if let Some(w) = c.weight {
                weight(w)?;
            }
        }
        Ok(())
    }
    pub(super) fn resolve(
        &self,
        handles: &[FitHandle],
        n: usize,
        spatial: bool,
        method: FitMethod,
    ) -> Result<Vec<FitHandle>> {
        self.resolve_lengths(handles, n, spatial, method, &[])
    }
    pub(super) fn resolve_lengths(
        &self,
        handles: &[FitHandle],
        n: usize,
        spatial: bool,
        method: FitMethod,
        lengths: &[HandleLength],
    ) -> Result<Vec<FitHandle>> {
        self.check(n, spatial)?;
        ensure!(lengths.len() <= n, "Too many handle measurements");
        for (i, row) in lengths.iter().enumerate() {
            ensure!(
                spatial
                    && (1..=n).contains(&row.point)
                    && handles.iter().any(|h| h.point == row.point)
                    && !lengths[..i].iter().any(|prev| prev.point == row.point),
                "Expected a unique active 3D handle measurement at point {}",
                row.point
            );
            length(row.length_mm)?;
        }
        let mut out = handles.to_vec();
        for c in &self.changes {
            let existing = out.iter().position(|h| h.point == c.point);
            if c.disable {
                out.remove(existing.context("Cannot disable an inactive handle")?);
            } else if let Some(i) = existing {
                if let Some(v) = &c.tangent {
                    out[i].tangent = v.clone();
                }
                if let Some(w) = c.weight {
                    out[i].weight = w;
                }
                if let Some(mm) = c.length_mm {
                    let before = Self::measurement(lengths, c.point)?;
                    out[i].weight *= mm / before;
                }
            } else {
                ensure!(
                    c.length_mm.is_none(),
                    "length_mm requires an already active 3D handle"
                );
                out.push(FitHandle {
                    point: c.point,
                    tangent: c.tangent.clone().context("A new handle needs a tangent")?,
                    weight: c.weight.unwrap_or(1.),
                });
            }
        }
        normalize(out, n, spatial, method)
    }
    fn measurement(lengths: &[HandleLength], point: usize) -> Result<f64> {
        Ok(lengths
            .iter()
            .find(|row| row.point == point)
            .with_context(|| format!("Missing handle measurement at point {point}"))?
            .length_mm)
    }
    pub(super) fn length_targets(
        &self,
        lengths: &[HandleLength],
        desired: &[FitHandle],
    ) -> Result<Value> {
        let mut targets = vec![];
        for c in &self.changes {
            if let Some(target) = c.length_mm {
                let before = Self::measurement(lengths, c.point)?;
                let handle = desired
                    .iter()
                    .find(|h| h.point == c.point)
                    .context("Missing resolved handle")?;
                targets.push(json!({"point":c.point,"before_mm":before,"target_mm":target,"weight":handle.weight,"add_reference":c.add_reference}));
            }
        }
        Ok(Value::Array(targets))
    }
    pub(super) fn analysis(&self, before: &Measured, after: &Measured) -> Result<Value> {
        ensure!(
            before.closed == after.closed
                && before.basis.parameters.len() == after.basis.parameters.len(),
            "Handle edit changed spline topology"
        );
        let d = before
            .basis
            .compare(&after.basis, 0, self.max_deviation_mm)?;
        Ok(
            json!({"original":before.describe(),"result":after.describe(),
            "deviation_lower_mm":d.lower,"max_deviation_upper_mm":d.upper,
            "length_delta_mm":after.length.value()-before.length.value(),"within_limits":d.upper<=self.max_deviation_mm}),
        )
    }
}

impl FitHandleEdit {
    pub(in crate::modeling) fn group(&self) -> &'static str {
        if self.spatial { "path" } else { "sketch" }
    }
    pub(in crate::modeling) fn validate(&self, s: &mut check::Symbols) -> Result<()> {
        let n = target_slot(
            s,
            self.group(),
            &self.sketch,
            self.index,
            self.closed,
            &self.fingerprint,
        )?
        .map_or(64, |(layout, _)| layout.count);
        self.change.check(n, self.spatial)?;
        s.budget += 64 + 4 * self.change.changes.len();
        Ok(())
    }
}
impl Basis {
    pub(super) fn verify_handles(&self, handles: &[FitHandle], closed: bool) -> Result<Value> {
        let mut rows = vec![];
        let mut max = 0f64;
        for h in handles {
            let v = direction(&h.tangent, h.tangent.len() == 3)?;
            let t = self.parameters[h.point - 1];
            let mut error = |f, from_left| -> Result<f64> {
                let u = self.derivative_direction(f, from_left)?;
                let angle = norm(cage::cross(u, v)).atan2(dot(u, v)).to_degrees();
                ensure!(
                    angle <= 0.01,
                    "Fit point {} tangent missed by {angle} degrees",
                    h.point
                );
                max = max.max(angle);
                Ok(angle)
            };
            let incoming = if t > 0. {
                Some(error(t, true)?)
            } else if closed {
                Some(error(1., true)?)
            } else {
                None
            };
            let outgoing = if t < 1. { Some(error(t, false)?) } else { None };
            rows.push(json!({"point":h.point,"incoming_deg":incoming,"outgoing_deg":outgoing}));
        }
        Ok(json!({"errors":rows,"max_error_deg":max,"limit_deg":0.01}))
    }
}
pub fn fit_handle_plan(p: FitHandlePlan) -> Result<Value> {
    let points = p.source.points()?;
    let src = &p.source;
    let requested = p.change.changes.iter().any(|c| c.length_mm.is_some());
    ensure!(
        requested == p.handle_lengths_mm.is_some(),
        "Supply handle_lengths_mm only and always for length_mm edits"
    );
    let (desired, targets) = if let Some(lengths) = &p.handle_lengths_mm {
        let desired = p.change.resolve_lengths(
            &src.handles,
            points.len(),
            src.spatial,
            src.method,
            lengths,
        )?;
        let targets = p.change.length_targets(lengths, &desired)?;
        (desired, Some(targets))
    } else {
        (
            p.change
                .resolve(&src.handles, points.len(), src.spatial, src.method)?,
            None,
        )
    };
    let app = Obj::apprentice()?;
    let tg = app.obj("TransientGeometry")?;
    let before = src.fit(&tg, &points, src.closed, src.handles.clone())?;
    let after = src.fit(&tg, &points, src.closed, desired)?;
    let mut analysis = p.change.analysis(&before, &after)?;
    if let Some(targets) = targets {
        analysis["length_targets"] = targets;
        analysis["length_scope"] = json!(
            "Offline estimate from supplied lengths and proportional weights. Verify actual handle lengths in Inventor."
        );
    }
    Ok(analysis)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn patches(changes: Value) -> HandleChange {
        serde_json::from_value(json!({"changes":changes,"max_deviation_mm":5})).unwrap()
    }
    fn spatial_handles() -> Vec<FitHandle> {
        [1, 3, 4]
            .into_iter()
            .map(|point| FitHandle {
                point,
                tangent: vec![1., 0., 0.],
                weight: point as f64,
            })
            .collect()
    }
    fn measurement(point: usize, length_mm: f64) -> HandleLength {
        HandleLength { point, length_mm }
    }

    #[test]
    fn full_lengths_scale_existing_weights_by_point() -> Result<()> {
        let plan: FitHandlePlan = serde_json::from_value(json!({
            "source":{"spatial":true,"points_mm":[[0,0,0],[4,3,1],[8,3,2],[12,0,3]],"handles":spatial_handles()},
            "change":{"changes":[{"point":3,"length_mm":6,"tangent":[0,0,2],"add_reference":true},{"point":1,"length_mm":16}],"max_deviation_mm":5},
            "handle_lengths_mm":[{"point":1,"length_mm":8},{"point":4,"length_mm":10},{"point":3,"length_mm":12}]
        }))?;
        let rows = plan.handle_lengths_mm.unwrap();
        let src = plan.source.handles;
        let result = plan
            .change
            .resolve_lengths(&src, 4, true, FitMethod::Sweet, &rows)?;
        assert_eq!(result[0].weight, 2.);
        assert_eq!(result[0].tangent, src[0].tangent);
        assert_eq!(result[1].weight, 1.5);
        assert_eq!(result[1].tangent, vec![0., 0., 1.]);
        assert_eq!(result[2], src[2]);
        assert_eq!(
            plan.change.length_targets(&rows, &result)?,
            json!([
                {"point":3,"before_mm":12.0,"target_mm":6.0,"weight":1.5,"add_reference":true},
                {"point":1,"before_mm":8.0,"target_mm":16.0,"weight":2.0,"add_reference":false}
            ])
        );
        assert!(
            plan.change
                .resolve_lengths(&src, 4, true, FitMethod::Sweet, &rows[..2])
                .is_err()
        );
        Ok(())
    }

    #[test]
    fn lengths_need_an_active_3d_handle_and_no_competing_weight() {
        let src = spatial_handles();
        let change = patches(json!([{"point":1,"length_mm":2}]));
        assert!(change.check(4, false).is_err());
        assert!(change.resolve(&src, 4, true, FitMethod::Sweet).is_err());
        for patch in [
            json!({"point":1,"add_reference":true,"weight":1}),
            json!({"point":1,"add_reference":true,"disable":true}),
            json!({"point":1,"add_reference":true,"tangent":[0,1,0]}),
            json!({"point":1,"length_mm":2,"weight":1}),
            json!({"point":1,"length_mm":2,"disable":true}),
            json!({"point":2,"length_mm":2,"tangent":[0,1,0]}),
        ] {
            assert!(
                patches(json!([patch]))
                    .resolve_lengths(&src, 4, true, FitMethod::Sweet, &[measurement(1, 1.)])
                    .is_err()
            );
        }
        let plain = patches(json!([{"point":3,"weight":2}]));
        let desired = plain.resolve(&src, 4, true, FitMethod::Sweet).unwrap();
        assert_eq!(plain.length_targets(&[], &desired).unwrap(), json!([]));
    }

    #[test]
    fn validate_all_measurements_and_limit_the_resulting_weight() {
        let src = spatial_handles();
        let change = patches(json!([{"point":1,"length_mm":1}]));
        let resolve =
            |rows: &[HandleLength]| change.resolve_lengths(&src, 4, true, FitMethod::Sweet, rows);
        for point in [0, 1, 2, 5] {
            assert!(resolve(&[measurement(1, 1.), measurement(point, 10.)]).is_err());
        }
        for bad in [0., 9e-6, 1e6 + 1., f64::NAN, f64::INFINITY] {
            assert!(resolve(&[measurement(1, 1.), measurement(3, bad)]).is_err());
            assert!(length(bad).is_err());
        }
        for bound in [1e-5, 1e6] {
            let request = patches(json!([{"point":1,"length_mm":bound}]));
            assert!(
                request
                    .resolve_lengths(&src, 4, true, FitMethod::Sweet, &[measurement(1, bound)])
                    .is_ok()
            );
        }
        assert!(
            patches(json!([{"point":1,"length_mm":1e6}]))
                .resolve_lengths(&src, 4, true, FitMethod::Sweet, &[measurement(1, 1.)])
                .is_err()
        );
    }

    #[test]
    fn handles_crossing_seam_follow_points_and_skip_new_stations() {
        let make = |point| FitHandle {
            point,
            tangent: vec![1., 0.],
            weight: point as f64,
        };
        let handles = vec![make(1), make(2), make(5)];
        let mapped = remap(&handles, [Some(4), None, Some(0), Some(1)].into_iter());
        assert_eq!(
            mapped
                .iter()
                .map(|h| (h.point, h.weight))
                .collect::<Vec<_>>(),
            vec![(1, 5.), (3, 1.), (4, 2.)]
        );
    }
    #[test]
    fn mixed_handle_patch_preserves_unspecified_fields() {
        let source = vec![1, 2, 3]
            .into_iter()
            .map(|point| FitHandle {
                point,
                tangent: vec![1., 0.],
                weight: point as f64,
            })
            .collect::<Vec<_>>();
        let change:HandleChange=serde_json::from_value(json!({"changes":[{"point":4,"tangent":[0,7]},{"point":2,"tangent":[-4,3]},{"point":1,"disable":true}],"max_deviation_mm":3})).unwrap();
        let updated = change.resolve(&source, 4, false, FitMethod::Sweet).unwrap();
        assert_eq!(updated.len(), 3);
        assert_eq!(updated[0].weight, 2.);
        assert_eq!(updated[0].tangent, vec![-0.8, 0.6]);
        assert_eq!(updated[1].point, 3);
        assert_eq!(updated[2].weight, 1.);
        assert_eq!(updated[2].tangent, vec![0., 1.]);
        assert!(change.resolve(&source, 4, false, FitMethod::Acad).is_err());
    }
}
