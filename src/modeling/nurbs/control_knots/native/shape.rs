//! Convert a requested NURBS shape to editable native polynomial control
//! points on a common refinement. Never claim a native knot was deleted or
//! a weight was written when only the corresponding shape was realized.
use super::*;
mod ground;
mod solve;

request!(#[derive(serde::Serialize)] SplineLength {
    name:String,
    parameter_key:String,
    expected_expression:String,
    /// All direct readers in the order returned by inventor_inspect_control_spline.
    reader_keys:Vec<String>,
    /// New positive literal value for this independent user length.
    value_mm:f64
});

request!(
    #[derive(serde::Serialize)]
    LinkedDimension {
        parameter_key: String,
        name: String,
        expected_expression: String,
        /// Required solved value. Linked native formulas are never overwritten.
        value_mm: f64
    }
);

request!(ControlShape {
    document_id:String, geometry_version:String,
    sketch:String,spatial:bool,index:i32,
    /// Current inventor_inspect_control_spline fingerprint.
    fingerprint:String,
    /// True removes free interior controls and reconstructs the exact requested cubic basis on the same spline. Interior control keys can change. No nonuniform weights. Default false keeps excess knots and permits bounded approximation.
    #[serde(default)]
    native_basis: bool,
    /// With native_basis, keep grounded interior controls and their original constraint keys. Reject incompatible knot sequences.
    #[serde(default)]
    preserve_grounded: bool,
    /// With native_basis, preserve bound interiors including point distances, planar alignments and shared lines. Requires a saved clean IPT. Exclusive with preserve_grounded.
    #[serde(default)]
    preserve_bindings: bool,
    /// With preserve_bindings, move interior controls in place using set_pole only. Recompute attached point distances, writing only independent literal millimeter drivers. All identities, endpoints, alignments, grounds and other dimension values must survive.
    #[serde(default)]
    solve_bindings: bool,
    /// With solve_bindings, permit formulas between the changed point distances on this one spline. Request all dependent point targets. Only independent literal mm values are written, and the original native expressions must produce the requested distances.
    #[serde(default)]
    preserve_formulas: bool,
    /// With preserve_formulas, change up to 16 inspected independent user lengths. Include all affected point distances in edits. Use linked_dimensions for external readers.
    #[serde(default)]
    user_lengths: Vec<SplineLength>,
    /// Review every external mm formula in the changed graph, including dimensions of other sketches or features in this part. Use linked_user_lengths for roots.
    #[serde(default)]
    linked_dimensions: Vec<LinkedDimension>,
    /// NURBS edits using the inspected source. Endpoints must stay fixed.
    edits:Vec<NurbsOp>,
    /// Maximum permitted error relative to the requested shape, in mm.
    tolerance_mm:f64,
    /// A successful preview reports how many extra native knots will remain.
    #[serde(default)]
    commit:bool
});
struct Common<const N: usize> {
    actual: Curve<N>,
    fractions: Vec<f64>,
    report: Value,
}
fn to_xyz<const N: usize>(p: &[f64; N]) -> P3 {
    [p[0], p[1], p.get(2).copied().unwrap_or(0.)]
}
fn missing(left: &[f64], right: &[f64]) -> Vec<f64> {
    let mut v = vec![];
    let mut j = 0;
    for &k in left {
        while j < right.len() && right[j] < k {
            j += 1
        }
        if j < right.len() && right[j] == k {
            j += 1
        } else {
            v.push(k)
        }
    }
    v
}
impl<const N: usize> Curve<N> {
    fn native_target(&self, edits: &[NurbsOp], tolerance: f64) -> Result<Common<N>> {
        ensure!(
            !self.periodic && self.order == 4 && self.weights.iter().all(|w| *w == self.weights[0]),
            "Native basis changes require an open cubic polynomial control spline"
        );
        ensure!(
            (1e-5..=100.).contains(&tolerance),
            "Invalid shape tolerance"
        );
        let (target, removals) = self.traced_edits(edits)?;
        ensure!(
            target.weights.iter().all(|w| *w == self.weights[0]),
            "The native control spline cannot store a changed weight. Omit native_basis for bounded polynomial approximation."
        );
        let [start, end] = self.endpoints()?;
        let [a, b] = target.endpoints()?;
        ensure!(
            distance(start, a) < 1e-7 && distance(end, b) < 1e-7 && distance(start, end) > 1e-5,
            "Keep distinct, fixed spline endpoints"
        );
        let (lo, hi) = self.domain();
        let old = &self.knots[self.order..self.count()];
        let new = &target.knots[target.order..target.count()];
        let reset = !missing(old, new).is_empty();
        // Inventor resets the complete knot vector to a uniform one on
        // SketchPoint.Delete. Return to a Bezier first so there are no
        // unrequested interior knots when the specified basis is restored.
        let remove_count = if reset { old.len() } else { 0 };
        let insert = if reset {
            new.to_vec()
        } else {
            missing(new, old)
        };
        ensure!(target.count() < 256, "Native edit exceeds 255 controls");
        let fractions = insert
            .iter()
            .map(|u| (u - lo) / (hi - lo))
            .collect::<Vec<_>>();
        let report = json!({"requested":target.definition(),"native_target":target.definition(),
            "native_basis":true,"removed_control_count":remove_count,"retained_knots":[],
            "removed_knot_values":missing(old,new),"additional_knots":insert,
            "removals":removals,"polynomial_bound_mm":0.0,"target_error_limit_mm":tolerance,
            "scope":"Original cubic spline and endpoints. Interior control identities may change. Knot positions and multiplicities are checked in normalized parameter space, including after Inventor reparameterizes the domain."});
        Ok(Common {
            actual: target,
            fractions,
            report,
        })
    }
    fn control_target(&self, edits: &[NurbsOp], tolerance: f64) -> Result<Common<N>> {
        ensure!(
            !self.periodic && self.weights.iter().all(|w| *w == self.weights[0]),
            "Expected an open polynomial control spline"
        );
        ensure!(
            (1e-5..=100.).contains(&tolerance),
            "Use tolerance_mm from 0.00001 to 100"
        );
        let (target, removals) = self.traced_edits(edits)?;
        let [a, b] = self.endpoints()?;
        let [p, q] = target.endpoints()?;
        ensure!(
            distance(a, p) < 1e-7 && distance(b, q) < 1e-7 && distance(a, b) > 1e-5,
            "Keep the two distinct endpoints"
        );
        let mut refined = target.clone();
        let retained = missing(&self.knots, &target.knots);
        for &t in &retained {
            refined = refined.inserted(t)?;
        }
        let mut inserted = missing(&target.knots, &self.knots);
        let (lo, hi) = self.domain();
        loop {
            ensure!(
                inserted.len() <= 32 && refined.count() < 256,
                "Cannot meet tolerance within 32 additional knots"
            );
            let mut actual = refined.clone();
            actual.weights.fill(1.);
            let bound = refined.same_basis_bound(&actual)?;
            let padded = bound + 2e-6;
            if padded <= tolerance {
                let fractions = inserted.iter().map(|t| (t - lo) / (hi - lo)).collect();
                let report = json!({"requested":target.definition(),"native_target":actual.definition(),"retained_knots":retained,
                    "additional_knots":inserted,"removals":removals,"polynomial_bound_mm":bound,
                    "target_error_limit_mm":tolerance,"scope":"Matches target geometry on a refined polynomial basis. Redundant native knots remain. No native weight setter is used."});
                return Ok(Common {
                    actual,
                    fractions,
                    report,
                });
            }
            let mids = refined
                .knots
                .windows(2)
                .filter(|u| u[0] < u[1])
                .map(|u| (u[0] + u[1]) / 2.)
                .collect::<Vec<_>>();
            ensure!(
                inserted.len() + mids.len() <= 32,
                "Cannot meet tolerance within 32 additional knots"
            );
            for t in mids {
                refined = refined.inserted(t)?;
                inserted.push(t);
            }
        }
    }
}

impl ControlShape {
    fn keep_points(&self) -> bool {
        self.preserve_grounded || self.preserve_bindings
    }
    fn verify_points(&self, before: &State, after: &State) -> Result<()> {
        ground::verify(before, after)?;
        if !self.solve_bindings {
            lengths::confirm(before, after, &[])?;
            lengths::linked_changes(before, after, &[])?;
        }
        if self.preserve_bindings {
            attachments::verify(before, after)?;
        }
        Ok(())
    }
    fn read(&self, x: &Ctx<'_>) -> Result<State> {
        ensure!(
            self.linked_dimensions.is_empty()
                || (self.preserve_formulas && self.linked_dimensions.len() <= 48),
            "Use preserve_formulas with up to 48 external formulas"
        );
        ensure!(
            self.user_lengths.is_empty()
                || (self.preserve_formulas && self.user_lengths.len() <= 16),
            "Use preserve_formulas with at most 16 independent user lengths"
        );
        ensure!(
            !self.preserve_formulas || self.solve_bindings,
            "preserve_formulas requires solve_bindings"
        );
        ensure!(
            !self.solve_bindings
                || (self.preserve_bindings
                    && self
                        .edits
                        .iter()
                        .all(|edit| matches!(edit, NurbsOp::SetPole { .. }))),
            "solve_bindings requires preserve_bindings and set_pole edits only"
        );
        let s = State::capture(x, &self.sketch, self.spatial, self.index)?;
        if let Some(reason) = &s.incomplete_bindings {
            bail!("Cannot validate control spline attachments: {reason}");
        }
        ensure!(
            s.state["can_insert"] == true
                && s.state["closed"] == false
                && (s.protected.len() == 2 || self.keep_points()),
            "Use an open spline with free interior controls or opt into compatible protected controls"
        );
        if self.preserve_bindings {
            ensure!(
                self.native_basis && !self.preserve_grounded,
                "Use preserve_bindings with native_basis and without preserve_grounded"
            );
            ensure!(
                s.attachments.is_some(),
                "Unsupported point associations: {}",
                s.state["bindings_blocker"]
            );
        } else if self.preserve_grounded {
            ensure!(self.native_basis, "preserve_grounded requires native_basis");
            ground::check_state(&s, self.spatial)?;
        }
        let keys: Vec<String> = serde_json::from_value(s.state["spline_constraints"].clone())?;
        for id in keys {
            let (rule, _) = s.constraints.get(&id).context("Missing spline binding")?;
            ensure!(
                if self.spatial {
                    s.state["spatial_guard"].is_string() && rule.int("Type")? == 83942144
                } else {
                    rule.int("Type")? == 83900160
                },
                "Only endpoint coincidence is supported"
            );
            let a = rule.obj("EntityOne")?;
            let b = rule.obj("EntityTwo")?;
            let other = if a.same(&s.spline)? {
                b
            } else {
                ensure!(b.same(&s.spline)?, "Unknown spline reference");
                a
            };
            ensure!(
                other.same(&s.spline.obj("StartSketchPoint")?)?
                    || other.same(&s.spline.obj("EndSketchPoint")?)?,
                "Coincident relation outside the spline endpoints"
            );
        }
        Ok(s)
    }
    fn reset_basis<const N: usize>(
        &self,
        x: &Ctx<'_>,
        before: &State,
        deletes: &[usize],
    ) -> Result<State> {
        ensure!(
            deletes.len() <= 32 && before.controls >= deletes.len() + 4,
            "Unexpected native control count"
        );
        let mut s = self.read(x)?;
        for (i, &which) in deletes.iter().enumerate() {
            ensure!(
                (2..s.controls).contains(&which),
                "Refusing to delete an endpoint"
            );
            let pt = s.spline.indexed("ControlPoint", which as i32)?;
            let id = key(&pt)?;
            ensure!(
                s.vertices.contains_key(&id) && !s.protected.contains_key(&id),
                "Cannot remove a bound control"
            );
            pt.call("Delete", vec![])
                .context("Native control removal failed")?;
            s.sketch.call("Solve", vec![])?;
            ensure!(
                bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                    && !x.d.flag("RequiresUpdate")?,
                "Intermediate control polygon did not rebuild"
            );
            s = self.read(x)?;
            if self.keep_points() {
                self.verify_points(before, &s)?;
            }
            ensure!(
                before.sketch.same(&s.sketch)?
                    && before.spline.same(&s.spline)?
                    && s.controls + i + 1 == before.controls
                    && !s.vertices.contains_key(&id)
                    && s.state["endpoint_keys"] == before.state["endpoint_keys"]
                    && s.state["constraints_hash"] == before.state["constraints_hash"]
                    && s.state["reference_hash"] == before.state["reference_hash"],
                "Spline identity, vertex count or bindings changed during removal"
            );
            let data = compact::<N>(&s.spline.obj("Geometry")?.fixed_spline_data(self.spatial)?)?;
            ensure!(
                data.order == 4 && !data.periodic && data.count() == s.controls,
                "Unexpected reduced basis"
            );
        }
        Ok(s)
    }
    fn apply<const N: usize>(
        &self,
        x: &Ctx<'_>,
        before: &State,
        source: Curve<N>,
    ) -> Result<Value> {
        let Common {
            actual,
            mut fractions,
            mut report,
        } = if self.native_basis {
            source.native_target(&self.edits, self.tolerance_mm)?
        } else {
            source.control_target(&self.edits, self.tolerance_mm)?
        };
        if self.solve_bindings {
            return solve::apply(self, x, before, &actual, report);
        }
        let removed = if self.native_basis && !missing(&source.knots, &actual.knots).is_empty() {
            source.count() - source.order
        } else {
            0
        };
        let mut deletes = vec![3; removed];
        if self.keep_points() {
            ensure!(
                source.count() == before.controls && before.controls == before.vertices.len(),
                "Need a direct pole map"
            );
            let ids: Vec<String> = serde_json::from_value(before.state["control_keys"].clone())?;
            let held = ids
                .iter()
                .map(|k| before.protected.contains_key(k))
                .collect::<Vec<_>>();
            let plan = ground::plan(&source, &actual, &held, removed > 0)?;
            deletes = plan.deletes;
            fractions = plan.insertions;
            let (lo, hi) = actual.domain();
            report["additional_knots"] = json!(
                fractions
                    .iter()
                    .map(|t| lo + (hi - lo) * t)
                    .collect::<Vec<_>>()
            );
            report["removed_control_count"] = json!(deletes.len());
            report["deleted_control_indices"] = json!(deletes);
            if self.preserve_bindings {
                report["bound_control_count"] = json!(before.protected.len() - 2);
                report["preserved_dimensions"] = before.state["dimensions"].clone();
                report["bindings_hash"] = before.state["bindings_hash"].clone();
            } else {
                report["grounded_control_count"] = json!(before.protected.len() - 2);
            }
        }
        // Check the actual plan. A retained uniform sub-basis can avoid
        // nearly all the operations of a full Bezier reset.
        ensure!(deletes.len() <= 32, "Native edit exceeds 32 deletions");
        if !fractions.is_empty() {
            positions(&fractions)?;
        }
        let job = ControlKnots {
            sketch: self.sketch.clone(),
            spatial: self.spatial,
            index: self.index,
            fingerprint: None,
            fractions,
        };
        if !deletes.is_empty() {
            ensure!(
                before.controls == source.count(),
                "Unsupported pole mapping"
            );
            let reduced = self.reset_basis::<N>(x, before, &deletes)?;
            if !job.fractions.is_empty() {
                let base = compact::<N>(
                    &reduced
                        .spline
                        .obj("Geometry")?
                        .fixed_spline_data(self.spatial)?,
                )?;
                job.insert(x, &reduced, base)?;
            }
        } else if !job.fractions.is_empty() {
            job.insert(x, before, source)?;
        }
        let current = self.read(x)?;
        if self.keep_points() {
            self.verify_points(before, &current)?;
        }
        let poly = control::Polygon::read(&current.spline, 256)?;
        let basis = compact::<N>(
            &current
                .spline
                .obj("Geometry")?
                .fixed_spline_data(self.spatial)?,
        )?;
        ensure!(
            poly.points.len() == basis.poles.len() && actual.poles.len() == basis.poles.len(),
            "The native control polygon is not a direct pole array"
        );
        for (p, q) in poly.points.iter().zip(&basis.poles) {
            ensure!(
                distance(point(p, self.spatial)?, to_xyz(q)) < 1e-6,
                "Unsupported native control polygon mapping"
            );
        }
        let mut count = 0;
        for (i, (pt, pole)) in poly.points.iter().zip(&actual.poles).enumerate() {
            let p = to_xyz(pole);
            if distance(point(pt, self.spatial)?, p) < 1e-8 {
                continue;
            }
            ensure!(
                i > 0 && i + 1 < poly.points.len() && !current.protected.contains_key(&key(pt)?),
                "Protected control point"
            );
            let to = if self.spatial {
                x.p3(p)?
            } else {
                x.p2([p[0], p[1]])?
            };
            pt.call("MoveTo", vec![to.as_arg()])?;
            count += 1;
        }
        current.sketch.call("Solve", vec![])?;
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                && !x.d.flag("RequiresUpdate")?,
            "Failed to solve revised control polygon"
        );
        let after = self.read(x)?;
        if self.keep_points() {
            self.verify_points(before, &after)?;
        }
        ensure!(
            before.spline.same(&after.spline)?
                && current.state["control_keys"] == after.state["control_keys"],
            "Control vertices or spline replaced"
        );
        for field in [
            "reference_hash",
            "endpoint_keys",
            "construction",
            "constraints_hash",
            "spline_constraints",
        ] {
            ensure!(before.state[field] == after.state[field], "Changed {field}");
        }
        for id in before.protected.keys() {
            let a = before
                .vertices
                .get(id)
                .context("Missing original endpoint")?;
            let b = after.vertices.get(id).context("Missing control endpoint")?;
            ensure!(
                a.point.same(&b.point)?
                    && a.links == b.links
                    && distance(a.location, b.location) < 1e-6,
                "Control endpoint moved or was rebound"
            );
        }
        self.finish(after, &actual, report, count)
    }
    fn finish<const N: usize>(
        &self,
        after: State,
        actual: &Curve<N>,
        mut report: Value,
        count: usize,
    ) -> Result<Value> {
        let geometry = after.spline.obj("Geometry")?;
        let native = compact::<N>(&geometry.fixed_spline_data(self.spatial)?)?;
        actual.matches_basis(&native)?;
        let shift = actual
            .poles
            .iter()
            .zip(&native.poles)
            .map(|(p, q)| distance(to_xyz(p), to_xyz(q)))
            .fold(0., f64::max);
        let bound = report["polynomial_bound_mm"]
            .as_f64()
            .context("Missing error bound")?
            + shift;
        ensure!(
            bound <= self.tolerance_mm,
            "Control shape error above tolerance"
        );
        report["verified_basis_bound_mm"] = json!(bound);
        report["native_audit"] = actual.audit(&geometry, &[0.13, 0.37, 0.59, 0.81], false)?;
        report["after"] = after.state;
        report["points_moved"] = json!(count);
        Ok(report)
    }
}
pub fn reshape_control(a: &Obj, p: ControlShape) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let original = p.read(&x)?;
    ensure!(
        original.state["fingerprint"] == p.fingerprint
            && original.state["geometry_version"] == p.geometry_version,
        "Stale control shape"
    );
    let apply = |q: &Ctx<'_>| {
        let s = p.read(q)?;
        ensure!(
            s.state["source"] == original.state["source"],
            "Control basis changed during trial"
        );
        if p.preserve_bindings {
            ensure!(
                s.state["bindings_hash"] == original.state["bindings_hash"]
                    && s.state["user_lengths"] == original.state["user_lengths"]
                    && s.state["linked_dimensions"] == original.state["linked_dimensions"]
                    && s.state["linked_user_lengths"] == original.state["linked_user_lengths"],
                "Point attachments changed before edit"
            );
        }
        if p.keep_points() && q.d.same(x.d)? {
            original.verify(&s, 0)?;
        }
        match s.source()? {
            NurbsSource::Planar(n) => p.apply(q, &s, n.expand()?),
            NurbsSource::Spatial(n) => p.apply(q, &s, n.expand()?),
        }
    };
    let label = "MCP reshape control spline";
    let result = if p.preserve_bindings {
        crate::modeling::cage::verified_trial(&x, label, p.commit, apply)?
    } else {
        crate::modeling::ipt_trial::edit(&x, label, p.commit, apply)?
    };
    if !p.commit {
        original.verify(&p.read(&x)?, 0)?
    }
    Ok(result)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn native_edits_rebuild_the_requested_basis_instead_of_the_union() -> Result<()> {
        let base = Curve::expand(
            4,
            &[[0., 0.], [0., 5.], [5., 5.], [5., 0.]],
            &[1., 1., 1., 1., 2., 2., 2., 2.],
            None,
            false,
        )?;
        let c = base.inserted(1.25)?.inserted(1.75)?;
        let move1 = c.native_target(
            &[NurbsOp::SetKnot {
                index: 5,
                value: 1.5,
            }],
            0.001,
        )?;
        assert_eq!(move1.fractions, vec![0.5, 0.75]);
        assert_eq!(move1.report["removed_control_count"], 2);
        assert_eq!(move1.report["removed_knot_values"], json!([1.25]));
        let reduced = c.native_target(
            &[NurbsOp::RemoveKnot {
                index: 6,
                tolerance_mm: None,
            }],
            1e-5,
        )?;
        assert_eq!(reduced.fractions, vec![0.25]);
        base.inserted(1.25)?.matches_basis(&reduced.actual)?;
        let repeated = c.native_target(&[NurbsOp::InsertKnot { value: 1.75 }], 0.01)?;
        assert_eq!(repeated.report["removed_control_count"], 0);
        assert_eq!(repeated.fractions, vec![0.75]);
        assert!(
            base.native_target(
                &[NurbsOp::SetWeight {
                    index: 2,
                    weight: 1.5
                }],
                0.1
            )
            .is_err()
        );
        assert!(
            base.native_target(
                &[NurbsOp::SetPole {
                    index: 1,
                    point_mm: vec![1., 0.]
                }],
                1.
            )
            .is_err()
        );
        Ok(())
    }
    #[test]
    fn common_knots_and_bounded_weight_conversion() -> Result<()> {
        let curve = Curve::expand(
            4,
            &[[0., 0.], [4., 8.], [12., 10.], [18., 0.]],
            &[0., 0., 0., 0., 1., 1., 1., 1.],
            None,
            false,
        )?;
        let original = curve.inserted(0.5)?;
        let base = original.control_target(
            &[NurbsOp::RemoveKnot {
                index: 5,
                tolerance_mm: None,
            }],
            1e-5,
        )?;
        assert!(base.fractions.is_empty());
        original.matches_basis(&base.actual)?;
        let moved = original.control_target(
            &[NurbsOp::SetKnot {
                index: 5,
                value: 0.6,
            }],
            1e-5,
        )?;
        assert_eq!(moved.fractions, vec![0.6]);
        let edits = [NurbsOp::SetWeight {
            index: 2,
            weight: 1.12,
        }];
        let weighted = curve.control_target(&edits, 0.05)?;
        let target = curve.apply_edits(&edits)?;
        for i in 0..=250 {
            let u = i as f64 / 250.;
            assert!(distance(weighted.actual.value(u)?, target.value(u)?) <= 0.05);
        }
        Ok(())
    }
}
