//! Native control points may move during knot insertion. Only free vertices
//! belonging solely to this control polygon may be moved or replaced.
use super::*;
mod shape;
pub use shape::*;
use std::collections::BTreeMap;

use crate::modeling::sketch_guard::{constraint_keys, group, key, point, sketch_constraints};

// A native periodic basis may expose the padded poles and knots. Only
// collapse one period if the homogeneous data reconstruct exactly.
pub(in crate::modeling::nurbs) fn compact<const N: usize>(
    data: &crate::com::SplineData,
) -> Result<Curve<N>> {
    let points = data
        .poles_mm
        .iter()
        .map(|p| std::array::from_fn(|i| p[i]))
        .collect::<Vec<[f64; N]>>();
    let n = points.len();
    ensure!(
        (2..=16).contains(&data.order) && data.order as usize <= n,
        "Invalid native order"
    );
    let order = data.order as usize;
    let weights = data.weights.as_deref();
    if data.periodic && data.knots.len() == n + order {
        let unique = n - order + 1;
        let full = Curve {
            order,
            poles: points,
            knots: data.knots.clone(),
            weights: weights.map_or_else(|| vec![1.; n], |w| w.to_vec()),
            periodic: true,
        };
        ensure!(full.weights.len() == n, "Wrong weight count");
        let cycle = Curve::expand(
            data.order,
            &full.poles[..unique],
            &full.knots[order - 1..=n],
            Some(&full.weights[..unique]),
            true,
        )?;
        cycle.matches_basis(&full)?;
        Ok(cycle)
    } else {
        Curve::expand(data.order, &points, &data.knots, weights, data.periodic)
    }
}

// Build one inverse index per snapshot using native reference keys.
// Read each constraint operand once, even on long control polygons.
fn planar_bindings(rules: &sketch_guard::RuleTable) -> Result<BTreeMap<String, Vec<String>>> {
    let mut found = BTreeMap::<String, Vec<String>>::new();
    for (id, (rule, info)) in rules {
        let fields: &[&str] = match info["type"].as_i64().context("Missing constraint type")? {
            // Ground, horizontal and vertical.
            83901952 | 83902208 | 83904000 => &["Entity"],
            // Horizontal/vertical align, two-point distance.
            83902464 | 83904256 | 83905792 => &["PointOne", "PointTwo"],
            // Coincidence and tangency.
            83900160 | 83903744 => &["EntityOne", "EntityTwo"],
            code => bail!("Cannot identify all bindings for constraint type {code}"),
        };
        for field in fields {
            let links = found.entry(key(&rule.obj(field)?)?).or_default();
            if links.last() != Some(id) {
                links.push(id.clone());
            }
        }
    }
    Ok(found)
}

struct Guard {
    point: Obj,
    location: P3,
    links: Value,
}

struct State {
    sketch: Obj,
    spline: Obj,
    controls: usize,
    incomplete_bindings: Option<String>,
    // Keep native objects alive through the edit and check both reference
    // keys (portable) and COM identity (current apartment).
    vertices: BTreeMap<String, Guard>,
    protected: BTreeMap<String, Value>,
    constraints: BTreeMap<String, (Obj, Value)>,
    state: Value,
}
impl State {
    fn capture(x: &Ctx<'_>, name: &str, spatial: bool, index: i32) -> Result<Self> {
        check::label(name)?;
        check::index(index)?;
        let sketch =
            x.c.obj(if spatial { "Sketches3D" } else { "Sketches" })?
                .item(name)?;
        let spline = sketch
            .obj(if spatial {
                "SketchControlPointSplines3D"
            } else {
                "SketchControlPointSplines"
            })?
            .item(index)?;
        let poly = control::Polygon::read(&spline, 256)?;
        // On planar control splines Constraints can throw E_UNEXPECTED or
        // omit a point ground. Prefer the full parent table. Existing
        // inspection and insertion can use their per-entity fallback.
        // Reshaping requires complete parent bindings for planar curves.
        let (constraints, dims) = sketch_constraints(&sketch, spatial)?;
        let inverse = (!spatial).then(|| planar_bindings(&constraints));
        let incomplete_bindings = match &inverse {
            Some(Err(e)) => Some(format!("{e:#}")),
            _ => None,
        };
        let bindings = |item: &Obj, id: &str| -> Result<Vec<String>> {
            match &inverse {
                Some(Ok(links)) => Ok(links.get(id).cloned().unwrap_or_default()),
                _ => constraint_keys(item, spatial),
            }
        };
        let spline_key = key(&spline)?;
        // Planar polygon edges can omit OwnedBy. Exclude only the exact
        // edges returned by this spline, never lines matching by endpoints.
        let mut sides = Vec::new();
        for i in 1..poly.slots {
            sides.push(spline.indexed("ControlPolygonSide", i)?.identity()?);
        }
        let controls = poly.points.len();
        let mut vertices = BTreeMap::new();
        let mut protected = BTreeMap::new();
        let mut coords = vec![];
        let mut point_keys = vec![];
        let mut ends = Vec::new();
        for field in ["StartSketchPoint", "EndSketchPoint"] {
            let p = spline.optional(field)?;
            ensure!(poly.closed || p.is_some(), "Open curve missing endpoint");
            ends.push(p.as_ref().map(key).transpose()?);
        }
        for (i, p) in poly.points.iter().enumerate() {
            let id = key(p)?;
            point_keys.push(id.clone());
            let location = point(p, spatial)?;
            coords.push(if spatial {
                json!(location)
            } else {
                json!(&location[..2])
            });
            let reference = p.flag("Reference")?;
            let constraints = bindings(p, &id)
                .with_context(|| format!("Read constraints on control point {}", i + 1))?;
            let mut shared = Vec::new();
            for entity in group(p, "AttachedEntities")? {
                if entity.same(&spline)? || sides.contains(&entity.identity()?) {
                    continue;
                }
                // The polygon edges are regenerated by InsertKnot. A line
                // merely connecting the same pair of points is not owned.
                let mut owned = false;
                if let Some(owners) = entity.optional("OwnedBy")? {
                    let count = owners.int("Count")?;
                    ensure!((0..=4096).contains(&count), "Invalid owner count");
                    if count == 1 {
                        owned = owners.item(1)?.same(&spline)?;
                    }
                }
                if !owned {
                    shared.push(key(&entity)?)
                }
            }
            shared.sort();
            let endpoint = ends.iter().flatten().any(|k| k == &id);
            let links = json!({"endpoint":endpoint,"reference":reference,"constraints":constraints,"attached":shared});
            if endpoint || reference || !constraints.is_empty() || !shared.is_empty() {
                protected.insert(id.clone(), json!({"index":i+1,"bindings":links}));
            }
            ensure!(
                vertices
                    .insert(
                        id,
                        Guard {
                            point: p.clone(),
                            location,
                            links
                        }
                    )
                    .is_none(),
                "Duplicate control point binding"
            );
        }
        if !poly.closed {
            ensure!(
                ends[0].as_ref() == point_keys.first() && ends[1].as_ref() == point_keys.last(),
                "Unexpected control endpoint order"
            );
        }
        let signatures = constraints
            .iter()
            .map(|(k, (_, v))| (k, v))
            .collect::<BTreeMap<_, _>>();
        let geometry = spline.obj("Geometry")?;
        let data = geometry.fixed_spline_data(spatial)?;
        let mut blockers = Vec::new();
        let basis = if spatial {
            compact::<3>(&data).map(|c| c.definition())
        } else {
            compact::<2>(&data).map(|c| c.definition())
        };
        let source = basis.unwrap_or_else(|e| {
            blockers.push(format!("Unsupported native basis: {e:#}"));
            Value::Null
        });
        let status = spline.int("ConstraintStatus")?;
        let health = sketch.int("HealthStatus")?;
        if !matches!(status, 51713 | 51714) || health != 11778 {
            blockers.push("Unhealthy sketch or spline".to_owned());
        }
        if spline.flag("Reference")? {
            blockers.push("Reference control spline".to_owned());
        }
        if controls >= 256 || data.poles_mm.len() >= 256 && !data.periodic {
            blockers.push("Control or pole limit reached".to_owned());
        }
        ensure!(poly.closed == data.closed, "Native closure mismatch");
        let eval = geometry.obj("Evaluator")?;
        let range = eval.out_numbers::<2>("GetParamExtents")?;
        ensure!(range[0] < range[1], "Invalid evaluator parameter range");
        let length = spline.number("Length")? * 10.;
        ensure!(length.is_finite() && length > 0., "Invalid spline length");
        let mut state = json!({"document_id":id(x.d)?,"geometry_version":x.c.text("ModelGeometryVersion")?,
            "sketch":sketch.text("Name")?,"spatial":spatial,"index":index,"reference_hash":spline_key,
            "closed":poly.closed,"construction":poly.construction,"periodic":data.periodic,
            "control_count":controls,"control_points_mm":coords,"control_keys":point_keys,"endpoint_keys":ends,
            "protected_points":protected.values().collect::<Vec<_>>(),"constraint_status":status,"sketch_health":health,
            "constraints":constraints.len(),"dimensions":dims,"constraints_hash":references::hash(&serde_json::to_vec(&signatures)?),
            "spline_constraints":bindings(&spline,&spline_key).context("Read constraints on control spline")?,"length_mm":length,
            "native_parameter_range":range,"source":source,"blockers":blockers,"can_insert":blockers.is_empty()});
        state["fingerprint"] = json!(references::hash(&serde_json::to_vec(&state)?));
        Ok(Self {
            incomplete_bindings,
            sketch,
            spline,
            controls,
            vertices,
            protected,
            constraints,
            state,
        })
    }

    fn verify(&self, after: &Self, added: usize) -> Result<()> {
        ensure!(
            self.sketch.same(&after.sketch)? && self.spline.same(&after.spline)?,
            "Control spline was replaced"
        );
        ensure!(
            after.controls == self.controls + added,
            "Unexpected control vertex count"
        );
        for field in [
            "reference_hash",
            "closed",
            "construction",
            "periodic",
            "endpoint_keys",
            "spline_constraints",
        ] {
            ensure!(
                self.state[field] == after.state[field],
                "Changed spline {field}"
            );
        }
        let length = self.state["length_mm"].as_f64().context("Missing length")?;
        let new = after.state["length_mm"]
            .as_f64()
            .context("Missing new length")?;
        ensure!(
            (length - new).abs() <= 1e-5 + 1e-6 * length,
            "Changed length after insertion"
        );
        ensure!(
            self.constraints.len() == after.constraints.len(),
            "Changed constraint count"
        );
        for (id, (obj, v)) in &self.constraints {
            let (current, w) = after
                .constraints
                .get(id)
                .context("Missing original constraint")?;
            ensure!(
                obj.same(current)? && v == w,
                "Constraint or dimension changed during insertion"
            );
        }
        ensure!(
            self.protected.keys().eq(after.protected.keys()),
            "Protected point set changed"
        );
        for (id, p) in &self.vertices {
            if added != 0 && !self.protected.contains_key(id) {
                continue;
            }
            let other = after
                .vertices
                .get(id)
                .context("Missing original control point")?;
            ensure!(
                p.point.same(&other.point)?
                    && distance(p.location, other.location) <= 1e-6
                    && p.links == other.links,
                "Protected point moved or was rebound"
            );
        }
        if added == 0 {
            ensure!(
                self.state == after.state,
                "Control spline state not restored"
            );
        } else {
            ensure!(
                after.state["sketch_health"] == 11778
                    && matches!(
                        after.state["constraint_status"].as_i64(),
                        Some(51713 | 51714)
                    )
                    && !after.spline.flag("Reference")?,
                "Unhealthy or referenced spline after insertion"
            );
        }
        Ok(())
    }
    fn source(&self) -> Result<NurbsSource> {
        serde_json::from_value(self.state["source"].clone()).context("Cannot replay native basis")
    }
}

pub fn inspect_control_spline(a: &Obj, p: ReadControlSpline) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    ensure!(
        !d.flag("RequiresUpdate")?,
        "Update the part before inspecting the spline"
    );
    let c = d.obj("ComponentDefinition")?;
    let version = c.text("ModelGeometryVersion")?;
    let x = Ctx { a, d: &d, c: &c };
    let before = State::capture(&x, &p.sketch, p.spatial, p.index)?;
    let g = before.spline.obj("Geometry")?;
    let audit = before.source().and_then(|s| match s {
        NurbsSource::Planar(n) => n.verify(&g),
        NurbsSource::Spatial(n) => n.verify(&g),
    });
    let mut report = before.state;
    match audit {
        Ok(a) => report["audit"] = a,
        Err(e) => {
            report["can_insert"] = json!(false);
            report["blockers"]
                .as_array_mut()
                .context("Missing blockers")?
                .push(json!(format!("Basis audit: {e:#}")));
        }
    }
    ensure!(
        version == c.text("ModelGeometryVersion")?,
        "Geometry changed during spline inspection"
    );
    Ok(report)
}

impl ControlKnots {
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let before = State::capture(x, &self.sketch, self.spatial, self.index)?;
        if let Some(fp) = &self.fingerprint {
            ensure!(
                before.state["fingerprint"] == *fp,
                "Stale control spline fingerprint. Inspect again"
            );
        }
        ensure!(
            before.state["can_insert"] == true,
            "Control spline unavailable: {}",
            before.state["blockers"]
        );
        ensure!(
            before.controls + self.fractions.len() <= 256,
            "Too many control points after insertion"
        );
        match before.source()? {
            NurbsSource::Planar(n) => self.insert(x, &before, n.expand()?),
            NurbsSource::Spatial(n) => self.insert(x, &before, n.expand()?),
        }
    }
    fn insert<const N: usize>(
        &self,
        x: &Ctx<'_>,
        before: &State,
        source: Curve<N>,
    ) -> Result<Value> {
        let plan = source.sequence(&self.fractions)?;
        let original = source.audit(&before.spline.obj("Geometry")?, &self.fractions, false)?;
        let mut stages = Vec::new();
        let mut state = Value::Null;
        let (lo, hi) = source.domain();
        for (i, (expected, step)) in plan.stages.iter().zip(plan.insertions).enumerate() {
            // Inventor may normalize the interval again after each insertion.
            let evaluator = before.spline.obj("Geometry")?.obj("Evaluator")?;
            let [a, b] = evaluator.out_numbers::<2>("GetParamExtents")?;
            let u = step["parameter"]
                .as_f64()
                .context("Missing knot parameter")?;
            let t = a + (b - a) * ((u - lo) / (hi - lo));
            ensure!(a < t && t < b, "Knot outside native domain");
            before
                .spline
                .call("InsertKnot", vec![t.into()])
                .with_context(|| format!("Native knot insertion {}", i + 1))?;
            before.sketch.call("Solve", vec![])?;
            ensure!(
                bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                    && !x.d.flag("RequiresUpdate")?,
                "Part rebuild failed at knot {}",
                i + 1
            );
            let after = State::capture(x, &self.sketch, self.spatial, self.index)?;
            before.verify(&after, i + 1)?;
            let g = after.spline.obj("Geometry")?;
            let solved = compact::<N>(&g.fixed_spline_data(self.spatial)?)?;
            expected
                .matches_basis(&solved)
                .with_context(|| format!("Unexpected basis after knot {}", i + 1))?;
            let check = expected.audit(&g, &self.fractions, false)?;
            stages.push(json!({"insertion":step,"native_parameter":t,"control_count":after.controls,
                "max_sample_error_mm":check["max_sample_error_mm"],"verified_points":check["verified_points"]}));
            state = after.state;
        }
        let final_curve = plan.stages.last().context("No insertion requested")?;
        Ok(
            json!({"sketch":self.sketch,"index":self.index,"spatial":self.spatial,"before_audit":original,
            "stages":stages,"change":source.compare(final_curve)?,"protected_points_preserved":before.protected.len(),
            "constraints_preserved":before.constraints.len(),"dimensions_preserved":before.state["dimensions"],"after":state}),
        )
    }
}

pub fn probe_control_knots(a: &Obj, p: ControlKnotTrial) -> Result<Value> {
    let job = p.edit;
    job.validate(&mut check::Symbols::external())?;
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let tm = a.obj("TransactionManager")?;
    let version = c.text("ModelGeometryVersion")?;
    ensure!(
        p.geometry_version.is_none_or(|v| v == version),
        "Stale geometry version"
    );
    ensure!(
        d.flag("IsModifiable")?
            && !d.flag("RequiresUpdate")?
            && tm.pending_transaction()?.is_none(),
        "Use an idle updated part"
    );
    let dirty = d.flag("Dirty")?;
    let before = State::capture(&x, &job.sketch, job.spatial, job.index)?;
    let tx = tm.make(
        "StartTransaction",
        vec![d.as_arg(), "MCP control spline trial".into()],
    )?;
    let result = job.execute(&x);
    tx.call("Abort", vec![])
        .context("Control spline rollback failed. Inspect before continuing")?;
    ensure!(
        tm.pending_transaction()?.is_none()
            && id(&active(a)?)? == p.document_id
            && d.flag("Dirty")? == dirty
            && !d.flag("RequiresUpdate")?
            && c.text("ModelGeometryVersion")? == version,
        "Part state differs after rollback"
    );
    before.verify(&State::capture(&x, &job.sketch, job.spatial, job.index)?, 0)?;
    Ok(match result {
        Ok(r) => json!({"fits":true,"trial":r,"rollback_verified":true,"geometry_version":version}),
        Err(e) => {
            json!({"fits":false,"error":format!("{e:#}"),"rollback_verified":true,"geometry_version":version})
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn native_periodic_control_basis_and_invalid_padding() -> Result<()> {
        let points = [
            [0., 2., 1.],
            [1., 0., 3.],
            [3., 2., 4.],
            [3., 5., 5.],
            [1., 4., 2.],
        ];
        let c = Curve::expand(
            4,
            &points,
            &[3., 3.5, 4., 5.2, 6., 7.],
            Some(&[1., 2., 4., 3., 1.]),
            true,
        )?;
        let mut data = crate::com::SplineData {
            order: 4,
            poles_mm: c.poles.clone(),
            knots: c.knots.clone(),
            weights: Some(c.weights.clone()),
            closed: true,
            periodic: true,
            planar: false,
        };
        c.matches_basis(&compact::<3>(&data)?)?;
        data.poles_mm[6][2] += 0.01;
        assert!(compact::<3>(&data).is_err());
        data.poles_mm = points.to_vec();
        data.knots = vec![3., 3.5, 4., 5.2, 6., 7.];
        data.weights = Some(vec![1., 2., 4., 3., 1.]);
        c.matches_basis(&compact::<3>(&data)?)?;
        Ok(())
    }
    #[test]
    fn knot_position_and_multiplicity_checks() -> Result<()> {
        let pts = [[0., 0.], [1., 4.], [3., 7.], [4., 3.], [6., 0.]];
        let src = Curve::expand(
            4,
            &pts,
            &[-2., -2., -2., -2., 0.1, 7., 7., 7., 7.],
            None,
            false,
        )?;
        let f = 2.1 / 9.;
        let plan = src.sequence(&[f, f, 0.02, 0.9])?;
        assert_eq!(plan.insertions[1]["multiplicity_after"], 3);
        assert!(src.sequence(&[f, f, f]).is_err());
        let expected = plan.stages.last().unwrap();
        let mut normalized = expected.clone();
        normalized
            .knots
            .iter_mut()
            .for_each(|u| *u = 0.5 * (*u + 2.));
        normalized.weights.fill(4.);
        expected.matches_basis(&normalized)?;
        let i = normalized.knots.iter().position(|u| *u == 1.05).unwrap();
        normalized.knots[i] -= 1e-12;
        assert!(expected.matches_basis(&normalized).is_err());
        let mut bad = expected.clone();
        bad.poles[2][0] += 0.0001;
        assert!(expected.matches_basis(&bad).is_err());
        bad = expected.clone();
        bad.weights[3] = 0.99;
        assert!(expected.matches_basis(&bad).is_err());
        bad = expected.clone();
        bad.knots[4] += 0.001;
        assert!(expected.matches_basis(&bad).is_err());
        Ok(())
    }
}
