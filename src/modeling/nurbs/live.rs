//! Transactional edits of existing fixed sketch splines. Always resolve
//! the selected entity again, check its source and verify the native result.
use super::*;
mod bounded;

pub(in crate::modeling) fn mounted_span(entity: &Value, tolerance: f64) -> Result<(Value, f64)> {
    let mut def = entity.clone();
    def.as_object_mut()
        .context("Expected a profile span")?
        .remove("kind");
    let input: Nurbs = serde_json::from_value(def)?;
    let target = input.expand()?;
    let Some(plan) = bounded::plan(&target, Some(tolerance))? else {
        return Ok((entity.clone(), 0.));
    };
    let mut mapped = plan.native.definition()["planar"].take();
    mapped["kind"] = json!("nurbs");
    Ok((mapped, plan.bound))
}

request!(ReadNurbs {
    document_id: String,
    sketch: String,
    /// false for a planar sketch, true for a 3D path.
    spatial: bool,
    /// One-based index within fixed splines, excluding fit and control splines.
    index: i32
});
request!(NurbsEdit{
    sketch:String,index:i32,
    /// The complete request reviewed using inventor_refine_nurbs.
    change:NurbsChange,
    /// Required for a curve not created earlier in this recipe.
    fingerprint:Option<String>,
    /// Allow relocation of unshared, unconstrained endpoint points. Defaults to false.
    move_endpoints:Option<bool>,
    /// Opt in for this edit only. For nonuniform weights on an open clamped curve, store the exact rational target in AttributeSets and write a bounded polynomial cubic to the original fixed spline. 0.00001 to 100 mm. Omit to require native geometry. Uniform weights clear any saved target.
    rational_tolerance_mm:Option<f64>
});

pub(super) fn fixed(c: &Obj, sketch: &str, spatial: bool, index: i32) -> Result<(Obj, Obj)> {
    check::label(sketch)?;
    check::index(index)?;
    let s = c
        .obj(if spatial { "Sketches3D" } else { "Sketches" })?
        .item(sketch)?;
    let entity = s
        .obj(if spatial {
            "SketchFixedSplines3D"
        } else {
            "SketchFixedSplines"
        })?
        .item(index)?;
    Ok((s, entity))
}
pub(super) fn snapshot(x: &Ctx<'_>, s: &Obj, f: &Obj, spatial: bool, index: i32) -> Result<Value> {
    let g = f.obj("Geometry")?;
    let native = refine::native_definition(&g, spatial)?;
    let ([order, poles, knots], [rational, periodic, closed, _]) = g.spline_header(spatial)?;
    let reference = f.flag("Reference")?;
    let edge = spatial && f.flag("IsDefinedByEdge")?;
    let mut state = json!({"document_id":id(x.d)?,"geometry_version":x.c.text("ModelGeometryVersion")?,
        "sketch":s.text("Name")?,"spatial":spatial,"index":index,"order":order,
        "pole_count":poles,"knot_count":knots,"rational":rational,"native_periodic":periodic,"closed":closed,
        "construction":f.flag("Construction")?,"reference":reference,"defined_by_edge":edge,
        "length_mm":f.number("Length")?*10.,"source":native,"reference_hash":references::hash(&f.read_key(0)?)});
    bounded::restore(f, &mut state)?;
    let fingerprint = references::hash(&serde_json::to_vec(&state)?);
    state["fingerprint"] = json!(fingerprint);
    Ok(state)
}

pub fn inspect_nurbs(a: &Obj, p: ReadNurbs) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    ensure!(
        !d.flag("RequiresUpdate")?,
        "Rebuild the part before inspecting fixed curves"
    );
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let (s, f) = fixed(&c, &p.sketch, p.spatial, p.index)?;
    let mut state = snapshot(&x, &s, &f, p.spatial, p.index)?;
    let raw = if state["native_source"].is_object() {
        &state["native_source"]
    } else {
        &state["source"]
    };
    let src = serde_json::from_value::<NurbsSource>(raw.clone())?;
    let g = f.obj("Geometry")?;
    let audit = match src {
        NurbsSource::Planar(n) => n.verify(&g),
        NurbsSource::Spatial(n) => n.verify(&g),
    };
    let mut blockers = vec![];
    if state["reference"] == true {
        blockers.push("Reference spline".to_string());
    }
    if state["defined_by_edge"] == true {
        blockers.push("Edge-defined spline requires EditByEdge".to_string());
    }
    match audit {
        Ok(info) => state["audit"] = info,
        Err(e) => blockers.push(format!("Cannot reuse native definition: {e:#}")),
    }
    if record::contains(&f, linked::STORE)? {
        blockers.push("Use spline_link_review to edit this linked segment".to_string());
    }
    state["can_edit"] = json!(blockers.is_empty());
    state["blockers"] = json!(blockers);
    ensure!(
        state["geometry_version"] == c.text("ModelGeometryVersion")?,
        "Geometry changed during inspection"
    );
    Ok(state)
}

impl NurbsEdit {
    pub(in crate::modeling) fn group(&self) -> &'static str {
        match self.change.source {
            NurbsSource::Planar(_) => "sketch",
            NurbsSource::Spatial(_) => "path",
        }
    }
    fn prepare<const N: usize>(&self, source: &Curve<N>) -> Result<Curve<N>> {
        let changed = source.apply_edits(&self.change.edits)?;
        let [a, b] = source.endpoints()?;
        let [u, v] = changed.endpoints()?;
        ensure!(
            (distance(a, b) <= 1e-5) == (distance(u, v) <= 1e-5),
            "A fixed spline must keep its open or closed topology"
        );
        ensure!(
            self.move_endpoints.unwrap_or(false)
                || (distance(a, u) <= 1e-6 && distance(b, v) <= 1e-6),
            "Edit moves an endpoint or seam. Review the preview and set move_endpoints explicitly"
        );
        Ok(changed)
    }
    pub(in crate::modeling) fn validate(&self, s: &mut check::Symbols) -> Result<()> {
        let kind = self.group();
        check::index(self.index)?;
        s.needs(kind, &self.sketch)?;
        if let Some(fp) = &self.fingerprint {
            ensure!(
                fp.len() == 64 && fp.bytes().all(|b| b.is_ascii_hexdigit()),
                "Invalid fixed spline fingerprint"
            );
        }
        let (before, after, cost) = match &self.change.source {
            NurbsSource::Planar(n) => {
                let source = n.expand()?;
                let changed = self.prepare(&source)?;
                (
                    source.definition(),
                    changed.definition(),
                    bounded::plan(&changed, self.rational_tolerance_mm)?
                        .map_or(changed.count(), |p| p.native.count().max(changed.count())),
                )
            }
            NurbsSource::Spatial(n) => {
                let source = n.expand()?;
                let changed = self.prepare(&source)?;
                (
                    source.definition(),
                    changed.definition(),
                    bounded::plan(&changed, self.rational_tolerance_mm)?
                        .map_or(changed.count(), |p| p.native.count().max(changed.count())),
                )
            }
        };
        if let Some(items) = s.fixed_curves.get_mut(&(kind, self.sketch.to_lowercase())) {
            let item = items
                .get_mut(self.index as usize - 1)
                .context("No fixed spline at that index in the recipe")?;
            ensure!(
                *item == before,
                "Source differs from the current recipe spline"
            );
            *item = after;
        } else {
            ensure!(
                self.fingerprint.is_some(),
                "Inspect the existing fixed spline and supply its fingerprint"
            );
        }
        s.budget += cost + self.change.edits.len();
        Ok(())
    }
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        match &self.change.source {
            NurbsSource::Planar(n) => self.apply(x, n.expand()?),
            NurbsSource::Spatial(n) => self.apply(x, n.expand()?),
        }
    }

    fn apply<const N: usize>(&self, x: &Ctx<'_>, source: Curve<N>) -> Result<Value> {
        let next = self.prepare(&source)?;
        let target = ReadNurbs {
            document_id: id(x.d)?,
            sketch: self.sketch.clone(),
            index: self.index,
            spatial: N == 3,
        };
        let (_, f) = fixed(x.c, &self.sketch, N == 3, self.index)?;
        ensure!(
            !record::contains(&f, linked::STORE)?,
            "Use spline_link_review to update a linked segment"
        );
        let strict = match &self.change.source {
            NurbsSource::Planar(n) => n.require_native_periodic,
            NurbsSource::Spatial(n) => n.require_native_periodic,
        };
        if strict == Some(true) {
            ensure!(
                f.obj("Geometry")?.spline_header(N == 3)?.1[1],
                "Selected fixed spline is not natively periodic"
            );
        }
        target.replace_mode(
            x,
            source,
            next,
            self.fingerprint.as_deref(),
            self.rational_tolerance_mm,
        )
    }
}
impl ReadNurbs {
    pub(super) fn replace<const N: usize>(
        &self,
        x: &Ctx<'_>,
        source: Curve<N>,
        next: Curve<N>,
        fingerprint: Option<&str>,
    ) -> Result<Value> {
        self.replace_mode(x, source, next, fingerprint, None)
    }
    fn replace_mode<const N: usize>(
        &self,
        x: &Ctx<'_>,
        source: Curve<N>,
        requested: Curve<N>,
        fingerprint: Option<&str>,
        tolerance: Option<f64>,
    ) -> Result<Value> {
        let spatial = N == 3;
        let (s, f) = fixed(x.c, &self.sketch, spatial, self.index)?;
        let before = snapshot(x, &s, &f, spatial, self.index)?;
        if let Some(fp) = fingerprint {
            ensure!(
                before["fingerprint"] == fp,
                "Stale NURBS fingerprint. Inspect the curve again"
            );
        }
        ensure!(
            before["reference"] == false && before["defined_by_edge"] == false,
            "Cannot edit projected, referenced or edge-defined splines"
        );
        let prior = bounded::original(&source, &before)?;
        let fitted = bounded::plan(&requested, tolerance)?;
        let next = fitted.as_ref().map_or(&requested, |p| &p.native);
        let tg = x.a.obj("TransientGeometry")?;
        let native = before["native_periodic"] == true;
        let proposed = next.create_checked(&tg, native)?;
        let original = f.obj("Geometry")?;
        let fractions = [0., 0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.];
        prior
            .audit(&original, &fractions, false)
            .context("Expected source does not match the current spline")?;
        verify_data(&prior.create_checked(&tg, native)?, &original, spatial)?;
        next.verify_checked(&proposed, native, &fractions, false)?;
        let mut args = vec![proposed.as_arg()];
        let mut endpoints: Vec<(&str, Obj)> = vec![];
        let keys = ["StartSketchPoint", "EndSketchPoint"];
        let old = source.endpoints()?;
        let new = next.endpoints()?;
        for (i, key) in keys.iter().enumerate() {
            let Some(point) = f.optional(key)? else {
                ensure!(
                    before["closed"] == true,
                    "Missing endpoint on an open fixed spline"
                );
                args.push(crate::com::missing());
                continue;
            };
            let same_seam = if let Some((_, first)) = endpoints.first() {
                first.same(&point)?
            } else {
                false
            };
            ensure!(
                !same_seam || distance(new[0], new[1]) <= 1e-6,
                "Shared seam must stay coincident"
            );
            if !same_seam && distance(old[i], new[i]) > 1e-6 {
                let attached = point.obj("AttachedEntities")?;
                ensure!(
                    !point.flag("Reference")?
                        && attached.int("Count")? == 1
                        && attached.item(1)?.same(&f)?
                        && point
                            .obj(if spatial {
                                "Constraints3D"
                            } else {
                                "Constraints"
                            })?
                            .int("Count")?
                            == 0,
                    "Cannot relocate a referenced, constrained or shared endpoint"
                );
                let to = if spatial {
                    x.p3(new[i])?
                } else {
                    x.p2([new[i][0], new[i][1]])?
                };
                point.call("MoveTo", vec![to.as_arg()])?;
            }
            args.push(point.as_arg());
            endpoints.push((*key, point));
        }
        // Fixed spline Edit can drop a rational basis. For a weight-only
        // change with unchanged endpoints, use the writable 3D Geometry
        // property or a shape-preserving intermediate basis in 2D. The
        // exact original parameterization must pass readback below.
        let rational = next.weights.iter().any(|w| *w != next.weights[0]);
        let use_weight_path = rational
            && !native
            && !next.periodic
            && source.poles == next.poles
            && source.knots == next.knots
            && source.weights != next.weights
            && endpoints.len() == 2;
        let mut method = if fitted.is_some() {
            "bounded_cubic"
        } else {
            "edit"
        };
        if use_weight_path && spatial {
            f.set_ref("Geometry", &proposed)?;
            method = "geometry";
        } else {
            if use_weight_path && next.count() < 256 {
                let (lo, hi) = next.domain();
                let spans = next.knots.windows(2).filter(|a| a[0] >= lo && a[1] <= hi);
                let span = spans
                    .max_by(|a, b| (a[1] - a[0]).total_cmp(&(b[1] - b[0])))
                    .context("No splittable knot span")?;
                let extra = next.inserted(span[0] + (span[1] - span[0]) * 0.5)?;
                let transient = extra.create_checked(&tg, false)?;
                extra.verify_checked(&transient, false, &fractions, false)?;
                f.call(
                    "Edit",
                    vec![
                        transient.as_arg(),
                        endpoints[0].1.as_arg(),
                        endpoints[1].1.as_arg(),
                    ],
                )?;
                s.call("Solve", vec![])?;
                for (name, pt) in &endpoints {
                    ensure!(
                        pt.same(&f.obj(name)?)?,
                        "Endpoint binding changed during rational refinement"
                    );
                }
                method = "refine_and_edit";
            }
            f.call("Edit", args)?;
        }
        s.call("Solve", vec![])?;
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                && !x.d.flag("RequiresUpdate")?,
            "Downstream rebuild failed after fixed spline edit"
        );
        let (current, edited) = fixed(x.c, &self.sketch, spatial, self.index)?;
        ensure!(
            s.same(&current)? && f.same(&edited)?,
            "Spline entity identity changed"
        );
        for (key, pt) in endpoints {
            ensure!(
                pt.same(&edited.obj(key)?)?,
                "Spline endpoint binding changed"
            );
        }
        let g = edited.obj("Geometry")?;
        let audit = next.verify_checked(&g, native, &fractions, false)?;
        verify_data(&proposed, &g, spatial)?;
        bounded::store(&edited, &requested, fitted.as_ref(), &before)?;
        let after = snapshot(x, &current, &edited, spatial, self.index)?;
        ensure!(
            after["native_source"].is_object() == fitted.is_some()
                && (fitted.is_none() || after["source"] == requested.definition()),
            "Rational record did not round trip"
        );
        ensure!(
            after["closed"] == before["closed"]
                && after["construction"] == before["construction"]
                && after["reference"] == false
                && after["defined_by_edge"] == false,
            "Fixed spline topology or ownership changed"
        );
        Ok(
            json!({"sketch":self.sketch,"index":self.index,"spatial":spatial,
          "basis_write":method,"before_length_mm":before["length_mm"],"after":after,"audit":audit,"change":source.compare(&requested)?,"result":requested.definition()}),
        )
    }
}

// Inventor may affine-normalize the knot domain or rescale all rational
// weights by a common factor. Both transformations preserve the curve.
pub(super) fn verify_data(expected: &Obj, actual: &Obj, spatial: bool) -> Result<()> {
    verify_arrays(
        &expected.fixed_spline_data(spatial)?,
        &actual.fixed_spline_data(spatial)?,
    )
}
pub(super) fn verify_arrays(a: &crate::com::SplineData, b: &crate::com::SplineData) -> Result<()> {
    ensure!(
        a.order == b.order
            && a.closed == b.closed
            && a.periodic == b.periodic
            && a.poles_mm.len() == b.poles_mm.len()
            && a.knots.len() == b.knots.len(),
        "Fixed spline order, pole count, knot count or closure changed"
    );
    for data in [a, b] {
        if let Some(w) = &data.weights {
            ensure!(
                w.len() == data.poles_mm.len() && w.iter().all(|v| v.is_finite() && *v > 0.),
                "Invalid native weights"
            );
        }
    }
    for (k, (p, q)) in a.poles_mm.iter().zip(&b.poles_mm).enumerate() {
        ensure!(
            distance(*p, *q) <= 1e-6 + norm(*p) * 1e-11,
            "Native pole {} differs",
            k + 1
        );
        let w = |s: &crate::com::SplineData| s.weights.as_ref().map_or(1., |v| v[k] / v[0]);
        let (u, v) = (w(a), w(b));
        ensure!(
            u > 0. && v > 0. && (u - v).abs() <= 1e-9 * u.max(v),
            "Native weight {} differs",
            k + 1
        );
    }
    let normalized = |s: &crate::com::SplineData, i: usize| {
        let origin = s.knots[0];
        (s.knots[i] - origin) / (s.knots[s.knots.len() - 1] - origin)
    };
    for i in 0..a.knots.len() {
        ensure!(
            (normalized(a, i) - normalized(b, i)).abs() <= 1e-10,
            "Native knot {} differs",
            i + 1
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn accept_only_equivalent_native_arrays() {
        let curve = || crate::com::SplineData {
            order: 3,
            poles_mm: vec![[1., 2., 3.], [4., 5., 6.], [7., 8., 4.], [9., 10., 1.]],
            knots: vec![0., 0., 0., 0.5, 1., 1., 1.],
            weights: Some(vec![1., 2., 1., 3.]),
            periodic: false,
            closed: false,
            planar: false,
        };
        let a = curve();
        let mut b = curve();
        b.knots.iter_mut().for_each(|v| *v = *v * 2. - 3.);
        b.weights = Some(vec![2., 4., 2., 6.]);
        verify_arrays(&a, &b).unwrap();
        b.knots[3] += 0.01;
        assert!(verify_arrays(&a, &b).is_err());
        let mut b = curve();
        b.weights = Some(vec![2., 4., 2., 6.01]);
        assert!(verify_arrays(&a, &b).is_err());
        b.weights = Some(vec![-1., -2., -1., -3.]);
        assert!(verify_arrays(&a, &b).is_err());
        let mut b = curve();
        b.closed = true;
        assert!(verify_arrays(&a, &b).is_err());
        b.closed = false;
        b.poles_mm[2][2] += 0.001;
        assert!(verify_arrays(&a, &b).is_err());
    }
}
