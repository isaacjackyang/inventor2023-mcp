//! A point shared by a line, arc and spline contributes one pair of XY variables.
//! Only an open, clamped control spline has a known terminal direction offline.
use super::*;

impl SketchNetwork {
    pub(super) fn controls(&self) -> &[ControlSpec] {
        self.control_splines.as_deref().unwrap_or_default()
    }
    pub(super) fn fits(&self) -> &[FitSpline] {
        self.fit_splines.as_deref().unwrap_or_default()
    }
    pub(super) fn ground_vertices(&self, ids: &[usize]) -> Result<Vec<Row>> {
        let mut rows = Vec::with_capacity(2 * ids.len());
        for &point in ids {
            rows.extend(self.rows(Ground { point })?);
        }
        Ok(rows)
    }
    pub(super) fn open_controls(&self, id: usize) -> Result<&[usize]> {
        let s = index(self.controls(), id)?;
        ensure!(
            !s.closed(),
            "Closed control spline {id} has no endpoint for tangency"
        );
        Ok(s.points())
    }
    pub(super) fn edge_normal(&self, pair: [usize; 2]) -> Result<(P2, Row)> {
        // Normal and tangent rotate together, including at a reversed joint.
        Ok((rot(unit(self.vector(pair)?)?), self.omega(pair)?))
    }
    fn vertices(&self, ids: &[usize], basis: &Basis) -> Result<Vec<Value>> {
        ids.iter()
            .map(|&point| {
                let mobile = |axis| -> Result<bool> {
                    Ok(norm(&basis.remainder(self.gradient(&[(point, axis)])?)) > RANK)
                };
                Ok(json!({"point":point,"x":mobile([1.,0.])?,"y":mobile([0.,1.])?}))
            })
            .collect()
    }
    fn edges(
        &self,
        pairs: impl Iterator<Item = [usize; 2]>,
        basis: &Basis,
    ) -> Result<(Vec<Value>, f64)> {
        let mut total = 0.;
        let mut edges = vec![];
        for points in pairs {
            let d = self.vector(points)?;
            let mm = len(d);
            let direction = unit(d)?;
            let length_mobile = norm(&basis.remainder(self.length(points)?)) > RANK;
            let direction_mobile = norm(&basis.remainder(self.omega(points)?)) > RANK;
            total += mm;
            edges.push(json!({"points":points,"mm":mm,"direction":direction,
                "length_mobile":length_mobile,"direction_mobile":direction_mobile}));
        }
        Ok((edges, total))
    }
    pub(super) fn spline_mobility(&self, basis: &Basis) -> Result<(Vec<Value>, Vec<Value>)> {
        let mut controls = vec![];
        for (i, c) in self.controls().iter().enumerate() {
            let (edges, total) = self.edges(c.edges(), basis)?;
            let terminal = |idx: usize, key: &str| (!c.closed()).then(|| &edges[idx][key]);
            let last = edges.len() - 1;
            controls.push(json!({"spline":i+1,"closed":c.closed(),"construction":c.construction(),
                "controls":self.vertices(c.points(),basis)?,"polygon_edges":edges,"control_polygon_mm":total,
                "start_direction":terminal(0,"direction"),"end_direction":terminal(last,"direction"),
                "start_direction_mobile":terminal(0,"direction_mobile"),"end_direction_mobile":terminal(last,"direction_mobile")}));
        }
        let mut fits = vec![];
        for (i, f) in self.fits().iter().enumerate() {
            let (chords, total) = self.edges(f.chords(), basis)?;
            fits.push(json!({"spline":i+1,"closed":f.closed,"construction":f.construction,"method":f.method,
                "handles":self.handles().mobility(i+1,basis)?,"fit_points":self.vertices(&f.points,basis)?,"chords":chords,"length_lower_bound_mm":total}));
        }
        Ok((controls, fits))
    }

    // Inventor 2023 copies interior SketchPoint inputs on creation. Register
    // the vertices it actually creates before attaching lines and dimensions.
    pub(super) fn create_vertices(&self, x: &Ctx<'_>, s: &Obj) -> Result<(Vec<Obj>, Vec<Obj>)> {
        let mut slots: Vec<Option<Obj>> = self.points_mm.iter().map(|_| None).collect();
        let mut controls = Vec::new();
        for spec in self.controls() {
            let ids = spec.points();
            let poles = x.collection()?;
            for &id in ids {
                let seed = match index(&slots, id)? {
                    Some(p) => p.as_arg(),
                    None => x.p2(self.point(id)?)?.as_arg(),
                };
                poles.call("Add", vec![seed])?;
            }
            if spec.closed() {
                // ObjectCollection ignores repeated objects. Supply a distinct
                // position for the seam, then require a single shared vertex.
                poles.call("Add", vec![x.p2(self.point(ids[0])?)?.as_arg()])?;
            }
            let o = s
                .obj("SketchControlPointSplines")?
                .make("Add", vec![poles.as_arg()])?;
            if spec.construction() {
                o.set("Construction", true)?;
            }
            let polygon = control::Polygon::read(&o, 64)?;
            ensure!(
                polygon.closed == spec.closed() && polygon.points.len() == ids.len(),
                "Native control polygon has unexpected closure or vertex count"
            );
            for (&id, vertex) in ids.iter().zip(polygon.points) {
                ensure!(
                    len(minus(xy(&vertex)?, self.point(id)?)) <= 1e-5,
                    "Native control point {id} differs from its seed"
                );
                if let Some(known) = index(&slots, id)? {
                    ensure!(
                        known.same(&vertex)?,
                        "Native control point {id} is not shared"
                    );
                } else {
                    for p in slots.iter().flatten() {
                        ensure!(
                            !p.same(&vertex)?,
                            "Native control point {id} aliases another network point"
                        );
                    }
                    slots[id - 1] = Some(vertex);
                }
            }
            controls.push(o);
        }
        let pts = s.obj("SketchPoints")?;
        let points = slots
            .into_iter()
            .zip(&self.points_mm)
            .map(|(p, &seed)| match p {
                Some(vertex) => Ok(vertex),
                None => pts.make("Add", vec![x.p2(seed)?.as_arg(), false.into()]),
            })
            .collect::<Result<Vec<_>>>()?;
        Ok((points, controls))
    }

    pub(super) fn create_fits(&self, x: &Ctx<'_>, s: &Obj, points: &[Obj]) -> Result<Vec<Obj>> {
        let mut fits = vec![];
        for spec in self.fits() {
            let fit = x.collection()?;
            for &id in &spec.points {
                fit.call("Add", vec![index(points, id)?.as_arg()])?;
            }
            let o = s
                .obj("SketchSplines")?
                .make("Add", vec![fit.as_arg(), spec.method.code().into()])?;
            if spec.closed {
                o.set("Closed", true)?;
            }
            if spec.construction {
                o.set("Construction", true)?;
            }
            spec.activate(&o, x, false)?;
            // Inventor 2023 can displace adjacent fit points by tens of
            // nanometres during creation or handle activation. Restore the requested
            // interior seeds once, before applying any driving constraints.
            // The final solve still checks every point and handle.
            if !spec.closed && (!spec.handles.is_empty() || self.batch_fit_dimensions()) {
                for &id in &spec.points[1..spec.points.len() - 1] {
                    let p = index(points, id)?;
                    let seed = self.point(id)?;
                    let drift = len(minus(xy(p)?, seed));
                    ensure!(
                        drift <= 1e-3,
                        "Fit creation displaced point {id} by {drift} mm"
                    );
                    if drift > 1e-6 {
                        p.call("MoveTo", vec![x.p2(seed)?.as_arg()])?;
                    }
                }
            }
            fits.push(o);
        }
        Ok(fits)
    }
}

impl NativeSketch {
    pub(super) fn read_fits(&self) -> Result<Vec<FitSpline>> {
        self.fits
            .iter()
            .map(|o| spline_spec::read_fit(o, &self.points, false))
            .collect()
    }
    pub(super) fn verify_splines(&self, net: &SketchNetwork) -> Result<Value> {
        ensure!(
            spline_spec::read_controls(&self.controls, &self.points)? == net.controls(),
            "Native control spline point order, closure or construction state changed"
        );
        spline_spec::verify_fits(&self.read_fits()?, net.fits(), false)?;
        self.spline_geometry(net)
    }
    pub(super) fn spline_geometry(&self, net: &SketchNetwork) -> Result<Value> {
        let mut controls = vec![];
        for (o, c) in self.controls.iter().zip(net.controls()) {
            controls.push(native_geometry(o, c.closed(), c.construction())?);
        }
        let mut fits = vec![];
        for (o, f) in self.fits.iter().zip(net.fits()) {
            let mut info = native_geometry(o, f.closed, f.construction)?;
            info["method"] = json!(f.method);
            fits.push(info);
        }
        Ok(json!({"control_splines":controls,"fit_splines":fits}))
    }
}
fn native_geometry(o: &Obj, expected: bool, construction: bool) -> Result<Value> {
    let g = o.obj("Geometry")?;
    let ([order, poles, knots], [rational, periodic, closed, _]) = g.spline_header(false)?;
    let eval = g.obj("Evaluator")?;
    let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
    let start = eval.curve_point2(lo)?;
    let end = eval.curve_point2(hi)?;
    let gap = len(minus(start, end));
    let mm = o.number("Length")? * 10.;
    ensure!(
        mm.is_finite() && mm > 0.,
        "Invalid native planar spline length"
    );
    ensure!(
        closed == expected && (!closed || gap <= 1e-5),
        "Native planar spline closure mismatch, endpoint gap {gap} mm"
    );
    Ok(
        json!({"length_mm":mm,"start_mm":start,"end_mm":end,"endpoint_gap_mm":gap,
        "closed":closed,"construction":construction,"periodic":periodic,"rational":rational,
        "order":order,"pole_count":poles,"knot_count":knots,"constraint_status":o.int("ConstraintStatus")?}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn batch_new_plain_fit_dimensions_only() -> Result<()> {
        let mut input = json!({
            "points_mm":[[60,10],[72,26],[90,28],[108,13],[118,9]],
            "lines":[[4,5]],
            "fit_splines":[{"points":[1,2,3,4],"method":"smooth"}],
            "constraints":[{"kind":"ground","point":1}]
        });
        let read = |v: &Value| serde_json::from_value::<SketchNetwork>(v.clone());
        assert!(!read(&input)?.batch_fit_dimensions());
        input["constraints"]
            .as_array_mut()
            .unwrap()
            .push(json!({"kind":"distance","points":[1,2]}));
        let network = read(&input)?;
        assert!(network.batch_fit_dimensions());
        assert_eq!(network.analyze()?["degrees_of_freedom"], 7);
        input["fit_splines"][0]["closed"] = json!(true);
        assert!(!read(&input)?.batch_fit_dimensions());
        input["fit_splines"][0]["closed"] = json!(false);
        input["control_splines"] = json!([[1, 4, 5]]);
        assert!(!read(&input)?.batch_fit_dimensions());
        Ok(())
    }

    #[test]
    fn grounding_shared_vertices_is_partial() -> Result<()> {
        let net: SketchNetwork = serde_json::from_value(json!({
            "points_mm":[[0,0],[1,0],[2,1],[5,3],[4,5]],
            "control_splines":[[1,2,3]],"fit_splines":[{"points":[3,4,5]}],
            "constraints":[{"kind":"ground_spline","spline":1},{"kind":"ground_fit_spline","spline":1}]
        }))?;
        let p = net.plan()?;
        assert_eq!(p.rank, 10);
        assert_eq!(p.dependent, [2]);
        assert!(p.mobile.is_empty());
        Ok(())
    }
    #[test]
    fn tangent_controls_follow_terminal_edges() -> Result<()> {
        let mut net: SketchNetwork = serde_json::from_value(json!({
            "points_mm":[[0,0],[1,2],[3,2],[4,2],[6,0]],"control_splines":[[1,2,3],[5,4,3]]
        }))?;
        let rule = TangentEnds {
            curves: [
                EndCurve::ControlSpline { index: 1 },
                EndCurve::ControlSpline { index: 2 },
            ],
        };
        let joint = net.joint(rule)?;
        assert_eq!(joint.shared, Some(3));
        let expected = [0., 0., 0., -0.5, 0., 1.5, 0., -1., 0., 0.];
        assert_eq!(joint.row, expected);
        net.points_mm[3][1] += 0.01;
        assert!(net.joint(rule).is_err());
        Ok(())
    }
    #[test]
    fn fit_chords_are_not_tangents() -> Result<()> {
        let net: SketchNetwork = serde_json::from_value(json!({
            "points_mm":[[0,0],[1,0],[1,1]],"fit_splines":[{"points":[1,2,3],"closed":true}],
            "constraints":[{"kind":"distance","points":[3,1]}]
        }))?;
        let report = net.analyze()?;
        let fit = &report["fit_spline_mobile"][0];
        assert_eq!(fit["chords"][2]["length_mobile"], false);
        assert!(fit["start_direction"].is_null());
        assert_eq!(report["degrees_of_freedom"], 5);
        assert_eq!(report["remaining_after_suggestions"], 0);
        Ok(())
    }
}
