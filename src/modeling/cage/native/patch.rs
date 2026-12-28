//! Make an untrimmed copy of the edited rational support. This adds one
//! ordinary sheet feature, never edits the source feature or its control cage.
use super::*;
use preview::Net;

request!(Sheet{
    /// Unique feature name for one new independent, untrimmed sheet.
    name:String,
    /// Omit or use false for an isolated native trial. True requires its fingerprint.
    #[serde(default)]
    commit:bool,
    /// Use the fingerprint from the sheet trial with identical input.
    fingerprint:Option<String>
});

// Exact boundary B-splines of a clamped tensor product are the exterior
// rows/columns. Orient the loop counterclockwise in the UV rectangle.
fn boundary([m, n]: [usize; 2]) -> [Vec<usize>; 4] {
    [
        (0..m).map(|i| i * n).collect(),
        ((m - 1) * n..m * n).collect(),
        (0..m).rev().map(|i| i * n + n - 1).collect(),
        (0..n).rev().collect(),
    ]
}
fn normalized(k: &[f64]) -> Result<Vec<f64>> {
    let lo = k[0];
    let width = k[k.len() - 1] - lo;
    ensure!(width.is_finite() && width > 0., "Degenerate knot range");
    Ok(k.iter().map(|v| (v - lo) / width).collect())
}
impl Net<'_> {
    fn check_patch(&self) -> Result<()> {
        ensure!(
            self.closed == [false, false] && self.weights.iter().all(|w| (1e-9..=1e9).contains(w)),
            "Invalid open carrier or weights"
        );
        for i in 0..2 {
            let k = normalized(&self.knots[i])?;
            let o = self.order[i];
            let n = self.dims[i];
            ensure!(
                k[o - 1] == 0.
                    && k[n] == 1.
                    && k[o] > 0.
                    && k[n - 1] < 1.
                    && k.windows(2).all(|p| p[0] == p[1] || p[1] - p[0] >= 1e-9),
                "Require a clamped, well-separated basis"
            );
            ensure!(
                k[o..n].windows(o).all(|p| p[0] < p[o - 1]),
                "Discontinuous patch"
            );
        }
        let ring = boundary(self.dims);
        for (i, line) in ring.iter().enumerate() {
            for other in &ring[..i] {
                ensure!(
                    distance(self.poles[line[0]], self.poles[other[0]]) > 1e-5,
                    "Coincident patch corners"
                );
            }
        }
        Ok(())
    }
    fn build_patch(&self, x: &Ctx<'_>) -> Result<Obj> {
        // In 2023 a bare factory surface may not yet report usable pole
        // counts. Read the net from the actual transient face after trimming,
        // before inserting any feature. Require the whole basis, poles,
        // weights, evaluator and level-7 checks to agree for every candidate.
        let [m, n] = self.dims;
        let factory = x.a.obj("TransientGeometry")?;
        let knots = [normalized(&self.knots[0])?, normalized(&self.knots[1])?];
        let mut errors = vec![];
        for transpose in [false, true] {
            for homogeneous in [false, true] {
                let mut poles = Vec::with_capacity(m * n);
                let mut weights = Vec::with_capacity(m * n);
                for i in 0..m * n {
                    let j = if transpose { (i % m) * n + i / m } else { i };
                    let weight = self.weights[j];
                    let mut pt = self.poles[j];
                    if homogeneous {
                        pt = pt.map(|v| v * weight);
                    }
                    poles.push(pt);
                    weights.push(weight);
                }
                for mode in ["paired", "spatial"] {
                    let check = || -> Result<Obj> {
                        let geo =
                            factory.open_sheet_support(self.order, &poles, &knots, &weights)?;
                        let shape = self.trimmed(x, &geo, mode)?;
                        self.read_patch(&shape)?;
                        Ok(shape)
                    };
                    match check() {
                        Ok(shape) => return Ok(shape),
                        Err(err) => errors.push(format!(
                            "{}/{}/{}: {err:#}",
                            u8::from(transpose),
                            u8::from(homogeneous),
                            mode
                        )),
                    }
                }
            }
        }
        bail!("No valid transient sheet. {}", errors.join(" | "))
    }
    fn trimmed(&self, x: &Ctx<'_>, geo: &Obj, mode: &str) -> Result<Obj> {
        let factory = x.a.obj("TransientGeometry")?;
        let def =
            x.a.obj("TransientBRep")?
                .make("CreateSurfaceBodyDefinition", vec![])?;
        let shell = def
            .obj("LumpDefinitions")?
            .make("Add", vec![])?
            .obj("FaceShellDefinitions")?
            .make("Add", vec![])?;
        let face = shell
            .obj("FaceDefinitions")?
            .make("Add", vec![geo.as_arg(), false.into()])?;
        let uses = face
            .obj("EdgeLoopDefinitions")?
            .make("Add", vec![])?
            .obj("EdgeUseDefinitions")?;
        let ring = boundary(self.dims);
        let vertices = def.obj("VertexDefinitions")?;
        let edges = def.obj("EdgeDefinitions")?;
        let mut points = vec![];
        let mut corners = vec![];
        for ids in &ring {
            let point = x.p3(self.poles[ids[0]])?;
            corners.push(vertices.make("Add", vec![point.as_arg()])?);
            points.push(point);
        }
        let mut params = vec![];
        // These are raw parameter values. Do not apply the mm-to-cm scale.
        for [u, v] in [[0., 0.], [1., 0.], [1., 1.], [0., 1.]] {
            params.push(factory.make("CreatePoint2d", vec![u.into(), v.into()])?);
        }
        for (i, ids) in ring.iter().enumerate() {
            let j = (i + 1) % 4;
            let curve = if ids.len() == 2 && self.weights[ids[0]] == self.weights[ids[1]] {
                factory.make(
                    "CreateLineSegment",
                    vec![points[i].as_arg(), points[j].as_arg()],
                )?
            } else {
                let p = ids.iter().map(|&idx| self.poles[idx]).collect::<Vec<_>>();
                let w = ids.iter().map(|&idx| self.weights[idx]).collect::<Vec<_>>();
                let mut k = normalized(&self.knots[i % 2])?;
                if i >= 2 {
                    k.reverse();
                    for t in &mut k {
                        *t = 1. - *t;
                    }
                }
                factory.spline(self.order[i % 2] as i32, &p, &k, &w)?
            };
            let mut args = vec![corners[i].as_arg(), corners[j].as_arg(), curve.as_arg()];
            if mode != "spatial" {
                let uv = factory.make(
                    "CreateLineSegment2d",
                    vec![params[i].as_arg(), params[j].as_arg()],
                )?;
                args.extend([uv.as_arg(), face.as_arg()]);
            }
            let edge = edges
                .make("Add", args)
                .with_context(|| format!("Build support boundary {}", i + 1))?;
            uses.call("Add", vec![edge.as_arg(), false.into()])?;
        }
        let opts =
            x.a.obj("TransientObjects")?
                .make("CreateNameValueMap", vec![])?;
        for key in ["DoStitch", "MergeFaces"] {
            opts.call("Add", vec![key.into(), false.into()])?;
        }
        def.transient_body(&opts)
            .context("Construct a bounded sheet from the rational support")
    }
    fn read_patch(&self, body: &Obj) -> Result<Value> {
        ensure!(
            !body.flag("IsSolid")?
                && body.obj("Faces")?.int("Count")? == 1
                && body.obj("Edges")?.int("Count")? == 4
                && body.obj("Vertices")?.int("Count")? == 4,
            "Unexpected sheet topology"
        );
        let face = body.obj("Faces")?.item(1)?;
        ensure!(
            face.int("SurfaceType")? == 5897 && face.obj("EdgeLoops")?.int("Count")? == 1,
            "Expected one B-spline face"
        );
        let (got, closed) = face.obj("Geometry")?.exchange_surface()?;
        ensure!(
            got.dims == self.dims && got.order == self.order && closed == self.closed,
            "Surface basis changed, order {:?}, dimensions {:?}, closed {:?}",
            got.order,
            got.dims,
            closed
        );
        for i in 0..2 {
            let a = normalized(&got.knots[i])?;
            let b = normalized(&self.knots[i])?;
            ensure!(
                a.iter().zip(b).all(|(k, t)| (k - t).abs() < 1e-10),
                "Knot sequence changed"
            );
        }
        for (i, (a, b)) in self
            .poles
            .iter()
            .zip(got.points_cm.as_chunks::<3>().0)
            .enumerate()
        {
            ensure!(
                distance(*a, b.map(|v| 10. * v)) < 1e-6,
                "Pole {i}: expected {:.4?} mm, got {:.4?} mm",
                a,
                b.map(|v| v * 10.)
            );
        }
        let scale = got.weights[0] / self.weights[0];
        ensure!(
            scale.is_finite()
                && scale > 0.
                && self
                    .weights
                    .iter()
                    .zip(&got.weights)
                    .all(|(a, b)| (b / (a * scale) - 1.).abs() < 1e-9),
            "Rational weights changed"
        );
        let eval = face.obj("Evaluator")?;
        let area = eval.number("Area")? * 100.;
        ensure!(area.is_finite() && area > 0., "Invalid sheet area");
        let mut error = 0_f64;
        for p in [[0.11, 0.72], [0.55, 0.26], [0.68, 0.85], [0.93, 0.41]] {
            let uv = std::array::from_fn(|i| {
                let k = &got.knots[i];
                k[0] + p[i] * (k[k.len() - 1] - k[0])
            });
            let actual = eval.surface_jet(uv)?[0];
            let e = distance(actual, self.evaluate(p)?);
            ensure!(e < 1e-5, "Sheet evaluator differs by {e} mm");
            error = error.max(e);
        }
        let valid = |entity: V| -> Result<bool> {
            Ok(bool::try_from(
                &body.call("IsEntityValid", vec![entity, 7.into()])?,
            )?)
        };
        if !valid(crate::com::missing())? {
            let mut invalid = vec![];
            for name in ["Faces", "Edges", "Vertices"] {
                let objs = body.obj(name)?;
                for i in 1..=objs.int("Count")? {
                    if !valid(objs.item(i)?.as_arg()).unwrap_or(false) {
                        invalid.push(format!("{name}[{i}]"));
                    }
                }
            }
            bail!("Invalid sheet, native subentity checks {invalid:?}, max deviation {error} mm");
        }
        Ok(
            json!({"order":self.order,"dimensions":self.dims,"area_mm2":area,"weight_scale":scale,"max_sample_error_mm":error,"validation_level":7}),
        )
    }
}

impl Sheet {
    pub(super) fn execute(
        &self,
        x: &Ctx<'_>,
        q: &OutputFace,
        base: &Value,
        net: &Net<'_>,
    ) -> Result<Value> {
        check::label(&self.name)?;
        ensure!(
            q.creator_hash.is_some(),
            "Sheet creation requires creator_hash"
        );
        ensure!(
            parameters::watch_idle(x)?
                && x.c.obj("ModelStates")?.int("Count")? == 1
                && x.d.obj("ReferencingDocuments")?.int("Count")? == 0,
            "Use an idle independent single-state IPT"
        );
        net.check_patch()?;
        let token = references::hash(&serde_json::to_vec(&(
            "edited-sheet-v1",
            id(x.d)?,
            q.work_surface,
            q.body,
            q.face,
            &q.geometry_version,
            &q.creator_hash,
            &base["carrier_sha256"],
            &base["preview"],
            &self.name,
        ))?);
        ensure!(
            (!self.commit && self.fingerprint.is_none())
                || self.fingerprint.as_ref() == Some(&token),
            "Missing or stale sheet trial fingerprint"
        );
        let verify = |ctx: &Ctx<'_>| -> Result<()> {
            let request = OutputFace {
                body: q.body,
                face: q.face,
                work_surface: q.work_surface,
                creator_hash: q.creator_hash.clone(),
                geometry_version: ctx.c.text("ModelGeometryVersion")?,
                sheet: None,
                preview: None,
            };
            let current = output_face(ctx.c, &request)?;
            ensure!(
                current["carrier_sha256"] == base["carrier_sha256"]
                    && current["edge_loops"] == base["edge_loops"]
                    && current["inverted"] == base["inverted"],
                "Original carrier changed"
            );
            Ok(())
        };
        let mut out = verified_trial(x, "MCP add edited rational sheet", self.commit, |ctx| {
            if ctx.d.same(x.d)? {
                ensure!(
                    ctx.c.text("ModelGeometryVersion")? == q.geometry_version,
                    "Original geometry changed before commit"
                );
            }
            verify(ctx)?;
            let work = ctx.c.obj("WorkSurfaces")?;
            let count = work.int("Count")?;
            let solids = ctx.c.obj("SurfaceBodies")?.int("Count")?;
            let bases = ctx.features()?.obj("NonParametricBaseFeatures")?;
            let total = bases.int("Count")?;
            let body = net.build_patch(ctx)?;
            let feature = bases
                .make("Add", vec![body.as_arg()])
                .context("Insert native support sheet")?;
            let mut report = finish_feature(feature.clone(), &self.name)?;
            ensure!(
                bool::try_from(&ctx.d.call("Update2", vec![false.into()])?)?
                    && !ctx.d.flag("RequiresUpdate")?
                    && feature.text("Name")? == self.name
                    && feature.int("HealthStatus")? == 11778
                    && ctx.c.obj("SurfaceBodies")?.int("Count")? == solids
                    && bases.int("Count")? == total + 1
                    && work.int("Count")? == count + 1
                    && feature.obj("SurfaceBodies")?.int("Count")? == 1,
                "Expected a healthy independent work surface"
            );
            let sheet = feature.obj("SurfaceBodies")?.item(1)?;
            ensure!(
                work.item(count + 1)?
                    .obj("SurfaceBodies")?
                    .item(1)?
                    .same(&sheet)?,
                "Work surface index mismatch"
            );
            report["readback"] = net
                .read_patch(&sheet)
                .context("Inserted sheet verification")?;
            report["reference_hash"] = json!(identity(&feature)?);
            report["work_surface"] = json!(count + 1);
            report["source_retained"] = json!(true);
            verify(ctx)?;
            Ok(report)
        })?;
        if !self.commit {
            verify(x)?;
        }
        out["fingerprint"] = json!(token);
        out["scope"] = json!(
            "Independent, untrimmed B-spline sheet. The source feature, trims and native T-spline controls are not edited. Trial identities belong only to the private copy."
        );
        Ok(out)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn oriented_patch_boundaries_and_unequal_spans() -> Result<()> {
        assert_eq!(
            boundary([4, 2]),
            [vec![0, 2, 4, 6], vec![6, 7], vec![7, 5, 3, 1], vec![1, 0]]
        );
        assert_eq!(
            normalized(&[-3., -3., -2., 1., 1.])?,
            vec![0., 0., 0.25, 1., 1.]
        );
        let knots = [vec![1., 1., 3., 3.], vec![0., 0., 1., 1.]];
        let mut net = Net {
            order: [2, 2],
            dims: [2, 2],
            closed: [false; 2],
            knots: &knots,
            poles: vec![[0.; 3], [0., 1., 0.], [1., 0., 0.], [1., 1., 1.]],
            weights: vec![1., 2., 1., 0.5],
        };
        net.check_patch()?;
        net.poles[3] = net.poles[0];
        assert!(net.check_patch().is_err());
        Ok(())
    }
}
