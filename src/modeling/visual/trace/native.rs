use super::*;
use crate::modeling::{
    cage::{add, cross, mul},
    select::{dot, norm, sub, unit},
};

const CENTER: P2 = [639.5, 479.5];

#[derive(Debug, PartialEq)]
struct Frame {
    eye: P3,
    target: P3,
    forward: P3,
    right: P3,
    up: P3,
    extent: P2,
    pitch: f64,
}

impl Frame {
    fn new(eye: P3, target: P3, up: P3, extent: P2) -> Result<Self> {
        let forward = unit(sub(target, eye))?;
        let right = unit(cross(forward, up))?;
        let up = unit(cross(right, forward))?;
        ensure!(
            extent.iter().all(|n| (1e-6..=1e9).contains(n)),
            "Invalid camera extents"
        );
        let pitch = (extent[0] / 1280.).max(extent[1] / 960.);
        Ok(Self {
            eye,
            target,
            forward,
            right,
            up,
            extent,
            pitch,
        })
    }
    fn read(view: &Obj) -> Result<Self> {
        let c = view.obj("Camera")?;
        ensure!(!c.flag("Perspective")?, "Use an orthographic model view");
        Self::new(
            xyz(&c.obj("Eye")?)?,
            xyz(&c.obj("Target")?)?,
            inspect::vector(&c.obj("UpVector")?)?,
            c.out_numbers::<2>("GetExtents")?.map(|v| 10. * v),
        )
    }
    fn at(&self, [x, y]: P2) -> P3 {
        add(
            self.target,
            add(
                mul(self.right, (x - CENTER[0]) * self.pitch),
                mul(self.up, (CENTER[1] - y) * self.pitch),
            ),
        )
    }
    fn project(&self, pt: P3) -> P2 {
        let v = sub(pt, self.target);
        [
            CENTER[0] + dot(v, self.right) / self.pitch,
            CENTER[1] - dot(v, self.up) / self.pitch,
        ]
    }
    fn check(&self, checks: &[[f64; 5]], limit: f64) -> Result<Value> {
        ensure!(
            (3..=32).contains(&checks.len()),
            "Provide 3..32 camera projection checks"
        );
        let mut pairs = vec![];
        for &[x, y, z, u, v] in checks {
            ensure!(
                (0.0..=1279.).contains(&u)
                    && (0.0..=959.).contains(&v)
                    && [x, y, z].iter().all(|k| k.abs() <= 1e9),
                "Invalid projection check"
            );
            let [i, j] = self.project([x, y, z]);
            pairs.push([i, j, u, v]);
        }
        ensure!(
            spread(&pairs, 0) && spread(&pairs, 2),
            "Use non-collinear projection checks"
        );
        let mut report = accuracy(&pairs, limit, |p| p);
        for (row, pt) in report["checkpoints"]
            .as_array_mut()
            .unwrap()
            .iter_mut()
            .zip(checks)
        {
            row["point_mm"] = json!(&pt[..3]);
            row.as_object_mut().unwrap().remove("reference_px");
        }
        Ok(report)
    }
}

pub(super) struct Scene {
    app: Obj,
    doc: Obj,
    view: Obj,
    id: String,
    version: String,
    dirty: bool,
    frame: Frame,
    bodies: Vec<(i32, Obj)>,
    projection: Value,
    offset: f64,
}

fn visible(doc: &Obj) -> Result<Vec<(i32, Obj)>> {
    let bodies = doc.obj("ComponentDefinition")?.obj("SurfaceBodies")?;
    let count = bodies.int("Count")?;
    ensure!((1..=256).contains(&count), "Expected 1..256 part bodies");
    let mut out = vec![];
    for i in 1..=count {
        let body = bodies.item(i)?;
        if body.flag("Visible")? {
            out.push((i, body));
        }
    }
    ensure!(
        !out.is_empty() && out.len() <= 16,
        "Expected 1..16 visible bodies"
    );
    Ok(out)
}

impl Scene {
    pub(super) fn capture(
        id: String,
        version: String,
        checks: Option<Vec<[f64; 5]>>,
        limit: f64,
    ) -> Result<(View, Self)> {
        let app = connect()?;
        let doc = target(&app, &id, &[PART])?;
        let view = app.obj("ActiveView")?;
        let dirty = doc.flag("Dirty")?;
        let frame = Frame::read(&view)?;
        let projection = checks
            .map(|c| frame.check(&c, limit))
            .transpose()?
            .unwrap_or(Value::Null);
        let bodies = visible(&doc)?;
        // Start strictly in front of every visible body, even for a camera
        // whose eye happens to lie inside the part's bounding box.
        let mut offset = 1_f64;
        for (_, body) in &bodies {
            let range = body.obj("RangeBox")?;
            let a = xyz(&range.obj("MinPoint")?)?;
            let b = xyz(&range.obj("MaxPoint")?)?;
            offset = offset.max(norm(sub(frame.target, a)) + norm(sub(b, a)) + 1.);
        }
        ensure!(offset.is_finite(), "Invalid body extents");
        let scene = Self {
            app,
            doc,
            view,
            id,
            version,
            dirty,
            frame,
            bodies,
            projection,
            offset,
        };
        scene.guard()?;
        let data = crate::output::capture(
            &scene.app,
            Target {
                document_id: scene.id.clone(),
            },
        )?;
        scene.guard()?;
        let image = View::decode(
            data,
            json!({"kind":"viewport","document_id":scene.id,"geometry_version":scene.version}),
        )?;
        ensure!(
            (image.w, image.h) == (1280, 960),
            "Unexpected native capture size"
        );
        Ok((image, scene))
    }
    pub(super) fn guard(&self) -> Result<()> {
        let d = target(&self.app, &self.id, &[PART])?;
        ensure!(
            d.same(&self.doc)?
                && d.flag("Dirty")? == self.dirty
                && !d.flag("RequiresUpdate")?
                && !self.version.is_empty()
                && d.obj("ComponentDefinition")?.text("ModelGeometryVersion")? == self.version,
            "Stale geometry or pending model update. Inspect the part again."
        );
        ensure!(
            self.app.obj("ActiveView")?.same(&self.view)?
                && self.view.obj("Document")?.same(&d)?
                && Frame::read(&self.view)? == self.frame,
            "Active viewport or camera changed"
        );
        let now = visible(&d)?;
        ensure!(
            now.iter().map(|p| p.0).eq(self.bodies.iter().map(|p| p.0)),
            "Body visibility changed"
        );
        Ok(())
    }
    fn hit(&self, ctx: &Ctx<'_>, direction: &Obj, p: P2) -> Result<Value> {
        let start = sub(self.frame.at(p), mul(self.frame.forward, self.offset));
        let origin = ctx.p3(start)?;
        let mut hits = Vec::new();
        for (idx, body) in &self.bodies {
            let Some((entity, point)) = body.nearest_ray_hit(&origin, direction)? else {
                continue;
            };
            let point = xyz(&point)?;
            let depth = dot(sub(point, start), self.frame.forward);
            let [u, v] = self.frame.project(point);
            let error = (u - p[0]).hypot(v - p[1]);
            ensure!(depth >= 0. && error <= 0.01, "Inconsistent ray point");
            hits.push((depth, *idx, entity, point, error));
        }
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        let Some((depth, idx, face, point, error)) = hits.first() else {
            return Ok(json!({"status":"miss"}));
        };
        if hits.get(1).is_some_and(|b| b.0 - depth <= 1e-6) {
            return Ok(json!({"status":"ambiguous_depth","point_mm":point}));
        }
        let mut out = json!({"body":idx,"point_mm":point,"ray_residual_px":error,"entity_type":face.int("Type")?});
        if out["entity_type"] != 67119408 {
            out["status"] = json!("edge_or_vertex");
            return Ok(out);
        }
        out["surface"] = json!(inspect::surface(face.int("SurfaceType")?));
        let Ok(owner) = face.obj("CreatedByFeature") else {
            out["status"] = json!("no_creator");
            return Ok(out);
        };
        let name = owner.text("Name")?;
        ensure!(!name.is_empty(), "Missing feature name");
        let reference = owner
            .read_key(0)
            .ok()
            .filter(|v| !v.is_empty())
            .map(|v| hash(&v));
        out["status"] = json!("face");
        out["feature"] = json!({"name":name,"type":owner.int("Type")?,"key_sha256":reference});
        Ok(out)
    }
    pub(super) fn trace(&self, points: &[(P2, P2)]) -> Result<Value> {
        let f = &self.frame;
        let mut report = json!({"camera":{"target_mm":f.target,"eye_mm":f.eye,"up":f.up,"extent_mm":f.extent,"mm_per_pixel":f.pitch},
            "projection_check":self.projection,"samples":[],"features":[],
            "scope":"Nearest current visible-body face at sampled changed pixels. A face creator is not proof of the edit. Removed material, transparency, section cuts, overlays and display styles can produce misses or misleading hits. Use a shaded orthographic view."});
        if self.projection["verified"] == false {
            report["status"] = json!("projection_failed");
            return Ok(report);
        }
        ensure!(
            self.bodies.len() * points.len() <= 512,
            "Reduce max_samples so visible bodies times samples is at most 512"
        );
        let c = self.doc.obj("ComponentDefinition")?;
        let ctx = Ctx {
            a: &self.app,
            d: &self.doc,
            c: &c,
        };
        let direction = ctx.unit(f.forward)?;
        let mut samples = vec![];
        let mut counts = std::collections::BTreeMap::new();
        let mut unresolved = 0;
        let mut native_errors = 0;
        for &(reference, current) in points {
            let hit = self.hit(&ctx, &direction, current).unwrap_or_else(|err| {
                native_errors += 1;
                json!({"status":"query_error","reason":format!("{err:#}")})
            });
            if let Some(name) = hit["feature"]["name"].as_str() {
                *counts.entry(name.to_owned()).or_insert(0usize) += 1;
            } else {
                unresolved += 1;
            }
            samples.push(json!({"reference_px":reference,"current_px":current,"hit":hit}));
        }
        ensure!(
            native_errors == 0 || native_errors < points.len(),
            "No native ray query succeeded: {}",
            samples[0]["hit"]["reason"]
        );
        let mut features = counts.into_iter().collect::<Vec<_>>();
        features.sort_by_key(|(_, n)| std::cmp::Reverse(*n));
        report["features"] = json!(
            features
                .into_iter()
                .map(|(name, hits)| json!({"name":name,"hits":hits}))
                .collect::<Vec<_>>()
        );
        report["status"] = json!(if self.projection.is_null() {
            "estimated_projection"
        } else {
            "checked_projection"
        });
        report["samples"] = json!(samples);
        report["unresolved"] = json!(unresolved);
        report["query_errors"] = json!(native_errors);
        Ok(report)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn orthographic_camera_round_trip_and_projection_gate() -> Result<()> {
        let f = Frame::new([4., 5., 200.], [4., 5., 0.], [0., 1., 0.], [128., 96.])?;
        let checks = [
            [4., 5., 2., 639.5, 479.5],
            [14., 5., 0., 739.5, 479.5],
            [4., 15., 4., 639.5, 379.5],
        ];
        assert_eq!(f.check(&checks, 0.)?["verified"], true);
        let mut bad = checks;
        bad[1][3] += 0.625;
        assert_eq!(f.check(&bad, 0.5)?["verified"], false);
        let tilted = Frame::new([4., -12., 10.], [0., 0., 3.], [2., 5., 4.], [90., 100.])?;
        for point in [[0., 0.], [1279., 959.], [50.3, 72.4]] {
            let [u, v] = tilted.project(add(tilted.at(point), mul(tilted.forward, 2.5)));
            assert!((u - point[0]).hypot(v - point[1]) < 1e-9);
        }
        Ok(())
    }
}
