//! Native closed XY profiles. Vertices share actual sketch points, including
//! the last-to-first segment, rather than relying on automatic constraints.
pub(crate) mod regions;
use crate::{cad::*, com::Obj, model::*};
use anyhow::{Context, Result, ensure};
use rmcp::schemars::{self, JsonSchema};
use serde::Deserialize;
use serde_json::{Value, json};

#[derive(Deserialize, JsonSchema, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    NewPart,
    Join,
    Cut,
}
request!(Profile{
    /// Omit for new_part. Required when joining or cutting.
    document_id:Option<String>,
    mode:Mode,
    /// Ordered XY pairs. Do not repeat the first point. Use a simple polygon.
    vertices_mm:Vec<[f64;2]>,
    /// Additional disjoint or nested loops. Omit repeated closing vertices.
    additional_loops_mm:Option<Vec<Vec<[f64;2]>>>,
    /// Signed extrusion depth. Omit to revolve a positive-Y section around X.
    depth_mm:Option<f64>,
    /// For revolution, provide 0 < angle <= 360. Omit for extrusion.
    angle_deg:Option<f64>
});
impl Profile {
    pub(crate) fn validate(&self) -> Result<regions::Plan> {
        ensure!(
            matches!(self.mode, Mode::NewPart) == self.document_id.is_none(),
            "Supply document_id only for join/cut"
        );
        let mut loops = vec![self.vertices_mm.clone()];
        loops.extend_from_slice(self.additional_loops_mm.as_deref().unwrap_or_default());
        for v in &loops {
            ensure!(
                (3..=256).contains(&v.len()) && v.iter().flatten().all(|n| n.abs() <= 100000.),
                "Expected 3 to 256 vertices within +/-100000 mm"
            );
            for i in 0..v.len() {
                let ([x, y], [u, w]) = (v[i], v[(i + 1) % v.len()]);
                ensure!((x - u).hypot(y - w) >= 0.01, "Vertex pair too close");
            }
        }
        let plan = regions::Plan::new(&loops)?;
        ensure!(
            plan.rings.iter().all(|r| r.area > 5e-6),
            "Degenerate outline"
        );
        ensure!(
            plan.sweep(self.depth_mm, self.angle_deg)?.is_some(),
            "Choose either depth_mm or angle_deg"
        );
        Ok(plan)
    }
}
fn intersects(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let cross = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| {
        (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    };
    (0..2).all(|i| a[i].min(b[i]) <= c[i].max(d[i]) && c[i].min(d[i]) <= a[i].max(b[i]))
        && cross(a, b, c) * cross(a, b, d) <= 0.
        && cross(c, d, a) * cross(c, d, b) <= 0.
}
pub fn create(a: &Obj, p: Profile) -> Result<Value> {
    let plan = p.validate()?;
    let created = p.document_id.is_none();
    let d = match &p.document_id {
        Some(key) => target(a, key, &[PART])?,
        None => new_doc(a, PART)?,
    };
    cleanup_new(created, &d, || {
        transaction(a, &d, "MCP profile", || {
            let c = d.obj("ComponentDefinition")?;
            let s = c.obj("Sketches")?.make(
                "Add",
                vec![c.obj("WorkPlanes")?.item(3)?.as_arg(), false.into()],
            )?;
            let points = s.obj("SketchPoints")?;
            let profile = plan.sketch_profile(&s, |[x, y]| {
                points.make("Add", vec![point(a, x, y)?.as_arg(), false.into()])
            })?;
            let op = if matches!(p.mode, Mode::Cut) {
                20482
            } else {
                20481
            };
            let features = c.obj("Features")?;
            let feature = if let Some(h) = p.depth_mm {
                features.obj("ExtrudeFeatures")?.make(
                    "AddByDistanceExtent",
                    vec![
                        profile.as_arg(),
                        (h.abs() / 10.).into(),
                        (if h > 0. { 20993 } else { 20994 }).into(),
                        op.into(),
                    ],
                )?
            } else {
                let axis = c.obj("WorkAxes")?.item(1)?;
                let rev = features.obj("RevolveFeatures")?;
                let angle = p.angle_deg.context("Missing angle")?;
                if angle == 360. {
                    rev.make("AddFull", vec![profile.as_arg(), axis.as_arg(), op.into()])?
                } else {
                    rev.make(
                        "AddByAngle",
                        vec![
                            profile.as_arg(),
                            axis.as_arg(),
                            angle.to_radians().into(),
                            20993.into(),
                            op.into(),
                        ],
                    )?
                }
            };
            ensure!(
                feature.int("HealthStatus")? == 11778,
                "Profile feature is unhealthy"
            );
            Ok(
                json!({"feature":feature.text("Name")?,"sketch":s.text("Name")?,"profile":plan.report(),
            "swept_volume_mm3":plan.sweep(p.depth_mm,p.angle_deg)?}),
            )
        })
    })
}
#[derive(Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Finish {
    Fillet,
    Chamfer,
}
request!(EdgeFinish{document_id:String,edge_indices:Vec<i32>,kind:Finish,size_mm:f64});
pub fn finish(a: &Obj, p: EdgeFinish) -> Result<Value> {
    positive(p.size_mm)?;
    let d = target(a, &p.document_id, &[PART])?;
    ensure!(
        (1..=128).contains(&p.edge_indices.len()),
        "Choose 1 to 128 edges"
    );
    let c = d.obj("ComponentDefinition")?;
    let all = c.obj("SurfaceBodies")?.item(1)?.obj("Edges")?;
    let chain = a
        .obj("TransientObjects")?
        .make("CreateEdgeCollection", vec![])?;
    let mut seen = std::collections::HashSet::new();
    for index in p.edge_indices {
        ensure!(index > 0 && seen.insert(index), "Invalid or duplicate edge");
        chain.call("Add", vec![all.item(index)?.as_arg()])?;
    }
    transaction(a, &d, "MCP edge finish", || {
        let f = c.obj("Features")?;
        let feature = match p.kind {
            Finish::Fillet => f.obj("FilletFeatures")?.make(
                "AddSimple",
                vec![
                    chain.as_arg(),
                    (p.size_mm / 10.).into(),
                    false.into(),
                    false.into(),
                    false.into(),
                ],
            )?,
            Finish::Chamfer => f.obj("ChamferFeatures")?.make(
                "AddUsingDistance",
                vec![chain.as_arg(), (p.size_mm / 10.).into(), false.into()],
            )?,
        };
        Ok(json!({"feature":feature.text("Name")?}))
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn outline() {
        let mut p = Profile {
            mode: Mode::NewPart,
            document_id: None,
            additional_loops_mm: None,
            vertices_mm: vec![[0., 0.], [10., 0.], [10., 5.], [0., 5.]],
            depth_mm: Some(-4.),
            angle_deg: None,
        };
        assert!(p.validate().is_ok());
        p.angle_deg = Some(360.);
        assert!(p.validate().is_err());
        p.depth_mm = None;
        assert!(p.validate().is_ok());
        p.vertices_mm.swap(1, 2);
        assert!(p.validate().is_err());
        p.vertices_mm.swap(1, 2);
        p.vertices_mm[0][1] = -1.;
        assert!(p.validate().is_err());
    }
}
