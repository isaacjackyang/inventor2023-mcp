//! Typed iFeature inputs shared by native features and sheet metal punches.
use super::*;
use crate::com::Dispatch;
use check::{coord, vector};
use select::{dot, sub, unit};
use sha2::{Digest, Sha256};
mod limits;

request!(FeaturePosition {
    /// Model-space point on the selected plane, in mm.
    point_mm:P3,
    /// In-plane X direction before the additional rotation.
    x_axis:P3,
    rotation_deg:Option<f64>
});
impl FeaturePosition {
    fn check(&self) -> Result<()> {
        coord(self.point_mm)?;
        vector(self.x_axis)?;
        ensure!(
            self.rotation_deg.unwrap_or(0.).abs() <= 360.,
            "Use a rotation within +/-360 degrees"
        );
        Ok(())
    }
    fn frame(&self, origin: P3, n: P3) -> Result<(P3, f64)> {
        self.check()?;
        let normal = unit(n)?;
        let dir = unit(self.x_axis)?;
        ensure!(
            dot(normal, sub(self.point_mm, origin)).abs() <= 1e-5,
            "Point is off the placement plane"
        );
        ensure!(
            dot(normal, dir).abs() <= 1e-8,
            "X axis must lie in the placement plane"
        );
        Ok((dir, self.rotation_deg.unwrap_or(0.).to_radians()))
    }
    fn place(&self, x: &Ctx<'_>, input: &Obj, support: &Boundary, anchor: &Obj) -> Result<()> {
        let plane = match support {
            Boundary::Plane { .. } => anchor.obj("Plane")?,
            Boundary::Face { .. } => anchor.obj("Geometry")?,
        };
        let (dir, rad) = self.frame(
            xyz(&plane.obj("RootPoint")?)?,
            inspect::vector(&plane.obj("Normal")?)?,
        )?;
        let vec =
            x.a.obj("TransientGeometry")?
                .make("CreateVector", dir.into_iter().map(V::from).collect())?;
        input.call(
            "SetPosition",
            vec![x.p3(self.point_mm)?.as_arg(), vec.as_arg(), rad.into()],
        )?;
        Ok(())
    }
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum FeatureInput {
    Dimension {
        index: i32,
        expression: String,
    },
    Plane {
        index: i32,
        support: Boundary,
        flip: Option<bool>,
        position: Option<FeaturePosition>,
    },
    Entity {
        index: i32,
        support: Support,
    },
    /// Work axis or straight edge.
    Vector {
        index: i32,
        support: Support,
        flip: Option<bool>,
    },
    /// Element of a planar sketch. flip applies only to vector inputs using a line.
    Sketch {
        index: i32,
        sketch: String,
        element: EntityRef,
        flip: Option<bool>,
    },
}
request!(InsertFeature{name:String,path:String,bindings:Vec<FeatureInput>,row:Option<i32>,expected_member:Option<String>,sha256:Option<String>});
pub(crate) fn digest(path: &str) -> Result<String> {
    let mut file = fs::File::open(path)?;
    let mut hasher = Sha256::new();
    use std::io::Read;
    let mut buf = [0u8; 16384];
    loop {
        let n = file.read(&mut buf)?;
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
    }
    Ok(references::hex_hash(hasher.finalize().into()))
}
pub(in crate::modeling) fn row(def: &Obj, n: i32, member: Option<&str>) -> Result<()> {
    index(n)?;
    ensure!(def.flag("IsTableDriven")?, "IDE has no table");
    let r = def
        .obj("iFeatureTable")?
        .obj("iFeatureTableRows")?
        .item(n)?;
    if let Some(name) = member {
        ensure!(
            r.text("MemberName")? == name,
            "iFeature table member changed"
        );
    }
    def.set_ref("ActiveTableRow", &r)?;
    ensure!(
        def.obj("ActiveTableRow")?.int("Index")? == n,
        "Table row readback mismatch"
    );
    Ok(())
}
fn subtype(code: i32) -> Result<(Dispatch, &'static str)> {
    Ok(match code {
        83943936 => (Dispatch::FeatureParameterInput, "dimension"),
        83944192 => (Dispatch::FeatureEntityInput, "entity"),
        83944448 => (Dispatch::FeatureWorkPlaneInput, "work_plane"),
        83944704 => (Dispatch::FeatureSketchPlaneInput, "sketch_plane"),
        83944960 => (Dispatch::FeatureVectorInput, "vector"),
        _ => bail!("Unsupported iFeature input type {code}"),
    })
}
const FLAGS: [&str; 19] = [
    "vertex",
    "sketch_point",
    "work_point",
    "edge",
    "linear_edge",
    "circular_edge",
    "work_axis",
    "sketch_curve",
    "sketch_line",
    "sketch_circle",
    "sketch_ellipse",
    "sketch_spline",
    "planar_face",
    "work_plane",
    "surface",
    "cylinder",
    "cone",
    "sphere",
    "torus",
];
fn accepted(mask: i32) -> Vec<&'static str> {
    FLAGS
        .iter()
        .enumerate()
        .filter_map(|(i, n)| (mask & (1 << i) != 0).then_some(*n))
        .collect()
}
fn compatible(mask: i32, actual: i32) -> Result<()> {
    ensure!(
        mask == 0 || mask & actual != 0,
        "Geometry does not match IDE input. Accepted: {:?}",
        accepted(mask)
    );
    Ok(())
}
fn sketch_mask(kind: Element) -> i32 {
    use Element::*;
    match kind {
        Point => 2,
        Line => 128 | 256,
        Arc | Circle => 128 | 512,
        Ellipse | EllipticalArc => 128 | 1024,
        Spline | ControlSpline | FixedSpline => 128 | 2048,
        Equation => 128,
    }
}
fn entity_mask(s: &Support, obj: &Obj) -> Result<i32> {
    Ok(match s {
        Support::Point { .. } => 4,
        Support::Plane { .. } => 8192,
        Support::Vertex { .. } => 1,
        Support::Axis { .. } => 64,
        Support::Edge { .. } => {
            8 | match obj.int("GeometryType")? {
                5122 | 5123 => 16,
                5124 | 5125 => 32,
                _ => 0,
            }
        }
        Support::Face { .. } => {
            16384
                | match obj.int("SurfaceType")? {
                    5890 => 4096,
                    5891 => 32768,
                    5893 => 65536,
                    5896 => 131072,
                    5895 => 262144,
                    _ => 0,
                }
        }
    })
}
impl FeatureInput {
    fn id(&self) -> i32 {
        match self {
            Self::Dimension { index, .. }
            | Self::Plane { index, .. }
            | Self::Entity { index, .. }
            | Self::Vector { index, .. }
            | Self::Sketch { index, .. } => *index,
        }
    }
    fn check(&self, s: &mut Symbols) -> Result<()> {
        match self {
            Self::Dimension { expression: e, .. } => expression(e)?,
            Self::Plane {
                support, position, ..
            } => {
                s.boundary(support)?;
                if let Some(pos) = position {
                    pos.check()?;
                    if let Boundary::Plane { name } = support {
                        let normal = match name.to_ascii_uppercase().as_str() {
                            "XY" => Some([0., 0., 1.]),
                            "XZ" => Some([0., 1., 0.]),
                            "YZ" => Some([1., 0., 0.]),
                            _ => None,
                        };
                        if let Some(n) = normal {
                            pos.frame([0.; 3], n)?;
                        }
                    }
                }
            }
            Self::Entity { support, .. } => {
                support.check(s)?;
            }
            Self::Vector { support, .. } => ensure!(
                matches!(support.check(s)?, 'L' | 'E'),
                "Vector input requires an axis or straight edge"
            ),
            Self::Sketch {
                sketch,
                element,
                flip,
                ..
            } => {
                s.needs("sketch", sketch)?;
                index(element.index)?;
                ensure!(
                    flip.is_none() || element.kind == Element::Line,
                    "Only a sketch line can be flipped"
                );
            }
        }
        Ok(())
    }
    fn bind(&self, x: &Ctx<'_>, base: Obj) -> Result<()> {
        let (ty, kind) = subtype(base.int("Type")?)?;
        let input = base.interface(ty)?;
        let flip = |v: Option<bool>| -> Result<()> {
            if let Some(value) = v {
                input.set("FlipOption", value)?;
            }
            Ok(())
        };
        match (self, ty) {
            (Self::Dimension { expression, .. }, Dispatch::FeatureParameterInput) => {
                limits::apply(x.d, &input, expression)?;
            }
            (
                Self::Plane {
                    support,
                    position,
                    flip: reverse,
                    ..
                },
                Dispatch::FeatureSketchPlaneInput | Dispatch::FeatureWorkPlaneInput,
            ) => {
                ensure!(
                    position.is_none() || matches!(ty, Dispatch::FeatureSketchPlaneInput),
                    "Position requires a sketch plane input"
                );
                let anchor = x.boundary(support)?.0;
                let valid = match support {
                    Boundary::Plane { .. } => 8192,
                    Boundary::Face { .. } => {
                        ensure!(anchor.int("SurfaceType")? == 5890, "Expected a planar face");
                        4096 | 16384
                    }
                };
                compatible(base.int("EntityType")?, valid)?;
                input.set_ref("PlaneInput", &anchor)?;
                flip(*reverse)?;
                if let Some(p) = position {
                    p.place(x, &input, support, &anchor)?;
                }
            }
            (Self::Entity { support, .. }, Dispatch::FeatureEntityInput) => {
                let obj = support.get(x)?;
                compatible(base.int("EntityType")?, entity_mask(support, &obj)?)?;
                input.set_ref("Entity", &obj)?;
            }
            (
                Self::Vector {
                    support,
                    flip: reverse,
                    ..
                },
                Dispatch::FeatureVectorInput,
            ) => {
                let obj = support.get(x)?;
                let mask = entity_mask(support, &obj)?;
                ensure!(
                    mask & (16 | 64) != 0,
                    "Expected a straight edge or work axis"
                );
                compatible(base.int("EntityType")?, mask)?;
                input.set_ref("LineInput", &obj)?;
                flip(*reverse)?;
            }
            (
                Self::Sketch {
                    sketch,
                    element,
                    flip: reverse,
                    ..
                },
                Dispatch::FeatureEntityInput | Dispatch::FeatureVectorInput,
            ) => {
                compatible(base.int("EntityType")?, sketch_mask(element.kind))?;
                let obj = x
                    .sketch(sketch)?
                    .obj(element.kind.collection())?
                    .item(element.index)?;
                if matches!(ty, Dispatch::FeatureVectorInput) {
                    ensure!(element.kind == Element::Line, "Expected a sketch line");
                    input.set_ref("LineInput", &obj)?;
                    flip(*reverse)?;
                } else {
                    ensure!(reverse.is_none(), "Only vector inputs support flip");
                    input.set_ref("Entity", &obj)?;
                }
            }
            _ => bail!("Binding does not match native {kind} input"),
        }
        Ok(())
    }
}

impl InsertFeature {
    pub(in crate::modeling) fn validate(&self, s: &mut Symbols) -> Result<()> {
        self.check_bindings(s)?;
        s.add("feature", &self.name)
    }
    pub(in crate::modeling) fn check_bindings(&self, s: &mut Symbols) -> Result<()> {
        let path = local(&self.path, &["ide"])?;
        if let Some(key) = &self.sha256 {
            ensure!(digest(&path)? == *key, "IDE hash mismatch");
        }
        if let Some(i) = self.row {
            index(i)?;
        }
        if let Some(name) = &self.expected_member {
            label(name)?;
            ensure!(self.row.is_some(), "expected_member requires row");
        }
        if !self.bindings.is_empty() {
            indices(
                &self
                    .bindings
                    .iter()
                    .map(FeatureInput::id)
                    .collect::<Vec<_>>(),
            )?;
        }
        for b in &self.bindings {
            b.check(s)?;
        }
        Ok(())
    }
    pub(in crate::modeling) fn definition(&self, x: &Ctx<'_>, coll: &Obj) -> Result<Obj> {
        let path = local(&self.path, &["ide"])?;
        if let Some(key) = &self.sha256 {
            ensure!(digest(&path)? == *key, "IDE hash mismatch");
        }
        let def = coll.make("CreateiFeatureDefinition", vec![path.as_str().into()])?;
        if let Some(n) = self.row {
            row(&def, n, self.expected_member.as_deref())?;
        }
        let inputs = def.obj("iFeatureInputs")?;
        for b in &self.bindings {
            b.bind(x, inputs.item(b.id())?)
                .with_context(|| format!("IDE input {}", b.id()))?;
        }
        Ok(def)
    }
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let coll = x.features()?.obj("iFeatures")?;
        let def = self.definition(x, &coll)?;
        finish_feature(coll.make("Add", vec![def.as_arg()])?, &self.name)
    }
}
/// Read limits from a detached IDE definition, and check the corresponding
/// live ModelParameter. Inventor does not expose limits on an inserted input.
pub(in crate::modeling) fn check_placed_limit(
    doc: &Obj,
    detached: &Obj,
    actual: &Obj,
) -> Result<Value> {
    limits::placed(doc, detached, actual)
}
request!(FeatureDimension {
    /// One-based parameter input index in the selected IDE row.
    index: i32,
    expression: String
});
request!(FeatureFile{
    document_id:String,path:String,row:Option<i32>,offset:Option<u32>,row_offset:Option<u32>,
    /// Preview these dimensions on the detached definition. Does not insert a feature.
    dimensions:Option<Vec<FeatureDimension>>
});
pub fn feature_inputs(a: &Obj, p: FeatureFile) -> Result<Value> {
    if let Some(dims) = &p.dimensions {
        indices(&dims.iter().map(|d| d.index).collect::<Vec<_>>())?;
        for dim in dims {
            expression(&dim.expression).context("invalid iFeature expression")?;
        }
    }
    let d = target(a, &p.document_id, &[PART])?;
    let path = local(&p.path, &["ide"])?;
    let key = digest(&path)?;
    let def = d
        .obj("ComponentDefinition")?
        .obj("Features")?
        .obj("iFeatures")?
        .make("CreateiFeatureDefinition", vec![path.as_str().into()])?;
    if let Some(n) = p.row {
        row(&def, n, None)?;
    }
    let inputs = def.obj("iFeatureInputs")?;
    let mut out = inspect::page(&inputs, p.offset, |i| {
        let code = i.int("Type")?;
        let mut r = json!({"name":i.text("Name")?,"prompt":i.text("Prompt")?,"type":code});
        if let Ok((dispatch, kind)) = subtype(code) {
            r["kind"] = json!(kind);
            if matches!(dispatch, Dispatch::FeatureParameterInput) {
                let dim = i.interface(dispatch)?;
                r["expression"] = json!(dim.text("Expression").ok());
                r["default_expression"] = json!(dim.text("DefaultExpression").ok());
                r["limit_count"] = json!(dim.int("LimitListCount").ok());
                r["limits"] = limits::describe(&d, &dim)?;
            } else {
                let mask = i.int("EntityType")?;
                r["entity_type"] = json!(mask);
                r["accepts"] = json!(accepted(mask));
            }
        } else {
            r["kind"] = json!("unknown");
        }
        Ok(r)
    })?;
    out["sha256"] = json!(key);
    out["punch"] = json!(def.flag("IsPunchTool")?);
    let table = def.flag("IsTableDriven")?;
    out["table_driven"] = json!(table);
    if table {
        let rows = def.obj("iFeatureTable")?.obj("iFeatureTableRows")?;
        out["rows"] = inspect::page(&rows, p.row_offset, |r| {
            Ok(json!({"member":r.text("MemberName")?}))
        })?;
        if let Some(active) = def.optional("ActiveTableRow")? {
            out["active"] =
                json!({"index":active.int("Index")?,"member":active.text("MemberName")?});
        }
    }
    if let Some(dims) = p.dimensions {
        // Report the source inputs above, even when a preview concerns a
        // dimension outside the requested page. This definition is disposable.
        let mut preview = Vec::with_capacity(dims.len());
        for dim in dims {
            let item = inputs.item(dim.index)?;
            ensure!(
                item.int("Type")? == 83943936,
                "IDE input {} is not a dimension",
                dim.index
            );
            let input = item.interface(Dispatch::FeatureParameterInput)?;
            let mut result = limits::apply(&d, &input, &dim.expression)?;
            result["index"] = json!(dim.index);
            preview.push(result);
        }
        out["dimensions"] = json!(preview);
    }
    Ok(out)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn position_frame() -> Result<()> {
        let mut p = FeaturePosition {
            point_mm: [5., 2., 4.],
            x_axis: [0., 3., 0.],
            rotation_deg: Some(-90.),
        };
        let (dir, rad) = p.frame([2., 3., 4.], [0., 0., -2.])?;
        assert_eq!(dir, [0., 1., 0.]);
        assert_eq!(rad, -std::f64::consts::FRAC_PI_2);
        assert!(p.frame([0.; 3], [0., 0., 1.]).is_err());
        p.x_axis = [0., 1., 0.1];
        assert!(p.frame(p.point_mm, [0., 0., 1.]).is_err());
        p.x_axis = [0.; 3];
        assert!(p.check().is_err());
        Ok(())
    }
    #[test]
    fn ide_inputs() -> Result<()> {
        assert_eq!(
            accepted(16 | 64 | 256),
            ["linear_edge", "work_axis", "sketch_line"]
        );
        assert_eq!(accepted(4096 | 8192), ["planar_face", "work_plane"]);
        compatible(128, sketch_mask(Element::Ellipse))?;
        compatible(512, sketch_mask(Element::Arc))?;
        assert!(compatible(2, sketch_mask(Element::Line)).is_err());
        assert_eq!(subtype(83944960)?.1, "vector");
        assert!(subtype(0).is_err());
        Ok(())
    }
}
