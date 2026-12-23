//! Native work geometry from one IAM occurrence path. Local coordinates
//! come from the selected definition, never from already-transformed proxies.
use super::*;
use crate::com::Dispatch;
use crate::modeling::{
    cage::{add, cross, mul},
    select::{distance, dot, norm, sub, unit},
};
use serde::Serialize;
use std::collections::BTreeSet;

const ANGULAR: f64 = 1e-8;
const LINEAR: f64 = 1e-5;

request!(AssemblyDatums {
    document_id:String,
    /// Exact names from assembly_tree, root first. Use [] for the active IAM.
    path:Vec<String>,
    kind:DatumKind,
    /// Zero-based offset within WorkPoints, WorkAxes or WorkPlanes. Pages of 50.
    offset:Option<u32>
});

#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy)]
#[serde(rename_all = "lowercase")]
pub enum DatumKind {
    Point,
    Axis,
    Plane,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Placement {
    translation: P3,
    rotation: [P3; 3],
}

impl Placement {
    const IDENTITY: Self = Self {
        translation: [0.; 3],
        rotation: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
    };

    fn validate(self) -> Result<Self> {
        coord(self.translation)?;
        let [x, y, z] = self.rotation;
        ensure!(
            [x, y, z]
                .into_iter()
                .all(|v| (norm(v) - 1.).abs() < ANGULAR)
                && dot(x, y).abs() < ANGULAR
                && distance(cross(x, y), z) < ANGULAR,
            "Expected a right-handed rigid occurrence transform"
        );
        Ok(self)
    }

    fn read(o: &Obj) -> Result<Self> {
        let matrix = o.obj("Transformation")?;
        Self {
            translation: xyz(&matrix.obj("Translation")?)?,
            rotation: iam::rotation(&matrix)?,
        }
        .validate()
    }

    fn vector(self, v: P3) -> P3 {
        self.rotation.map(|row| dot(row, v))
    }
    fn point(self, p: P3) -> P3 {
        add(self.translation, self.vector(p))
    }
    fn compose(self, child: Self) -> Result<Self> {
        let rotation = self
            .rotation
            .map(|row| std::array::from_fn(|col| dot(row, child.rotation.map(|v| v[col]))));
        Self {
            translation: self.point(child.translation),
            rotation,
        }
        .validate()
    }
    fn close(self, other: Self) -> bool {
        distance(self.translation, other.translation) < LINEAR
            && self
                .rotation
                .into_iter()
                .zip(other.rotation)
                .all(|(u, v)| distance(u, v) < ANGULAR)
    }
}

fn key(obj: &Obj) -> Result<String> {
    let k = obj.read_key(0)?;
    ensure!(!k.is_empty(), "Missing native reference key");
    Ok(references::hash(&k))
}

fn validate_path(path: &[String]) -> Result<()> {
    ensure!(path.len() <= 32, "Use at most 32 occurrence levels");
    for name in path {
        check::label(name)?;
    }
    Ok(())
}

fn find_occurrence(list: &Obj, name: &str) -> Result<Obj> {
    let count = list.int("Count")?;
    ensure!(
        (0..=10000).contains(&count),
        "Unexpected occurrence collection size"
    );
    let mut found = None;
    for i in 1..=count {
        let o = list.item(i)?;
        if o.text("Name")? == name {
            ensure!(found.is_none(), "Missing or ambiguous occurrence {name}");
            found = Some(o);
        }
    }
    let o = found.with_context(|| format!("Missing or ambiguous occurrence {name}"))?;
    ensure!(!o.flag("Suppressed")?, "Suppressed occurrence {name}");
    ensure!(o.flag("Enabled")?, "Disabled occurrence {name}");
    let descriptor = o.obj("ReferencedDocumentDescriptor")?;
    ensure!(
        !descriptor.flag("ReferenceMissing")?
            && !descriptor.flag("ReferenceDisabled")?
            && !descriptor.flag("ReferenceInternalNameDifferent")?,
        "Missing, disabled or mismatched occurrence reference {name}"
    );
    Ok(o)
}

fn owner(c: &Obj) -> Result<Value> {
    let d = typed(c.obj("Document")?)?;
    let kind = match kind(&d)? {
        PART => "part",
        ASSEMBLY => "assembly",
        _ => bail!("Expected a part or assembly definition"),
    };
    ensure!(
        !d.flag("RequiresUpdate")?,
        "Update the source model before querying datums"
    );
    Ok(json!({
        "kind":kind,"file":d.text("FullFileName")?,"internal_name":d.text("InternalName")?,
        "geometry_version":c.text("ModelGeometryVersion")?,
        "model_state":c.obj("ModelStates")?.obj("ActiveModelState")?.text("Name")?,
        "dirty":d.flag("Dirty")?
    }))
}

struct Resolved {
    definition: Obj,
    source: Value,
    chain: Vec<Value>,
    world: Placement,
}
fn resolve(root: &Obj, path: &[String]) -> Result<Resolved> {
    walk(root, path, |_, _, _| Ok(()))
}

/// Walk native definitions while matching each level to its solved occurrence
/// in the root assembly. Return the leaf definition and its composed pose.
pub(in crate::modeling) fn visit_assembly_path(
    root: &Obj,
    path: &[String],
    visit: impl FnMut(&Obj, &Obj, &Obj) -> Result<()>,
) -> Result<(Obj, P3, [P3; 3])> {
    let r = walk(root, path, visit)?;
    Ok((r.definition, r.world.translation, r.world.rotation))
}

fn walk(
    root: &Obj,
    path: &[String],
    mut visit: impl FnMut(&Obj, &Obj, &Obj) -> Result<()>,
) -> Result<Resolved> {
    validate_path(path)?;
    let mut definition = root.clone();
    let mut source = owner(root)?;
    let mut chain = Vec::with_capacity(path.len());
    let mut world = Placement::IDENTITY;
    let mut context: Option<Obj> = None;
    for name in path {
        ensure!(source["kind"] == "assembly", "Cannot descend into a part");
        let native = find_occurrence(&definition.obj("Occurrences")?, name)?;
        let local = Placement::read(&native)?;
        let ty = native.int("DefinitionDocumentType")?;
        let interface = match ty {
            PART => Dispatch::PartDefinition,
            ASSEMBLY => Dispatch::AssemblyDefinition,
            _ => bail!("Expected an IPT or IAM occurrence"),
        };
        let state = native.text("ActiveModelState")?;
        world = world.compose(local)?;
        // SubOccurrences are already in the root IAM context. They provide
        // an independent check, not another transform to multiply in.
        let solved = if let Some(parent) = context {
            let proxy = find_occurrence(&parent.obj("SubOccurrences")?, name)?;
            ensure!(
                proxy.int("DefinitionDocumentType")? == ty
                    && proxy.text("ActiveModelState")? == state
                    && world.close(Placement::read(&proxy)?),
                "Solved occurrence pose or state differs from the native path at {name}"
            );
            proxy
        } else {
            native.clone()
        };
        definition = native.obj("Definition")?.interface(interface)?;
        visit(&native, &solved, &definition)?;
        source = owner(&definition)?;
        ensure!(
            source["model_state"] == state,
            "Occurrence and source model states differ at {name}"
        );
        chain.push(json!({"name":name,"key":key(&native)?,"model_state":state,
            "kind":source["kind"],"file":source["file"],"internal_name":source["internal_name"],
            "geometry_version":source["geometry_version"],"visible":solved.flag("Visible")?,
            "grounded":native.flag("Grounded")?,"translation_mm":local.translation,"rotation":local.rotation}));
        context = Some(solved);
    }
    Ok(Resolved {
        definition,
        source,
        chain,
        world,
    })
}

#[derive(Clone, Copy)]
enum Geometry {
    Point(P3),
    Axis {
        origin: P3,
        direction: P3,
    },
    Plane {
        origin: P3,
        x: P3,
        y: P3,
        normal: P3,
        flipped_y: bool,
    },
}

impl Geometry {
    fn plane(origin: P3, x: P3, y: P3, point: P3, normal: P3) -> Result<Self> {
        let (x, y, normal) = (unit(x)?, unit(y)?, unit(normal)?);
        let handed = dot(cross(x, y), normal);
        ensure!(
            dot(x, y).abs() < ANGULAR
                && dot(x, normal).abs() < ANGULAR
                && dot(y, normal).abs() < ANGULAR
                && (handed.abs() - 1.).abs() < ANGULAR
                && dot(normal, sub(point, origin)).abs() < LINEAR,
            "Inconsistent native work plane frame"
        );
        let flipped_y = handed < 0.;
        let y = if flipped_y { mul(y, -1.) } else { y };
        Ok(Self::Plane {
            origin,
            x,
            y,
            normal,
            flipped_y,
        })
    }
    fn read(w: &Obj, kind: DatumKind) -> Result<Self> {
        match kind {
            DatumKind::Point => Ok(Self::Point(xyz(&w.obj("Point")?)?)),
            DatumKind::Axis => {
                let line = w.obj("Line")?;
                Ok(Self::Axis {
                    origin: xyz(&line.obj("RootPoint")?)?,
                    direction: unit(inspect::vector(&line.obj("Direction")?)?)?,
                })
            }
            DatumKind::Plane => {
                let [origin, x, y] = w.work_plane_position()?;
                let plane = w.obj("Plane")?;
                Self::plane(
                    xyz(&origin)?,
                    inspect::vector(&x)?,
                    inspect::vector(&y)?,
                    xyz(&plane.obj("RootPoint")?)?,
                    inspect::vector(&plane.obj("Normal")?)?,
                )
            }
        }
    }
    fn report(self, pose: Placement) -> Result<Value> {
        let origin = match self {
            Self::Point(p) => p,
            Self::Axis { origin, .. } | Self::Plane { origin, .. } => origin,
        };
        let origin_mm = pose.point(origin);
        coord(origin_mm)?;
        let mut result = json!({"origin_mm":origin_mm});
        let vector = |v| unit(pose.vector(v));
        match self {
            Self::Point(_) => {}
            Self::Axis { direction, .. } => result["direction"] = json!(vector(direction)?),
            Self::Plane {
                x,
                y,
                normal,
                flipped_y,
                ..
            } => {
                result["x_direction"] = json!(vector(x)?);
                result["y_direction"] = json!(vector(y)?);
                result["normal"] = json!(vector(normal)?);
                result["flipped_y"] = json!(flipped_y);
            }
        }
        Ok(result)
    }
}

// In Inventor 2023 the seven built-in IAM origin objects can report
// kBeyondStopNodeHealth even in a freshly updated assembly. Never extend
// that exception to user work features or to an ordinary part.
fn readable(
    kind: DatumKind,
    assembly: bool,
    origin: bool,
    definition: i32,
    index: i32,
    health: i32,
) -> bool {
    if health == 11778 {
        return true;
    }
    if health != 11785 || !assembly || !origin {
        return false;
    }
    matches!(
        (kind, definition, index),
        (DatumKind::Point, 12808, 1)
            | (DatumKind::Axis, 12552, 1..=3)
            | (DatumKind::Plane, 12044, 1..=3)
    )
}

pub fn assembly_datums(a: &Obj, p: AssemblyDatums) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let root = d.obj("ComponentDefinition")?;
    let version = root.text("ModelGeometryVersion")?;
    let r = resolve(&root, &p.path)?;
    let list = r.definition.obj(match p.kind {
        DatumKind::Point => "WorkPoints",
        DatumKind::Axis => "WorkAxes",
        DatumKind::Plane => "WorkPlanes",
    })?;
    let count = list.int("Count")?;
    ensure!(count >= 0, "Invalid datum collection count");
    let start = p.offset.unwrap_or_default().min(count as u32) as i32;
    let end = start.saturating_add(50).min(count);
    let mut items = Vec::new();
    let mut seen = BTreeSet::new();
    for offset in start..end {
        let index = offset + 1;
        let item = list.item(index)?;
        let name = item.text("Name")?;
        let health = item.int("HealthStatus")?;
        let origin = item.flag("IsCoordinateSystemElement")?;
        let definition = item.int("DefinitionType")?;
        ensure!(
            readable(
                p.kind,
                r.source["kind"] == "assembly",
                origin,
                definition,
                index,
                health
            ),
            "Unhealthy datum {name} (status {health})"
        );
        let id = key(&item)?;
        ensure!(seen.insert(id.clone()), "Duplicate native datum reference");
        let data = Geometry::read(&item, p.kind)
            .with_context(|| format!("Inspect work geometry {name}"))?;
        items.push(json!({"index":index,"name":name,"key":id,"health":health,
            "coordinate_system_element":origin,"definition_type":definition,
            "visible":item.flag("Visible")?,"local":data.report(Placement::IDENTITY)?,"world":data.report(r.world)?}));
    }
    let after = resolve(&root, &p.path)?;
    ensure!(
        version == root.text("ModelGeometryVersion")?
            && r.source == after.source
            && r.chain == after.chain
            && list.int("Count")? == count
            && r.world.close(after.world),
        "Assembly or source changed during datum inspection"
    );
    Ok(
        json!({"document_id":p.document_id,"path":p.path,"kind":p.kind,"geometry_version":version,
        "owner":r.source,"chain":r.chain,"translation_mm":r.world.translation,"rotation":r.world.rotation,
        "total":count,"next_offset":(end<count).then_some(end),"items":items}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn beyond_stop_node_is_limited_to_the_native_assembly_origin() {
        for (kind, definition, i) in [
            (DatumKind::Point, 12808, 1),
            (DatumKind::Axis, 12552, 3),
            (DatumKind::Plane, 12044, 2),
        ] {
            assert!(readable(kind, true, true, definition, i, 11785));
            assert!(readable(kind, false, false, definition, i, 11778));
            assert!(!readable(kind, false, true, definition, i, 11785));
            assert!(!readable(kind, true, false, definition, i, 11785));
            assert!(!readable(kind, true, true, definition - 1, i, 11785));
            assert!(!readable(kind, true, true, definition, 4, 11785));
            assert!(!readable(kind, true, true, definition, i, 11784));
        }
    }

    fn nested() -> Result<Placement> {
        let parent = Placement {
            translation: [50., 0., 40.],
            rotation: [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]],
        };
        let child = Placement {
            translation: [20., 0., 0.],
            rotation: [[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]],
        };
        parent.compose(child)
    }

    #[test]
    fn parent_then_child_with_noncommuting_rotations() -> Result<()> {
        let pose = nested()?;
        assert_eq!(pose.translation, [50., 20., 40.]);
        let point = Geometry::Point([1., 2., 3.]);
        assert_eq!(point.report(pose)?["origin_mm"], json!([53., 21., 42.]));
        let axis = Geometry::Axis {
            origin: [1., 2., 3.],
            direction: [0., 0., 1.],
        }
        .report(pose)?;
        assert_eq!(axis["origin_mm"], json!([53., 21., 42.]));
        assert_eq!(axis["direction"], json!([1., 0., 0.]));
        assert_eq!(pose.compose(Placement::IDENTITY)?, pose);
        assert_eq!(Placement::IDENTITY.compose(pose)?, pose);
        Ok(())
    }

    #[test]
    fn convert_native_plane_with_an_offset_root_and_reversed_y() -> Result<()> {
        let plane = Geometry::plane(
            [1., 2., 3.],
            [1., 0., 0.],
            [0., -1., 0.],
            [10., 30., 3.],
            [0., 0., 1.],
        )?;
        let local = plane.report(Placement::IDENTITY)?;
        assert_eq!(local["flipped_y"], true);
        assert_eq!(local["y_direction"], json!([0., 1., 0.]));
        let world = plane.report(nested()?)?;
        assert_eq!(world["origin_mm"], json!([53., 21., 42.]));
        assert_eq!(world["x_direction"], json!([0., 1., 0.]));
        assert_eq!(world["y_direction"], json!([0., 0., 1.]));
        assert_eq!(world["normal"], json!([1., 0., 0.]));
        Ok(())
    }

    #[test]
    fn reject_inconsistent_geometry_or_nonrigid_placement() {
        let [x, y, z] = Placement::IDENTITY.rotation;
        assert!(Geometry::plane([0.; 3], x, y, z, z).is_err());
        assert!(Geometry::plane([0.; 3], x, x, [0.; 3], z).is_err());
        assert!(Geometry::plane([0.; 3], x, y, [0.; 3], x).is_err());
        assert!(Geometry::plane([0.; 3], x, y, [0.; 3], [0.; 3]).is_err());
        for rotation in [[x, y, mul(z, -1.)], [x, mul(y, 2.), z], [x, x, z]] {
            assert!(
                Placement {
                    rotation,
                    ..Placement::IDENTITY
                }
                .validate()
                .is_err()
            );
        }
    }

    #[test]
    fn root_and_nested_paths_are_explicit_and_bounded() -> Result<()> {
        let mut input = json!({"document_id":"iam","path":[],"kind":"point"});
        let root: AssemblyDatums = serde_json::from_value(input.clone())?;
        validate_path(&root.path)?;
        input["path"] = json!(["Rail-A", "Slide"]);
        input["kind"] = json!("axis");
        input["offset"] = json!(0);
        let child: AssemblyDatums = serde_json::from_value(input.clone())?;
        validate_path(&child.path)?;
        input["offset"] = json!(-1);
        assert!(serde_json::from_value::<AssemblyDatums>(input).is_err());
        assert!(validate_path(&["".into()]).is_err());
        assert!(validate_path(&vec!["Rail".into(); 33]).is_err());
        Ok(())
    }
}
