//! Keep the sketch frame when Inventor resets its origin on PlanarEntity assignment.
use super::*;
use references::TrialFace;
use select::{distance, dot, sub, unit};
use std::rc::Rc;

const PLANE: i32 = 83887616;
const FACE: i32 = 67119408;
const FIXED: i32 = 12806;
const EPS: f64 = 1e-6;

pub(super) struct Mount {
    old_plane: Option<Obj>,
    target: Obj,
    pub(super) faces: ReviewedFaces,
    axes: [P3; 3],
    point: Option<Obj>,
    anchor: String,
    pub(super) destination: P3,
    pub(super) delta: P3,
    pub(super) token: String,
    pub(super) review: Value,
}
fn frame(s: &Obj) -> Result<[P3; 3]> {
    let m = s.obj("SketchToModelTransform")?;
    let mut basis = [[0.; 3]; 3];
    for (j, col) in basis.iter_mut().enumerate() {
        for (i, v) in col.iter_mut().enumerate() {
            *v = f64::try_from(
                &m.property_at("Cell", vec![(i as i32 + 1).into(), (j as i32 + 1).into()])?,
            )?;
        }
        *col = unit(*col)?;
    }
    Ok(basis)
}
fn destination(origin: P3, z: P3, base: P3, normal: P3, requested: Option<P3>) -> Result<P3> {
    let n = unit(normal)?;
    ensure!(
        dot(n, unit(z)?).abs() >= 1. - 1e-10,
        "Choose a parallel sketch support"
    );
    let t = dot(n, sub(base, origin));
    let p = requested.unwrap_or_else(|| std::array::from_fn(|i| origin[i] + t * n[i]));
    check::coord(p)?;
    let offset = dot(n, sub(p, base));
    ensure!(
        offset.abs() <= EPS,
        "Sketch origin must lie in the new plane"
    );
    // Use the actual projected coordinates to name the reusable fixed point.
    Ok(std::array::from_fn(|i| p[i] - offset * n[i]))
}
fn anchor_name(sketch: &str, point: P3) -> String {
    let nm = point.map(|x| (x * 1e6).round() as i64);
    let digest = references::hash(format!("{sketch}/{nm:?}").as_bytes());
    format!("MCP_IF_{}", &digest[..24])
}
fn valid_anchor(point: &Obj, name: &str, expected: P3) -> Result<()> {
    ensure!(
        point.int("Type")? == 83893504
            && point.text("Name")? == name
            && point.int("DefinitionType")? == FIXED
            && distance(xyz(&point.obj("Point")?)?, expected) <= EPS,
        "An existing sketch origin is driven or its fixed point has changed"
    );
    Ok(())
}
// A fresh BRep key context can serialize differently on a private SaveCopyAs.
// Rebind both original keys in each document before reusing their tokens.
#[derive(Default)]
pub(super) struct ReviewedFaces {
    old: Option<Rc<TrialFace>>,
    target: Option<Rc<TrialFace>>,
}

fn identity(
    x: &Ctx<'_>,
    support: &Obj,
    original: Option<&Rc<TrialFace>>,
) -> Result<(String, Option<Rc<TrialFace>>)> {
    match support.int("Type")? {
        PLANE => {
            ensure!(
                original.is_none(),
                "A reviewed face was replaced by a work plane"
            );
            Ok((key(support)?, None))
        }
        FACE => {
            ensure!(
                support.int("SurfaceType")? == 5890,
                "Only planar faces can support this sketch"
            );
            let f = if let Some(prior) = original {
                prior.verify(x.d, support)?;
                Rc::clone(prior)
            } else {
                Rc::new(TrialFace::read(x.d, support)?)
            };
            Ok((f.token().to_owned(), Some(f)))
        }
        _ => bail!("Use a native work plane or planar face"),
    }
}

fn distinct(a: &Obj, b: &Obj) -> Result<()> {
    ensure!(
        a.int("TransientKey")? != b.int("TransientKey")?
            || !a.obj("Parent")?.same(&b.obj("Parent")?)?,
        "Select a different planar face"
    );
    Ok(())
}

// WorkPlane.Dependents also lists both entries when the actual support is
// a face on an extrusion built on that plane. PlanarEntity and the rebound
// native face key determine the direct support in that case.
fn plane_links(sketch: bool, feature: bool, direct: Option<bool>) -> bool {
    sketch == feature && direct.is_none_or(|expected| sketch == expected)
}
fn attached(plane: &Obj, sketch_id: &str, feature_id: &str, direct: Option<bool>) -> Result<()> {
    if plane.int("Type")? != PLANE {
        return Ok(());
    }
    let mut sketch = false;
    let mut feature = false;
    for child in sketch_guard::group(plane, "Dependents")? {
        let id = key(&child)?;
        sketch |= id == sketch_id;
        feature |= id == feature_id;
    }
    ensure!(
        plane_links(sketch, feature, direct),
        "The sketch or feature dependency does not follow its support"
    );
    Ok(())
}

impl Mount {
    pub(super) fn read(
        x: &Ctx<'_>,
        s: &Obj,
        f: &Obj,
        p: &RebindIFeature,
        reviewed: &ReviewedFaces,
    ) -> Result<Self> {
        let sketch_id = key(s)?;
        let feature_id = key(f)?;
        let old = s.obj("PlanarEntity")?;
        let (old_id, old_face) = identity(x, &old, reviewed.old.as_ref())?;
        let axes = frame(s)?;
        let from = xyz(&s.obj("OriginPointGeometry")?)?;
        if let Some(existing) = s.optional("OriginPoint")? {
            let pos = xyz(&existing.obj("Point")?)?;
            valid_anchor(&existing, &anchor_name(&sketch_id, pos), from)?;
        }
        let (target, _) = x.boundary(&p.support)?;
        let (token, target_face) = identity(x, &target, reviewed.target.as_ref())?;
        if old_face.is_some() && target_face.is_some() {
            distinct(&old, &target)?;
        }
        ensure!(old_id != token, "Select a different support");
        let plane = if target_face.is_some() {
            ensure!(
                key(&target.obj("CreatedByFeature")?)? != feature_id,
                "An iFeature cannot depend on its own face"
            );
            target.obj("Geometry")?
        } else {
            target.obj("Plane")?
        };
        let base = xyz(&plane.obj("RootPoint")?)?;
        let normal = inspect::vector(&plane.obj("Normal")?)?;
        let dest = destination(from, axes[2], base, normal, p.origin_mm)?;
        let anchor = anchor_name(&sketch_id, dest);
        let points = x.c.obj("WorkPoints")?;
        let point = points.item(anchor.as_str()).ok();
        if let Some(existing) = &point {
            valid_anchor(existing, &anchor, dest)?;
        }
        attached(&old, &sketch_id, &feature_id, Some(true))?;
        attached(
            &target,
            &sketch_id,
            &feature_id,
            old_face.is_none().then_some(false),
        )?;
        let selection = match &p.support {
            Boundary::Plane { name } => json!({"kind":"plane","name":name}),
            Boundary::Face { body, index, .. } => json!({"kind":"face","body":body,"index":index}),
        };
        let delta = sub(dest, from);
        let review = json!({"selection":selection,"original_support_key":old_id,"target_support_key":token,
            "sketch_key":sketch_id,"axes":axes,"original_origin_mm":from,"origin_mm":dest,"delta_mm":delta,
            "requested_origin_mm":p.origin_mm,"fixed_point":anchor,"create_fixed_point":point.is_none()});
        Ok(Self {
            old_plane: old_face.is_none().then_some(old),
            target,
            faces: ReviewedFaces {
                old: old_face,
                target: target_face,
            },
            axes,
            point,
            anchor,
            destination: dest,
            delta,
            token,
            review,
        })
    }
    pub(super) fn change(&self, x: &Ctx<'_>, s: &Obj) -> Result<()> {
        let new_point;
        let anchor = if let Some(existing) = &self.point {
            existing
        } else {
            new_point = x.c.obj("WorkPoints")?.make(
                "AddFixed",
                vec![x.p3(self.destination)?.as_arg(), false.into()],
            )?;
            new_point.set("Name", self.anchor.as_str())?;
            new_point.set("Visible", false)?;
            &new_point
        };
        s.set_ref("PlanarEntity", &self.target)
            .context("Inventor rejected the new sketch support")?;
        s.set_ref("OriginPoint", anchor)
            .context("Cannot restore the sketch origin")?;
        Ok(())
    }
    pub(super) fn verify(&self, x: &Ctx<'_>, s: &Obj, f: &Obj) -> Result<()> {
        let active = s.obj("PlanarEntity")?;
        if let Some(face) = &self.faces.target {
            face.verify(x.d, &active)?;
        } else {
            ensure!(
                key(&active)? == self.token,
                "The sketch moved to a different plane"
            );
        }
        valid_anchor(&s.obj("OriginPoint")?, &self.anchor, self.destination)?;
        let pos = xyz(&s.obj("OriginPointGeometry")?)?;
        ensure!(
            distance(pos, self.destination) <= EPS
                && frame(s)?
                    .into_iter()
                    .zip(self.axes)
                    .all(|(a, b)| distance(a, b) <= 1e-7),
            "Inventor changed the reviewed origin or orientation"
        );
        let sketch_id = key(s)?;
        let feature_id = key(f)?;
        attached(&active, &sketch_id, &feature_id, Some(true))?;
        if let Some(old) = &self.old_plane {
            attached(
                old,
                &sketch_id,
                &feature_id,
                self.faces.target.is_none().then_some(false),
            )?;
        } else if let Some(original) = &self.faces.old {
            let previous = original.bind_planar(x.d)?;
            if self.faces.target.is_some() {
                distinct(&previous, &active)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn direct_and_indirect_work_plane_links() {
        for v in [false, true] {
            assert!(plane_links(v, v, Some(v)));
            assert!(!plane_links(v, v, Some(!v)));
            assert!(plane_links(v, v, None));
            for linked in [None, Some(true), Some(false)] {
                assert!(!plane_links(v, !v, linked));
            }
        }
    }

    #[test]
    fn preserve_in_plane_position() -> Result<()> {
        let origin = [-20., -15., 0.];
        let z = [0., 0., 1.];
        for n in [z, [0., 0., -1.]] {
            assert_eq!(
                destination(origin, z, [10., 20., 15.], n, None)?,
                [-20., -15., 15.]
            );
        }
        assert_eq!(
            destination(origin, z, [0.; 3], z, Some([1., 2., 0.]))?,
            [1., 2., 0.]
        );
        assert!(destination(origin, z, [0.; 3], z, Some([1., 2., 1.])).is_err());
        assert!(destination(origin, z, [0.; 3], [0., 1., 0.], None).is_err());
        Ok(())
    }
    #[test]
    fn near_plane_origin_is_projected_before_naming() -> Result<()> {
        let p = destination(
            [0.; 3],
            [0., 0., 1.],
            [0., 0., 15.],
            [0., 0., 1.],
            Some([3., 4., 15.00000075]),
        )?;
        assert_eq!(anchor_name("k", p), anchor_name("k", [3., 4., 15.]));
        Ok(())
    }
    #[test]
    fn stable_point_names_are_scoped_to_sketch_and_position() {
        let base = anchor_name("a", [1., 2., 3.]);
        assert_eq!(base, anchor_name("a", [1. + 1e-9, 2., 3.]));
        assert_ne!(base, anchor_name("a", [1., 2., 4.]));
        assert_ne!(base, anchor_name("b", [1., 2., 3.]));
    }
}
