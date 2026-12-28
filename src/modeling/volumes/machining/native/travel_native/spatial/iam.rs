//! Single IAM sweeps driven by existing, identified assembly sketches.
//! Selecting the source objects directly keeps the native feature graph intact.
use super::*;
use travel::spatial::{IamCurve, IamSources, LineMates};

// Directly projecting an IPT line into an IAM sketch can silently make a
// detached copy. Follow both live point projections through zero-offset
// assembly mates to the original line. Coordinates alone cannot prove this.
pub(in crate::modeling::volumes::machining::native) fn projected(
    c: &Obj,
    line: &Obj,
    via: &LineMates,
) -> Result<Value> {
    let proxy = via.source.entity(c)?;
    let owner = proxy.obj("ContainingOccurrence")?;
    let part = owner.obj("Definition")?;
    let original = proxy.obj("NativeObject")?;
    let sketch = original.obj("Parent")?;
    ensure!(
        line.int("Type")? == 83896064
            && original.int("Type")? == 83937280
            && feature_key(&original)? == via.reference_hash
            && sketch.int("HealthStatus")? == 11778
            && !part.obj("Document")?.flag("RequiresUpdate")?,
        "Invalid, changed or stale IPT line"
    );
    let mut endpoints = vec![];
    let constraints = c.obj("Constraints")?;
    for (field, name) in ["StartSketchPoint", "EndSketchPoint"]
        .into_iter()
        .zip(&via.mates)
    {
        let vertex = line.obj(field)?;
        ensure!(vertex.flag("Reference")?, "Detached IAM line endpoint");
        let node = vertex.obj("ReferencedEntity")?;
        let mate = constraints.item(name.as_str())?;
        ensure!(
            node.int("Type")? == 83893504
                && node.int("DefinitionType")? == 12808
                && !node.flag("Grounded")?
                && mate.text("Name")? == *name
                && mate.int("Type")? == 100665856
                && !mate.flag("Suppressed")?
                && mate.int("HealthStatus")? == 11778
                && mate.obj("Offset")?.number("Value")?.abs() < 1e-9,
            "Expected a projected assembly work point and active zero-offset mate"
        );
        let a = mate.obj("EntityOne")?;
        let b = mate.obj("EntityTwo")?;
        let other = if node.same(&a)? {
            b
        } else {
            ensure!(node.same(&b)?, "Mate does not drive this IAM point");
            a
        };
        ensure!(
            other.int("Type")? == 83893664 && other.obj("ContainingOccurrence")?.same(&owner)?,
            "Mate belongs to a different component"
        );
        let work = other.obj("NativeObject")?;
        let end = original.obj(field)?;
        // In Inventor 2023 PointWorkPointDef.Point can fail for 3D points.
        // DrivenBy exposes both Sketch3D and the exact SketchPoint3D.
        let driven = work.obj("DrivenBy")?;
        ensure!(
            work.int("DefinitionType")? == 12804
                && work.int("HealthStatus")? == 11778
                && driven.int("Count")? == 2
                && driven.item(1)?.same(&sketch)?
                && driven.item(2)?.same(&end)?,
            "Work point is not attached to the expected 3D line endpoint"
        );
        let expected = xyz(&proxy.obj(field)?.obj("Geometry")?)?;
        ensure!(
            select::distance(expected, xyz(&node.obj("Point")?)?) < 1e-5
                && select::distance(expected, xyz(&vertex.obj("Geometry3d")?)?) < 1e-5,
            "Stale or out-of-plane IPT line projection"
        );
        endpoints.push(
            json!({"mate":feature_key(&mate)?,"assembly_point":feature_key(&node)?,
            "part_point":feature_key(&work)?,"source_point":feature_key(&end)?}),
        );
    }
    Ok(
        json!({"owner":owner_key(&proxy)?,"curve":feature_key(&original)?,
        "sketch":feature_key(&sketch)?,"endpoints":endpoints}),
    )
}

fn identify(e: &Obj, pick: &IamCurve) -> Result<()> {
    ensure!(
        e.obj("Parent")?.text("Name")? == pick.source.planar()?
            && feature_key(e)? == pick.reference_hash,
        "Sweep source sketch or curve key changed"
    );
    Ok(())
}

fn confirm(path: &Obj, picks: &[IamCurve]) -> Result<Vec<Value>> {
    ensure!(
        path.int("Count")? as usize == picks.len(),
        "IAM source count changed"
    );
    let mut links = vec![];
    for (i, pick) in picks.iter().enumerate() {
        let entity = path.item(i as i32 + 1)?.obj("SketchEntity")?;
        identify(&entity, pick)?;
        if let Some(via) = &pick.via_3d {
            let assembly = entity.obj("Parent")?.obj("Parent")?;
            links.push(
                projected(&assembly, &entity, via)
                    .with_context(|| format!("Verify 3D link at segment {}", i + 1))?,
            );
        }
    }
    Ok(links)
}

pub(super) fn verify(def: &Obj, binding: &IamSources) -> Result<()> {
    confirm(&def.obj("Path")?, &binding.path)?;
    if let Some(picks) = &binding.guide {
        confirm(&def.obj("GuideRail")?, picks)?;
    }
    Ok(())
}

pub(super) fn path(c: &Obj, legs: &[Leg3], picks: &[IamCurve]) -> Result<(Obj, Vec<Value>)> {
    ensure!(
        legs.len() == picks.len() && !picks.is_empty(),
        "Missing IAM curve"
    );
    let list = c
        .obj("Application")?
        .obj("TransientObjects")?
        .make("CreateObjectCollection", vec![])?;
    for (leg, pick) in legs.iter().zip(picks) {
        let e = pick.source.entity(c)?;
        identify(&e, pick)?;
        let s = e.obj("Parent")?;
        ensure!(
            !e.flag("Construction")? && !s.flag("Consumed")? && s.int("HealthStatus")? == 11778,
            "Use healthy unconsumed IAM sketches and regular curves"
        );
        check_kind(&e, leg)?;
        list.call("Add", vec![e.as_arg()])?;
    }
    let path = c
        .obj("Features")?
        .make("CreateSpecifiedPath", vec![list.as_arg()])?;
    let links = confirm(&path, picks)?;
    check_path(&path, legs)?;
    Ok((path, links))
}

fn check_kind(e: &Obj, leg: &Leg3) -> Result<()> {
    let ty = e.int("Type")?;
    let matches = if let Some(p) = leg.poles_world_mm {
        matches!(ty, 83899136 | 83963904 | 84017920) || (ty == 83896064 && linear(&p))
    } else if leg.mid_world_mm.is_some() {
        ty == 83898880
    } else {
        ty == 83896064
    };
    ensure!(
        matches,
        "IAM source type differs from requested sweep segment"
    );
    Ok(())
}

// A collinear, strictly ordered cubic and its chord describe the very
// same oriented rail. Guide correspondence uses normal plane intersection,
// not spline parameter or arc fraction. No chord approximation is allowed.
pub(super) fn linear(p: &[P3; 4]) -> bool {
    let chord = sub(p[3], p[0]);
    let q = dot(chord, chord);
    if q <= 1e-12 {
        return false;
    }
    let mut prev = 0.;
    for &pole in &p[1..3] {
        let rel = sub(pole, p[0]);
        let t = dot(rel, chord) / q;
        if !(t > prev && t < 1. && select::distance(mul(chord, t), rel) < 1e-9) {
            return false;
        }
        prev = t;
    }
    true
}

pub(super) fn plan(c: &Obj, d: &Data, sources: &IamSources, active: bool) -> Result<Value> {
    ensure!(active, "IAM source binding requires an active assembly");
    let (_, mut links) = path(c, &d.path, &sources.path).context("Check existing path")?;
    if let (Some(legs), Some(picks)) = (&d.rail, &sources.guide) {
        links.extend(path(c, legs, picks).context("Check existing guide")?.1);
    }
    let mut report = json!({"verified":true,"path":sources.path,"guide":sources.guide,
        "scope":"Matched exact oriented curves and keys. Recheck the single native sweep after a source change."});
    if !links.is_empty() {
        // Even when endpoint coordinates and all keys survive an IPT edit,
        // require a new plan. Audit identity deliberately excludes revisions.
        let mut revisions = Vec::with_capacity(links.len());
        for via in sources
            .path
            .iter()
            .chain(sources.guide.iter().flatten())
            .filter_map(|pick| pick.via_3d.as_ref())
        {
            let owner = via.source.entity(c)?.obj("ContainingOccurrence")?;
            let version = owner.obj("Definition")?.text("ModelGeometryVersion")?;
            ensure!(!version.is_empty(), "Missing IPT source geometry version");
            revisions.push(references::hash(version.as_bytes()));
        }
        report["links_3d"] = json!(links);
        report["source_revisions_3d"] = json!(revisions);
    }
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn common_plane_accepts_reverse_bends_and_rejects_a_spatial_turn() {
        let arc = |start, mid, end, tangent, normal| Leg3 {
            spatial: false,
            source_3d: None,
            start_world_mm: start,
            mid_world_mm: Some(mid),
            end_world_mm: end,
            tangent,
            normal,
            length_mm: std::f64::consts::FRAC_PI_2,
            turn_deg: 90.,
            poles_world_mm: None,
        };
        let d = std::f64::consts::FRAC_1_SQRT_2;
        let y = [0., 1., 0.];
        let z = [0., 0., 1.];
        let mut legs = [
            arc([0.; 3], [0., 1. - d, d], [0., 1., 1.], z, y),
            arc([0., 1., 1.], [0., 1. + d, 2. - d], [0., 2., 2.], y, z),
        ];
        assert!(common_plane(&legs).is_some());
        legs[1] = arc(
            [0., 1., 1.],
            [1. - d, 1. + d, 1.],
            [1., 2., 1.],
            y,
            [1., 0., 0.],
        );
        assert!(common_plane(&legs).is_none());
    }

    #[test]
    fn linear_rail_requires_monotone_collinear_controls() {
        let mut p = [[1., 0., 0.], [1., 0.125, 0.5], [1., 0.75, 3.], [1., 1., 4.]];
        assert!(linear(&p));
        p[1][0] += 1e-6;
        assert!(!linear(&p));
        p[1][0] = 1.;
        p.swap(1, 2);
        assert!(!linear(&p));
        p[1] = p[0];
        assert!(!linear(&p));
    }
}
