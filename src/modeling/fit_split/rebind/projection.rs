//! Repair the consumed sketch with associative projections. Keep the original
//! extrusion and never delete or convert existing sketch geometry.
use super::*;
use std::collections::BTreeMap;

type Link = (String, String);
type Contour = (bool, Vec<String>);

// A split edge can occur on several profile paths. Projecting the entire
// source curve in that case would not unambiguously preserve the selection.
fn mapped(contours: &[Contour], pairs: &[Link]) -> Result<Vec<Contour>> {
    let mut by_source = BTreeMap::new();
    let mut destinations = HashSet::new();
    for (src, dst) in pairs {
        ensure!(
            src != dst && by_source.insert(src, dst).is_none() && destinations.insert(dst),
            "Ambiguous projected curve identity"
        );
    }
    ensure!(contours.iter().any(|v| v.0), "No material path");
    let mut result = Vec::new();
    for (adds, path) in contours {
        ensure!(!path.is_empty(), "Empty profile path");
        let mut keys = Vec::new();
        for src in path {
            let dst = by_source
                .remove(src)
                .context("Missing or shared profile curve")?;
            keys.push(dst.clone());
        }
        keys.sort();
        result.push((*adds, keys));
    }
    ensure!(by_source.is_empty(), "Unselected projection");
    result.sort();
    Ok(result)
}

fn separate(source: &Obj, target: &Obj) -> Result<()> {
    ensure!(
        !source.same(target)? && source.obj("Parent")?.same(&target.obj("Parent")?)?,
        "Use two different sketches in the same part"
    );
    Ok(())
}

fn curves(path: &Obj) -> Result<Vec<Obj>> {
    let n = path.int("Count")?;
    ensure!((1..=4096).contains(&n), "Invalid profile path size");
    (1..=n).map(|j| path.item(j)?.obj("SketchEntity")).collect()
}

// Do not build a circular reference through an earlier projection.
fn upstream(entity: &Obj, target: &Obj) -> Result<()> {
    let mut origin = entity.clone();
    let mut seen = HashSet::new();
    while origin.flag("Reference")? {
        ensure!(
            seen.len() < 128 && seen.insert(key(&origin)?),
            "Cyclic or excessive projection chain"
        );
        origin = origin
            .obj("ReferencedEntity")
            .context("Disconnected source projection")?;
        ensure!(
            !origin.obj("Parent")?.same(target)?,
            "Source depends on the consumed sketch"
        );
    }
    Ok(())
}

/// Read only the native profile, including on a freshly reopened result.
/// Compare references in this document, and use the keys across documents.
pub(super) fn links(profile: &Obj, source: &Obj, target: &Obj) -> Result<Vec<Link>> {
    separate(source, target)?;
    let contours = profile_entities(profile, target)?;
    let mut pairs = Vec::new();
    let mut seen = HashSet::new();
    let mut projected = HashSet::new();
    for i in 1..=contours.len() {
        for curve in curves(&profile.item(i as i32)?)? {
            ensure!(curve.flag("Reference")?, "Unlinked profile curve");
            let src = curve
                .obj("ReferencedEntity")
                .context("Lost projected curve reference")?;
            ensure!(
                src.obj("Parent")?.same(source)? && !src.flag("Construction")?,
                "Projection points to the wrong source"
            );
            let a = key(&src)?;
            let b = key(&curve)?;
            ensure!(
                a != b && seen.insert(a.clone()) && projected.insert(b.clone()),
                "Repeated or self-referential profile curve"
            );
            pairs.push((a, b));
        }
    }
    pairs.sort();
    Ok(pairs)
}

pub(super) fn project(x: &Ctx<'_>, source: &Obj, target: &Obj) -> Result<(Obj, Vec<Link>)> {
    separate(source, target)?;
    ensure!(
        !source.flag("DeferUpdates")? && !target.flag("DeferUpdates")?,
        "Finish deferred sketch updates first"
    );
    let original = source
        .obj("Profiles")?
        .make("AddForSolid", vec![true.into()])?;
    let contours = profile_entities(&original, source)?;
    let mut inputs = Vec::new();
    let mut seen = HashSet::new();
    for i in 1..=contours.len() {
        for curve in curves(&original.item(i as i32)?)? {
            let id = key(&curve)?;
            ensure!(seen.insert(id.clone()), "Shared source profile curve");
            upstream(&curve, target)?;
            inputs.push((id, curve));
        }
    }
    let selected = x.collection()?;
    let mut pairs = Vec::new();
    for (id, curve) in inputs {
        let projected = target.make("AddByProjectingEntity", vec![curve.as_arg()])?;
        ensure!(
            projected.obj("Parent")?.same(target)?
                && projected.flag("Reference")?
                && projected.obj("ReferencedEntity")?.same(&curve)?
                && !projected.flag("Construction")?,
            "Inventor did not create the requested associative projection"
        );
        selected.call("Add", vec![projected.as_arg()])?;
        pairs.push((id, key(&projected)?));
    }
    pairs.sort();
    let expected = mapped(&contours, &pairs)?;
    target.call("Solve", vec![])?;
    target.call("UpdateProfiles", vec![])?;

    // Inventor 2023 can report AddsMaterial=false on a manually toggled
    // uncombined path while still extruding the hole as a solid. Ask the
    // native profile builder to classify nested paths. It ignores the
    // collection in combined mode, so remove only completely unrelated
    // paths from the temporary profile (never from the sketch).
    let profiles = target.obj("Profiles")?;
    let result = if expected.iter().any(|(adds, _)| !adds) {
        let profile = profiles.make("AddForSolid", vec![true.into()])?;
        let selected_keys: HashSet<&String> = pairs.iter().map(|(_, dst)| dst).collect();
        let n = profile.int("Count")?;
        ensure!((1..=128).contains(&n), "Unexpected combined profile size");
        for i in (1..=n).rev() {
            let path = profile.item(i)?;
            let ids = curves(&path)?.iter().map(key).collect::<Result<Vec<_>>>()?;
            let overlap = ids.iter().filter(|id| selected_keys.contains(*id)).count();
            if overlap == 0 {
                path.call("Delete", vec![])?;
            } else {
                ensure!(
                    overlap == ids.len(),
                    "Projected and existing paths intersect"
                );
            }
        }
        profile
    } else {
        profiles.make("AddForSolid", vec![false.into(), selected.as_arg()])?
    };
    ensure!(
        profile_entities(&result, target)? == expected && links(&result, source, target)? == pairs,
        "Projection changed the selected curves or material paths"
    );
    Ok((result, pairs))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn pair(a: &str, b: &str) -> Link {
        (a.into(), b.into())
    }
    fn path(adds: bool, names: &[&str]) -> Contour {
        (adds, names.iter().map(|s| s.to_string()).collect())
    }
    #[test]
    fn restores_holes_and_disjoint_material_by_key() -> Result<()> {
        let paths = [
            path(true, &["line", "arc"]),
            path(false, &["bore"]),
            path(true, &["boss"]),
        ];
        let pairs = [
            pair("arc", "a"),
            pair("boss", "c"),
            pair("bore", "b"),
            pair("line", "d"),
        ];
        assert_eq!(
            mapped(&paths, &pairs)?,
            [
                path(false, &["b"]),
                path(true, &["a", "d"]),
                path(true, &["c"])
            ]
        );
        Ok(())
    }
    #[test]
    fn rejects_ambiguous_mapping_and_shared_geometry() {
        let paths = [path(true, &["a", "b"])];
        for pairs in [
            [pair("a", "x"), pair("b", "x")],
            [pair("a", "x"), pair("a", "y")],
            [pair("a", "a"), pair("b", "y")],
        ] {
            assert!(mapped(&paths, &pairs).is_err());
        }
        assert!(
            mapped(
                &[path(true, &["a"]), path(false, &["a"])],
                &[pair("a", "x")]
            )
            .is_err()
        );
    }
    #[test]
    fn rejects_partial_profiles_and_unselected_links() {
        let pairs = [pair("a", "x"), pair("b", "y")];
        assert!(mapped(&[path(true, &["a"])], &pairs).is_err());
        assert!(mapped(&[path(true, &["a", "b"])], &pairs[..1]).is_err());
        assert!(mapped(&[path(false, &["a", "b"])], &pairs).is_err());
        assert!(mapped(&[path(true, &[])], &[]).is_err());
    }
}
