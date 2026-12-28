//! Explicit STEP-only recognition using a local, isolated OpenCascade process.
//! The exact bytes used by the Part 21 guard are copied once into a fresh
//! directory. The worker never receives an original filename or a command.
use super::*;
pub(super) fn plan(raw: &[u8], p: &Reconstruct) -> Result<Value> {
    let axis = unit(p.axis.unwrap_or([0., 0., 1.]))?;
    let center = p.center_mm.unwrap_or_default();
    check::coord(center)?;
    if let Some(x) = p.x_direction {
        unit(cross(unit(x)?, axis))?;
    }
    let [sx, sy, sz] = p.factors.unwrap_or([1.; 3]);
    ensure!(
        (1e-5..=1e4).contains(&sx) && sx == sy && sx == sz,
        "Machined mode needs uniform positive factors"
    );
    ensure!(
        p.bore_stages.as_ref().is_none_or(Vec::is_empty)
            && p.turn_diameters.as_ref().is_none_or(Vec::is_empty),
        "Use bores and machined_flats for machined mode"
    );
    let input = json!({"axis":axis,"center":center,"x":p.x_direction,"scale":sx,
        "bores":p.bores,"flats":p.machined_flats});
    let request = serde_json::to_vec(&input)?;
    ensure!(request.len() <= 32768, "Too many machining edits");
    let dir = tempfile::tempdir()?;
    std::fs::write(dir.path().join("source.step"), raw)?;
    std::fs::write(dir.path().join("request.json"), request)?;
    let v = super::super::occ::run(dir.path(), include_str!("machined.py"))?;
    ensure!(
        v["method"] == "machined"
            && v["body_count"] == 1
            && v["volume_mm3"]
                .as_f64()
                .is_some_and(|m| m.is_finite() && m > EPS)
            && v["area_mm2"]
                .as_f64()
                .is_some_and(|m| m.is_finite() && m > EPS),
        "Invalid machined solid"
    );
    for q in [
        &v["centroid_mm"],
        &v["bounds_mm"]["min"],
        &v["bounds_mm"]["max"],
    ] {
        check::coord(serde_json::from_value::<P3>(q.clone())?)?;
    }
    let recipe = &v["recipe"];
    let steps = recipe["steps"]
        .as_array()
        .context("Missing generated steps")?;
    ensure!(
        (4..=160).contains(&steps.len())
            && steps.iter().all(|s| matches!(
                s["op"].as_str(),
                Some("work_geometry" | "sketch" | "revolve" | "extrude" | "hole")
            )),
        "Invalid machined feature sequence"
    );
    Job::parse(serde_json::from_value(recipe.clone())?)?.check()?;
    Ok(v)
}
