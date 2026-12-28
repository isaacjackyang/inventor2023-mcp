//! Sew the complete set of independent sheet bases before closing missing
//! faces. Use the same native operation to discover, preview and commit.
//! Never select the stitched sheet or patches by visibility or ordinal.
use super::*;
use ImportRepairAction::StitchSheets;
mod analytic;
mod coverage;
use coverage::Coverage;

pub(super) fn validate(repair: &ImportRepairAction) -> Result<()> {
    let StitchSheets {
        expected_bases,
        expected_seams,
        plan_sha256,
        patch_loops,
        max_perimeter_mm,
        max_total_area_mm2,
    } = repair
    else {
        bail!("Expected a sheet stitch plan")
    };
    ensure!((2..=64).contains(expected_bases), "Expected 2 to 64 bases");
    ensure!(
        (*expected_bases - 1..=256).contains(expected_seams),
        "Invalid expected_seams for a connected stitch"
    );
    ensure!(
        plan_sha256.len() == 64 && plan_sha256.bytes().all(|b| b.is_ascii_hexdigit()),
        "Invalid plan_sha256"
    );
    if patch_loops.is_empty() {
        ensure!(
            (0.0..=1e6).contains(max_perimeter_mm) && (0.0..=1e12).contains(max_total_area_mm2),
            "Invalid stitch limits"
        );
        return Ok(());
    }
    let count = patch_loops.iter().map(Vec::len).sum::<usize>();
    plan::validate(
        i32::try_from(count)?,
        patch_loops,
        *max_perimeter_mm,
        *max_total_area_mm2,
    )
}

fn base_keys(x: &Ctx<'_>, pristine: bool) -> Result<Vec<String>> {
    independent(x)?;
    let fs = x.features()?;
    let bases = fs.obj("NonParametricBaseFeatures")?;
    let n = bases.int("Count")?;
    ensure!((2..=64).contains(&n), "Use 2 to 64 unlinked sheet bases");
    if pristine {
        ensure!(
            fs.int("Count")? == n
                && x.c.obj("WorkSurfaces")?.int("Count")? == n
                && x.c.obj("SurfaceBodies")?.int("Count")? == 0
                && x.c.obj("Sketches")?.int("Count")? == 0
                && x.c.obj("Sketches3D")?.int("Count")? == 0,
            "Use one work surface per base, without solids, sketches or other features"
        );
    }
    let manager = x.d.obj("ReferenceKeyManager")?;
    let mut keys = Vec::with_capacity(n as usize);
    for i in 1..=n {
        let f = bases.item(i)?;
        healthy(&f)?;
        ensure!(
            !f.flag("IsSolid")? && !f.flag("IsAssociative")?,
            "Expected independent sheet base {i}"
        );
        if pristine {
            ensure!(
                !f.flag("IsOwnedByFeature")? && !record::contains(&f, "InventorMcpControlShapeV1")?,
                "Expected unmanaged base {i}"
            );
        }
        let raw = f.read_key(0)?;
        ensure!(
            !raw.is_empty() && manager.bind_key(&raw, 0)?.same(&f)?,
            "Cannot rebind base {i}"
        );
        let key = references::hash(&raw);
        ensure!(!keys.contains(&key), "Repeated base reference key");
        keys.push(key);
    }
    Ok(keys)
}

fn revision(x: &Ctx<'_>) -> Result<String> {
    ensure!(
        !x.d.flag("Dirty")? && !x.d.flag("RequiresUpdate")?,
        "Expected a clean, current sheet model"
    );
    Ok(references::hash(&serde_json::to_vec(&(
        x.d.text("InternalName")?,
        x.d.text("DatabaseRevisionId")?,
        x.d.int("FileSaveCounter")?,
        x.c.text("ModelGeometryVersion")?,
        x.d.text("ModelStateName")?,
    ))?))
}

fn signature(x: &Ctx<'_>, id: &str, sha: &str, version: &str) -> Result<Value> {
    let keys = base_keys(x, true)?;
    let saved = revision(x)?;
    let pin = references::hash(&serde_json::to_vec(&(
        "stitch-sheets-v1",
        id,
        sha,
        version,
        &saved,
        &keys,
    ))?);
    Ok(
        json!({"base_count":keys.len(),"feature_keys":keys,"source_identity":pin,"revision_sha256":saved}),
    )
}

pub(super) fn review(x: &Ctx<'_>, p: &ImportRepair, sha: &str, version: &str) -> Result<Value> {
    let StitchSheets { expected_bases, .. } = &p.repair else {
        bail!("Missing stitch request")
    };
    let mut report = signature(x, &p.document_id, sha, version)?;
    ensure!(
        report["base_count"] == *expected_bases,
        "Source count differs from expected_bases"
    );
    report["repair"] = json!(p.repair);
    report["expected_volume_mm3"] = json!(p.expected_volume_mm3);
    Ok(report)
}

pub(super) fn discover(a: &Obj, id: &str) -> Result<Value> {
    let d = target(a, id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let tm = a.obj("TransactionManager")?;
    let history = History::read(&tm)?;
    let docs = a.obj("Documents")?;
    let count = docs.int("Count")?;
    let state = || -> Result<Value> {
        let (hash, version) = trial::source_state(&x, id)?;
        Ok(json!({"sha":hash,"source":signature(&x,id,&hash,&version)?}))
    };
    let before = state()?;
    let file = files::path(&d, "ipt")?;
    let dir = tempfile::Builder::new().prefix("stitch-").tempdir()?;
    let input = dir.path().join("Input.ipt");
    let sha = before["sha"].as_str().context("Missing file identity")?;
    files::duplicate(
        &BTreeMap::from([(file.clone(), sha.to_owned())]),
        &file,
        &input,
    )?;
    let silent = a.flag("SilentOperation")?;
    a.set("SilentOperation", true)?;
    let plan = files::with_cleanup(
        || files::run(a, &input, |q| Ok(join(q, &before["source"])?.plan)),
        || {
            a.set("SilentOperation", silent)?;
            ensure!(
                docs.int("Count")? == count && History::read(&tm)? == history && state()? == before,
                "Source or history changed during stitch planning"
            );
            Ok(())
        },
    )?;
    dir.close()?;
    Ok(plan)
}

// Collected work surfaces include those already consumed by the first knit.
// Bind only through the surviving native body of each requested feature.
fn indices(x: &Ctx<'_>, bodies: &[Obj]) -> Result<Vec<i32>> {
    let works = x.c.obj("WorkSurfaces")?;
    let n = works.int("Count")?;
    ensure!((1..=97).contains(&n), "Unexpected work surface inventory");
    let available = (1..=n)
        .map(|i| single(&works.item(i)?, "SurfaceBodies"))
        .collect::<Result<Vec<_>>>()?;
    let mut mapped = Vec::new();
    for body in bodies {
        let mut found = None;
        for (i, candidate) in available.iter().enumerate() {
            if candidate.same(body)? {
                ensure!(found.is_none(), "Ambiguous work surface");
                found = Some(i32::try_from(i + 1)?);
            }
        }
        let index = found.context("Native feature does not own an identifiable work surface")?;
        ensure!(!mapped.contains(&index), "Repeated sheet in stitch");
        mapped.push(index);
    }
    Ok(mapped)
}

fn knit(x: &Ctx<'_>, ids: &[i32]) -> Result<Obj> {
    let works = x.c.obj("WorkSurfaces")?;
    let list = x.collection()?;
    for &id in ids {
        list.call("Add", vec![works.item(id)?.as_arg()])?;
    }
    let feature = x.features()?.obj("KnitFeatures")?.make(
        "Add",
        vec![list.as_arg(), (gap::chain::JOIN / 10.).into(), false.into()],
    )?;
    files::update(x.d)?;
    healthy(&feature)?;
    Ok(feature)
}

fn piece(report: &Value, row: &Value) -> Result<([P3; 2], Option<P3>)> {
    let mut entries = report["split_edges"]
        .as_array()
        .context("Missing split edges")?
        .iter()
        .filter(|cut| cut["base"] == row["base"] && cut["edge"] == row["edge"]);
    let entry = entries.next().context("Missing source subdivision")?;
    ensure!(entries.next().is_none(), "Repeated source subdivision");
    let points = entry["points_mm"]
        .as_array()
        .context("Missing segment endpoints")?;
    let id = usize::try_from(row["piece"].as_u64().context("Invalid piece ID")?)?;
    ensure!((1..points.len()).contains(&id), "Unknown edge piece");
    let mid = if let Some(mids) = entry.get("midpoints_mm") {
        let values = mids.as_array().context("Missing arc midpoints")?;
        ensure!(
            values.len() + 1 == points.len(),
            "Missing a midpoint for an arc piece"
        );
        Some(serde_json::from_value(values[id - 1].clone())?)
    } else {
        None
    };
    Ok((
        [
            serde_json::from_value(points[id - 1].clone())?,
            serde_json::from_value(points[id].clone())?,
        ],
        mid,
    ))
}

struct Joined {
    plan: Value,
    knit: Obj,
    openings: Vec<rim::Opening>,
    groups: Vec<Vec<usize>>,
}

fn join(x: &Ctx<'_>, before: &Value) -> Result<Joined> {
    ensure!(
        before["revision_sha256"] == revision(x)?,
        "Sheet model differs from the reviewed saved revision"
    );
    let keys = base_keys(x, true)?;
    ensure!(
        json!(keys) == before["feature_keys"],
        "Base keys or order changed"
    );
    let bases = x.features()?.obj("NonParametricBaseFeatures")?;
    let mut bodies = Vec::new();
    let mut areas = Vec::new();
    let mut faces = 0;
    for i in 1..=bases.int("Count")? {
        let body = single(&bases.item(i)?, "SurfaceBodies")?;
        let count = body.obj("Faces")?.int("Count")?;
        ensure!(
            (1..=8192 - faces).contains(&count),
            "Use at most 8192 source faces"
        );
        faces += count;
        areas.push(sheet_area(&body)?);
        bodies.push(body);
    }
    let ids = indices(x, &bodies)?;
    let mut report = sheet_seams(x.c, &ids)?;
    // Pin the actual unused edges before Knit invalidates the source bodies.
    // Equal face sets and edge counts alone cannot prove the same rim survived.
    let circular = report["split_edges"]
        .as_array()
        .is_some_and(|cuts| cuts.iter().any(|cut| cut["midpoints_mm"].is_array()));
    let mut rim_proof = circular.then(analytic::Proof::default);
    let predicted = {
        let mut free = Vec::new();
        let mut pieces = Vec::new();
        let mut arcs = Vec::new();
        for row in report["unpaired"]
            .as_array()
            .context("Missing free edge IDs")?
        {
            let base = usize::try_from(row["base"].as_u64().context("Missing sheet ID")?)?;
            let edge = i32::try_from(row["edge"].as_i64().context("Missing edge ID")?)?;
            let owner = bodies
                .get(base.checked_sub(1).context("Invalid sheet ID")?)
                .context("Invalid source sheet")?;
            if row.get("piece").is_some() {
                let ([a, b], mid) = piece(&report, row)?;
                if let Some(m) = mid {
                    let source = owner.obj("Edges")?.item(edge)?;
                    rim_proof
                        .as_mut()
                        .context("Missing arc proof")?
                        .fragment(&source, [a, m, b])?;
                    arcs.push([a, m, b]);
                } else {
                    if let Some(proof) = &mut rim_proof {
                        proof.line([a, b])?;
                    }
                    pieces.push([a, b]);
                }
            } else {
                let source = owner.obj("Edges")?.item(edge)?;
                if let Some(proof) = &mut rim_proof {
                    proof.free(&source)?;
                }
                free.push(source);
            }
        }
        verify::split_boundary(&free, &pieces, &arcs)?
    };
    let digest = match report.get("split_edges") {
        Some(cuts) => verify::split_source(&bodies, cuts)?,
        None => verify::original_sheets(&bodies)?,
    };
    let analytic = circular
        .then(|| analytic::Proof::read(&bodies))
        .transpose()?;
    let planar = if !circular && report.get("split_edges").is_some() {
        Coverage::read(&bodies)?
    } else {
        None
    };
    let area = areas.iter().sum::<f64>();
    let feature = knit(x, &ids)?;
    let body = single(&feature, "SurfaceBodies")?;
    let closed = body.flag("IsSolid")?;
    ensure!(
        closed == single(&body, "FaceShells")?.flag("IsClosed")?
            && closed == (report["remaining_edges"] == 0),
        "Native stitch does not match the reviewed seam graph"
    );
    let joined_count = body.obj("Faces")?.int("Count")?;
    ensure!(
        close(sheet_area(&body)?, area),
        "Initial stitch changed the sheet area"
    );
    let actual = verify::original_sheet(&body)?;
    if let Some(proof) = &planar {
        let pin = proof.digest()?;
        ensure!(
            Coverage::body_digest(&body)? == pin,
            "Stitch changed planar coverage"
        );
        report["planar_coverage_sha256"] = json!(pin);
    }
    if let Some(proof) = &analytic {
        let pin = proof.digest()?;
        ensure!(
            analytic::Proof::body_digest(&body)? == pin,
            "Stitch changed analytic face coverage"
        );
        report["analytic_coverage_sha256"] = json!(pin);
    }
    // Without a demonstrable reduction in face count, every original
    // face and every predicted subdivision must survive independently.
    ensure!(
        (joined_count == faces && actual == digest)
            || (joined_count < faces && (planar.is_some() || analytic.is_some())),
        "Initial stitch changed an original face"
    );
    if report.get("split_edges").is_some() {
        report["joined_faces"] = json!(joined_count);
        report["subdivided_faces_sha256"] = json!(digest);
    }
    ensure!(
        base_keys(x, false)? == keys,
        "Base keys changed during initial stitch"
    );
    let openings = if closed {
        Vec::new()
    } else {
        rim::loops(&body, 1e6)?
    };
    let joined_free = openings.iter().map(|o| o.edges.len()).sum::<usize>();
    ensure!(
        report["opening_count"] == openings.len(),
        "Inventor changed the opening count"
    );
    let actual_free = openings.iter().flat_map(|o| o.edges.iter());
    if let Some(proof) = rim_proof {
        let pin = proof.digest()?;
        let mut actual = analytic::Proof::default();
        for edge in actual_free.clone() {
            actual.free(edge)?;
        }
        ensure!(
            pin == actual.digest()?,
            "Stitch changed the extent of unpaired curves"
        );
        report["unpaired_coverage_sha256"] = json!(pin);
        report["joined_free_edges"] = json!(joined_free);
    } else {
        ensure!(
            report["remaining_edges"] == joined_free,
            "Inventor changed the unpaired boundaries"
        );
    }
    if report["remaining_edges"] == joined_free {
        ensure!(
            verify::unpaired(actual_free)? == predicted,
            "Native stitch changed the geometry of unpaired edges"
        );
    }
    report["unpaired_sha256"] = json!(predicted);
    let mut loops = loop_summary(&openings)?;
    let groups = if closed {
        loops["patch_loops"] = json!([]);
        loops["regions"] = json!([]);
        loops["region_count"] = json!(0);
        vec![]
    } else {
        plan::classify(&openings, &mut loops)?
    };
    report
        .as_object_mut()
        .context("Invalid seam report")?
        .extend(loops.as_object().context("Invalid opening report")?.clone());
    report["base_count"] = json!(keys.len());
    report["feature_keys"] = json!(keys);
    report["areas_mm2"] = json!(areas);
    report["sheet_area_mm2"] = json!(area);
    report["base_faces_sha256"] = json!(actual);
    if let Some(proof) = planar
        && let Some(pin) = proof.complete(&openings, &groups)?
    {
        report["completed_coverage_sha256"] = json!(pin);
    }
    if let Some(proof) = analytic
        && !groups.is_empty()
    {
        report["completed_analytic_sha256"] = json!(proof.complete(&openings, &groups)?);
    }
    report["source_faces"] = json!(faces);
    report["closed_after_stitch"] = json!(closed);
    report["plan_sha256"] = json!(fingerprint(&before["source_identity"], &report)?);
    Ok(Joined {
        plan: report,
        knit: feature,
        openings,
        groups,
    })
}

fn fingerprint(origin: &Value, plan: &Value) -> Result<String> {
    Ok(references::hash(&serde_json::to_vec(&(
        "stitch-plan-v1",
        origin,
        plan,
    ))?))
}

fn confirm(repair: &ImportRepairAction, plan: &Value) -> Result<()> {
    let StitchSheets {
        expected_bases,
        expected_seams,
        patch_loops,
        max_perimeter_mm,
        max_total_area_mm2,
        plan_sha256,
    } = repair
    else {
        bail!("Missing stitch instructions")
    };
    ensure!(
        plan["base_count"] == *expected_bases,
        "Wrong expected_bases"
    );
    ensure!(
        plan["seam_count"] == *expected_seams,
        "Wrong expected_seams"
    );
    ensure!(
        plan["plan_sha256"] == *plan_sha256,
        "Stale plan_sha256. Repeat inventor_import_stitch_plan"
    );
    ensure!(
        plan["patch_loops"] == json!(patch_loops),
        "patch_loops differs from the stitch plan"
    );
    ensure!(
        plan["max_perimeter_mm"]
            .as_f64()
            .context("Missing perimeter")?
            <= *max_perimeter_mm,
        "Remaining rim exceeds max_perimeter_mm"
    );
    ensure!(
        plan["total_area_mm2"].as_f64().context("Missing area")? <= *max_total_area_mm2,
        "Patches exceed max_total_area_mm2"
    );
    Ok(())
}

pub(super) fn apply(x: &Ctx<'_>, p: &ImportRepair, before: &Value) -> Result<Value> {
    let joined = join(x, before)?;
    confirm(&p.repair, &joined.plan)?;
    if !joined.groups.is_empty() {
        let patches = add_patches(x, &joined.knit, &joined.openings, &joined.groups)?;
        let bodies = std::iter::once(&joined.knit)
            .chain(&patches)
            .map(|f| single(f, "SurfaceBodies"))
            .collect::<Result<Vec<_>>>()?;
        let ids = indices(x, &bodies)?;
        knit(x, &ids)?;
    }
    inspect(x, p, before, &joined.plan)
}

pub(super) fn inspect(
    x: &Ctx<'_>,
    p: &ImportRepair,
    before: &Value,
    plan: &Value,
) -> Result<Value> {
    confirm(&p.repair, plan)?;
    let keys = base_keys(x, false)?;
    ensure!(
        json!(keys) == before["feature_keys"] && before["feature_keys"] == plan["feature_keys"],
        "Base key or order changed"
    );
    let features = x.features()?;
    let patches = features.obj("BoundaryPatchFeatures")?;
    let knits = features.obj("KnitFeatures")?;
    let groups = plan["patch_loops"]
        .as_array()
        .context("Missing patch groups")?;
    let count = patches.int("Count")?;
    let num_knits = knits.int("Count")?;
    let n = features.int("Count")?;
    ensure!(
        count == i32::try_from(groups.len())?
            && num_knits == if count == 0 { 1 } else { 2 }
            && n == i32::try_from(keys.len())? + count + num_knits,
        "Unexpected stitch feature inventory"
    );
    for i in 1..=num_knits {
        healthy(&knits.item(i)?)?;
    }
    for i in 1..=count {
        let f = patches.item(i)?;
        healthy(&f)?;
        let loops = f.obj("Definition")?.obj("BoundaryPatchLoops")?;
        ensure!(
            loops.int("Count")? as usize
                == groups[i as usize - 1]
                    .as_array()
                    .context("Missing loops")?
                    .len(),
            "Changed patch loop count"
        );
    }
    let body = single(x.c, "SurfaceBodies")?;
    ensure!(
        single(&knits.item(num_knits)?, "SurfaceBodies")?.same(&body)?,
        "Stitch did not produce the final body"
    );
    let mut result = solid(&body, p.expected_volume_mm3)?;
    let area = plan["sheet_area_mm2"]
        .as_f64()
        .context("Missing sheet area")?
        + plan["total_area_mm2"]
            .as_f64()
            .context("Missing patch area")?;
    ensure!(
        close(
            result["area_mm2"].as_f64().context("Missing final area")?,
            area
        ),
        "Sheet and patch areas do not match the final solid"
    );
    let joined_count = plan
        .get("joined_faces")
        .unwrap_or(&plan["source_faces"])
        .as_i64()
        .context("Missing joined face count")?;
    let expected = joined_count + i64::from(count);
    let actual = result["faces"]
        .as_i64()
        .context("Missing final face count")?;
    let curved = plan["analytic_coverage_sha256"].is_string();
    if curved {
        let expected_coverage = if count == 0 {
            &plan["analytic_coverage_sha256"]
        } else {
            &plan["completed_analytic_sha256"]
        };
        ensure!(
            expected_coverage.as_str() == Some(analytic::Proof::body_digest(&body)?.as_str()),
            "Final stitch changed analytic face coverage"
        );
    }
    let (geometry, retained) = if actual == expected {
        let selection = json!({"repair":p.repair,"selection":plan});
        let (geometry, surviving) = verify::geometry(x, &body, &selection)?;
        // On a reopen (including a pure stitch) the face count often
        // stays fixed. Check the fine planar boundary in addition to the
        // face digest. An unmerged non-planar patch still has to pass the
        // independent native trim and control-net checks in geometry().
        if count == 0 && plan["planar_coverage_sha256"].is_string() {
            ensure!(
                Coverage::body_digest(&body)? == plan["planar_coverage_sha256"],
                "Closed stitch changed reviewed planar coverage"
            );
        } else if count > 0 && plan["completed_coverage_sha256"].is_string() {
            if let Some(proof) = Coverage::read(std::slice::from_ref(&body))? {
                ensure!(
                    proof.digest()? == plan["completed_coverage_sha256"],
                    "Patched solid changed reviewed planar coverage"
                );
            } else {
                let input = single(&knits.item(1)?, "SurfaceBodies")?;
                ensure!(
                    Coverage::body_digest(&input)? == plan["planar_coverage_sha256"],
                    "Stitched input changed reviewed planar coverage"
                );
            }
        }
        (
            geometry,
            surviving.context("Missing source face verification")?,
        )
    } else {
        // Knit may absorb a new patch into a coplanar neighbour. Inspect its
        // native input before accepting the merged, closed output boundary.
        ensure!(
            count > 0
                && actual < expected
                && (curved
                    || (plan["completed_coverage_sha256"].is_string()
                        && plan["completed_coverage_sha256"] == Coverage::body_digest(&body)?)),
            "Stitch changed the final face inventory or patch coverage"
        );
        let parent = single(&knits.item(1)?, "SurfaceBodies")?;
        let retained = verify::original_sheet(&parent)?;
        if curved {
            ensure!(
                analytic::Proof::body_digest(&parent)? == plan["analytic_coverage_sha256"],
                "Merged patch changed its input"
            );
        }
        for i in 0..groups.len() {
            let patch = single(&patches.item(i32::try_from(i + 1)?)?, "SurfaceBodies")?;
            verify::merged_patch(&patch, plan, i)?;
        }
        (verify::original_sheet(&body)?, retained)
    };
    if plan.get("split_edges").is_some() {
        result["merged_faces"] = json!(
            plan["source_faces"]
                .as_i64()
                .context("Missing source face count")?
                + i64::from(count)
                - actual
        );
        result["merged_patch_faces"] = json!(expected - actual);
    }
    ensure!(
        plan["base_faces_sha256"] == retained,
        "Stitch changed source sheet geometry"
    );
    result["method"] = json!("stitch_sheets");
    result["feature_keys"] = json!(keys);
    result["feature_count"] = json!(n);
    result["knit_count"] = json!(num_knits);
    result["patch_count"] = json!(count);
    result["base_faces_sha256"] = json!(retained);
    result["geometry_sha256"] = json!(geometry);
    result["selection"] = plan.clone();
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn request(loops: Vec<Vec<i32>>, perimeter: f64, area: f64) -> ImportRepairAction {
        StitchSheets {
            expected_bases: 3,
            expected_seams: 2,
            plan_sha256: "a".repeat(64),
            patch_loops: loops,
            max_perimeter_mm: perimeter,
            max_total_area_mm2: area,
        }
    }

    fn annulus() -> Value {
        json!({
            "base_count":3,"seam_count":2,"plan_sha256":"a".repeat(64),
            "feature_keys":["outside","inside","bottom"],
            "patch_loops":[[2,1]],"max_perimeter_mm":38.,"total_area_mm2":85.
        })
    }

    #[test]
    fn connected_seam_and_base_count_limits() {
        let valid = |bases, seams| {
            let mut action = request(vec![], 0., 0.);
            let StitchSheets {
                expected_bases,
                expected_seams,
                ..
            } = &mut action
            else {
                unreachable!()
            };
            *expected_bases = bases;
            *expected_seams = seams;
            validate(&action).is_ok()
        };
        for count in [2, 3, 64] {
            assert!(valid(count, count - 1));
            assert!(valid(count, 256));
            assert!(!valid(count, count - 2));
            assert!(!valid(count, 257));
        }
        for count in [i32::MIN, -1, 0, 1, 65, i32::MAX] {
            assert!(!valid(count, 64));
        }
        let other = ImportRepairAction::Cap {
            max_perimeter_mm: 40.,
        };
        assert!(validate(&other).is_err());
        assert!(confirm(&other, &annulus()).is_err());
    }

    #[test]
    fn plan_identity_must_be_exactly_64_hex_digits() {
        let valid = |value: String| {
            let mut action = request(vec![vec![2, 1]], 38., 85.);
            let StitchSheets { plan_sha256, .. } = &mut action else {
                unreachable!()
            };
            *plan_sha256 = value;
            validate(&action).is_ok()
        };
        assert!(valid("fB09".repeat(16)));
        for bad in [
            String::new(),
            "a".repeat(63),
            "0".repeat(65),
            "é".repeat(32),
            format!("{}g", "1".repeat(63)),
        ] {
            assert!(!valid(bad));
        }
    }

    #[test]
    fn both_stitch_paths_require_finite_bounded_limits() -> Result<()> {
        for groups in [vec![], vec![vec![1]]] {
            validate(&request(groups.clone(), 1e6, 1e12))?;
            for invalid in [-1., f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                assert!(validate(&request(groups.clone(), invalid, 1.)).is_err());
                assert!(validate(&request(groups.clone(), 1., invalid)).is_err());
            }
            assert!(validate(&request(groups.clone(), 1e6 + 1., 1.)).is_err());
            assert!(validate(&request(groups, 1., 1e12 + 1.)).is_err());
        }
        assert!(validate(&request(vec![vec![1]], 0., 1.)).is_err());
        assert!(validate(&request(vec![vec![1]], 1., 0.)).is_err());
        Ok(())
    }

    #[test]
    fn patch_groups_must_cover_each_loop_once() -> Result<()> {
        validate(&request(vec![vec![3], vec![2, 1]], 40., 100.))?;
        validate(&request(vec![(1..=32).collect()], 40., 100.))?;
        for groups in [
            vec![vec![]],
            vec![vec![1, 2], vec![]],
            vec![vec![1, 2], vec![2]],
            vec![vec![0, 1]],
            vec![vec![1, 3]],
            vec![vec![i32::MIN]],
            vec![(1..=33).collect()],
        ] {
            assert!(validate(&request(groups, 40., 100.)).is_err());
        }
        Ok(())
    }

    #[test]
    fn plan_is_bound_to_source_and_full_stitch_geometry() -> Result<()> {
        let mut plan = annulus();
        plan.as_object_mut().unwrap().remove("plan_sha256");
        plan["seams"] = json!([[1, 3], [2, 4]]);
        plan["base_faces_sha256"] = json!("b".repeat(64));
        let origin = json!("first");
        let pin = fingerprint(&origin, &plan)?;
        assert_eq!(pin, fingerprint(&origin, &plan)?);
        assert_ne!(pin, fingerprint(&json!("second"), &plan)?);
        for (key, replacement) in [
            ("seams", json!([[1, 4], [2, 3]])),
            ("feature_keys", json!(["inside", "outside", "bottom"])),
            ("patch_loops", json!([[1, 2]])),
            ("base_faces_sha256", json!("c".repeat(64))),
            ("unpaired_sha256", json!("d".repeat(64))),
            ("total_area_mm2", json!(84.9)),
        ] {
            let mut changed = plan.clone();
            changed[key] = replacement;
            assert_ne!(pin, fingerprint(&origin, &changed)?, "{key}");
        }
        Ok(())
    }

    #[test]
    fn confirmation_binds_group_roles_counts_identity_and_budgets() -> Result<()> {
        let action = request(vec![vec![2, 1]], 38., 85.);
        let plan = annulus();
        validate(&action)?;
        confirm(&action, &plan)?;
        for (field, value) in [
            ("base_count", json!(2)),
            ("seam_count", json!(3)),
            ("plan_sha256", json!("b".repeat(64))),
            ("patch_loops", json!([[1, 2]])),
            ("patch_loops", json!([[2], [1]])),
            ("max_perimeter_mm", json!(38.0001)),
            ("total_area_mm2", json!(85.0001)),
        ] {
            let mut changed = plan.clone();
            changed[field] = value;
            assert!(confirm(&action, &changed).is_err(), "{field}");
            changed.as_object_mut().unwrap().remove(field);
            assert!(confirm(&action, &changed).is_err(), "missing {field}");
        }
        Ok(())
    }

    #[test]
    fn pure_stitch_permits_zero_limits_only_without_remaining_patches() -> Result<()> {
        let mut closed = annulus();
        closed["patch_loops"] = json!([]);
        closed["max_perimeter_mm"] = json!(0.);
        closed["total_area_mm2"] = json!(0.);
        let pure = request(vec![], 0., 0.);
        validate(&pure)?;
        confirm(&pure, &closed)?;
        let patched = request(vec![vec![2, 1]], 38., 85.);
        assert!(confirm(&patched, &closed).is_err());
        assert!(confirm(&request(vec![], 38., 85.), &annulus()).is_err());
        Ok(())
    }
}
