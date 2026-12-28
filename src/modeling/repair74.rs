//! Repair unlinked imported bases. A sheet stays a sheet on Redefine in
//! Inventor 2023, so preserve it and add a patch and a stitch. For a solid,
//! do the delete-and-heal privately and redefine only the original base.
use super::*;
use isolation::{History, files};
use sketch_guard::key;
use std::{collections::BTreeMap, fs, path::Path};
mod plan;
mod rim;
mod stitch;
mod trial;
mod verify;

#[derive(Deserialize, serde::Serialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ImportRepairAction {
    /// Close the sole free rim of an imported sheet. Review its geometry before writing.
    Cap { max_perimeter_mm: f64 },
    /// Add one patch per reviewed planar opening and stitch all sheets in a single operation.
    CapOpenings {
        /// Number of independent free rims, from 1 to 32.
        expected_openings: i32,
        /// Every one-based ID reported by inventor_import_openings, each exactly once.
        fill_openings: Vec<i32>,
        /// Largest allowed individual perimeter in mm.
        max_perimeter_mm: f64,
        /// Sum of all cap areas must not exceed this value.
        max_total_area_mm2: f64,
    },
    /// Patch the reviewed planar regions in one stitch. Preserve every inner loop as a hole.
    CapRegions {
        /// Number of free loops before patching, from 1 to 32.
        expected_openings: i32,
        /// Exact patch_loops from inventor_import_patch_regions. One array per patch, outer ID first, followed by hole IDs. Every ID must occur exactly once.
        patch_loops: Vec<Vec<i32>>,
        /// Maximum perimeter of any single outer or inner loop in mm.
        max_perimeter_mm: f64,
        /// Upper bound on net patch area after subtracting holes.
        max_total_area_mm2: f64,
    },
    /// Join the reviewed sheet bases and close only the remaining patch regions.
    StitchSheets {
        /// Number of independent sheet bases, from 2 to 64.
        expected_bases: i32,
        /// Number of coincident pairs after any straight-edge or circular subdivision. Copy seam_count from the plan.
        expected_seams: i32,
        /// Copy plan_sha256 from inventor_import_stitch_plan for the current saved document.
        plan_sha256: String,
        /// Exact remaining loop groups. First ID is the exterior, then the holes. Empty for stitch alone.
        patch_loops: Vec<Vec<i32>>,
        /// Bound on any remaining loop perimeter in mm. Zero permitted for stitch alone.
        max_perimeter_mm: f64,
        /// Bound on the net area of all patches. Zero permitted for stitch alone.
        max_total_area_mm2: f64,
    },
    /// Heal 1 to 64 explicit one-based body face indices. Limit their total original area.
    HealFaces { faces: Vec<i32>, max_area_mm2: f64 },
}
request!(ImportRepair {
    document_id:String,
    repair:ImportRepairAction,
    /// Required final volume of the single closed solid, mm^3.
    expected_volume_mm3:f64,
    /// Identity from preview, bound to the source, action, volume and undo history.
    expected_identity:Option<String>,
    #[serde(default)]
    commit:bool
});
request!(ImportRepairExport {
    document_id: String,
    repair: ImportRepairAction,
    expected_volume_mm3: f64,
    /// Identity from inventor_repair_import preview.
    expected_identity: String
});

pub fn repair_import(a: &Obj, p: ImportRepair) -> Result<Value> {
    trial::run(a, p, false)
}
pub fn repair_import_export(a: &Obj, p: ImportRepairExport) -> Result<Value> {
    trial::run(
        a,
        ImportRepair {
            document_id: p.document_id,
            repair: p.repair,
            expected_volume_mm3: p.expected_volume_mm3,
            expected_identity: Some(p.expected_identity),
            commit: false,
        },
        true,
    )
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-5 + b.abs() * 1e-7
}
// A fixed absolute tolerance alone can accept nearly twice the requested
// volume of a microscopic part. Keep the routine tolerance for larger parts.
fn volume_matches(actual: f64, expected: f64) -> bool {
    close(actual, expected) && (actual - expected).abs() <= expected * 1e-4
}
fn healthy(o: &Obj) -> Result<()> {
    ensure!(
        o.int("HealthStatus")? == 11778 && !o.flag("Suppressed")?,
        "Expected a healthy unsuppressed feature"
    );
    Ok(())
}
fn independent(x: &Ctx<'_>) -> Result<()> {
    ensure!(
        !x.d.flag("RequiresUpdate")?
            && x.d.obj("ReferencingDocuments")?.int("Count")? == 0
            && !x.c.flag("IsiPartFactory")?
            && !x.c.flag("IsiPartMember")?
            && x.c.obj("ModelStates")?.int("Count")? == 1
            && x.d.obj("ReferencedDocuments")?.int("Count")? == 0
            && x.d
                .obj("File")?
                .obj("ReferencedFileDescriptors")?
                .int("Count")?
                == 0,
        "Use an independent single-state IPT without linked files or open dependents"
    );
    Ok(())
}
fn base(x: &Ctx<'_>, solid: bool) -> Result<Obj> {
    independent(x)?;
    let bases = x.features()?.obj("NonParametricBaseFeatures")?;
    ensure!(
        bases.int("Count")? == 1,
        "Expected exactly one non-parametric base"
    );
    let f = bases.item(1)?;
    healthy(&f)?;
    ensure!(
        f.flag("IsSolid")? == solid,
        "Expected a {} base",
        if solid { "solid" } else { "sheet" }
    );
    let raw = f.read_key(0)?;
    ensure!(
        !raw.is_empty()
            && x.d
                .obj("ReferenceKeyManager")?
                .bind_key(&raw, 0)?
                .same(&f)?,
        "Cannot resolve the original base feature"
    );
    Ok(f)
}
fn single(x: &Obj, name: &str) -> Result<Obj> {
    let list = x.obj(name)?;
    ensure!(
        list.int("Count")? == 1,
        "Expected exactly one item in {name}"
    );
    list.item(1)
}
fn solid(b: &Obj, expected: f64) -> Result<Value> {
    let m = affine72::BodyMetrics::read(b)?;
    ensure!(m.shells == 1, "Expected one closed shell");
    ensure!(
        volume_matches(m.volume, expected),
        "Expected volume {expected} mm^3, got {}",
        m.volume
    );
    let area = b.obj("MassProperties")?.number("Area")? * 100.;
    ensure!(area.is_finite() && area > 0., "Invalid solid area");
    Ok(
        json!({"volume_mm3":m.volume,"area_mm2":area,"center_mm":m.center,"bounds_mm":inspect::bounds(&b.obj("RangeBox")?)?,
        "faces":m.faces,"edges":m.edges,"shells":m.shells,"closed":true,"validation_level":7}),
    )
}
fn source(x: &Ctx<'_>, is_solid: bool) -> Result<Obj> {
    let f = base(x, is_solid)?;
    ensure!(
        !f.flag("IsAssociative")?
                && !f.flag("IsOwnedByFeature")?
                // STEP sheets can be composite even with exactly one work
                // surface, body and shell. Validate those counts below.
                && (!is_solid || !f.flag("IsComposite")?)
                && !record::contains(&f, "InventorMcpControlShapeV1")?,
        "Expected an unlinked, unmanaged base"
    );
    ensure!(
        x.features()?.int("Count")? == 1
            && x.c.obj("Sketches")?.int("Count")? == 0
            && x.c.obj("Sketches3D")?.int("Count")? == 0,
        "Use a single imported base without sketches or downstream features"
    );
    Ok(f)
}

request!(ImportOpenings {
    document_id: String
});

pub fn import_openings(a: &Obj, p: ImportOpenings) -> Result<Value> {
    discover(a, p, false)
}

pub fn import_stitch_plan(a: &Obj, p: ImportOpenings) -> Result<Value> {
    stitch::discover(a, &p.document_id)
}

pub fn import_patch_regions(a: &Obj, p: ImportOpenings) -> Result<Value> {
    discover(a, p, true)
}

fn discover(a: &Obj, p: ImportOpenings, grouped: bool) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    ensure!(
        !d.flag("Dirty")?
            && d.flag("IsModifiable")?
            && a.obj("TransactionManager")?
                .pending_transaction()?
                .is_none(),
        "Use an idle, saved and active IPT"
    );
    files::path(&d, "ipt")?;
    let feature = source(&x, false)?;
    let body = sheet(&x, &feature)?;
    if grouped {
        let openings = rim::loops(&body, 1e6)?;
        let mut report = summary(&feature, &openings)?;
        plan::classify(&openings, &mut report)?;
        Ok(report)
    } else {
        summary(&feature, &rim::openings(&body, 1e6)?)
    }
}

fn sheet(x: &Ctx<'_>, feature: &Obj) -> Result<Obj> {
    ensure!(
        x.c.obj("SurfaceBodies")?.int("Count")? == 0,
        "Unexpected solid"
    );
    let b = single(&single(x.c, "WorkSurfaces")?, "SurfaceBodies")?;
    ensure!(
        single(feature, "SurfaceBodies")?.same(&b)?,
        "Base body identity mismatch"
    );
    Ok(b)
}

fn summary(feature: &Obj, openings: &[rim::Opening]) -> Result<Value> {
    let mut report = loop_summary(openings)?;
    report["feature_key"] = json!(key(feature)?);
    Ok(report)
}

fn loop_summary(openings: &[rim::Opening]) -> Result<Value> {
    let mut total = 0.;
    let mut max = 0.0f64;
    let mut rows = Vec::new();
    for (i, o) in openings.iter().enumerate() {
        let mut row = o.report.clone();
        row["id"] = json!(i + 1);
        total += row["area_mm2"].as_f64().context("Missing opening area")?;
        max = max.max(row["perimeter_mm"].as_f64().context("Missing perimeter")?);
        rows.push(row);
    }
    Ok(json!({"opening_count":rows.len(),"openings":rows,
        "total_area_mm2":total,"max_perimeter_mm":max}))
}

fn sheet_area(body: &Obj) -> Result<f64> {
    let faces = body.obj("Faces")?;
    let count = faces.int("Count")?;
    ensure!(
        (1..=8192).contains(&count),
        "Expected 1 to 8192 sheet faces"
    );
    let mut total = 0.;
    for i in 1..=count {
        let area = faces.item(i)?.obj("Evaluator")?.number("Area")? * 100.;
        ensure!(area.is_finite() && area > 0., "Invalid sheet area");
        total += area;
    }
    Ok(total)
}

fn check_ids(count: i32, ids: &[i32]) -> Result<()> {
    ensure!(
        (1..=32).contains(&count) && ids.len() == count as usize,
        "fill_openings must include every ID exactly once"
    );
    let mut sorted = ids.to_owned();
    sorted.sort_unstable();
    ensure!(
        sorted.into_iter().eq(1..=count),
        "fill_openings must include every ID exactly once"
    );
    Ok(())
}

// Every rim must still be uniquely identifiable after an unrelated
// feature regenerates the base. Do not assume a stable collection order.
fn reconcile(reviewed: &[rim::Opening], refreshed: &[rim::Opening]) -> Result<Vec<usize>> {
    ensure!(
        reviewed.len() == refreshed.len(),
        "Base openings changed during patching"
    );
    let mut seen = HashSet::new();
    reviewed
        .iter()
        .map(|rim| {
            let mut found = refreshed
                .iter()
                .enumerate()
                .filter(|(_, item)| item.report == rim.report);
            let (i, _) = found
                .next()
                .context("Cannot locate reviewed rim after patching")?;
            ensure!(
                found.next().is_none() && seen.insert(i),
                "Ambiguous opening after patching"
            );
            Ok(i)
        })
        .collect()
}

fn patch_sheet(
    x: &Ctx<'_>,
    feature: &Obj,
    reviewed: &[rim::Opening],
    groups: &[Vec<usize>],
) -> Result<()> {
    add_patches(x, feature, reviewed, groups)?;
    let n = i32::try_from(groups.len())?;
    let works = x.c.obj("WorkSurfaces")?;
    ensure!(
        works.int("Count")? == 1 + n,
        "Expected the original sheet and one patch per region"
    );
    let list = x.collection()?;
    for i in 1..=1 + n {
        list.call("Add", vec![works.item(i)?.as_arg()])?;
    }
    x.features()?
        .obj("KnitFeatures")?
        .make("Add", vec![list.as_arg(), 0.0001.into(), false.into()])?;
    Ok(())
}
fn add_patches(
    x: &Ctx<'_>,
    feature: &Obj,
    reviewed: &[rim::Opening],
    groups: &[Vec<usize>],
) -> Result<Vec<Obj>> {
    let mut added = Vec::with_capacity(groups.len());
    let patches = x.features()?.obj("BoundaryPatchFeatures")?;
    for (i, group) in groups.iter().enumerate() {
        // Even a patch on an unrelated rim can invalidate native edge
        // handles. Match the complete set on the original sheet each time.
        let refreshed;
        let indices;
        let current = if i == 0 {
            indices = (0..reviewed.len()).collect::<Vec<_>>();
            reviewed
        } else {
            let b = single(feature, "SurfaceBodies")?;
            refreshed = rim::loops(&b, 1e6)?;
            indices = reconcile(reviewed, &refreshed)?;
            &refreshed
        };
        let def = patches.make("CreateBoundaryPatchDefinition", vec![])?;
        let loops = def.obj("BoundaryPatchLoops")?;
        for &id in group {
            let edges = x.collection()?;
            for edge in &current[indices[id]].edges {
                edges.call("Add", vec![edge.as_arg()])?;
            }
            loops.make("Add", vec![edges.as_arg()])?;
        }
        ensure!(
            loops.int("Count")? == i32::try_from(group.len())?,
            "Patch lost a loop"
        );
        let patch = patches.make("Add", vec![def.as_arg()])?;
        healthy(&patch)?;
        added.push(patch);
    }
    Ok(added)
}

struct Review {
    report: Value,
    feature: Obj,
    selected: Selection,
}
enum Selection {
    Shell(Vec<rim::Opening>, Vec<Vec<usize>>),
    Faces(Vec<Obj>),
}
impl ImportRepair {
    fn validate(&self) -> Result<()> {
        ensure!(
            !self.document_id.trim().is_empty()
                && (1e-5..=1e18).contains(&self.expected_volume_mm3),
            "Invalid part or expected volume"
        );
        if self.commit || self.expected_identity.is_some() {
            let s = self
                .expected_identity
                .as_deref()
                .context("Preview and supply expected_identity before committing")?;
            ensure!(
                s.len() == 64 && s.bytes().all(|c| c.is_ascii_hexdigit()),
                "Invalid expected_identity"
            );
        }
        match &self.repair {
            ImportRepairAction::StitchSheets { .. } => stitch::validate(&self.repair)?,
            ImportRepairAction::Cap { max_perimeter_mm } => ensure!(
                *max_perimeter_mm > 0. && *max_perimeter_mm <= 1e6,
                "Invalid perimeter bound"
            ),
            ImportRepairAction::CapRegions {
                max_perimeter_mm,
                max_total_area_mm2,
                expected_openings,
                patch_loops,
            } => {
                plan::validate(
                    *expected_openings,
                    patch_loops,
                    *max_perimeter_mm,
                    *max_total_area_mm2,
                )?;
            }
            ImportRepairAction::CapOpenings {
                max_perimeter_mm,
                max_total_area_mm2,
                expected_openings,
                fill_openings,
            } => {
                ensure!(
                    *max_perimeter_mm > 0. && *max_perimeter_mm <= 1e6,
                    "Invalid perimeter bound"
                );
                ensure!(
                    *max_total_area_mm2 > 0. && *max_total_area_mm2 <= 1e12,
                    "Invalid total area bound"
                );
                check_ids(*expected_openings, fill_openings)?;
            }
            ImportRepairAction::HealFaces {
                faces,
                max_area_mm2,
            } => {
                let mut seen = HashSet::new();
                ensure!(
                    (1..=64).contains(&faces.len())
                        && faces.iter().all(|i| *i >= 1 && seen.insert(*i)),
                    "Select 1 to 64 distinct one-based faces"
                );
                ensure!(
                    *max_area_mm2 > 0. && *max_area_mm2 <= 1e12,
                    "Invalid area bound"
                );
            }
        }
        Ok(())
    }
    fn stitching(&self) -> bool {
        matches!(self.repair, ImportRepairAction::StitchSheets { .. })
    }
    fn heal(&self) -> bool {
        matches!(self.repair, ImportRepairAction::HealFaces { .. })
    }
    fn review(&self, x: &Ctx<'_>) -> Result<Review> {
        let f = source(x, self.heal())?;
        let (b, details, selected) = match &self.repair {
            ImportRepairAction::StitchSheets { .. } => bail!("Use the multi-sheet review"),
            ImportRepairAction::CapRegions {
                expected_openings,
                patch_loops,
                max_perimeter_mm,
                max_total_area_mm2,
            } => {
                let b = sheet(x, &f)?;
                let rims = rim::loops(&b, *max_perimeter_mm)?;
                let mut details = summary(&f, &rims)?;
                let groups = plan::classify(&rims, &mut details)?;
                plan::confirm(
                    &details,
                    *expected_openings,
                    patch_loops,
                    *max_total_area_mm2,
                )?;
                (b, details, Selection::Shell(rims, groups))
            }
            ImportRepairAction::Cap { max_perimeter_mm }
            | ImportRepairAction::CapOpenings {
                max_perimeter_mm, ..
            } => {
                let body = sheet(x, &f)?;
                let rims = rim::openings(&body, *max_perimeter_mm)?;
                let details = if let ImportRepairAction::CapOpenings {
                    expected_openings,
                    max_total_area_mm2,
                    ..
                } = &self.repair
                {
                    ensure!(
                        rims.len() == *expected_openings as usize,
                        "Opening count differs from expected_openings"
                    );
                    let summary = summary(&f, &rims)?;
                    let area = summary["total_area_mm2"]
                        .as_f64()
                        .context("Missing total area")?;
                    ensure!(
                        area <= *max_total_area_mm2,
                        "Total opening area {area} exceeds max_total_area_mm2"
                    );
                    summary
                } else {
                    ensure!(
                        rims.len() == 1,
                        "Expected a single opening. Review all rims with inventor_import_openings"
                    );
                    rims[0].report.clone()
                };
                let groups = (0..rims.len()).map(|i| vec![i]).collect();
                (body, details, Selection::Shell(rims, groups))
            }
            ImportRepairAction::HealFaces {
                faces,
                max_area_mm2,
            } => {
                ensure!(
                    x.c.obj("WorkSurfaces")?.int("Count")? == 0,
                    "Unexpected work surfaces"
                );
                let b = single(x.c, "SurfaceBodies")?;
                ensure!(
                    b.flag("IsSolid")? && single(&b, "FaceShells")?.flag("IsClosed")?,
                    "Expected a single-shell solid"
                );
                let list = b.obj("Faces")?;
                ensure!(
                    faces.len() < list.int("Count")? as usize,
                    "Cannot remove all faces"
                );
                let mut rows = vec![];
                let mut selected = vec![];
                let mut total = 0.;
                for &i in faces {
                    let face = list.item(i)?;
                    let area = face.obj("Evaluator")?.number("Area")? * 100.;
                    ensure!(area.is_finite() && area > 0., "Invalid selected face area");
                    total += area;
                    rows.push(json!({"index":i,"surface_type":face.int("SurfaceType")?,"area_mm2":area,
                        "point_mm":xyz(&face.obj("PointOnFace")?)?,"bounds_mm":inspect::bounds(&face.obj("Evaluator")?.obj("RangeBox")?)?}));
                    selected.push(face);
                }
                ensure!(
                    total <= *max_area_mm2,
                    "Selected area {total} exceeds max_area_mm2"
                );
                (
                    b,
                    json!({"faces":rows,"area_mm2":total}),
                    Selection::Faces(selected),
                )
            }
        };
        ensure!(
            single(&f, "SurfaceBodies")?.same(&b)?,
            "Base body identity mismatch"
        );
        let mut report = json!({"feature_key":key(&f)?,"repair":self.repair,"selection":details,
            "expected_volume_mm3":self.expected_volume_mm3,"faces":b.obj("Faces")?.int("Count")?,
            "edges":b.obj("Edges")?.int("Count")?,"bounds_mm":inspect::bounds(&b.obj("RangeBox")?)?});
        if !self.heal() {
            report["sheet_area_mm2"] = json!(sheet_area(&b)?);
        }
        Ok(Review {
            report,
            feature: f,
            selected,
        })
    }

    // Only ever called in a disposable copy. Carry the transient B-rep out
    // of the document-open transaction, never the temporary feature.
    fn candidate(&self, x: &Ctx<'_>, before: &Value) -> Result<(Obj, String)> {
        let r = self.review(x)?;
        ensure!(
            r.report == *before,
            "Different source faces on the private copy"
        );
        let list =
            x.a.obj("TransientObjects")?
                .make("CreateFaceCollection", vec![])?;
        let Selection::Faces(selected) = r.selected else {
            bail!("Expected selected solid faces")
        };
        for f in selected {
            list.call("Add", vec![f.as_arg()])?;
        }
        let tmp = x
            .features()?
            .obj("DeleteFaceFeatures")?
            .make("Add", vec![list.as_arg(), true.into()])?;
        files::update(x.d)?;
        healthy(&tmp)?;
        let body = single(x.c, "SurfaceBodies")?;
        solid(&body, self.expected_volume_mm3)?;
        Ok((
            x.a.obj("TransientBRep")?
                .make("Copy", vec![body.as_arg()])?,
            verify::geometry(x, &body, before)?.0,
        ))
    }
    fn apply(&self, x: &Ctx<'_>, before: &Value, candidate: Option<&Obj>) -> Result<Value> {
        if self.stitching() {
            return stitch::apply(x, self, before);
        }
        let r = self.review(x)?;
        ensure!(r.report == *before, "Repair selection changed");
        let mut source_stamp = None;
        match r.selected {
            Selection::Faces(_) => {
                let solid = candidate.context("Missing reviewed solid")?;
                r.feature.call("Redefine", vec![solid.as_arg()])?;
            }
            Selection::Shell(rims, groups) => {
                source_stamp = Some(verify::original_sheet(&single(
                    &r.feature,
                    "SurfaceBodies",
                )?)?);
                patch_sheet(x, &r.feature, &rims, &groups)?;
            }
        }
        files::update(x.d)?;
        let result = self.inspect(x, before)?;
        if let Some(stamp) = source_stamp {
            ensure!(
                result["base_faces_sha256"] == stamp,
                "Stitch changed original sheet face geometry"
            );
        }
        ensure!(base(x, self.heal())?.same(&r.feature)?, "Base was replaced");
        Ok(result)
    }
    fn inspect(&self, x: &Ctx<'_>, before: &Value) -> Result<Value> {
        let f = base(x, self.heal())?;
        let features = x.features()?;
        let n = features.int("Count")?;
        let count = match self.repair {
            ImportRepairAction::StitchSheets { .. } => bail!("Use the multi-sheet inspection"),
            ImportRepairAction::CapOpenings {
                expected_openings, ..
            } => expected_openings,
            ImportRepairAction::CapRegions {
                ref patch_loops, ..
            } => i32::try_from(patch_loops.len())?,
            ImportRepairAction::Cap { .. } => 1,
            ImportRepairAction::HealFaces { .. } => 0,
        };
        ensure!(
            key(&f)? == before["feature_key"] && n == if self.heal() { 1 } else { 2 + count },
            "Base key or feature count changed"
        );
        if !self.heal() {
            let patches = features.obj("BoundaryPatchFeatures")?;
            ensure!(patches.int("Count")? == count, "Wrong number of patches");
            for i in 1..=count {
                let patch = patches.item(i)?;
                healthy(&patch)?;
                if let ImportRepairAction::CapRegions { patch_loops, .. } = &self.repair {
                    let loops = patch.obj("Definition")?.obj("BoundaryPatchLoops")?;
                    ensure!(
                        loops.int("Count")? == i32::try_from(patch_loops[i as usize - 1].len())?,
                        "Native patch loop count changed"
                    );
                }
            }
            healthy(&single(&features, "KnitFeatures")?)?;
        }
        let body = single(x.c, "SurfaceBodies")?;
        let mut result = solid(&body, self.expected_volume_mm3)?;
        if !self.heal() {
            let total =
                before["selection"][if matches!(self.repair, ImportRepairAction::Cap { .. }) {
                    "area_mm2"
                } else {
                    "total_area_mm2"
                }]
                .as_f64()
                .context("Missing opening areas")?;
            let area = before["sheet_area_mm2"]
                .as_f64()
                .context("Missing source sheet area")?
                + total;
            ensure!(
                close(result["area_mm2"].as_f64().context("Missing area")?, area),
                "Repaired area differs from the sheet and reviewed patches"
            );
        }
        let (geometry, remaining) = verify::geometry(x, &body, before)?;
        result["geometry_sha256"] = json!(geometry);
        if let Some(remaining) = remaining {
            result["base_faces_sha256"] = json!(remaining);
        }
        result["feature_key"] = before["feature_key"].clone();
        result["feature_count"] = json!(n);
        result["method"] = json!(if self.heal() {
            "redefine"
        } else {
            "patch_stitch"
        });
        Ok(result)
    }
}
