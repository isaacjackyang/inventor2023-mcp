//! One grounded top-level occurrence of the same saved IPT per reviewed frame.
//! The frames are fixed assembly poses. No guide sketch or component is edited.
use super::*;
mod link;
use crate::modeling::isolation::files;
pub use link::*;
use std::{collections::BTreeMap, path::Path, rc::Rc};

request!(FramePlacementPlan {
    document_id: String,
    placement: PlacementBatch,
});
request!(FramePlacement {
    document_id: String,
    placement: PlacementBatch,
    fingerprint: String,
});

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PlacementBatch {
    /// Absolute local path to a saved standalone, single-state solid IPT.
    part: String,
    /// Creates prefix-1, prefix-2 etc. Use 1-80 letters, digits, spaces, _ or -.
    prefix: String,
    /// Copy the entire frames array from inventor_assembly_path_frames. 1-64 stations.
    frames: Vec<PlacementFrame>,
}

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct PlacementFrame {
    station: usize,
    distance_mm: f64,
    center_mm: P3,
    tangent: P3,
    side: P3,
    normal: P3,
    angle_deg: f64,
    rotation_deg: f64,
    /// Row-major, columns X=tangent, Y=side, Z=normal, translation in mm.
    matrix: [[f64; 4]; 4],
}

#[derive(Serialize)]
struct Planned {
    station: usize,
    name: String,
    pose: Pose,
}

impl PlacementFrame {
    fn pose(&self) -> Result<Pose> {
        check::coord(self.center_mm)?;
        let [a, b, c, last] = self.matrix;
        ensure!(
            last == [0., 0., 0., 1.],
            "Expected an affine placement matrix"
        );
        let center = [a[3], b[3], c[3]];
        check::coord(center)?;
        ensure!(
            distance(center, self.center_mm) < 1e-6,
            "Frame center disagrees with matrix"
        );
        let [x, y, z] = [0, 1, 2].map(|j| [a[j], b[j], c[j]]);
        ensure!(
            [x, y, z]
                .into_iter()
                .zip([self.tangent, self.side, self.normal])
                .all(|(axis, declared)| distance(axis, declared) < 1e-9),
            "Frame axes disagree with matrix columns"
        );
        ensure!(
            (norm(x) - 1.).abs() < 1e-8
                && (norm(y) - 1.).abs() < 1e-8
                && (norm(z) - 1.).abs() < 1e-8
                && dot(x, y).abs() < 1e-8
                && distance(cross(x, y), z) < 1e-8,
            "Frame must be right-handed and orthonormal"
        );
        ensure!(
            self.angle_deg.abs() <= 180. && self.rotation_deg.abs() <= 180.,
            "Invalid frame angle"
        );
        Ok(Pose {
            translation_mm: center,
            rotation: [a, b, c].map(|r| [r[0], r[1], r[2]]),
        })
    }
}

fn check_prefix(prefix: &str) -> Result<()> {
    check::label(prefix)?;
    ensure!(
        prefix.chars().count() <= 80
            && prefix
                .chars()
                .all(|c| c.is_alphanumeric() || " _-".contains(c)),
        "Use 1-80 letters, digits, spaces, underscores or hyphens in prefix"
    );
    Ok(())
}

impl PlacementBatch {
    fn planned(&self) -> Result<Vec<Planned>> {
        check_prefix(&self.prefix)?;
        ensure!(
            (1..=64).contains(&self.frames.len()),
            "Use 1-64 placement frames"
        );
        let mut out: Vec<Planned> = Vec::new();
        for (i, f) in self.frames.iter().enumerate() {
            let station = i + 1;
            ensure!(
                f.station == station
                    && f.distance_mm.is_finite()
                    && if i == 0 {
                        f.distance_mm == 0.
                    } else {
                        f.distance_mm > self.frames[i - 1].distance_mm
                    },
                "Use consecutive stations starting at 1 with increasing distances from zero"
            );
            let pose = f
                .pose()
                .with_context(|| format!("Invalid placement at station {station}"))?;
            let seed = &self.frames[0];
            let delta = (f.angle_deg - seed.angle_deg - f.rotation_deg).to_radians();
            ensure!(
                (delta / 2.).sin().abs() < 1e-8,
                "Inconsistent relative angle at station {station}"
            );
            // A path frame's tangent rotates in the station plane. For parallel
            // planes, verify that the supplied rotation agrees with the axes.
            if distance(seed.normal, f.normal) < 1e-9 {
                let (s, c) = f.rotation_deg.to_radians().sin_cos();
                ensure!(
                    distance(f.tangent, add(mul(seed.tangent, c), mul(seed.side, s))) < 1e-8,
                    "Tangent disagrees with rotation at station {station}"
                );
            }
            ensure!(
                out.iter()
                    .all(|p| distance(p.pose.translation_mm, pose.translation_mm) > 1e-5),
                "Duplicate placement center at station {station}"
            );
            out.push(Planned {
                station,
                name: format!("{}-{station}", self.prefix),
                pose,
            });
        }
        Ok(out)
    }
}

fn check_names<'a>(current: impl Iterator<Item = &'a String>, planned: &[Planned]) -> Result<()> {
    let mut names: BTreeSet<_> = current.map(|s| s.to_lowercase()).collect();
    for item in planned {
        ensure!(
            names.insert(item.name.to_lowercase()),
            "Occurrence name already in use: {}",
            item.name
        );
    }
    Ok(())
}

// A trial opens a byte-for-byte sibling copy of the IAM. Its path and the
// transient open_document/disk distinction must not affect the fingerprint.
#[derive(Serialize, PartialEq)]
struct Inventory {
    iam_sha256: String,
    part_sha256: String,
    sources: BTreeMap<String, String>,
}

impl Inventory {
    fn read(x: &Ctx<'_>, part: &str) -> Result<Self> {
        let iam_sha256 = files::digest(&files::path(x.d, "iam")?)?;
        let part_sha256 = files::digest(Path::new(part))?;
        // Include the incoming file on both sides, even if not referenced yet.
        let mut sources = BTreeMap::from([(part.to_lowercase(), part_sha256.clone())]);
        for (doc, _) in source_files(x)? {
            let path = local(&doc.text("FullFileName")?, &["ipt", "iam"])?;
            if let std::collections::btree_map::Entry::Vacant(e) =
                sources.entry(path.to_lowercase())
            {
                e.insert(files::digest(Path::new(&path))?);
            }
        }
        Ok(Self {
            iam_sha256,
            part_sha256,
            sources,
        })
    }
}

fn verify_part(doc: &Obj, expected: &str) -> Result<()> {
    ensure!(
        kind(doc)? == PART
            && !doc.flag("Dirty")?
            && !doc.flag("RequiresUpdate")?
            && local(&doc.text("FullFileName")?, &["ipt"])?.eq_ignore_ascii_case(expected),
        "The IPT is dirty, out of date, or resolved to another file"
    );
    let def = doc.obj("ComponentDefinition")?;
    ensure!(
        def.obj("ModelStates")?.int("Count")? == 1
            && doc
                .obj("File")?
                .obj("ReferencedFileDescriptors")?
                .int("Count")?
                == 0,
        "Use a standalone IPT with one model state"
    );
    let bodies = def.obj("SurfaceBodies")?;
    let count = bodies.int("Count")?;
    ensure!(count > 0, "Expected a solid IPT");
    for i in 1..=count {
        ensure!(
            bodies.item(i)?.flag("IsSolid")?,
            "Expected solid part bodies for interference checks"
        );
    }
    Ok(())
}

// Tree inspection permits a missing descriptor in its display data.
// An edit must positively resolve every active node, including nested parts.
fn resolved(scene: &Scene) -> Result<()> {
    for node in scene.nodes.iter().filter(|node| !node.suppressed) {
        let descriptor = node
            .obj
            .obj("ReferencedDocumentDescriptor")
            .with_context(|| format!("Cannot inspect the reference at {:?}", node.path))?;
        let name = descriptor.text("FullDocumentName")?;
        ensure!(
            !descriptor.flag("ReferenceMissing")?
                && !name.trim().is_empty()
                && node.reference.as_deref() == Some(name.as_str()),
            "Unresolved or changed reference at {:?}",
            node.path
        );
    }
    Ok(())
}

struct Prepared {
    part: String,
    planned: Vec<Planned>,
    initial: Rc<Scene>,
    inventory: Inventory,
    report: Value,
}

fn prepare(x: &Ctx<'_>, id: &str, batch: &PlacementBatch) -> Result<Prepared> {
    let planned = batch.planned()?;
    ensure!(
        !x.d.flag("Dirty")? && !x.d.flag("RequiresUpdate")? && x.d.flag("IsModifiable")?,
        "Update and save the active assembly before placing frames"
    );
    ensure!(
        x.c.obj("ModelStates")?.int("Count")? == 1,
        "Frame placement requires one root assembly model state"
    );
    let part = local(&batch.part, &["ipt"])?;
    let link = crate::dependencies::check_link(x.a, x.d, &part)?;
    ensure!(
        link["checked"] == true && link["files"] == 1 && link["unresolved_enabled_native"] == 0,
        "Use a saved assembly and standalone IPT with no unresolved references"
    );
    if link["source"] == "open_document" {
        let doc = typed(x.a.obj("Documents")?.indexed("ItemByName", part.as_str())?)?;
        verify_part(&doc, &part)?;
    }
    let inventory = Inventory::read(x, &part)?;
    let initial = Scene::read(x)?;
    resolved(&initial)?;
    ensure!(
        initial.members.len() + planned.len() <= 256,
        "At most 256 occurrences including nested and new instances"
    );
    check_names(initial.layout.occurrences.keys(), &planned)?;
    let signature = initial.signature()?;
    let fingerprint = hash(&(
        "assembly_frame_placement_v1",
        id,
        batch,
        &part,
        &inventory,
        &signature,
    ))?;
    let report = json!({
        "document_id":id,"assembly_sha256":signature,"geometry_version":initial.version,
        "iam_sha256":inventory.iam_sha256,"part_sha256":inventory.part_sha256,
        "part":part,"link_check":link,"occurrences":planned,"grounded":true,
        "fingerprint":fingerprint,"can_trial":true,
        "scope":"Fixed assembly poses. Trial checks solid bodies against each other and existing active occurrences. No automatic path updates."
    });
    Ok(Prepared {
        part,
        planned,
        initial: Rc::new(initial),
        inventory,
        report,
    })
}

fn checked_placement(x: &Ctx<'_>, p: &FramePlacement) -> Result<Prepared> {
    let ready = prepare(x, &p.document_id, &p.placement)?;
    ensure!(
        ready.report["fingerprint"] == p.fingerprint,
        "Stale frame placement. Review the assembly, part and frames again"
    );
    Ok(ready)
}

pub fn assembly_frame_placement_plan(a: &Obj, p: FramePlacementPlan) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    Ok(prepare(&Ctx { a, d: &d, c: &c }, &p.document_id, &p.placement)?.report)
}

fn check_scene(initial: &Scene, now: &Scene, n: usize, moved: &BTreeSet<&str>) -> Result<()> {
    ensure!(
        initial.members.len() + n == now.members.len()
            && initial.layout.occurrences.len() + n == now.layout.occurrences.len(),
        "Unexpected occurrence count after placement"
    );
    ensure!(
        initial.layout.constraints == now.layout.constraints
            && initial.layout.joints == now.layout.joints,
        "Existing assembly relationships changed during placement"
    );
    for (name, original) in &initial.layout.occurrences {
        let current = now
            .layout
            .occurrences
            .get(name)
            .context("Existing occurrence disappeared")?;
        if moved.contains(name.as_str()) {
            original.check_attributes(current, false)?;
        } else {
            original
                .check(current, false)
                .with_context(|| format!("Placement changed {name}"))?;
        }
    }
    for before in &initial.members {
        let after = now.member(&before.path)?;
        let moving = before.path.len() == 1 && moved.contains(before.path[0].as_str());
        ensure!(
            before.key == after.key
                && before.reference == after.reference
                && before.part == after.part
                && before.suppressed == after.suppressed
                && before.grounded == after.grounded
                && before.flexible == after.flexible
                && before.model_state == after.model_state
                && match (before.pose, after.pose) {
                    (Some(a), Some(b)) => moving || a.near(&b),
                    (None, None) => true,
                    _ => false,
                },
            "Existing occurrence changed at {:?}",
            before.path
        );
    }
    Ok(())
}

fn place_batch(x: &Ctx<'_>, r: &Prepared, trial: bool) -> Result<Value> {
    let original_files = source_files(x)?;
    let all = x.c.obj("Occurrences")?;
    let mut inserted = Vec::with_capacity(r.planned.len());
    for item in &r.planned {
        let matrix = item.pose.matrix(x)?;
        let occ = all.make("Add", vec![r.part.as_str().into(), matrix.as_arg()])?;
        occ.set("Name", item.name.as_str())?;
        occ.set("Grounded", true)?;
        inserted.push(occ);
    }
    update(x)?;
    let now = Scene::read(x)?;
    resolved(&now)?;
    check_scene(&r.initial, &now, r.planned.len(), &BTreeSet::new())?;
    let paths: Vec<_> = r
        .planned
        .iter()
        .map(|p| std::slice::from_ref(&p.name))
        .collect();
    let mut occurrences = Vec::new();
    let mut keys: BTreeSet<_> = r
        .initial
        .members
        .iter()
        .filter(|m| m.path.len() == 1)
        .map(|m| m.key.clone())
        .collect();
    let mut document = None;
    for ((item, created), path) in r.planned.iter().zip(inserted).zip(&paths) {
        let member = now.member(path)?;
        let obj = now.object(path)?;
        let pose = member.pose.context("Missing inserted pose")?;
        ensure!(
            created.same(obj)?
                && member.part
                && member.grounded == Some(true)
                && keys.insert(member.key.clone())
                && !obj.flag("Adaptive")?
                && !obj.flag("IsPatternElement")?
                && pose.near(&item.pose),
            "Solved occurrence {} differs from its planned placement",
            item.name
        );
        let reference = member
            .reference
            .as_deref()
            .context("Missing inserted IPT reference")?;
        let path = reference
            .split_once('<')
            .map_or(reference, |(name, _)| name);
        ensure!(
            local(path, &["ipt"])?.eq_ignore_ascii_case(&r.part),
            "Inserted occurrence references a different IPT"
        );
        let source = typed(obj.obj("Definition")?.obj("Document")?)?;
        if let Some(first) = &document {
            ensure!(
                source.same(first)?,
                "Inserted occurrences resolved to different documents"
            );
        } else {
            verify_part(&source, &r.part)?;
            document = Some(source);
        }
        occurrences.push(
            json!({"station":item.station,"name":item.name,"pose":pose,"key":member.key,
            "grounded":member.grounded,"model_state":member.model_state}),
        );
    }
    // One analysis of all active leaves includes new/new and new/existing
    // pairs. Interference between untouched members is outside this edit.
    let hits = now.interference_in(x, &paths)?;
    verify_files(original_files)?;
    ensure!(
        Inventory::read(x, &r.part)? == r.inventory,
        "Source files changed during placement"
    );
    ensure!(
        now.version == x.c.text("ModelGeometryVersion")? && !x.d.flag("RequiresUpdate")?,
        "Assembly changed during placement verification"
    );
    ensure!(
        trial || hits.is_empty(),
        "Interference in frame placement during final verification"
    );
    Ok(
        json!({"occurrences":occurrences,"interference":hits,"collision_free":hits.is_empty(),
        "can_apply":trial && hits.is_empty(),
        "part":r.part,"part_sha256":r.inventory.part_sha256,"references_verified":true,
        "existing_verified":true,"geometry_version":now.version,"assembly_sha256":now.signature()?}),
    )
}

fn trial_placement(a: &Obj, p: &FramePlacement) -> Result<Value> {
    // Reject a dirty original before assembly_trial can select an in-memory
    // rollback. Introducing new references must be tested on a saved copy.
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    ensure!(
        !d.flag("Dirty")?,
        "Update and save the active assembly before placing frames"
    );
    let response = isolation::assembly_trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| checked_placement(&Ctx { a, d, c }, p),
        |x, r| {
            ensure!(!x.d.same(&d)?, "Frame placement trial must run on a copy");
            place_batch(x, &r, true)
        },
    )?;
    ensure!(
        response["trial_mode"] == "isolated_copy",
        "Frame placement requires an isolated trial"
    );
    Ok(response)
}

pub fn assembly_frame_placement_trial(a: &Obj, p: FramePlacement) -> Result<Value> {
    trial_placement(a, &p)
}

fn verify_trial(trial: &Value) -> Result<()> {
    let result = &trial["result"];
    ensure!(
        trial["rollback_verified"] == true
            && trial["history_verified"] == true
            && result["references_verified"] == true
            && result["existing_verified"] == true,
        "Frame placement trial could not verify the original assembly"
    );
    Ok(())
}

fn require_clear(trial: &Value) -> Result<()> {
    verify_trial(trial)?;
    let result = &trial["result"];
    ensure!(
        result["collision_free"] == true
            && result["interference"].as_array().is_some_and(Vec::is_empty),
        "Interference in frame placement. Inspect the trial. Original assembly unchanged"
    );
    Ok(())
}

pub fn assembly_frame_placement(a: &Obj, p: FramePlacement) -> Result<Value> {
    // Never test a new reference on the original. A failed live insertion
    // can leave Inventor dirty even when its transaction is aborted.
    require_clear(&trial_placement(a, &p)?)?;
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let ready = checked_placement(&x, &p)?;
    transaction(a, &d, "MCP place grounded frame occurrences", || {
        ensure!(
            ready.initial.version == x.c.text("ModelGeometryVersion")?,
            "Assembly changed before placement"
        );
        place_batch(&x, &ready, false)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn request() -> Result<Value> {
        let input = serde_json::from_value(json!({"source":{
            "kind":"route","origin_mm":[25,-10,7],"direction":[1,0,0],"x_direction":[0,1,0],
            "path":{"start_mm":[17,8],"segments":[{"kind":"arc","center_mm":[7,8],"sweep_deg":180}],
                "locations":{"kind":"equal","count":3}}
        }}))?;
        let report = crate::modeling::assembly_path_frames(None, input)?;
        Ok(json!({"document_id":"iam","placement":{
            "part":"C:/parts/Pin.ipt","prefix":"定位銷","frames":report["frames"]
        }}))
    }
    fn batch() -> Result<PlacementBatch> {
        Ok(serde_json::from_value::<FramePlacementPlan>(request()?)?.placement)
    }

    #[test]
    fn accepts_verbatim_path_frames_and_preserves_world_columns() -> Result<()> {
        let mut req = request()?;
        assert!(serde_json::from_value::<FramePlacement>(req.clone()).is_err());
        req["fingerprint"] = json!("digest");
        let edit: FramePlacement = serde_json::from_value(req)?;
        let items = edit.placement.planned()?;
        assert_eq!(items.len(), 3);
        assert_eq!(items[0].name, "定位銷-1");
        assert_eq!(items[0].pose.translation_mm, [25., -10., 7.]);
        assert_eq!(
            items[0].pose.rotation,
            [[0., 0., 1.], [0., -1., 0.], [1., 0., 0.]]
        );
        assert!(distance(items[1].pose.translation_mm, [25., -20., 17.]) < 1e-8);
        assert!(distance(items[1].pose.vector([1., 0., 0.]), [0., -1., 0.]) < 1e-8);
        Ok(())
    }

    #[test]
    fn rejects_reflections_nonrigid_axes_and_inconsistent_frame_fields() -> Result<()> {
        let mut p = batch()?;
        let f = &mut p.frames[0];
        f.normal = [-1., 0., 0.];
        f.matrix[0][2] = -1.;
        assert!(f.pose().is_err());
        f.normal = [1., 0., 0.];
        f.matrix[0][2] = 1.;
        f.side = [0., -2., 0.];
        f.matrix[1][1] = -2.;
        assert!(f.pose().is_err());
        f.side = [0., -1., 0.];
        f.matrix[1][1] = -1.;
        f.matrix[3][0] = 0.25;
        assert!(f.pose().is_err());
        f.matrix[3][0] = 0.;
        f.matrix[2][3] += 10.;
        assert!(f.pose().is_err());
        f.matrix[2][3] -= 10.;
        f.matrix[0][0] = f64::NAN;
        assert!(f.pose().is_err());
        Ok(())
    }

    #[test]
    fn rejects_wrong_order_duplicate_centers_and_names() -> Result<()> {
        let mut p = batch()?;
        p.prefix = "Pin".into();
        let existing = ["pIN-2".to_owned()];
        assert!(check_names(existing.iter(), &p.planned()?).is_err());
        p.frames[1].station = 1;
        assert!(p.planned().is_err());
        p.frames[1].station = 2;
        p.frames[1].rotation_deg = 45.;
        assert!(p.planned().is_err());
        p.frames[1].rotation_deg = 90.;
        p.planned()?;
        let first = p.frames[0].center_mm;
        p.frames[1].center_mm = first;
        for (i, v) in first.into_iter().enumerate() {
            p.frames[1].matrix[i][3] = v;
        }
        assert!(p.planned().is_err());
        p.frames.truncate(1);
        p.planned()?;
        p.prefix = "Bad/Path".into();
        assert!(p.planned().is_err());
        p.prefix = "OK".into();
        p.frames.clear();
        assert!(p.planned().is_err());
        Ok(())
    }

    #[test]
    fn require_verified_rollback_and_no_interference_before_writing() -> Result<()> {
        let mut trial = json!({"rollback_verified":true,"history_verified":true,
            "result":{"references_verified":true,"existing_verified":true,
                "collision_free":true,"interference":[]}});
        require_clear(&trial)?;
        trial["history_verified"] = json!(false);
        assert!(require_clear(&trial).is_err());
        trial["history_verified"] = json!(true);
        trial["result"]["interference"] = json!([{"a":["Pin-1"],"b":["Pin-2"],"volume_mm3":16.}]);
        assert!(require_clear(&trial).is_err());
        trial["result"]["interference"] = json!([]);
        trial["result"]["collision_free"] = json!(false);
        assert!(require_clear(&trial).is_err());
        Ok(())
    }
}
