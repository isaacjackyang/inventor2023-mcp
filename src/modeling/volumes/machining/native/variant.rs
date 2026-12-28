//! Export an independent flat assembly with exact 3D sweeps in private
//! component copies. The active assembly is only a coordinate/reference source.
use super::*;
use crate::modeling::isolation::{self, History};
use std::path::{Path, PathBuf};
use travel::spatial::Data;
mod curve;
mod files;
pub(super) use curve::cut_part;

request!(SweepVariantPlan {
    document_id: String,
    cut: Machining
});
request!(SweepVariantLayout { cut: Machining });
request!(SweepVariantAudit{
    document_id:String,
    /// Original assembly-coordinate spatial sweep used for this export.
    cut:Machining,
    /// Identity from a prior variant export or audit.
    expected_identity_sha256:Option<String>
});

fn supported(p: &Machining) -> Result<()> {
    ensure!(
        matches!(
            &p.profile,
            Footprint::SpatialSweep {
                split_features: None | Some(false),
                biarc_tolerance_mm: None,
                iam_sources: None,
                ..
            }
        ) && p.pattern.is_none()
            && p.participants.iter().all(|k| k.0.len() == 1),
        "Use an unsplit spatial_sweep without pattern or approximation, on top-level part occurrences"
    );
    Ok(())
}
fn data(t: &Tool) -> Result<&Data> {
    t.travel
        .as_ref()
        .and_then(|v| v.spatial.as_ref())
        .context("Expected spatial path")
}
pub fn assembly_sweep_variant_layout(p: SweepVariantLayout) -> Result<Value> {
    supported(&p.cut)?;
    let t = p.cut.prepare(None, false)?;
    let mut layout = curve::describe(data(&t)?)?;
    let report = &t.travel.as_ref().context("Missing sweep")?.report;
    for k in [
        "seed_volume_mm3",
        "seed_volume_error_mm3",
        "end_tangent",
        "end_scale",
    ] {
        if let Some(v) = report.get(k) {
            layout[k] = v.clone();
        }
    }
    layout["scope"] = json!(
        "Exact assembly-coordinate spline inputs for component copies. No material, occurrence or source checks."
    );
    layout["can_apply"] = json!(false);
    Ok(layout)
}

fn frame(o: &Obj) -> Result<Frame> {
    let m = o.obj("Transformation")?;
    let rows = iam::rotation(&m)?;
    let col = |j: usize| rows.map(|row| row[j]);
    let (x, y, z) = (col(0), col(1), col(2));
    ensure!(
        [x, y, z].iter().all(|&v| (dot(v, v) - 1.).abs() < 1e-8)
            && select::distance(cross(x, y), z) < 1e-8,
        "Expected rigid positive component placement"
    );
    Ok(Frame {
        origin: xyz(&m.obj("Translation")?)?,
        x,
        y,
        z,
    })
}
fn in_component(p: &Machining, coords: Frame) -> Result<Tool> {
    let mut cut: Machining = serde_json::from_value(json!(p))?;
    let axis = |v| [dot(v, coords.x), dot(v, coords.y), dot(v, coords.z)];
    cut.origin_mm = coords.local(p.origin_mm);
    cut.direction = axis(p.direction);
    cut.x_direction = axis(p.x_direction);
    cut.prepare(None, false)
}
fn healthy(c: &Obj) -> Result<()> {
    let all = c.obj("Features")?;
    for i in 1..=all.int("Count")? {
        let f = all.item(i)?;
        ensure!(
            f.flag("Suppressed")? || f.int("HealthStatus")? == 11778,
            "Unhealthy feature {}",
            f.text("Name")?
        );
    }
    Ok(())
}
struct Job {
    name: String,
    source: PathBuf,
    file: String,
    before: f64,
    range: P2,
    tool: Tool,
}
impl Job {
    fn check_volume(&self, after: f64) -> Result<f64> {
        let removed = self.before - after;
        let slack = 1e-4 + 1e-6 * self.range[1];
        ensure!(
            removed > 1e-7
                && after > 1e-7
                && removed >= self.range[0] - slack
                && removed <= self.range[1] + slack,
            "Component {} removed {removed} mm3 outside reviewed interval {:?}",
            self.name,
            self.range
        );
        Ok(removed)
    }
    fn build(&self, x: &Ctx<'_>, p: &Machining) -> Result<Value> {
        ensure!(
            crate::cad::kind(x.d)? == PART && !x.d.flag("Dirty")? && x.d.flag("IsModifiable")?,
            "Expected writable, clean part copy"
        );
        let n = x.c.obj("Features")?.int("Count")?;
        check_removed(self.before, volumes(x.c)?, false)?;
        let feature = super::build(x, p, &self.tool, None).context("Build local 3D sweep")?;
        files::update(x.d)?;
        ensure!(
            feature.text("Name")? == p.name && x.c.obj("Features")?.int("Count")? == n + 1,
            "Expected one new part feature"
        );
        healthy(x.c)?;
        let mut result = curve::audit_part(x.c, p, &self.tool)?;
        result["removed_mm3"] = json!(self.check_volume(volumes(x.c)?)?);
        result["occurrence"] = json!(self.name);
        result["file"] = json!(self.file);
        Ok(result)
    }
}

struct Review {
    view: String,
    report: Value,
    snapshot: Snapshot,
    sources: BTreeMap<PathBuf, String>,
    parts: BTreeMap<String, PathBuf>,
    jobs: Vec<Job>,
    root: PathBuf,
}
fn ready(d: &Obj) -> Result<()> {
    ensure!(
        !d.flag("Dirty")? && !d.flag("RequiresUpdate")?,
        "Update and save the source and all component files first"
    );
    Ok(())
}
fn review(d: &Obj, p: &Machining, id: &str) -> Result<Review> {
    supported(p)?;
    ready(d)?;
    let root = files::path(d, "iam")?;
    let c = d.obj("ComponentDefinition")?;
    ensure!(
        c.obj("Features")?.int("Count")? == 0,
        "Use an IAM without prior assembly machining to preserve the cut order"
    );
    let mut parts = BTreeMap::new();
    let mut sources = BTreeMap::from([(root.clone(), files::digest(&root)?)]);
    let mut filenames = BTreeSet::new();
    let list = c.obj("Occurrences")?;
    for i in 1..=list.int("Count")? {
        let o = list.item(i)?;
        let name = o.text("Name")?;
        ensure!(
            !o.flag("Suppressed")?
                && o.int("DefinitionDocumentType")? == PART
                && !o.flag("Adaptive")?,
            "Use top-level, resolved, non-adaptive parts only ({name})"
        );
        let part = o.obj("Definition")?;
        let doc = part.obj("Document")?;
        ready(&doc)?;
        ensure!(
            doc.obj("ReferencedDocumentDescriptors")?.int("Count")? == 0,
            "Part {name} has external references"
        );
        let file = files::path(&doc, "ipt")?;
        if !sources.contains_key(&file) {
            ensure!(
                filenames.insert(files::basename(&file)?.to_lowercase()),
                "Duplicate source file names"
            );
            sources.insert(file.clone(), files::digest(&file)?);
        }
        parts.insert(name, file);
    }
    ensure!(
        d.obj("ReferencedDocumentDescriptors")?.int("Count")? as usize == sources.len() - 1,
        "Unaccounted assembly references"
    );
    let view = c
        .obj("RepresentationsManager")?
        .obj("ActiveDesignViewRepresentation")?
        .text("Name")?;
    let snap = Snapshot::read(&c)?;
    let pre = preview(&c, p, Some(id))?;
    let geom = data(&pre.tool)?;
    let desc = curve::describe(geom)?;
    let mut bindings = vec![];
    for l in geom.space_legs().filter(|l| l.source_3d.is_some()) {
        let (_, key) = travel_native::spatial::source_proxy(&c, l)?;
        bindings.push(json!({"source":l.source_3d,"key":key}));
    }
    let mut jobs = vec![];
    let mut rows = vec![];
    for (i, occ) in p.participants.iter().enumerate() {
        let o = occ.resolve(&c)?;
        let name = occ.0[0].clone();
        let source = parts.get(&name).context("Missing source file")?.clone();
        let f = frame(&o)?;
        let tool = in_component(p, f)?;
        let part = o.obj("Definition")?;
        healthy(&part)?;
        let all = part.obj("Features")?;
        for idx in 1..=all.int("Count")? {
            ensure!(
                !all.item(idx)?.text("Name")?.eq_ignore_ascii_case(&p.name),
                "Duplicate part feature name"
            );
        }
        let file = format!("SweepPart{:03}.ipt", i + 1);
        ensure!(
            filenames.insert(file.to_lowercase()),
            "Source name conflicts with variant part name"
        );
        let before = pre.before[occ];
        let row = pre.report["occurrences"]
            .as_array()
            .context("Missing occurrences")?
            .iter()
            .find(|v| v["occurrence"] == json!(occ))
            .context("Missing estimate")?;
        let range: P2 = serde_json::from_value(row["intersection_mm3"].clone())?;
        rows.push(json!({"occurrence":name,"source":source,"file":file,"before_mm3":before,"estimated_removed_mm3":range,"placement":f,"local_frame":tool.frame}));
        jobs.push(Job {
            name,
            source,
            file,
            before,
            range,
            tool,
        });
    }
    let mut report = json!({"document_id":id,"geometry_version":pre.report["geometry_version"],"cut":p,
        "design_view":view,"assembly_sha256":pre.report["assembly_sha256"],"sources":sources,"changes":rows,"curves":desc,"source_bindings":bindings,
        "excluded_intersections":pre.report["excluded_intersections"],"estimated_removed_mm3":pre.report["estimated_removed_mm3"],
        "all_targets_hit":pre.report["all_targets_hit"],"can_apply":pre.report["all_targets_hit"]==true,
        "scope":"New flat IAM and separate copies of selected IPTs. One native 3D path sweep in each selected copy, no assembly-level cut. No live link to the original sources."});
    report["fingerprint"] = json!(references::hash(&serde_json::to_vec(&report)?));
    Ok(Review {
        view,
        report,
        snapshot: snap,
        sources,
        parts,
        jobs,
        root,
    })
}
pub fn assembly_sweep_variant_plan(a: &Obj, p: SweepVariantPlan) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    Ok(review(&d, &p.cut, &p.document_id)?.report)
}
fn execute(a: &Obj, p: AssemblyCut, trial: bool) -> Result<Value> {
    ensure!(
        p.prepare_spatial_profile.is_none(),
        "prepare_spatial_profile requires assembly_cut_trial or assembly_cut, never a sweep variant"
    );
    let doc = target(a, &p.document_id, &[ASSEMBLY])?;
    let tm = a.obj("TransactionManager")?;
    ensure!(
        tm.pending_transaction()?.is_none(),
        "Finish the active command first"
    );
    let r = review(&doc, &p.cut, &p.document_id)?;
    ensure!(
        r.report["fingerprint"] == p.fingerprint && r.report["can_apply"] == true,
        "Stale or invalid variant plan"
    );
    let docs = a.obj("Documents")?;
    let count = docs.int("Count")?;
    let history = History::read(&tm)?;
    let silent = a.flag("SilentOperation")?;
    a.set("SilentOperation", true)?;
    let result = if trial {
        files::trial(a, &r, &p.cut)
    } else {
        files::export(a, &r, &p.cut)
    };
    a.set("SilentOperation", silent)
        .context("Restore SilentOperation")?;
    ensure!(
        crate::cad::active(a)?.same(&doc)? && count == docs.int("Count")?,
        "Inspect the document list after the variant operation"
    );
    ready(&doc)?;
    for (file, expected) in &r.sources {
        ensure!(
            files::digest(file)? == *expected,
            "Original source changed: {}",
            file.display()
        );
    }
    r.snapshot
        .verify(&Snapshot::read(&doc.obj("ComponentDefinition")?)?)?;
    let same = history == History::read(&tm)?;
    ensure!(!trial || same, "Inspect assembly undo history after trial");
    let mut out = result?;
    out["history_verified"] = json!(same);
    out["sources_verified"] = json!(true);
    out["fingerprint"] = json!(p.fingerprint);
    Ok(out)
}
pub fn assembly_sweep_variant_trial(a: &Obj, p: AssemblyCut) -> Result<Value> {
    execute(a, p, true)
}
pub fn assembly_sweep_variant(a: &Obj, p: AssemblyCut) -> Result<Value> {
    execute(a, p, false)
}

fn inspect(c: &Obj, p: &Machining) -> Result<Value> {
    supported(p)?;
    let mut rows = vec![];
    let mut identities = vec![];
    for name in &p.participants {
        let o = name.resolve(c)?;
        let part = o.obj("Definition")?;
        let m = frame(&o)?;
        let t = in_component(p, m)?;
        let mut item = curve::audit_part(&part, p, &t)?;
        item["occurrence"] = json!(name);
        item["placement"] = json!(m);
        item["file"] = json!(part.obj("Document")?.text("FullFileName")?);
        identities.push(json!([name, feature_key(&o)?, item["identities"]]));
        rows.push(item);
    }
    let signature = references::hash(&serde_json::to_vec(&identities)?);
    Ok(json!({"identity_sha256":signature,"features":rows}))
}
pub fn assembly_sweep_variant_audit(a: &Obj, p: SweepVariantAudit) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let version = c.text("ModelGeometryVersion")?;
    let dirty = d.flag("Dirty")?;
    ensure!(!d.flag("RequiresUpdate")?, "Update before auditing");
    let mut result = inspect(&c, &p.cut)?;
    if let Some(hash) = &p.expected_identity_sha256 {
        ensure!(
            result["identity_sha256"] == *hash,
            "Component occurrence or native sweep identity changed"
        );
    }
    ensure!(
        c.text("ModelGeometryVersion")? == version
            && d.flag("Dirty")? == dirty
            && !d.flag("RequiresUpdate")?,
        "Assembly changed during audit"
    );
    result["identity_compared"] = json!(p.expected_identity_sha256.is_some());
    result["document_id"] = json!(p.document_id);
    Ok(result)
}
