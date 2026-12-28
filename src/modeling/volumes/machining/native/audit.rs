//! Read back one fully bound or split sweep without recreating sketches or solving constraints.
use super::travel_native::spatial::{arc_midpoint, verify};
use super::*;
use select::distance;
use travel::spatial::Data;

request!(AssemblySweepAudit {
    document_id:String,
    /// Original spatial_sweep. Use split features, fully bound 3D occurrence sources, or existing IAM sources and their current exact geometry.
    cut: Machining,
    /// On a single sweep, require the original sketch_key from an assembly_cut section-only commit.
    expected_section_key: Option<String>,
    /// Optional identity_sha256 from a previous audit of this feature group.
    expected_identity_sha256: Option<String>
});

fn key(o: &Obj) -> Result<String> {
    let bytes = o.read_key(0)?;
    ensure!(!bytes.is_empty(), "Empty reference key");
    Ok(references::hash(&bytes))
}
pub(super) fn section(profile: &Obj, frame: &Frame, data: &Data, plan: &Plan) -> Result<f64> {
    let count = profile.int("Count")? as usize;
    ensure!(
        count == data.wires.len(),
        "Different number of profile loops"
    );
    let mut used = vec![false; count];
    for i in 1..=count {
        let path = profile.item(i as i32)?;
        ensure!(path.flag("Closed")?, "Open profile loop");
        let n = path.int("Count")? as usize;
        let mut owner = None;
        let mut matched = HashSet::new();
        ensure!(
            n > 0 && data.wires.iter().any(|w| w.len() == n),
            "Unexpected profile edge count"
        );
        for j in 1..=n {
            let entity = path.item(j as i32)?.obj("SketchEntity")?;
            let a = xyz(&entity.obj("StartSketchPoint")?.obj("Geometry3d")?)?;
            let b = xyz(&entity.obj("EndSketchPoint")?.obj("Geometry3d")?)?;
            let mid = match entity.int("Type")? {
                83896064 => None,
                83898880 => Some(arc_midpoint(&entity)?),
                _ => bail!("Expected line or arc in native section"),
            };
            let mut hit = None;
            for (k, wire) in data.wires.iter().enumerate() {
                if used[k] || wire.len() != n || owner.is_some_and(|o| o != k) {
                    continue;
                }
                for (idx, edge) in wire.iter().enumerate() {
                    let p = frame.world(edge.start);
                    let q = frame.world(edge.end);
                    if !((distance(a, p) < 1e-5 && distance(b, q) < 1e-5)
                        || (distance(b, p) < 1e-5 && distance(a, q) < 1e-5))
                    {
                        continue;
                    }
                    let same = match (mid, edge.arc) {
                        (Some(m), Some(arc)) => distance(m, frame.world(arc.mid())) < 1e-5,
                        (None, None) => true,
                        _ => false,
                    };
                    if same {
                        ensure!(hit.is_none(), "Ambiguous profile edge");
                        hit = Some((k, idx));
                    }
                }
            }
            let (wire, edge) = hit.context("Profile edge differs from requested section")?;
            ensure!(matched.insert(edge), "Repeated profile edge");
            owner = Some(wire);
        }
        let k = owner.context("Missing profile loop")?;
        ensure!(
            path.flag("AddsMaterial")? == plan.rings[k].depth.is_multiple_of(2),
            "Material assignment changed"
        );
        used[k] = true;
    }
    let area = profile.obj("RegionProperties")?.number("Area")? * 100.;
    let requested = plan.report()["area_mm2"]
        .as_f64()
        .context("Missing planned area")?;
    ensure!(
        (area - requested).abs() < 1e-6 + requested * 1e-7,
        "Section area changed"
    );
    Ok(area)
}

pub fn assembly_sweep_audit(app: &Obj, p: AssemblySweepAudit) -> Result<Value> {
    ensure!(
        matches!(&p.cut.profile, Footprint::SpatialSweep { .. }) && p.cut.pattern.is_none(),
        "Use an unpatterned spatial sweep"
    );
    let doc = target(app, &p.document_id, &[ASSEMBLY])?;
    ensure!(!doc.flag("RequiresUpdate")?, "Regenerate before audit");
    let dirty = doc.flag("Dirty")?;
    let c = doc.obj("ComponentDefinition")?;
    let version = c.text("ModelGeometryVersion")?;
    let tool = p.cut.prepare(Some(&c), true)?;
    let d = tool
        .travel
        .as_ref()
        .and_then(|t| t.spatial.as_ref())
        .context("Missing spatial path")?;
    let plan = tool.plan.as_ref().context("Missing profile plan")?;
    let wanted = p.cut.participants.iter().cloned().collect::<BTreeSet<_>>();
    let mut union = BTreeSet::new();
    let sweeps = c.obj("Features")?.obj("SweepFeatures")?;
    let mut keys = vec![];
    let mut rows = vec![];
    if d.stages.is_empty() {
        let check = if d.iam.is_some() {
            d
        } else {
            super::preparation::data(&tool)?
        };
        let f = sweeps.item(p.cut.name.as_str())?;
        let health = verify_participation(&f, &wanted, &p.cut.name)?;
        let def = f.obj("Definition")?;
        ensure!(
            f.int("Operation")? == 20482,
            "Expected an assembly sweep cut"
        );
        verify(&def, &tool, None)?;
        let profile = f.obj("Profile")?;
        let area = section(&profile, &tool.frame, check, plan)?;
        let sketch = key(&profile.obj("Parent")?)?;
        ensure!(
            p.expected_section_key
                .as_ref()
                .is_none_or(|expected| *expected == sketch),
            "Spatial sweep uses a different section sketch"
        );
        let mut source_keys = vec![];
        for (path, legs) in [
            ("Path", check.path.as_slice()),
            ("GuideRail", check.rail.as_deref().unwrap_or_default()),
        ] {
            if legs.is_empty() {
                continue;
            }
            let list = def.obj(path)?;
            for (i, leg) in legs.iter().enumerate() {
                if let Some(binding) = &d.iam {
                    let picks = if path == "Path" {
                        binding.path.as_slice()
                    } else {
                        binding.guide.as_deref().context("Missing guide")?
                    };
                    let pick = picks.get(i).context("Missing IAM curve")?;
                    let actual = list.item(i as i32 + 1)?.obj("SketchEntity")?;
                    ensure!(
                        pick.source.entity(&c)?.same(&actual)?
                            && key(&actual)? == pick.reference_hash,
                        "Native IAM source replaced"
                    );
                    let mut association = json!({"role":path,"span":i+1,"curve":key(&actual)?,"sketch":key(&actual.obj("Parent")?)?});
                    if let Some(via) = &pick.via_3d {
                        association["via_3d"] =
                            travel_native::spatial::projected(&c, &actual, via)?;
                    }
                    source_keys.push(association);
                    continue;
                }
                let (reviewed, _) = travel_native::spatial::source_proxy(&c, leg)?;
                let actual = list
                    .item(i as i32 + 1)?
                    .obj("SketchEntity")
                    .context("Cannot certify native occurrence association from geometry alone")?;
                let owner = actual.obj("ContainingOccurrence")?;
                let curve = actual.obj("NativeObject")?;
                ensure!(
                    owner.same(&reviewed.obj("ContainingOccurrence")?)?
                        && curve.same(&reviewed.obj("NativeObject")?)?,
                    "Native path or guide has lost its occurrence linkage"
                );
                let doc = owner.obj("Definition")?.obj("Document")?;
                source_keys.push(json!({"role":path,"span":i+1,"curve":key(&curve)?,
                    "sketch":key(&curve.obj("Parent")?)?,"owner":key(&owner)?,
                    "document":references::hash(doc.text("InternalName")?.as_bytes())}));
            }
        }
        let feature = key(&f)?;
        let signature = references::hash(&serde_json::to_vec(&(
            &feature,
            &sketch,
            &source_keys,
            &wanted,
            participants(&f)?
                .values()
                .map(key)
                .collect::<Result<Vec<_>>>()?,
        ))?);
        ensure!(
            p.expected_identity_sha256
                .as_ref()
                .is_none_or(|s| *s == signature)
                && c.text("ModelGeometryVersion")? == version
                && !doc.flag("RequiresUpdate")?
                && doc.flag("Dirty")? == dirty,
            "Spatial sweep changed during audit or a native association was replaced"
        );
        return Ok(
            json!({"document_id":p.document_id,"geometry_version":version,"identity_sha256":signature,
            "identity_compared":p.expected_identity_sha256.is_some(),"source_associations":source_keys,
            "feature":p.cut.name,"key":feature,"health":health,"participants":wanted,"section_mm2":area,
            "sketch_key":sketch,"section_identity_compared":p.expected_section_key.is_some(),
            "scope":if check.iam.is_some(){"Verified current profile, path, optional guide, participants and IAM sketch associations. Compare identity after editing source dimensions."}else{"Verified current profile, path, optional rail, participant and native proxy identities. A source edit and repeat audit are required to test automatic regeneration."}}),
        );
    }
    ensure!(
        p.expected_section_key.is_none(),
        "A single section key cannot verify a split sweep"
    );
    for stage in &d.stages {
        let f = sweeps
            .item(stage.name.as_str())
            .with_context(|| format!("Missing sweep {}", stage.name))?;
        let parts = participants(&f)?;
        let names = parts.keys().cloned().collect::<BTreeSet<_>>();
        ensure!(
            !names.is_empty() && names.is_subset(&wanted),
            "Unexpected participants on {}",
            stage.name
        );
        let health = verify_participation(&f, &names, &stage.name)?;
        union.extend(names.iter().cloned());
        ensure!(f.int("Operation")? == 20482, "Expected a cut");
        verify(&f.obj("Definition")?, &tool, Some(stage))
            .with_context(|| format!("Path of {}", stage.name))?;
        let profile = f.obj("Profile")?;
        let area = section(&profile, &stage.frame, d, plan)
            .with_context(|| format!("Section of {}", stage.name))?;
        let id = key(&f)?;
        keys.push(json!({"name":stage.name,"key":id,"sketch":key(&profile.obj("Parent")?)?,"participants":names,
            "participant_keys":parts.values().map(key).collect::<Result<Vec<_>>>()?}));
        rows.push(json!({"feature":stage.name,"key":id,"health":health,"participants":names,"section_mm2":area,
            "length_mm":d.path[stage.index].length_mm}));
    }
    ensure!(wanted == union, "Missing sweep participants");
    let signature = references::hash(&serde_json::to_vec(&keys)?);
    ensure!(
        p.expected_identity_sha256
            .as_ref()
            .is_none_or(|s| *s == signature),
        "Native sweep identity or participation changed"
    );
    ensure!(
        c.text("ModelGeometryVersion")? == version
            && !doc.flag("RequiresUpdate")?
            && doc.flag("Dirty")? == dirty,
        "Assembly changed during audit"
    );
    Ok(
        json!({"document_id":p.document_id,"geometry_version":version,"identity_sha256":signature,
        "identity_compared":p.expected_identity_sha256.is_some(),"stages":rows,"participants":union,
        "scope":"Reads existing native paths, input profile edges, material loops, health and participants. No material simulation or source associativity check."}),
    )
}
