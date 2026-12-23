//! One occurrence solid per operation. Build through root IAM Features only.
use super::*;
mod edges;
mod motion;
use edges::Bevel;
pub use edges::{AssemblyCutEdges, assembly_cut_edges};
use motion::Motion;

request!(AssemblyFeaturePlan {
    source: AssemblySource,
    feature: FeatureSpec
});
request!(AssemblyFeature {
    document_id: String,
    feature: FeatureSpec,
    fingerprint: String
});
request!(AssemblyFeatureTree{source:AssemblySource,kind:CompositeKind,offset:Option<u32>});

#[derive(Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FeatureSpec {
    name: String,
    geometry_version: String,
    operation: Edit,
}

#[derive(Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct Solid {
    occurrence: OccPath,
    body: i32,
}
impl Solid {
    fn read(&self, c: &Obj) -> Result<Obj> {
        self.occurrence.validate()?;
        check::index(self.body)?;
        let b = self
            .occurrence
            .resolve(c)?
            .obj("SurfaceBodies")?
            .item(self.body)?;
        ensure!(b.flag("IsSolid")?, "Select a solid body");
        Ok(b)
    }
}

#[derive(Deserialize, Serialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
enum Edit {
    Chamfer {
        target: Solid,
        bevel: Bevel,
    },
    Fillet {
        target: Solid,
        groups: Vec<EdgeGroup>,
        setbacks: Option<Vec<Setback>>,
        smooth: Option<bool>,
        chain: Option<bool>,
        preserve: Option<bool>,
        check_clearance: Option<bool>,
    },
    MoveFace {
        target: Solid,
        faces: Vec<i32>,
        motion: Motion,
        blend: Option<bool>,
    },
    Client {
        feature_type: String,
        elements: Vec<CompositeNode>,
        inputs: Option<Vec<CompositeNode>>,
    },
}

impl Edit {
    fn target(&self) -> Option<&Solid> {
        match self {
            Self::Chamfer { target, .. }
            | Self::Fillet { target, .. }
            | Self::MoveFace { target, .. } => Some(target),
            Self::Client { .. } => None,
        }
    }
    fn collection(&self) -> &'static str {
        match self {
            Self::Chamfer { .. } => "ChamferFeatures",
            Self::Fillet { .. } => "FilletFeatures",
            Self::MoveFace { .. } => "MoveFaceFeatures",
            Self::Client { .. } => "ClientFeatures",
        }
    }
    fn blend(&self, name: &str) -> Result<Blend> {
        let Self::Fillet {
            target,
            groups,
            setbacks,
            smooth,
            chain,
            preserve,
            ..
        } = self
        else {
            bail!("Expected fillet")
        };
        Ok(Blend {
            body: target.body,
            name: name.to_owned(),
            shape: BlendShape::Round {
                groups: groups.clone(),
                setbacks: setbacks.clone(),
                smooth: *smooth,
            },
            chain: *chain,
            preserve: *preserve,
        })
    }
    fn composite(&self, name: &str) -> Result<Composite> {
        let Self::Client {
            feature_type,
            elements,
            inputs,
        } = self
        else {
            bail!("Expected client")
        };
        let group = Composite {
            name: name.to_owned(),
            feature_type: feature_type.clone(),
            elements: elements.clone(),
            inputs: inputs.clone(),
        };
        group.validate(&mut check::Symbols::external())?;
        for node in elements.iter().chain(inputs.iter().flatten()) {
            collection(node.kind)?;
        }
        Ok(group)
    }
}
fn collection(kind: CompositeKind) -> Result<&'static str> {
    Ok(match kind {
        CompositeKind::Feature => "Features",
        CompositeKind::Sketch => "Sketches",
        CompositeKind::Plane => "WorkPlanes",
        CompositeKind::Axis => "WorkAxes",
        CompositeKind::Point => "WorkPoints",
        CompositeKind::Path => bail!("IAM composites require planar sketches"),
    })
}
fn node_data(obj: &Obj) -> Result<Value> {
    Ok(
        json!({"name":obj.text("Name")?,"type":obj.int("Type")?,"health":obj.int("HealthStatus").ok(),"suppressed":obj.flag("Suppressed").ok(),"owned":obj.flag("IsOwnedByFeature").ok()}),
    )
}
pub fn assembly_feature_tree(p: AssemblyFeatureTree) -> Result<Value> {
    let key = collection(p.kind)?;
    p.source.read(|c| {
        let version = c.text("ModelGeometryVersion")?;
        let rows = inspect::page(
            &c.obj(key)
                .with_context(|| format!("Cannot access IAM {key}. Try a live assembly"))?,
            p.offset,
            node_data,
        )?;
        ensure!(
            version == c.text("ModelGeometryVersion")?,
            "Assembly changed"
        );
        Ok(json!({"geometry_version":version,"kind":p.kind,"nodes":rows}))
    })
}

#[derive(Serialize)]
struct BodyState {
    volume_mm3: Option<f64>,
    faces: i32,
    edges: i32,
    bounds: Value,
}
fn bodies(c: &Obj, t: &Solid) -> Result<Vec<BodyState>> {
    let all = t.occurrence.resolve(c)?.obj("SurfaceBodies")?;
    (1..=all.int("Count")?)
        .map(|i| {
            let b = all.item(i)?;
            let v = if b.flag("IsSolid")? {
                let v = b.volume_cm3()? * 1000.;
                ensure!(v.is_finite() && v > 0., "Invalid solid volume");
                Some(v)
            } else {
                None
            };
            Ok(BodyState {
                volume_mm3: v,
                faces: b.obj("Faces")?.int("Count")?,
                edges: b.obj("Edges")?.int("Count")?,
                bounds: inspect::bounds(&b.obj("RangeBox")?)?,
            })
        })
        .collect()
}
fn verify_bodies(before: &[BodyState], after: &[BodyState], body: i32) -> Result<()> {
    ensure!(
        before.len() == after.len() && (1..=before.len() as i32).contains(&body),
        "Body count or target changed"
    );
    for (i, (a, b)) in before.iter().zip(after).enumerate() {
        let changed = match (a.volume_mm3, b.volume_mm3) {
            (Some(x), Some(y)) => (x - y).abs() > (x * 1e-9).max(1e-7),
            (None, None) => false,
            _ => bail!("Solid body status changed"),
        } || a.faces != b.faces
            || a.edges != b.edges
            || a.bounds != b.bounds;
        ensure!(
            changed == (i as i32 + 1 == body),
            "Expected a measurable change on body {body} only, check body {}",
            i + 1
        );
    }
    Ok(())
}
struct Review {
    snapshot: Option<Snapshot>,
    before: Vec<BodyState>,
    report: Value,
}
fn plan(a: &Obj, c: &Obj, s: &FeatureSpec, id: Option<&str>) -> Result<Review> {
    check::label(&s.name)?;
    let current = || -> Result<()> {
        ensure!(
            s.geometry_version == c.text("ModelGeometryVersion")?,
            "Stale assembly geometry_version"
        );
        Ok(())
    };
    current()?;
    let op = &s.operation;
    let diagnostics = match op {
        Edit::Chamfer { target, bevel } => bevel.screen(&target.read(c)?)?,
        Edit::Fillet {
            target,
            check_clearance,
            ..
        } => fillet::screen_body(a, target.read(c)?, &op.blend(&s.name)?, *check_clearance)?,
        Edit::MoveFace {
            target,
            faces,
            motion,
            ..
        } => motion.screen(&target.read(c)?, faces)?,
        Edit::Client { .. } => {
            let group = op.composite(&s.name)?;
            let mut nodes = vec![];
            for n in group.elements.iter().chain(group.inputs.iter().flatten()) {
                let obj = c.obj(collection(n.kind)?)?.item(n.name.as_str())?;
                let row = node_data(&obj)?;
                ensure!(
                    row["name"] == n.name && row["owned"] != true && row["suppressed"] != true,
                    "Select exact unowned, unsuppressed browser elements"
                );
                nodes.push(row);
            }
            json!({"nodes":nodes,"scope":"Select every adjacent element in browser order. Native membership is checked during creation."})
        }
    };
    let conflicts = [
        "chain_overlap_edges",
        "setback_overrun_edges",
        "setbacks_below_three_edges",
        "contact_collapsed",
    ]
    .into_iter()
    .filter(|k| diagnostics[*k].as_array().is_some_and(|v| !v.is_empty()))
    .collect::<Vec<_>>();
    let mut report = json!({"document_id":id,"feature":s,"diagnostics":diagnostics,"conflicts":conflicts,"can_apply":id.is_some()&&conflicts.is_empty(),"experimental":true,"scope":"Geometric preflight only. IAM creation and proxy support depend on Inventor. Use assembly_feature_trial before applying."});
    let mut before = vec![];
    let snapshot = if id.is_some() {
        let snapshot = Snapshot::read(c)?;
        if let Some(t) = op.target() {
            ensure!(
                snapshot.volumes.contains_key(&t.occurrence),
                "Missing target occurrence"
            );
            before = bodies(c, t)?;
            report["target_bodies"] = json!(before);
        }
        report["assembly_sha256"] = json!(snapshot.hash()?);
        report["feature_count"] = json!(c.obj("Features")?.obj(op.collection())?.int("Count")?);
        report["fingerprint"] = json!(references::hash(&serde_json::to_vec(&report)?));
        Some(snapshot)
    } else {
        None
    };
    current()?;
    Ok(Review {
        snapshot,
        before,
        report,
    })
}
pub fn assembly_feature_plan(p: AssemblyFeaturePlan) -> Result<Value> {
    if let Some(id) = &p.source.document_id {
        ensure!(
            !target(&connect()?, id, &[ASSEMBLY])?.flag("RequiresUpdate")?,
            "Update assembly first"
        );
    }
    p.source
        .read_with_app(|a, c| Ok(plan(a, c, &p.feature, p.source.document_id.as_deref())?.report))
}
fn reviewed(a: &Obj, d: &Obj, c: &Obj, p: &AssemblyFeature) -> Result<Review> {
    ensure!(!d.flag("RequiresUpdate")?, "Update assembly first");
    let r = plan(a, c, &p.feature, Some(&p.document_id))?;
    ensure!(
        r.report["can_apply"] == true && r.report["fingerprint"] == p.fingerprint,
        "Stale or conflicting assembly_feature_plan"
    );
    Ok(r)
}
pub fn assembly_feature_trial(a: &Obj, p: AssemblyFeature) -> Result<Value> {
    trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| reviewed(a, d, c, &p),
        |x, r| create(x, &p.feature, r),
    )
}
pub fn assembly_feature(a: &Obj, p: AssemblyFeature) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    transaction(a, &d, "MCP assembly feature", || {
        let r = reviewed(a, &d, &c, &p)?;
        create(&Ctx { a, d: &d, c: &c }, &p.feature, r)
    })
}

fn parameter(obj: &Obj, key: &str, expected: f64) -> Result<()> {
    let actual = obj.obj(key)?.number("Value")?;
    ensure!((actual - expected).abs() < 1e-7, "Native {key} mismatch");
    Ok(())
}
fn verify_round(f: &Obj, groups: &[EdgeGroup]) -> Result<()> {
    let def = f.obj("FilletDefinition")?;
    ensure!(
        def.int("EdgeSetCount")? as usize == groups.len(),
        "Fillet edge set count changed"
    );
    for (i, g) in groups.iter().enumerate() {
        let set = def.indexed("EdgeSetItem", i as i32 + 1)?;
        let continuity = match g {
            EdgeGroup::Constant {
                radius_mm,
                curvature,
                ..
            } => {
                parameter(&set, "Radius", radius_mm / 10.)?;
                curvature
            }
            EdgeGroup::Variable {
                start_mm,
                end_mm,
                stations,
                curvature,
                ..
            } => {
                parameter(&set, "StartRadius", start_mm / 10.)?;
                parameter(&set, "EndRadius", end_mm / 10.)?;
                ensure!(
                    set.int("IntermediateRadiusCount")? as usize
                        == stations.as_ref().map_or(0, Vec::len),
                    "Fillet station count changed"
                );
                curvature
            }
        };
        if let Some(v) = continuity {
            ensure!(
                set.int("ContinuityType")? == if *v { 61954 } else { 61953 },
                "Fillet continuity changed"
            );
        }
    }
    Ok(())
}

fn create(x: &Ctx<'_>, s: &FeatureSpec, r: Review) -> Result<Value> {
    let before = r.snapshot.context("Active assembly required")?;
    let op = &s.operation;
    let features = x.features()?.obj(op.collection())?;
    let count = features.int("Count")?;
    let (f, info) = if let Some(t) = op.target() {
        let occurrence = t.occurrence.resolve(x.c)?;
        let local = Ctx {
            a: x.a,
            d: x.d,
            c: &occurrence,
        };
        match op {
            Edit::Chamfer { bevel, .. } => (bevel.create(&local, t.body, &features)?, json!({})),
            Edit::Fillet { .. } => {
                let (f, v) = op.blend(&s.name)?.build_fillet(&local, &features)?;
                (f, json!({"definition_setbacks":v}))
            }
            Edit::MoveFace {
                motion,
                faces,
                blend,
                ..
            } => (
                motion.create(&local, t.body, faces, *blend, &features)?,
                json!({}),
            ),
            Edit::Client { .. } => bail!("Unexpected target"),
        }
    } else {
        op.composite(&s.name)?.create(x)?
    };
    f.set("Name", s.name.as_str())?;
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?,
        "Assembly failed to update"
    );
    ensure!(
        features.int("Count")? == count + 1
            && f.text("Name")? == s.name
            && f.int("HealthStatus")? == 11778
            && !f.flag("Suppressed")?,
        "Unexpected assembly feature state"
    );
    match op {
        Edit::Chamfer { bevel, .. } => bevel.verify(&f)?,
        Edit::Fillet {
            groups,
            chain,
            preserve,
            smooth,
            ..
        } => {
            ensure!(
                f.flag("AutomaticEdgeChain")? == chain.unwrap_or(false)
                    && f.flag("PreserveAllFeatures")? == preserve.unwrap_or(false)
                    && f.flag("SmoothRadiusTransition")? == smooth.unwrap_or(true),
                "Fillet options changed"
            );
            verify_round(&f, groups)?;
        }
        Edit::MoveFace {
            motion,
            blend,
            faces,
            ..
        } => motion.verify(&f, *blend, faces.len())?,
        Edit::Client { feature_type, .. } => ensure!(
            f.obj("Definition")?.text("FeatureType")? == *feature_type,
            "Client type mismatch"
        ),
    }
    let after = Snapshot::read(x.c)?;
    before.verify_except(&after, op.target().map(|t| &t.occurrence))?;
    let mut result = json!({"feature":s.name,"health":11778,"geometry_version":x.c.text("ModelGeometryVersion")?,"details":info});
    if let Some(t) = op.target() {
        verify_participation(&f, &BTreeSet::from([t.occurrence.clone()]), &s.name)?;
        let rows = bodies(x.c, t)?;
        verify_bodies(&r.before, &rows, t.body)?;
        result["participant"] = json!(t.occurrence);
        result["before"] = json!(r.before);
        result["after"] = json!(rows);
    }
    Ok(result)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn sibling_change_rejected() {
        let pair = |v| BodyState {
            volume_mm3: Some(v),
            faces: 6,
            edges: 12,
            bounds: Value::Null,
        };
        let a = [pair(4.), pair(9.)];
        let b = [pair(4.), pair(8.)];
        assert!(verify_bodies(&a, &b, 2).is_ok());
        assert!(verify_bodies(&a, &b, 1).is_err());
        assert!(verify_bodies(&a, &a, 2).is_err());
        assert!(verify_bodies(&a, &b[..1], 1).is_err());
    }
    #[test]
    fn browser_inputs() {
        let edit = |k: &str| {
            serde_json::from_value::<Edit>(json!({"kind":"client","feature_type":"Dept","elements":[{"kind":"feature","name":"Bore"}],"inputs":[{"kind":k,"name":"Spec"}]})).unwrap()
        };
        assert!(edit("sketch").composite("Shop").is_ok());
        assert!(edit("path").composite("Shop").is_err());
        assert!(edit("feature").composite("Shop").is_err());
        assert!(edit("sketch").composite("bore").is_err());
    }
}
