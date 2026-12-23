//! Resolve the exact occurrence in assembly context. Never dispatch a
//! transform to a referenced document's native child.
mod branch;
pub use branch::*;
mod group;
mod place;
use super::*;
use cage::cross;
pub use group::*;
pub use place::*;
use select::{distance, dot, norm, unit};
use serde::Serialize;
use std::collections::BTreeSet;

request!(MotionPlan{
    document_id:String,
    /// Exact root-to-leaf names from assembly_tree. Omit change to inspect.
    path:Vec<String>,
    change:Option<MotionChange>
});
request!(MotionEdit{
    document_id:String,
    path:Vec<String>,
    change:MotionChange,
    fingerprint:String
});
#[derive(Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Turn {
    /// Point on the rotation axis, in root assembly mm.
    origin_mm: P3,
    axis: P3,
    angle_deg: f64,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum MotionChange {
    /// Toggle a top-level assembly occurrence. The referenced file is never edited.
    Flexibility { flexible: bool },
    /// Select a named native model state on one top-level occurrence.
    ModelState { name: String },
    /// Rigid motion in assembly coordinates, optional rotation first. Each
    /// position is evaluated from the original, never by accumulating deltas.
    Move {
        delta_mm: Option<P3>,
        turn: Option<Turn>,
        /// Equally spaced samples including the final pose. Default 1, max 32.
        samples: Option<usize>,
        /// Explicitly enable flexibility on the first assembly in path.
        enable_flexible: Option<bool>,
    },
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Pose {
    translation_mm: P3,
    rotation: [P3; 3],
}
impl Pose {
    fn read(o: &Obj) -> Result<Self> {
        let m = o.obj("Transformation")?;
        Ok(Self {
            translation_mm: xyz(&m.obj("Translation")?)?,
            rotation: rotation(&m)?,
        })
    }
    fn vector(&self, v: P3) -> P3 {
        self.rotation.map(|row| dot(row, v))
    }
    fn point(&self, p: P3) -> P3 {
        add(self.vector(p), self.translation_mm)
    }
    fn near(&self, other: &Self) -> bool {
        distance(self.translation_mm, other.translation_mm) <= 1e-5
            && self
                .rotation
                .iter()
                .zip(other.rotation)
                .all(|(a, b)| distance(*a, b) < 1e-8)
    }
    fn matrix(&self, x: &Ctx<'_>) -> Result<Obj> {
        let tg = x.a.obj("TransientGeometry")?;
        let m = tg.make("CreateMatrix", vec![])?;
        for (i, row) in self.rotation.iter().enumerate() {
            for (j, cell) in row.iter().enumerate() {
                m.matrix_cell(i as i32 + 1, j as i32 + 1, *cell)?;
            }
        }
        let v = tg.make(
            "CreateVector",
            self.translation_mm.map(|v| (v / 10.).into()).to_vec(),
        )?;
        m.call("SetTranslation", vec![v.as_arg(), false.into()])?;
        Ok(m)
    }
    fn set(&self, x: &Ctx<'_>, o: &Obj) -> Result<()> {
        o.set_ref("Transformation", &self.matrix(x)?)
    }
}
fn poses(start: Pose, delta: P3, turn: Option<&Turn>, count: usize) -> Result<Vec<Pose>> {
    ensure!((1..=32).contains(&count), "Expected 1 to 32 motion samples");
    check::coord(delta)?;
    ensure!(turn.is_some() || norm(delta) > 1e-6, "Empty motion");
    let (pivot, axis, angle) = if let Some(t) = turn {
        check::coord(t.origin_mm)?;
        check::vector(t.axis)?;
        ensure!(
            t.angle_deg.abs() > 1e-6 && t.angle_deg.abs() <= 360.,
            "Expected a non-zero turn of at most 360 degrees"
        );
        ensure!(
            t.angle_deg.abs() / count as f64 <= 180.,
            "Use steps of at most 180 degrees"
        );
        (t.origin_mm, unit(t.axis)?, t.angle_deg.to_radians())
    } else {
        ([0.; 3], [0.; 3], 0.)
    };
    let mut result = vec![];
    for k in 1..=count {
        let t = k as f64 / count as f64;
        let (s, c) = (angle * t).sin_cos();
        let rotate = |v: P3| {
            add(
                add(mul(v, c), mul(cross(axis, v), s)),
                mul(axis, dot(axis, v) * (1. - c)),
            )
        };
        let translation_mm = add(
            add(pivot, rotate(sub(start.translation_mm, pivot))),
            mul(delta, t),
        );
        check::coord(translation_mm)?;
        let mut rotation = [[0.; 3]; 3];
        for col in 0..3 {
            let v = rotate(start.rotation.map(|row| row[col]));
            for i in 0..3 {
                rotation[i][col] = v[i];
            }
        }
        result.push(Pose {
            translation_mm,
            rotation,
        });
    }
    Ok(result)
}

#[derive(Serialize)]
struct Member {
    path: Vec<String>,
    key: String,
    reference: Option<String>,
    suppressed: bool,
    part: bool,
    pose: Option<Pose>,
    grounded: Option<bool>,
    flexible: Option<bool>,
    model_state: Option<String>,
}
struct Scene {
    nodes: Vec<Node>,
    members: Vec<Member>,
    layout: layout::AssemblyState,
    version: String,
}
fn path_key(o: &Obj) -> Result<Vec<String>> {
    let list = o.obj("OccurrencePath")?;
    (1..=list.int("Count")?)
        .map(|i| list.item(i)?.text("Name"))
        .collect()
}
fn hash(v: &impl Serialize) -> Result<String> {
    Ok(references::hash(&serde_json::to_vec(v)?))
}
fn update(x: &Ctx<'_>) -> Result<()> {
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?,
        "Assembly solver failed"
    );
    Ok(())
}
impl Scene {
    fn read(x: &Ctx<'_>) -> Result<Self> {
        ensure!(
            !x.d.flag("RequiresUpdate")?,
            "Regenerate the assembly first"
        );
        let version = x.c.text("ModelGeometryVersion")?;
        let nodes = occurrence_tree(x.c)?;
        ensure!(
            nodes.len() <= 256,
            "Motion inspection supports up to 256 occurrences"
        );
        let mut members = vec![];
        let mut seen = BTreeSet::new();
        for n in &nodes {
            ensure!(
                seen.insert(n.path.clone()) && (n.suppressed || !n.missing),
                "Ambiguous or unresolved occurrence {:?}",
                n.path
            );
            let o = &n.obj;
            let active = !n.suppressed;
            let key = o.read_key(0)?;
            ensure!(!key.is_empty(), "Missing occurrence reference key");
            let assembly = active && !n.part;
            if assembly {
                ensure!(
                    o.int("DefinitionDocumentType")? == ASSEMBLY,
                    "Expected part or subassembly"
                );
            }
            members.push(Member {
                path: n.path.clone(),
                key: references::hash(&key),
                reference: n.reference.clone(),
                suppressed: n.suppressed,
                part: n.part,
                pose: active.then(|| Pose::read(o)).transpose()?,
                grounded: active.then(|| o.flag("Grounded")).transpose()?,
                flexible: assembly.then(|| o.flag("Flexible")).transpose()?,
                model_state: active.then(|| o.text("ActiveModelState")).transpose()?,
            });
        }
        let layout = layout::AssemblyState::read(x.c, "", layout::placements(x.c)?)?;
        ensure!(
            version == x.c.text("ModelGeometryVersion")?,
            "Assembly changed while reading"
        );
        Ok(Self {
            nodes,
            members,
            layout,
            version,
        })
    }
    fn member(&self, path: &[String]) -> Result<&Member> {
        self.members
            .iter()
            .find(|n| n.path == path)
            .with_context(|| format!("Missing occurrence {path:?}"))
    }
    fn object(&self, path: &[String]) -> Result<&Obj> {
        self.nodes
            .iter()
            .find(|n| n.path == path && !n.suppressed)
            .map(|n| &n.obj)
            .with_context(|| format!("Missing or suppressed occurrence {path:?}"))
    }
    fn signature(&self) -> Result<String> {
        hash(&(&self.version, &self.layout, &self.members))
    }
    fn freedom(&self, path: &[String]) -> Result<Value> {
        let mut raw = crate::assembly::freedom_data(self.object(path)?)?;
        let frame = &path[..path.len() - 1];
        raw["native_frame"] = json!(frame);
        let parent = if frame.is_empty() {
            None
        } else {
            self.member(frame)?.pose
        };
        for field in ["translation_vectors", "rotation_vectors"] {
            let values: Vec<P3> = serde_json::from_value(raw[field].clone())?;
            raw[format!("assembly_{field}")] = json!(
                values
                    .into_iter()
                    .map(|v| parent.map_or(v, |p| p.vector(v)))
                    .collect::<Vec<_>>()
            );
        }
        if !raw["center_mm"].is_null() {
            let p: P3 = serde_json::from_value(raw["center_mm"].clone())?;
            raw["assembly_center_mm"] = json!(parent.map_or(p, |m| m.point(p)));
        }
        Ok(raw)
    }
    fn interference(&self, x: &Ctx<'_>, scope: &[String]) -> Result<Vec<Value>> {
        self.interference_in(x, &[scope])
    }
    fn interference_in(&self, x: &Ctx<'_>, scopes: &[&[String]]) -> Result<Vec<Value>> {
        let all = x.collection()?;
        let mut leaves = BTreeSet::new();
        for n in self.nodes.iter().filter(|n| n.part && !n.suppressed) {
            all.call("Add", vec![n.obj.as_arg()])?;
            leaves.insert(n.path.clone());
        }
        if leaves.len() < 2 {
            return Ok(vec![]);
        }
        let results = x.c.make("AnalyzeInterference", vec![all.as_arg()])?;
        let mut hits = vec![];
        for i in 1..=results.int("Count")? {
            let r = results.item(i)?;
            let mut a = path_key(&r.obj("OccurrenceOne")?)?;
            let mut b = path_key(&r.obj("OccurrenceTwo")?)?;
            ensure!(
                leaves.contains(&a) && leaves.contains(&b) && a != b,
                "Unresolved interference pair"
            );
            if !scopes
                .iter()
                .any(|scope| a.starts_with(scope) || b.starts_with(scope))
            {
                continue;
            }
            if a > b {
                std::mem::swap(&mut a, &mut b);
            }
            let volume = r.number("Volume")? * 1000.;
            ensure!(
                volume.is_finite() && volume >= 0.,
                "Invalid interference volume"
            );
            ensure!(hits.len() < 256, "Too many interference pairs");
            hits.push(json!({"a":a,"b":b,"volume_mm3":volume}));
        }
        Ok(hits)
    }
}

struct Review {
    scene: Scene,
    report: Value,
    targets: Vec<Pose>,
}
fn validate_path(path: &[String]) -> Result<()> {
    ensure!(
        (1..=32).contains(&path.len()),
        "Expected a complete occurrence path"
    );
    for name in path {
        check::label(name)?;
    }
    Ok(())
}
fn state_names(o: &Obj) -> Result<Vec<String>> {
    let states = o.obj("Definition")?.obj("ModelStates")?;
    let n = states.int("Count")?;
    ensure!((1..=512).contains(&n), "Invalid model state count");
    (1..=n).map(|i| states.item(i)?.text("Name")).collect()
}
fn enable(change: &MotionChange) -> bool {
    matches!(
        change,
        MotionChange::Move {
            enable_flexible: Some(true),
            ..
        }
    )
}
// Some 2023 flexible proxies accept an impossible transform until a later
// rebuild. A full rebuild can dirty the source IAM. Reject motion outside the
// native span before touching the document, then check every solved pose.
fn in_span(direction: P3, axes: &[P3]) -> Result<bool> {
    let mut basis: Vec<P3> = vec![];
    for a in axes {
        let mut v = unit(*a)?;
        for &u in &basis {
            v = sub(v, mul(u, dot(u, v)));
        }
        ensure!(norm(v) > 1e-8, "Ambiguous native freedom vectors");
        basis.push(unit(v)?);
    }
    let mut residual = direction;
    for u in basis {
        residual = sub(residual, mul(u, dot(u, residual)));
    }
    Ok(norm(residual) < 1e-7)
}
fn verify_freedom(freedom: &Value, change: &MotionChange) -> Result<()> {
    if let MotionChange::Move {
        delta_mm,
        turn,
        samples,
        ..
    } = change
    {
        let translations: Vec<P3> =
            serde_json::from_value(freedom["assembly_translation_vectors"].clone())?;
        let delta = delta_mm.unwrap_or_default();
        if let Some(t) = turn {
            let spins: Vec<P3> =
                serde_json::from_value(freedom["assembly_rotation_vectors"].clone())?;
            ensure!(
                in_span(unit(t.axis)?, &spins)?,
                "Rotation outside native angular freedom"
            );
            if translations.len() < 3 {
                let center: P3 = serde_json::from_value(freedom["assembly_center_mm"].clone())
                    .context("Cannot locate the native rotation center")?;
                let start = Pose {
                    translation_mm: center,
                    rotation: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
                };
                for pose in poses(start, delta, Some(t), samples.unwrap_or(1))? {
                    ensure!(
                        in_span(sub(pose.translation_mm, center), &translations)?,
                        "Turn would displace the constrained center"
                    );
                }
            }
        } else {
            ensure!(
                in_span(delta, &translations)?,
                "Translation outside the assembly-frame freedom vectors {translations:?}"
            );
        }
    }
    Ok(())
}

fn review(
    x: &Ctx<'_>,
    doc: &str,
    path: &[String],
    change: Option<&MotionChange>,
) -> Result<Review> {
    validate_path(path)?;
    let scene = Scene::read(x)?;
    let selected = scene.member(path)?;
    let obj = scene.object(path)?;
    let states = state_names(obj)?;
    let ancestors = scene
        .members
        .iter()
        .filter(|m| m.path.len() < path.len() && path.starts_with(&m.path))
        .collect::<Vec<_>>();
    let mut targets = vec![];
    if let Some(action) = change {
        match action {
            MotionChange::Flexibility { flexible } => {
                ensure!(
                    path.len() == 1 && selected.flexible == Some(!flexible),
                    "Select a top-level subassembly and change its flexibility"
                );
                ensure!(
                    !obj.flag("Adaptive")? && !obj.flag("IsPatternElement")?,
                    "Cannot toggle an adaptive or patterned instance"
                );
            }
            MotionChange::ModelState { name } => {
                check::label(name)?;
                ensure!(
                    path.len() == 1
                        && states.contains(name)
                        && selected.model_state.as_ref() != Some(name),
                    "Select a different existing top-level occurrence model state"
                );
                ensure!(
                    !obj.flag("IsPatternElement")?,
                    "Cannot change a pattern member independently"
                );
            }
            MotionChange::Move {
                delta_mm,
                turn,
                samples,
                ..
            } => {
                ensure!(
                    selected.grounded == Some(false) && !obj.flag("IsPatternElement")?,
                    "Grounded or patterned target"
                );
                if enable(action) {
                    ensure!(
                        path.len() > 1 && scene.member(&path[..1])?.flexible == Some(false),
                        "Enable only a rigid top-level parent"
                    );
                    let parent = scene.object(&path[..1])?;
                    ensure!(
                        !parent.flag("Adaptive")? && !parent.flag("IsPatternElement")?,
                        "Unsupported flexible parent"
                    );
                }
                for p in &ancestors {
                    ensure!(
                        p.flexible == Some(true) || (enable(action) && p.path.len() == 1),
                        "Rigid parent {:?}. Set enable_flexible for the top-level parent or make intermediate assemblies flexible first",
                        p.path
                    );
                }
                targets = poses(
                    selected.pose.context("Suppressed target")?,
                    delta_mm.unwrap_or_default(),
                    turn.as_ref(),
                    samples.unwrap_or(1),
                )?;
            }
        }
    }
    let freedom = scene.freedom(path)?;
    if let Some(change) = change {
        verify_freedom(&freedom, change)?;
    }
    let signature = scene.signature()?;
    let before = scene.interference(x, path)?;
    let mut report = json!({"document_id":doc,"geometry_version":scene.version,"assembly_sha256":signature,
        "selected":selected,"parents":ancestors,"model_states":states,"freedom":freedom,
        "interference":before,"change":change,"requested_poses":targets,"can_trial":change.is_some(),
        "scope":"Root assembly coordinates in mm. Freedom is native, including local motion unavailable until parents are flexible. Interference covers part pairs touching the selected subtree at sampled poses only."});
    if let Some(change) = change {
        report["fingerprint"] = json!(hash(&(doc, path, change, signature, &freedom))?);
    }
    ensure!(
        scene.version == x.c.text("ModelGeometryVersion")?,
        "Assembly changed during review"
    );
    Ok(Review {
        scene,
        report,
        targets,
    })
}
fn checked(x: &Ctx<'_>, p: &MotionEdit) -> Result<Review> {
    let r = review(x, &p.document_id, &p.path, Some(&p.change))?;
    ensure!(
        r.report["fingerprint"] == p.fingerprint,
        "Stale motion request. Review the current assembly"
    );
    Ok(r)
}
fn check_scene(
    original: &Scene,
    actual: &Scene,
    p: &MotionEdit,
    target: Option<Pose>,
) -> Result<()> {
    let path = &p.path;
    let current = actual.member(path)?;
    ensure!(
        original.layout.constraints == actual.layout.constraints
            && original.layout.joints == actual.layout.joints,
        "Root relationship changed"
    );
    let mut allowed_root = path.as_slice();
    if enable(&p.change) {
        allowed_root = &path[..1];
    }
    for before in &original.members {
        let id = &before.path;
        // Different model states can suppress or replace descendants. A moved
        // subassembly also carries its descendants; verify its own pose below.
        if id.len() > path.len() && id.starts_with(path) {
            continue;
        }
        let after = actual.member(id)?;
        ensure!(
            before.key == after.key
                && before.part == after.part
                && before.suppressed == after.suppressed
                && before.grounded == after.grounded,
            "Occurrence identity or grounding changed at {id:?}"
        );
        if id != path || !matches!(p.change, MotionChange::ModelState { .. }) {
            ensure!(
                before.reference == after.reference && before.model_state == after.model_state,
                "Unrequested state change at {id:?}"
            );
        }
        if id != allowed_root
            || (!enable(&p.change) && !matches!(p.change, MotionChange::Flexibility { .. }))
        {
            ensure!(
                before.flexible == after.flexible,
                "Unrequested flexibility change at {id:?}"
            );
        }
        if !before.suppressed && (id != path || target.is_none()) {
            ensure!(
                before.pose.zip(after.pose).is_some_and(|(a, b)| a.near(&b)),
                "Unrequested movement at {id:?}"
            );
        }
    }
    for after in &actual.members {
        if !after.path.starts_with(path) {
            original.member(&after.path)?;
        }
    }
    match &p.change {
        MotionChange::Flexibility { flexible } => ensure!(
            current.flexible == Some(*flexible),
            "Flexibility was not applied"
        ),
        MotionChange::ModelState { name } => ensure!(
            current.model_state.as_ref() == Some(name),
            "Model state was not applied"
        ),
        MotionChange::Move { .. } => {
            ensure!(
                current.pose.zip(target).is_some_and(|(a, b)| a.near(&b)),
                "Constraints prevented the requested pose"
            );
            if enable(&p.change) {
                ensure!(
                    actual.member(&path[..1])?.flexible == Some(true),
                    "Parent is not flexible"
                );
            }
        }
    }
    Ok(())
}

fn descendants(scene: &Scene, path: &[String]) -> Vec<Value> {
    scene
        .members
        .iter()
        .filter(|m| m.path.len() > path.len() && m.path.starts_with(path))
        .map(|m| json!(m))
        .collect()
}
fn source_files(x: &Ctx<'_>) -> Result<Vec<(Obj, i32)>> {
    saved_sources(x)?.context("Save and update referenced documents before motion")
}
fn saved_sources(x: &Ctx<'_>) -> Result<Option<Vec<(Obj, i32)>>> {
    let references = x.d.obj("AllReferencedDocuments")?;
    let mut files = vec![];
    for i in 1..=references.int("Count")? {
        let doc = crate::cad::typed(references.item(i)?)?;
        if doc.flag("Dirty")? || doc.flag("RequiresUpdate")? {
            return Ok(None);
        }
        files.push((doc.clone(), doc.int("FileSaveCounter")?));
    }
    Ok(Some(files))
}
fn verify_files(files: Vec<(Obj, i32)>) -> Result<()> {
    for (doc, saves) in files {
        ensure!(
            !doc.flag("Dirty")?
                && !doc.flag("RequiresUpdate")?
                && doc.int("FileSaveCounter")? == saves,
            "A source document changed"
        );
    }
    Ok(())
}
fn execute(x: &Ctx<'_>, p: &MotionEdit, r: Review, trial: bool) -> Result<Value> {
    let path = &p.path;
    let initial = r.scene;
    let files = source_files(x)?;
    let mut samples = vec![];
    let mut clear = true;
    let mut moving = initial.object(path)?.clone();
    match &p.change {
        MotionChange::Flexibility { flexible } => moving.set("Flexible", *flexible)?,
        MotionChange::ModelState { name } => moving.set("ActiveModelState", name.as_str())?,
        MotionChange::Move { .. } if enable(&p.change) => {
            initial.object(&path[..1])?.set("Flexible", true)?;
            update(x)?;
            let (leaf, parents) = path.split_last().context("Expected nested path")?;
            moving = crate::assembly::occurrence(x.c, &Some(parents.to_vec()), leaf)?;
        }
        _ => {}
    }
    let mut result = Value::Null;
    let count = r.targets.len().max(1);
    for i in 0..count {
        let commanded = r.targets.get(i).copied();
        if let Some(pose) = commanded {
            pose.set(x, &moving)?;
        }
        update(x)?;
        let actual = Scene::read(x)?;
        check_scene(&initial, &actual, p, commanded)?;
        let hits = actual.interference(x, path)?;
        clear &= hits.is_empty();
        ensure!(
            trial || hits.is_empty(),
            "Interference at sample {}. Inspect the motion trial",
            i + 1
        );
        samples.push(json!({"index":i+1,"pose":actual.member(path)?.pose,"interference":hits}));
        moving = actual.object(path)?.clone();
        if i + 1 == count {
            result = json!({"selected":actual.member(path)?,"parents":actual.members.iter().filter(|m|m.path.len()<path.len() && path.starts_with(&m.path)).collect::<Vec<_>>(),
                "freedom":actual.freedom(path)?,"geometry_version":actual.version,"assembly_sha256":actual.signature()?,
                "descendants_before":descendants(&initial,path),"descendants_after":descendants(&actual,path)});
        }
    }
    verify_files(files)?;
    result["samples"] = json!(samples);
    result["collision_free_at_samples"] = json!(clear);
    result["references_verified"] = json!(true);
    result["freedom_before"] = r.report["freedom"].clone();
    Ok(result)
}

pub fn assembly_motion_plan(a: &Obj, p: MotionPlan) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    Ok(review(
        &Ctx { a, d: &d, c: &c },
        &p.document_id,
        &p.path,
        p.change.as_ref(),
    )?
    .report)
}
pub fn assembly_motion_trial(a: &Obj, p: MotionEdit) -> Result<Value> {
    isolation::assembly_trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| checked(&Ctx { a, d, c }, &p),
        |x, r| execute(x, &p, r, true),
    )
}
pub fn assembly_motion(a: &Obj, p: MotionEdit) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    transaction(a, &d, "MCP assembly motion", || {
        execute(&x, &p, checked(&x, &p)?, false)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    const I: [P3; 3] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
    fn home() -> Pose {
        Pose {
            translation_mm: [50., 20., 40.],
            rotation: [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]],
        }
    }
    #[test]
    fn parent_frame_to_assembly() {
        let p = home();
        assert_eq!(p.vector([1., 0., 0.]), [0., 1., 0.]);
        assert_eq!(p.point([30., 0., 0.]), [50., 50., 40.]);
        let waypoints = poses(p, [0., 50., 0.], None, 2).unwrap();
        assert_eq!(waypoints[0].translation_mm, [50., 45., 40.]);
        assert_eq!(waypoints[1].translation_mm, [50., 70., 40.]);
        assert_eq!(waypoints[1].rotation, p.rotation);
    }
    #[test]
    fn rotate_then_translate() {
        let turn = Turn {
            origin_mm: [20., 20., 40.],
            axis: [0., 0., -7.],
            angle_deg: 90.,
        };
        let samples = poses(home(), [10., -4., 6.], Some(&turn), 3).unwrap();
        assert!(samples[2].near(&Pose {
            translation_mm: [30., -14., 46.],
            rotation: I
        }));
        for (j, p) in samples.iter().enumerate() {
            let c = add(turn.origin_mm, mul([10., -4., 6.], (j + 1) as f64 / 3.));
            assert!((distance(c, p.translation_mm) - 30.).abs() < 1e-9);
            let [x, y, z] = p.rotation;
            assert!((dot(cross(x, y), z) - 1.).abs() < 1e-10);
        }
    }
    #[test]
    fn native_translation_and_angular_limits() {
        let f = json!({"assembly_translation_vectors":[[0.,1.,0.]],"assembly_rotation_vectors":[[0.,0.,1.]],"assembly_center_mm":[2.,1.,0.]});
        let request = |delta, turn| MotionChange::Move {
            delta_mm: Some(delta),
            turn,
            samples: Some(3),
            enable_flexible: None,
        };
        assert!(verify_freedom(&f, &request([0., 30., 0.], None)).is_ok());
        assert!(verify_freedom(&f, &request([1., 30., 0.], None)).is_err());
        let turn = |origin_mm, axis| {
            Some(Turn {
                origin_mm,
                axis,
                angle_deg: 45.,
            })
        };
        assert!(verify_freedom(&f, &request([0.; 3], turn([2., 1., 0.], [0., 0., -1.]))).is_ok());
        assert!(verify_freedom(&f, &request([0.; 3], turn([2., 1., 0.], [0., 1., 0.]))).is_err());
        assert!(verify_freedom(&f, &request([0.; 3], turn([0.; 3], [0., 0., 1.]))).is_err());
        assert!(in_span([1.; 3], &[[1.; 3], [2.; 3]]).is_err());
    }
    #[test]
    fn invalid_motion_inputs() {
        for (delta, count) in [
            ([0.; 3], 1),
            ([1.; 3], 0),
            ([1.; 3], 33),
            ([f64::NAN; 3], 2),
            ([1e6; 3], 1),
        ] {
            assert!(poses(home(), delta, None, count).is_err());
        }
        for (axis, angle) in [
            ([0.; 3], 45.),
            ([1.; 3], 0.),
            ([1.; 3], 181.),
            ([1.; 3], f64::NAN),
        ] {
            let t = Turn {
                axis,
                angle_deg: angle,
                origin_mm: [0.; 3],
            };
            assert!(poses(home(), [0.; 3], Some(&t), 1).is_err());
        }
        assert!(validate_path(&[]).is_err());
        assert!(validate_path(&[" Rail-A".into()]).is_err());
        assert!(validate_path(&vec!["a".into(); 33]).is_err());
    }
    #[test]
    fn turns_are_absolute_and_do_not_drift() {
        let t = Turn {
            axis: [1., 3., -5.],
            angle_deg: 360.,
            origin_mm: [7., 1., -50.],
        };
        let samples = poses(home(), [0.; 3], Some(&t), 32).unwrap();
        assert!(samples[31].near(&home()));
        assert!(!samples[4].near(&home()));
    }
}
