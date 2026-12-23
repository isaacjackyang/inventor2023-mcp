//! One transaction for synchronized, non-overlapping occurrence paths.
//! Request nested model states through an existing root member. Writing
//! Flexible on a proxy can modify a shared source IAM even after Abort.
use super::*;

request!(GroupPlan {
    document_id: String,
    group: MotionGroup
});
request!(GroupEdit {
    document_id: String,
    group: MotionGroup,
    fingerprint: String
});

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MotionGroup {
    /// All axes use the same normalized time. Up to 16 independent paths.
    #[serde(default)]
    moves: Vec<Track>,
    /// 1 to 32 equally spaced samples. Defaults to one final sample.
    samples: Option<usize>,
    /// Exact names of rigid top-level subassemblies to make flexible.
    #[serde(default)]
    enable_flexible: Vec<String>,
    /// Switch one or more nested instances through separate top-level model states.
    #[serde(default)]
    model_states: Vec<StateRoute>,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct Track {
    path: Vec<String>,
    /// Displacement in total assembly mm, applied after rotation.
    delta_mm: Option<P3>,
    turn: Option<Turn>,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct StateRoute {
    /// Exact nested path. First element is the only occurrence whose state is assigned.
    path: Vec<String>,
    /// Existing model state on the top-level containing subassembly.
    root_state: String,
    /// Required resulting model state of the nested occurrence.
    name: String,
}
struct Prepared {
    scene: Scene,
    targets: Vec<Vec<Pose>>,
    report: Value,
}
impl Track {
    fn poses(&self, start: Pose, n: usize) -> Result<Vec<Pose>> {
        poses(
            start,
            self.delta_mm.unwrap_or_default(),
            self.turn.as_ref(),
            n,
        )
    }
    fn check(&self, data: &Value, n: usize) -> Result<()> {
        verify_freedom(
            data,
            &MotionChange::Move {
                delta_mm: self.delta_mm,
                turn: self.turn.clone(),
                samples: Some(n),
                enable_flexible: None,
            },
        )
    }
}
impl MotionGroup {
    fn count(&self) -> usize {
        self.samples.unwrap_or(1)
    }
    fn scopes(&self) -> Vec<&[String]> {
        self.moves
            .iter()
            .map(|m| m.path.as_slice())
            .chain(self.model_states.iter().map(|s| &s.path[..1]))
            .collect()
    }
    fn validate(&self) -> Result<()> {
        ensure!(
            (1..=16).contains(&(self.moves.len() + self.model_states.len())),
            "Specify 1 to 16 moves or nested state changes"
        );
        ensure!(
            (1..=32).contains(&self.count()) && (!self.moves.is_empty() || self.count() == 1),
            "Use 1 to 32 samples, or one for a state change alone"
        );
        for m in &self.moves {
            validate_path(&m.path)?;
        }
        for s in &self.model_states {
            validate_path(&s.path)?;
            ensure!(
                s.path.len() > 1,
                "A state route must target a nested occurrence"
            );
            check::label(&s.name)?;
            check::label(&s.root_state)?;
        }
        let scopes = self.scopes();
        for (i, path) in scopes.iter().enumerate() {
            for other in &scopes[..i] {
                ensure!(
                    !path.starts_with(other) && !other.starts_with(path),
                    "Overlapping paths {path:?} / {other:?}. Use distinct roots for model state changes"
                );
            }
        }
        let mut used = BTreeSet::new();
        for name in &self.enable_flexible {
            ensure!(
                used.insert(name)
                    && self
                        .moves
                        .iter()
                        .any(|m| m.path.len() > 1 && &m.path[0] == name),
                "Duplicate or unused flexible parent {name}"
            );
        }
        Ok(())
    }
}
fn review_group(x: &Ctx<'_>, doc: &str, g: &MotionGroup) -> Result<Prepared> {
    g.validate()?;
    let scene = Scene::read(x)?;
    let mut tracks = vec![];
    let mut targets = vec![];
    let mut states = vec![];
    for name in &g.enable_flexible {
        let path = std::slice::from_ref(name);
        let parent = scene.object(path)?;
        ensure!(
            scene.member(path)?.flexible == Some(false)
                && !parent.flag("Adaptive")?
                && !parent.flag("IsPatternElement")?,
            "Expected a rigid independent top-level assembly {name}"
        );
    }
    for m in &g.moves {
        let item = scene.member(&m.path)?;
        let obj = scene.object(&m.path)?;
        ensure!(
            item.grounded == Some(false) && !obj.flag("IsPatternElement")?,
            "Grounded or patterned target {:?}",
            m.path
        );
        let mut parents = vec![];
        for i in 1..m.path.len() {
            let p = scene.member(&m.path[..i])?;
            ensure!(
                p.flexible == Some(true) || (i == 1 && g.enable_flexible.contains(&m.path[0])),
                "Rigid parent {:?}",
                p.path
            );
            parents.push(p);
        }
        let sequence = m.poses(item.pose.context("Missing pose")?, g.count())?;
        let freedom = scene.freedom(&m.path)?;
        m.check(&freedom, g.count())
            .with_context(|| format!("Motion rejected at {:?}", m.path))?;
        tracks.push(
            json!({"selected":item,"parents":parents,"freedom":freedom,"requested_poses":sequence}),
        );
        targets.push(sequence);
    }
    for route in &g.model_states {
        let root = &route.path[..1];
        let outer = scene.member(root)?;
        let target = scene.member(&route.path)?;
        let obj = scene.object(root)?;
        ensure!(
            outer.flexible.is_some()
                && !obj.flag("IsPatternElement")?
                && outer.model_state.as_ref() != Some(&route.root_state)
                && state_names(obj)?.contains(&route.root_state),
            "Choose a different available root state for {root:?}"
        );
        ensure!(
            target.model_state.as_ref() != Some(&route.name)
                && state_names(scene.object(&route.path)?)?.contains(&route.name),
            "Choose a different available nested state for {:?}",
            route.path
        );
        states.push(json!({"root":outer,"selected":target,"route":route}));
    }
    let signature = scene.signature()?;
    let hits = scene.interference_in(x, &g.scopes())?;
    let fingerprint = hash(&("motion_group_v1", doc, g, &signature, &tracks, &states))?;
    ensure!(
        scene.version == x.c.text("ModelGeometryVersion")?,
        "Assembly changed during group review"
    );
    let report = json!({"document_id":doc,"assembly_sha256":signature,"geometry_version":scene.version,"group":g,
        "tracks":tracks,"model_states":states,"fingerprint":fingerprint,"interference":hits,
        "scope":"Common sample time in root coordinates. Nested model states are postconditions of the named top-level states. Verify by trial. Interference covers moved subtrees and switched roots, not swept volume."});
    Ok(Prepared {
        scene,
        targets,
        report,
    })
}
fn checked_group(x: &Ctx<'_>, p: &GroupEdit) -> Result<Prepared> {
    let r = review_group(x, &p.document_id, &p.group)?;
    ensure!(
        r.report["fingerprint"] == p.fingerprint,
        "Stale group request. Refresh all axes and states"
    );
    Ok(r)
}
fn physical(reference: &Option<String>) -> Option<&str> {
    reference
        .as_deref()
        .map(|s| s.split('<').next().unwrap_or(s))
}
fn below_state(g: &MotionGroup, path: &[String]) -> bool {
    g.model_states
        .iter()
        .any(|r| path.len() > r.path.len() && path.starts_with(&r.path))
}
// A route may suppress or replace children of its nested target. The
// remainder of the assembly, including siblings under the switched root,
// must still correspond exactly to the reviewed scene.
fn check_group(g: &MotionGroup, initial: &Scene, now: &Scene, step: Option<usize>) -> Result<()> {
    ensure!(
        initial.layout.constraints == now.layout.constraints
            && initial.layout.joints == now.layout.joints,
        "Root relationships changed"
    );
    for before in &initial.members {
        let id = &before.path;
        if below_state(g, id) {
            continue;
        }
        let after = now.member(id)?;
        ensure!(
            before.key == after.key
                && before.grounded == after.grounded
                && before.part == after.part
                && before.suppressed == after.suppressed,
            "Occurrence identity or grounding changed at {id:?}"
        );
        let mut state = None;
        for route in &g.model_states {
            if id == &route.path {
                state = Some(&route.name)
            }
            if id.as_slice() == &route.path[..1] {
                state = Some(&route.root_state)
            }
        }
        if let Some(name) = state {
            ensure!(
                after.model_state.as_ref() == Some(name)
                    && physical(&before.reference).is_some()
                    && physical(&before.reference) == physical(&after.reference),
                "State postcondition failed at {id:?}. Expected {name}, received {:?}",
                after.model_state
            );
        } else {
            ensure!(
                before.reference == after.reference && before.model_state == after.model_state,
                "Unexpected model state at {id:?}"
            );
        }
        let flex = if id.len() == 1 && g.enable_flexible.contains(&id[0]) {
            Some(true)
        } else {
            before.flexible
        };
        ensure!(after.flexible == flex, "Unexpected flexibility at {id:?}");
        if let Some(start) = before.pose {
            let expected = match step.zip(g.moves.iter().find(|m| id.starts_with(&m.path))) {
                Some((i, track)) => track.poses(start, g.count())?[i],
                None => start,
            };
            ensure!(
                after.pose.is_some_and(|p| p.near(&expected)),
                "Solved pose differs at {id:?}"
            );
        }
    }
    for member in &now.members {
        if !below_state(g, &member.path) {
            initial.member(&member.path)?;
        }
    }
    Ok(())
}
fn execute_group(x: &Ctx<'_>, p: &GroupEdit, r: Prepared, trial: bool) -> Result<Value> {
    let g = &p.group;
    let files = source_files(x)?;
    let initial = r.scene;
    let mut configured = None;
    let mut samples = vec![];
    let mut clear = true;
    let mut setup_hits = vec![];
    if !g.model_states.is_empty() || !g.enable_flexible.is_empty() {
        for route in &g.model_states {
            let obj = crate::assembly::occurrence(x.c, &None, &route.path[0])?;
            obj.set("ActiveModelState", route.root_state.as_str())?;
        }
        for name in &g.enable_flexible {
            crate::assembly::occurrence(x.c, &None, name)?.set("Flexible", true)?;
        }
        update(x)?;
        let now = Scene::read(x)?;
        check_group(g, &initial, &now, None)?;
        for track in &g.moves {
            track.check(&now.freedom(&track.path)?, g.count())?;
        }
        setup_hits = now.interference_in(x, &g.scopes())?;
        clear = setup_hits.is_empty();
        ensure!(trial || clear, "Interference after group configuration");
        configured = Some(now);
    }
    for step in 0..g.count() {
        if !g.moves.is_empty() {
            let prior = configured.as_ref().unwrap_or(&initial);
            for (track, sequence) in g.moves.iter().zip(&r.targets) {
                sequence[step].set(x, prior.object(&track.path)?)?;
            }
            update(x)?;
            let now = Scene::read(x)?;
            check_group(g, &initial, &now, Some(step))?;
            configured = Some(now);
        }
        let now = configured.as_ref().context("Missing group result")?;
        let hits = if g.moves.is_empty() {
            setup_hits.clone()
        } else {
            now.interference_in(x, &g.scopes())?
        };
        clear &= hits.is_empty();
        ensure!(
            trial || hits.is_empty(),
            "Interference at synchronized sample {}",
            step + 1
        );
        let poses = g
            .moves
            .iter()
            .map(|m| -> Result<_> {
                let member = now.member(&m.path)?;
                Ok(json!({"path":m.path,"pose":member.pose,"key":member.key}))
            })
            .collect::<Result<Vec<_>>>()?;
        samples.push(json!({"index":step+1,"fraction":(step+1) as f64/g.count() as f64,"poses":poses,"interference":hits}));
    }
    let now = configured.context("Missing synchronized group")?;
    let mut tracks = vec![];
    for m in &g.moves {
        let parents = now
            .members
            .iter()
            .filter(|n| n.path.len() < m.path.len() && m.path.starts_with(&n.path))
            .collect::<Vec<_>>();
        tracks.push(json!({"selected":now.member(&m.path)?,"parents":parents,"freedom":now.freedom(&m.path)?}));
    }
    let mut states = vec![];
    for route in &g.model_states {
        states.push(json!({"root":now.member(&route.path[..1])?,"selected":now.member(&route.path)?,
            "descendants_before":descendants(&initial,&route.path),"descendants_after":descendants(&now,&route.path)}));
    }
    verify_files(files)?;
    // A state can also load additional members. Do not accept dirty new references.
    source_files(x)?;
    ensure!(
        now.version == x.c.text("ModelGeometryVersion")?,
        "Assembly changed during group verification"
    );
    Ok(
        json!({"assembly_sha256":now.signature()?,"geometry_version":now.version,"tracks":tracks,"model_states":states,
        "setup_interference":setup_hits,"samples":samples,"collision_free_at_samples":clear,"references_verified":true}),
    )
}
pub fn assembly_motion_group_plan(a: &Obj, p: GroupPlan) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    Ok(review_group(&Ctx { a, d: &d, c: &c }, &p.document_id, &p.group)?.report)
}
// Inventor can leave a clean document dirty even after aborting a
// transaction. Never use the original as the first test of a group. Reuse
// only the most recent verified result in this server, and consume it once.
// checked_group still re-reads the entire scene before the transaction.
// The STA worker is new for each request. No COM handles cross threads.
struct TrialOutcome {
    fingerprint: String,
    hit: Option<usize>,
}
static LAST_GROUP: std::sync::Mutex<Option<TrialOutcome>> = std::sync::Mutex::new(None);
fn exchange(result: Option<TrialOutcome>) -> Option<TrialOutcome> {
    std::mem::replace(
        &mut *LAST_GROUP.lock().unwrap_or_else(|e| e.into_inner()),
        result,
    )
}
fn collision(result: &Value) -> Result<Option<usize>> {
    let data = &result["result"];
    if !data["setup_interference"]
        .as_array()
        .context("Missing configuration check")?
        .is_empty()
    {
        return Ok(Some(0));
    }
    let samples = data["samples"]
        .as_array()
        .context("Missing group samples")?;
    ensure!(!samples.is_empty(), "Empty group trial");
    for (i, s) in samples.iter().enumerate() {
        if !s["interference"]
            .as_array()
            .context("Missing interference check")?
            .is_empty()
        {
            return Ok(Some(i + 1));
        }
    }
    ensure!(
        data["collision_free_at_samples"] == true,
        "Group did not pass clearance checks"
    );
    Ok(None)
}
fn group_trial(a: &Obj, p: &GroupEdit) -> Result<Value> {
    isolation::assembly_trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| checked_group(&Ctx { a, d, c }, p),
        |x, r| execute_group(x, p, r, true),
    )
}
pub fn assembly_motion_group_trial(a: &Obj, p: GroupEdit) -> Result<Value> {
    exchange(None);
    let trial = group_trial(a, &p)?;
    exchange(Some(TrialOutcome {
        fingerprint: p.fingerprint,
        hit: collision(&trial)?,
    }));
    Ok(trial)
}
pub fn assembly_motion_group(a: &Obj, p: GroupEdit) -> Result<Value> {
    let failed = match exchange(None) {
        Some(last) if last.fingerprint == p.fingerprint => last.hit,
        _ => collision(&group_trial(a, &p)?)?,
    };
    match failed {
        Some(0) => bail!("Interference after group configuration. Original assembly unchanged"),
        Some(index) => {
            bail!("Interference at synchronized sample {index}. Original assembly unchanged")
        }
        None => {}
    }
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let ready = checked_group(&x, &p)?;
    transaction(a, &d, "MCP synchronized assembly motion", || {
        execute_group(&x, &p, ready, false)
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    fn recipe(input: &str) -> MotionGroup {
        #[derive(Deserialize)]
        struct Example {
            group: MotionGroup,
        }
        serde_json::from_str::<Example>(input).unwrap().group
    }
    fn run() -> MotionGroup {
        recipe(include_str!("../../../../validation/motion/group/Run.json"))
    }
    #[test]
    fn receipt_crosses_workers_once() {
        std::thread::spawn(|| {
            exchange(Some(TrialOutcome {
                fingerprint: "abc".into(),
                hit: Some(2),
            }))
        })
        .join()
        .unwrap();
        let result = exchange(None).unwrap();
        assert_eq!(result.fingerprint, "abc");
        assert_eq!(result.hit, Some(2));
        assert!(exchange(None).is_none());
    }
    #[test]
    fn coherent_samples_and_collision_path() -> Result<()> {
        let run = run();
        run.validate()?;
        let hit = recipe(include_str!("../../../../validation/motion/group/Hit.json"));
        hit.validate()?;
        let mut start = Pose {
            translation_mm: [50., -40., 20.],
            rotation: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        };
        let a = run.moves[0].poses(start, run.count())?;
        let h = hit.moves[0].poses(start, hit.count())?;
        assert_eq!(a[0].translation_mm, [50., -40., 35.]);
        assert_eq!(a[1].translation_mm, [50., -40., 50.]);
        assert_eq!(h[0].translation_mm, [50., -40., 45.]);
        assert_eq!(h[1].translation_mm, [50., -40., 70.]);
        start.translation_mm = [250., -40., 20.];
        assert_eq!(
            run.moves[1].poses(start, run.count())?[0].translation_mm,
            [270., -40., 20.]
        );
        start.translation_mm = [0.; 3];
        let turns = run.moves[2].poses(start, run.count())?;
        assert!((turns[0].rotation[1][0] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-7);
        assert!(turns[1].rotation[0][0].abs() < 1e-7);
        Ok(())
    }
    #[test]
    fn parents_cannot_be_driven_twice() {
        for path in [
            vec!["East"],
            vec!["East", "Rail-A"],
            vec!["East", "Rail-A", "Slide"],
            vec!["West", "Rail-A", "Bed"],
        ] {
            let mut g = run();
            g.moves[1].path = path.into_iter().map(String::from).collect();
            assert!(g.validate().is_err());
        }
        let mut g = run();
        g.enable_flexible.push("East".into());
        assert!(g.validate().is_err());
        g.enable_flexible = vec!["West".into()];
        assert!(g.validate().is_err());
    }
    #[test]
    fn routes_only_exempt_nested_descendants() -> Result<()> {
        let mut g = recipe(include_str!(
            "../../../../validation/motion/group/WrongState.json"
        ));
        g.validate()?;
        let id = &g.model_states[0].path;
        assert!(!below_state(&g, id));
        let mut child = id.clone();
        child.push("Shield".into());
        assert!(below_state(&g, &child));
        child[1] = "Rail-B".into();
        assert!(!below_state(&g, &child));
        g.model_states[0].path.truncate(1);
        assert!(g.validate().is_err());
        Ok(())
    }
    #[test]
    fn empty_or_inconsistent_groups() {
        let mut g = run();
        g.samples = Some(33);
        assert!(g.validate().is_err());
        g.moves.clear();
        g.enable_flexible.clear();
        g.samples = Some(2);
        assert!(g.validate().is_err());
        g.samples = None;
        assert!(g.validate().is_ok());
        g.model_states.clear();
        assert!(g.validate().is_err());
    }
    #[test]
    fn inverse_recipe_reverses_each_track() -> Result<()> {
        let g = run();
        let back = recipe(include_str!(
            "../../../../validation/motion/group/Reset.json"
        ));
        back.validate()?;
        let start = Pose {
            translation_mm: [62., 0., 99.],
            rotation: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        };
        for (a, b) in g.moves.iter().zip(&back.moves) {
            assert_eq!(a.path, b.path);
            let end = a.poses(start, 2)?[1];
            assert!(b.poses(end, 2)?[1].near(&start));
        }
        Ok(())
    }

    #[test]
    fn a_collision_at_any_step_blocks_apply() -> Result<()> {
        let mut trial = json!({"result":{"setup_interference":[],"samples":[{"interference":[]},{"interference":[{"a":"A","b":"B"}]},{"interference":[]}],"collision_free_at_samples":false}});
        assert_eq!(collision(&trial)?, Some(2));
        trial["result"]["setup_interference"] = json!([{}]);
        assert_eq!(collision(&trial)?, Some(0));
        trial["result"]["setup_interference"] = json!([]);
        trial["result"]["samples"][1]["interference"] = json!([]);
        assert!(collision(&trial).is_err());
        trial["result"]["collision_free_at_samples"] = json!(true);
        assert_eq!(collision(&trial)?, None);
        assert!(collision(&json!({})).is_err());
        Ok(())
    }
}
