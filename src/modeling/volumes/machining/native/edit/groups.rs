//! Multiple native IAM hole features can share XY dimensions and user
//! lengths. A single dependency graph covers all requested sketches.
use super::*;
use crate::modeling::select::norm;
use linked::Network;
mod desktop;
mod sync;
pub use sync::{
    HoleGroupSync, HoleGroupSyncPlan, assembly_hole_group_sync, assembly_hole_group_sync_plan,
    assembly_hole_group_sync_trial,
};

request!(HoleGroupsPlan {
    source: HoleGroupsSource,
    /// Omit to inspect. Literal length names, in the order to be applied.
    writes: Option<Vec<LengthWrite>>,
});
request!(HoleGroupsEdit {
    document_id:String,
    /// Exact feature names in the reviewed order, not their sketch names.
    features:Vec<String>,
    writes:Vec<LengthWrite>,
    fingerprint:String,
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum HoleGroupsSource {
    Active {
        document_id: String,
        features: Vec<String>,
    },
    Snapshot {
        state: HoleNetwork,
    },
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LengthWrite {
    /// Name of an independent user length or driving XY dimension.
    name: String,
    value_mm: f64,
}
#[derive(Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HoleNetwork {
    groups: Vec<HoleGroup>,
    #[serde(default)]
    user_parameters: Vec<UserParameter>,
}
#[derive(Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct HoleGroup {
    name: String,
    sketch: String,
    participants: Vec<OccPath>,
    frame: SketchFrame,
    diameter_mm: f64,
    centers: Vec<Center>,
}
#[derive(Clone, Copy, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct SketchFrame {
    origin_mm: P3,
    x_axis: P3,
    y_axis: P3,
}
impl SketchFrame {
    fn world(self, p: P2) -> P3 {
        add(
            self.origin_mm,
            add(mul(self.x_axis, p[0]), mul(self.y_axis, p[1])),
        )
    }
    fn normal(self) -> P3 {
        cross(self.x_axis, self.y_axis)
    }
    fn validate(self) -> Result<()> {
        check::coord(self.origin_mm)?;
        ensure!(
            (norm(self.x_axis) - 1.).abs() < 1e-7
                && (norm(self.y_axis) - 1.).abs() < 1e-7
                && dot(self.x_axis, self.y_axis).abs() < 1e-7,
            "Expected orthonormal sketch axes"
        );
        Ok(())
    }
    fn coplanar(self, b: Self) -> bool {
        norm(cross(self.normal(), b.normal())) < 1e-8
            && dot(self.normal(), sub(b.origin_mm, self.origin_mm)).abs() < EPS
    }
}
fn selected(names: &[String]) -> Result<()> {
    ensure!(
        (2..=16).contains(&names.len()),
        "Select 2 to 16 hole features"
    );
    let mut seen = BTreeSet::new();
    for name in names {
        check::label(name)?;
        ensure!(
            seen.insert(name.to_lowercase()),
            "Repeated hole feature {name}"
        );
    }
    Ok(())
}
impl HoleNetwork {
    fn compile(&self) -> Result<(Network, Vec<f64>, Vec<String>)> {
        selected(
            &self
                .groups
                .iter()
                .map(|g| g.name.clone())
                .collect::<Vec<_>>(),
        )?;
        let count = self.groups.iter().map(|g| g.centers.len()).sum::<usize>();
        ensure!(
            (2..=128).contains(&count),
            "Use at most 128 centers in total"
        );
        let mut dims = Vec::with_capacity(count);
        let mut values = Vec::with_capacity(2 * count + self.user_parameters.len());
        let mut names = vec![];
        let mut sketches = BTreeSet::new();
        for g in &self.groups {
            check::label(&g.sketch)?;
            ensure!(
                sketches.insert(g.sketch.to_lowercase()),
                "Expected independent placement sketches"
            );
            ensure!(
                !g.participants.is_empty() && g.participants.len() <= 512,
                "Invalid participation"
            );
            let mut paths = BTreeSet::new();
            for p in &g.participants {
                p.validate()?;
                ensure!(paths.insert(p), "Repeated participant");
            }
            g.frame.validate()?;
            ensure!(
                g.diameter_mm.is_finite() && g.diameter_mm > EPS,
                "Expected a positive bore diameter"
            );
            let base = g
                .centers
                .first()
                .and_then(|p| p.anchor_mm)
                .context("Each group requires a grounded datum and at least one hole")?;
            for p in &g.centers {
                ensure!(
                    p.anchor_mm == Some(base)
                        && p.mobility == Mobility::Linked
                        && p.driver_indices.is_none(),
                    "Use linked XY centers with a common datum within {}",
                    g.name
                );
                let pair = p.xy_parameters.as_ref().context("Missing XY dimensions")?;
                dims.push(pair.clone());
                for (axis, d) in pair.iter().enumerate() {
                    values.push((p.position_mm[axis] - base[axis]).abs());
                    names.push(d.name.clone());
                }
            }
        }
        let net = Network::with_users(&dims, &self.user_parameters)?;
        for u in &self.user_parameters {
            names.push(u.name.clone());
            values.push(u.value_mm);
        }
        net.solve(&mut values, true)?;
        self.clearance()?;
        Ok((net, values, names))
    }
    /// Check nominal bore circles only when they cut the same participant
    /// on a common plane. Never compare untransformed sketch coordinates.
    fn clearance(&self) -> Result<()> {
        for (i, g) in self.groups.iter().enumerate() {
            transition::check_positions(&g.centers)?;
            for b in &self.groups[..=i] {
                if !g.frame.coplanar(b.frame)
                    || !g.participants.iter().any(|p| b.participants.contains(p))
                {
                    continue;
                }
                for (j, p) in g.centers.iter().enumerate() {
                    for (k, q) in b.centers.iter().enumerate() {
                        if g.name == b.name && k >= j {
                            continue;
                        }
                        let separation = norm(sub(
                            g.frame.world(p.position_mm),
                            b.frame.world(q.position_mm),
                        ));
                        ensure!(
                            separation > (g.diameter_mm + b.diameter_mm) * 0.5 + EPS,
                            "Coplanar bores touch or overlap at {} #{} and {} #{}",
                            g.name,
                            j + 1,
                            b.name,
                            k + 1
                        );
                    }
                }
            }
        }
        Ok(())
    }
    fn solved(&mut self, values: &[f64]) -> Result<()> {
        let mut cursor = 0;
        for g in &mut self.groups {
            for p in &mut g.centers {
                let base = p.anchor_mm.context("Missing datum")?;
                for (axis, offset) in base.into_iter().enumerate() {
                    let before = p.position_mm[axis] - offset;
                    if (before.abs() - values[cursor]).abs() > 1e-10 {
                        p.position_mm[axis] = offset + before.signum() * values[cursor];
                    }
                    cursor += 1;
                }
            }
        }
        for (user, v) in self.user_parameters.iter_mut().zip(&values[cursor..]) {
            user.value_mm = *v;
        }
        self.clearance()
    }
    fn matches(&self, b: &Self) -> bool {
        self.user_parameters.len() == b.user_parameters.len()
            && self
                .user_parameters
                .iter()
                .zip(&b.user_parameters)
                .all(|(u, v)| {
                    u.name == v.name
                        && u.expression == v.expression
                        && (u.value_mm - v.value_mm).abs() < EPS
                })
            && self.groups.len() == b.groups.len()
            && self.groups.iter().zip(&b.groups).all(|(a, b)| {
                a.name == b.name
                    && a.sketch == b.sketch
                    && a.participants == b.participants
                    && (a.diameter_mm - b.diameter_mm).abs() < EPS
                    && norm(sub(a.frame.origin_mm, b.frame.origin_mm)) < EPS
                    && norm(sub(a.frame.x_axis, b.frame.x_axis)) < 1e-8
                    && norm(sub(a.frame.y_axis, b.frame.y_axis)) < 1e-8
                    && a.centers.len() == b.centers.len()
                    && a.centers.iter().zip(&b.centers).all(|(p, q)| {
                        p.anchor_mm == q.anchor_mm
                            && p.xy_parameters == q.xy_parameters
                            && (0..2).all(|k| (p.position_mm[k] - q.position_mm[k]).abs() < EPS)
                    })
            })
    }
}
fn moves(old: &HoleNetwork, new: &HoleNetwork) -> Vec<Value> {
    let mut out = vec![];
    for (a, b) in old.groups.iter().zip(&new.groups) {
        for (i, (p, q)) in a.centers.iter().zip(&b.centers).enumerate() {
            if p.position_mm != q.position_mm {
                out.push(json!({"feature":a.name,"index":i+1,"from_mm":p.position_mm,"to_mm":q.position_mm,
                    "from_world_mm":a.frame.world(p.position_mm),"to_world_mm":b.frame.world(q.position_mm)}));
            }
        }
    }
    out
}
struct Analysis {
    report: Value,
    steps: Vec<(usize, HoleNetwork)>,
}
fn analyze(state: &HoleNetwork, writes: Option<&[LengthWrite]>) -> Result<Analysis> {
    let (net, mut values, names) = state.compile()?;
    let mut proposed = state.clone();
    let mut edits = vec![];
    let mut steps = vec![];
    let mut touched = BTreeSet::new();
    if let Some(items) = writes {
        ensure!(
            (1..=64).contains(&items.len()),
            "Provide 1 to 64 independent length writes"
        );
        for write in items {
            let id = *net
                .names
                .get(&write.name)
                .context("Unknown parameter in these hole groups")?;
            ensure!(touched.insert(id), "Duplicate write to {}", write.name);
            ensure!(
                net.expressions[id].is_none(),
                "Never overwrite a formula on {}",
                write.name
            );
            let old = values[id];
            ensure!(
                write.value_mm.is_finite()
                    && write.value_mm > EPS
                    && (write.value_mm - old).abs() > EPS,
                "Provide a different positive length for {}",
                write.name
            );
            let prior = proposed.clone();
            values[id] = write.value_mm;
            net.solve(&mut values, false)?;
            proposed
                .solved(&values)
                .with_context(|| format!("After setting {}", write.name))?;
            let changes = moves(&prior, &proposed);
            let updated = names
                .iter()
                .enumerate()
                .map(|(k, n)| json!({"name":n,"value_mm":values[k]}))
                .collect::<Vec<_>>();
            edits.push(
                json!({"write":write,"previous_mm":old,"moves":changes,"dimensions":updated}),
            );
            steps.push((id, proposed.clone()));
        }
    }
    let order = net.order.iter().map(|&i| &names[i]).collect::<Vec<_>>();
    let independent = net
        .order
        .iter()
        .filter(|&&i| net.expressions[i].is_none())
        .map(|&i| &names[i])
        .collect::<Vec<_>>();
    let effects = json!({"moves":moves(state,&proposed),"steps":edits,"evaluation_order":order,"preserve_expressions":true,
        "clearance_scope":"Nominal bore circles on coplanar sketches sharing participants, checked after each write. Verify actual cuts by trial."});
    let report = json!({"state":state,"proposed":proposed,"writes":writes,"effects":effects,
        "writable":independent,"can_apply":false});
    Ok(Analysis { report, steps })
}

pub fn assembly_hole_groups_plan(p: HoleGroupsPlan) -> Result<Value> {
    let writes = p.writes.as_deref();
    match p.source {
        HoleGroupsSource::Snapshot { state } => Ok(analyze(&state, writes)?.report),
        HoleGroupsSource::Active {
            document_id,
            features,
        } => {
            let a = connect()?;
            let d = target(&a, &document_id, &[ASSEMBLY])?;
            let c = d.obj("ComponentDefinition")?;
            Ok(desktop::review(
                &Ctx {
                    a: &a,
                    d: &d,
                    c: &c,
                },
                &document_id,
                &features,
                writes,
            )?
            .analysis
            .report)
        }
    }
}
pub fn assembly_hole_groups_trial(a: &Obj, p: HoleGroupsEdit) -> Result<Value> {
    trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| desktop::reviewed(&Ctx { a, d, c }, &p),
        |x, review| desktop::apply(x, &p, review),
    )
}
pub fn assembly_hole_groups(a: &Obj, p: HoleGroupsEdit) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    transaction(a, &d, "MCP edit linked assembly holes", || {
        let review = desktop::reviewed(&x, &p)?;
        desktop::apply(&x, &p, review)
    })
}
