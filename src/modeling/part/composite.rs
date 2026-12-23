use super::*;

// Stable owner of MCP composites. Never claim another add-in's feature or supply a custom solver.
const OWNER: &str = "{BB42D34E-9523-4C48-A7AF-BF0138509163}";

#[derive(Deserialize, JsonSchema, Copy, Clone, Debug, PartialEq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum CompositeKind {
    Feature,
    Sketch,
    Path,
    Plane,
    Axis,
    Point,
}
request!(
    #[derive(Clone, serde::Serialize)]
    CompositeNode {
        kind: CompositeKind,
        name: String
    }
);
request!(Composite{
    name:String,feature_type:String,
    /// Every adjacent browser element to include, in order. No implicit intermediate features.
    elements:Vec<CompositeNode>,
    /// Unconsumed sketches above the composite, separate from its elements.
    inputs:Option<Vec<CompositeNode>>
});

impl CompositeNode {
    fn group(&self) -> &'static str {
        match self.kind {
            CompositeKind::Feature => "feature",
            CompositeKind::Sketch => "sketch",
            CompositeKind::Path => "path",
            CompositeKind::Plane => "plane",
            CompositeKind::Axis => "axis",
            CompositeKind::Point => "point",
        }
    }
    pub(in crate::modeling) fn resolve(&self, x: &Ctx<'_>) -> Result<Obj> {
        let n = self.name.as_str();
        match self.kind {
            CompositeKind::Feature => x.features()?.item(n),
            CompositeKind::Sketch => x.sketch(n),
            CompositeKind::Path => x.c.obj("Sketches3D")?.item(n),
            CompositeKind::Plane => x.plane(n),
            CompositeKind::Axis => x.axis(n),
            CompositeKind::Point => x.c.obj("WorkPoints")?.item(n),
        }
    }
}
impl Composite {
    pub(in crate::modeling) fn validate(&self, s: &mut Symbols) -> Result<()> {
        label(&self.feature_type)?;
        ensure!(
            (1..=128).contains(&self.elements.len()),
            "Select 1-128 adjacent browser elements"
        );
        if let Some(inputs) = &self.inputs {
            ensure!(
                (1..=128).contains(&inputs.len())
                    && inputs
                        .iter()
                        .all(|p| matches!(p.kind, CompositeKind::Sketch | CompositeKind::Path)),
                "Select 1-128 sketch or path inputs"
            );
        }
        let mut nodes = HashSet::new();
        for e in self.elements.iter().chain(self.inputs.iter().flatten()) {
            let kind = e.group();
            ensure!(
                nodes.insert((kind, e.name.to_lowercase())),
                "Repeated composite element or input"
            );
            ensure!(
                kind != "feature" || self.name.to_lowercase() != e.name.to_lowercase(),
                "Composite cannot contain itself"
            );
            s.needs(kind, &e.name)?;
        }
        s.budget += nodes.len();
        s.add("feature", &self.name)
    }
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let (f, info) = self.create(x)?;
        finish(f, &self.name, info)
    }
    pub(in crate::modeling) fn create(&self, x: &Ctx<'_>) -> Result<(Obj, Value)> {
        let nodes = self
            .elements
            .iter()
            .map(|n| n.resolve(x))
            .collect::<Result<Vec<_>>>()?;
        let first = nodes.first().context("No composite elements")?;
        let last = nodes.last().context("No composite elements")?;
        let mut args = vec![
            self.feature_type.as_str().into(),
            first.as_arg(),
            last.as_arg(),
        ];
        if let Some(inputs) = &self.inputs {
            let coll = x.collection()?;
            for p in inputs {
                coll.call("Add", vec![p.resolve(x)?.as_arg()])?;
            }
            args.push(coll.as_arg());
        }
        let all = x.features()?.obj("ClientFeatures")?;
        let def = all.make("CreateDefinition", args)?;
        let f = all.make("Add", vec![def.as_arg(), OWNER.into()])?;
        ensure!(
            f.text("ClientId")?.eq_ignore_ascii_case(OWNER),
            "Composite owner mismatch"
        );
        let actual = f.obj("Definition")?;
        let items = actual.obj("ClientFeatureElements")?;
        ensure!(
            items.int("Count")? as usize == nodes.len(),
            "Unexpected intervening features in composite"
        );
        for (i, n) in nodes.iter().enumerate() {
            ensure!(
                items.item(i as i32 + 1)?.obj("Element")?.same(n)?,
                "Composite elements or order changed"
            );
        }
        if let Some(inputs) = &self.inputs {
            let read = actual.obj("FeatureInputs")?;
            ensure!(
                read.int("Count")? as usize == inputs.len(),
                "Composite inputs changed"
            );
            for (i, input) in inputs.iter().enumerate() {
                ensure!(
                    read.item(i as i32 + 1)?.same(&input.resolve(x)?)?,
                    "Composite sketch changed"
                );
            }
        }
        Ok((
            f,
            json!({"owner":OWNER,"elements":nodes.len(),"feature_type":actual.text("FeatureType")?}),
        ))
    }
}

request!(CompositeChange {
    /// Exact current group definition. Include every existing member and every external sketch input in browser order.
    current: Composite,
    /// Complete replacement member list. Keep a nonempty contiguous middle range in its original order. Only the two ends can change.
    elements: Vec<CompositeNode>,
    /// Show newly added browser nodes under the group. Defaults to false. Does not change retained nodes.
    browser_visible: Option<bool>
});
request!(CompositeEdit {
    document_id: String,
    geometry_version: String,
    review: CompositeChange,
    fingerprint: String
});

struct Window {
    old: usize,
    new: usize,
    len: usize,
}
impl CompositeChange {
    fn window(&self) -> Result<Window> {
        self.current.validate(&mut Symbols::external())?;
        Composite {
            name: self.current.name.clone(),
            feature_type: self.current.feature_type.clone(),
            elements: self.elements.clone(),
            inputs: self.current.inputs.clone(),
        }
        .validate(&mut Symbols::external())?;
        let index = |node: &CompositeNode| {
            self.elements.iter().position(|d| {
                node.kind == d.kind && node.name.to_lowercase() == d.name.to_lowercase()
            })
        };
        let shared = self
            .current
            .elements
            .iter()
            .enumerate()
            .filter_map(|(i, n)| index(n).map(|k| (i, k)))
            .collect::<Vec<_>>();
        let &(old, new) = shared
            .first()
            .context("Keep at least one original member")?;
        let len = shared.len();
        ensure!(
            shared
                .iter()
                .enumerate()
                .all(|(j, &(a, b))| a == old + j && b == new + j),
            "Only add or detach at group ends, without reordering existing members"
        );
        ensure!(
            len != self.current.elements.len() || len != self.elements.len(),
            "No membership change"
        );
        ensure!(
            (old == 0 || new == 0)
                && (old + len == self.current.elements.len() || new + len == self.elements.len()),
            "Cannot replace members at the same end without moving a browser node"
        );
        Ok(Window { old, new, len })
    }
}

pub fn client_feature_plan(p: &CompositeChange) -> Result<Value> {
    let Window { old, new, len } = p.window()?;
    let from = &p.current.elements;
    let to = &p.elements;
    let mut actions = vec![];
    for node in from[..old].iter() {
        actions.push(json!({"action":"detach_first","member":node}));
    }
    for node in from[old + len..].iter().rev() {
        actions.push(json!({"action":"detach_last","member":node}));
    }
    for node in to[..new].iter().rev() {
        actions.push(json!({"action":"prepend","member":node}));
    }
    for node in &to[new + len..] {
        actions.push(json!({"action":"append","member":node}));
    }
    let mut result = json!({"owner":OWNER,"feature":p.current.name,"feature_type":p.current.feature_type,"before":from,"after":to,
        "inputs":p.current.inputs,"kept":&from[old..old+len],"actions":actions,"browser_visible":p.browser_visible.unwrap_or(false),
        "scope":"Plan only. Inventor must resolve the exact member identities, dependencies and browser adjacency. An unrelated or intervening node causes rollback."});
    result["fingerprint"] = json!(references::hash(&serde_json::to_vec(&result)?));
    Ok(result)
}
fn check_group(f: &Obj, members: &[Obj], inputs: &[Obj], ty: &str) -> Result<()> {
    ensure!(
        f.text("ClientId")?.eq_ignore_ascii_case(OWNER) && !f.flag("Suppressed")?,
        "Expected an active MCP client feature"
    );
    let d = f.obj("Definition")?;
    ensure!(
        !d.flag("IsCustomSolved")? && d.text("FeatureType")? == ty,
        "Unexpected group type or solver"
    );
    let list = d.obj("ClientFeatureElements")?;
    ensure!(
        list.int("Count")? as usize == members.len(),
        "Unexpected member count"
    );
    for (j, m) in members.iter().enumerate() {
        ensure!(
            list.item(j as i32 + 1)?.obj("Element")?.same(m)?,
            "Unexpected member at {}",
            j + 1
        );
    }
    if let Some(coll) = d.optional("FeatureInputs")? {
        ensure!(
            coll.int("Count")? as usize == inputs.len(),
            "Unexpected input count"
        );
        for (j, m) in inputs.iter().enumerate() {
            ensure!(
                coll.item(j as i32 + 1)?.same(m)?,
                "Unexpected external input"
            );
        }
    } else {
        ensure!(inputs.is_empty(), "Missing external inputs");
    }
    Ok(())
}
fn edit_group(x: &Ctx<'_>, p: &CompositeChange) -> Result<Value> {
    let Window { old, new, len } = p.window()?;
    let spec = &p.current;
    let resolve = |nodes: &[CompositeNode]| {
        nodes
            .iter()
            .map(|m| m.resolve(x))
            .collect::<Result<Vec<_>>>()
    };
    let before = resolve(&spec.elements)?;
    let after = resolve(&p.elements)?;
    let inputs = resolve(spec.inputs.as_deref().unwrap_or_default())?;
    let f = x
        .features()?
        .obj("ClientFeatures")?
        .item(spec.name.as_str())?;
    let mut members = before.clone();
    let check = |ms: &[Obj]| check_group(&f, ms, &inputs, &spec.feature_type);
    let collection = || f.obj("Definition")?.obj("ClientFeatureElements");
    check(&members)?;
    ensure!(
        f.int("HealthStatus")? == 11778 && !f.flag("RequiresUpdate")?,
        "Unhealthy group"
    );
    let measurements = || -> Result<Vec<(i32, i32, Option<f64>)>> {
        let all = x.c.obj("SurfaceBodies")?;
        (1..=all.int("Count")?)
            .map(|i| {
                let body = all.item(i)?;
                let volume = if body.flag("IsSolid")? {
                    Some(body.precise_volume_cm3()? * 1000.)
                } else {
                    None
                };
                Ok((
                    body.obj("Faces")?.int("Count")?,
                    body.obj("Edges")?.int("Count")?,
                    volume,
                ))
            })
            .collect()
    };
    let original = measurements()?;
    for j in 0..before.len() - len {
        let k = if j < old { 0 } else { members.len() - 1 };
        // Delete only the group membership wrapper, never the native feature.
        collection()?.item(k as i32 + 1)?.call("Delete", vec![])?;
        members.remove(k);
        check(&members)?;
    }
    let visible = p.browser_visible.unwrap_or(false);
    for i in (0..new).rev().chain(new + len..after.len()) {
        let node = collection()?.make("Add", vec![after[i].as_arg(), visible.into()])?;
        ensure!(
            node.flag("BrowserVisible")? == visible && node.obj("Element")?.same(&after[i])?,
            "Unexpected new membership"
        );
        let k = if i < new { 0 } else { members.len() };
        members.insert(k, after[i].clone());
        check(&members)?;
    }
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?
            && f.int("HealthStatus")? == 11778,
        "Failed to regenerate group"
    );
    check(&after)?;
    for (n, m) in spec
        .elements
        .iter()
        .zip(&before)
        .chain(p.elements.iter().zip(&after))
    {
        ensure!(
            n.resolve(x)?.same(m)?,
            "Member missing or replaced: {}",
            n.name
        );
    }
    let updated = measurements()?;
    ensure!(updated.len() == original.len(), "Body count changed");
    for ((a, b, v), (c, d, w)) in original.iter().zip(&updated) {
        ensure!(
            a == c
                && b == d
                && match (v, w) {
                    (None, None) => true,
                    (Some(i), Some(j)) => (i - j).abs() < 0.001,
                    _ => false,
                },
            "Geometry changed during regrouping"
        );
    }
    Ok(
        json!({"name":spec.name,"elements":p.elements,"body_count":updated.len(),"geometry_version":x.c.text("ModelGeometryVersion")?}),
    )
}
pub fn client_feature_edit(a: &Obj, p: CompositeEdit) -> Result<Value> {
    let plan = client_feature_plan(&p.review)?;
    ensure!(
        plan["fingerprint"] == p.fingerprint,
        "Review the membership changes again"
    );
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    transaction(a, &d, "MCP edit client feature", || {
        ensure!(
            !d.flag("RequiresUpdate")? && c.text("ModelGeometryVersion")? == p.geometry_version,
            "Stale geometry"
        );
        edit_group(&Ctx { a, d: &d, c: &c }, &p.review)
    })
}

request!(CompositeCheck {
    document_id: String,
    /// Expected group name, type, full ordered membership and optional external sketch inputs.
    expected: Composite
});
pub fn client_feature_check(a: &Obj, p: CompositeCheck) -> Result<Value> {
    let spec = p.expected;
    spec.validate(&mut Symbols::external())?;
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let f = x
        .features()?
        .obj("ClientFeatures")?
        .item(spec.name.as_str())?;
    let resolve = |nodes: &[CompositeNode]| {
        nodes
            .iter()
            .map(|n| n.resolve(&x))
            .collect::<Result<Vec<_>>>()
    };
    let members = resolve(&spec.elements)?;
    let inputs = resolve(spec.inputs.as_deref().unwrap_or_default())?;
    check_group(&f, &members, &inputs, &spec.feature_type)?;
    let list = f.obj("Definition")?.obj("ClientFeatureElements")?;
    let mut flags = Vec::new();
    for k in 1..=list.int("Count")? {
        let item = list.item(k)?;
        flags.push(json!({"index":k,"browser_visible":item.flag("BrowserVisible")?,"user_editable":item.flag("UserEditable")?}));
    }
    Ok(
        json!({"matches":true,"owner":f.text("ClientId")?,"name":f.text("Name")?,
      "feature_type":spec.feature_type,"elements":spec.elements,"inputs":spec.inputs,"flags":flags,
      "health":f.int("HealthStatus")?,"requires_update":f.flag("RequiresUpdate")?||d.flag("RequiresUpdate")?,
      "geometry_version":c.text("ModelGeometryVersion")?}),
    )
}
