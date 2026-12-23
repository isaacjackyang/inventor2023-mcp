//! One canonical root-to-leaf key for previews, native participants and end faces.
//! Keep a single name on the wire for compatibility with top-level IAM cuts.
use super::*;
use iam::layout::Placement;

#[derive(Deserialize, JsonSchema)]
#[serde(untagged)]
enum Selector {
    Name(String),
    Path(Vec<String>),
}
#[derive(Deserialize, JsonSchema, PartialOrd, Ord, PartialEq, Eq, Hash, Debug, Clone)]
#[serde(from = "Selector")]
#[schemars(with = "Selector")]
pub(crate) struct OccPath(pub(super) Vec<String>);

impl From<Selector> for OccPath {
    fn from(value: Selector) -> Self {
        match value {
            Selector::Name(s) => Self(vec![s]),
            Selector::Path(path) => Self(path),
        }
    }
}
impl Serialize for OccPath {
    fn serialize<S: serde::Serializer>(&self, s: S) -> std::result::Result<S::Ok, S::Error> {
        if let [one] = self.0.as_slice() {
            one.serialize(s)
        } else {
            self.0.serialize(s)
        }
    }
}
impl std::fmt::Display for OccPath {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:?}", self.0)
    }
}
impl OccPath {
    pub fn validate(&self) -> Result<()> {
        ensure!(
            (1..=32).contains(&self.0.len()),
            "Supply 1 to 32 exact names from assembly_tree, starting at the root"
        );
        for name in &self.0 {
            check::label(name)?;
        }
        Ok(())
    }
    pub fn native(o: &Obj) -> Result<Self> {
        let list = o.obj("OccurrencePath")?;
        let count = list.int("Count")?;
        ensure!((1..=32).contains(&count), "Invalid occurrence path depth");
        let mut path = Vec::new();
        for i in 1..=count {
            path.push(list.item(i)?.text("Name")?);
        }
        ensure!(
            path.last() == Some(&o.text("Name")?),
            "Unexpected occurrence path order"
        );
        Ok(Self(path))
    }
    pub fn resolve(&self, c: &Obj) -> Result<Obj> {
        let o = self.component(c)?;
        ensure!(
            o.int("DefinitionDocumentType")? == PART,
            "Expected part path {self}"
        );
        Ok(o)
    }
    pub fn component(&self, c: &Obj) -> Result<Obj> {
        self.validate()?;
        let (leaf, parents) = self.0.split_last().context("Missing part name")?;
        let o = crate::assembly::occurrence(c, &Some(parents.to_vec()), leaf)?;
        ensure!(
            matches!(o.int("DefinitionDocumentType")?, PART | ASSEMBLY) && o.text("Name")? == *leaf,
            "Expected part path {self}"
        );
        ensure!(
            !o.obj("ReferencedDocumentDescriptor")?
                .flag("ReferenceMissing")?,
            "Missing reference for {self}"
        );
        ensure!(
            Self::native(&o)? == *self,
            "Occurrence resolved in a different assembly context for {self}"
        );
        Ok(o)
    }
}

pub(super) type NestedState = BTreeMap<OccPath, Placement>;

pub(super) fn nested_state(nodes: &[iam::Node]) -> Result<NestedState> {
    let mut result = BTreeMap::new();
    for n in nodes.iter().filter(|n| n.path.len() > 1) {
        let key = OccPath(n.path.clone());
        ensure!(
            result
                .insert(key.clone(), Placement::read(&n.obj)?)
                .is_none(),
            "Ambiguous component path {key}"
        );
    }
    Ok(result)
}

// Re-fetch proxies after each recomputation. Avoid looking up each sibling separately.
pub(super) fn after_update(c: &Obj, plan: &Preview) -> Result<BTreeMap<OccPath, f64>> {
    let nodes = iam::occurrence_tree(c)?;
    let after = nested_state(&nodes)?;
    ensure!(
        after.len() == plan.nested.len(),
        "Nested occurrence count changed"
    );
    for (key, state) in &plan.nested {
        let current = after
            .get(key)
            .with_context(|| format!("Nested occurrence {key} disappeared"))?;
        state
            .check(current, false)
            .with_context(|| format!("Verify nested placement {key}"))?;
    }
    let mut result = BTreeMap::new();
    for node in nodes {
        if node.part {
            let path = OccPath(node.path);
            ensure!(
                plan.before.contains_key(&path)
                    && result.insert(path.clone(), volumes(&node.obj)?).is_none(),
                "Unexpected or duplicate part {path}"
            );
        }
    }
    ensure!(
        result.len() == plan.before.len(),
        "Assembly lost a part occurrence"
    );
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn paths_preserve_labels_and_normalize_singletons() -> Result<()> {
        let parse = |v: Value| serde_json::from_value::<OccPath>(v);
        let single = parse(json!("A:1"))?;
        assert_eq!(single, parse(json!(["A:1"]))?);
        assert_eq!(json!(single), "A:1");
        let paths = [
            json!(["A:1", "B:1"]),
            json!(["A:2", "B:1"]),
            json!("A:1/B:1"),
            json!(["A:1/B:1", "C"]),
            json!(["A:1", "B:1/C"]),
        ];
        let mut keys = BTreeSet::new();
        for p in paths {
            let key = parse(p.clone())?;
            key.validate()?;
            assert_eq!(json!(key), p);
            assert!(keys.insert(key));
        }
        for p in [
            json!([]),
            json!(["A:1", " "]),
            json!(vec!["A"; 33]),
            json!("\nX"),
        ] {
            assert!(parse(p)?.validate().is_err());
        }
        assert!(parse(json!(vec!["A"; 32]))?.validate().is_ok());
        Ok(())
    }
}
