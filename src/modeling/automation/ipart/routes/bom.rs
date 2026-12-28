//! The data and structured views contain local subassembly counts. Only the
//! native parts-only view supplies flattened quantities for the entire IAM.
use super::*;
use std::collections::BTreeMap;

const MODEL: i32 = 62465;
const STRUCTURED: i32 = 62466;
const PARTS_ONLY: i32 = 62467;
const VIRTUAL: i32 = 100675072;

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum ComponentKind {
    Part,
    Assembly,
    Virtual,
}

#[derive(Serialize, Deserialize)]
struct ComponentInfo {
    kind: ComponentKind,
    file: Option<String>,
    part_number: String,
}

#[derive(Serialize, Deserialize)]
struct Row {
    level: usize,
    // One-based position in this view, independent of blank or repeated item numbers.
    parent: Option<usize>,
    item: Option<String>,
    part_number: String,
    quantity: Option<String>,
    item_quantity: i32,
    bom_structure: i32,
    merged: bool,
    components: Vec<ComponentInfo>,
}

#[derive(Serialize, Deserialize)]
struct Snapshot {
    model: Vec<Row>,
    structured: Option<Vec<Row>>,
    structured_first_level_only: Option<bool>,
    parts_only: Option<Vec<Row>>,
}

fn component(def: &Obj) -> Result<ComponentInfo> {
    let (kind, file, sets) = if def.int("Type")? == VIRTUAL {
        (ComponentKind::Virtual, None, def.obj("PropertySets")?)
    } else {
        let doc = def.obj("Document")?;
        let kind = match doc.int("DocumentType")? {
            PART => ComponentKind::Part,
            ASSEMBLY => ComponentKind::Assembly,
            _ => bail!("Unsupported native BOM component type"),
        };
        let file = doc.text("FullFileName")?;
        ensure!(!file.is_empty(), "Unsaved component in the assembly BOM");
        let sets = doc
            .obj("PropertySets")
            .or_else(|_| doc.obj("FilePropertySets"))?;
        (kind, Some(file), sets)
    };
    let part_number = sets
        .item(DESIGN)?
        .indexed("ItemByPropId", 5)?
        .text("Value")?;
    Ok(ComponentInfo {
        kind,
        file,
        part_number,
    })
}

fn rows(
    items: &Obj,
    view: i32,
    level: usize,
    parent: Option<usize>,
    budget: &mut i32,
    out: &mut Vec<Row>,
) -> Result<()> {
    let n = items.int("Count")?;
    ensure!(
        level <= 32 && (0..=*budget).contains(&n),
        "BOM exceeds traversal limits"
    );
    for i in 1..=n {
        let row = items.item(i)?;
        let defs = row.obj("ComponentDefinitions")?;
        let count = defs.int("Count")?;
        ensure!(
            count > 0 && count <= *budget,
            "Missing or excessive BOM definitions"
        );
        *budget -= count;
        let components = (1..=count)
            .map(|j| component(&defs.item(j)?))
            .collect::<Result<Vec<_>>>()?;
        // Some model-data rows do not expose the presentation columns.
        let column = |name| -> Result<Option<String>> {
            if view == MODEL {
                Ok(row.text(name).ok())
            } else {
                Ok(Some(row.text(name)?))
            }
        };
        out.push(Row {
            level,
            parent,
            item: column("ItemNumber")?,
            part_number: components[0].part_number.clone(),
            quantity: column("TotalQuantity")?,
            item_quantity: row.int("ItemQuantity")?,
            bom_structure: row.int("BOMStructure")?,
            merged: row.flag("Merged")?,
            components,
        });
        if view != PARTS_ONLY
            && let Some(children) = row.optional("ChildRows")?
        {
            rows(&children, view, level + 1, Some(out.len()), budget, out)?;
        }
    }
    Ok(())
}

pub(super) fn read(doc: &Obj) -> Result<Value> {
    let bom = doc.obj("ComponentDefinition")?.obj("BOM")?;
    let structured = bom.flag("StructuredViewEnabled")?;
    let parts = bom.flag("PartsOnlyViewEnabled")?;
    let views = bom.obj("BOMViews")?;
    let mut available = BTreeMap::new();
    for i in 1..=views.int("Count")? {
        let view = views.item(i)?;
        let ty = view.int("ViewType")?;
        if ty != MODEL && !(ty == STRUCTURED && structured || ty == PARTS_ONLY && parts) {
            continue;
        }
        ensure!(!available.contains_key(&ty), "Duplicate BOM view {ty}");
        let mut out = vec![];
        let mut budget = 10_000;
        rows(&view.obj("BOMRows")?, ty, 1, None, &mut budget, &mut out)
            .with_context(|| format!("Read native BOM view {ty}"))?;
        available.insert(ty, out);
    }
    let snapshot = Snapshot {
        model: available.remove(&MODEL).context("Missing model BOM")?,
        structured: available.remove(&STRUCTURED),
        structured_first_level_only: structured
            .then(|| bom.flag("StructuredViewFirstLevelOnly"))
            .transpose()?,
        parts_only: available.remove(&PARTS_ONLY),
    };
    ensure!(
        snapshot.structured.is_some() == structured && snapshot.parts_only.is_some() == parts,
        "An enabled BOM view is unavailable"
    );
    ensure!(
        !bom.flag("RequiresUpdate")?,
        "Update the assembly BOM before auditing it"
    );
    Ok(serde_json::to_value(snapshot)?)
}

// Comparison is independent of the filesystem, including after closing a trial copy.
fn path_key(path: &str) -> Result<String> {
    let path = path.replace('/', "\\").to_uppercase();
    let path = path.strip_prefix(r"\\?\").unwrap_or(&path);
    ensure!(
        path.ends_with(".IPT"),
        "Expected an IPT in the parts-only BOM"
    );
    Ok(path.to_owned())
}

#[derive(Default)]
struct Count {
    present: bool,
    minimum: i64,
    maximum: i64,
}
impl Count {
    fn add(&mut self, quantity: i64, exact: bool) {
        self.present = true;
        self.maximum += quantity;
        if exact {
            self.minimum += quantity;
        }
    }
}

#[derive(Default)]
struct Balance {
    before: Count,
    after: Count,
    removed: i64,
    added: i64,
}
impl Balance {
    fn side(&mut self, after: bool) -> &mut Count {
        if after {
            &mut self.after
        } else {
            &mut self.before
        }
    }
    fn verify(&self, pn: &str) -> Result<()> {
        let (old, new) = (&self.before, &self.after);
        let delta = self.added - self.removed;
        ensure!(
            (old.present || self.added > 0)
                && (new.present || self.removed > 0)
                && old.maximum >= self.removed
                && new.maximum >= self.added
                && old.minimum + delta <= new.maximum
                && old.maximum + delta >= new.minimum,
            "Unexpected parts-only BOM membership or item count for part number {pn:?}"
        );
        Ok(())
    }
}

#[derive(Default)]
struct Ledger {
    numbers: BTreeMap<(ComponentKind, String), Balance>,
    files: BTreeMap<(String, String), Balance>,
    merged: usize,
}
impl Ledger {
    fn collect(&mut self, rows: &[Row], after: bool) -> Result<()> {
        for row in rows {
            let primary = row.components.first().context("Missing BOM definition")?;
            ensure!(
                row.level == 1
                    && row.parent.is_none()
                    && row.item_quantity >= 0
                    && row.part_number == primary.part_number
                    && (row.merged || row.components.len() == 1),
                "Invalid parts-only BOM row"
            );
            let pn = &row.part_number;
            let q = i64::from(row.item_quantity);
            let mut paths = HashSet::new();
            for def in &row.components {
                ensure!(
                    def.kind == primary.kind && def.part_number == *pn,
                    "Cannot attribute a merged BOM row with mixed component types or part numbers"
                );
                if def.kind == ComponentKind::Part {
                    paths.insert(path_key(
                        def.file.as_deref().context("Missing BOM member file")?,
                    )?);
                }
            }
            // Each row contributes its instance count once, even when several
            // definitions share a part number. Parent IAM paths can relocate.
            self.numbers
                .entry((primary.kind, pn.clone()))
                .or_default()
                .side(after)
                .add(q, true);
            if row.merged {
                self.merged += 1;
            }
            // A multi-file row does not disclose its distribution. Keep the
            // known membership and bounds rather than inventing a per-file split.
            let exact = paths.len() == 1;
            for file in paths {
                self.files
                    .entry((pn.clone(), file))
                    .or_default()
                    .side(after)
                    .add(q, exact);
            }
        }
        Ok(())
    }

    fn change(&mut self, path: &str, pn: &str, add: bool) -> Result<()> {
        let file = self
            .files
            .get_mut(&(pn.to_owned(), path_key(path)?))
            .context("The selected IPT and part number are absent from the parts-only BOM")?;
        let group = self
            .numbers
            .get_mut(&(ComponentKind::Part, pn.to_owned()))
            .context("Missing iPart BOM group")?;
        for balance in [file, group] {
            if add {
                balance.added += 1;
            } else {
                balance.removed += 1;
            }
        }
        Ok(())
    }
}

pub(super) fn check(
    before: &Value,
    after: &Value,
    changes: &[(String, String, String, String)],
) -> Result<Value> {
    let decode = |v: &Value| -> Result<Snapshot> {
        ensure!(
            v.get("parts_only").is_some() && v.get("structured").is_some(),
            "Incomplete BOM snapshot"
        );
        let s = Snapshot::deserialize(v)?;
        ensure!(
            !s.model.is_empty()
                && s.structured.is_some() == s.structured_first_level_only.is_some(),
            "Missing model data or inconsistent structured BOM settings"
        );
        Ok(s)
    };
    let old = decode(before)?;
    let new = decode(after)?;
    ensure!(
        old.structured_first_level_only == new.structured_first_level_only
            && old.parts_only.is_some() == new.parts_only.is_some(),
        "BOM view settings changed"
    );
    let (Some(a), Some(b)) = (old.parts_only, new.parts_only) else {
        return Ok(
            json!({"parts_only_enabled":false, "parts_only_verified":false,
            "scope":"Parts-only view disabled. Model and structured rows are local quantities, not a flattened count."}),
        );
    };
    let mut ledger = Ledger::default();
    ledger.collect(&a, false)?;
    ledger.collect(&b, true)?;
    for (from, from_pn, to, to_pn) in changes {
        ensure!(
            path_key(from)? != path_key(to)?,
            "Expected distinct iPart files"
        );
        ledger.change(from, from_pn, false)?;
        ledger.change(to, to_pn, true)?;
    }
    let mut affected = vec![];
    for ((_, pn), balance) in &ledger.numbers {
        balance.verify(pn)?;
        if balance.added > 0 || balance.removed > 0 {
            affected.push(json!({"part_number":pn,"before":balance.before.minimum,
                "removed":balance.removed,"added":balance.added,"after":balance.after.minimum}));
        }
    }
    for ((pn, _), balance) in &ledger.files {
        balance.verify(pn)?;
    }
    Ok(
        json!({"parts_only_enabled":true, "parts_only_verified":true,
        "occurrences":changes.len(), "groups_verified":ledger.numbers.len(),
        "merged_rows_reviewed":ledger.merged, "affected":affected,
        "scope":"Native parts-only ItemQuantity by part number and component kind. IPT membership checked. Multi-file merged rows provide aggregate counts only. Displayed TotalQuantity can include units."}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(pn: &str, files: &[&str], count: i32) -> Value {
        let components = files
            .iter()
            .map(|file| {
                let kind = if file.ends_with(".iam") {
                    "assembly"
                } else {
                    "part"
                };
                json!({"file":file,"kind":kind,"part_number":pn})
            })
            .collect::<Vec<_>>();
        json!({"level":1,"parent":null,"item":"1","part_number":pn,
            "quantity":"12,5 mm","item_quantity":count,"bom_structure":51970,
            "merged":files.len()>1,"components":components})
    }

    fn snapshot(parts: Value) -> Value {
        json!({"model":[row("SUB",&["sub.iam"],1)], "structured":null,
            "structured_first_level_only":null, "parts_only":parts})
    }

    fn change(from: &str, old: &str, to: &str, new: &str) -> (String, String, String, String) {
        (
            from.to_owned(),
            old.to_owned(),
            to.to_owned(),
            new.to_owned(),
        )
    }

    #[test]
    fn aggregate_nested_occurrences_and_relocated_assemblies() -> Result<()> {
        let old = snapshot(json!([
            row("A", &["x:/old.ipt"], 3),
            row("B", &["new.ipt"], 1),
            row("SUB", &["source.iam"], 1)
        ]));
        let new = snapshot(json!([
            row("SUB", &["private.iam"], 1),
            row("B", &["new.ipt"], 3),
            row("A", &["X:/OLD.ipt"], 1)
        ]));
        let one = change(r"X:\old.ipt", "A", "new.ipt", "B");
        let changes = [one.clone(), one];
        let report = check(&old, &new, &changes)?;
        assert_eq!(report["parts_only_verified"], true);
        assert_eq!(report["groups_verified"], 3);
        assert_eq!(report["affected"][0]["removed"], 2);
        assert_eq!(report["affected"][1]["after"], 3);
        assert!(check(&old, &new, &changes[..1]).is_err());
        let mut bad = new;
        bad["parts_only"][0]["item_quantity"] = json!(2);
        assert!(check(&old, &bad, &changes).is_err());
        Ok(())
    }

    #[test]
    fn merged_rows_count_once_and_include_every_definition() -> Result<()> {
        let old = snapshot(json!([row("A", &["unchanged.ipt", "old.ipt"], 4)]));
        let new = snapshot(json!([
            row("A", &["unchanged.ipt"], 3),
            row("B", &["new.ipt"], 1)
        ]));
        let changes = [change("old.ipt", "A", "new.ipt", "B")];
        let verified = check(&old, &new, &changes)?;
        assert_eq!(verified["merged_rows_reviewed"], 1);
        assert_eq!(verified["affected"][0]["before"], 4);
        let mut bad = old.clone();
        bad["parts_only"][0]["components"][1]["part_number"] = json!("OTHER");
        assert!(check(&bad, &new, &changes).is_err());
        let mut bad = new.clone();
        bad["parts_only"][0]["item_quantity"] = json!(4);
        assert!(check(&old, &bad, &changes).is_err());
        let wrong = [change("missing.ipt", "A", "new.ipt", "B")];
        assert!(check(&old, &new, &wrong).is_err());
        Ok(())
    }

    #[test]
    fn same_part_number_still_checks_file_membership_and_counts() -> Result<()> {
        let old = snapshot(json!([row("A", &["a.ipt"], 2), row("A", &["b.ipt"], 1)]));
        let changes = [change("a.ipt", "A", "b.ipt", "A")];
        assert!(check(&old, &old, &changes).is_err());
        let new = snapshot(json!([row("A", &["a.ipt"], 1), row("A", &["b.ipt"], 2)]));
        check(&old, &new, &changes)?;
        let merged = snapshot(json!([row("A", &["a.ipt", "b.ipt"], 3)]));
        check(&old, &merged, &changes)?;
        let missing = snapshot(json!([row("A", &["b.ipt"], 3)]));
        assert!(check(&old, &missing, &changes).is_err());
        let unrelated = snapshot(json!([row("A", &["a.ipt", "b.ipt", "c.ipt"], 3)]));
        assert!(check(&old, &unrelated, &changes).is_err());
        Ok(())
    }

    #[test]
    fn reject_impossible_swaps_and_missing_members() {
        let snapshot = snapshot(json!([row("A", &["a.ipt"], 1), row("B", &["b.ipt"], 1)]));
        let ab = change("a.ipt", "A", "b.ipt", "B");
        let ba = change("b.ipt", "B", "a.ipt", "A");
        assert!(check(&snapshot, &snapshot, &[ab.clone(), ba.clone()]).is_ok());
        assert!(check(&snapshot, &snapshot, &[ab.clone(), ba.clone(), ab, ba]).is_err());
        assert!(check(&snapshot, &snapshot, &[change("a.ipt", "B", "b.ipt", "A")]).is_err());
        assert!(check(&snapshot, &snapshot, &[change("a.ipt", "A", "A.ipt", "A")]).is_err());
    }

    #[test]
    fn disabled_is_explicit_and_cannot_mask_failed_or_changed_views() -> Result<()> {
        let disabled = snapshot(Value::Null);
        let changes = [change("a.ipt", "A", "b.ipt", "B")];
        let report = check(&disabled, &disabled, &changes)?;
        assert_eq!(report["parts_only_enabled"], false);
        assert_eq!(report["parts_only_verified"], false);
        let empty = snapshot(json!([]));
        assert!(check(&disabled, &empty, &changes).is_err());
        assert!(check(&empty, &empty, &changes).is_err());
        let mut structured = disabled.clone();
        structured["structured"] = json!([]);
        structured["structured_first_level_only"] = json!(true);
        assert!(check(&structured, &disabled, &changes).is_err());
        let mut missing = disabled;
        missing.as_object_mut().unwrap().remove("parts_only");
        assert!(check(&missing, &missing, &changes).is_err());
        Ok(())
    }
}
