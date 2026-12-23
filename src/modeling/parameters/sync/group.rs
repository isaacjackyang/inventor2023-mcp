//! One independently opened part in a multi-document design sync.
//! The coordinator owns file locking, private copies, transactions and recovery.
use super::*;

request!(#[derive(Clone, Serialize)] GroupMaterial {
    /// Exact internal name from inventor_materials, including a final LF if present.
    asset: String,
    /// A library listed by inventor_materials. Omit for document assets.
    library: Option<String>
});
request!(#[derive(Clone, Serialize)] GroupWorkbook {
    /// Path to an existing, closed, single-sheet Parameters workbook.
    path: String,
    variant: String,
    /// Use design_export's baseline or the baseline returned by the last sync.
    baseline_sha256: Option<String>,
    /// Explicit winners only for rows in conflict.
    resolutions: Option<Vec<Resolution>>
});
request!(#[derive(Clone, Serialize)] GroupDocument {
    document_id: String,
    material: Option<GroupMaterial>,
    workbook: Option<GroupWorkbook>
});

const OVERRIDE_APPEARANCE: i32 = 100609;
const MATERIAL_APPEARANCE: i32 = 100614;

fn asset_info(asset: &Obj) -> Result<Value> {
    Ok(json!({"asset":asset.text("Name")?, "display_name":asset.text("DisplayName")?}))
}

pub fn group_identity(d: &Obj) -> Result<Value> {
    ensure!(kind(d)? == PART, "Expected a part document");
    Ok(json!({
        "document_id":id(d)?,
        "internal_name":d.text("InternalName")?,
        "model_state":d.text("ModelStateName")?,
        "material":asset_info(&d.obj("ActiveMaterial")?)?,
        "appearance":asset_info(&d.obj("ActiveAppearance")?)?,
        "appearance_source":d.int("AppearanceSourceType")?
    }))
}

fn material_key(name: &str) -> Result<()> {
    // Inventor 2023 returns some document asset keys with a literal final
    // LF, e.g. "1:Generic\n". Only validation ignores it. Keep the exact
    // string for both lookup and comparison with the native Name property.
    ensure!(name.len() <= 256, "Material name too long");
    label(name.strip_suffix('\n').unwrap_or(name))
}

struct Selection {
    report: Value,
    asset: Obj,
    import: bool,
}

fn resolve(a: &Obj, d: &Obj, target: &GroupMaterial) -> Result<Selection> {
    material_key(&target.asset)?;
    let assets = d.obj("MaterialAssets")?;
    let name = target.asset.as_str();
    let mut source = Value::Null;
    let mut import = false;
    let mut key = name.to_owned();
    let asset = if let Some(library) = &target.library {
        label(library)?;
        let lib = a.obj("AssetLibraries")?.item(library.as_str())?;
        let origin = lib.obj("MaterialAssets")?.item(name)?;
        ensure!(
            origin.text("Name")? == name,
            "Expected the library asset's internal name"
        );
        // Inventor 2023 CopyTo gives e.g. Material-010 the document
        // key "1:GFRC\n". Reuse only an exact key with the same label.
        let display = origin.text("DisplayName")?;
        let local = match assets.item(name) {
            Ok(local) => Some(local),
            Err(_) => {
                let candidate = format!("1:{display}\n");
                if let Ok(local) = assets.item(candidate.as_str()) {
                    key = candidate;
                    Some(local)
                } else {
                    ensure!(
                        assets.item(display.as_str()).is_err(),
                        "Document already contains a different material with that label"
                    );
                    None
                }
            }
        };
        if let Some(local) = &local {
            ensure!(
                local.text("DisplayName")? == display,
                "Ambiguous document material"
            );
        }
        import = local.is_none();
        source = json!({
            "library":library, "internal_name": lib.text("InternalName")?,
            "uses_local_asset": !import, "library_asset":asset_info(&origin)?
        });
        local.unwrap_or(origin)
    } else {
        assets.item(name)?
    };
    let mut result = asset_info(&asset)?;
    ensure!(
        result["asset"] == key,
        "Expected the document asset's internal name"
    );
    result["source"] = source;
    Ok(Selection {
        report: result,
        asset,
        import,
    })
}

struct WorkbookPlan {
    table: Table,
    plan: Plan,
}

impl WorkbookPlan {
    fn review(req: &GroupWorkbook, table: Table, data: &[u8], model: Model) -> Result<Self> {
        let review = SyncReview {
            document_id: model.document_id.clone(),
            path: req.path.clone(),
            variant: req.variant.clone(),
            baseline_sha256: req.baseline_sha256.clone(),
            resolutions: req.resolutions.clone(),
            snapshot: None,
        };
        let plan = reconcile(&review, &table, data, model)?;
        Ok(Self { table, plan })
    }

    fn read(&self, d: &Obj) -> Result<Model> {
        let mut model = Model::read(d, &self.table)?;
        // A byte-identical copy has a path-specific handle. Keep the real
        // handle in the workbook baseline so the next review is meaningful.
        model.document_id.clone_from(&self.plan.model.document_id);
        Ok(model)
    }

    fn original(&self) -> Result<Value> {
        let mut state = json!({"parameters":self.plan.model.parameters});
        for field in ["variant", "sha256", "baseline_sha256"] {
            state[field] = self
                .plan
                .report
                .get(field)
                .context("Missing table state")?
                .clone();
        }
        Ok(state)
    }

    fn output(&self, actual: &Model) -> Result<(Value, Option<Vec<u8>>)> {
        if !self.plan.changed {
            ensure!(*actual == self.plan.model, "Unexpected parameter changes");
            return Ok((self.original()?, None));
        }
        let (data, base) = self.table.rebase(actual)?;
        let state = json!({
            "variant":self.table.headers[self.table.column],
            "parameters":actual.parameters, "sha256":hash(&data), "baseline_sha256":base
        });
        Ok((state, Some(data)))
    }

    fn rebuild(&self, d: &Obj) -> Result<Model> {
        let actual = self.read(d)?;
        let expected = &self.plan.merged;
        ensure!(
            actual.parameters.len() == expected.parameters.len(),
            "Missing parameters after rebuild"
        );
        for (p, target) in actual.parameters.iter().zip(&expected.parameters) {
            ensure!(
                p.name == target.name && p.units == target.units,
                "Parameter name or units changed"
            );
            if p.expression == target.expression {
                continue;
            }
            // Inventor can normalize entered expressions. Read the evaluated
            // nominal value only for explicitly requested edits, never for
            // unrelated changes to other rows.
            ensure!(
                self.plan.changes.iter().any(|c| c.name == p.name),
                "Unexpected expression change for {}",
                p.name
            );
            let params = parameters(d)?;
            let item = params.item(p.name.as_str())?;
            let value = params.call(
                "GetValueFromExpression",
                vec![target.expression.as_str().into(), item.get("Units")?],
            )?;
            let requested = f64::try_from(&value)?;
            let loaded = item.number("Value")?;
            ensure!(
                requested.is_finite()
                    && loaded.is_finite()
                    && (requested - loaded).abs() <= 1e-9 * requested.abs().max(1.),
                "Parameter {} did not retain the requested value",
                p.name
            );
        }
        Ok(actual)
    }
}

pub struct GroupPartPlan {
    pub report: Value,
    pub ready: bool,
    pub model_changed: bool,
    pub workbook_changed: bool,
    identity: Value,
    material: Option<GroupMaterial>,
    book: Option<WorkbookPlan>,
}

impl GroupPartPlan {
    pub fn prepare(
        a: &Obj,
        d: &Obj,
        req: &GroupDocument,
        workbook_bytes: Option<&[u8]>,
    ) -> Result<Self> {
        ensure!(
            req.material.is_some() || req.workbook.is_some(),
            "Select a material or workbook"
        );
        ensure!(!d.flag("RequiresUpdate")?, "Update the part first");
        let identity = group_identity(d)?;
        ensure!(
            identity["document_id"] == req.document_id,
            "Wrong part or model state"
        );
        let target = match &req.material {
            Some(material) => resolve(a, d, material)?.report,
            None => identity["material"].clone(),
        };
        let book = match (&req.workbook, workbook_bytes) {
            (Some(w), Some(data)) => {
                let table = Table::parse(data, &w.variant, true)?;
                let model = Model::read(d, &table)?;
                ensure!(
                    model.document_id == req.document_id,
                    "Wrong document during review"
                );
                Some(WorkbookPlan::review(w, table, data, model)?)
            }
            (None, None) => None,
            _ => bail!("Expected workbook bytes for each selected workbook"),
        };
        let material_changed = target["asset"] != identity["material"]["asset"];
        let ready = book.as_ref().is_none_or(|w| w.plan.ready);
        let model_changed =
            material_changed || book.as_ref().is_some_and(|w| !w.plan.changes.is_empty());
        let workbook_changed = book.as_ref().is_some_and(|w| w.plan.changed);
        let mut report = identity.clone();
        report["target_material"] = target;
        report["material_changed"] = json!(material_changed);
        report["model_changed"] = json!(model_changed);
        report["workbook_changed"] = json!(workbook_changed);
        report["workbook"] = book.as_ref().map_or(Value::Null, |w| w.plan.report.clone());
        report["ready"] = json!(ready);
        Ok(Self {
            report,
            ready,
            model_changed,
            workbook_changed,
            identity,
            material: req.material.clone(),
            book,
        })
    }

    pub fn before(&self) -> Result<GroupOutput> {
        let mut report = self.identity.clone();
        report["workbook"] = self
            .book
            .as_ref()
            .map(WorkbookPlan::original)
            .transpose()?
            .unwrap_or(Value::Null);
        Ok(GroupOutput {
            report,
            workbook: None,
        })
    }

    fn copy_identity(&self, d: &Obj) -> Result<Value> {
        let mut actual = group_identity(d)?;
        actual["document_id"] = self.identity["document_id"].clone();
        Ok(actual)
    }

    pub fn apply_to_copy(&self, a: &Obj, d: &Obj) -> Result<GroupOutput> {
        ensure!(
            self.ready,
            "Resolve all conflicts and cycles before synchronizing"
        );
        ensure!(
            id(d)? != self.identity["document_id"],
            "Expected a private copy of the part"
        );
        ensure!(
            !d.flag("RequiresUpdate")? && self.copy_identity(d)? == self.identity,
            "Unexpected part state before synchronization"
        );
        if let Some(w) = &self.book {
            ensure!(
                w.read(d)? == w.plan.model,
                "Parameter values changed since review"
            );
        }
        let selected = self
            .material
            .as_ref()
            .map(|m| resolve(a, d, m))
            .transpose()?;
        if let Some(target) = &selected {
            ensure!(
                target.report == self.report["target_material"],
                "Material selection changed since review"
            );
        }

        if let Some(w) = &self.book
            && !w.plan.changes.is_empty()
        {
            set_batch(d, &w.plan.changes)?;
        }
        let mut expected_material = self.identity["material"].clone();
        if let Some(target) = selected
            && self.report["material_changed"] == true
        {
            let appearance = d.obj("ActiveAppearance")?;
            let source = d.int("AppearanceSourceType")?;
            let asset = if target.import {
                target
                    .asset
                    .make("CopyTo", vec![d.as_arg(), false.into()])?
            } else {
                target.asset
            };
            expected_material = asset_info(&asset)?;
            ensure!(
                expected_material["display_name"] == target.report["display_name"],
                "Material label changed during import: expected {}, found {}",
                target.report["display_name"],
                expected_material["display_name"]
            );
            d.set_ref("ActiveMaterial", &asset)?;
            // Respect a user's explicit overriding appearance. Parts which
            // follow their material must continue following the new material.
            let now = d.int("AppearanceSourceType")?;
            if source == OVERRIDE_APPEARANCE
                && (now != source
                    || asset_info(&d.obj("ActiveAppearance")?)? != self.identity["appearance"])
            {
                d.set_ref("ActiveAppearance", &appearance)?;
            } else if source == MATERIAL_APPEARANCE && now != source {
                d.set("AppearanceSourceType", source)?;
            }
            ensure!(
                bool::try_from(&d.call("Update2", vec![false.into()])?)?,
                "Material update failed"
            );
        }

        let mut report = self.copy_identity(d)?;
        ensure!(
            !d.flag("RequiresUpdate")?,
            "Part still requires an update after sync"
        );
        ensure!(
            report["material"] == expected_material,
            "Material mismatch after sync: expected {}, found {}",
            expected_material,
            report["material"]
        );
        for field in ["internal_name", "model_state"] {
            ensure!(
                report[field] == self.identity[field],
                "Part {field} mismatch after sync: expected {}, found {}",
                self.identity[field],
                report[field]
            );
        }
        ensure!(
            report["appearance_source"] == self.identity["appearance_source"],
            "Appearance source changed during sync"
        );
        if self.identity["appearance_source"] == OVERRIDE_APPEARANCE
            || self.report["material_changed"] == false
        {
            ensure!(
                report["appearance"] == self.identity["appearance"],
                "Unexpected appearance change"
            );
        }
        let (book, workbook) = if let Some(w) = &self.book {
            w.output(&w.rebuild(d)?)?
        } else {
            (Value::Null, None)
        };
        report["workbook"] = book;
        Ok(GroupOutput { report, workbook })
    }
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct GroupOutput {
    pub report: Value,
    /// In-memory replacement bytes. Persisted checkpoints keep the digest
    /// and the copy on disk in the coordinator's verified recovery area.
    #[serde(skip)]
    pub workbook: Option<Vec<u8>>,
}

impl GroupOutput {
    pub fn verify(&self, d: &Obj, workbook_bytes: Option<&[u8]>) -> Result<()> {
        ensure!(
            id(d)? == self.report["document_id"],
            "Wrong original document"
        );
        self.verify_copy(d, workbook_bytes)
    }

    pub fn verify_copy(&self, d: &Obj, workbook_bytes: Option<&[u8]>) -> Result<()> {
        let mut actual = group_identity(d)?;
        let doc = self.report["document_id"]
            .as_str()
            .context("Missing original document ID")?;
        actual["document_id"] = json!(doc);
        actual["workbook"] = match (&self.report["workbook"], workbook_bytes) {
            (Value::Null, None) => Value::Null,
            (state, Some(data)) => {
                let variant = state["variant"].as_str().context("Missing variant")?;
                let sha256 = hash(data);
                ensure!(state["sha256"] == sha256, "Workbook bytes changed");
                let table = Table::parse(data, variant, true)?;
                let model = Model::read(d, &table)?;
                json!({"parameters":model.parameters,"variant":variant,"sha256":sha256,
                    "baseline_sha256":baseline(doc,&table.rows())})
            }
            _ => bail!("Unexpected or missing workbook"),
        };
        ensure!(
            !d.flag("RequiresUpdate")? && actual == self.report,
            "Part, material, appearance or parameter verification failed"
        );
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_material_asset_keys_allow_one_native_trailing_lf() {
        assert!(material_key("Material-010").is_ok());
        assert!(material_key("1:Generic\n").is_ok());
        assert!(label("1:Generic\n").is_err());
        for invalid in [
            "\n",
            "Generic\r\n",
            "Generic\n\n",
            "A\nB",
            " A\n",
            "A \n",
            "B\t",
        ] {
            assert!(material_key(invalid).is_err());
        }
        assert!(material_key(&format!("{}\n", "A".repeat(256))).is_err());
    }

    fn fixture() -> (GroupWorkbook, Table, Model) {
        let table = Table {
            headers: ["Parameter", "Expected", "Units", "Machining", "Reserve"]
                .map(String::from)
                .to_vec(),
            data: [
                ["Core", "10 mm", "mm", "16 mm", "20 mm"],
                ["Pad", "2 mm", "mm", "2 mm", "12 mm"],
            ]
            .map(|v| v.map(String::from).to_vec())
            .to_vec(),
            column: 3,
        };
        let model = Model {
            document_id: "original-part".into(),
            parameters: [("Core", "10 mm"), ("Pad", "3 mm")]
                .map(|(name, expression)| Cell {
                    name: name.into(),
                    expression: expression.into(),
                    units: "mm".into(),
                })
                .to_vec(),
        };
        let request = GroupWorkbook {
            path: "example.xlsx".into(),
            variant: "Machining".into(),
            baseline_sha256: Some(baseline(&model.document_id, &table.rows())),
            resolutions: None,
        };
        (request, table, model)
    }

    #[test]
    fn bidirectional_sync_rebases_only_the_selected_variant_and_is_idempotent() -> Result<()> {
        let (mut req, table, model) = fixture();
        let source = table.write()?;
        let review = WorkbookPlan::review(&req, table, &source, model.clone())?;
        assert_eq!(review.plan.report["model_updates"], json!(["Core"]));
        assert_eq!(review.plan.report["workbook_updates"], json!(["Pad"]));
        let before = review.original()?;
        assert_eq!(before["sha256"], hash(&source));
        assert_eq!(before["parameters"], json!(model.parameters));
        let (state, output) = review.output(&review.plan.merged)?;
        let data = output.unwrap();
        assert_eq!(state["sha256"], hash(&data));
        let updated = Table::parse(&data, &req.variant, true)?;
        assert_eq!(updated.data[0], ["Core", "16 mm", "mm", "16 mm", "20 mm"]);
        assert_eq!(updated.data[1], ["Pad", "3 mm", "mm", "3 mm", "12 mm"]);
        assert!(
            WorkbookPlan::review(&req, updated.clone(), &data, review.plan.merged.clone()).is_err()
        );
        req.baseline_sha256 = Some(state["baseline_sha256"].as_str().unwrap().into());
        let current = WorkbookPlan::review(&req, updated, &data, review.plan.merged)?;
        assert!(current.plan.ready && !current.plan.changed);
        assert!(current.output(&current.plan.model)?.1.is_none());
        assert!(current.output(&model).is_err());
        Ok(())
    }

    #[test]
    fn a_choice_is_valid_only_for_a_current_conflict_in_the_same_document() -> Result<()> {
        let (mut req, table, mut model) = fixture();
        let source = table.write()?;
        model.parameters[0].expression = "12 mm".into();
        let pending = WorkbookPlan::review(&req, table.clone(), &source, model.clone())?;
        assert!(!pending.plan.ready);
        assert_eq!(pending.plan.report["conflicts"], json!(["Core"]));
        req.resolutions = Some(vec![Resolution {
            name: "Core".into(),
            keep: Winner::Model,
        }]);
        let done = WorkbookPlan::review(&req, table.clone(), &source, model.clone())?;
        assert!(done.plan.ready && done.plan.changes.is_empty());
        let (_, data) = done.output(&model)?;
        assert_eq!(
            Table::parse(&data.unwrap(), &req.variant, true)?.data[0][3],
            "12 mm"
        );
        model.parameters[0].expression = "10 mm".into();
        assert!(WorkbookPlan::review(&req, table.clone(), &source, model.clone()).is_err());
        model.document_id = "a-different-part".into();
        req.resolutions = None;
        assert!(WorkbookPlan::review(&req, table, &source, model).is_err());
        Ok(())
    }

    #[test]
    fn checkpoint_contains_descriptions_and_digests_without_workbook_payloads() -> Result<()> {
        let (req, table, model) = fixture();
        let data = table.write()?;
        let book = WorkbookPlan::review(&req, table, &data, model)?;
        let out = GroupOutput {
            report: json!({"workbook":book.original()?}),
            workbook: Some(data.clone()),
        };
        let value = serde_json::to_value(&out)?;
        assert_eq!(value, json!({"report":out.report}));
        let loaded: GroupOutput = serde_json::from_value(value)?;
        assert!(loaded.workbook.is_none());
        assert_eq!(loaded.report["workbook"]["sha256"], hash(&data));
        Ok(())
    }
}
