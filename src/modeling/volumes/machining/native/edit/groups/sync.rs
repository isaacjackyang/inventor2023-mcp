//! One-way, on-demand synchronization. Only independent IAM user lengths
//! in the reviewed hole network are writable. Never write through a proxy.
use super::*;
use crate::modeling::isolation::files;
use std::path::Path;
mod graph;

request!(HoleGroupSyncPlan {
    document_id: String,
    sync: HoleSyncSpec,
});
request!(HoleGroupSync {
    document_id: String,
    sync: HoleSyncSpec,
    fingerprint: String,
});

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HoleSyncSpec {
    /// Exact names of 2 to 16 linked assembly hole features.
    features: Vec<String>,
    /// Exact top-level IPT occurrence participating in every selected feature.
    occurrence: String,
    /// Unique pairs in write order. Unchanged values are skipped.
    bindings: Vec<Binding>,
    /// Additional participating IPT occurrences in transfer order. All
    /// sources are read and pinned before the first IAM parameter write.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    additional_sources: Vec<AdditionalSource>,
    /// Optional expressions evaluated simultaneously on raw source values.
    /// Each target name identifies its paired IPT length, not an IAM lookup.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    transfers: Vec<Transfer>,
}

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct AdditionalSource {
    occurrence: String,
    bindings: Vec<Binding>,
}

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct Transfer {
    /// Bound target to receive the result. Include this name in inputs.
    target: String,
    /// Exact target aliases of all IPT lengths read by the expression.
    inputs: Vec<String>,
    /// Supported length arithmetic, including sqrt(A * A + B * B).
    expression: String,
}

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct Binding {
    /// Exact IPT user length name. Formulas may depend on other local user lengths.
    source: String,
    /// Name of an independent IAM user length driving the selected holes.
    target: String,
}

#[derive(Clone, Serialize, PartialEq)]
struct PartLength {
    name: String,
    key: String,
    units: String,
    expression: String,
    value_mm: f64,
    parameter_type: i32,
    driven_by: i32,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    inputs: Vec<String>,
}

#[derive(Serialize, PartialEq)]
struct DriverSource {
    occurrence: String,
    occurrence_key: String,
    path: String,
    sha256: String,
    internal_name: String,
    revision: String,
    save_counter: i32,
    model_state: String,
    geometry_version: String,
    parameters: Vec<PartLength>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    upstream: Vec<PartLength>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    evaluation_order: Vec<String>,
}

impl HoleSyncSpec {
    fn sources(&self) -> impl Iterator<Item = (&str, &[Binding])> {
        std::iter::once((self.occurrence.as_str(), self.bindings.as_slice())).chain(
            self.additional_sources
                .iter()
                .map(|s| (s.occurrence.as_str(), s.bindings.as_slice())),
        )
    }

    fn validate(&self) -> Result<()> {
        selected(&self.features)?;
        ensure!(
            self.additional_sources.len() < 16
                && self.transfers.len() <= 16
                && (1..=16).contains(&self.sources().map(|(_, b)| b.len()).sum::<usize>()),
            "Provide 1 to 16 length bindings in total"
        );
        let mut occurrences = BTreeSet::new();
        let mut targets = BTreeSet::new();
        for (occurrence, bindings) in self.sources() {
            check::label(occurrence)?;
            ensure!(
                !bindings.is_empty() && occurrences.insert(occurrence.to_lowercase()),
                "Group all bindings for each IPT occurrence into one nonempty list"
            );
            let mut sources = BTreeSet::new();
            for b in bindings {
                check::label(&b.source)?;
                check::label(&b.target)?;
                ensure!(
                    sources.insert(b.source.to_lowercase()),
                    "Duplicate sync source {}",
                    b.source
                );
                ensure!(
                    targets.insert(b.target.to_lowercase()),
                    "Duplicate sync target {}",
                    b.target
                );
            }
        }
        let mut seen = BTreeSet::new();
        for t in &self.transfers {
            ensure!(
                seen.insert(t.target.to_lowercase())
                    && targets.contains(&t.target.to_lowercase())
                    && t.inputs.contains(&t.target)
                    && t.inputs.len() <= targets.len(),
                "Unknown, repeated or disconnected hole transfer target"
            );
        }
        Ok(())
    }

    // Evaluate against one immutable binding table. A transfer cannot depend
    // on a previous write or read an undeclared participant parameter.
    fn values(&self, drivers: &[PartLength]) -> Result<BTreeMap<String, f64>> {
        let bindings = self.sources().flat_map(|(_, b)| b).collect::<Vec<_>>();
        ensure!(bindings.len() == drivers.len(), "Missing source parameter");
        let mut raw = BTreeMap::new();
        for (binding, driver) in bindings.into_iter().zip(drivers) {
            ensure!(
                binding.source == driver.name
                    && driver.value_mm.is_finite()
                    && driver.value_mm > EPS
                    && raw
                        .insert(binding.target.clone(), driver.value_mm)
                        .is_none(),
                "Invalid source value for {}",
                binding.source
            );
        }
        let mut result = raw.clone();
        for transfer in &self.transfers {
            let args = transfer
                .inputs
                .iter()
                .map(|name| {
                    Ok((
                        name.clone(),
                        *raw.get(name)
                            .context("Expected an exact bound source alias")?,
                    ))
                })
                .collect::<Result<Vec<_>>>()?;
            let mm = linked::system_value(&args, &transfer.expression)?;
            ensure!(
                mm.is_finite() && mm > EPS,
                "Transfer must yield a positive length"
            );
            *result
                .get_mut(&transfer.target)
                .context("Unknown target alias")? = mm;
        }
        Ok(result)
    }

    fn writes(
        &self,
        state: &HoleNetwork,
        drivers: &[PartLength],
    ) -> Result<Option<Vec<LengthWrite>>> {
        for (occurrence, _) in self.sources() {
            let participant = OccPath(vec![occurrence.to_owned()]);
            ensure!(
                state
                    .groups
                    .iter()
                    .all(|g| g.participants.contains(&participant)),
                "Expected a participating top-level IPT occurrence"
            );
        }
        let values = self.values(drivers)?;
        let mut writes = Vec::new();
        for binding in self.sources().flat_map(|(_, b)| b) {
            let mm = values[&binding.target];
            let target = state
                .user_parameters
                .iter()
                .find(|u| u.name == binding.target && u.expression.is_none())
                .with_context(|| {
                    format!(
                        "Select an independent IAM user length driving these holes: {}",
                        binding.target
                    )
                })?;
            if (mm - target.value_mm).abs() > EPS {
                writes.push(LengthWrite {
                    name: target.name.clone(),
                    value_mm: mm,
                });
            }
        }
        Ok((!writes.is_empty()).then_some(writes))
    }
}

impl DriverSource {
    fn read(x: &Ctx<'_>, occurrence: &str, bindings: &[Binding]) -> Result<Self> {
        let path = OccPath(vec![occurrence.to_owned()]);
        let occ = path
            .resolve(x.c)
            .context("Expected a participating top-level IPT occurrence")?;
        ensure!(
            !occ.flag("Suppressed")? && !occ.flag("Adaptive")? && !occ.flag("IsPatternElement")?,
            "Use an active non-adaptive, non-patterned IPT occurrence"
        );
        let doc = typed(occ.obj("Definition")?.obj("Document")?)?;
        let c = doc.obj("ComponentDefinition")?;
        let model_state = occ.text("ActiveModelState")?;
        ensure!(
            kind(&doc)? == PART
                && !doc.flag("Dirty")?
                && !doc.flag("RequiresUpdate")?
                && c.obj("ModelStates")?.int("Count")? == 1
                && c.obj("ModelStates")?
                    .obj("ActiveModelState")?
                    .text("Name")?
                    == model_state,
            "Use an updated, saved, single-state source IPT"
        );
        let file = doc.obj("File")?;
        ensure!(
            file.obj("ReferencedFileDescriptors")?.int("Count")? == 0,
            "Use a standalone source IPT without external file dependencies"
        );
        let path = local(&doc.text("FullFileName")?, &["ipt"])?;
        let descriptor = occ
            .obj("ReferencedDocumentDescriptor")?
            .obj("ReferencedFileDescriptor")?;
        ensure!(
            !descriptor.flag("ReferenceMissing")?
                && !descriptor.flag("ReferenceDisabled")?
                && !descriptor.flag("ReferenceInternalNameDifferent")?
                && local(
                    &descriptor.obj("ReferencedFile")?.text("FullFileName")?,
                    &["ipt"]
                )?
                .eq_ignore_ascii_case(&path),
            "The IPT occurrence reference is missing, disabled or redirected"
        );
        let geometry_version = c.text("ModelGeometryVersion")?;
        let users = c.obj("Parameters")?.obj("UserParameters")?;
        let uom = doc.obj("UnitsOfMeasure")?;
        let graph = graph::read(&users, &uom, bindings)
            .context("Expected an independent IPT user length or a verified length formula")?;
        let source = Self {
            occurrence: occurrence.to_owned(),
            occurrence_key: live::key(&occ)?,
            sha256: files::digest(Path::new(&path))?,
            path,
            internal_name: doc.text("InternalName")?,
            revision: doc.text("DatabaseRevisionId")?,
            save_counter: doc.int("FileSaveCounter")?,
            model_state,
            geometry_version,
            parameters: graph.parameters,
            upstream: graph.upstream,
            evaluation_order: graph.evaluation_order,
        };
        ensure!(
            !doc.flag("Dirty")?
                && !doc.flag("RequiresUpdate")?
                && c.text("ModelGeometryVersion")? == source.geometry_version,
            "Source IPT changed during inspection"
        );
        Ok(source)
    }
}

#[derive(PartialEq)]
struct Sources(Vec<DriverSource>);
impl Sources {
    fn read(x: &Ctx<'_>, spec: &HoleSyncSpec) -> Result<Self> {
        let items = spec
            .sources()
            .map(|(name, bindings)| DriverSource::read(x, name, bindings))
            .collect::<Result<Vec<_>>>()?;
        let mut keys = BTreeSet::new();
        ensure!(
            !items.is_empty() && items.iter().all(|s| keys.insert(&s.occurrence_key)),
            "Duplicate source occurrence identity"
        );
        Ok(Self(items))
    }
    fn report(&self, dest: &mut Value) {
        dest["source"] = json!(self.0[0]);
        if self.0.len() > 1 {
            dest["additional_sources"] = json!(&self.0[1..]);
        }
    }
    fn verify(&self, x: &Ctx<'_>, spec: &HoleSyncSpec) -> Result<()> {
        ensure!(
            *self == Self::read(x, spec)?,
            "Source IPT, occurrence or driver changed during hole group sync"
        );
        Ok(())
    }
}

struct Prepared {
    review: desktop::Review,
    source: Sources,
    writes: Vec<LengthWrite>,
}

fn fingerprint(report: &Value) -> Result<String> {
    Ok(references::hash(&serde_json::to_vec(&(
        "hole_group_sync_v1",
        report,
    ))?))
}

fn prepare(x: &Ctx<'_>, id: &str, spec: &HoleSyncSpec) -> Result<Prepared> {
    spec.validate()?;
    ensure!(
        !x.d.flag("Dirty")?
            && !x.d.flag("RequiresUpdate")?
            && x.d.flag("IsModifiable")?
            && !x.d.text("FullFileName")?.is_empty(),
        "Update and save the IAM before synchronizing hole groups"
    );
    let scope = live::user_length_scope(x.c)?;
    ensure!(
        scope["member_count"] == 1,
        "Use an IAM with one model state for cross-file synchronization"
    );
    // A trial uses a different filename for the byte-identical temporary IAM.
    let iam_sha256 = files::digest(&files::path(x.d, "iam")?)?;
    let source = Sources::read(x, spec)?;
    let drivers = source
        .0
        .iter()
        .flat_map(|s| s.parameters.iter().cloned())
        .collect::<Vec<_>>();
    let (mut review, writes) =
        desktop::review_with(x, id, &spec.features, |state| spec.writes(state, &drivers))?;
    source.verify(x, spec)?;
    let writes = writes.unwrap_or_default();
    let report = &mut review.analysis.report;
    // The same physical IPT may occur elsewhere. Match the unique participant
    // key in each feature in addition to the exact occurrence path checked above.
    let features = report["identities"]["features"]
        .as_array()
        .context("Missing hole feature identities")?;
    ensure!(
        features.len() == spec.features.len()
            && features
                .iter()
                .all(|f| f["participants"]
                    .as_array()
                    .is_some_and(|keys| source.0.iter().all(|part| keys
                        .iter()
                        .filter(|k| k.as_str() == Some(part.occurrence_key.as_str()))
                        .count()
                        == 1))),
        "Expected a participating top-level IPT occurrence"
    );
    report
        .as_object_mut()
        .context("Missing native group report")?
        .remove("fingerprint");
    report["iam_sha256"] = json!(iam_sha256);
    source.report(report);
    if !spec.transfers.is_empty() {
        report["transfer_results_mm"] = json!(spec.values(&drivers)?);
    }
    report["sync"] = json!(spec);
    report["hole_scope"] = scope;
    report["writes"] = json!(writes);
    report["in_sync"] = json!(writes.is_empty());
    report["scope"] = json!(
        "On-demand IPT to IAM length transfer. Only the listed assembly user lengths are written. Run again after source changes."
    );
    if !writes.is_empty() {
        report["fingerprint"] = json!(fingerprint(report)?);
    }
    Ok(Prepared {
        review,
        source,
        writes,
    })
}

fn checked(x: &Ctx<'_>, p: &HoleGroupSync) -> Result<Prepared> {
    let r = prepare(x, &p.document_id, &p.sync)?;
    ensure!(
        !r.writes.is_empty(),
        "No hole parameters require synchronization"
    );
    ensure!(
        r.review.analysis.report["fingerprint"] == p.fingerprint,
        "Stale hole group sync. Review the source IPT and the IAM again"
    );
    Ok(r)
}

fn execute(x: &Ctx<'_>, p: &HoleGroupSync, r: Prepared) -> Result<Value> {
    let Prepared {
        review,
        source,
        writes,
    } = r;
    let edit = HoleGroupsEdit {
        document_id: p.document_id.clone(),
        features: p.sync.features.clone(),
        writes,
        fingerprint: p.fingerprint.clone(),
    };
    let mut result = desktop::apply_checked(x, &edit, review, || source.verify(x, &p.sync))?;
    source.verify(x, &p.sync)?;
    source.report(&mut result);
    result["source_verified"] = json!(true);
    result["writes"] = json!(edit.writes);
    result["in_sync"] = json!(true);
    Ok(result)
}

pub fn assembly_hole_group_sync_plan(a: &Obj, p: HoleGroupSyncPlan) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    Ok(prepare(&Ctx { a, d: &d, c: &c }, &p.document_id, &p.sync)?
        .review
        .analysis
        .report)
}

pub fn assembly_hole_group_sync_trial(a: &Obj, p: HoleGroupSync) -> Result<Value> {
    let original = target(a, &p.document_id, &[ASSEMBLY])?;
    trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| checked(&Ctx { a, d, c }, &p),
        |x, r| {
            ensure!(
                !x.d.same(&original)?,
                "Cross-file synchronization requires an isolated trial"
            );
            execute(x, &p, r)
        },
    )
}

pub fn assembly_hole_group_sync(a: &Obj, p: HoleGroupSync) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let r = checked(&x, &p)?;
    transaction(
        a,
        &d,
        "MCP synchronize assembly hole groups from IPT",
        || {
            ensure!(
                r.review.analysis.report["geometry_version"] == x.c.text("ModelGeometryVersion")?,
                "Assembly changed before synchronization"
            );
            execute(&x, &p, r)
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixture() -> Result<(HoleSyncSpec, HoleNetwork, Vec<PartLength>)> {
        let sync = serde_json::from_value(json!({
            "features":["Locator","Follower"],"occurrence":"Stock:1",
            "bindings":[{"source":"MasterSpan","target":"MCP_Span"},
                        {"source":"MasterGap","target":"MCP_Gap"}]
        }))?;
        let fixture: Value = serde_json::from_str(include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/validation/hole_groups/example.json"
        )))?;
        let state = serde_json::from_value(fixture["source"]["state"].clone())?;
        let length = |name: &str, units: &str, expression: &str, value_mm: f64| PartLength {
            name: name.into(),
            key: format!("key-{name}"),
            units: units.into(),
            expression: expression.into(),
            value_mm,
            parameter_type: 11524,
            driven_by: 0,
            inputs: vec![],
        };
        let drivers = vec![
            length("MasterSpan", "cm", "1.6 cm", 16.),
            length("MasterGap", "mm", "8 mm", 8.),
        ];
        Ok((sync, state, drivers))
    }

    #[test]
    fn drives_both_sketches_in_order_and_skips_matching_lengths() -> Result<()> {
        let (sync, state, drivers) = fixture()?;
        sync.validate()?;
        let writes = sync.writes(&state, &drivers)?.unwrap();
        assert_eq!(
            json!(writes),
            json!([{"name":"MCP_Span","value_mm":16.},
            {"name":"MCP_Gap","value_mm":8.}])
        );
        let result = analyze(&state, Some(&writes))?;
        assert_eq!(result.steps.len(), 2);
        let first = &result.steps[0].1;
        let remaining = sync.writes(first, &drivers)?.unwrap();
        assert_eq!(remaining.len(), 1);
        assert_eq!(remaining[0].name, "MCP_Gap");
        let end = &result.steps[1].1;
        let half = end
            .user_parameters
            .iter()
            .find(|u| u.name == "MCP_Half")
            .unwrap();
        assert_eq!(half.expression.as_deref(), Some("MCP_Span / 2 ul"));
        assert!((half.value_mm - 8.).abs() < EPS);
        for (group, expected) in end.groups.iter().zip([[-2., 3.], [6., 16.]]) {
            assert!(
                group.centers[0]
                    .position_mm
                    .into_iter()
                    .zip(expected)
                    .all(|(a, b)| (a - b).abs() < EPS)
            );
        }
        assert!(sync.writes(end, &drivers)?.is_none());
        Ok(())
    }

    #[test]
    fn two_part_sources_use_raw_aliases_and_review_all_participants() -> Result<()> {
        let (mut sync, mut state, drivers) = fixture()?;
        let other = sync.bindings.pop().unwrap();
        sync.additional_sources.push(AdditionalSource {
            occurrence: "Plate:1".into(),
            bindings: vec![other],
        });
        let inputs = vec!["MCP_Span".to_owned(), "MCP_Gap".to_owned()];
        sync.transfers = vec![
            Transfer {
                target: inputs[0].clone(),
                inputs: inputs.clone(),
                expression: "sqrt(MCP_Span * MCP_Span + MCP_Gap * MCP_Gap)".into(),
            },
            Transfer {
                target: inputs[1].clone(),
                inputs: inputs.clone(),
                expression: "MCP_Span - MCP_Gap / 2 ul".into(),
            },
        ];
        sync.validate()?;
        assert!(sync.writes(&state, &drivers).is_err());
        for g in &mut state.groups {
            g.participants.push(OccPath(vec!["Plate:1".into()]));
        }
        let values = sync.values(&drivers)?;
        assert!((values["MCP_Span"] - 16_f64.hypot(8.)).abs() < EPS);
        assert_eq!(values["MCP_Gap"], 12.);
        let writes = sync.writes(&state, &drivers)?.unwrap();
        assert_eq!(writes[0].name, "MCP_Span");
        assert_eq!(writes[0].value_mm, values["MCP_Span"]);
        sync.transfers[0].expression = "MCP_Span".into();
        assert!(sync.values(&drivers).is_err());
        sync.transfers[0].expression = "MCP_Span + Unbound".into();
        assert!(sync.values(&drivers).is_err());
        sync.transfers[0].inputs.remove(0);
        assert!(sync.validate().is_err());
        sync.transfers.clear();
        sync.additional_sources[0].occurrence = "stock:1".into();
        assert!(sync.validate().is_err());
        Ok(())
    }

    #[test]
    fn rejects_mixed_participants_formula_targets_and_source_mismatches() -> Result<()> {
        let (mut sync, mut state, mut drivers) = fixture()?;
        sync.bindings[0].target = "MCP_Half".into();
        assert!(sync.writes(&state, &drivers).is_err());
        sync.bindings[0].target = "d10".into();
        assert!(sync.writes(&state, &drivers).is_err());
        sync.bindings[0].target = "MCP_Span".into();
        drivers.swap(0, 1);
        assert!(sync.writes(&state, &drivers).is_err());
        drivers.swap(0, 1);
        state.groups[1].participants = vec![OccPath(vec!["Stock:2".into()])];
        assert!(sync.writes(&state, &drivers).is_err());
        Ok(())
    }

    #[test]
    fn unique_bindings_and_no_injected_writes() -> Result<()> {
        let (mut sync, _, _) = fixture()?;
        let mut req = json!({"document_id":"iam","sync":sync});
        assert!(serde_json::from_value::<HoleGroupSyncPlan>(req.clone()).is_ok());
        assert!(serde_json::from_value::<HoleGroupSync>(req.clone()).is_err());
        req["fingerprint"] = json!("digest");
        assert!(serde_json::from_value::<HoleGroupSync>(req.clone()).is_ok());
        req["sync"]["bindings"][0]["value_mm"] = json!(16.);
        assert!(serde_json::from_value::<HoleGroupSync>(req).is_err());
        sync.bindings[1].source = "masterspan".into();
        assert!(sync.validate().is_err());
        sync.bindings[1].source = "MasterGap".into();
        sync.bindings[1].target = "mcp_span".into();
        assert!(sync.validate().is_err());
        sync.bindings.clear();
        assert!(sync.validate().is_err());
        Ok(())
    }

    #[test]
    fn source_digest_keys_version_and_expressions_affect_review() -> Result<()> {
        let (sync, _, drivers) = fixture()?;
        let report = json!({"sync":sync,"source":{"sha256":"sha","occurrence_key":"occurrence",
            "geometry_version":"v1","parameters":drivers}});
        let approved = fingerprint(&report)?;
        for key in ["sha256", "occurrence_key", "geometry_version"] {
            let mut altered = report.clone();
            altered["source"][key] = json!("different");
            assert_ne!(approved, fingerprint(&altered)?);
        }
        for key in ["key", "expression", "units", "value_mm"] {
            let mut altered = report.clone();
            altered["source"]["parameters"][0][key] = json!("different");
            assert_ne!(approved, fingerprint(&altered)?);
        }
        Ok(())
    }
}
