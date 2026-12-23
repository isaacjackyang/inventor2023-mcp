//! iPart row changes are verified against the linked factory, not the factory default row.
use super::*;

request!(CompareIPartRows {
    current: FactorySnapshot,
    target: FactorySnapshot,
    overrides: Option<Vec<CustomValue>>
});
request!(SwitchReview {
    document_id: String,
    /// Exact top-level occurrence name in an IAM. Omit for a standalone custom member.
    occurrence: Option<String>,
    /// One-based index in the parent factory.
    row: i32,
    /// Omitted custom inputs use the target row defaults.
    overrides: Option<Vec<CustomValue>>
});
request!(SwitchIPart {
    review: SwitchReview,
    fingerprint: String
});

fn compare(
    from: &FactorySnapshot,
    to: &FactorySnapshot,
    overrides: &[CustomValue],
) -> Result<Value> {
    from.values(&[])?;
    let values = to.values(overrides)?;
    ensure!(
        from.factory_file == to.factory_file
            && from.sha256 == to.sha256
            && from.custom_factory == to.custom_factory
            && from.cache_dir == to.cache_dir,
        "Expected two rows of the same saved factory revision"
    );
    ensure!(
        from.index != to.index || from == to,
        "Conflicting snapshots of one row"
    );
    ensure!(
        from.cells.len() == to.cells.len(),
        "Factory column count changed"
    );
    let mut changes = vec![];
    let mut custom = vec![];
    let mut ordered = values.iter();
    for (i, (a, b)) in from.cells.iter().zip(&to.cells).enumerate() {
        ensure!(a.heading == b.heading, "Factory column {} changed", i + 1);
        let val = if b.custom {
            ordered.next().unwrap_or(&b.value)
        } else {
            &b.value
        };
        if b.custom {
            custom.push(json!({"column":i+1,"heading":b.heading,"value":val,
                "overridden":overrides.iter().any(|v|v.column as usize==i+1),
                "min":b.min,"max":b.max,"increment":b.increment}));
        }
        if a != b || val != &a.value {
            changes.push(json!({"column":i+1,"heading":b.heading,
                "from":a.value,"to":val,"target_default":b.value,"custom":b.custom}));
        }
    }
    let (old, new) = if to.custom_factory {
        ensure!(to.cache_dir.is_none(), "Unexpected custom cache directory");
        (None, None)
    } else {
        let (a, b) = (from.cache_file()?, to.cache_file()?);
        ensure!(
            from.index == to.index
                || a.to_string_lossy().to_uppercase() != b.to_string_lossy().to_uppercase(),
            "Two standard rows resolve to the same member file"
        );
        (Some(a), Some(b))
    };
    Ok(
        json!({"from_row":from.index,"to_row":to.index,"from_member":from.member,"to_member":to.member,
        "custom":to.custom_factory,"from_cache":old,"to_cache":new,"changes":changes,"custom_inputs":custom,
        "ordered_custom_values":values,"native_defaults":values.is_empty(),"same_row":from.index==to.index,
        "scope":"Factory expressions and requested inputs only. Current custom member values can differ. Inventor evaluates expressions and range limits."}),
    )
}
pub fn compare_ipart_rows(p: CompareIPartRows) -> Result<Value> {
    compare(
        &p.current,
        &p.target,
        p.overrides.as_deref().unwrap_or_default(),
    )
}

use iam::layout::{AssemblyState, placements};
fn occurrence(c: &Obj, name: &str) -> Result<Obj> {
    label(name)?;
    let o = c.obj("Occurrences")?.indexed("ItemByName", name)?;
    ensure!(
        o.text("Name")? == name
            && !o.flag("Suppressed")?
            && o.int("DefinitionDocumentType")? == PART
            && o.flag("IsiPartMember")?
            && !o.flag("IsPatternElement")?
            && !o.flag("Adaptive")?,
        "Use an unsuppressed, non-adaptive top-level iPart outside a pattern"
    );
    Ok(o)
}
fn part_of(o: &Obj) -> Result<Obj> {
    typed(o.obj("Definition")?.obj("Document")?)
}
fn linked(part: &Obj) -> Result<(Obj, Obj, Obj)> {
    let c = definition(&part.obj("ComponentDefinition")?)?;
    ensure!(c.flag("IsiPartMember")?, "Expected an iPart member");
    let m = c.obj("iPartMember")?;
    ensure!(
        m.flag("LinkedToFile")? && m.int("HealthStatus")? == 11778,
        "Unhealthy or unlinked member"
    );
    let factory = m.obj("ParentFactory")?;
    let doc = typed(factory.obj("Parent")?)?;
    ensure!(
        kind(&doc)? == PART && factory.flag("CustomFactory")? == m.flag("CustomMember")?,
        "Mismatched factory"
    );
    clean(&doc)?;
    Ok((m, factory, doc))
}

// Confirm the cached part is linked to this factory before passing a row to Inventor.
fn cached_member(d: &Obj, factory: &str) -> Result<()> {
    ensure!(
        kind(d)? == PART && definition(&d.obj("ComponentDefinition")?)?.flag("IsiPartMember")?,
        "Unrelated file at the standard member destination"
    );
    let refs = d.obj("File")?.obj("ReferencedFileDescriptors")?;
    for i in 1..=refs.int("Count")? {
        let r = refs.item(i)?;
        if !r.flag("ReferenceMissing")?
            && !r.flag("ReferenceDisabled")?
            && !r.flag("ReferenceInternalNameDifferent")?
            && r.text("FullFileName")?.to_uppercase() == factory.to_uppercase()
        {
            return Ok(());
        }
    }
    bail!("Cached member does not reference this factory")
}
fn cache_state(a: &Obj, d: &Obj, row: &FactorySnapshot, old: &str) -> Result<(PathBuf, Value)> {
    if row.custom_factory {
        return Ok((
            PathBuf::from(old),
            json!({"operation":"edit_custom_member","path":old}),
        ));
    }
    let dest = row.cache_file()?;
    safe_parent(&dest)?;
    let name = dest.to_str().context("Invalid cache path")?;
    ensure!(
        name.to_uppercase() != old.to_uppercase(),
        "Destination is the current member"
    );
    let state = if absent(&dest)? {
        ensure!(
            absent(&dest.with_extension("ipt.mcp-lock"))?,
            "Another process is creating this member"
        );
        let history = crate::dependencies::check_link(a, d, &row.factory_file)?;
        json!({"operation":"generate_standard_member","path":dest,"factory_link_check":history})
    } else {
        let metadata = fs::symlink_metadata(&dest)?;
        ensure!(
            metadata.is_file() && metadata.file_attributes() & 0x400 == 0,
            "Invalid member destination"
        );
        if let Ok(open) = a.obj("Documents")?.indexed("ItemByName", name) {
            let open = typed(open)?;
            ensure!(
                open.text("FullFileName")?.to_uppercase() == name.to_uppercase(),
                "Unexpected open member"
            );
            clean(&open)?;
            cached_member(&open, &row.factory_file)?;
            let cached = definition(&open.obj("ComponentDefinition")?)?
                .obj("iPartMember")?
                .obj("Row")?;
            ensure!(
                cached.int("Index")? == row.index && cached.text("MemberName")? == row.member,
                "Open member has a different row"
            );
        } else {
            let app = Obj::apprentice()?;
            let doc = app.make("Open", vec![name.into()])?;
            let result = cached_member(&doc, &row.factory_file);
            doc.call("Close", vec![])?;
            result?;
        }
        let history = crate::dependencies::check_link(a, d, name)?;
        json!({"operation":"use_standard_member","path":dest,"sha256":inputs::digest(name)?,"link_check":history})
    };
    Ok((dest, state))
}
struct Prepared {
    assembly: Option<AssemblyState>,
    object: Obj,
    destination: PathBuf,
    target: FactorySnapshot,
    values: Vec<String>,
    report: Value,
}
fn prepare(a: &Obj, d: &Obj, p: &SwitchReview) -> Result<Prepared> {
    index(p.row)?;
    ensure!(
        !d.flag("RequiresUpdate")?,
        "Update the active document first"
    );
    let c = d.obj("ComponentDefinition")?;
    let version = c.text("ModelGeometryVersion")?;
    let (occ, part, assembly) = match (kind(d)?, p.occurrence.as_deref()) {
        (ASSEMBLY, Some(name)) => {
            let o = occurrence(&c, name)?;
            let part = part_of(&o)?;
            let state = AssemblyState::read(&c, name, placements(&c)?)?;
            (Some(o), part, Some(state))
        }
        (PART, None) => (None, active(a)?, None),
        _ => bail!("Specify the exact occurrence for IAM, omit it for a custom IPT"),
    };
    ensure!(!part.flag("RequiresUpdate")?, "Update the member first");
    let old = local(&part.text("FullFileName")?, &["ipt"])?;
    let (member, factory, doc) = linked(&part)?;
    let current = member.obj("Row")?;
    let from = snapshot_of(&doc, &factory, current.int("Index")?)?;
    ensure!(
        current.text("MemberName")? == from.member,
        "Member row no longer matches factory"
    );
    if from.custom_factory {
        let refs = part.obj("ReferencingDocuments")?;
        if occ.is_some() {
            ensure!(
                refs.int("Count")? == 1
                    && refs.item(1)?.same(d)?
                    && c.obj("Occurrences")?
                        .indexed("AllReferencedOccurrences", part.as_arg())?
                        .int("Count")?
                        == 1,
                "This custom member is shared. Isolate it before changing its row"
            );
        } else {
            ensure!(
                refs.int("Count")? == 0,
                "This custom member is referenced by another open document"
            );
        }
    } else {
        ensure!(
            occ.is_some(),
            "Change a standard member from an assembly occurrence"
        );
        ensure!(p.row != from.index, "Already on the requested standard row");
    }
    let to = snapshot_of(&doc, &factory, p.row)?;
    let overrides = p.overrides.as_deref().unwrap_or_default();
    let delta = compare(&from, &to, overrides)?;
    let values = to.values(overrides)?;
    let (destination, cache) = cache_state(a, d, &to, &old)?;
    let version_part = part
        .obj("ComponentDefinition")?
        .text("ModelGeometryVersion")?;
    let layout=assembly.as_ref().map(|s|->Result<Value>{
        Ok(json!({"occurrences":s.occurrences.len(),"constraints":s.constraints.len(),"joints":s.joints.len(),
            "placement":s.occurrences.get(p.occurrence.as_deref().unwrap_or_default()),"sha256":hash(&serde_json::to_vec(s)?)}))
    }).transpose()?;
    let mut report = json!({"document_id":p.document_id,"occurrence":p.occurrence,"geometry_version":version,
        "current_file":old,"current_sha256":inputs::digest(&old)?,"current_dirty":part.flag("Dirty")?,
        "member_geometry_version":version_part,"factory_file":from.factory_file,"factory_sha256":from.sha256,
        "comparison":delta,"destination":cache,"assembly":layout,"default_member":factory.obj("DefaultRow")?.text("MemberName")?,
        "scope":"Changes a linked member. Target and peer transforms must remain fixed. No explicit save. Native file generation or updates may persist outside undo."});
    ensure!(
        c.text("ModelGeometryVersion")? == version && id(&active(a)?)? == p.document_id,
        "Document changed while preparing the switch"
    );
    report["fingerprint"] = json!(hash(&serde_json::to_vec(&("switch-v1", &report))?));
    Ok(Prepared {
        assembly,
        object: occ.unwrap_or(member),
        destination,
        target: to,
        values,
        report,
    })
}
pub fn ipart_switch_plan(a: &Obj, p: &SwitchReview) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    Ok(prepare(a, &d, p)?.report)
}
pub fn ipart_switch(a: &Obj, p: SwitchIPart) -> Result<Value> {
    let r = &p.review;
    let d = target(a, &r.document_id, &[PART, ASSEMBLY])?;
    transaction(a, &d, "MCP change iPart row", || {
        let job = prepare(a, &d, r)?;
        ensure!(
            job.report["fingerprint"] == p.fingerprint,
            "Stale iPart switch. Run ipart_switch_plan again"
        );
        let mut args = vec![r.row.into()];
        if !job.values.is_empty() {
            args.push(Obj::string_array(&job.values)?);
        }
        let _reservation = if job.report["destination"]["operation"] == "generate_standard_member" {
            Some(reserve(&job.destination)?)
        } else {
            None
        };
        let run = || -> Result<Value> {
            if job.assembly.is_some() {
                job.object.call("ChangeRowOfiPartMember", args)?;
            } else {
                job.object.call("ChangeRow", args)?;
            }
            ensure!(
                bool::try_from(&d.call("Update2", vec![false.into()])?)?
                    && !d.flag("RequiresUpdate")?,
                "iPart row update failed"
            );
            let (name, part) = if let Some(before) = &job.assembly {
                let c = d.obj("ComponentDefinition")?;
                let items = placements(&c)?;
                let old = r.occurrence.as_deref().context("Missing occurrence")?;
                let new = before.new_name(old, &items)?;
                let after = AssemblyState::read(&c, &new, items)?;
                before.verify(&after, old, &new)?;
                let part = part_of(&occurrence(&c, &new)?)?;
                (Some(new), part)
            } else {
                (None, target(a, &r.document_id, &[PART])?)
            };
            let (member, factory, doc) = linked(&part)?;
            let row = member.obj("Row")?;
            ensure!(
                row.int("Index")? == r.row
                    && row.text("MemberName")? == job.target.member
                    && snapshot_of(&doc, &factory, r.row)? == job.target,
                "Unexpected member or factory after the switch"
            );
            ensure!(
                job.report["default_member"] == factory.obj("DefaultRow")?.text("MemberName")?,
                "Unexpected change of the factory default"
            );
            let actual = local(&part.text("FullFileName")?, &["ipt"])?;
            ensure!(
                fs::canonicalize(&actual)? == fs::canonicalize(&job.destination)?,
                "Unexpected member destination"
            );
            ensure!(
                id(&active(a)?)? == r.document_id && !part.flag("RequiresUpdate")?,
                "Document changed or member requires update"
            );
            Ok(
                json!({"occurrence":name,"previous_occurrence":r.occurrence,"row":r.row,"member":job.target.member,
                "custom":job.target.custom_factory,"path":actual,"member_dirty":part.flag("Dirty")?,
                "health":member.int("HealthStatus")?,"assembly_verified":job.assembly.is_some(),
                "previous_row":job.report["comparison"]["from_row"],"requested_custom_inputs":job.values}),
            )
        };
        run().with_context(|| {
            format!(
                "Check member {} before retrying. External file writes may persist",
                job.destination.display()
            )
        })
    })
}

#[cfg(test)]
pub(super) fn live_switch(a: &Obj, first: &Path, second: &Path, second_index: i32) -> Result<()> {
    use crate::assembly::{self, Constrain, Constraint, Place, Plane};
    let asm = new_doc(a, ASSEMBLY)?;
    let key = id(&asm)?;
    let add = |x_mm, grounded| -> Result<String> {
        let item = assembly::place(
            a,
            Place {
                document_id: key.clone(),
                path: first.to_string_lossy().into_owned(),
                x_mm,
                y_mm: 12.,
                z_mm: 8.,
                rotation_z_deg: Some(15.),
                grounded,
            },
        )?;
        Ok(item["result"]["occurrence"]
            .as_str()
            .context("Missing occurrence")?
            .to_owned())
    };
    let anchor = add(0., true)?;
    let movable = add(80., false)?;
    let review = |name: &str, row| SwitchReview {
        document_id: key.clone(),
        occurrence: Some(name.to_string()),
        row,
        overrides: None,
    };
    let stale = ipart_switch_plan(a, &review(&movable, second_index))?;
    assembly::constrain(
        a,
        Constrain {
            document_id: key.clone(),
            occurrence_a: anchor,
            plane_a: Plane::Xy,
            occurrence_b: movable.clone(),
            plane_b: Plane::Xy,
            relation: Constraint::Flush,
            offset_mm: 0.,
        },
    )?;
    let change = |name: &str, row, plan: &Value| {
        ipart_switch(
            a,
            SwitchIPart {
                review: review(name, row),
                fingerprint: plan["fingerprint"].as_str().unwrap().to_owned(),
            },
        )
    };
    assert!(change(&movable, second_index, &stale).is_err());
    let plan = ipart_switch_plan(a, &review(&movable, second_index))?;
    assert_eq!(plan["comparison"]["from_row"], 1);
    assert_eq!(plan["assembly"]["constraints"], 1);
    let changed = change(&movable, second_index, &plan)?;
    let r = &changed["result"];
    assert_eq!(r["assembly_verified"], true);
    assert_eq!(
        fs::canonicalize(r["path"].as_str().unwrap())?,
        fs::canonicalize(second)?
    );
    let current = r["occurrence"].as_str().context("Missing new name")?;
    let back = ipart_switch_plan(a, &review(current, 1))?;
    assert_eq!(back["comparison"]["from_row"], second_index);
    let returned = change(current, 1, &back)?;
    assert_eq!(
        fs::canonicalize(returned["result"]["path"].as_str().unwrap())?,
        fs::canonicalize(first)?
    );
    Ok(())
}
