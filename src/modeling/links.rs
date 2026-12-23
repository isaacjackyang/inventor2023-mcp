//! External file links of a part: derived IPT and IAM components, their
//! suppressed or missing state, and the model objects built on them.
use super::*;

request!(ExternalLinks {
    document_id: String,
    /// Skip the dependency walk for a quick status read.
    skip_downstream: Option<bool>
});
request!(ExternalLinkState {
    document_id: String,
    geometry_version: String,
    /// Derived component name from inventor_external_links.
    component: String,
    /// true suppresses the link and keeps the current geometry. false restores and updates it.
    suppress: bool
});

/// Inventor ReferenceStatusEnum.
pub(super) fn status_name(code: i32) -> &'static str {
    match code {
        49665 => "unknown",
        49666 => "up_to_date",
        49667 => "out_of_date",
        49668 => "missing",
        49669 => "replaced",
        _ => "other",
    }
}

/// One-line reading of the three native flags plus the file check.
pub(super) fn condition(suppressed: bool, found: bool, linked: bool) -> &'static str {
    match (linked, suppressed, found) {
        (false, _, _) => "broken",
        (true, true, _) => "suppressed",
        (true, false, false) => "missing",
        (true, false, true) => "active",
    }
}

struct Link {
    kind: &'static str,
    component: Obj,
    name: String,
}

fn components(c: &Obj) -> Result<Vec<Link>> {
    let refs = c.obj("ReferenceComponents")?;
    let mut out = vec![];
    for (kind, coll) in [
        ("derived_part", "DerivedPartComponents"),
        ("derived_assembly", "DerivedAssemblyComponents"),
    ] {
        let list = refs.obj(coll)?;
        let n = list.int("Count")?;
        ensure!((0..=256).contains(&n), "Too many derived components");
        for i in 1..=n {
            let component = list.item(i)?;
            let name = component.text("Name")?;
            out.push(Link {
                kind,
                component,
                name,
            });
        }
    }
    Ok(out)
}

/// Reference features created by one component. While the link is suppressed
/// Inventor 2023 returns no ReferenceComponent and different body objects, but
/// each component body keeps the feature name, e.g. "Solid1::Source.ipt".
fn produced(c: &Obj, link: &Link) -> Result<Vec<Obj>> {
    let features = c.obj("Features")?.obj("ReferenceFeatures")?;
    let mut names = HashSet::new();
    for coll in ["SolidBodies", "SurfaceBodies"] {
        if let Ok(list) = link.component.obj(coll) {
            for i in 1..=list.int("Count")? {
                names.insert(list.item(i)?.text("Name")?);
            }
        }
    }
    let mut out = vec![];
    for i in 1..=features.int("Count")? {
        let f = features.item(i)?;
        let owned = match f.optional("ReferenceComponent") {
            Ok(Some(r)) => r.same(&link.component)?,
            _ => names.contains(&f.text("Name")?),
        };
        if owned {
            out.push(f);
        }
    }
    Ok(out)
}

fn describe(c: &Obj, link: &Link, downstream: bool) -> Result<Value> {
    let comp = &link.component;
    let linked = comp.flag("LinkedToFile")?;
    let suppressed = comp.flag("SuppressLinkToFile")?;
    let descriptor = comp.obj("ReferencedDocumentDescriptor").ok();
    let file = comp.obj("ReferencedFile").ok();
    let path = match (&file, &descriptor) {
        (Some(f), _) => f.text("FullFileName").ok(),
        (None, Some(d)) => d.text("FullDocumentName").ok(),
        _ => None,
    };
    // A suppressed link is not resolved, so DocumentFound stays true after the
    // source moves. Check the stored path on disk as well.
    let native_found = file
        .as_ref()
        .and_then(|f| f.flag("DocumentFound").ok())
        .unwrap_or(false);
    let on_disk = path
        .as_deref()
        .is_some_and(|p| !p.is_empty() && std::path::Path::new(p).is_file());
    let found = native_found && on_disk;
    let status = file.as_ref().and_then(|f| f.int("ReferenceStatus").ok());
    let features = produced(c, link)?;
    let mut rows = vec![];
    for f in &features {
        rows.push(json!({"name":f.text("Name")?,"health":f.int("HealthStatus").ok()}));
    }
    let mut out = json!({"component":link.name,"kind":link.kind,"path":path,
        "linked_to_file":linked,"link_suppressed":suppressed,"document_found":found,
        "native_document_found":native_found,"file_on_disk":on_disk,
        "reference_missing":descriptor.as_ref().and_then(|d|d.flag("ReferenceMissing").ok()),
        "reference_status":status.map(status_name),"reference_status_code":status,
        "condition":condition(suppressed,found,linked),
        "health":comp.int("HealthStatus").ok(),"embedded":comp.flag("IsEmbedded").ok(),
        "reference_features":rows});
    if downstream {
        let names: Vec<String> = rows
            .iter()
            .filter_map(|r| r["name"].as_str().map(String::from))
            .collect();
        let (items, unresolved) = impact::downstream_of(c, &names)?;
        let attention = items
            .iter()
            .filter(|r| r["needs_attention"] == true)
            .count();
        out["downstream_count"] = json!(items.len());
        out["downstream_needing_attention"] = json!(attention);
        out["downstream"] = json!(items);
        out["unresolved_links"] = json!(unresolved);
    }
    Ok(out)
}

fn report(d: &Obj, downstream: bool) -> Result<Value> {
    let c = d.obj("ComponentDefinition")?;
    let v = c.text("ModelGeometryVersion")?;
    let mut links = vec![];
    for link in components(&c)? {
        links.push(describe(&c, &link, downstream)?);
    }
    let count = |k: &str| links.iter().filter(|l| l["condition"] == k).count();
    Ok(
        json!({"geometry_version":v,"links":links,"summary":{"active":count("active"),
        "suppressed":count("suppressed"),"missing":count("missing"),"broken":count("broken")},
        "scope":"Derived IPT and IAM components of the active document. Downstream objects come from the observed part dependency graph and may omit internal inputs."}),
    )
}

pub fn external_links(a: &Obj, p: ExternalLinks) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let v = d.obj("ComponentDefinition")?.text("ModelGeometryVersion")?;
    let out = report(&d, !p.skip_downstream.unwrap_or(false))?;
    ensure!(
        out["geometry_version"] == v,
        "Model changed during link inspection"
    );
    Ok(out)
}

pub fn external_link_state(a: &Obj, p: ExternalLinkState) -> Result<Value> {
    check::label(&p.component)?;
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    ensure!(
        c.text("ModelGeometryVersion")? == p.geometry_version,
        "Geometry changed. Inspect links again."
    );
    let mut matches = components(&c)?
        .into_iter()
        .filter(|l| l.name == p.component);
    let link = matches.next().context("Derived component not found")?;
    ensure!(matches.next().is_none(), "Ambiguous component name");
    let before = describe(&c, &link, true)?;
    ensure!(
        before["linked_to_file"] == true,
        "The link is broken and cannot be suppressed or restored"
    );
    ensure!(
        before["link_suppressed"] != p.suppress,
        "The link is already {}",
        if p.suppress { "suppressed" } else { "active" }
    );
    if !p.suppress {
        ensure!(
            before["document_found"] == true,
            "Source file is missing. Restore the file before the link."
        );
    }
    let label = if p.suppress {
        "MCP suppress link"
    } else {
        "MCP restore link"
    };
    let committed = transaction(a, &d, label, || {
        link.component.set("SuppressLinkToFile", p.suppress)?;
        Ok(json!({"component":p.component,"suppress":p.suppress}))
    })?;
    let after = describe(&c, &link, true)?;
    ensure!(
        after["link_suppressed"] == p.suppress,
        "Inventor did not change the link state"
    );
    Ok(json!({"committed":committed,"before":before,"after":after,
        "geometry_version":c.text("ModelGeometryVersion")?}))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn conditions() {
        assert_eq!(condition(false, true, true), "active");
        assert_eq!(condition(true, true, true), "suppressed");
        assert_eq!(condition(true, false, true), "suppressed");
        assert_eq!(condition(false, false, true), "missing");
        assert_eq!(condition(false, true, false), "broken");
        assert_eq!(status_name(49668), "missing");
        assert_eq!(status_name(49666), "up_to_date");
        assert_eq!(status_name(1), "other");
    }
}
