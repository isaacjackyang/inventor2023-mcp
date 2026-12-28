//! Bind an inserted feature to a freshly read, detached IDE definition.
//! Keep the canonical pathname private. Only its hash enters a review.
use super::*;
use crate::modeling::automation::inputs;
use std::collections::BTreeSet;

const DIMENSION: i32 = 83943936;
const SKETCH_PLANE: i32 = 83944704;

fn source_path(p: &RebindIFeature, descriptor: &Obj) -> Result<String> {
    let requested = local(&p.path, &["ide"])?;
    let recorded = local(&descriptor.text("LastKnownSourceFileName")?, &["ide"])?;
    ensure!(
        recorded.eq_ignore_ascii_case(&requested),
        "iFeature source does not match its template descriptor"
    );
    Ok(recorded)
}

fn select_row(p: &RebindIFeature, placed: &Obj, detached: &Obj) -> Result<Option<(i32, String)>> {
    let table = placed.flag("IsTableDriven")?;
    ensure!(
        table == detached.flag("IsTableDriven")?,
        "iFeature table status changed"
    );
    if !table {
        ensure!(
            p.row.is_none() && p.expected_member.is_none(),
            "IDE has no table"
        );
        return Ok(None);
    }
    // Select the live row on the detached copy only. Never default to row 1.
    let active = placed.obj("ActiveTableRow")?;
    let index = active.int("Index")?;
    let member = active.text("MemberName")?;
    ensure!(
        !member.trim().is_empty()
            && p.row.is_none_or(|n| n == index)
            && p.expected_member.as_ref().is_none_or(|s| s == &member),
        "Placed iFeature row or member changed"
    );
    inputs::row(detached, index, Some(&member))?;
    ensure!(
        detached.obj("ActiveTableRow")?.text("MemberName")? == member,
        "Detached iFeature row readback mismatch"
    );
    Ok(Some((index, member)))
}

fn parameter_name(actual: &str, original: &str) -> bool {
    !original.is_empty() && (actual == original || actual.rsplit(':').next() == Some(original))
}

fn driver_keys(feature: &Obj) -> Result<BTreeSet<String>> {
    let params = feature.obj("Parameters")?;
    let n = params.int("Count")?;
    ensure!(
        (0..=2048).contains(&n),
        "Unexpected iFeature parameter count"
    );
    let mut ids = BTreeSet::new();
    for i in 1..=n {
        ensure!(
            ids.insert(key(&params.item(i)?)?),
            "Repeated iFeature parameter key"
        );
    }
    Ok(ids)
}

pub(super) fn inspect(x: &Ctx<'_>, p: &RebindIFeature, feature: &Obj) -> Result<Value> {
    ensure!(
        feature.int("Type")? == 83998208,
        "Expected an existing iFeature"
    );
    let descriptor = feature.obj("iFeatureTemplateDescriptor")?;
    let template_identity = descriptor.text("InternalName")?;
    // The descriptor ID is not the IDE document's InternalName.
    ensure!(
        !template_identity.trim().is_empty(),
        "Missing iFeature template identity"
    );
    let path = source_path(p, &descriptor)?;
    let digest = inputs::digest(&path)?;
    ensure!(digest.eq_ignore_ascii_case(&p.sha256), "IDE hash mismatch");
    let placed = feature.obj("iFeatureDefinition")?;
    let detached = x
        .features()?
        .obj("iFeatures")?
        .make("CreateiFeatureDefinition", vec![path.as_str().into()])?;
    ensure!(
        !detached.flag("IsPunchTool")? && !placed.flag("IsPunchTool")?,
        "Sheet metal punches cannot be rebound as part iFeatures"
    );
    let table = select_row(p, &placed, &detached)?;
    let current = placed.obj("iFeatureInputs")?;
    let original = detached.obj("iFeatureInputs")?;
    let n = current.int("Count")?;
    ensure!(
        (1..=512).contains(&n) && n == original.int("Count")?,
        "Unexpected or changed iFeature input count"
    );

    let drivers = driver_keys(feature)?;
    let models = x.c.obj("Parameters")?.obj("ModelParameters")?;
    let mut used = BTreeSet::new();
    let mut plane = None;
    let mut dimensions = vec![];
    for index in 1..=n {
        let live = current.item(index)?;
        let source = original.item(index)?;
        let kind = source.int("Type")?;
        let name = source.text("Name")?;
        let prompt = source.text("Prompt")?;
        let placed_name = live.text("Name")?;
        ensure!(
            kind == live.int("Type")?
                && prompt == live.text("Prompt")?
                && (name == placed_name
                    || (kind == DIMENSION && parameter_name(&placed_name, &name))),
            "IDE input {index} does not match the placed definition"
        );
        match kind {
            SKETCH_PLANE => {
                ensure!(
                    plane.is_none(),
                    "Cannot rebind multiple iFeature sketch planes"
                );
                let mask = source.int("EntityType")?;
                ensure!(
                    mask == live.int("EntityType")?,
                    "iFeature plane input type changed"
                );
                // Use the same native acceptance mask as a new placement.
                let target = match &p.support {
                    Boundary::Plane { .. } => 8192,
                    Boundary::Face { .. } => 4096 | 16384,
                };
                ensure!(
                    mask == 0 || mask & target != 0,
                    "IDE sketch input does not accept the requested support"
                );
                plane = Some(json!({"index":index,"name":name,"prompt":prompt,
                    "type":kind,"entity_type":mask}));
            }
            DIMENSION => {
                // Only live inputs expose Parameter. Only detached inputs expose
                // the original constraints. Match both by position and native key.
                let parameter = live
                    .interface(Dispatch::FeatureParameterInput)?
                    .obj("Parameter")?;
                let actual_name = parameter.text("Name")?;
                let id = key(&parameter)?;
                ensure!(
                    parameter_name(&actual_name, &name)
                        && drivers.contains(&id)
                        && used.insert(id.clone()),
                    "Missing, foreign or repeated iFeature parameter at input {index}"
                );
                let actual = models.item(actual_name.as_str())?;
                ensure!(
                    key(&actual)? == id,
                    "Model parameter identity mismatch at input {index}"
                );
                let dim = source.interface(Dispatch::FeatureParameterInput)?;
                let limits = inputs::check_placed_limit(x.d, &dim, &actual)
                    .with_context(|| format!("Check placed iFeature input {index}"))?;
                dimensions.push(json!({
                    "index":index,"type":kind,"name":name,"prompt":prompt,
                    "parameter":actual_name,"parameter_key":id,
                    "units":actual.text("Units")?,"expression":actual.text("Expression")?,
                    "value_db":actual.number("Value")?,
                    "default_expression":dim.text("DefaultExpression")?,"limits":limits
                }));
            }
            _ => bail!("Unsupported iFeature input {index} ({kind}) for plane rebinding"),
        }
    }
    let plane = plane.context("No sketch plane in the iFeature definition")?;
    ensure!(
        source_path(p, &descriptor)? == path && inputs::digest(&path)? == digest,
        "IDE changed during source review"
    );
    Ok(json!({
        "template_identity":template_identity,
        "source_path_sha256":references::hash(path.to_ascii_lowercase().as_bytes()),
        "sha256":digest,"row":table.as_ref().map(|r|r.0),
        "member":table.as_ref().map(|r|&r.1),
        "plane":plane,"dimensions":dimensions,"driver_keys":drivers
    }))
}

#[cfg(test)]
mod tests {
    use super::parameter_name;
    #[test]
    fn matches_only_the_complete_parameter_suffix() {
        assert!(parameter_name("iFeature1:1:d1", "d1"));
        assert!(parameter_name("Renamed:2:d1", "d1"));
        assert!(parameter_name("d0", "d0"));
        assert!(!parameter_name("iFeature1:1:d10", "d1"));
        assert!(!parameter_name("iFeature1:1:otherd1", "d1"));
        assert!(!parameter_name("iFeature1:1:", ""));
    }
}
