//! Observe Inventor's native feature identities, and provide an explicit,
//! identity-guarded hand-off to the native Freeform editor.
use super::*;
request!(NativeForms {
    document_id:String,
    /// Optional state transition of a single named native Freeform.
    edit:Option<NativeFormEdit>
});
request!(NativeFormEdit {
    name: String,
    reference_hash: String,
    geometry_version: String,
    /// true enters Inventor's native editor, false finishes the current edit.
    enter: bool
});
fn identity(f: &Obj) -> Result<String> {
    let bytes = f.read_key(0)?;
    ensure!(!bytes.is_empty(), "Native reference missing");
    Ok(references::hash(&bytes))
}
fn list(c: &Obj, group: &str, forms: bool) -> Result<Vec<Value>> {
    let features = c.obj("Features")?.obj(group)?;
    let n = features.int("Count")?;
    ensure!((0..=256).contains(&n), "Over 256 specialized features");
    (1..=n)
        .map(|i| {
            let f = features.item(i)?;
            let suppressed = f.flag("Suppressed")?;
            let mut item = json!({"index":i,"name":f.text("Name")?,"reference_hash":identity(&f)?,
            "health":f.int("HealthStatus")?,"suppressed":suppressed});
            if forms {
                item["in_edit_mode"] = json!(f.flag("IsInEditMode")?);
            }
            if !suppressed {
                item["remaining_faces"] = json!(f.obj("Faces")?.int("Count")?);
            }
            Ok(item)
        })
        .collect()
}
pub fn native_forms(a: &Obj, p: NativeForms) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    if let Some(e) = p.edit {
        check::label(&e.name)?;
        let f = c
            .obj("Features")?
            .obj("FreeformFeatures")?
            .item(e.name.as_str())?;
        ensure!(
            f.text("Name")? == e.name
                && identity(&f)? == e.reference_hash
                && c.text("ModelGeometryVersion")? == e.geometry_version,
            "Stale native feature"
        );
        ensure!(
            !f.flag("Suppressed")? && f.flag("IsInEditMode")? != e.enter,
            "Suppressed or already in requested mode"
        );
        if e.enter {
            ensure!(
                crate::modeling::parameters::watch_idle(&Ctx { a, d: &d, c: &c })?
                    && f.int("HealthStatus")? == 11778,
                "Use a healthy feature and an idle part"
            );
        }
        f.set("IsInEditMode", e.enter)?;
        ensure!(
            id(&active(a)?)? == p.document_id
                && f.flag("IsInEditMode")? == e.enter
                && identity(&f)? == e.reference_hash,
            "Native mode transition unconfirmed. Inspect Inventor before proceeding"
        );
        return Ok(
            json!({"in_edit_mode":e.enter,"name":e.name,"reference_hash":e.reference_hash,
        "geometry_version":c.text("ModelGeometryVersion")?,"saved":false}),
        );
    }
    Ok(json!({"geometry_version":c.text("ModelGeometryVersion")?,
            "freeforms":list(&c,"FreeformFeatures",true)?,
            "rule_fillets":list(&c,"RuleFilletFeatures",false)?,
            "scope":"Native feature identities and edit mode only. This API does not expose T-spline cage coordinates."}))
}
