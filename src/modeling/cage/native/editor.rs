//! Observe the actual editor without assuming that a selected handle
//! corresponds to a B-rep vertex or that private weights are readable.
use super::*;

pub(super) fn inspect(ctx: &Ctx<'_>, e: &NativeFormEdit, feature: &Obj) -> Result<Value> {
    let mgr = ctx.a.obj("CommandManager")?;
    let defs = mgr.obj("ControlDefinitions")?;
    let selected = ctx.d.obj("SelectSet")?;
    let n = selected.int("Count")?;
    let command = mgr.text("ActiveCommand")?;
    let check = || -> Result<()> {
        ensure!(
            feature.flag("IsInEditMode")?
                && !feature.flag("Suppressed")?
                && identity(feature)? == e.reference_hash
                && ctx.c.text("ModelGeometryVersion")? == e.geometry_version
                && active(ctx.a)?.same(ctx.d)?
                && mgr.text("ActiveCommand")? == command
                && selected.int("Count")? == n,
            "Freeform editor changed during inspection"
        );
        Ok(())
    };
    check()?;
    ensure!((0..=128).contains(&n), "Limit public selections to 128");
    let mut items = Vec::new();
    for index in 1..=n {
        let mut row = json!({"index":index});
        if let Ok(obj) = selected.item(index) {
            row["type"] = json!(obj.int("Type").ok());
            if let Ok(p) = obj.obj("Point").and_then(|q| xyz(&q))
                && coord(p).is_ok()
            {
                row["point_mm"] = json!(p);
            }
        }
        items.push(row);
    }
    let mut tools = Vec::new();
    let foreground = ctx.a.flag("Visible")?
        && !ctx.a.flag("SilentOperation")?
        && command == ctx.d.text("DefaultCommand")?
        && n == 0;
    for tool in [
        FormTool::EditForm,
        FormTool::Flatten,
        FormTool::Subdivide,
        FormTool::AlignForm,
        FormTool::InsertPoint,
        FormTool::Match,
        FormTool::EditMatch,
        FormTool::ToggleRenderMode,
    ] {
        let name = tool.name();
        let enabled = defs
            .item(name)
            .and_then(|d| Ok(d.text("InternalName")? == name && d.flag("Enabled")?))
            .unwrap_or(false);
        tools.push(json!({"tool":tool,"command":name,"enabled":enabled,"can_request":foreground && enabled}));
    }
    check()?;
    Ok(
        json!({"name":e.name,"reference_hash":e.reference_hash,"geometry_version":e.geometry_version,"in_edit_mode":true,
        "active_command":command,"tools":tools,"public_selection_count":n,"public_selection":items,"committed":false,"saved":false,
        "scope":"Only Inventor SelectSet objects are observable. A private T-spline selection may not be represented. Coordinates are public object positions, not verified cage points."}),
    )
}
