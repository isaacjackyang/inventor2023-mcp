//! Observe Inventor's native feature identities, and provide an explicit,
//! identity-guarded hand-off to the native Freeform editor.
use super::*;
mod editor;
mod patch;
mod preview;
mod roundtrip;
mod rule;
mod specialized;
mod tsm;
request!(NativeForms {
    document_id:String,
    /// Inventory, inspect or interactively create an Inventor plastic or Freeform node. Exclusive with all other actions.
    specialized:Option<specialized::Specialized>,
    /// Inspect the persisted native T-spline control mesh, preview edits or publish a regenerated editable copy. Never overwrites the source IPT.
    cage:Option<roundtrip::ReadCage>,
    /// Explicit handoff to Inventor's Rule Fillet dialog for manual selection. Exclusive with all other requests.
    begin_rule_fillet:Option<BeginNativeRule>,
    /// Optional state transition of a single named native Freeform.
    edit:Option<NativeFormEdit>,
    /// Inspect one solid or work surface face. Optionally create an independent sheet from its edited support.
    output_face:Option<OutputFace>,
    /// Inspect a named native Rule Fillet or Fillet, with an optional guarded resize. Exclusive with edit and output_face.
    rule_inspection:Option<rule::RuleInspection>
});
request!(BeginNativeRule {
    /// From the current native_forms inventory.
    geometry_version: String,
    /// Number of entries in rule_fillets in that same inventory.
    expected_rule_count: usize,
    /// Must be true. Opens a foreground Inventor command. No feature is committed by this request.
    interactive: bool
});
request!(OutputFace {
    body:i32,face:i32,
    /// To read an independent sheet, give its 1-based WorkSurfaces index and body within it.
    work_surface:Option<i32>,
    /// Build an independent untrimmed sheet from preview. Requires creator_hash. Default trial on a private copy.
    sheet:Option<patch::Sheet>,
    /// From the current native_forms inventory.
    geometry_version:String,
    /// If set, require an exact match to the creating feature.
    creator_hash:Option<String>,
    /// Preview rational point and weight edits on an open B-spline carrier.
    preview:Option<preview::CarrierPreview>
});
request!(NativeFormEdit {
    name: String,
    reference_hash: String,
    geometry_version: String,
    /// true enters Inventor's native editor, false finishes the current edit.
    enter: bool,
    /// With enter=true on an already active editor, request one interactive command. No preselection.
    interactive_command:Option<FormTool>,
    /// With enter=true, only read the already active editor and exposed selection. Never changes modes.
    #[serde(default)]
    inspect_active:bool
});
#[derive(Deserialize, serde::Serialize, JsonSchema, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum FormTool {
    EditForm,
    Flatten,
    Subdivide,
    AlignForm,
    InsertPoint,
    Match,
    EditMatch,
    ToggleRenderMode,
}
impl FormTool {
    fn name(self) -> &'static str {
        match self {
            Self::EditForm => "TSplineEditFormCmd",
            Self::Flatten => "TSplineFlattenCmd",
            Self::Subdivide => "TSplineSubdivideCmd",
            Self::AlignForm => "TSplineAlignFormCmd",
            Self::InsertPoint => "TSplineInsertPointCmd",
            Self::Match => "TSplineMatchCmd",
            Self::EditMatch => "TSplineEditMatchCmd",
            Self::ToggleRenderMode => "TSplineToggleRenderModeCmd",
        }
    }
}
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

fn output_face(c: &Obj, q: &OutputFace) -> Result<Value> {
    index(q.body)?;
    index(q.face)?;
    ensure!(
        c.text("ModelGeometryVersion")? == q.geometry_version,
        "Stale output geometry"
    );
    let source = BodyRef {
        work_surface: q.work_surface,
        body: q.body,
    };
    source.validate()?;
    let body = source.get(c)?;
    let face = body.obj("Faces")?.item(q.face)?;
    let creator = face.obj("CreatedByFeature").ok();
    let hash = creator.as_ref().and_then(|obj| identity(obj).ok());
    if let Some(expected) = &q.creator_hash {
        ensure!(
            hash.as_ref() == Some(expected),
            "Output face creator changed or unavailable"
        );
    }
    let kind = face.int("SurfaceType")?;
    let mut result = json!({"body":q.body,"face":q.face,"geometry_version":q.geometry_version,
       "creator_hash":hash,"surface":inspect::surface(kind),"edge_loops":face.obj("EdgeLoops")?.int("Count")?,
       "point_mm":xyz(&face.obj("PointOnFace")?)?,"inverted":face.flag("IsParamReversed")?,
       "scope":"Read-only B-rep carrier of a resulting face, before trims. Fitted carriers can differ from the procedural evaluator. No native T-spline cage, knots or weight writes."});
    if q.work_surface.is_some() {
        result["work_surface"] = json!(q.work_surface);
    }
    ensure!(
        kind == 5897 || q.preview.is_none(),
        "Preview needs a B-spline face"
    );
    if kind == 5897 {
        let (net, closed) = face.obj("Geometry")?.exchange_surface()?;
        ensure!(
            net.weights.len() <= 4096,
            "Select a surface with at most 4096 poles"
        );
        ensure!(
            net.weights.iter().all(|w| w.is_finite() && *w > 0.)
                && net
                    .knots
                    .iter()
                    .all(|k| k.iter().all(|v| v.is_finite()) && k.windows(2).all(|p| p[0] <= p[1])),
            "Invalid native weights or knot sequence"
        );
        let poles = net
            .points_cm
            .as_chunks::<3>()
            .0
            .iter()
            .map(|p| p.map(|v| v * 10.))
            .collect::<Vec<_>>();
        ensure!(
            poles.iter().flatten().all(|v| v.is_finite()),
            "Invalid native pole"
        );
        let surface = json!({"order":net.order,"dimensions":net.dims,"closed":closed,
           "knots":net.knots,"weights":net.weights,"poles_mm":poles,"ordering":"u * dimensions[1] + v (zero-based)"});
        let digest = references::hash(&serde_json::to_vec(&surface)?);
        result["carrier_sha256"] = json!(digest);
        result["carrier"] = surface;
    } else if matches!(kind, 5891 | 5896) {
        let r = face.obj("Geometry")?.number("Radius")? * 10.;
        ensure!(r.is_finite() && r > 0., "Invalid native radius");
        result["radius_mm"] = json!(r);
    }
    ensure!(
        c.text("ModelGeometryVersion")? == q.geometry_version,
        "Geometry changed during inspection"
    );
    Ok(result)
}
pub fn native_forms(a: &Obj, p: NativeForms) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    if let Some(cage) = p.cage {
        ensure!(
            p.specialized.is_none()
                && p.edit.is_none()
                && p.output_face.is_none()
                && p.rule_inspection.is_none()
                && p.begin_rule_fillet.is_none(),
            "Use cage separately"
        );
        return cage.run(&Ctx { a, d: &d, c: &c });
    }
    if let Some(action) = p.specialized {
        ensure!(
            p.edit.is_none()
                && p.output_face.is_none()
                && p.rule_inspection.is_none()
                && p.begin_rule_fillet.is_none(),
            "Request only the specialized action"
        );
        return action.execute(&Ctx { a, d: &d, c: &c });
    }
    if let Some(start) = p.begin_rule_fillet {
        ensure!(
            p.edit.is_none()
                && p.output_face.is_none()
                && p.rule_inspection.is_none()
                && start.interactive,
            "Request only an interactive Rule Fillet handoff"
        );
        let ctx = Ctx { a, d: &d, c: &c };
        ensure!(
            a.flag("Visible")?
                && !a.flag("SilentOperation")?
                && parameters::watch_idle(&ctx)?
                && d.obj("SelectSet")?.int("Count")? == 0,
            "Use a visible idle part with no current selection"
        );
        let name = "PlasticFeaturesRuleFilletCmd";
        let manager = a.obj("CommandManager")?;
        let cmd = manager.obj("ControlDefinitions")?.item(name)?;
        ensure!(
            cmd.text("InternalName")? == name && cmd.flag("Enabled")?,
            "Native Rule Fillet is unavailable"
        );
        let rules = list(&c, "RuleFilletFeatures", false)?;
        ensure!(
            rules.len() == start.expected_rule_count
                && c.text("ModelGeometryVersion")? == start.geometry_version
                && id(&active(a)?)? == p.document_id,
            "Part or rule inventory changed"
        );
        // Execute asynchronously so the STA remains available while the
        // user defines source faces, selection conditions and exclusions.
        cmd.call("Execute2", vec![false.into()])?;
        return Ok(
            json!({"command":name,"requested":true,"committed":false,"saved":false,
                         "before":rules,"geometry_version":start.geometry_version,
                         "scope":"Finish or cancel the native dialog in Inventor. Refresh document_id and native_forms afterwards. Verify the new rule identity, faces and parameters before further edits."}),
        );
    }
    if let Some(q) = p.rule_inspection {
        ensure!(
            p.edit.is_none() && p.output_face.is_none(),
            "Choose only one of rule_inspection, output_face and edit"
        );
        return rule::audit(a, &d, &c, q);
    }
    if let Some(mut q) = p.output_face {
        ensure!(
            p.edit.is_none(),
            "Do not enter or finish an edit during inspection"
        );
        ensure!(
            q.sheet.is_none() || q.preview.is_some(),
            "A sheet requires a carrier preview"
        );
        let mut result = output_face(&c, &q)?;
        if let Some(change) = q.preview.take() {
            let carrier = &result["carrier"];
            let knots = serde_json::from_value(carrier["knots"].clone())?;
            let mut net = preview::Net {
                order: serde_json::from_value(carrier["order"].clone())?,
                dims: serde_json::from_value(carrier["dimensions"].clone())?,
                closed: serde_json::from_value(carrier["closed"].clone())?,
                poles: serde_json::from_value(carrier["poles_mm"].clone())?,
                weights: serde_json::from_value(carrier["weights"].clone())?,
                knots: &knots,
            };
            let digest = result["carrier_sha256"]
                .as_str()
                .context("Missing carrier")?;
            result["preview"] = net.preview(change, digest)?;
            if let Some(spec) = q.sheet.take() {
                result["sheet"] = spec.execute(&Ctx { a, d: &d, c: &c }, &q, &result, &net)?;
                result["scope"] = json!(
                    "Input carrier and edits are reported in the original coordinate system. See sheet for the separate output and commit status."
                );
            }
        }
        return Ok(result);
    }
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
        if e.inspect_active {
            ensure!(
                e.enter && e.interactive_command.is_none(),
                "Inspect the editor separately without changing it"
            );
            return editor::inspect(&Ctx { a, d: &d, c: &c }, &e, &f);
        }
        if let Some(tool) = e.interactive_command {
            let manager = a.obj("CommandManager")?;
            let name = tool.name();
            let command = manager.obj("ControlDefinitions")?.item(name)?;
            ensure!(
                e.enter
                    && !f.flag("Suppressed")?
                    && f.flag("IsInEditMode")?
                    && a.flag("Visible")?
                    && !a.flag("SilentOperation")?
                    && manager.text("ActiveCommand")? == d.text("DefaultCommand")?
                    && d.obj("SelectSet")?.int("Count")? == 0
                    && command.text("InternalName")? == name
                    && command.flag("Enabled")?
                    && active(a)?.same(&d)?
                    && c.text("ModelGeometryVersion")? == e.geometry_version,
                "Open this exact Freeform editor first, finish pending commands and clear the selection"
            );
            command.call("Execute2", vec![false.into()])?;
            return Ok(
                json!({"requested":true,"command":name,"reference_hash":e.reference_hash,
               "committed":false,"saved":false,"scope":"Complete or cancel in Inventor, finish the editor and take fresh output samples."}),
            );
        }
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
            "scope":"Native feature identities and edit mode. Use cage with the current identity for TS0200 inspection in a saved standalone IPT."}))
}

// Closing a visible trial part can discard the original part's undo history.
// Use a saved snapshot, roll back both the edit and the document-open
// transaction, and check the original history before any actual edit.
pub(in crate::modeling) fn verified_trial(
    x: &Ctx<'_>,
    label: &str,
    commit: bool,
    apply: impl Fn(&Ctx<'_>) -> Result<Value>,
) -> Result<Value> {
    use crate::modeling::isolation::{History, isolated};
    let tm = x.a.obj("TransactionManager")?;
    ensure!(
        parameters::watch_idle(x)?
            && active(x.a)?.same(x.d)?
            && !x.d.flag("Dirty")?
            && !x.d.text("FullFileName")?.is_empty()
            && x.d.obj("ReferencedDocuments")?.int("Count")? == 0
            && x.d.obj("ReferencingDocuments")?.int("Count")? == 0
            && x.c.obj("ModelStates")?.int("Count")? == 1,
        "Save the independent single-state IPT and finish any pending edits before this operation"
    );
    let history = History::read(&tm)?;
    let trial = isolated(x.a, &tm, x.d, |d, c| {
        let tx = tm.make("StartTransaction", vec![d.as_arg(), label.into()])?;
        let result = apply(&Ctx { a: x.a, d, c });
        tx.call("Abort", vec![])
            .context("Could not roll back scratch feature edit")?;
        result
    });
    ensure!(
        parameters::watch_idle(x)? && active(x.a)?.same(x.d)? && History::read(&tm)? == history,
        "Source document or undo/redo history changed during preview"
    );
    let result = trial?;
    if commit {
        transaction(x.a, x.d, label, || apply(x))
    } else {
        Ok(
            json!({"isolated_copy":true,"source_unchanged":true,"committed":false,
                    "history_verified":true,"result":result}),
        )
    }
}
