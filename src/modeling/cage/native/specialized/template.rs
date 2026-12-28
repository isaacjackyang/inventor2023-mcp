//! Generate a new unsaved IPT from a reviewed native plastic part.
//! Inventor 2023 exposes no Add method on the five plastic collections.
//! Documents.Add with an IPT template preserves the original feature types.
use super::*;
use crate::modeling::isolation::files;

request!(PlasticTemplate {
    /// Return the family inventory first. Do not reuse a fingerprint after changing the part.
    expected_fingerprint:String,
    /// Must be true. The complete open part, including properties and unrelated features, becomes the template.
    copy_entire_part:bool,
    /// SHA-256 returned by the preview. Required with commit=true.
    template_sha256:Option<String>,
    /// Preview reports what will be copied. Commit makes a new visible, unsaved part.
    #[serde(default)]
    commit:bool
});

fn describe(ctx: &Ctx<'_>, family: Family) -> Result<Value> {
    ensure!(
        !ctx.d.flag("RequiresUpdate")?
            && ctx.c.obj("ModelStates")?.int("Count")? == 1
            && ctx.d.obj("AllReferencedDocuments")?.int("Count")? == 0
            && (ctx.d.text("FullFileName")?.is_empty()
                || ctx
                    .d
                    .obj("File")?
                    .obj("ReferencedFileDescriptors")?
                    .int("Count")?
                    == 0),
        "Require an up-to-date, single-state IPT without file dependencies"
    );
    let c = ctx.features()?.obj(family.collection())?;
    let n = c.int("Count")?;
    ensure!(
        (1..=64).contains(&n),
        "Expected 1..64 native nodes of this plastic family"
    );
    let mut rows = Vec::new();
    for i in 1..=n {
        let f = c.item(i)?;
        ensure!(
            !f.flag("Suppressed")? && f.int("HealthStatus")? == 11778,
            "Finish editing all plastic features and resolve their errors first"
        );
        let params = rule::parameters(&f)?;
        // Reference keys belong to their own file. Compare parameter identity
        // by native name and verified expression, then issue the new keys.
        let values = params
            .iter()
            .map(|p| {
                json!([
                    p["name"],
                    p["expression"],
                    p["units"],
                    p["parameter_type"],
                    p["value_db"],
                    p["model_value_db"],
                    p["driven_by_count"],
                    p["dependents_count"]
                ])
            })
            .collect::<Vec<_>>();
        rows.push(json!({"name":f.text("Name")?, "type": f.int("Type")?,
            "faces":f.obj("Faces")?.int("Count")?,"parameters":values}));
    }
    Ok(
        json!({"kind":family,"features":rows, "total_features":ctx.features()?.int("Count")?,
        "body_count":ctx.c.obj("SurfaceBodies")?.int("Count")?}),
    )
}

impl PlasticTemplate {
    pub(super) fn run(&self, x: &Ctx<'_>, spec: &Specialized, state: &Value) -> Result<Value> {
        ensure!(
            spec.kind != Family::Freeform
                && self.copy_entire_part
                && state["fingerprint"] == self.expected_fingerprint,
            "Request a fresh plastic inventory and confirm the entire template part"
        );
        let docs = x.a.obj("Documents")?;
        let original = docs.int("Count")?;
        let tm = x.a.obj("TransactionManager")?;
        let path = files::path(x.d, "ipt")?;
        let sha = files::digest(&path)?;
        let saved = || -> Result<()> {
            ensure!(
                !x.d.flag("Dirty")?
                    && !x.d.flag("RequiresUpdate")?
                    && files::path(x.d, "ipt")? == path
                    && files::digest(&path)? == sha
                    && spec.inventory(x)? == *state,
                "Source template changed"
            );
            Ok(())
        };
        saved()?;
        let summary = describe(x, spec.kind)?;
        let mut response = json!({"template_sha256":sha,"source":state,"review":summary,
            "committed":false,"saved":false,
            "scope":"Create a new IPT with the entire saved part as its template, including properties. No insertion into an existing part, no automatic save. Inspect the new inventory before editing."});
        if !self.commit {
            saved()?;
            return Ok(response);
        }
        ensure!(
            self.template_sha256.as_ref() == Some(&sha)
                && x.a.flag("Visible")?
                && x.d.obj("SelectSet")?.int("Count")? == 0
                && tm.pending_transaction()?.is_none()
                && parameters::watch_idle(x)?
                && docs.int("Count")? == original
                && active(x.a)?.same(x.d)?,
            "Require a matching template digest, an idle active source and empty selection"
        );
        saved()?;
        // Documents.Add may reject a template whose path is already
        // open in the same session. Stage the reviewed bytes under a new
        // name. No dependencies are allowed on this template.
        let staging = tempfile::tempdir()?;
        let template = staging.path().join("PlasticTemplate.ipt");
        std::fs::copy(&path, &template)?;
        ensure!(
            files::digest(&template)? == sha,
            "Template changed while staging"
        );
        let created = crate::cad::typed(docs.make(
            "Add",
            vec![PART.into(), files::text(&template)?.into(), true.into()],
        )?)?;
        // Do not accept ownership of an existing document, even on a
        // redirected template. Never save or close the source here.
        ensure!(
            docs.int("Count")? == original + 1
                && !created.same(x.d)?
                && created.text("FullFileName")?.is_empty()
                && created.text("InternalName")? != x.d.text("InternalName")?
                && crate::cad::kind(&created)? == PART,
            "Unexpected document identity after template creation. Inspect open documents"
        );
        let checked = (|| -> Result<Value> {
            let c = created.obj("ComponentDefinition")?;
            let dest = Ctx {
                a: x.a,
                d: &created,
                c: &c,
            };
            ensure!(
                active(x.a)?.same(&created)?
                    && created.flag("IsModifiable")?
                    && describe(&dest, spec.kind)? == summary,
                "The new part differs from the reviewed template"
            );
            let fresh = spec.inventory(&dest)?;
            saved()?;
            response["document_id"] = json!(id(&created)?);
            response["inventory"] = fresh;
            response["committed"] = json!(true);
            response["source_unchanged"] = json!(true);
            Ok(response)
        })();
        if checked.is_err()
            && created.text("FullFileName")?.is_empty()
            && !created.flag("Dirty")?
            && active(x.a)?.same(&created)?
        {
            created.call("Close", vec![true.into()])?;
        }
        checked
    }
}
