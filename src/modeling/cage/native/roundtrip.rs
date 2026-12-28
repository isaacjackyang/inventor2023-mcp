//! A Freeform round trip always creates a new IPT. The private staging
//! file is never published. Only Inventor's own re-save can be exported.
use super::*;
use std::{
    fs,
    io::{Read, Write},
    path::Path,
};
use tsm::Grid;
request!(ReadCage {
    name:String, reference_hash:String,geometry_version:String,
    /// Omit to inspect the native TS0200 control mesh in the saved IPT.
    change:Option<CageChange>
});
request!(CageChange {
    /// Exact saved source hash from the current inspection.
    source_sha256:String,
    /// 1-based control locations. Weights must be strictly positive.
    edits: Vec<CageEdit>,
    /// To write a separate Inventor-resaved IPT, pass the review fingerprint.
    /// Omit for a memory-only preview. No writes to the active document.
    confirm_copy:Option<String>
});
request!(CageEdit {
    index:usize,
    point_mm:Option<P3>,
    weight:Option<f64>
});
fn point([x, y, z, w]: [f64; 4]) -> P3 {
    [x, y, z].map(|d| 10. * d / w)
}
fn payload(g: &Grid) -> Value {
    let rows = g
        .rows
        .iter()
        .enumerate()
        .map(|(i, &row)| json!({"index":i+1,"point_mm":point(row),"weight":row[3]}))
        .collect::<Vec<_>>();
    json!({"format":"TS0200","controls":rows,"control_count":rows.len(),"edges":g.edges,"faces":g.faces,"matching_records":g.locations,"cage_sha256":g.fingerprint})
}
fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-10 * (1. + a.abs().max(b.abs()))
}
fn equal(a: &Grid, b: &Grid) -> bool {
    a.faces == b.faces
        && a.edges == b.edges
        && a.rows.len() == b.rows.len()
        && a.rows
            .iter()
            .zip(&b.rows)
            .all(|(x, y)| x.iter().zip(y).all(|(&p, &q)| near(p, q)))
}
fn plan(g: &Grid, edits: &[CageEdit]) -> Result<BTreeMap<usize, [f64; 4]>> {
    ensure!(
        (1..=256).contains(&edits.len()),
        "Choose 1..256 cage controls"
    );
    let mut result = BTreeMap::new();
    for e in edits {
        ensure!((1..=g.rows.len()).contains(&e.index), "Unknown control");
        let old = g.rows[e.index - 1];
        let before = point(old);
        let [x, y, z] = e.point_mm.unwrap_or(before);
        coord([x, y, z])?;
        let w = e.weight.unwrap_or(old[3]);
        ensure!(
            (1e-4..=1e4).contains(&w) && (distance(before, [x, y, z]) > 1e-8 || !near(w, old[3])),
            "Invalid or unchanged cage control"
        );
        let value = [x * w / 10., y * w / 10., z * w / 10., w];
        ensure!(result.insert(e.index, value).is_none(), "Repeated control");
    }
    Ok(result)
}

fn bytes(path: &Path) -> Result<Vec<u8>> {
    let f = fs::File::open(path)?;
    let n = f.metadata()?.len();
    ensure!(
        (512..=134217728).contains(&n),
        "Expected saved IPT up to 128 MiB"
    );
    let mut buf = Vec::new();
    f.take(n + 1).read_to_end(&mut buf)?;
    ensure!(buf.len() as u64 == n, "IPT size changed");
    Ok(buf)
}
fn solid(c: &Obj) -> Result<f64> {
    let bodies = c.obj("SurfaceBodies")?;
    ensure!(bodies.int("Count")? == 1, "Expected one solid body");
    let b = bodies.item(1)?;
    ensure!(
        b.flag("IsSolid")?
            && bool::try_from(&b.call("IsEntityValid", vec![crate::com::missing(), 7.into()])?)?,
        "Invalid solid after native regeneration"
    );
    let v = b.precise_volume_cm3()? * 1000.;
    ensure!(v.is_finite() && v > 0., "Zero or invalid volume");
    Ok(v)
}
fn regenerate(f: &Obj) -> Result<()> {
    f.set("IsInEditMode", true)?;
    let opened = f.flag("IsInEditMode");
    f.set("IsInEditMode", false)?;
    ensure!(
        opened? && !f.flag("IsInEditMode")? && f.int("HealthStatus")? == 11778,
        "Freeform did not finish editing"
    );
    Ok(())
}

impl ReadCage {
    fn feature(&self, c: &Obj) -> Result<Obj> {
        let forms = c.obj("Features")?.obj("FreeformFeatures")?;
        ensure!(
            forms.int("Count")? == 1,
            "Exactly one native Freeform node is required"
        );
        let f = forms.item(1)?;
        ensure!(
            f.text("Name")? == self.name
                && identity(&f)? == self.reference_hash
                && !f.flag("IsInEditMode")?
                && !f.flag("Suppressed")?
                && f.int("HealthStatus")? == 11778,
            "Stale or unavailable native Freeform node"
        );
        Ok(f)
    }
    fn visit(&self, x: &Ctx<'_>, input: &Path, output: Option<&Path>) -> Result<f64> {
        let docs = x.a.obj("Documents")?;
        let path = input.to_str().context("Temporary path")?;
        let copy = typed(docs.make("Open", vec![path.into(), true.into()])?)?;
        ensure!(
            !copy.same(x.d)? && copy.text("FullFileName")?.eq_ignore_ascii_case(path),
            "Expected a private part"
        );
        let result = (|| -> Result<f64> {
            ensure!(
                active(x.a)?.same(&copy)? && kind(&copy)? == PART,
                "Private document must be active"
            );
            let c = copy.obj("ComponentDefinition")?;
            let f = self.feature(&c)?;
            let previous = solid(&c)?;
            ensure!(
                bool::try_from(&copy.call("Rebuild2", vec![false.into()])?)?,
                "Private rebuild failed"
            );
            regenerate(&f)?;
            self.feature(&c)?;
            let v = solid(&c)?;
            if let Some(out) = output {
                ensure!(
                    !out.try_exists()?
                        && active(x.a)?.same(&copy)?
                        && !copy.flag("RequiresUpdate")?,
                    "Cannot save unverified stage"
                );
                copy.call(
                    "SaveAs",
                    vec![out.to_str().context("Temporary path")?.into(), true.into()],
                )?;
            } else {
                ensure!(
                    (v - previous).abs() < 1e-6 * v.max(1.),
                    "Native edit failed the reopening check"
                );
            }
            Ok(v)
        })();
        copy.call("Close", vec![true.into()])?;
        if !active(x.a)?.same(x.d)? {
            x.d.call("Activate", vec![])?;
        }
        result
    }
    pub(super) fn run(&self, x: &Ctx<'_>) -> Result<Value> {
        let verify = || -> Result<()> {
            ensure!(
                active(x.a)?.same(x.d)?
                    && parameters::watch_idle(x)?
                    && !x.d.flag("Dirty")?
                    && !x.d.flag("RequiresUpdate")?
                    && x.d.obj("ReferencedDocuments")?.int("Count")? == 0
                    && x.d.obj("ReferencingDocuments")?.int("Count")? == 0
                    && x.c.obj("ModelStates")?.int("Count")? == 1
                    && x.c.text("ModelGeometryVersion")? == self.geometry_version,
                "Use a saved independent, idle, single-state IPT with the current geometry version"
            );
            self.feature(x.c)?;
            Ok(())
        };
        verify()?;
        let file = local(&x.d.text("FullFileName")?, &["ipt"])?;
        let path = Path::new(&file);
        let mut raw = bytes(path)?;
        let hash = references::hash(&raw);
        let grid = tsm::process(&mut raw, &BTreeMap::new())?;
        let mut reply = json!({"name":self.name,"reference_hash":self.reference_hash,"source_sha256":hash,"geometry_version":self.geometry_version,
            "before":payload(&grid),"committed":false,"saved":false,"scope":"Native TS0200 cage in one standalone IPT. Position is dehomogenized, in mm in the local Form frame. An export regenerates a separate copy and never saves the source."});
        let Some(edit) = &self.change else {
            return Ok(reply);
        };
        ensure!(hash == edit.source_sha256, "Source IPT changed");
        let updates = plan(&grid, &edit.edits)?;
        tsm::process(&mut raw, &updates)?;
        let target_grid = tsm::process(&mut raw, &BTreeMap::new())?;
        ensure!(
            grid.rows.len() == target_grid.rows.len()
                && grid
                    .rows
                    .iter()
                    .enumerate()
                    .all(|(i, p)| updates.get(&(i + 1)).unwrap_or(p) == &target_grid.rows[i]),
            "Cage values failed serialization"
        );
        let fingerprint = references::hash(&serde_json::to_vec(&(
            &hash,
            &self.reference_hash,
            &self.geometry_version,
            &target_grid.fingerprint,
        ))?);
        reply["preview"] = payload(&target_grid);
        reply["fingerprint"] = json!(fingerprint);
        let Some(confirm) = &edit.confirm_copy else {
            return Ok(reply);
        };
        ensure!(
            confirm == &fingerprint,
            "Review this exact cage change before saving a new IPT"
        );
        let old_volume = solid(x.c)?;
        let count = x.a.obj("Documents")?.int("Count")?;
        let temp = tempfile::Builder::new().prefix("form-check-").tempdir()?;
        let scratch = temp.path().join("Working.ipt");
        let checked = temp.path().join("Regenerated.ipt");
        fs::File::create_new(&scratch)?.write_all(&raw)?;
        verify()?;
        let trial = self.visit(x, &scratch, Some(&checked))?;
        let mut saved = bytes(&checked)?;
        let updated = tsm::process(&mut saved, &BTreeMap::new())?;
        ensure!(
            equal(&target_grid, &updated),
            "Inventor changed the requested native cage"
        );
        let reopened = self.visit(x, &checked, None)?;
        ensure!(
            (trial - reopened).abs() <= 1e-6 * trial.max(1.) && bytes(&checked)? == saved,
            "Reopened shape or payload changed"
        );
        verify()?;
        ensure!(
            x.a.obj("Documents")?.int("Count")? == count && references::hash(&bytes(path)?) == hash,
            "Source or document list changed during export"
        );
        let dir = tempfile::Builder::new()
            .prefix("form-")
            .tempdir_in(output_dir()?)?;
        let dest = dir.path().join("Freeform.ipt");
        fs::File::create_new(&dest)?.write_all(&saved)?;
        ensure!(bytes(&dest)? == saved, "Output verification failed");
        let _ = dir.keep();
        reply["copy"] = json!({"path":dest,"sha256":references::hash(&saved),"cage":payload(&updated),
            "original_volume_mm3":old_volume,"volume_mm3":reopened,"editable_after_reopen":true,"health":11778});
        reply["source_unchanged"] = json!(true);
        reply["saved_copy"] = json!(true);
        Ok(reply)
    }
}
