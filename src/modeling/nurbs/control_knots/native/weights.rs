//! Exact native spline weights. Only publish an Inventor-generated copy
//! after the target spline, constraints and references survive two opens.
use super::*;
use crate::com::SplineData;
use std::{
    fs,
    io::{Read, Write},
    path::Path,
};
mod fixed;
mod records;
pub use fixed::{FixedWeightsCopy, fixed_weights_copy};

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    Control,
    Fixed,
    FixedSnapshot,
}

impl Mode {
    fn label(self) -> &'static str {
        match self {
            Self::Control => "control_weights_copy",
            Self::Fixed => "fixed_weights_copy",
            Self::FixedSnapshot => "fixed_weights_snapshot",
        }
    }
}

struct Selection {
    state: Value,
    spline: Obj,
    dependencies: Value,
}

request!(ControlWeightsCopy {
    document_id:String, sketch:String, spatial:bool,
    /// One-based within the control point spline collection.
    index:i32,
    /// Current inspect_control_spline fingerprint.
    fingerprint:String,
    /// Entire absolute weight vector in source pole order. Use all ones to restore a polynomial spline.
    weights:Vec<f64>,
    /// Omit to review in memory. To publish a new IPT, pass the review fingerprint returned by this tool.
    confirm_copy:Option<String>
});

fn read_file(p: &Path) -> Result<Vec<u8>> {
    let f = fs::File::open(p)?;
    let n = f.metadata()?.len();
    ensure!(
        (512..=128 * 1024 * 1024).contains(&n),
        "Use a saved IPT up to 128 MiB"
    );
    let mut b = Vec::new();
    f.take(n + 1).read_to_end(&mut b)?;
    ensure!(b.len() == n as usize, "File changed while reading");
    Ok(b)
}

fn target_weights(s: &SplineData, w: &[f64]) -> Result<Option<Vec<f64>>> {
    ensure!(
        w.len() == s.poles_mm.len()
            && (4..=256).contains(&w.len())
            && w.iter().all(|v| (1e-4..=1e4).contains(v)),
        "Supply one weight in [0.0001,10000] for every pole"
    );
    let polynomial = w.iter().all(|&x| x == 1.);
    ensure!(
        polynomial || w.iter().any(|x| x != &w[0]),
        "Use all ones for uniform weights"
    );
    let result = (!polynomial).then(|| w.to_vec());
    ensure!(result != s.weights, "Weights unchanged");
    Ok(result)
}

fn basis(s: &SplineData, spatial: bool, geometry: &Obj) -> Result<Value> {
    if spatial {
        compact::<3>(s)?.verify_checked(geometry, false, &[], false)
    } else {
        compact::<2>(s)?.verify_checked(geometry, false, &[], false)
    }
}

// Only values portable across an IPT copy belong here. Never compare
// process-local COM identity across documents.
fn dependencies(s: &State) -> Result<Value> {
    let row = &s.state;
    let mut signature = serde_json::Map::new();
    signature.insert("sketch_key".into(), json!(key(&s.sketch)?));
    for field in [
        "reference_hash",
        "control_keys",
        "endpoint_keys",
        "control_points_mm",
        "construction",
        "protected_points",
        "spline_constraints",
        "constraints_hash",
        "constraint_status",
        "bindings_hash",
        "user_lengths",
        "linked_dimensions",
        "linked_user_lengths",
    ] {
        signature.insert(field.into(), row[field].clone());
    }
    let mut links = BTreeMap::new();
    for (id, (rule, info)) in &s.constraints {
        let fields = operands(
            rule,
            info["type"].as_i64().context("Missing constraint type")?,
        )?;
        let dimension = if info.get("parameter").is_some() {
            Some(key(&rule.obj("Parameter")?)?)
        } else {
            None
        };
        links.insert(id, (fields, dimension));
    }
    signature.insert("operands".into(), json!(links));
    let mut features = BTreeMap::new();
    for f in group(&s.sketch, "Dependents")? {
        ensure!(
            f.int("HealthStatus")? == 11778,
            "Unhealthy downstream sketch feature"
        );
        features.insert(key(&f)?, f.int("Type")?);
    }
    signature.insert("dependents".into(), json!(features));
    Ok(Value::Object(signature))
}

// Rebuild2 solves the entire part. In particular, it can strip the weights
// of a fixed exchange curve in another sketch while leaving our target intact.
fn other_rational(c: &Obj, selected: &Obj) -> Result<Value> {
    let mut previous = BTreeMap::new();
    for (spatial, sketches, lists) in [
        (
            false,
            "Sketches",
            ["SketchFixedSplines", "SketchControlPointSplines"],
        ),
        (
            true,
            "Sketches3D",
            ["SketchFixedSplines3D", "SketchControlPointSplines3D"],
        ),
    ] {
        for sketch in group(c, sketches)? {
            for name in lists {
                for curve in group(&sketch, name)? {
                    if selected.same(&curve)? {
                        continue;
                    }
                    let g = curve.obj("Geometry")?;
                    if g.spline_header(spatial)?.1[0] {
                        let data = g.fixed_spline_data(spatial)?;
                        let row = json!({"sketch":key(&sketch)?,"collection":name,
                            "order":data.order,"knots":data.knots,"weights":data.weights});
                        ensure!(
                            previous.insert(key(&curve)?, row).is_none(),
                            "Ambiguous spline identity"
                        );
                    }
                }
            }
        }
    }
    Ok(json!(previous))
}

struct Expected {
    mode: Mode,
    geometry: SplineData,
    dependencies: Value,
}

impl ControlWeightsCopy {
    fn capture(&self, x: &Ctx<'_>, mode: Mode) -> Result<Selection> {
        if mode != Mode::Control {
            return fixed::capture(x, self, mode);
        }
        let s = State::capture(x, &self.sketch, self.spatial, self.index)?;
        ensure!(
            s.state["can_insert"] == true
                && s.state["closed"] == false
                && s.state["periodic"] == false
                && s.incomplete_bindings.is_none()
                && s.attachments.is_some(),
            "Expected a healthy open control spline with identifiable bindings"
        );
        let deps = dependencies(&s)?;
        let data = s.spline.obj("Geometry")?.fixed_spline_data(self.spatial)?;
        ensure!(
            s.controls == data.poles_mm.len() && data.order == 4,
            "Require corresponding native cubic control vertices"
        );
        Ok(Selection {
            state: s.state,
            spline: s.spline,
            dependencies: deps,
        })
    }

    fn check(&self, x: &Ctx<'_>, target: &Expected) -> Result<Value> {
        ensure!(
            !x.d.flag("RequiresUpdate")? && x.d.obj("ReferencedDocuments")?.int("Count")? == 0,
            "Unexpected rebuilding or external references"
        );
        let actual = self.capture(x, target.mode)?;
        let mut after = actual.dependencies;
        after["other_rational_splines"] = other_rational(x.c, &actual.spline)?;
        for (field, val) in target
            .dependencies
            .as_object()
            .context("Missing associations")?
        {
            ensure!(after[field] == *val, "Native copy changed {field}");
        }
        let g = actual.spline.obj("Geometry")?;
        let data = g.fixed_spline_data(self.spatial)?;
        let wanted = &target.geometry;
        ensure!(
            data.order == wanted.order
                && data.knots == wanted.knots
                && data.weights == wanted.weights
                && !data.periodic
                && !data.closed
                && data.poles_mm.len() == wanted.poles_mm.len()
                && data
                    .poles_mm
                    .iter()
                    .zip(&wanted.poles_mm)
                    .all(|(&a, &b)| distance(a, b) < 1e-8),
            "Inventor changed the requested native basis or weights"
        );
        basis(wanted, self.spatial, &g)
    }

    fn visit(
        &self,
        x: &Ctx<'_>,
        target: &Expected,
        file: &Path,
        out: Option<&Path>,
    ) -> Result<Value> {
        let path = file.to_str().context("Invalid staging path")?;
        let tm = x.a.obj("TransactionManager")?;
        ensure!(
            tm.pending_transaction()?.is_none(),
            "An Inventor transaction started during validation"
        );
        let wrapper = tm.make(
            "StartTransactionForDocumentOpen",
            vec!["MCP private spline validation".into()],
        )?;
        let result = (|| -> Result<Value> {
            let copy = typed(
                x.a.obj("Documents")?
                    .make("Open", vec![path.into(), false.into()])?,
            )?;
            ensure!(
                !copy.same(x.d)? && copy.text("FullFileName")?.eq_ignore_ascii_case(path),
                "Expected private staging document"
            );
            wrapper.call("IdentifyForDocumentOpen", vec![copy.as_arg()])?;
            ensure!(
                kind(&copy)? == PART && active(x.a)?.same(x.d)?,
                "Expected private IPT"
            );
            let c = copy.obj("ComponentDefinition")?;
            let y = Ctx {
                a: x.a,
                d: &copy,
                c: &c,
            };
            ensure!(
                bool::try_from(&copy.call(
                    if target.mode == Mode::FixedSnapshot {
                        "Update2"
                    } else {
                        "Rebuild2"
                    },
                    vec![false.into()]
                )?)?,
                "Rebuild of weighted spline failed"
            );
            let audit = self.check(&y, target)?;
            if let Some(p) = out {
                ensure!(
                    !p.try_exists()? && active(x.a)?.same(x.d)?,
                    "Unexpected copy destination or active document"
                );
                copy.call(
                    "SaveAs",
                    vec![
                        p.to_str().context("Invalid temporary path")?.into(),
                        true.into(),
                    ],
                )?;
            }
            Ok(audit)
        })();
        wrapper
            .call("Abort", vec![])
            .context("Failed to roll back the private document open")?;
        result
    }
}

pub fn control_weights_copy(a: &Obj, p: ControlWeightsCopy) -> Result<Value> {
    copy(a, p, Mode::Control)
}

fn copy(a: &Obj, p: ControlWeightsCopy, mode: Mode) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let version = c.text("ModelGeometryVersion")?;
    let count = a.obj("Documents")?.int("Count")?;
    let tm = a.obj("TransactionManager")?;
    let history = crate::modeling::isolation::History::read(&tm)?;
    let verify = || -> Result<()> {
        ensure!(
            active(a)?.same(&d)?
                && parameters::watch_idle(&x)?
                && tm.pending_transaction()?.is_none()
                && crate::modeling::isolation::History::read(&tm)? == history
                && !d.flag("Dirty")?
                && d.obj("ReferencedDocuments")?.int("Count")? == 0
                && d.obj("ReferencingDocuments")?.int("Count")? == 0
                && c.obj("ModelStates")?.int("Count")? == 1
                && c.text("ModelGeometryVersion")? == version
                && a.obj("Documents")?.int("Count")? == count
                && id(&d)? == p.document_id,
            "Use the saved active standalone IPT in an idle single-model-state session"
        );
        Ok(())
    };
    verify()?;
    let mut s = p.capture(&x, mode)?;
    s.dependencies["other_rational_splines"] = other_rational(x.c, &s.spline)?;
    ensure!(
        s.state["fingerprint"] == p.fingerprint,
        "Inspect the current spline before reviewing weights"
    );
    let geom = s.spline.obj("Geometry")?;
    let mut data = geom.fixed_spline_data(p.spatial)?;

    let desired = target_weights(&data, &p.weights)?;
    let before = basis(&data, p.spatial, &geom)?;
    let path = local(&d.text("FullFileName")?, &["ipt"])?;
    let file = Path::new(&path);
    let mut raw = read_file(file)?;
    let source_sha = references::hash(&raw);
    let copies = records::process(&mut raw, &data, p.spatial, Some(&p.weights))?;
    data.weights = desired;
    ensure!(
        records::process(&mut raw, &data, p.spatial, None)? == copies,
        "Private basis serialization failed"
    );
    let target = Expected {
        geometry: data,
        mode,
        dependencies: s.dependencies,
    };
    let digest = references::hash(&serde_json::to_vec(&target.dependencies)?);
    let review = references::hash(&serde_json::to_vec(&(
        mode.label(),
        &source_sha,
        &p.fingerprint,
        &digest,
        &p.weights,
    ))?);
    let mut report = json!({"fingerprint":review,"source_sha256":source_sha,"reference_hash":s.state["reference_hash"],
        "dependencies_sha256":digest,"source":s.state["source"],"before":before,"weights":p.weights,
        "matching_records":copies,"saved_copy":false,"committed":false,
        "operation":mode.label(),"snapshot_only":mode==Mode::FixedSnapshot,
"scope":if mode==Mode::FixedSnapshot{"Standalone sketch exchange only. Solving the sketch or forcing a full rebuild can discard fixed-spline weights. No downstream consumers allowed."}else{"Independent native IPT copy. Required rebuild and reopen. Original document stays untouched."}});
    verify()?;
    let Some(confirm) = &p.confirm_copy else {
        return Ok(report);
    };
    ensure!(
        confirm == &review,
        "Review these exact weights and source bytes before publishing a new IPT"
    );
    let dir = tempfile::Builder::new()
        .prefix("weights-check-")
        .tempdir()?;
    let stage = dir.path().join("Working.ipt");
    let checked = dir.path().join("Checked.ipt");
    fs::File::create_new(&stage)?.write_all(&raw)?;
    let silent = a.flag("SilentOperation")?;
    a.set("SilentOperation", true)?;
    let result = (|| -> Result<(Vec<u8>, Value)> {
        let trial = p
            .visit(&x, &target, &stage, Some(&checked))
            .context("Private weighted spline")?;
        verify()?;
        let mut saved = read_file(&checked)?;
        ensure!(
            records::process(&mut saved, &target.geometry, p.spatial, None)? == copies,
            "Inventor changed the stored spline records"
        );
        let audit = p
            .visit(&x, &target, &checked, None)
            .context("Reopen weighted spline")?;
        ensure!(
            audit == trial && saved == read_file(&checked)?,
            "Reopened geometry or IPT changed"
        );
        Ok((saved, audit))
    })();
    a.set("SilentOperation", silent)?;
    verify()?;
    let (saved, audit) = result?;
    ensure!(
        references::hash(&read_file(file)?) == source_sha,
        "Source IPT changed during validation"
    );
    let dest = tempfile::Builder::new()
        .prefix("weights-")
        .tempdir_in(output_dir()?)?;
    let out = dest.path().join("Weighted.ipt");
    fs::File::create_new(&out)?.write_all(&saved)?;
    ensure!(
        read_file(&out)? == saved,
        "Published IPT failed byte verification"
    );
    let _ = dest.keep();
    report["saved_copy"] = json!(true);
    report["history_verified"] = json!(true);
    report["source_unchanged"] = json!(true);
    report["copy"] = json!({"path":out,"sha256":references::hash(&saved),"audit":audit,"rebuild_verified":mode!=Mode::FixedSnapshot,
        "reopen_verified":true,"native_rational":target.geometry.weights.is_some(),"control_keys":s.state["control_keys"]});
    Ok(report)
}
