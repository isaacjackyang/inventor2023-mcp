use super::*;
use check::{Symbols, expression, index, indices, label};
use references::hash;
use std::fs;
use std::io::Write;
use std::path::Path;

request!(RuleInspect {
    document_id: String,
    name: String
});
request!(RuleRun {
    document_id: String,
    name: String,
    expected_sha256: String
});
fn rule(a: &Obj, d: &Obj, name: &str) -> Result<(Obj, Value)> {
    label(name)?;
    let plugin = a
        .obj("ApplicationAddIns")?
        .indexed("ItemById", "{3BDD8D79-2179-4B11-8A5A-257B1C0263AC}")?;
    ensure!(
        plugin.flag("Activated")?,
        "Activate the Inventor iLogic add-in before use"
    );
    let api = plugin.obj("Automation")?;
    let r = api.make("GetRule", vec![d.as_arg(), name.into()])?;
    let code = r.text("Text")?;
    let meta = json!({"name":r.text("Name")?,"sha256":hash(code.as_bytes()),"active":r.flag("IsActive")?,"automatic":r.flag("AutomaticOnParamChange")?,"length":code.len()});
    Ok((api, meta))
}
pub fn rule_info(a: &Obj, p: RuleInspect) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY, DRAWING])?;
    Ok(rule(a, &d, &p.name)?.1)
}
pub fn run_rule(a: &Obj, p: RuleRun) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY, DRAWING])?;
    let (api, meta) = rule(a, &d, &p.name)?;
    ensure!(
        meta["name"] == p.name && meta["sha256"] == p.expected_sha256,
        "Rule changed. Inspect it again."
    );
    ensure!(
        a.obj("TransactionManager")?
            .pending_transaction()?
            .is_none(),
        "Finish the current command"
    );
    let code = i32::try_from(&api.call("RunRule", vec![d.as_arg(), p.name.as_str().into()])?)?;
    ensure!(
        code == 0,
        "iLogic returned {code}. Inspect document and external effects before retrying."
    );
    Ok(json!({"rule":meta,"return_code":code,"active":active(a).and_then(|d|summary(&d)).ok()}))
}
request!(FactoryInfo{document_id:String,offset:Option<u32>});
request!(FactoryRow {
    document_id: String,
    expected_member: String,
    index: i32
});
fn factory(d: &Obj) -> Result<Obj> {
    let c = d.obj("ComponentDefinition")?;
    ensure!(c.flag("IsiPartFactory")?, "Open an iPart factory document");
    c.obj("iPartFactory")
}
pub fn factory_info(a: &Obj, p: FactoryInfo) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let f = factory(&d)?;
    let mut out = inspect::page(&f.obj("TableRows")?, p.offset, |r| {
        let mut cells = vec![];
        for i in 1..=r.int("Count")?.min(64) {
            cells.push(r.item(i)?.text("Value")?);
        }
        Ok(
            json!({"member":r.text("MemberName")?,"part":r.text("PartName")?,"columns":r.int("Count")?,"values":cells}),
        )
    })?;
    out["default"] = json!(f.obj("DefaultRow")?.text("MemberName")?);
    Ok(out)
}
pub fn factory_row(a: &Obj, p: FactoryRow) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    index(p.index)?;
    transaction(a, &d, "MCP iPart row", || {
        let f = factory(&d)?;
        ensure!(
            f.obj("DefaultRow")?.text("MemberName")? == p.expected_member,
            "Default row changed"
        );
        let row = f.obj("TableRows")?.item(p.index)?;
        f.set_ref("DefaultRow", &row)?;
        Ok(json!({"default":f.obj("DefaultRow")?.text("MemberName")?}))
    })
}
mod gestures;
pub use gestures::*;
mod recovery;
pub use recovery::*;
pub(super) mod inputs;
pub use inputs::*;
mod ipart;
pub use ipart::*;
request!(Look{asset:String,library:Option<String>,bodies:Option<Vec<i32>>,features:Option<Vec<String>>});
request!(StyleBatch{material:Option<Material>,appearances:Vec<Look>});
impl StyleBatch {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        ensure!(
            (self.material.is_some() || !self.appearances.is_empty())
                && self.appearances.len() <= 128,
            "Choose a material and/or up to 128 appearance assignments"
        );
        if let Some(m) = &self.material {
            label(&m.asset)?;
        }
        for item in &self.appearances {
            label(&item.asset)?;
            if let Some(n) = &item.library {
                label(n)?;
            }
            ensure!(
                item.features.is_none() || item.bodies.is_none(),
                "Choose feature or body targets"
            );
            if let Some(v) = &item.bodies {
                indices(v)?;
                s.budget += v.len();
            }
            if let Some(v) = &item.features {
                s.group("feature", v)?;
                s.budget += v.len();
            }
        }
        Ok(())
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        if let Some(m) = &self.material {
            x.apply_material(m)?;
        }
        for item in &self.appearances {
            let local = x.d.obj("AppearanceAssets")?;
            let asset = if let Some(lib) = &item.library {
                let source =
                    x.a.obj("AssetLibraries")?
                        .item(lib.as_str())?
                        .obj("AppearanceAssets")?
                        .item(item.asset.as_str())?;
                local
                    .item(source.text("Name")?.as_str())
                    .or_else(|_| source.make("CopyTo", vec![x.d.as_arg(), false.into()]))?
            } else {
                local.item(item.asset.as_str())?
            };
            if let Some(ids) = &item.bodies {
                for &i in ids {
                    x.body(i)?.set_ref("Appearance", &asset)?;
                }
            } else if let Some(names) = &item.features {
                for n in names {
                    x.features()?
                        .item(n.as_str())?
                        .set_ref("Appearance", &asset)?;
                }
            } else {
                x.d.set_ref("ActiveAppearance", &asset)?;
            }
        }
        Ok(
            json!({"material":x.d.obj("ActiveMaterial")?.text("DisplayName")?,"appearance_groups":self.appearances.len()}),
        )
    }
}
pub fn appearances(a: &Obj, p: Materials) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let source = if let Some(lib) = p.library {
        a.obj("AssetLibraries")?.item(lib.as_str())?
    } else {
        d
    };
    inspect::page(&source.obj("AppearanceAssets")?, p.offset, |asset| {
        Ok(json!({"asset":asset.text("Name")?,"display_name":asset.text("DisplayName")?}))
    })
}

request!(RecordRecipe { recipe: Recipe });
request!(Playback{path:String,sha256:String,request_id:String,visual_check:Option<bool>,baseline:Option<PreviewCheck>});
fn recipe_bytes(recipe: &Recipe) -> Result<Vec<u8>> {
    let steps = recipe
        .steps
        .iter()
        .map(|step| json!({"op":step.op,"input":step.input}))
        .collect::<Vec<_>>();
    Ok(serde_json::to_vec_pretty(
        &json!({"document_id":recipe.document_id,"geometry_version":recipe.geometry_version,"steps":steps}),
    )?)
}
pub(super) fn save_new(path: &Path, data: &[u8]) -> Result<()> {
    let mut f = fs::OpenOptions::new()
        .create_new(true)
        .write(true)
        .open(path)?;
    f.write_all(data)?;
    f.sync_all()?;
    Ok(())
}
pub(super) fn verified(path: &str, sha: &str) -> Result<Vec<u8>> {
    let path = local(path, &["json"])?;
    ensure!(
        fs::metadata(&path)?.len() <= 4_194_304,
        "File exceeds 4 MiB"
    );
    let data = fs::read(path)?;
    ensure!(hash(&data) == sha, "File changed since recording");
    Ok(data)
}
pub fn record(p: RecordRecipe) -> Result<Value> {
    let data = recipe_bytes(&p.recipe)?;
    ensure!(data.len() <= 4_194_304, "Recipe exceeds 4 MiB");
    let check = Job::parse(p.recipe)?.check()?;
    let path = tempfile::Builder::new()
        .prefix("record-")
        .tempdir_in(output_dir()?)?
        .keep()
        .join("recipe.json");
    save_new(&path, &data)?;
    Ok(json!({"path":path,"sha256":hash(&data),"validation":check}))
}
fn job_path(root: &Path, id: &str) -> Result<std::path::PathBuf> {
    ensure!(
        (8..=100).contains(&id.len())
            && id
                .bytes()
                .all(|c| c.is_ascii_alphanumeric() || b"-_".contains(&c)),
        "Use 8-100 letters, digits, hyphens and underscores for request_id"
    );
    Ok(root.join(format!("play-{}", hash(id.as_bytes()))))
}
fn receipt(
    root: &Path,
    id: &str,
    fingerprint: &str,
    run: impl FnOnce(&Path) -> Result<Value>,
) -> Result<Value> {
    let job = job_path(root, id)?;
    let completed = job.join("completed.json");
    match fs::create_dir(&job) {
        Ok(()) => {}
        Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
            ensure!(
                fs::read_to_string(job.join("fingerprint")).ok().as_deref() == Some(fingerprint),
                "Request ID unavailable or already used for another recipe"
            );
            ensure!(
                completed.is_file(),
                "No confirmed completion. Inspect document and job folder before retrying: {}",
                job.display()
            );
            let mut result: Value = serde_json::from_slice(&fs::read(completed)?)?;
            result["cached"] = json!(true);
            return Ok(result);
        }
        Err(e) => return Err(e.into()),
    }
    save_new(&job.join("fingerprint"), fingerprint.as_bytes())?;
    let output = run(&job);
    if let Err(e) = &output {
        let _ = save_new(&job.join("failure.txt"), format!("{e:#}").as_bytes());
    }
    let result = json!({"cached":false,"directory":job,"output":output?});
    let mut temp = tempfile::NamedTempFile::new_in(&job)?;
    temp.write_all(&serde_json::to_vec(&result)?)?;
    temp.as_file().sync_all()?;
    temp.persist_noclobber(&completed)
        .context("Build returned but completion record failed. Do not repeat.")?;
    Ok(result)
}
pub fn playback(a: &Obj, p: Playback) -> Result<Value> {
    let data = verified(&p.path, &p.sha256)?;
    let visual = p.visual_check.unwrap_or(p.baseline.is_some());
    ensure!(
        visual || p.baseline.is_none(),
        "baseline requires visual_check"
    );
    let mut fingerprint = format!("{}-{visual}", p.sha256);
    if let Some(v) = &p.baseline {
        fingerprint.push_str(&hash(&serde_json::to_vec(v)?));
    }
    receipt(&output_dir()?, &p.request_id, &fingerprint, |dir| {
        let job = Job::parse(serde_json::from_slice(&data)?)?;
        job.check()?;
        let reference = p.baseline.as_ref().map(|v| v.prepare()).transpose()?;
        let mut result = job.execute(a)?;
        if visual {
            let capture = || -> Result<Value> {
                let key = result["document"]["document_id"]
                    .as_str()
                    .context("Missing output document")?
                    .to_owned();
                crate::output::fit(
                    a,
                    Target {
                        document_id: key.clone(),
                    },
                )?;
                let png = crate::output::capture(a, Target { document_id: key })?;
                let path = dir.join("after.png");
                save_new(&path, &png)?;
                let mut out = json!({"path":path,"sha256":hash(&png)});
                if let (Some(v), Some(view)) = (&p.baseline, reference) {
                    out["comparison"] = match v.review(view, png, dir) {
                        Ok(r) => r,
                        Err(e) => json!({"error":format!("{e:#}")}),
                    };
                }
                Ok(out)
            };
            result["preview"] = match capture() {
                Ok(out) => out,
                Err(e) => json!({"error":format!("{e:#}")}),
            };
        }
        Ok(result)
    })
}
request!(ParameterSnapshot{document_id:String,names:Vec<String>});
request!(ParameterRestore {
    document_id: String,
    path: String,
    sha256: String,
    current_sha256: String
});
pub(super) fn snapshot(d: &Obj, names: &[String]) -> Result<Value> {
    ensure!(
        (1..=256).contains(&names.len()),
        "Choose 1-256 numeric parameters"
    );
    let mut seen = HashSet::new();
    let mut values = vec![];
    let ps = parameters::parameters(d)?;
    for name in names {
        label(name)?;
        ensure!(seen.insert(name.to_lowercase()), "Duplicate parameter");
        let p = ps.item(name.as_str())?;
        parameters::editable(&p)?;
        let expr = p.text("Expression")?;
        expression(&expr)?;
        values.push(json!({"name":p.text("Name")?,"expression":expr,"units":p.text("Units")?}));
    }
    Ok(json!({"document_id":id(d)?,"parameters":values}))
}
pub fn take_snapshot(a: &Obj, p: ParameterSnapshot) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    let v = snapshot(&d, &p.names)?;
    let data = serde_json::to_vec_pretty(&v)?;
    let path = tempfile::Builder::new()
        .prefix("snapshot-")
        .tempdir_in(output_dir()?)?
        .keep()
        .join("parameters.json");
    save_new(&path, &data)?;
    Ok(json!({"path":path,"sha256":hash(&data),"snapshot":v}))
}
pub fn restore(a: &Obj, p: ParameterRestore) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    let old: Value = serde_json::from_slice(&verified(&p.path, &p.sha256)?)?;
    ensure!(
        old["document_id"] == p.document_id,
        "Wrong document or model state"
    );
    let rows = old["parameters"].as_array().context("Missing parameters")?;
    let names = rows
        .iter()
        .map(|r| r["name"].as_str().unwrap_or_default().to_owned())
        .collect::<Vec<_>>();
    let now = snapshot(&d, &names)?;
    ensure!(
        hash(&serde_json::to_vec_pretty(&now)?) == p.current_sha256,
        "Parameter values changed. Take a current snapshot first."
    );
    let mut changes = vec![];
    for (i, row) in rows.iter().enumerate() {
        let current = &now["parameters"][i];
        ensure!(row["units"] == current["units"], "Unit mismatch");
        if row["expression"] != current["expression"] {
            changes.push(Assignment {
                name: names[i].clone(),
                expected: current["expression"]
                    .as_str()
                    .context("No current expression")?
                    .into(),
                expression: row["expression"]
                    .as_str()
                    .context("No saved expression")?
                    .into(),
                min_mm: None,
                max_mm: None,
            });
        }
    }
    if changes.is_empty() {
        return Ok(json!({"unchanged":true}));
    }
    transaction(a, &d, "MCP restore dimensions", || {
        parameters::set_batch(&d, &changes)
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn once_only() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let play = |k: &str| receipt(dir.path(), "sample-01", k, |_| Ok(json!(1)));
        assert_eq!(play("A")?["cached"], false);
        assert_eq!(play("A")?["cached"], true);
        assert!(play("B").is_err());
        assert!(receipt(dir.path(), "sample-02", "A", |_| bail!("timeout")).is_err());
        assert!(receipt(dir.path(), "sample-02", "A", |_| panic!("unsafe retry")).is_err());
        Ok(())
    }
}
