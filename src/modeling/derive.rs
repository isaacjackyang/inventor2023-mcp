use super::*;
use crate::model::{Export, Format};
use std::path::Path;
choices!(Style {
    Separate,
    Merged,
    Seams,
    Surface
});
choices!(Reflect { Xy, Yz, Xz });
request!(Derive{
    path:String,style:Style,scale:Option<f64>,mirror:Option<Reflect>,
    /// IPT solid body names. Omit to include all.
    solids:Option<Vec<String>>,model_state:Option<String>,break_link:Option<bool>
});
impl Derive {
    pub(super) fn validate(&self, s: &mut check::Symbols) -> Result<()> {
        let path = local(&self.path, &["ipt", "iam"])?;
        if let Some(n) = &self.model_state {
            check::label(n)?;
        }
        if let Some(scale) = self.scale {
            ensure!(
                (1e-5..=10000.).contains(&scale),
                "Scale must be positive and in range"
            );
        }
        if let Some(names) = &self.solids {
            ensure!(
                path.to_lowercase().ends_with(".ipt") && (1..=128).contains(&names.len()),
                "Choose 1-128 solid names from an IPT"
            );
            let mut set = HashSet::new();
            for name in names {
                check::label(name)?;
                ensure!(set.insert(name), "Repeated solid");
            }
            s.budget += names.len();
        }
        Ok(())
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let path = local(&self.path, &["ipt", "iam"])?;
        let check = crate::dependencies::check_link(x.a, x.d, &path)?;
        let part = path.to_ascii_lowercase().ends_with(".ipt");
        let comps = x.c.obj("ReferenceComponents")?.obj(if part {
            "DerivedPartComponents"
        } else {
            "DerivedAssemblyComponents"
        })?;
        let def = comps.make("CreateDefinition", vec![path.as_str().into()])?;
        if let Some(n) = &self.model_state {
            def.set("ActiveModelState", n.as_str())?;
        }
        def.set(
            "DeriveStyle",
            match self.style {
                Style::Seams => 80641,
                Style::Merged => 80642,
                Style::Separate => 80643,
                Style::Surface => 80644,
            },
        )?;
        if let Some(v) = self.scale {
            def.set("ScaleFactor", v)?;
        }
        if let Some(m) = self.mirror {
            if part {
                def.set("Mirror", true)?;
            }
            def.set(
                "MirrorPlane",
                match m {
                    Reflect::Xy => 27393,
                    Reflect::Yz => 27394,
                    Reflect::Xz => 27395,
                },
            )?;
        }
        if let Some(names) = &self.solids {
            let solids = def.obj("Solids")?;
            let mut found = HashSet::new();
            for i in 1..=solids.int("Count")? {
                let solid = solids.item(i)?;
                let name = solid.obj("ReferencedEntity")?.text("Name")?;
                let include = names.contains(&name);
                if include {
                    ensure!(found.insert(name), "Duplicate source solid name");
                }
                solid.set("IncludeEntity", include)?;
            }
            ensure!(
                found.len() == names.len(),
                "Missing source body. Refresh the source part."
            );
            def.set("IncludeAllSurfaces", 27138)?;
        }
        let comp = comps.make("Add", vec![def.as_arg()])?;
        let name = comp.text("Name")?;
        let linked = !self.break_link.unwrap_or(false);
        if !linked {
            comp.call("BreakLinkToFile", vec![])?;
        }
        Ok(json!({"derived":name,"source":path,"linked":linked,"link_check":check}))
    }
}
request!(ComponentSet{document_id:String,geometry_version:String,bodies:Vec<i32>,name:String,create_assembly:bool,break_links:Option<bool>});
fn write_new(a: &Obj, d: &Obj, file: &Path) -> Result<()> {
    ensure!(
        id(&active(a)?)? == id(d)? && !file.try_exists()? && d.text("FullFileName")?.is_empty(),
        "Refusing to overwrite or save a different document"
    );
    d.call(
        "SaveAs",
        vec![
            file.to_str().context("Invalid output path")?.into(),
            false.into(),
        ],
    )?;
    ensure!(file.metadata()?.len() > 0, "Output file empty");
    Ok(())
}
pub fn components(a: &Obj, p: ComponentSet) -> Result<Value> {
    check::indices(&p.bodies)?;
    ensure!(p.bodies.len() <= 16, "Create up to 16 components per call");
    let file = Export {
        document_id: p.document_id.clone(),
        name: p.name.clone(),
        format: Format::Iam,
    }
    .filename()?;
    let source = target(a, &p.document_id, &[PART])?;
    ensure!(
        !source.flag("Dirty")? && !source.flag("RequiresUpdate")?,
        "Save and update source before deriving components"
    );
    let path = local(&source.text("FullFileName")?, &["ipt"])?;
    let state = source.text("ModelStateName").ok().filter(|v| !v.is_empty());
    let c = source.obj("ComponentDefinition")?;
    ensure!(
        c.text("ModelGeometryVersion")? == p.geometry_version,
        "Stale source geometry"
    );
    let mut names = vec![];
    for &i in &p.bodies {
        let body = c.obj("SurfaceBodies")?.item(i)?;
        ensure!(body.flag("IsSolid")?, "Select solid bodies only");
        names.push((i, body.text("Name")?));
    }
    let root = tempfile::Builder::new()
        .prefix("components-")
        .tempdir_in(output_dir()?)?
        .keep();
    let mut files = vec![];
    let build = || -> Result<Value> {
        for (i, name) in names {
            ensure!(
                !source.flag("Dirty")? && c.text("ModelGeometryVersion")? == p.geometry_version,
                "Source changed"
            );
            let doc = new_doc(a, PART)?;
            let def = doc.obj("ComponentDefinition")?;
            cleanup_new(true, &doc, || {
                transaction(a, &doc, "MCP derive part", || {
                    let v = Derive {
                        path: path.clone(),
                        style: Style::Separate,
                        solids: Some(vec![name]),
                        model_state: state.clone(),
                        scale: None,
                        mirror: None,
                        break_link: p.break_links,
                    }
                    .execute(&Ctx {
                        a,
                        c: &def,
                        d: &doc,
                    })?;
                    let bodies = def.obj("SurfaceBodies")?;
                    ensure!(
                        bodies.int("Count")? == 1 && bodies.item(1)?.flag("IsSolid")?,
                        "Expected a single solid for body {i}"
                    );
                    Ok(v)
                })
            })?;
            let file = root.join(format!("{}_{i}.ipt", p.name));
            write_new(a, &doc, &file)?;
            files.push(file);
        }
        let assembly = if p.create_assembly {
            let doc = new_doc(a, ASSEMBLY)?;
            cleanup_new(true, &doc, || {
                transaction(a, &doc, "MCP assemble derived parts", || {
                    let occ = doc.obj("ComponentDefinition")?.obj("Occurrences")?;
                    for path in &files {
                        let identity = a.obj("TransientGeometry")?.make("CreateMatrix", vec![])?;
                        occ.make(
                            "Add",
                            vec![
                                path.to_str().context("Invalid path")?.into(),
                                identity.as_arg(),
                            ],
                        )?
                        .set("Grounded", true)?;
                    }
                    Ok(json!({"count":occ.int("Count")?}))
                })
            })?;
            let file = root.join(file);
            write_new(a, &doc, &file)?;
            Some(file)
        } else {
            None
        };
        Ok(
            json!({"directory":root,"parts":files,"assembly":assembly,"active":summary(&active(a)?)?}),
        )
    };
    build().with_context(|| {
        format!(
            "Partial outputs and open documents retained. Check {}",
            root.display()
        )
    })
}
