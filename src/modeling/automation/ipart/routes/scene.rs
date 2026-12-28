use super::*;

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
pub(super) struct Member {
    pub file: PathBuf,
    pub factory: PathBuf,
    pub part_number: String,
    pub row: i32,
    pub custom: bool,
    pub name: String,
    pub sha256: String,
    pub factory_sha256: String,
}
fn pin(sources: &mut Sources, p: &Path, digest: &str) -> Result<()> {
    if let Some(old) = sources.insert(p.to_owned(), digest.to_owned()) {
        ensure!(old == digest, "Source changed during inspection");
    }
    Ok(())
}
pub(super) fn verify_files(sources: &Sources) -> Result<()> {
    for (file, expected) in sources {
        ensure!(
            files::digest(file)? == *expected,
            "Reviewed file changed: {}",
            file.display()
        );
    }
    Ok(())
}
pub(super) fn local_ipt(name: &str) -> Result<PathBuf> {
    let path = Path::new(name);
    drive(path)?;
    safe_parent(path)?;
    let m = fs::symlink_metadata(path)?;
    ensure!(
        m.is_file() && m.file_attributes() & 0x400 == 0 && m.len() > 0,
        "Use a regular local member or factory IPT"
    );
    Ok(local(name, &["ipt"])?.into())
}
fn number(doc: &Obj) -> Result<String> {
    doc.obj("PropertySets")?
        .item(DESIGN)?
        .indexed("ItemByPropId", 5)?
        .text("Value")
}
impl Member {
    pub(super) fn pin(&self, sources: &mut Sources) -> Result<()> {
        pin(sources, &self.file, &self.sha256)?;
        pin(sources, &self.factory, &self.factory_sha256)
    }
    fn read(d: &Obj) -> Result<Self> {
        clean(d).context("Save and update the linked member")?;
        let file = local_ipt(&d.text("FullFileName")?)?;
        let c = definition(&d.obj("ComponentDefinition")?)?;
        ensure!(
            c.flag("IsiPartMember")?,
            "Expected a linked iPart at {}",
            file.display()
        );
        let m = c.obj("iPartMember")?;
        ensure!(
            m.flag("LinkedToFile")? && m.int("HealthStatus")? == 11778,
            "Broken or unhealthy iPart link"
        );
        let descriptor = m
            .obj("ReferencedDocumentDescriptor")?
            .obj("ReferencedFileDescriptor")?;
        ensure!(
            !descriptor.flag("ReferenceMissing")?
                && !descriptor.flag("ReferenceDisabled")?
                && !descriptor.flag("ReferenceInternalNameDifferent")?,
            "Factory missing, replaced or disabled"
        );
        let factory = local_ipt(&descriptor.text("FullFileName")?)?;
        let row = m.obj("Row")?;
        let n = row.int("Index")?;
        index(n)?;
        let name = row.text("MemberName")?;
        let part_number = number(d)?;
        ensure!(
            !name.trim().is_empty() && !part_number.trim().is_empty(),
            "Expected a member name and part number"
        );
        let result = Self {
            sha256: files::digest(&file)?,
            factory_sha256: files::digest(&factory)?,
            file,
            factory,
            row: n,
            custom: m.flag("CustomMember")?,
            name,
            part_number,
        };
        clean(d)?;
        Ok(result)
    }
}
// Never enter a document-open transaction on a file already held by a user
// or referenced by an open document.
fn with_document<T>(a: &Obj, path: &Path, op: impl FnOnce(&Obj) -> Result<T>) -> Result<T> {
    let docs = a.obj("Documents")?;
    if let Ok(doc) = docs.indexed("ItemByName", files::text(path)?) {
        let doc = typed(doc)?;
        ensure!(
            files::path(&doc, "ipt")? == path,
            "Open member path mismatch"
        );
        return op(&doc);
    }
    files::run(a, path, |x| op(x.d))
}
pub(super) fn inspect(a: &Obj, file: &Path) -> Result<Member> {
    with_document(a, file, Member::read)
        .with_context(|| format!("Check target member {}", file.display()))
}
pub(super) fn standard(a: &Obj, old: &Member, row: i32) -> Result<PathBuf> {
    with_document(a, &old.factory, |d| {
        clean(d)?;
        let f = definition(&d.obj("ComponentDefinition")?)?.obj("iPartFactory")?;
        let snap = snapshot_of(d, &f, row)?;
        ensure!(
            snap.sha256 == old.factory_sha256 && !snap.custom_factory,
            "Changed or custom factory"
        );
        let file = snap.cache_file()?;
        local_ipt(files::text(&file)?).context("Generate the standard member before switching")
    })
}

#[derive(Clone, Serialize)]
pub(super) struct Item {
    pub file: PathBuf,
    pub placement: Placement,
    pub key: String,
    pub assembly: bool,
    pub blocked: bool,
    pub model_state: String,
    pub structure: i32,
}
#[derive(Serialize)]
struct Owner {
    children: BTreeMap<String, Item>,
    relations: Value,
}
pub(super) struct Scene {
    pub version: String,
    pub sources: Sources,
    pub owners: BTreeMap<Route, PathBuf>,
    pub nodes: BTreeMap<Route, Item>,
    pub members: BTreeMap<PathBuf, Member>,
    pub relations: BTreeMap<Route, Value>,
    pub bom: Value,
}

fn owner(d: &Obj, members: &mut BTreeMap<PathBuf, Member>) -> Result<Owner> {
    let c = d.obj("ComponentDefinition")?;
    ensure!(
        c.obj("ModelStates")?.int("Count")? == 1,
        "Use a single model state for each IAM"
    );
    let occ = c.obj("Occurrences")?;
    let n = occ.int("Count")?;
    ensure!(
        (1..=4096).contains(&n),
        "Expected a nonempty assembly with at most 4096 occurrences per owner"
    );
    let mut children = BTreeMap::new();
    for i in 1..=n {
        let o = occ.item(i)?;
        let name = o.text("Name")?;
        ensure!(
            !o.flag("Suppressed")?,
            "Resolve suppressed occurrence {name} first"
        );
        let assembly = o.int("DefinitionDocumentType")? == ASSEMBLY;
        let def = o.obj("Definition")?;
        let child = typed(def.obj("Document")?)?;
        clean(&child).with_context(|| format!("Update referenced component {name}"))?;
        let file = files::path(&child, if assembly { "iam" } else { "ipt" })?;
        if !assembly && o.flag("IsiPartMember")? && !members.contains_key(&file) {
            let m = Member::read(&child).with_context(|| format!("Inspect iPart {name}"))?;
            members.insert(file.clone(), m);
        }
        let mut structure = o.int("BOMStructure")?;
        if structure == 51969 {
            structure = def.int("BOMStructure")?;
        }
        let blocked = o.flag("Adaptive")?
            || o.flag("IsPatternElement")?
            || o.flag("IsSubstituteOccurrence")?
            || (assembly && o.flag("Flexible")?)
            || !(matches!(structure, 51969 | 51970) || (assembly && structure == 51971));
        let node = Item {
            file,
            assembly,
            placement: Placement::read(&o)?,
            key: sketch_guard::key(&o)?,
            structure,
            blocked,
            model_state: o.text("ActiveModelState")?,
        };
        ensure!(
            children.insert(name, node).is_none(),
            "Duplicate occurrence name"
        );
    }
    let map = children
        .iter()
        .map(|(n, i)| (n.clone(), i.placement.clone()))
        .collect();
    let state = AssemblyState::read(
        &c,
        children.first_key_value().context("Empty assembly")?.0,
        map,
    )?;
    Ok(Owner {
        children,
        relations: json!([state.constraints, state.joints]),
    })
}
impl Scene {
    pub fn read(d: &Obj) -> Result<Self> {
        clean(d).context("Update and save the assembly first")?;
        let version = d.obj("ComponentDefinition")?.text("ModelGeometryVersion")?;
        let mut scene = Self {
            version,
            sources: Sources::new(),
            owners: BTreeMap::new(),
            nodes: BTreeMap::new(),
            members: BTreeMap::new(),
            relations: BTreeMap::new(),
            bom: Value::Null,
        };
        let root = files::path(d, "iam")?;
        let mut cache = BTreeMap::new();
        let docs = d.obj("AllReferencedDocuments")?;
        let count = docs.int("Count")?;
        ensure!(count <= 1024, "More than 1024 dependent documents");
        for i in 0..=count {
            let doc = if i == 0 {
                d.clone()
            } else {
                typed(docs.item(i)?)?
            };
            clean(&doc).context("A referenced file is dirty or needs updating")?;
            let file = PathBuf::from(local(&doc.text("FullFileName")?, &["iam", "ipt"])?);
            pin(&mut scene.sources, &file, &files::digest(&file)?)?;
            if kind(&doc)? == ASSEMBLY {
                let state = owner(&doc, &mut scene.members)
                    .with_context(|| format!("Read owner {}", file.display()))?;
                ensure!(
                    cache.insert(file, state).is_none(),
                    "Multiple documents reference the same IAM file"
                );
            }
        }
        for m in scene.members.values() {
            m.pin(&mut scene.sources)?;
        }
        scene.expand(&cache, &root, Route::new())?;
        scene.bom = bom::read(d)?;
        clean(d)?;
        ensure!(
            d.obj("ComponentDefinition")?.text("ModelGeometryVersion")? == scene.version,
            "Assembly changed during inspection"
        );
        Ok(scene)
    }
    fn expand(&mut self, cache: &BTreeMap<PathBuf, Owner>, file: &Path, path: Route) -> Result<()> {
        ensure!(path.len() < 24, "Cycle or excessive nesting");
        self.owners.insert(path.clone(), file.to_owned());
        let owner = cache
            .get(file)
            .context("A referenced assembly did not resolve")?;
        self.relations.insert(path.clone(), owner.relations.clone());
        for (name, item) in &owner.children {
            ensure!(
                self.nodes.len() < 4096 && self.sources.contains_key(&item.file),
                "Excessive or unresolved occurrences"
            );
            let mut p = path.clone();
            p.push(name.clone());
            self.nodes.insert(p.clone(), item.clone());
            if item.assembly {
                self.expand(cache, &item.file, p)?;
            }
        }
        Ok(())
    }
    pub fn member(&self, path: &[String]) -> Result<&Member> {
        let node = self
            .nodes
            .get(path)
            .with_context(|| format!("Occurrence path not found: {path:?}"))?;
        self.members
            .get(&node.file)
            .context("Select a linked iPart leaf")
    }
    pub fn aliases(&self, member: &Member) -> Vec<Route> {
        self.nodes
            .iter()
            .filter(|(_, v)| v.file == member.file)
            .map(|(k, _)| k.clone())
            .collect()
    }
    pub fn editable(&self, path: &[String]) -> Result<()> {
        for n in 1..=path.len() {
            ensure!(
                !self.nodes[&path[..n]].blocked,
                "Pattern, adaptive, flexible, substitute or unsupported BOM structure at {:?}",
                &path[..n]
            );
        }
        Ok(())
    }
    pub fn signature(&self) -> Result<String> {
        Ok(hash(&serde_json::to_vec(&(
            self.nodes.iter().collect::<Vec<_>>(),
            self.relations.iter().collect::<Vec<_>>(),
            &self.members,
        ))?))
    }
    pub fn audit(&self) -> Result<Value> {
        let data = self
            .nodes
            .iter()
            .filter_map(|(path, n)| {
                self.members
                    .get(&n.file)
                    .map(|m| json!({"path":path,"member":m,"key":n.key,"placement":n.placement}))
            })
            .collect::<Vec<_>>();
        Ok(
            json!({"source":self.owners[&Route::new()],"geometry_version":self.version,"layout_sha256":self.signature()?,
            "occurrences":self.nodes.len(),"iparts":data,"source_sha256":self.sources,"bom":self.bom}),
        )
    }
}
