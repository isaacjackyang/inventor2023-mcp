//! Follow native reference entities. Names and browser paths are display-only.
//! A derived body can depend on every feature in its unordered contributor set.
use super::*;

pub(super) struct Source {
    pub(super) doc: Obj,
    label: Value,
    geometry: String,
    document_id: String,
    dirty: bool,
}

impl Source {
    pub(super) fn row(&self) -> &Value {
        &self.label
    }

    pub(super) fn verify(&self) -> Result<()> {
        ensure!(
            id(&self.doc)? == self.document_id
                && self.doc.flag("Dirty")? == self.dirty
                && self
                    .doc
                    .obj("ComponentDefinition")?
                    .text("ModelGeometryVersion")?
                    == self.geometry,
            "Source document changed during dependency inspection"
        );
        Ok(())
    }
}

fn descriptor_source(descriptor: &Obj) -> Result<Obj> {
    ensure!(
        !descriptor.flag("ReferenceSuppressed")?
            && !descriptor.flag("ReferenceMissing")?
            && !descriptor.flag("ReferenceDisabled")?
            && !descriptor.flag("ReferenceInternalNameDifferent")?,
        "Missing, suppressed, disabled or replaced source. No link inferred"
    );
    typed(descriptor.obj("ReferencedDocument")?)
}

fn parameter_source(entity: &Obj) -> Result<Obj> {
    let mut owner = entity.obj("Parent")?;
    for _ in 0..5 {
        if let Ok(doc) = owner.obj("Document") {
            return typed(doc);
        }
        if matches!(kind(&owner), Ok(PART | ASSEMBLY)) {
            return typed(owner);
        }
        owner = owner.obj("Parent")?;
    }
    bail!("Could not resolve source parameter document")
}

impl ModelGraph {
    fn source(&mut self, active_part: &Obj, doc: Obj) -> Result<usize> {
        ensure!(!doc.same(active_part)?, "Reference resolves to active part");
        for (n, source) in self.sources.iter().enumerate() {
            if source.doc.same(&doc)? {
                return Ok(n);
            }
        }
        let n = self.sources.len();
        ensure!(n < 16, "More than 16 source documents");
        let ty = kind(&doc)?;
        ensure!(matches!(ty, PART | ASSEMBLY), "Unsupported source document");
        let c = doc.obj("ComponentDefinition")?;
        let document_id = id(&doc)?;
        let dirty = doc.flag("Dirty")?;
        let geometry = c.text("ModelGeometryVersion")?;
        let label = json!({"source_document":n+1,"document_id":document_id,
            "name":doc.text("DisplayName")?, "dirty":dirty,"requires_update":doc.flag("RequiresUpdate")?,
            "geometry_version":geometry,"type":if ty==PART{"part"}else{"assembly"}});
        if ty == PART {
            self.index_part(&c, Some(n))?;
        }
        self.sources.push(Source {
            doc,
            label,
            geometry,
            document_id,
            dirty,
        });
        Ok(n)
    }

    fn external_link(
        &mut self,
        doc: usize,
        other: &Obj,
        target: usize,
        relation: &str,
    ) -> Result<()> {
        let j = self.lookup(other)?;
        ensure!(
            self.nodes[j].document == Some(doc),
            "Native source does not belong to the referenced document"
        );
        connect_nodes(&mut self.links, j, target, relation);
        Ok(())
    }

    fn body(&mut self, doc: usize, body: &Obj, target: usize, relation: &str) -> Result<()> {
        self.external_link(
            doc,
            &body.obj("CreatedByFeature")?,
            target,
            &format!("{relation}.CreatedByFeature"),
        )?;
        let members = body.obj("AffectedByFeatures")?;
        let n = members.int("Count")?;
        ensure!(
            (1..=2048).contains(&n),
            "Unsupported number of source body contributors"
        );
        for k in 1..=n {
            self.input_time()?;
            let key = format!("{relation}.AffectedByFeatures[{k}]");
            if let Err(error) = members
                .item(k)
                .and_then(|item| self.external_link(doc, &item, target, &key))
            {
                self.warn(target, &key, error);
            }
        }
        Ok(())
    }

    fn occurrence(&mut self, doc: usize, o: &Obj) -> Result<()> {
        if self.lookup(o).is_ok() {
            return Ok(());
        }
        ensure!(
            self.nodes.len() < 2048,
            "Model exceeds 2048 indexed objects"
        );
        ensure!(
            kind(&self.sources[doc].doc)? == ASSEMBLY
                && o.obj("Parent")?
                    .obj("Document")?
                    .same(&self.sources[doc].doc)?,
            "Occurrence is not a native member of the source assembly"
        );
        let node = Node {
            kind: ImpactGroup::Features,
            document: Some(doc),
            object: o.clone(),
            name: o.text("Name")?,
            health: o.int("HealthStatus").ok(),
            collection: "Occurrences",
        };
        self.addresses.insert(address(o)?, self.nodes.len());
        self.nodes.push(node);
        Ok(())
    }

    fn connect_entity(
        &mut self,
        doc: usize,
        entity: &Obj,
        target: usize,
        relation: &str,
    ) -> Result<()> {
        match entity.int("Type")? {
            67118896 => self.body(doc, entity, target, relation),
            83945216 => {
                let bodies = entity.obj("SurfaceBodies")?;
                let n = bodies.int("Count")?;
                ensure!(
                    (1..=512).contains(&n),
                    "Unexpected referenced surface body count"
                );
                for j in 1..=n {
                    self.input_time()?;
                    self.body(
                        doc,
                        &bodies.item(j)?,
                        target,
                        &format!("{relation}.SurfaceBodies[{j}]"),
                    )?;
                }
                Ok(())
            }
            67113776 => {
                self.occurrence(doc, entity)?;
                self.external_link(doc, entity, target, relation)
            }
            67119408 => self.external_link(
                doc,
                &entity.obj("CreatedByFeature")?,
                target,
                &format!("{relation}.CreatedByFeature"),
            ),
            67120176 | 67120432 => {
                let faces = entity.obj("Faces")?;
                let n = faces.int("Count")?;
                ensure!(
                    (1..=128).contains(&n),
                    "Unexpected projected adjacency count"
                );
                for k in 1..=n {
                    self.input_time()?;
                    self.external_link(
                        doc,
                        &faces.item(k)?.obj("CreatedByFeature")?,
                        target,
                        &format!("{relation}.Faces[{k}].CreatedByFeature"),
                    )?;
                }
                Ok(())
            }
            _ if self.lookup(entity).is_ok() => self.external_link(doc, entity, target, relation),
            _ => {
                let parent = entity.obj("Parent")?;
                let k = self.lookup(&parent)?;
                ensure!(
                    matches!(
                        self.nodes[k].kind,
                        ImpactGroup::Sketches | ImpactGroup::Paths
                    ),
                    "Unsupported external geometry"
                );
                self.external_link(doc, &parent, target, &format!("{relation}.Parent"))
            }
        }
    }

    fn trace_reference(&mut self, d: &Obj, i: usize) -> Result<()> {
        let node = &self.nodes[i];
        if node.collection == "Occurrences" {
            return Ok(());
        }
        let object = node.object.clone();
        match node.kind {
            ImpactGroup::Features => {
                if object.int("Type")? != 83921152 {
                    return Ok(());
                }
            }
            ImpactGroup::Parameters => {
                if object.int("Type")? != 50412544 {
                    return Ok(());
                }
                let entity = object.obj("ReferencedEntity")?;
                let doc = self.source(d, parameter_source(&entity)?)?;
                return self.external_link(doc, &entity, i, "DerivedParameter.ReferencedEntity");
            }
            ImpactGroup::CoordinateSystems => return Ok(()),
            _ => {
                if !object.flag("HasReferenceComponent")? {
                    return Ok(());
                }
            }
        }
        let component = object.obj("ReferenceComponent")?;
        ensure!(
            matches!(component.int("Type")?, 83928832 | 83930368),
            "Unsupported reference component"
        );
        ensure!(
            component.flag("LinkedToFile")? && !component.flag("SuppressLinkToFile")?,
            "Derived source link broken or suppressed"
        );
        let descriptor = component.obj("ReferencedDocumentDescriptor")?;
        let source = descriptor_source(&descriptor)?;
        let entity = object
            .obj("ReferencedEntity")
            .context("Derived source consumed or unavailable")?;
        let doc = self.source(d, source)?;
        self.connect_entity(doc, &entity, i, "ReferenceComponent.ReferencedEntity")
    }

    fn trace_proxy(&mut self, d: &Obj, i: usize, proxy: Obj) -> Result<()> {
        let occurrence = proxy.obj("ContainingOccurrence")?;
        let doc = descriptor_source(&occurrence.obj("ReferencedDocumentDescriptor")?)?;
        let native = proxy.obj("NativeObject")?;
        let source = self.source(d, doc)?;
        self.connect_entity(source, &native, i, "ProjectedEntity.NativeObject")
    }

    pub(super) fn follow_sources(&mut self, d: &Obj) {
        // Indexing a source may add its own reference features or further projections.
        let mut i = 0;
        while i < self.nodes.len() || !self.projected.is_empty() {
            if self.input_time().is_err() {
                self.global_issue(
                    "ExternalReferences",
                    "Source inspection time budget reached",
                );
                break;
            }
            if let Some((consumer, proxy)) = self.projected.pop_front() {
                if let Err(e) = self.trace_proxy(d, consumer, proxy) {
                    self.warn(consumer, "ProjectedEntity.NativeObject", e);
                }
            } else {
                if let Err(e) = self.trace_reference(d, i) {
                    self.warn(i, "ReferencedEntity", e);
                }
                i += 1;
            }
        }
    }
}
