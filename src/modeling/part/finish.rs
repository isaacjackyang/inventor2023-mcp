use super::*;

request!(MarkStyles{document_id:String,offset:Option<u32>});
request!(MarkSet{
    sketch:String,
    /// Exact document style name. Omit to use the document's active mark style.
    style:Option<String>,
    curves:Option<Vec<EntityRef>>,
    /// 1-based indices in the sketch TextBoxes collection.
    text_boxes:Option<Vec<i32>>
});
request!(MarkPart{name:String,groups:Vec<MarkSet>});
request!(PartDecal{
    name:String,body:i32,face:i32,sketch:String,
    /// 1-based SketchImages index, not an external path.
    image:i32,wrap:Option<bool>,chain_faces:Option<bool>
});

fn style_info(st: &Obj) -> Result<Value> {
    Ok(
        json!({"name":st.text("Name")?,"internal_name":st.text("InternalName")?,
        "depth":match st.int("MarkDepthType")?{122369=>"through",122370=>"surface",_=>"unknown"},
        "text":match st.int("MarkTextType")?{122113=>"outline",122114=>"stroke",_=>"unknown"},
        "front_layer":st.text("FrontLayerName")?,"back_layer":st.text("BackLayerName")?}),
    )
}
pub fn mark_styles(a: &Obj, p: MarkStyles) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let mut out = inspect::page(&d.obj("MarkStyles")?, p.offset, style_info)?;
    out["active"] = json!(d.obj("ActiveMarkStyle")?.text("Name")?);
    out["document_id"] = json!(p.document_id);
    out["geometry_version"] = json!(d.obj("ComponentDefinition")?.text("ModelGeometryVersion")?);
    Ok(out)
}
fn resolve_style(d: &Obj, name: &Option<String>) -> Result<Obj> {
    let Some(name) = name else {
        return d.obj("ActiveMarkStyle");
    };
    let all = d.obj("MarkStyles")?;
    for i in 1..=all.int("Count")? {
        let style = all.item(i)?;
        if style.text("Name")? == *name {
            return Ok(style);
        }
    }
    bail!("Unknown mark style '{name}'. List inventor_mark_styles first")
}

impl MarkSet {
    fn selections(&self) -> impl Iterator<Item = (&'static str, i32)> + '_ {
        self.curves
            .iter()
            .flatten()
            .map(|c| (c.kind.collection(), c.index))
            .chain(self.text_boxes.iter().flatten().map(|&i| ("TextBoxes", i)))
    }
    pub(in crate::modeling) fn check(groups: &[Self], s: &mut Symbols) -> Result<()> {
        ensure!(
            (1..=128).contains(&groups.len()),
            "Select 1-128 mark groups"
        );
        let mut unique = HashSet::new();
        for g in groups {
            s.needs("sketch", &g.sketch)?;
            if let Some(style) = &g.style {
                label(style)?
            }
            if let Some(curves) = &g.curves {
                route::planar_curves(curves)?;
            }
            if let Some(ids) = &g.text_boxes {
                indices(ids)?;
            }
            ensure!(
                g.selections().next().is_some(),
                "Select curves or text boxes for each mark"
            );
            for (kind, i) in g.selections() {
                ensure!(
                    unique.insert((g.sketch.to_lowercase(), kind, i)),
                    "Repeated mark geometry across groups"
                );
                ensure!(unique.len() <= 512, "Select up to 512 mark entities");
            }
        }
        s.budget += unique.len();
        Ok(())
    }
    pub(in crate::modeling) fn apply(
        x: &Ctx<'_>,
        groups: &[Self],
        edit: Option<&Obj>,
    ) -> Result<(Obj, Value)> {
        let all = x.features()?.obj("MarkFeatures")?;
        let mut definition: Option<Obj> = None;
        let mut expected = vec![];
        for g in groups {
            let style = resolve_style(x.d, &g.style)?;
            let sk = x.sketch(&g.sketch)?;
            let geoms = x.collection()?;
            let mut entities = vec![];
            for (coll, i) in g.selections() {
                let e = sk.obj(coll)?.item(i)?;
                geoms.call("Add", vec![e.as_arg()])?;
                entities.push(e);
            }
            let args = vec![geoms.as_arg(), style.as_arg()];
            if let Some(def) = &definition {
                def.make("AddGeometrySet", args)?;
            } else {
                definition = Some(all.make("CreateMarkDefinition", args)?);
            }
            expected.push((style.text("Name")?, entities));
        }
        let def = definition.context("No mark geometry")?;
        let f = if let Some(mark) = edit {
            mark.set_ref("Definition", &def)?;
            mark.clone()
        } else {
            all.make("Add", vec![def.as_arg()])?
        };
        let actual = f.obj("Definition")?;
        ensure!(
            actual.int("MarkGeometrySetCount")? as usize == expected.len(),
            "Mark group count changed"
        );
        let mut rows = vec![];
        for (i, (style, mut entities)) in expected.into_iter().enumerate() {
            let set = actual.make("MarkGeometrySetItem", vec![(i as i32 + 1).into()])?;
            let used = set.obj("Geometries")?;
            let n = used.int("Count")?;
            ensure!(
                set.obj("Style")?.text("Name")? == style && n as usize == entities.len(),
                "Mark style or selection count changed"
            );
            for j in 1..=n {
                let entity = used.item(j)?;
                let mut found = None;
                for (k, requested) in entities.iter().enumerate() {
                    if requested.same(&entity)? {
                        found = Some(k);
                        break;
                    }
                }
                entities.swap_remove(found.context("Mark geometry changed")?);
            }
            rows.push(json!({"sketch":groups[i].sketch,"style":style,"count":n}));
        }
        Ok((f, json!({"groups":rows})))
    }
}
impl MarkPart {
    pub(in crate::modeling) fn validate(&self, s: &mut Symbols) -> Result<()> {
        MarkSet::check(&self.groups, s)?;
        s.add("feature", &self.name)
    }
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let (f, details) = MarkSet::apply(x, &self.groups, None)?;
        finish(f, &self.name, details)
    }
}
impl PartDecal {
    pub(in crate::modeling) fn validate(&self, s: &mut Symbols) -> Result<()> {
        index(self.body)?;
        index(self.face)?;
        index(self.image)?;
        s.needs("sketch", &self.sketch)?;
        s.add("feature", &self.name)
    }
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let img = x
            .sketch(&self.sketch)?
            .obj("SketchImages")?
            .item(self.image)?;
        let face = x.body(self.body)?.obj("Faces")?.item(self.face)?;
        // A decal can regenerate the target face and return another COM wrapper.
        // Capture both identifiers before Add, while the selected face is valid.
        let original_name = face.text("InternalName")?;
        let original_key = face.int("TransientKey")?;
        let (wrap, chain) = (self.wrap.unwrap_or(false), self.chain_faces.unwrap_or(true));
        let f = x.features()?.obj("DecalFeatures")?.make(
            "Add",
            vec![img.as_arg(), face.as_arg(), wrap.into(), chain.into()],
        )?;
        let actual = f.obj("Face")?;
        let same_face = actual.same(&face)?
            || (!original_name.is_empty()
                && actual.text("InternalName")? == original_name
                && actual.int("TransientKey")? == original_key);
        ensure!(
            f.obj("Image")?.same(&img)?
                && same_face
                && f.flag("WrapFace")? == wrap
                && f.flag("ChainFaces")? == chain,
            "Decal image, face or projection changed"
        );
        finish(
            f,
            &self.name,
            json!({"sketch":self.sketch,"image":self.image,"image_name":img.text("Name")?,"wrap":wrap,"chain_faces":chain}),
        )
    }
}

/// Specify a new embedded picture or select an already embedded image.
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "source", rename_all = "snake_case", deny_unknown_fields)]
pub enum DecalImage {
    /// Keep the original sketch. By default retain the old position and width.
    File {
        path: String,
        at: Option<P2>,
        width_mm: Option<f64>,
    },
    /// Reuse an existing SketchImage without changing it.
    Sketch { sketch: String, image: i32 },
}

request!(DecalRevision {
    replacement: DecalImage,
    /// If supplied, require this exact current SketchImage name before changing the decal.
    expected_image: Option<String>,
    wrap: Option<bool>,
    chain_faces: Option<bool>
});

impl DecalRevision {
    pub(in crate::modeling) fn validate(&self, s: &mut Symbols) -> Result<()> {
        if let Some(name) = &self.expected_image {
            label(name)?;
        }
        match &self.replacement {
            DecalImage::File { path, at, width_mm } => {
                local(path, &["png", "jpg", "jpeg", "bmp"])?;
                if let Some(point) = at {
                    check::coord(*point)?;
                }
                if let Some(width) = width_mm {
                    positive(*width)?;
                }
            }
            DecalImage::Sketch { sketch, image } => {
                s.needs("sketch", sketch)?;
                index(*image)?;
            }
        }
        Ok(())
    }

    pub(in crate::modeling) fn revise(&self, x: &Ctx<'_>, f: &Obj) -> Result<Value> {
        let previous = f.obj("Image")?;
        let old_name = previous.text("Name")?;
        ensure!(
            self.expected_image.as_ref().is_none_or(|n| *n == old_name),
            "Decal image changed"
        );
        let face = f.obj("Face")?;
        let face_name = face.text("InternalName")?;
        let face_key = face.int("TransientKey")?;
        let wrap = self.wrap.unwrap_or(f.flag("WrapFace")?);
        let chain = self.chain_faces.unwrap_or(f.flag("ChainFaces")?);
        let (image, sketch, slot, embedded) = match &self.replacement {
            DecalImage::File { path, at, width_mm } => {
                let path = local(path, &["png", "jpg", "jpeg", "bmp"])?;
                let sketch = previous.obj("Parent")?;
                let images = sketch.obj("SketchImages")?;
                let position = if let Some(point) = at {
                    x.p2(*point)?
                } else {
                    previous.obj("Position")?
                };
                let width = width_mm.unwrap_or(previous.number("Width")? * 10.);
                positive(width)?;
                let n = images.int("Count")?;
                let new = images.make(
                    "Add",
                    vec![path.as_str().into(), position.as_arg(), false.into()],
                )?;
                new.set("Width", width / 10.)?;
                ensure!(
                    !new.flag("LinkedToFile")?
                        && images.int("Count")? == n + 1
                        && images.item(n + 1)?.same(&new)?,
                    "Replacement image was not embedded"
                );
                (new, sketch, n + 1, true)
            }
            DecalImage::Sketch { sketch, image } => {
                let s = x.sketch(sketch)?;
                let new = s.obj("SketchImages")?.item(*image)?;
                (new, s, *image, false)
            }
        };
        let pos = image.obj("Position")?;
        let at = [pos.number("X")? * 10., pos.number("Y")? * 10.];
        let width = image.number("Width")? * 10.;
        if let DecalImage::File {
            at: p, width_mm, ..
        } = &self.replacement
        {
            let old = previous.obj("Position")?;
            let target = p.unwrap_or([old.number("X")? * 10., old.number("Y")? * 10.]);
            ensure!(
                (width - width_mm.unwrap_or(previous.number("Width")? * 10.)).abs() < 1e-5
                    && (at[0] - target[0]).abs() < 1e-5
                    && (at[1] - target[1]).abs() < 1e-5,
                "Decal placement changed"
            );
        }
        if !previous.same(&image)? {
            f.set_ref("Image", &image)?;
        }
        if wrap != f.flag("WrapFace")? {
            f.set("WrapFace", wrap)?;
        }
        if chain != f.flag("ChainFaces")? {
            f.set("ChainFaces", chain)?;
        }
        verify_redefinition(x, f)?;
        let actual = f.obj("Face")?;
        let placement = image.obj("Position")?;
        ensure!(
            (image.number("Width")? * 10. - width).abs() < 1e-5
                && (placement.number("X")? * 10. - at[0]).abs() < 1e-5
                && (placement.number("Y")? * 10. - at[1]).abs() < 1e-5,
            "Decal image moved during regeneration"
        );
        ensure!(
            (actual.same(&face)?
                || (!face_name.is_empty()
                    && actual.text("InternalName")? == face_name
                    && actual.int("TransientKey")? == face_key))
                && f.obj("Image")?.same(&image)?
                && sketch.obj("SketchImages")?.item(slot)?.same(&image)?
                && f.flag("WrapFace")? == wrap
                && f.flag("ChainFaces")? == chain,
            "Decal target, image or projection changed"
        );
        Ok(
            json!({"previous_image":old_name,"image_name":image.text("Name")?,"sketch":sketch.text("Name")?,
            "image":slot,"added_embedded_image":embedded,"at":at,"width_mm":width,
            "wrap":wrap,"chain_faces":chain,"face_internal_name":face_name}),
        )
    }
}
