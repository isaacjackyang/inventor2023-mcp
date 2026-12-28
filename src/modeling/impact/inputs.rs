//! Recover native selections from a consumer's definition. An edge has no
//! single producer. Record its individual adjacent faces instead.
use super::*;

// Inventor 2023 ObjectTypeEnum. Use only members supported by the specific
// interface. An optional missing selection is different from a COM failure.
fn inputs(kind: i32) -> &'static [&'static str] {
    match kind {
        83909120 => &["ChamferedEdges"],               // ChamferFeature
        83909632 => &["ParentFeatures", "AxisEntity"], // CircularPatternFeature
        83910144 => &["Profile", "AxisEntity"],        // CoilFeature
        83910656 => &[
            "Definition.Profile",
            "Definition.Extent",
            "Definition.ExtentTwo",
        ], // ExtrudeFeature
        83911680 => &["FilletDefinition"],             // FilletFeature
        83912192 => &["PlacementDefinition", "Extent"], // HoleFeature
        83912704 => &["Sections", "LoftType"],         // LoftFeature
        83913216 => &["ParentFeatures", "MirrorPlaneEntity"], // MirrorFeature
        83913728 => &["ParentFeatures", "XDirectionEntity", "YDirectionEntity?"], // RectangularPatternFeature
        83914240 => &["Profile", "AxisEntity", "Extent", "ExtentTwo"],            // RevolveFeature
        83914752 => &["Definition.ProfileCurves", "Definition.AffectedBody?"],    // RibFeature
        83915264 => &["Definition.InputFaces"],                                   // ShellFeature
        83915776 => &["SplitTool"],                                               // SplitFeature
        83916288 => &["Profile", "Path", "SweepGuide"],                           // SweepFeature
        83916800 => &["ThreadedFace", "StartEdge"],                               // ThreadFeature
        83952640 => &["Image.Parent", "Face.CreatedByFeature"],                   // DecalFeature
        83953152 => &["InputFaces"],       // DeleteFaceFeature
        83967744 => &["Definition.Faces"], // MoveFaceFeature
        84050432 => &["Definition.GeneratrixCurves"], // RuledSurfaceFeature
        83953664 => &["Profile"],          // EmbossFeature
        83955200 => &["InputFaces"],       // ThickenFeature
        83964672 => &["BoundaryPatchLoops"], // BoundaryPatchFeature
        84001536 => &["ToolBodies"],       // CombineFeature
        84002048 => &["Definition.SurfaceBodies"], // MoveFeature
        84010240 => &[
            "PartBody",
            "WorkpieceBody",
            "RunoffSurfaces",
            "HolePatches",
            "Inserts",
        ], // CoreCavityFeature
        _ => &[],
    }
}

impl ModelGraph {
    pub(super) fn inspect_feature_inputs(&mut self, i: usize) -> Result<()> {
        let f = self.nodes[i].object.clone();
        let kind = f.int("Type")?;
        if self.recover_inputs && self.nodes[i].document.is_none() && history::candidate(kind) {
            return Ok(());
        }
        for &key in inputs(kind) {
            self.input_time()?;
            if let Err(e) = self.feature_input(i, &f, key) {
                self.warn(i, key, format!("{e:#}"));
            }
        }
        Ok(())
    }

    pub(super) fn input_time(&self) -> Result<()> {
        ensure!(
            self.started.elapsed().as_secs() < 36,
            "Inspection time budget reached"
        );
        Ok(())
    }

    fn feature_input(&mut self, i: usize, f: &Obj, key: &str) -> Result<()> {
        match key {
            "BoundaryPatchLoops" => {
                let loops = f.obj("Definition")?.obj(key)?;
                self.members(
                    i,
                    &loops,
                    "Definition.BoundaryPatchLoops",
                    512,
                    |g, member, ev| {
                        g.selection(
                            i,
                            &member.obj("BoundaryPath")?,
                            &format!("{ev}.BoundaryPath"),
                            0,
                        )
                    },
                )
            }
            "PartBody" | "WorkpieceBody" | "RunoffSurfaces" | "HolePatches" | "Inserts" => {
                let def = f.obj("Definition")?;
                let bodies = match key {
                    "PartBody" | "WorkpieceBody" => vec![def.obj(key)?],
                    _ => part::mold_input_bodies(&def, key)?,
                };
                ensure!(
                    key != "RunoffSurfaces" || !bodies.is_empty(),
                    "Missing runoff surfaces"
                );
                for (n, body) in bodies.iter().enumerate() {
                    self.input_time()?;
                    let ev = format!("Definition.{key}[{}]", n + 1);
                    if let Err(e) = self.selection(i, body, &ev, 0) {
                        self.warn(i, &ev, format!("{e:#}"));
                    }
                }
                Ok(())
            }
            "LoftType" => match f.int("LoftType")? {
                60929 => Ok(()),
                60930 => self.selection(i, &f.obj("LoftRails")?, "LoftRails", 0),
                60931 | 60932 => self.selection(i, &f.obj("Centerline")?, "Centerline", 0),
                t => bail!("Unknown loft type {t}"),
            },
            "SweepGuide" => {
                let def = f.obj("Definition")?;
                match def.int("SweepType")? {
                    104449 => Ok(()),
                    104450 => self.selection(i, &def.obj("GuideRail")?, "Definition.GuideRail", 0),
                    104451 => {
                        self.selection(i, &def.obj("GuideSurface")?, "Definition.GuideSurface", 0)
                    }
                    t => bail!("Unknown sweep type {t}"),
                }
            }
            "FilletDefinition" => {
                let def = f.obj(key)?;
                match def.int("FilletType")? {
                    61697 => {
                        let n = def.int("EdgeSetCount")?;
                        ensure!(
                            (1..=512).contains(&n),
                            "Unexpected fillet edge set count {n}"
                        );
                        for k in 1..=n {
                            self.input_time()?;
                            let ev = format!("FilletDefinition.EdgeSetItem[{k}].Edges");
                            if let Err(e) = def
                                .indexed("EdgeSetItem", k)
                                .and_then(|s| s.obj("Edges"))
                                .and_then(|edges| self.selection(i, &edges, &ev, 0))
                            {
                                self.warn(i, &ev, format!("{e:#}"));
                            }
                        }
                        Ok(())
                    }
                    61698 => self.fields(
                        i,
                        &def.obj("FaceSet")?,
                        "FilletDefinition.FaceSet",
                        &["FacesOne", "FacesTwo"],
                        0,
                    ),
                    61699 => self.fields(
                        i,
                        &def.obj("FullRoundSet")?,
                        "FilletDefinition.FullRoundSet",
                        &["SideFacesOne", "CenterFaces", "SideFacesTwo"],
                        0,
                    ),
                    t => bail!("Unknown fillet type {t}"),
                }
            }
            _ => {
                let mut current = f.clone();
                for prop in key.split('.') {
                    if prop == "ExtentTwo" && !current.flag("IsTwoDirectional")? {
                        return Ok(());
                    }
                    if let Some(prop) = prop.strip_suffix('?') {
                        let Some(obj) = current.optional(prop)? else {
                            return Ok(());
                        };
                        current = obj;
                    } else {
                        current = current.obj(prop)?;
                    }
                }
                self.selection(i, &current, key.trim_end_matches('?'), 0)
            }
        }
    }

    fn fields(
        &mut self,
        i: usize,
        object: &Obj,
        key: &str,
        names: &[&str],
        depth: u8,
    ) -> Result<()> {
        for &name in names {
            self.input_time()?;
            let ev = format!("{key}.{name}");
            if let Err(e) = object
                .obj(name)
                .and_then(|item| self.selection(i, &item, &ev, depth + 1))
            {
                self.warn(i, &ev, format!("{e:#}"));
            }
        }
        Ok(())
    }

    fn members(
        &mut self,
        i: usize,
        list: &Obj,
        key: &str,
        max: i32,
        mut read: impl FnMut(&mut Self, &Obj, &str) -> Result<()>,
    ) -> Result<()> {
        let n = list.int("Count")?;
        ensure!((1..=max).contains(&n), "Unsupported {key} count {n}");
        for slot in 1..=n {
            self.input_time()?;
            let ev = format!("{key}[{slot}]");
            if let Err(e) = list.item(slot).and_then(|m| read(self, &m, &ev)) {
                self.warn(i, &ev, format!("{e:#}"));
            }
        }
        Ok(())
    }

    fn selection(&mut self, i: usize, obj: &Obj, key: &str, depth: u8) -> Result<()> {
        self.input_time()?;
        ensure!(depth < 10, "Deep or cyclic native selection");
        if let Ok(source) = self.lookup(obj) {
            connect_nodes(&mut self.links, source, i, key);
            return Ok(());
        }
        let kind = obj.int("Type")?;
        let fields: &[&str] = match kind {
            // EdgeCollection, FaceCollection, Faces, SurfaceBodies, Edges,
            // PartFeaturesEnumerator, ObjectCollection, ObjectsEnumerator,
            // Path and LoftRails can contain different kinds of references.
            28928 | 40704 | 67118592 | 67121456 | 1073963056 | 83917312 | 2130706443
            | 2130706450 | 83942400 | 83977216 => {
                return self.members(i, obj, key, 4096, |g, item, ev| {
                    g.selection(i, item, ev, depth + 1)
                });
            }
            67120176 => &["Faces"],                       // Edge
            67119664 => &["Edges"],                       // EdgeLoop
            67118896 | 67119408 => &["CreatedByFeature"], // SurfaceBody / Face
            83945216 => &["SurfaceBodies"],               // WorkSurface
            83942656 => &["SketchEntity"],                // PathEntity
            83977472 => &["Rail"],                        // LoftRail
            83966720 => &["HoleCenterPoints"],
            83966976 => &["Plane", "ReferenceEntityOne", "ReferenceEntityTwo"],
            83967232 => &["Plane", "ConcentricReference"],
            83967488 => &["Point", "Direction"],
            83918848 => &["ToEntity"],
            83919104 => &["Terminator"],
            83919360 => &["FromFace", "ToFace"],
            84072960 => &["FromFace"],
            83917824 | 83918080 | 83918336 | 83919616 => return Ok(()), // numeric or unbounded extent
            _ => {
                // A profile, point or curve belongs to an indexed sketch.
                // Never infer ownership from a display name or an external proxy.
                let parent = self.lookup(&obj.obj("Parent")?)?;
                ensure!(
                    matches!(
                        self.nodes[parent].kind,
                        ImpactGroup::Sketches | ImpactGroup::Paths
                    ),
                    "Unsupported native input type {kind}"
                );
                connect_nodes(&mut self.links, parent, i, &format!("{key}.Parent"));
                return Ok(());
            }
        };
        self.fields(i, obj, key, fields, depth)
    }

    // AffectedByFeatures is unordered. Only add producer -> consumer links,
    // never a sequence between sibling operations sharing the same material.
    pub(super) fn inspect_material(&mut self, c: &Obj) -> Result<()> {
        let bodies = c.obj("SurfaceBodies")?;
        let n = bodies.int("Count")?;
        ensure!((0..=2048).contains(&n), "Too many material bodies");
        for index in 1..=n {
            self.input_time()?;
            let ev = format!("SurfaceBodies[{index}].CreatedByFeature");
            let result = (|| -> Result<()> {
                let body = bodies.item(index)?;
                if !body.flag("IsSolid")? {
                    return Ok(());
                }
                let maker = self.lookup(&body.obj("CreatedByFeature")?)?;
                let members = body.obj("AffectedByFeatures")?;
                let count = members.int("Count")?;
                ensure!(
                    (1..=2048).contains(&count),
                    "Unsupported affected feature count {count}"
                );
                let mut affected = BTreeSet::new();
                for j in 1..=count {
                    self.input_time()?;
                    match members.item(j).and_then(|m| self.lookup(&m)) {
                        Ok(id) => {
                            affected.insert(id);
                        }
                        Err(e) => self.warn(maker, &ev, format!("AffectedByFeatures[{j}]: {e:#}")),
                    }
                }
                ensure!(affected.contains(&maker), "Unconfirmed body creator");
                for target in affected {
                    connect_nodes(
                        &mut self.links,
                        maker,
                        target,
                        &format!("{ev} -> AffectedByFeatures"),
                    );
                }
                Ok(())
            })();
            if let Err(e) = result {
                self.global_issue(&ev, e);
            }
        }
        Ok(())
    }
}
