//! A native IPT sketch is read in its own definition, never via a
//! transformed occurrence proxy. Lift the sketch basis into the IAM once.
use super::*;
use crate::modeling::isolation::files;
use std::path::Path;

#[derive(PartialEq)]
struct Level {
    identity: Value,
    context_key: String,
    path: String,
    sha256: String,
    version: String,
    revision: String,
}

pub(super) struct Source {
    pub(super) identity: Value,
    pose: Pose3,
    levels: Vec<Level>,
}

impl GuidePath {
    pub(in crate::modeling) fn check_nested_path(names: &[String]) -> Result<()> {
        ensure!(
            (2..=32).contains(&names.len()),
            "Supply 2-32 occurrence names from the root subassembly to a leaf IPT"
        );
        for name in names {
            check::label(name)?;
        }
        Ok(())
    }
}

pub(super) fn require_native(entity: &Obj) -> Result<()> {
    ensure!(
        !entity.flag("Reference")? && !entity.flag("HasReferenceComponent")?,
        "Use native part guide curves and points without projections or derived references"
    );
    Ok(())
}

// A point can be projected even when the spline itself is native. Keep its
// identity independent of position so moving a pole is a refresh, while
// replacing or reordering the defining points invalidates an existing link.
pub(super) fn check_spline_points(
    curve: &Obj,
    sketch: &Obj,
    frame: &Frame,
    kind: GuideKind,
    identity: &mut Value,
) -> Result<()> {
    let (count, getter) = match kind {
        GuideKind::ControlPointSpline => (curve.int("ControlPointCount")?, "ControlPoint"),
        GuideKind::Spline => (curve.int("FitPointCount")?, "FitPoint"),
        GuideKind::FixedSpline => return Ok(()),
        _ => bail!("Expected a part guide spline"),
    };
    ensure!((2..=256).contains(&count), "Use 2-256 native spline points");
    let mut points = Vec::with_capacity(count as usize);
    for i in 1..=count {
        let point = curve.indexed(getter, i)?;
        require_native(&point)?;
        ensure!(point.obj("Parent")?.same(sketch)?, "Foreign spline point");
        point_on_plane(frame, &point)?;
        points.push(key(&point)?);
    }
    ensure!(
        identity["start"] == points[0] && identity["end"] == points[points.len() - 1],
        "Part spline point order differs from its native endpoints"
    );
    identity["point_keys"] = json!(points);
    Ok(())
}

fn lift(pose: &Pose3, frame: Frame) -> Result<Frame> {
    check::coord(pose.shift)?;
    let [a, b, c] = pose.rotation;
    ensure!(
        [a, b, c].into_iter().all(|v| (dot(v, v) - 1.).abs() < 1e-8)
            && dot(a, b).abs() < 1e-9
            && select::distance(cross(a, b), c) < 1e-8,
        "Expected a right-handed rigid guide occurrence transform"
    );
    let origin = pose.point(frame.origin);
    check::coord(origin)?;
    let x = unit(pose.rotate(frame.x))?;
    let y = unit(pose.rotate(frame.y))?;
    let z = unit(cross(x, y))?;
    ensure!(
        dot(x, y).abs() < 1e-9 && select::distance(z, pose.rotate(frame.z)) < 1e-8,
        "Inconsistent guide normal in assembly space"
    );
    Ok(Frame { origin, x, y, z })
}

impl Level {
    fn read(native: &Obj, solved: &Obj, def: &Obj, names: &[String], leaf: bool) -> Result<Self> {
        let name = names.last().context("Missing part guide occurrence")?;
        let doc = typed(def.obj("Document")?)?;
        let expected = if leaf { PART } else { ASSEMBLY };
        let extension = if leaf { "ipt" } else { "iam" };
        ensure!(
            kind(&doc)? == expected && def.same(&doc.obj("ComponentDefinition")?)?,
            "Expected a native {extension} definition at {name}"
        );
        ensure!(
            native.flag("Enabled")?
                && native.flag("Grounded")?
                && !native.flag("Adaptive")?
                && !native.flag("IsPatternElement")?
                && (leaf || !native.flag("Flexible")?)
                && !crate::modeling::record::contains(native, crate::modeling::FRAME_LINK_TAG)?,
            "Use enabled, grounded, rigid, non-adaptive, non-patterned guides outside linked groups at {name}"
        );
        ensure!(
            OccPath::native(solved)?.0 == names,
            "Guide resolved in another assembly context at {name}"
        );
        let states = def.obj("ModelStates")?;
        let state = native.text("ActiveModelState")?;
        ensure!(
            !doc.flag("Dirty")?
                && !doc.flag("RequiresUpdate")?
                && states.int("Count")? == 1
                && !state.is_empty()
                && states.obj("ActiveModelState")?.text("Name")? == state,
            "Use a clean, updated, single-state guide at {name}"
        );
        if leaf {
            ensure!(
                doc.obj("File")?
                    .obj("ReferencedFileDescriptors")?
                    .int("Count")?
                    == 0,
                "Use a standalone IPT for the guide"
            );
        }
        let path = local(&doc.text("FullFileName")?, &[extension])?;
        let descriptor = native.obj("ReferencedDocumentDescriptor")?;
        let file = descriptor.obj("ReferencedFileDescriptor")?;
        ensure!(
            !file.flag("ReferenceMissing")?
                && !file.flag("ReferenceDisabled")?
                && !file.flag("ReferenceInternalNameDifferent")?
                && local(
                    &file.obj("ReferencedFile")?.text("FullFileName")?,
                    &[extension]
                )?
                .eq_ignore_ascii_case(&path),
            "Missing, disabled or mismatched guide reference at {name}"
        );
        let internal = doc.text("InternalName")?;
        ensure!(!internal.trim().is_empty(), "Missing guide file identity");
        // Keys belong to the owning definition. Identical child keys may occur
        // on different branches. Keep the full ordered chain, not a set.
        let identity = json!({"occurrence":name,"occurrence_key":key(native)?,
            "file_name":files::basename(Path::new(&path))?,"internal_name":internal,"model_state":state});
        Ok(Self {
            identity,
            context_key: key(solved)?,
            version: def.text("ModelGeometryVersion")?,
            revision: doc.text("DatabaseRevisionId")?,
            sha256: files::digest(Path::new(&path))?,
            path,
        })
    }
}

impl Source {
    fn read(x: &Ctx<'_>, names: &[String]) -> Result<(Self, Obj)> {
        ensure!(!names.is_empty(), "Missing part guide path");
        let mut levels = Vec::with_capacity(names.len());
        let (def, shift, rotation) =
            crate::modeling::datum::visit_assembly_path(x.c, names, |native, solved, def| {
                let n = levels.len() + 1;
                let level = Level::read(native, solved, def, &names[..n], n == names.len())?;
                levels.push(level);
                Ok(())
            })?;
        // Preserve the existing top-level identity byte for byte. Never put a
        // mutable file hash or a placement matrix in a persistent guide key.
        let mut identity = levels.last().context("Missing guide IPT")?.identity.clone();
        if levels.len() > 1 {
            identity["chain"] = json!(levels.iter().map(|l| &l.identity).collect::<Vec<_>>());
        }
        Ok((
            Self {
                identity,
                pose: Pose3 { shift, rotation },
                levels,
            },
            def,
        ))
    }

    pub(super) fn kind(&self) -> &'static str {
        if self.levels.len() > 1 {
            "nested_part_sketch"
        } else {
            "part_sketch"
        }
    }
    pub(super) fn in_assembly(&self, frame: Frame) -> Result<Frame> {
        lift(&self.pose, frame)
    }

    fn report(&self) -> Value {
        let leaf = &self.levels[self.levels.len() - 1];
        let mut report = json!({
            "occurrence":self.identity["occurrence"], "path":leaf.path, "sha256":leaf.sha256,
            "pose":{"translation_mm":self.pose.shift,"rotation":self.pose.rotation}
        });
        if self.levels.len() > 1 {
            report["chain"] = json!(
                self.levels
                    .iter()
                    .map(|l| json!({
                        "occurrence":l.identity["occurrence"], "context_key":l.context_key,
                        "path":l.path, "sha256":l.sha256
                    }))
                    .collect::<Vec<_>>()
            );
        }
        report
    }
}

impl GuidePath {
    pub(in crate::modeling) fn part_frame_report(
        &self,
        x: &Ctx<'_>,
        occurrence: &[String],
    ) -> Result<Value> {
        self.validate()?;
        ensure!(
            kind(x.d)? == ASSEMBLY && !x.d.flag("RequiresUpdate")?,
            "Update the root assembly before reading the part guide"
        );
        let version = x.c.text("ModelGeometryVersion")?;
        let (source, def) = Source::read(x, occurrence)?;
        let sketch = def.obj("Sketches")?.item(self.sketch.as_str())?;
        ensure!(
            !sketch.flag("HasReferenceComponent")?,
            "Use a native, non-derived part guide sketch"
        );
        let mut report = self.resolve_sketch(x, &sketch, Some(&source))?.report;
        let (now, owner) = Source::read(x, occurrence)?;
        ensure!(
            def.same(&owner)?
                && now.identity == source.identity
                && now.levels == source.levels
                && now.report() == source.report()
                && !x.d.flag("RequiresUpdate")?
                && version == x.c.text("ModelGeometryVersion")?,
            "Guide IPT, occurrence or assembly changed during inspection"
        );
        report["source_part"] = source.report();
        Ok(report)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn basis() -> Frame {
        Frame {
            origin: [20., -5., 10.],
            x: [0., 1., 0.],
            y: [0., 0., 1.],
            z: [1., 0., 0.],
        }
    }

    #[test]
    fn tilted_part_rotates_the_sketch_plane_and_translates_only_points() -> Result<()> {
        let pose = Pose3 {
            shift: [100., 200., 300.],
            rotation: [[0., -1., 0.], [0.6, 0., -0.8], [0.8, 0., 0.6]],
        };
        let frame = lift(&pose, basis())?;
        assert_eq!(frame.origin, [105., 204., 322.]);
        assert_eq!(frame.x, [-1., 0., 0.]);
        assert_eq!(frame.y, [0., -0.8, 0.6]);
        assert_eq!(frame.z, [0., 0.6, 0.8]);
        let path = route::Route {
            start_mm: [2., 5.],
            segments: vec![route::Leg::Line { end_mm: [2., 15.] }],
            locations: route::Locations::Equal { count: 3 },
        };
        let frame = Frame {
            origin: frame.world(path.start_mm),
            ..frame
        };
        let result = evaluate(&path, &frame, Value::Null)?;
        assert_eq!(
            result.points,
            [[103., 200., 325.], [103., 196., 328.], [103., 192., 331.]]
        );
        let station = &result.report["frames"][1];
        assert_eq!(station["tangent"], json!(frame.y));
        assert_eq!(station["side"], json!([1., 0., 0.]));
        assert_eq!(station["normal"], json!(frame.z));
        assert_eq!(
            station["matrix"],
            json!([
                [0., 1., 0., 103.],
                [-0.8, 0., 0.6, 196.],
                [0.6, 0., 0.8, 328.],
                [0., 0., 0., 1.]
            ])
        );
        Ok(())
    }

    #[test]
    fn reversed_arc_preserves_signed_turn_in_a_moved_plane() -> Result<()> {
        let pose = Pose3::translated([11., 20., -15.]);
        let mut frame = lift(&pose, basis())?;
        let path = route::Route {
            start_mm: [0., 10.],
            segments: vec![route::Leg::Arc {
                center_mm: [0., 0.],
                sweep_deg: -90.,
            }],
            locations: route::Locations::Equal { count: 3 },
        };
        frame.origin = frame.world(path.start_mm);
        let result = evaluate(&path, &frame, Value::Null)?;
        let end = &result.report["frames"][2];
        assert_eq!(result.points[0], [31., 15., 5.]);
        assert!(select::distance(result.points[2], [31., 25., -5.]) < 1e-9);
        let tangent: P3 = serde_json::from_value(end["tangent"].clone())?;
        assert!(select::distance(tangent, [0., 0., -1.]) < 1e-9);
        assert!((end["rotation_deg"].as_f64().unwrap() + 90.).abs() < 1e-9);
        Ok(())
    }

    #[test]
    fn part_requires_an_exact_occurrence_and_a_proper_rigid_transform() {
        let mut request = json!({"source":{"kind":"part_sketch","document_id":"iam","occurrence":"Base:1",
            "guide":{"sketch":"Rail","curves":[{"kind":"line","index":1}],"locations":{"kind":"equal","count":2}}
        }});
        let src: PathFrames = serde_json::from_value(request.clone()).unwrap();
        assert!(src.needs_inventor());
        assert!(assembly_path_frames(None, src).is_err());
        request["source"]["occurrence"] = json!(["Base:1", "Leaf:1"]);
        assert!(serde_json::from_value::<PathFrames>(request.clone()).is_err());
        request["source"]["kind"] = json!("sketch");
        request["source"]["occurrence"] = json!("Base:1");
        assert!(serde_json::from_value::<PathFrames>(request).is_err());
        for row in [
            [-1., 0., 0.],
            [2., 0., 0.],
            [1., 0.01, 0.],
            [f64::NAN, 0., 0.],
        ] {
            let mut pose = Pose3::translated([0.; 3]);
            pose.rotation[0] = row;
            assert!(lift(&pose, basis()).is_err());
        }
    }
}
