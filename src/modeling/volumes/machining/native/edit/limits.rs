//! Edit the original IAM revolve termination in place. Keep an angle extent
//! angular and a face extent face-based so Inventor never discards an
//! existing angular parameter as a side effect of a face selection.
use super::*;
use crate::modeling::volumes::machining::face;

#[derive(Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
enum Boundary {
    /// IAM work plane identified by exact name.
    Plane { plane: String },
    /// One-based body and face from assembly_cut_faces.
    Face {
        occurrence: OccPath,
        body: i32,
        face: i32,
    },
}

#[derive(Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct Endpoint {
    source: Boundary,
    extend: bool,
}

#[derive(Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RevolveLimit {
    /// Keep a from face only for an existing native from-to feature.
    from: Option<Endpoint>,
    to: Endpoint,
    direction: Sense,
    minimum_solution: bool,
    solution_direction_reversed: bool,
}

impl Boundary {
    fn validate(&self) -> Result<()> {
        match self {
            Self::Plane { plane } => check::label(plane)?,
            Self::Face {
                occurrence,
                body,
                face,
            } => {
                occurrence.validate()?;
                check::index(*body)?;
                check::index(*face)?;
            }
        }
        Ok(())
    }
    fn resolve(&self, c: &Obj) -> Result<Obj> {
        self.validate()?;
        match self {
            Self::Plane { plane } => {
                let wp = c.obj("WorkPlanes")?.item(plane.as_str())?;
                ensure!(
                    wp.text("Name")? == *plane && wp.int("HealthStatus")? == 11778,
                    "Unknown or unhealthy IAM work plane"
                );
                Ok(wp)
            }
            Self::Face {
                occurrence,
                body,
                face,
            } => face::faces(c, occurrence, *body)?.item(*face),
        }
    }
    fn identify(c: &Obj, native: &Obj) -> Result<Self> {
        if let Ok(owner) = native.obj("ContainingOccurrence") {
            let occurrence = OccPath::native(&owner)?;
            let bodies = occurrence.resolve(c)?.obj("SurfaceBodies")?;
            let parent = native.obj("Parent")?;
            for body in 1..=bodies.int("Count")? {
                if !bodies.item(body)?.same(&parent)? {
                    continue;
                }
                let faces = face::faces(c, &occurrence, body)?;
                ensure!(
                    faces.int("Count")? <= 8192,
                    "Too many faces to verify an unambiguous revolve limit"
                );
                for face in 1..=faces.int("Count")? {
                    if native.same(&faces.item(face)?)? {
                        return Ok(Self::Face {
                            occurrence,
                            body,
                            face,
                        });
                    }
                }
            }
            bail!("A revolve stop must be an identifiable part occurrence face")
        }
        let result = Self::Plane {
            plane: native.text("Name")?,
        };
        ensure!(
            result.resolve(c)?.same(native)?,
            "Foreign revolve work plane"
        );
        Ok(result)
    }
    fn identity(&self, c: &Obj) -> Result<Value> {
        let obj = self.resolve(c)?;
        let key = match self {
            Self::Plane { .. } => json!({"work_plane":live::key(&obj)?}),
            Self::Face { occurrence, .. } => {
                let occ = occurrence.resolve(c)?;
                ensure!(
                    occ.same(&obj.obj("ContainingOccurrence")?)?,
                    "Wrong stop face context"
                );
                let native = obj.obj("NativeObject")?;
                let name = native.text("InternalName")?;
                ensure!(!name.trim().is_empty(), "No stable backing face name");
                let doc = typed(occ.obj("Definition")?.obj("Document")?)?;
                ensure!(
                    !doc.flag("Dirty")? && !doc.flag("RequiresUpdate")?,
                    "Save and update the stop part first"
                );
                json!({"occurrence":live::key(&occ)?,"part":doc.text("InternalName")?,
                    "revision":doc.text("DatabaseRevisionId")?,"native_face":name,
                    "surface_type":obj.int("SurfaceType")?,"area_mm2":obj.obj("Evaluator")?.number("Area")?*100.,
                    "point_mm":xyz(&obj.obj("PointOnFace")?)?})
            }
        };
        Ok(json!({"source":self,"identity":key}))
    }
}

impl RevolveLimit {
    pub(super) fn validate(&self) -> Result<()> {
        ensure!(
            self.direction != Sense::Full,
            "A face stop cannot use a full revolution"
        );
        self.to.source.validate()?;
        if let Some(from) = &self.from {
            from.source.validate()?;
            ensure!(
                from.source != self.to.source,
                "Select two distinct revolve boundaries"
            );
        }
        Ok(())
    }
    fn direction(&self) -> Result<i32> {
        Ok(match self.direction {
            Sense::Positive => 20993,
            Sense::Negative => 20994,
            Sense::Symmetric => 20995,
            Sense::Full => bail!("Invalid full direction"),
        })
    }
    pub(super) fn read(c: &Obj, f: &Obj) -> Result<Self> {
        let kind = f.int("ExtentType")?;
        ensure!(
            matches!(kind, 20741 | 20742) && !f.flag("IsTwoDirectional")?,
            "Use a native to-face or from-to revolution"
        );
        let e = f.obj("Extent")?;
        let direction = match e.int("Direction")? {
            20993 => Sense::Positive,
            20994 => Sense::Negative,
            20995 => Sense::Symmetric,
            _ => bail!("Unknown native stop direction"),
        };
        let end = |field, flag| -> Result<Endpoint> {
            let obj = e.obj(field)?;
            Ok(Endpoint {
                source: Boundary::identify(c, &obj)?,
                extend: e.flag(flag)?,
            })
        };
        let result = Self {
            from: if kind == 20742 {
                Some(end("FromFace", "ExtendFromFace")?)
            } else {
                None
            },
            to: end("ToFace", "ExtendToFace")?,
            direction,
            minimum_solution: e.flag("MinimumSolution")?,
            solution_direction_reversed: e.flag("SolutionDirectionReversed")?,
        };
        result.validate()?;
        Ok(result)
    }
    pub(super) fn preview(&self, target: &Self, version: &str) -> Result<Value> {
        target.validate()?;
        ensure!(
            !version.trim().is_empty() && version.len() <= 512,
            "Specify geometry_version from the current assembly"
        );
        ensure!(
            self.from.is_some() == target.from.is_some(),
            "Keep the native termination type"
        );
        ensure!(self != target, "Unchanged revolve stop");
        Ok(
            json!({"keeps_feature":true,"keeps_profile":true,"keeps_axis":true,
            "extent_type":if self.from.is_some(){20742}else{20741},
            "from_changed":self.from!=target.from,"to_changed":self.to!=target.to,
            "direction_changed":self.direction!=target.direction,
            "requires_native_intersection":true}),
        )
    }
    pub(super) fn guard(&self, c: &Obj, f: &Obj) -> Result<Value> {
        let from = self
            .from
            .as_ref()
            .map(|p| p.source.identity(c))
            .transpose()?;
        let to = self.to.source.identity(c)?;
        ensure!(
            from.as_ref()
                .is_none_or(|a| a["identity"] != to["identity"]),
            "Aliased revolve boundaries"
        );
        Ok(json!({"history":rebuild::history(c,f)?,"from":from,"to":to,
            "scope":live::user_length_scope(c)?}))
    }
    pub(super) fn apply(&self, c: &Obj, f: &Obj, approved: &Value) -> Result<()> {
        ensure!(
            self.guard(c, f)? == *approved,
            "Revolve boundary changed before writing"
        );
        let to = self.to.source.resolve(c)?;
        let direction = self.direction()?;
        if let Some(from) = &self.from {
            let first = from.source.resolve(c)?;
            f.call(
                "SetFromToExtent",
                vec![
                    first.as_arg(),
                    from.extend.into(),
                    to.as_arg(),
                    self.to.extend.into(),
                    direction.into(),
                    self.minimum_solution.into(),
                ],
            )?;
        } else {
            f.call(
                "SetToFaceExtent",
                vec![
                    to.as_arg(),
                    self.to.extend.into(),
                    direction.into(),
                    self.minimum_solution.into(),
                ],
            )?;
        }
        let e = f.obj("Extent")?;
        if e.flag("SolutionDirectionReversed")? != self.solution_direction_reversed {
            e.set(
                "SolutionDirectionReversed",
                self.solution_direction_reversed,
            )?;
        }
        Ok(())
    }
}

// A UI-authored two-direction IAM revolve may expose only its first
// parameter in ComponentDefinition.Parameters. The other ModelParameter
// is owned by the same document but reachable only via ExtentTwo.
// Check the entire table for a conflicting name or object, then re-resolve
// the actual feature slot. Do not catch and ignore a failed Item(name).
fn angle_binding(c: &Obj, f: &Obj, role: &str, p: &Obj, name: &str, id: &str) -> Result<bool> {
    let params = c.obj("Parameters")?;
    if role != "ExtentTwo" {
        ensure!(params.item(name)?.same(p)?, "Missing primary angle");
        return Ok(true);
    }
    let n = params.int("Count")?;
    ensure!((0..=4096).contains(&n), "Unexpected parameter count");
    let mut listed = false;
    for i in 1..=n {
        let entry = params.item(i)?;
        if entry.text("Name")?.eq_ignore_ascii_case(name) || entry.same(p)? {
            ensure!(
                !listed
                    && entry.same(p)?
                    && entry.text("Name")? == name
                    && live::key(&entry)? == id,
                "Ambiguous secondary angle"
            );
            listed = true;
        }
    }
    let again = f.obj("ExtentTwo")?.obj("Angle")?;
    ensure!(
        f.flag("IsTwoDirectional")?
            && f.int("ExtentTwoType")? == 20738
            && !name.trim().is_empty()
            && again.same(p)?
            && live::key(&again)? == id
            && again.text("Name")? == name
            && p.int("Type")? == 50348544
            && p.int("HealthStatus")? == 11778
            && p.flag("InUse")?
            && p.obj("Parent")?
                .same(&f.obj("Extent")?.obj("Angle")?.obj("Parent")?)?,
        "Unverified secondary angle parameter"
    );
    Ok(listed)
}

pub(super) fn angle_guard(c: &Obj, f: &Obj) -> Result<Value> {
    let mut rows = Vec::new();
    let mut handles = BTreeSet::new();
    for attr in ["Extent", "ExtentTwo"] {
        if attr == "ExtentTwo" && !f.flag("IsTwoDirectional")? {
            continue;
        }
        let extent = f.obj(attr)?;
        let p = extent.obj("Angle")?;
        let name = p.text("Name")?;
        let id = live::key(&p)?;
        let listed = angle_binding(c, f, attr, &p, &name, &id)?;
        ensure!(
            handles.insert(id.clone())
                && p.obj("DrivenBy")?.int("Count")? == 0
                && p.obj("Dependents")?.int("Count")? == 0
                && (p.number("ModelValue")? - p.number("Value")?).abs() < 1e-8,
            "Require independent native revolve angles without dependent readers"
        );
        rows.push(json!({"role":attr,"listed":listed,"direction":extent.int("Direction")?,"key":id,"parameter":name,"units":p.text("Units")?}));
    }
    Ok(json!({"history":rebuild::history(c,f)?,"angles":rows,"scope":live::user_length_scope(c)?}))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> Result<RevolveLimit> {
        Ok(serde_json::from_value(json!({
            "direction":"positive","minimum_solution":true,"solution_direction_reversed":false,
            "from":{"source":{"kind":"plane","plane":"Near"},"extend":false},
            "to":{"source":{"kind":"face","occurrence":["Frame:1","Pin:1"],"body":1,"face":3},"extend":false}
        }))?)
    }
    #[test]
    fn face_retarget_preserves_extent_type_and_boundaries() -> Result<()> {
        let a = sample()?;
        let mut b = a.clone();
        assert!(a.preview(&b, "g").is_err());
        b.minimum_solution = false;
        assert_eq!(a.preview(&b, "g")?["extent_type"], 20742);
        b.direction = Sense::Symmetric;
        assert_eq!(b.direction()?, 20995);
        assert!(a.preview(&b, " ").is_err());
        b.from = Some(b.to.clone());
        assert!(a.preview(&b, "g").is_err());
        b.from = None;
        assert!(a.preview(&b, "g").is_err());
        let mut to = b.clone();
        to.to.source = Boundary::Plane {
            plane: "Far".into(),
        };
        assert_eq!(b.preview(&to, "g")?["extent_type"], 20741);
        to.direction = Sense::Full;
        assert!(b.preview(&to, "g").is_err());
        Ok(())
    }
}
