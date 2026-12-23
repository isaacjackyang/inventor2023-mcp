use super::check::{Symbols, angle, index, indices, label, taper};
use super::*;

#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Boundary {
    Plane {
        name: String,
    },
    Face {
        body: i32,
        index: i32,
        extend: Option<bool>,
    },
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Limit {
    Next {
        body: i32,
    },
    To {
        end: Boundary,
        minimum_solution: Option<bool>,
    },
    Between {
        start: Boundary,
        end: Boundary,
        minimum_solution: Option<bool>,
    },
    /// Extrusion only.
    FromFace {
        start: Boundary,
        distance_mm: f64,
        opposite_mm: Option<f64>,
    },
}
impl Symbols {
    pub(super) fn boundary(&mut self, b: &Boundary) -> Result<()> {
        match b {
            Boundary::Plane { name } => self.needs("plane", name),
            Boundary::Face { body, index: i, .. } => {
                index(*body)?;
                index(*i)
            }
        }
    }
    pub(super) fn limits(
        &mut self,
        l: &Option<Limit>,
        contours: &Option<Vec<i32>>,
        bodies: &Option<Vec<i32>>,
        operation: Operation,
        direction: Direction,
        revolve: bool,
    ) -> Result<()> {
        if let Some(v) = contours {
            indices(v)?;
            ensure!(
                operation != Operation::Surface,
                "Contour selection needs a solid profile"
            );
        }
        if let Some(v) = bodies {
            indices(v)?;
            ensure!(
                matches!(
                    operation,
                    Operation::Join | Operation::Cut | Operation::Intersect
                ),
                "Affected bodies require a Boolean operation"
            );
        }
        let Some(l) = l else { return Ok(()) };
        ensure!(
            direction != Direction::Symmetric,
            "Select positive or negative with a termination limit"
        );
        match l {
            Limit::Next { body } => index(*body),
            Limit::To {
                end,
                minimum_solution,
            }
            | Limit::Between {
                end,
                minimum_solution,
                ..
            } => {
                ensure!(
                    revolve || minimum_solution.is_none(),
                    "minimum_solution applies only to revolve"
                );
                if let Limit::Between { start, .. } = l {
                    self.boundary(start)?;
                }
                self.boundary(end)
            }
            Limit::FromFace {
                start,
                distance_mm,
                opposite_mm,
            } => {
                ensure!(
                    !revolve && matches!(start, Boundary::Face { .. }),
                    "from_face requires an extrusion and a starting face"
                );
                self.boundary(start)?;
                positive(*distance_mm)?;
                if let Some(n) = opposite_mm {
                    positive(*n)?;
                }
                Ok(())
            }
        }
    }
}
impl Ctx<'_> {
    pub(super) fn boundary(&self, b: &Boundary) -> Result<(Obj, bool)> {
        Ok(match b {
            Boundary::Plane { name } => (self.plane(name)?, false),
            Boundary::Face {
                body,
                index,
                extend,
            } => (
                self.body(*body)?.obj("Faces")?.item(*index)?,
                extend.unwrap_or(false),
            ),
        })
    }
    pub(super) fn limit_args(
        &self,
        l: &Limit,
        dir: Direction,
        rev: bool,
    ) -> Result<(&'static str, Vec<V>)> {
        let pair = |b: &Boundary| -> Result<[V; 2]> {
            let (o, e) = self.boundary(b)?;
            Ok([o.as_arg(), e.into()])
        };
        Ok(match l {
            Limit::Next { body } => ("ToNextExtent", vec![dir.code(), self.body(*body)?.as_arg()]),
            Limit::To {
                end,
                minimum_solution,
            }
            | Limit::Between {
                end,
                minimum_solution,
                ..
            } => {
                let mut args = vec![];
                let method = if let Limit::Between { start, .. } = l {
                    args.extend(pair(start)?);
                    "FromToExtent"
                } else if rev {
                    "ToFaceExtent"
                } else {
                    "ToExtent"
                };
                args.extend(pair(end)?);
                if rev {
                    args.extend([dir.code(), minimum_solution.unwrap_or(true).into()]);
                }
                (method, args)
            }
            Limit::FromFace {
                start,
                distance_mm,
                opposite_mm,
            } => {
                let mut args = Vec::from(pair(start)?);
                args.extend([dir.code(), (distance_mm / 10.).into()]);
                if let Some(n) = opposite_mm {
                    args.extend([true.into(), (n / 10.).into()]);
                }
                ("DistanceFromFaceExtent", args)
            }
        })
    }
    pub(super) fn set_limit(&self, obj: &Obj, l: &Limit, dir: Direction, rev: bool) -> Result<()> {
        let (suffix, args) = self.limit_args(l, dir, rev)?;
        obj.call(&format!("Set{suffix}"), args)?;
        Ok(())
    }
    pub(super) fn contour_profile(
        &self,
        sketch: &str,
        op: Operation,
        ids: &Option<Vec<i32>>,
    ) -> Result<Obj> {
        let profile = self.profile(sketch, op == Operation::Surface)?;
        if let Some(v) = ids {
            let count = profile.int("Count")?;
            ensure!(
                v.iter().all(|&i| (1..=count).contains(&i)),
                "Contour outside 1..={count}"
            );
            for i in (1..=count).rev() {
                if !v.contains(&i) {
                    profile.item(i)?.call("Delete", vec![])?;
                }
            }
            ensure!(
                profile.int("Count")? == v.len() as i32,
                "Unexpected profile path count"
            );
        }
        Ok(profile)
    }
}
request!(Contours {
    document_id: String,
    sketch: String
});
pub fn contours(a: &Obj, p: Contours) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let ctx = Ctx { a, d: &d, c: &c };
    let profile = ctx.profile(&p.sketch, false)?;
    let mut paths = vec![];
    for i in 1..=profile.int("Count")? {
        let path = profile.item(i)?;
        let first = path
            .item(1)
            .and_then(|x| x.obj("StartSketchPoint"))
            .and_then(|x| x.obj("Geometry"))
            .and_then(|g| Ok([g.number("X")? * 10., g.number("Y")? * 10.]))
            .ok();
        paths.push(json!({"index":i,"adds_material":path.flag("AddsMaterial")?,"text":path.flag("TextBoxPath")?,"closed":path.flag("Closed").ok(),"segments":path.int("Count").ok(),"start_mm":first}));
    }
    Ok(
        json!({"sketch":p.sketch,"contours":paths,"geometry_version":c.text("ModelGeometryVersion")?}),
    )
}

choices!(ProfileFeature {
    Extrusion,
    Revolution
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum Change {
    Reorder {
        feature: String,
        target: String,
        before: bool,
    },
    Folder {
        name: String,
        features: Vec<String>,
    },
    /// Retain all consumed sketches, dependent features, sketches and work features.
    DeleteRetainingInputs {
        feature: String,
        confirm_name: String,
    },
    SetEnd {
        feature: String,
        before: bool,
    },
    EndAtBoundary {
        top: bool,
    },
    Rebuild,
    /// Resolve a reviewed face reference on this part and check the attached sketch after recompute.
    ReattachReference {
        sketch: String,
        reference: String,
    },
    ReattachSketch {
        sketch: String,
        support: Boundary,
    },
    ReplaceProfile {
        kind: ProfileFeature,
        feature: String,
        sketch: String,
        contours: Option<Vec<i32>>,
    },
    CopySketch {
        sketch: String,
        plane: String,
        name: String,
    },
    CopyExtrusion {
        feature: String,
        name: String,
        sketch: String,
        contours: Option<Vec<i32>>,
    },
    AffectedBodies {
        feature: String,
        bodies: Vec<i32>,
    },
    Extrusion {
        feature: String,
        direction: Direction,
        distance_mm: Option<f64>,
        through_all: Option<bool>,
        opposite_mm: Option<f64>,
        taper_deg: Option<f64>,
        limit: Option<Limit>,
    },
    /// Apply the exact pair and fingerprint from inventor_revolution_plan on an active part.
    RevolutionAngles {
        feature: String,
        opposite_feature: Option<String>,
        angles_deg: [f64; 2],
        fingerprint: String,
    },
    Revolution {
        feature: String,
        direction: Direction,
        angle_deg: Option<f64>,
        limit: Option<Limit>,
    },
}
request!(History {
    document_id: String,
    geometry_version: String,
    edit: Change
});
pub fn history(a: &Obj, p: History) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    ensure!(
        c.text("ModelGeometryVersion")? == p.geometry_version,
        "Geometry changed. Inspect again."
    );
    transaction(a, &d, "MCP feature history", || {
        let x = Ctx { a, d: &d, c: &c };
        let f = x.features()?;
        let feature = |name: &str| -> Result<Obj> {
            label(name)?;
            f.item(name)
        };
        let ext = |name: &str| f.obj("ExtrudeFeatures")?.item(name);
        let rev = |name: &str| f.obj("RevolveFeatures")?.item(name);
        let pane = || d.obj("BrowserPanes")?.obj("ActivePane");
        let profile = |s: &str, ids: &Option<Vec<i32>>| -> Result<Obj> {
            if let Some(ids) = ids {
                indices(ids)?;
            }
            x.contour_profile(s, Operation::Join, ids)
        };
        use Change::*;
        match &p.edit {
            Reorder {
                feature: n,
                target,
                before,
            } => {
                ensure!(n != target, "Choose distinct features");
                let b = pane()?;
                let node = |s: &str| b.make("GetBrowserNodeFromObject", vec![feature(s)?.as_arg()]);
                b.call(
                    "Reorder",
                    vec![node(target)?.as_arg(), (*before).into(), node(n)?.as_arg()],
                )?;
            }
            Folder { name, features } => {
                label(name)?;
                ensure!((1..=128).contains(&features.len()), "Choose 1-128 features");
                let b = pane()?;
                let nodes = x.collection()?;
                for n in features {
                    let node = b.make("GetBrowserNodeFromObject", vec![feature(n)?.as_arg()])?;
                    nodes.call("Add", vec![node.as_arg()])?;
                }
                b.call(
                    "AddBrowserFolder",
                    vec![name.as_str().into(), nodes.as_arg()],
                )?;
            }
            DeleteRetainingInputs {
                feature: n,
                confirm_name,
            } => {
                let o = feature(n)?;
                ensure!(
                    n == confirm_name && o.text("Name")? == *n,
                    "Exact feature name required"
                );
                o.call("Delete", vec![true.into(), true.into(), true.into()])?;
            }
            SetEnd { feature: n, before } => {
                feature(n)?.call("SetEndOfPart", vec![(*before).into()])?;
            }
            EndAtBoundary { top } => {
                c.call("SetEndOfPartToTopOrBottom", vec![(*top).into()])?;
            }
            Rebuild => {
                ensure!(
                    bool::try_from(&d.call("Rebuild2", vec![false.into()])?)?,
                    "Rebuild failed"
                );
            }
            ReattachReference { sketch, reference } => {
                label(sketch)?;
                let plane = references::bound_face(&d, reference)?;
                ensure!(
                    plane.int("SurfaceType")? == 5890,
                    "Reattachment requires a planar face"
                );
                let s = x.sketch(sketch)?;
                s.set_ref("PlanarEntity", &plane)?;
                ensure!(
                    bool::try_from(&d.call("Update2", vec![false.into()])?)?,
                    "Update after reattachment failed"
                );
                let after = x.sketch(sketch)?;
                ensure!(
                    after.int("HealthStatus")? == 11778,
                    "Reattached sketch is not healthy"
                );
                let linked = after.obj("PlanarEntity")?;
                let expected = references::bound_face(&d, reference)?;
                ensure!(
                    linked.same(&expected)?,
                    "Updated support no longer matches face reference"
                );
            }
            ReattachSketch { sketch, support } => {
                x.sketch(sketch)?
                    .set_ref("PlanarEntity", &x.boundary(support)?.0)?;
            }
            ReplaceProfile {
                kind,
                feature: n,
                sketch,
                contours,
            } => {
                let o = match kind {
                    ProfileFeature::Extrusion => ext(n)?,
                    ProfileFeature::Revolution => rev(n)?,
                };
                o.set_ref("Profile", &profile(sketch, contours)?)?;
            }
            CopySketch {
                sketch,
                plane,
                name,
            } => {
                label(name)?;
                let source = x.sketch(sketch)?;
                let target = c
                    .obj("Sketches")?
                    .make("Add", vec![x.plane(plane)?.as_arg(), false.into()])?;
                target.set("Name", name.as_str())?;
                source.call("CopyContentsTo", vec![target.as_arg()])?;
            }
            CopyExtrusion {
                feature: n,
                name,
                sketch,
                contours,
            } => {
                label(name)?;
                let def = ext(n)?.obj("Definition")?.make("Copy", vec![])?;
                def.set_ref("Profile", &profile(sketch, contours)?)?;
                f.obj("ExtrudeFeatures")?
                    .make("Add", vec![def.as_arg()])?
                    .set("Name", name.as_str())?;
            }
            AffectedBodies { feature: n, bodies } => {
                indices(bodies)?;
                feature(n)?.call("SetAffectedBodies", vec![x.bodies(bodies)?.as_arg()])?;
            }
            Extrusion {
                feature: n,
                direction,
                distance_mm,
                through_all,
                opposite_mm,
                taper_deg,
                limit,
            } => {
                let mut syms = Symbols::external();
                syms.limits(limit, &None, &None, Operation::Join, *direction, false)?;
                ensure!(
                    usize::from(distance_mm.is_some())
                        + usize::from(through_all.unwrap_or(false))
                        + usize::from(limit.is_some())
                        == 1,
                    "Choose one extent"
                );
                ensure!(
                    opposite_mm.is_none()
                        || (distance_mm.is_some() && *direction != Direction::Symmetric),
                    "Invalid opposite distance"
                );
                let item = ext(n)?;
                let def = item.obj("Definition")?.make("Copy", vec![])?;
                if let Some(v) = distance_mm {
                    positive(*v)?;
                    def.call(
                        "SetDistanceExtent",
                        vec![(v / 10.).into(), direction.code()],
                    )?;
                    if let Some(v) = opposite_mm {
                        positive(*v)?;
                        def.call("SetDistanceExtentTwo", vec![(v / 10.).into()])?;
                    }
                } else if let Some(l) = limit {
                    x.set_limit(&def, l, *direction, false)?;
                } else {
                    def.call("SetThroughAllExtent", vec![direction.code()])?;
                }
                if let Some(v) = taper_deg {
                    taper(*v)?;
                    def.set("TaperAngle", v.to_radians())?;
                }
                item.set_ref("Definition", &def)?;
            }
            RevolutionAngles {
                feature,
                opposite_feature,
                angles_deg,
                fingerprint,
            } => {
                return revolution::apply(
                    &x,
                    &p.document_id,
                    feature,
                    opposite_feature.as_deref(),
                    *angles_deg,
                    fingerprint,
                );
            }
            Revolution {
                feature: n,
                direction,
                angle_deg,
                limit,
            } => {
                ensure!(angle_deg.is_some() != limit.is_some(), "Choose one extent");
                let item = rev(n)?;
                if let Some(l) = limit {
                    Symbols::external().limits(
                        limit,
                        &None,
                        &None,
                        Operation::Join,
                        *direction,
                        true,
                    )?;
                    x.set_limit(&item, l, *direction, true)?;
                } else if let Some(v) = angle_deg {
                    angle(*v)?;
                    ensure!(*v > 0., "Positive angle required");
                    if *v == 360. {
                        item.call("SetFullExtent", vec![])?;
                    } else {
                        item.call(
                            "SetAngleExtent",
                            vec![v.to_radians().into(), direction.code()],
                        )?;
                    }
                }
            }
        }
        Ok(json!({"features":f.int("Count")?}))
    })
}

request!(StateList{document_id:String,offset:Option<u32>});
pub fn states(a: &Obj, p: StateList) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let states = c.obj("ModelStates")?;
    let mut out = inspect::page(&states, p.offset, |s| {
        Ok(json!({"name":s.text("Name")?,"type":s.int("ModelStateType")?}))
    })?;
    out["active"] = json!(states.obj("ActiveModelState")?.text("Name")?);
    out["edit_scope"] = json!(states.int("MemberEditScope")?);
    out["geometry_version"] = json!(c.text("ModelGeometryVersion")?);
    Ok(out)
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum StateAction {
    Create { name: String },
    Copy { source: String, name: String },
    Rename { source: String, name: String },
    Activate { name: String },
}
request!(StateEdit {
    document_id: String,
    expected_active: String,
    edit: StateAction
});
pub fn state_edit(a: &Obj, p: StateEdit) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    let states = d.obj("ComponentDefinition")?.obj("ModelStates")?;
    ensure!(
        states.obj("ActiveModelState")?.text("Name")? == p.expected_active,
        "Model state changed"
    );
    use StateAction::*;
    if let Activate { name } = &p.edit {
        label(name)?;
        ensure!(
            a.obj("TransactionManager")?
                .pending_transaction()?
                .is_none(),
            "Finish current command before switching"
        );
        states.item(name.as_str())?.call("Activate", vec![])?;
        let current = active(a)?;
        let active = current
            .obj("ComponentDefinition")?
            .obj("ModelStates")?
            .obj("ActiveModelState")?
            .text("Name")?;
        ensure!(active == *name, "Verify model state after activation");
        return Ok(json!({"document":summary(&current)?,"active":active}));
    }
    transaction(a, &d, "MCP model state", || {
        let state = match p.edit {
            Create { name } => {
                label(&name)?;
                states.make("Add", vec![name.as_str().into()])?
            }
            Copy { source, name } => {
                label(&name)?;
                states
                    .item(source.as_str())?
                    .make("Copy", vec![name.as_str().into()])?
            }
            Rename { source, name } => {
                label(&name)?;
                let state = states.item(source.as_str())?;
                state.set("Name", name.as_str())?;
                state
            }
            Activate { .. } => unreachable!(),
        };
        Ok(json!({"name":state.text("Name")?}))
    })
}

fn related(o: &Obj, prop: &str) -> Result<Value> {
    let c = o.obj(prop)?;
    let n = c.int("Count")?;
    let mut items = vec![];
    for i in 1..=n.min(128) {
        let it = c.item(i)?;
        items.push(json!({"name":it.text("Name").ok(),"type":it.int("Type").ok()}));
    }
    Ok(json!({"count":n,"items":items}))
}
request!(Audit{document_id:String,offset:Option<u32>,group:AuditGroup});
choices!(AuditGroup {
    Features,
    Sketches,
    Parameters,
    Planes,
    Axes,
    Points
});
pub fn audit(a: &Obj, p: Audit) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    use AuditGroup::*;
    let coll = match p.group {
        Features => "Features",
        Sketches => "Sketches",
        Parameters => "Parameters",
        Planes => "WorkPlanes",
        Axes => "WorkAxes",
        Points => "WorkPoints",
    };
    let mut out = inspect::page(&c.obj(coll)?, p.offset, |o| {
        let mut row = json!({"name":o.text("Name")?,"type":o.int("Type")?});
        if p.group != Parameters {
            let h = o.int("HealthStatus")?;
            row["health_code"] = json!(h);
            row["health"] = json!(match h {
                11778 => "up_to_date",
                11779 => "out_of_date",
                11780 => "driver_lost",
                11781 => "error",
                11782 => "deleted",
                11783 => "cannot_compute",
                11784 => "suppressed",
                11785 => "beyond_end",
                11786 => "inconsistent",
                11787 => "redundant",
                11788 => "new",
                11789 => "invalid_limits",
                11790 => "joint_locked",
                _ => "unknown",
            });
        }
        match p.group {
            Features => {
                row["owned_by"] = json!(o.obj("OwnedBy").and_then(|x| x.text("Name")).ok());
                row["parameters"] = related(o, "Parameters").unwrap_or(Value::Null);
                row["faces"] = json!(o.obj("Faces").and_then(|x| x.int("Count")).ok());
            }
            Parameters => {
                row["expression"] = json!(o.text("Expression").ok());
                row["driven_by"] = related(o, "DrivenBy").unwrap_or(Value::Null);
                row["dependents"] = related(o, "Dependents").unwrap_or(Value::Null);
            }
            _ => {
                row["dependents"] = related(o, "Dependents").unwrap_or(Value::Null);
            }
        }
        Ok(row)
    })?;
    out["geometry_version"] = json!(c.text("ModelGeometryVersion")?);
    Ok(out)
}
