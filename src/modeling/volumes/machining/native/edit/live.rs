//! Re-check the reviewed feature and preserve identity except for explicitly
//! authorized sweep_rebuild. Never change referenced part documents.
use super::*;
pub(super) struct Review {
    pub report: Value,
    f: Obj,
    next: State,
    before: Snapshot,
    identities: Value,
    original: Definition,
}

fn angle(f: &Obj, second: bool) -> Result<(Sense, f64, bool)> {
    let extent = f.obj(if second { "ExtentTwo" } else { "Extent" })?;
    let raw = extent.int("Direction")?;
    let native = if second {
        crate::modeling::revolution::native_second(f.obj("Extent")?.int("Direction")?, raw)?
    } else {
        raw
    };
    let direction = match native {
        20993 => Sense::Positive,
        20994 => Sense::Negative,
        20995 => Sense::Symmetric,
        _ => bail!("Unsupported angular direction"),
    };
    let a = extent.obj("Angle")?;
    let independent = crate::modeling::revolution::literal(&a.text("Expression")?)
        && a.obj("DrivenBy")?.int("Count")? == 0;
    Ok((direction, a.number("Value")?.to_degrees(), independent))
}
fn revolve(f: &Obj) -> Result<Definition> {
    let full = f.int("ExtentType")? == 20739;
    ensure!(
        full || f.int("ExtentType")? == 20738,
        "Expected a full or angular revolution"
    );
    let (direction, angle_deg, mut independent) = if full {
        (Sense::Full, 360., true)
    } else {
        angle(f, false)?
    };
    let opposite_deg = if f.flag("IsTwoDirectional")? {
        ensure!(
            f.int("ExtentTwoType")? == 20738,
            "Second extent must be angular"
        );
        let (sense, a, free) = angle(f, true)?;
        ensure!(
            matches!(
                (direction, sense),
                (Sense::Positive, Sense::Negative) | (Sense::Negative, Sense::Positive)
            ),
            "Expected opposed angles"
        );
        independent &= free;
        Some(a)
    } else {
        None
    };
    Ok(Definition::Revolve {
        extent: Angular {
            direction,
            angle_deg,
            opposite_deg,
        },
        independent,
        frame: sector::read(f).ok(),
    })
}
fn mobility(pt: &Obj) -> Result<Mobility> {
    if pt.flag("Reference")? || pt.obj("AttachedEntities")?.int("Count")? > 0 {
        return Ok(Mobility::Locked);
    }
    let all = pt.obj("Constraints")?;
    Ok(match all.int("Count")? {
        0 => Mobility::Free,
        1 if all.item(1)?.int("Type")? == 83901952 && all.item(1)?.obj("Entity")?.same(pt)? => {
            Mobility::Grounded
        }
        _ => Mobility::Locked,
    })
}
pub(super) fn key(item: &Obj) -> Result<String> {
    let bytes = item.read_key(0)?;
    ensure!(!bytes.is_empty(), "Empty native reference");
    Ok(references::hash(&bytes))
}
fn inspect(c: &Obj, t: &CutTarget, require_users: bool) -> Result<(Obj, State, Value)> {
    check::label(&t.name)?;
    let features = c.obj("Features")?;
    let collection = match t.kind {
        Family::Revolve => "RevolveFeatures",
        Family::Sweep => "SweepFeatures",
        Family::Hole => "HoleFeatures",
    };
    let f = features.obj(collection)?.item(t.name.as_str())?;
    let all = participants(&f)?;
    let paths = all.keys().cloned().collect::<BTreeSet<_>>();
    verify_participation(&f, &paths, &t.name)?;
    let mut ids = json!({"feature":key(&f)?,"participants":all.values().map(key).collect::<Result<Vec<_>>>()?,"count":features.int("Count")?});
    if t.kind != Family::Hole {
        ensure!(f.int("Operation")? == 20482, "Select a cut feature");
        ids["profile_sketch"] = json!(key(&f.obj("Profile")?.obj("Parent")?)?);
    }
    let definition = match t.kind {
        Family::Revolve => {
            ids["axis"] = json!(key(&f.obj("AxisEntity")?)?);
            if matches!(f.int("ExtentType")?, 20741 | 20742) {
                match RevolveLimit::read(c, &f) {
                    Ok(extent) => Definition::RevolveLimit { extent },
                    Err(err) => Definition::RevolvePlanes {
                        stops: stops::Planes::read(c, &f)
                            .with_context(|| format!("Revolve boundary: {err}"))?,
                    },
                }
            } else {
                revolve(&f)?
            }
        }
        Family::Sweep => {
            let def = f.obj("Definition")?;
            let kind = def.int("SweepType")?;
            ensure!(
                matches!(kind, 104449 | 104450),
                "Expected path or path and guide sweep"
            );
            let path = curves::inspect(&def.obj("Path")?)?;
            let guide = if kind == 104450 {
                ids["scaling"] = json!(def.int("ProfileScaling")?);
                Some(curves::inspect(&def.obj("GuideRail")?)?)
            } else {
                ids["orientation"] = json!(def.int("ProfileOrientation")?);
                None
            };
            Definition::Sweep { path, guide }
        }
        Family::Hole => {
            ensure!(
                f.obj("PlacementDefinition")?.int("Type")? == 83966720,
                "Select sketch-placed holes"
            );
            let pts = f.obj("HoleCenterPoints")?;
            let n = pts.int("Count")?;
            ensure!((1..=1024).contains(&n), "Invalid hole center count");
            let s = pts.item(1)?.obj("Parent")?;
            ensure!(
                c.obj("Sketches")?
                    .item(s.text("Name")?.as_str())?
                    .same(&s)?,
                "Select an assembly sketch"
            );
            ids["sketch"] = json!(key(&s)?);
            let mut centers = vec![];
            let mut keys = vec![];
            let mut drivers = vec![];
            let candidate = linked::inspect(c, &pts, n);
            let group = if require_users {
                let data = candidate.context("Unable to verify the shared XY parameter group")?;
                ensure!(
                    !data.users.is_empty(),
                    "No assembly user length drives this hole group"
                );
                Some(data)
            } else {
                candidate.ok()
            };
            for i in 1..=n {
                let p = pts.item(i)?;
                ensure!(p.obj("Parent")?.same(&s)?, "Mixed placement sketches");
                let g = p.obj("Geometry")?;
                let mut mobility = mobility(&p)?;
                let mut anchor_mm = None;
                let mut driver_indices = None;
                let mut xy_parameters = None;
                if let Some(g) = &group {
                    let j = i as usize - 1;
                    mobility = Mobility::Linked;
                    anchor_mm = Some(g.pairs[j].origin);
                    if let Some(rows) = &g.drivers {
                        driver_indices = Some(rows[j]);
                    } else {
                        xy_parameters = Some(g.dimensions[j].clone());
                    }
                } else if mobility == Mobility::Locked
                    && let Ok(pair) = xy::Pair::inspect(&p)
                {
                    anchor_mm = Some(pair.origin);
                    mobility = Mobility::Dimensioned;
                    drivers.push(json!({"index":i,"anchor":key(&pair.anchor)?,
                        "parameters":[pair.parameters[0].text("Name")?,pair.parameters[1].text("Name")?]}));
                }
                centers.push(Center {
                    position_mm: [10. * g.number("X")?, 10. * g.number("Y")?],
                    mobility,
                    anchor_mm,
                    driver_indices,
                    xy_parameters,
                });
                keys.push(key(&p)?);
            }
            ids["centers"] = json!(keys);
            let mut user_parameters = Vec::new();
            if let Some(g) = group {
                user_parameters = g.users;
                ids["drivers"] = g.identities;
            } else if !drivers.is_empty() {
                ids["drivers"] = json!(drivers);
            }
            Definition::Hole {
                sketch: s.text("Name")?,
                centers,
                user_parameters,
            }
        }
    };
    let state = State {
        target: t.clone(),
        participants: paths.into_iter().collect(),
        definition,
    };
    state.validate()?;
    Ok((f, state, ids))
}
fn vertices(x: &Ctx<'_>, f: &Obj, change: &Change, write: bool) -> Result<()> {
    if let Change::SweepVertices { path, guide } = change {
        let def = f.obj("Definition")?;
        if let Some(m) = path {
            nodes::relocate(x, &def.obj("Path")?, m, write)?;
        }
        if let Some(m) = guide {
            nodes::relocate(x, &def.obj("GuideRail")?, m, write)?;
        }
    }
    Ok(())
}
fn trace(x: &Ctx<'_>, f: &Obj, original: &Definition, next: &State, write: bool) -> Result<()> {
    let (Definition::Sweep { path: a, .. }, Definition::Sweep { path: b, .. }) =
        (original, &next.definition)
    else {
        bail!("Expected sweep")
    };
    let edits = rebuild::moves(a, b)?;
    nodes::relocate(x, &f.obj("Definition")?.obj("Path")?, &edits, write)
}
pub(super) fn user_length_scope(c: &Obj) -> Result<Value> {
    let states = c.obj("ModelStates")?;
    let count = states.int("Count")?;
    let active = states.obj("ActiveModelState")?.text("Name")?;
    let scope = states.int("MemberEditScope")?;
    ensure!(
        count > 0 && (count == 1 || scope == 57601),
        "Use Edit Member Scope for an assembly with multiple model states before changing parameters"
    );
    Ok(json!({"model_state":active,"member_count":count,"edit_scope":scope}))
}

pub(super) fn plan(
    x: &Ctx<'_>,
    document: &str,
    t: &CutTarget,
    change: Option<&Change>,
) -> Result<Review> {
    ensure!(!x.d.flag("RequiresUpdate")?, "Update the assembly first");
    let version = x.c.text("ModelGeometryVersion")?;
    let (f, state, identities) = inspect(
        x.c,
        t,
        matches!(change, Some(Change::HoleParameters { .. })),
    )?;
    if matches!(change, Some(Change::RevolveSector { .. }))
        && matches!(&state.definition, Definition::Revolve { frame: None, .. })
    {
        sector::read(&f).context("No supported section frame for revolve_sector")?;
    }
    let before = Snapshot::read(x.c)?;
    ensure!(
        state
            .participants
            .iter()
            .all(|p| before.volumes.contains_key(p)),
        "Missing or suppressed part participant"
    );
    let (next, mut report) =
        state.proposal(change, |ids, _| curves::inspect(&curves::build(x, ids)?))?;
    ensure!(
        version == x.c.text("ModelGeometryVersion")?,
        "Assembly changed during review"
    );
    report["document_id"] = json!(document);
    report["geometry_version"] = json!(version);
    report["assembly_sha256"] = json!(before.hash()?);
    report["identities"] = identities.clone();
    if change.is_some()
        && matches!(&state.definition,Definition::Hole{user_parameters,..} if !user_parameters.is_empty())
    {
        report["hole_scope"] = user_length_scope(x.c)?;
    }
    if matches!((&state.definition,change), (Definition::Revolve{extent,..},Some(Change::Revolve{extent:to})) if extent.direction != to.direction)
    {
        report["blocked_reason"] = json!(
            "Inventor 2023 IAM rejected native direction changes. Use revolve_sector to reposition the section while retaining the original extent type."
        );
    } else if matches!(change, Some(Change::Sweep { path: Some(_), .. })) {
        report["blocked_reason"] = json!(
            "Inventor 2023 IAM rejected SweepFeature.Path with E_NOTIMPL. Use sweep_vertices to move the existing path."
        );
    } else if matches!(change, Some(Change::SweepSpline { .. }))
        && ["path", "guide"]
            .iter()
            .any(|&side| report["effects"][side]["requires_native_weights"] == true)
    {
        report["blocked_reason"] = json!(
            "Exact weighted preview only. Inventor 2023 IAM fixed spline edits can discard weights. Specify polynomial_tolerance_mm on the affected segment to review a bounded polynomial alternative."
        );
    } else if let Some(change) = change {
        if matches!(
            change,
            Change::Revolve { .. } | Change::RevolveSector { .. }
        ) && matches!(&state.definition,Definition::Revolve{extent,..} if extent.opposite_deg.is_some() || extent.direction == Sense::Symmetric)
        {
            report["angle_guard"] = limits::angle_guard(x.c, &f)?;
        }
        match change {
            Change::RevolveLimit {
                extent,
                geometry_version,
            } => {
                ensure!(
                    geometry_version == &version,
                    "Assembly changed since face selection"
                );
                report["limit_guard"] = extent.guard(x.c, &f)?;
            }
            Change::RevolvePlanes {
                geometry_version, ..
            } => {
                ensure!(*geometry_version == version, "Stale stop planes");
                let Definition::RevolvePlanes { stops } = &state.definition else {
                    bail!("Missing original stop planes")
                };
                report["stop_guard"] = stops.guard(x.c, &f)?;
            }
            Change::RevolveSector { .. } => report["sector_guard"] = sector::guard(x.c, &f)?,
            Change::SweepRoute { .. } | Change::SweepSpline { .. } => {
                report["route_guard"] = route::apply(x, &f, change, &next, None)?
            }
            Change::SweepTrace { .. } => trace(x, &f, &state.definition, &next, false)?,
            Change::SweepRebuild {
                path,
                replace_feature_key,
            } => {
                report["replacement"] = rebuild::review(x.c, &f, path, replace_feature_key)?;
            }
            Change::LinkedHole { .. }
            | Change::HoleDimensions { .. }
            | Change::HoleParameters { .. } => report["hole_history"] = feature_history(x.c, &f)?,
            _ => vertices(x, &f, change, false)?,
        }
        ensure!(
            version == x.c.text("ModelGeometryVersion")?,
            "Assembly changed during edit checks"
        );
        report["can_apply"] = json!(true);
        report["fingerprint"] = json!(references::hash(&serde_json::to_vec(&report)?));
    }
    Ok(Review {
        report,
        f,
        next,
        before,
        identities,
        original: state.definition,
    })
}
pub(super) fn reviewed(x: &Ctx<'_>, p: &CutEdit) -> Result<Review> {
    let review = plan(x, &p.document_id, &p.target, Some(&p.change))?;
    ensure!(
        review.report["can_apply"] == true && review.report["fingerprint"] == p.fingerprint,
        "Stale assembly cut edit. Review the current definition"
    );
    Ok(review)
}
fn set_angle(f: &Obj, from: &Angular, to: &Angular) -> Result<()> {
    ensure!(
        from.direction == to.direction && from.direction != Sense::Full,
        "Retain the native angular extent"
    );
    let primary = ("Extent", from.angle_deg, to.angle_deg);
    let mut steps = vec![primary];
    if let (Some(a), Some(b)) = (from.opposite_deg, to.opposite_deg) {
        steps.push(("ExtentTwo", a, b));
    }
    steps.sort_by_key(|(_, a, b)| b > a);
    for (k, a, b) in steps {
        if (a - b).abs() > 1e-8 {
            f.obj(k)?.obj("Angle")?.set("Value", b.to_radians())?;
        }
    }
    Ok(())
}
fn move_centers(x: &Ctx<'_>, f: &Obj, moves: &[Relocate]) -> Result<()> {
    let pts = f.obj("HoleCenterPoints")?;
    let s = pts.item(1)?.obj("Parent")?;
    for m in moves {
        let pt = pts.item(m.index)?;
        let state = mobility(&pt)?;
        ensure!(state != Mobility::Locked, "Center is no longer movable");
        if state == Mobility::Grounded {
            pt.obj("Constraints")?.item(1)?.call("Delete", vec![])?;
        }
        pt.call("MoveTo", vec![x.p2(m.position_mm)?.as_arg()])?;
        if state == Mobility::Grounded {
            s.obj("GeometricConstraints")?
                .call("AddGround", vec![pt.as_arg()])?;
        }
    }
    s.call("Solve", vec![])?;
    Ok(())
}
pub(super) fn apply(x: &Ctx<'_>, p: &CutEdit, mut r: Review) -> Result<Value> {
    let guard = &r.report["angle_guard"];
    if !guard.is_null() {
        ensure!(
            limits::angle_guard(x.c, &r.f)? == *guard,
            "Revolve angle parameters changed before writing"
        );
    }
    match (&p.change, &r.original) {
        (
            Change::RevolvePlanes {
                geometry_version, ..
            },
            Definition::RevolvePlanes { stops },
        ) => {
            ensure!(
                x.c.text("ModelGeometryVersion")? == *geometry_version,
                "Stale stop selection"
            );
            let Definition::RevolvePlanes { stops: next } = &r.next.definition else {
                bail!("Missing approved stop planes")
            };
            stops.apply(x, &r.f, next, &r.report["stop_guard"])?;
        }
        (
            Change::RevolveLimit {
                extent,
                geometry_version,
            },
            Definition::RevolveLimit { .. },
        ) => {
            ensure!(
                x.c.text("ModelGeometryVersion")? == *geometry_version,
                "Stale face selection"
            );
            extent.apply(x.c, &r.f, &r.report["limit_guard"])?;
        }
        (
            Change::RevolveSector { .. },
            Definition::Revolve {
                extent: old,
                frame: Some(prev),
                ..
            },
        ) => {
            let Definition::Revolve {
                extent,
                frame: Some(frame),
                ..
            } = &r.next.definition
            else {
                bail!("Missing approved section")
            };
            if !frame.same_plane(prev) {
                sector::move_plane(x, &r.f, frame)?;
            }
            if !old.matches(extent) {
                set_angle(&r.f, old, extent)?;
            }
        }
        (Change::Revolve { extent }, Definition::Revolve { extent: old, .. }) => {
            set_angle(&r.f, old, extent)?
        }
        (Change::SweepRoute { .. } | Change::SweepSpline { .. }, Definition::Sweep { .. }) => {
            route::apply(x, &r.f, &p.change, &r.next, Some(&r.report["route_guard"]))?;
        }
        (Change::SweepTrace { .. }, Definition::Sweep { .. }) => {
            trace(x, &r.f, &r.original, &r.next, true)?
        }
        (Change::SweepRebuild { path, .. }, Definition::Sweep { .. }) => {
            rebuild::apply(x, &r.f, path, &r.next, &r.report["replacement"])?
        }
        (Change::SweepVertices { .. }, Definition::Sweep { .. }) => {
            vertices(x, &r.f, &p.change, true)?
        }
        (
            Change::Sweep {
                path: None,
                guide: Some(ids),
            },
            Definition::Sweep { .. },
        ) => {
            let mode = r.f.obj("Definition")?.int("ProfileScaling")?;
            r.f.call(
                "SetUsingPathAndGuideRail",
                vec![curves::build(x, ids)?.as_arg(), mode.into()],
            )?;
        }
        (
            Change::LinkedHole { .. }
            | Change::HoleDimensions { .. }
            | Change::HoleParameters { .. },
            Definition::Hole {
                centers,
                user_parameters,
                ..
            },
        ) => {
            if !user_parameters.is_empty() {
                ensure!(
                    user_length_scope(x.c)? == r.report["hole_scope"],
                    "Assembly member or edit scope changed before writing parameters"
                );
            }
            linked::apply(x, &r.f, centers, user_parameters, &p.change, &r.identities)?;
            if !user_parameters.is_empty() {
                ensure!(
                    user_length_scope(x.c)? == r.report["hole_scope"],
                    "Assembly member or edit scope changed during the edit"
                );
            }
        }
        (Change::DimensionedHole { moves }, Definition::Hole { .. }) => {
            let points = r.f.obj("HoleCenterPoints")?;
            for m in moves {
                let pt = points.item(m.index)?;
                xy::Pair::inspect(&pt)?.drive(&pt, m.position_mm)?;
                pt.obj("Parent")?.call("Solve", vec![])?;
            }
        }
        (Change::Hole { moves }, Definition::Hole { .. }) => move_centers(x, &r.f, moves)?,
        _ => bail!("Mismatched edit family"),
    }
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?,
        "Failed to regenerate assembly cut"
    );
    let (f, actual, ids) = inspect(
        x.c,
        &p.target,
        matches!(&p.change, Change::HoleParameters { .. }),
    )?;
    let mut expected = r.identities.clone();
    let mut replacement = Value::Null;
    if matches!(p.change, Change::SweepRebuild { .. }) {
        replacement = json!({"previous_feature":r.identities["feature"],"new_feature":ids["feature"],"history_index":r.report["replacement"]["history"]["index"]});
        expected["feature"] = ids["feature"].clone();
    } else {
        ensure!(f.same(&r.f)?, "The original feature object was replaced");
    }
    ensure!(
        ids == expected,
        "Feature, sketch or participant identities changed"
    );
    spline::resolve_fits(&mut r.next, &r.original, &actual, &p.change)?;
    ensure!(
        r.next.matches(&actual),
        "Actual feature definition differs from the approved edit"
    );
    let mut solved_route = None;
    if matches!(
        p.change,
        Change::SweepRoute { .. } | Change::SweepSpline { .. }
    ) {
        let guard = route::apply(x, &f, &p.change, &actual, None)?;
        ensure!(
            route_regenerated(&r.report["route_guard"], &guard),
            "Changed feature order, parameters, path endpoints or constraints"
        );
        let Definition::Sweep { path, guide } = &r.next.definition else {
            bail!("Missing approved sweep route")
        };
        let mut report_guard = false;
        for (role, chain) in [("path", Some(path)), ("guide", guide.as_ref())] {
            if !driven_chain(&guard[role]) {
                continue;
            }
            let chain = chain.context("Missing approved sweep rail")?;
            ensure!(
                side_targets_match(
                    &guard[role],
                    chain
                        .iter()
                        .map(route::driving_size)
                        .collect::<Result<Vec<_>>>()?
                        .into_iter()
                ),
                "Sweep user length differs from the approved segment length"
            );
            if role == "guide"
                || guard[role]["mode"] == "driving_rail"
                || guard[role]["segments"].as_array().is_some_and(|s| {
                    s.iter().any(|r| {
                        r["orientation"] == "tangent_turn"
                            || r["orientation"] == "radial_turn"
                            || r["formula"].is_string()
                            || r["joint_alignment"].is_object()
                    })
                })
            {
                report_guard = true;
            }
        }
        if report_guard {
            solved_route = Some(guard);
        }
    }
    if matches!(
        p.change,
        Change::LinkedHole { .. } | Change::HoleDimensions { .. } | Change::HoleParameters { .. }
    ) {
        ensure!(
            r.report["hole_history"] == feature_history(x.c, &f)?,
            "Changed feature order or sketch identities"
        );
    }
    let guard = &r.report["angle_guard"];
    if !guard.is_null() {
        ensure!(
            limits::angle_guard(x.c, &f)? == *guard,
            "Native angle parameters changed identity"
        );
    }
    if let Definition::RevolvePlanes { stops } = &actual.definition {
        ensure!(
            stops.guard(x.c, &f)? == r.report["stop_guard"],
            "Changed stop or section identity"
        );
    }
    if let Change::RevolveLimit { extent, .. } = &p.change {
        ensure!(
            extent.guard(x.c, &f)? == r.report["limit_guard"],
            "Revolve boundary or feature history changed"
        );
    }
    if matches!(p.change, Change::RevolveSector { .. }) {
        ensure!(
            r.report["sector_guard"] == sector::guard(x.c, &f)?,
            "Changed work plane, sketch entities, parameters or history"
        );
    }
    let after = Snapshot::read(x.c)?;
    r.before
        .verify_allowed(&after, |o| actual.participants.contains(o))?;
    let mut delta = vec![];
    for o in &actual.participants {
        let initial = r.before.volumes[o];
        let current = after.volumes[o];
        ensure!(current > 1e-7, "Edit removed a complete participant");
        delta.push(json!({"occurrence":o,"before_mm3":initial,"after_mm3":current,"net_removed_mm3":initial-current}));
    }
    let mut result = json!({"state":actual,"identities":ids,"replacement":replacement,"participants":delta,"geometry_version":x.c.text("ModelGeometryVersion")?,"assembly_sha256":after.hash()?});
    if let Some(guard) = solved_route {
        result["route_guard"] = guard;
    }
    Ok(result)
}

// Check the complete native signature before any edit. None means inspection
// only, including the post-solve readback. A missing driver in the feature's
// history cannot be approved even if the sketch parameter itself is readable.
pub(super) fn authorize_route(approved: Option<&Value>, guard: &Value) -> Result<bool> {
    ensure!(
        route_regenerated(guard, guard),
        "Missing or ambiguous sweep driver in feature history"
    );
    let Some(expected) = approved else {
        return Ok(false);
    };
    ensure!(
        expected == guard,
        "Route identities or constraints changed before edit"
    );
    Ok(true)
}

// Explicit units take precedence over the parameter's display units. A bare
// number is checked at native read time using the IAM unit conversion.
pub(super) fn sweep_literal(expression: &str, scale: Option<f64>, value_mm: f64) -> bool {
    let Some((n, suffix)) = xy::parse_literal(expression) else {
        return false;
    };
    value_mm > EPS
        && value_mm <= 1e6
        && suffix
            .or(scale)
            .is_none_or(|factor| (n * factor - value_mm).abs() < EPS)
}

// Only explicit angular literals (or a bare number in the parameter's
// native angular units) are writable. Never treat radians as degrees.
pub(super) fn turn_literal(expression: &str, units: &str) -> Option<f64> {
    let unit = units.trim().to_ascii_lowercase();
    if !matches!(unit.as_str(), "deg" | "rad" | "°" | "度") {
        return None;
    }
    let number = crate::modeling::revolution::angle_literal(expression)?;
    let s = expression.trim().to_ascii_lowercase();
    let rad = s.ends_with("rad")
        || (unit == "rad" && !["deg", "°", "度"].iter().any(|suffix| s.ends_with(suffix)));
    let degrees = if rad { number.to_degrees() } else { number };
    (degrees > EPS && degrees < 180. - EPS).then_some(degrees)
}

// Preserve the dimension's formula, row order and complete native identity.
// The user length itself may also be listed in SweepFeature.Parameters.
fn stable_user_route(guard: &Value) -> Option<Value> {
    let path = &guard["path"];
    let user = &path["user"];
    let model = path["parameter"].as_str()?;
    let driver = user["name"].as_str()?;
    let literal = user["expression"].as_str()?;
    if path["mode"] != "user_length"
        || model.is_empty()
        || driver.is_empty()
        || model.eq_ignore_ascii_case(driver)
        || user["key"].as_str()?.is_empty()
        || path["parameter_key"].as_str()?.is_empty()
        || user["key"] == path["parameter_key"]
        || user["units"].as_str()?.trim().is_empty()
        || !sweep_literal(literal, None, user["value_mm"].as_f64()?)
    {
        return None;
    }
    let mut model_found = false;
    let mut user_index = None;
    for (i, row) in guard["parameters"].as_array()?.iter().enumerate() {
        if row.as_array()?.len() != 2 {
            return None;
        }
        let name = row[0].as_str()?;
        let expression = row[1].as_str()?;
        if name == model {
            if model_found || expression.trim() != driver {
                return None;
            }
            model_found = true;
        } else if name == driver {
            if user_index.is_some() || expression != literal {
                return None;
            }
            user_index = Some(i);
        }
    }
    if !model_found {
        return None;
    }
    let mut stable = guard.clone();
    stable["path"]["user"]["expression"] = Value::Null;
    stable["path"]["user"]["value_mm"] = Value::Null;
    if let Some(i) = user_index {
        stable["parameters"][i][1] = Value::Null;
    }
    Some(stable)
}

// A literal, a single driver and a formula with multiple inputs have distinct
// signatures. Never let a missing or malformed input fall back to a literal.
fn chain_inputs(segment: &Value) -> Option<&[Value]> {
    match (
        segment.get("user"),
        segment.get("users"),
        segment.get("formula"),
    ) {
        (None, None, None) => Some(&[]),
        (Some(user), None, None | Some(Value::String(_))) => Some(std::slice::from_ref(user)),
        (None, Some(Value::Array(users)), Some(Value::String(_))) if users.len() >= 2 => {
            Some(users)
        }
        _ => None,
    }
}

fn system_length(users: &[Value], formula: &Value) -> Option<f64> {
    let mut inputs: Vec<(String, f64)> = Vec::with_capacity(users.len());
    for user in users {
        let name = user["name"].as_str()?;
        if inputs.last().is_some_and(|(prev, _)| prev.as_str() >= name) {
            return None;
        }
        inputs.push((name.to_owned(), user["value_mm"].as_f64()?));
    }
    linked::system_value(&inputs, formula.as_str()?).ok()
}

// Only literal rows can be written. A dimension referring to user lengths
// keeps its formula, even if the inputs have no rows in SweepFeature.Parameters.
fn driven_chain(side: &Value) -> bool {
    matches!(
        side["mode"].as_str(),
        Some("driving_chain" | "driving_bend" | "driving_rail")
    )
}

fn chain_writes(guard: &Value) -> Option<Vec<usize>> {
    let mut keys = BTreeSet::new();
    let mut names = BTreeSet::new();
    let mut writes = Vec::new();
    let mut scope = None;
    for role in ["path", "guide"] {
        let side = &guard[role];
        if !driven_chain(side) {
            continue;
        }
        if scope
            .replace(&side["scope"])
            .is_some_and(|old| old != &side["scope"])
        {
            return None;
        }
        writes.extend(side_writes(
            &guard["parameters"],
            side,
            &mut keys,
            &mut names,
        )?);
    }
    scope.map(|_| writes)
}

// A rail may share a model state with its path. Each sketch, constraint,
// dimension and driving user parameter still has a single owning chain.
fn side_writes(
    history_rows: &Value,
    path: &Value,
    keys: &mut BTreeSet<String>,
    names: &mut BTreeSet<String>,
) -> Option<Vec<usize>> {
    let segments = path["segments"].as_array()?;
    let vertices = path["vertex_keys"].as_array()?;
    let scope = &path["scope"];
    let members = scope["member_count"].as_i64()?;
    let edit_scope = scope["edit_scope"].as_i64()?;
    if !(1..=128).contains(&segments.len())
        || (segments.len() == 1) != (path["mode"] == "driving_rail")
        || vertices.len() != segments.len() + 1
        || scope["model_state"].as_str()?.trim().is_empty()
        || members < 1
        || !(edit_scope == 57601 || (members == 1 && edit_scope == 57602))
    {
        return None;
    }
    let rows = history_rows.as_array()?;
    let mut history = BTreeMap::new();
    for (i, row) in rows.iter().enumerate() {
        let name = row[0].as_str()?;
        if row.as_array()?.len() != 2
            || !row[1].is_string()
            || name.trim().is_empty()
            || history.insert(name.to_lowercase(), i).is_some()
        {
            return None;
        }
    }
    let mut unique = |v: &Value| {
        let key = v.as_str()?;
        (!key.trim().is_empty() && keys.insert(key.to_owned())).then_some(())
    };
    unique(&path["sketch_key"])?;
    unique(&path["ground_key"])?;
    for vertex in vertices {
        unique(vertex)?;
    }
    let mut writes = Vec::new();
    let mut selected = false;
    let mut models = BTreeSet::new();
    let mut users = BTreeMap::new();
    let mut previous = None;
    let bends = path["mode"] == "driving_bend";
    let mut has_arc = false;
    if !driven_chain(path) {
        return None;
    }
    for (at, segment) in segments.iter().enumerate() {
        unique(&segment["dimension_key"])?;
        unique(&segment["parameter_key"])?;
        let orientation = segment["orientation"].as_str()?;
        let radial = orientation == "radial_turn";
        let variable = radial || orientation == "tangent_turn";
        let prior_radial = at > 0 && segments[at - 1]["orientation"] == "radial_turn";
        // Central angles also work without straight legs between bends.
        // Only the end of a radial run needs an aligned exit line.
        let follows_turn = (prior_radial && !radial)
            || (at > 0 && segments[at - 1]["orientation"] == "tangent_turn");
        if (orientation == "aligned") != follows_turn || variable != segment.get("angle").is_some()
        {
            return None;
        }
        let joint = at > 0
            && (orientation == "quarter_turn" || radial)
            && segments[at - 1]["orientation"] == "quarter_turn";
        if segment.as_object()?.contains_key("joint_alignment") != joint {
            return None;
        }
        if variable || orientation == "quarter_turn" {
            if !bends
                || at == 0
                || at + 1 == segments.len()
                || (orientation == "tangent_turn"
                    && segments[at - 1]["orientation"] == "quarter_turn")
                || ["line_key", "axis_key"]
                    .iter()
                    .any(|k| segment.get(*k).is_some())
            {
                return None;
            }
            has_arc = true;
            unique(&segment["arc_key"])?;
            unique(&segment["center_key"])?;
            let [incoming, outgoing] = segment["tangent_keys"].as_array()?.as_slice() else {
                return None;
            };
            if joint {
                // Exactly one shared constraint at this seam. It must equal
                // the immediately preceding outgoing tangent, never any
                // arbitrary previous identity. The alignment fixes one DOF.
                let j = &segment["joint_alignment"];
                let axis = j["axis"].as_str()?;
                if incoming != &segments[at - 1]["tangent_keys"][1]
                    || !matches!(j["link"].as_str()?, "entry" | "exit" | "centers")
                    || !matches!(axis, "horizontal" | "vertical")
                    || Some(axis) != previous
                {
                    return None;
                }
                unique(&j["key"])?;
                previous = Some(if axis == "horizontal" {
                    "vertical"
                } else {
                    "horizontal"
                });
            } else if prior_radial {
                if !radial || incoming != &segments[at - 1]["tangent_keys"][1] {
                    return None;
                }
            } else {
                unique(incoming)?;
            }
            unique(outgoing)?;
            if variable {
                let angle = &segment["angle"];
                unique(&angle["dimension_key"])?;
                unique(&angle["parameter_key"])?;
                let name = angle["parameter"].as_str()?;
                let id = name.to_lowercase();
                let i = *history.get(&id)?;
                if rows[i][0] != name
                    || !models.insert(id)
                    || !angle["first_is_entry"].is_boolean()
                    || !angle["supplementary"].is_boolean()
                    || ["user", "users", "formula"]
                        .iter()
                        .any(|k| angle.get(*k).is_some())
                {
                    return None;
                }
                turn_literal(rows[i][1].as_str()?, angle["units"].as_str()?)?;
                if angle["edited"].as_bool()? {
                    selected = true;
                    writes.push(i);
                }
            }
        } else {
            if !matches!(orientation, "horizontal" | "vertical" | "aligned")
                || (!follows_turn && previous == Some(orientation))
                || ["arc_key", "center_key", "tangent_keys"]
                    .iter()
                    .any(|k| segment.get(*k).is_some())
            {
                return None;
            }
            unique(&segment["line_key"])?;
            if follows_turn {
                if segment.get("axis_key").is_some() {
                    return None;
                }
            } else {
                unique(&segment["axis_key"])?;
            }
            previous = Some(orientation);
        }
        let name = segment["parameter"].as_str()?;
        let id = name.to_lowercase();
        let i = *history.get(&id)?;
        if !segment["reversed"].is_boolean()
            || segment["units"].as_str()?.trim().is_empty()
            || rows[i][0] != name
            || !models.insert(id)
        {
            return None;
        }
        let edited = segment["edited"].as_bool()?;
        selected |= edited;
        let expression = rows[i][1].as_str()?;
        let inputs = chain_inputs(segment)?;
        if inputs.is_empty() {
            if !xy::literal(expression) {
                return None;
            }
            if edited {
                writes.push(i);
            }
            continue;
        }
        if let Some(formula) = segment.get("formula") {
            if formula.as_str()? != expression {
                return None;
            }
            if let [user] = inputs {
                linked::evaluate_affine_length(
                    expression,
                    user["name"].as_str()?,
                    user["value_mm"].as_f64()?,
                )
                .ok()?;
            } else {
                system_length(inputs, formula)?;
            }
        } else if expression.trim() != inputs[0]["name"].as_str()? {
            return None;
        }
        // A shared input joins all its readers, including single-input ones.
        // Its identity and selection must agree on every leg of the component.
        for user in inputs {
            let driver = user["name"].as_str()?;
            let literal = user["expression"].as_str()?;
            if driver.trim().is_empty()
                || user["units"].as_str()?.trim().is_empty()
                || !sweep_literal(literal, None, user["value_mm"].as_f64()?)
            {
                return None;
            }
            let id = driver.to_lowercase();
            if let Some(prior) = users.insert(id.clone(), (user, edited)) {
                if prior != (user, edited) {
                    return None;
                }
                continue;
            }
            unique(&user["key"])?;
            if let Some(&j) = history.get(&id) {
                if rows[j][0] != driver || rows[j][1] != literal {
                    return None;
                }
                if edited {
                    writes.push(j);
                }
            }
        }
    }
    (selected
        && bends == has_arc
        && models
            .into_iter()
            .chain(users.into_keys())
            .all(|name| names.insert(name)))
    .then_some(writes)
}

fn stable_chain_route(guard: &Value) -> Option<Value> {
    let writes = chain_writes(guard)?;
    let mut stable = guard.clone();
    for i in writes {
        stable["parameters"][i][1] = Value::Null;
    }
    for role in ["path", "guide"] {
        if driven_chain(&stable[role]) {
            stable_inputs(&mut stable[role])?;
        }
    }
    Some(stable)
}

fn stable_inputs(side: &mut Value) -> Option<()> {
    for segment in side["segments"].as_array_mut()? {
        if segment["edited"] != true {
            continue;
        }
        let inputs = if segment.get("users").is_some() {
            segment["users"].as_array_mut()?.as_mut_slice()
        } else if let Some(user) = segment.get_mut("user") {
            std::slice::from_mut(user)
        } else {
            continue;
        };
        for user in inputs {
            user["expression"] = Value::Null;
            user["value_mm"] = Value::Null;
        }
    }
    Some(())
}

// The pre-write guard records current values. Compare solved user lengths
// against the separately approved geometry, including every shared use.
#[cfg(test)]
fn chain_targets_match(guard: &Value, lengths: impl ExactSizeIterator<Item = f64>) -> bool {
    side_targets_match(&guard["path"], lengths)
}
fn side_targets_match(side: &Value, lengths: impl ExactSizeIterator<Item = f64>) -> bool {
    side["segments"].as_array().is_some_and(|segments| {
        segments.len() == lengths.len()
            && segments.iter().zip(lengths).all(|(segment, target)| {
                let Some(inputs) = chain_inputs(segment) else {
                    return false;
                };
                let [user] = inputs else {
                    return inputs.is_empty()
                        || system_length(inputs, &segment["formula"])
                            .is_some_and(|mm| (mm - target).abs() < EPS);
                };
                let Some(mm) = user["value_mm"].as_f64() else {
                    return false;
                };
                if segment["formula"].is_null() {
                    return (mm - target).abs() < EPS;
                }
                let (Some(formula), Some(driver)) =
                    (segment["formula"].as_str(), user["name"].as_str())
                else {
                    return false;
                };
                linked::check_affine_length(formula, driver, mm, target).is_ok()
            })
    })
}

// Keep raw expressions in the fingerprint and pre-write comparison. After
// the native geometry readback only approved literals may have changed.
fn route_regenerated(approved: &Value, actual: &Value) -> bool {
    if ["path", "guide"]
        .iter()
        .any(|&role| driven_chain(&approved[role]))
    {
        return stable_chain_route(approved)
            .is_some_and(|old| stable_chain_route(actual).is_some_and(|new| new == old));
    }
    if approved["path"]["mode"] == "user_length" {
        return stable_user_route(approved)
            .is_some_and(|old| stable_user_route(actual).is_some_and(|new| new == old));
    }
    if approved["path"]["mode"] != "driving_length" {
        return approved == actual;
    }
    let Some(name) = approved["path"]["parameter"]
        .as_str()
        .filter(|n| !n.is_empty())
    else {
        return false;
    };
    let Some(rows) = approved["parameters"].as_array() else {
        return false;
    };
    let mut candidates = rows.iter().enumerate().filter(|(_, r)| r[0] == name);
    let Some((i, old)) = candidates.next() else {
        return false;
    };
    let Some(new) = actual["parameters"].get(i) else {
        return false;
    };
    if candidates.next().is_some()
        || [old, new].iter().any(|r| {
            r.as_array().is_none_or(|items| items.len() != 2)
                || r[0] != name
                || !r[1].as_str().is_some_and(xy::literal)
        })
    {
        return false;
    }
    let mut expected = approved.clone();
    expected["parameters"][i][1] = new[1].clone();
    expected == *actual
}

#[cfg(test)]
mod route_checks {
    use super::*;

    fn chain_guard() -> Value {
        let segments = ["horizontal", "vertical", "horizontal"]
            .iter()
            .enumerate()
            .map(|(i, orientation)| {
                json!({
                    "line_key":format!("line-{i}"), "axis_key":format!("axis-{i}"),
                    "dimension_key":format!("dim-{i}"), "parameter_key":format!("param-{i}"),
                    "parameter":format!("d{}", i + 10), "units":"in",
                    "orientation":orientation, "reversed":i == 1, "edited":i != 1
                })
            })
            .collect::<Vec<_>>();
        json!({
            "path":{"mode":"driving_chain","sketch_key":"sketch","ground_key":"anchor",
                "scope":{"model_state":"[Primary]","member_count":1,"edit_scope":57602},
                "vertex_keys":["p0","p1","p2","p3"],"segments":segments},
            "parameters":[["d1","0 deg"],["d12","10 mm"],["d11","1.5 cm"],
                ["d2","Twist"],["d10","8 mm"]],
            "profile":{"sketch":"section"},"order":[["Channel",null]]
        })
    }

    fn bend_guard() -> Value {
        let mut g = chain_guard();
        g["path"]["mode"] = json!("driving_bend");
        let sections = &mut g["path"]["segments"];
        sections[2]["orientation"] = json!("vertical");
        sections[1] = json!({
            "arc_key":"arc-1","center_key":"center","tangent_keys":["incoming","outgoing"],
            "dimension_key":"dim-1","parameter_key":"param-1","parameter":"d11","units":"mm",
            "orientation":"quarter_turn","reversed":true,"edited":true
        });
        g
    }

    fn turn_guard() -> Value {
        let mut guard = bend_guard();
        let segs = &mut guard["path"]["segments"];
        for i in 0..3 {
            segs[i]["edited"] = json!(false);
        }
        segs[1]["orientation"] = json!("tangent_turn");
        segs[1]["angle"] = json!({"parameter":"d19","dimension_key":"angle","parameter_key":"pa",
            "units":"deg","edited":true,"first_is_entry":true,"supplementary":false});
        segs[2]["orientation"] = json!("aligned");
        segs[2].as_object_mut().unwrap().remove("axis_key");
        guard["parameters"]
            .as_array_mut()
            .unwrap()
            .push(json!(["d19", "60 deg"]));
        guard
    }

    #[test]
    fn both_driven_rails_are_authorized_as_one_edit() {
        let mut g = chain_guard();
        let mut rail = json!({
            "mode":"driving_chain","sketch_key":"rail","ground_key":"r-ground",
            "scope":g["path"]["scope"],"vertex_keys":["r0","r1","r2"],
            "segments":[
                {"line_key":"r-l1","axis_key":"r-a1","dimension_key":"r-d1","parameter_key":"r-k1",
                 "parameter":"d30","units":"mm","orientation":"vertical","edited":false,"reversed":true},
                {"line_key":"r-l2","axis_key":"r-a2","dimension_key":"r-d2","parameter_key":"r-k2",
                 "parameter":"d31","units":"mm","orientation":"horizontal","edited":true,"reversed":false}
            ]
        });
        g["parameters"]
            .as_array_mut()
            .unwrap()
            .extend([json!(["d30", "8 mm"]), json!(["d31", "5 mm"])]);
        g["guide"] = rail.take();
        assert_eq!(chain_writes(&g).unwrap(), [4, 1, 6]);
        let mut solved = g.clone();
        solved["parameters"][4][1] = json!("9 mm");
        solved["parameters"][6][1] = json!("3 mm");
        assert!(route_regenerated(&g, &solved));
        assert!(authorize_route(Some(&g), &solved).is_err());
        solved["parameters"][5][1] = json!("2 mm");
        assert!(!route_regenerated(&g, &solved));
        for (ptr, value) in [
            ("/guide/sketch_key", json!("sketch")),
            ("/guide/segments/1/parameter", json!("d11")),
            ("/guide/segments/0/axis_key", json!("axis-0")),
            ("/guide/vertex_keys/0", json!("p0")),
            ("/guide/scope/model_state", json!("Secondary")),
        ] {
            let mut bad = g.clone();
            *bad.pointer_mut(ptr).unwrap() = value;
            assert!(chain_writes(&bad).is_none(), "{ptr}");
        }
        g.as_object_mut().unwrap().remove("path");
        assert_eq!(chain_writes(&g).unwrap(), [6]);

        // A guide can consist of just one independently driven line.
        g["guide"]["segments"].as_array_mut().unwrap().remove(0);
        g["guide"]["vertex_keys"].as_array_mut().unwrap().remove(0);
        assert!(chain_writes(&g).is_none());
        g["guide"]["mode"] = json!("driving_rail");
        assert_eq!(chain_writes(&g).unwrap(), [6]);
        let mut after = g.clone();
        after["parameters"][6][1] = json!("7 mm");
        assert!(route_regenerated(&g, &after));
        after["parameters"][5][1] = json!("4 mm");
        assert!(!route_regenerated(&g, &after));
    }

    #[test]
    fn alignment_at_the_end_of_a_fixed_bend_allows_the_next_angle_to_vary() {
        let mut g = turn_guard();
        g["path"]["segments"][1]["orientation"] = json!("radial_turn");
        g["path"]["segments"][1]["joint_alignment"] =
            json!({"axis":"horizontal","key":"seam","link":"centers"});
        g["path"]["segments"][1]["tangent_keys"][0] = json!("seam-tangent");
        g["path"]["segments"].as_array_mut().unwrap().insert(1,json!({
            "arc_key":"entry","center_key":"entry-center","tangent_keys":["first","seam-tangent"],
            "dimension_key":"entry-d","parameter_key":"entry-p","parameter":"r1","units":"mm",
            "orientation":"quarter_turn","reversed":false,"edited":true
        }));
        g["parameters"]
            .as_array_mut()
            .unwrap()
            .push(json!(["r1", "3 mm"]));
        g["path"]["vertex_keys"]
            .as_array_mut()
            .unwrap()
            .push(json!("v4"));
        assert_eq!(chain_writes(&g).unwrap(), [6, 5]);
        let mut solved = g.clone();
        solved["parameters"][5][1] = json!("70 deg");
        solved["parameters"][6][1] = json!("4 mm");
        assert!(route_regenerated(&g, &solved));
        solved["path"]["segments"][2]["tangent_keys"][0] = json!("incoming");
        assert!(chain_writes(&solved).is_none());
        g["path"]["segments"][2]
            .as_object_mut()
            .unwrap()
            .remove("joint_alignment");
        assert!(chain_writes(&g).is_none());
    }

    #[test]
    fn two_turns_share_the_middle_line_but_never_their_dimension_keys_or_permissions() {
        let mut guard = turn_guard();
        guard["path"]["vertex_keys"] = json!(["p0", "p1", "p2", "p3", "p4", "p5"]);
        guard["path"]["segments"].as_array_mut().unwrap().extend([
            json!({
                "arc_key":"arc-3","center_key":"c3","tangent_keys":["in3","out3"],
                "dimension_key":"dim-3","parameter_key":"param-3","parameter":"d20","units":"in",
                "orientation":"tangent_turn","reversed":false,"edited":false,
                "angle":{"parameter":"d21","dimension_key":"turn3","parameter_key":"pa3",
                     "units":"deg","edited":true,"first_is_entry":false,"supplementary":true}
            }),
            json!({
                "line_key":"line-4","dimension_key":"dim-4","parameter_key":"param-4",
                "parameter":"d22","units":"in","orientation":"aligned","reversed":true,"edited":false
            }),
        ]);
        guard["parameters"].as_array_mut().unwrap().extend([
            json!(["d22", "6 mm"]),
            json!(["d21", "75 deg"]),
            json!(["d20", "2 mm"]),
        ]);
        assert_eq!(chain_writes(&guard).unwrap(), [5, 7]);
        let mut solved = guard.clone();
        solved["parameters"][5][1] = json!("55 deg");
        solved["parameters"][7][1] = json!("30 deg");
        assert!(route_regenerated(&guard, &solved));
        assert!(authorize_route(Some(&guard), &solved).is_err());
        for (path, value) in [
            ("/parameters/8/1", json!("2.5 mm")),
            ("/parameters/1/1", json!("9 mm")),
            ("/path/segments/3/angle/parameter_key", json!("pa")),
            ("/path/segments/3/angle/dimension_key", json!("angle")),
            ("/path/segments/3/angle/first_is_entry", json!(true)),
            ("/path/segments/3/angle/supplementary", json!(false)),
            ("/path/segments/3/tangent_keys/0", json!("outgoing")),
            ("/path/segments/2/line_key", json!("line-4")),
        ] {
            let mut changed = solved.clone();
            *changed.pointer_mut(path).unwrap() = value;
            assert!(!route_regenerated(&guard, &changed), "{path}");
        }
        for g in [&mut guard, &mut solved] {
            g["path"]["segments"][3]["angle"]["edited"] = json!(false);
        }
        assert_eq!(chain_writes(&guard).unwrap(), [5]);
        assert!(!route_regenerated(&guard, &solved));
    }

    #[test]
    fn three_adjacent_radial_turns_keep_their_tangent_and_driver_identities() {
        let mut g = turn_guard();
        g["path"]["segments"][1]["orientation"] = json!("radial_turn");
        g["path"]["vertex_keys"] = json!(["p0", "p1", "p2", "p3", "p4", "p5"]);
        for i in 2..=3 {
            let incoming = if i == 2 { "outgoing" } else { "out2" };
            let segment = json!({
                "arc_key":format!("a{i}"),"center_key":format!("c{i}"),
                "tangent_keys":[incoming, format!("out{i}")],
                "dimension_key":format!("rd{i}"),"parameter_key":format!("rp{i}"),
                "parameter":format!("r{i}"),"units":"mm","orientation":"radial_turn",
                "edited":i==2,"reversed":i==3,
                "angle":{"parameter":format!("turn{i}"),"dimension_key":format!("ad{i}"),
                          "parameter_key":format!("ap{i}"),"units":"deg","edited":i==3,
                          "first_is_entry":true,"supplementary":false}
            });
            g["path"]["segments"]
                .as_array_mut()
                .unwrap()
                .insert(i, segment);
            g["parameters"].as_array_mut().unwrap().extend([
                json!([format!("r{i}"), "3 mm"]),
                json!([format!("turn{i}"), "60 deg"]),
            ]);
        }
        assert_eq!(chain_writes(&g).unwrap(), [5, 6, 9]);
        let mut next = g.clone();
        for (i, text) in [(5, "88 deg"), (6, "4 mm"), (9, "63 deg")] {
            next["parameters"][i][1] = json!(text);
        }
        assert!(route_regenerated(&g, &next));
        assert!(authorize_route(Some(&g), &next).is_err());
        for (pointer, value) in [
            ("/path/segments/1/orientation", json!("tangent_turn")),
            ("/path/segments/2/angle/dimension_key", json!("angle")),
            ("/path/segments/2/joint_alignment", json!({})),
            ("/path/segments/3/tangent_keys/0", json!("outgoing")),
            ("/path/segments/3/angle/parameter", json!("turn2")),
            ("/path/segments/4/orientation", json!("horizontal")),
        ] {
            let mut bad = g.clone();
            if pointer.ends_with("joint_alignment") {
                bad["path"]["segments"][2]["joint_alignment"] = value;
            } else {
                *bad.pointer_mut(pointer).unwrap() = value;
            }
            assert!(chain_writes(&bad).is_none(), "{pointer}");
        }
        next["parameters"][7][1] = json!("77 deg");
        assert!(!route_regenerated(&g, &next));
    }

    #[test]
    fn turn_only_never_grants_write_access_to_the_radius() {
        let mut a = turn_guard();
        assert_eq!(chain_writes(&a).unwrap(), [5]);
        let mut b = a.clone();
        b["parameters"][5][1] = json!("110 deg");
        assert!(route_regenerated(&a, &b));
        assert!(authorize_route(Some(&a), &b).is_err());
        b["parameters"][2][1] = json!("3 mm");
        assert!(!route_regenerated(&a, &b));
        for guard in [&mut a, &mut b] {
            guard["path"]["segments"][1]["edited"] = json!(true);
        }
        assert!(route_regenerated(&a, &b));
        for guard in [&mut a, &mut b] {
            guard["path"]["segments"][1]["angle"]["edited"] = json!(false);
        }
        assert_eq!(chain_writes(&a).unwrap(), [2]);
        assert!(!route_regenerated(&a, &b));
        b["parameters"][5][1] = json!("60 deg");
        assert!(route_regenerated(&a, &b));
    }

    #[test]
    fn malformed_or_unbound_two_line_angles_never_authorize() {
        let good = turn_guard();
        for (change, v) in [
            ("/path/segments/1/angle/parameter", json!("d12")),
            ("/path/segments/1/angle/parameter_key", json!("center")),
            ("/path/segments/1/angle/dimension_key", json!("p2")),
            ("/path/segments/1/angle/units", json!("mm")),
            ("/path/segments/1/angle/edited", json!(false)),
            ("/path/segments/1/angle/first_is_entry", Value::Null),
            ("/path/segments/1/angle/supplementary", Value::Null),
            ("/path/segments/1/orientation", json!("quarter_turn")),
            ("/path/segments/2/orientation", json!("vertical")),
            ("/path/segments/0/orientation", json!("aligned")),
            ("/parameters/5/1", json!("d10 * 2")),
            ("/parameters/5/1", json!("60 mm")),
            ("/parameters/5/1", json!("60 deg + 0 deg")),
            ("/parameters/5/1", json!("200 deg")),
            ("/parameters/5/1", json!("0 rad")),
        ] {
            let mut g = good.clone();
            *g.pointer_mut(change).unwrap() = v;
            assert!(authorize_route(None, &g).is_err(), "{change}");
        }
        for change in ["first_is_entry", "supplementary"] {
            let mut g = good.clone();
            g["path"]["segments"][1]["angle"][change] = json!(change == "supplementary");
            assert!(!route_regenerated(&good, &g));
        }
    }

    #[test]
    fn explicit_turn_units_override_display_units_without_accepting_formulas() {
        for (s, u) in [
            ("60 deg", "rad"),
            ("60", "deg"),
            ("1.0471975511965976 rad", "deg"),
            ("1,0471975511965976", "rad"),
            ("60°", "deg"),
            ("60 度", "deg"),
        ] {
            assert!((turn_literal(s, u).unwrap() - 60.).abs() < EPS);
        }
        for s in [
            "",
            "d19",
            "2 cm",
            "0 deg",
            "-4",
            "3.2 rad",
            "180",
            "NaN",
            "inf",
            "60 deg / 1 ul",
        ] {
            assert!(turn_literal(s, "deg").is_none());
        }
    }

    #[test]
    fn radius_write_is_limited_to_the_reviewed_dimension_and_preserves_tangencies() {
        let mut old = bend_guard();
        for i in [0, 2] {
            old["path"]["segments"][i]["edited"] = json!(false);
        }
        assert_eq!(chain_writes(&old).unwrap(), [2]);
        assert!(authorize_route(Some(&old), &old).unwrap());
        let mut new = old.clone();
        new["parameters"][2][1] = json!("3 mm");
        assert!(route_regenerated(&old, &new));
        assert!(authorize_route(Some(&old), &new).is_err());
        for pointer in [
            "/parameters/1/1",
            "/parameters/4/1",
            "/path/segments/1/arc_key",
            "/path/segments/1/center_key",
            "/path/segments/1/tangent_keys/0",
            "/path/segments/1/tangent_keys/1",
            "/path/segments/1/parameter_key",
        ] {
            let mut broken = new.clone();
            *broken.pointer_mut(pointer).unwrap() = json!("21 mm");
            assert!(!route_regenerated(&old, &broken), "{pointer}");
        }
    }

    #[test]
    fn paired_arcs_only_share_their_common_tangent() {
        let mut g = bend_guard();
        g["path"]["segments"][2]["orientation"] = json!("horizontal");
        g["path"]["segments"].as_array_mut().unwrap().insert(
            2,
            json!({
                "arc_key":"arc-2","center_key":"center-2","tangent_keys":["outgoing","second"],
                "joint_alignment":{"axis":"horizontal","key":"joint","link":"entry"},
                "dimension_key":"dim-3","parameter_key":"param-3","parameter":"d13","units":"mm",
                "orientation":"quarter_turn","reversed":false,"edited":true
            }),
        );
        g["path"]["vertex_keys"]
            .as_array_mut()
            .unwrap()
            .push(json!("p4"));
        g["parameters"]
            .as_array_mut()
            .unwrap()
            .push(json!(["d13", "3 mm"]));
        assert_eq!(chain_writes(&g).unwrap(), [4, 2, 5, 1]);
        let mut solved = g.clone();
        solved["parameters"][5][1] = json!("4 mm");
        assert!(route_regenerated(&g, &solved));
        for (path, v) in [
            ("/path/segments/2/joint_alignment", Value::Null),
            ("/path/segments/2/joint_alignment/key", json!("p2")),
            ("/path/segments/2/joint_alignment/axis", json!("vertical")),
            ("/path/segments/2/joint_alignment/link", json!("unrelated")),
            ("/path/segments/2/tangent_keys/0", json!("different")),
            ("/path/segments/2/tangent_keys/1", json!("incoming")),
            ("/path/segments/3/orientation", json!("vertical")),
        ] {
            let mut bad = g.clone();
            *bad.pointer_mut(path).unwrap() = v;
            assert!(chain_writes(&bad).is_none(), "{path}");
        }
        solved["path"]["segments"][2]["joint_alignment"]["key"] = json!("different");
        assert!(!route_regenerated(&g, &solved));
    }

    #[test]
    fn incomplete_or_aliased_bend_guards_are_never_approved() {
        for (pointer, value) in [
            ("/path/mode", json!("driving_chain")),
            ("/path/segments/2/orientation", json!("horizontal")),
            ("/path/segments/1/tangent_keys", json!(["a", "a"])),
            ("/path/segments/1/tangent_keys", json!(["a"])),
            ("/path/segments/1/tangent_keys", json!(["a", "b", "c"])),
            ("/path/segments/1/center_key", json!("p2")),
            ("/path/segments/1/arc_key", json!("line-0")),
            ("/path/segments/1/parameter", json!("d12")),
            ("/parameters/2/1", json!("d10 / 3 ul")),
        ] {
            let mut wrong = bend_guard();
            *wrong.pointer_mut(pointer).unwrap() = value;
            assert!(authorize_route(None, &wrong).is_err(), "{pointer}");
        }
        for i in [0, 2] {
            let mut wrong = bend_guard();
            wrong["path"]["segments"].as_array_mut().unwrap().swap(i, 1);
            assert!(authorize_route(None, &wrong).is_err());
        }
        let mut wrong = chain_guard();
        wrong["path"]["mode"] = json!("driving_bend");
        assert!(authorize_route(None, &wrong).is_err());
    }

    #[test]
    fn chain_writes_follow_parameter_names_and_exact_edited_flags() {
        let old = chain_guard();
        assert_eq!(chain_writes(&old).unwrap(), [4, 1]);
        assert!(!authorize_route(None, &old).unwrap());
        assert!(authorize_route(Some(&old), &old).unwrap());
        let mut updated = old.clone();
        updated["parameters"][4][1] = json!("12 mm");
        updated["parameters"][1][1] = json!("0.5 in");
        assert!(route_regenerated(&old, &updated));
        assert!(authorize_route(Some(&old), &updated).is_err());
        let mut single = old.clone();
        for i in 0..3 {
            single["path"]["segments"][i]["edited"] = json!(i == 1);
        }
        let mut changed = single.clone();
        changed["parameters"][2][1] = json!("18 mm");
        assert!(route_regenerated(&single, &changed));
        changed["parameters"][4][1] = json!("12 mm");
        assert!(!route_regenerated(&single, &changed));
        assert!(!route_regenerated(&old, &single));
    }

    #[test]
    fn chain_requires_unique_literal_history_for_every_segment() {
        let old = chain_guard();
        for (pointer, bad) in [
            ("/parameters/1/0", json!("other")),
            ("/parameters/2/0", json!("d12")),
            ("/parameters/2/0", json!("D11")),
            ("/parameters/3/0", json!("D10")),
            ("/parameters/4", json!(["d10", "8 mm", "extra"])),
            ("/parameters/2/1", json!("UserLength")),
            ("/parameters/4/1", json!("8 mm + 2 mm")),
            ("/parameters/1/1", json!("0 mm")),
            ("/parameters/1/1", json!("12 deg")),
            ("/path/segments/1/parameter", json!("d10")),
        ] {
            let mut wrong = old.clone();
            *wrong.pointer_mut(pointer).unwrap() = bad;
            assert!(authorize_route(None, &wrong).is_err(), "{pointer}");
            assert!(!route_regenerated(&old, &wrong), "{pointer}");
        }
        let mut unchanged = old.clone();
        for segment in unchanged["path"]["segments"].as_array_mut().unwrap() {
            segment["edited"] = json!(false);
        }
        assert!(authorize_route(None, &unchanged).is_err());
    }

    #[test]
    fn chain_rejects_incomplete_constraints_keys_and_unsafe_scope() {
        for (pointer, bad) in [
            ("/path/vertex_keys", json!(["p0", "p1", "p2"])),
            ("/path/vertex_keys/2", json!("p1")),
            ("/path/ground_key", json!("")),
            ("/path/sketch_key", json!(null)),
            ("/path/segments/1/dimension_key", json!("dim-2")),
            ("/path/segments/1/axis_key", json!("p3")),
            ("/path/segments/0/parameter_key", json!("param-1")),
            ("/path/segments/1/line_key", json!("line-0")),
            ("/path/segments/1/orientation", json!("horizontal")),
            ("/path/segments/0/orientation", json!("diagonal")),
            ("/path/segments/0/reversed", json!(1)),
            ("/path/segments/1/units", json!("")),
            ("/path/segments/2/edited", json!("true")),
            ("/path/scope/member_count", json!(2)),
            ("/path/scope/model_state", json!("")),
        ] {
            let mut wrong = chain_guard();
            *wrong.pointer_mut(pointer).unwrap() = bad;
            assert!(authorize_route(None, &wrong).is_err(), "{pointer}");
        }
    }

    #[test]
    fn chain_keeps_unedited_literals_and_all_unrelated_data_exact() {
        let old = chain_guard();
        for (pointer, bad) in [
            ("/parameters/2/1", json!("15 mm")),
            ("/parameters/0/1", json!("1 deg")),
            ("/parameters/3/1", json!("DifferentTwist")),
            ("/path/scope/model_state", json!("Other")),
            ("/path/segments/0/line_key", json!("replacement")),
            ("/path/segments/1/edited", json!(true)),
            ("/path/segments/2/reversed", json!(true)),
            ("/profile/sketch", json!("new")),
            ("/order/0/0", json!("renamed")),
        ] {
            let mut changed = old.clone();
            *changed.pointer_mut(pointer).unwrap() = bad;
            assert!(!route_regenerated(&old, &changed), "{pointer}");
        }
        let mut swapped = old.clone();
        swapped["parameters"].as_array_mut().unwrap().swap(1, 4);
        assert!(!route_regenerated(&old, &swapped));
    }

    fn chain_user(guard: &mut Value, leg: usize, name: &str, key: &str, mm: f64) {
        let i = [4usize, 2, 1][leg];
        guard["parameters"][i][1] = json!(name);
        guard["path"]["segments"][leg]["user"] = json!({
            "name":name,"key":key,"expression":format!("{mm} mm"),"units":"mm","value_mm":mm
        });
    }

    fn affine_pair(mm: f64, listed: bool) -> Value {
        let mut guard = chain_guard();
        guard["path"]["segments"].as_array_mut().unwrap().pop();
        guard["path"]["vertex_keys"].as_array_mut().unwrap().pop();
        guard["path"]["segments"][1]["edited"] = json!(true);
        for (leg, row, formula) in [(0, 4, "DepthRail + 4 mm"), (1, 2, "DepthRail * 2 ul")] {
            chain_user(&mut guard, leg, "DepthRail", "driver-key", mm);
            guard["parameters"][row][1] = json!(formula);
            guard["path"]["segments"][leg]["formula"] = json!(formula);
        }
        if listed {
            guard["parameters"]
                .as_array_mut()
                .unwrap()
                .push(json!(["DepthRail", format!("{mm} mm")]));
        }
        guard
    }

    #[test]
    fn affine_pair_only_writes_the_shared_literal_and_rechecks_both_lengths() {
        for listed in [false, true] {
            let old = affine_pair(4., listed);
            let new = affine_pair(6., listed);
            assert_eq!(
                chain_writes(&old).unwrap(),
                if listed { vec![5] } else { vec![] }
            );
            assert!(authorize_route(Some(&old), &new).is_err());
            assert!(route_regenerated(&old, &new));
            assert!(chain_targets_match(&new, [10., 12.].into_iter()));
            for wrong in [[12., 10.], [6., 6.], [10., 10.], [11., 12.]] {
                assert!(!chain_targets_match(&new, wrong.into_iter()));
            }
            let mut tampered = new.clone();
            tampered["parameters"][4][1] = json!("DepthRail+4 mm");
            assert!(chain_writes(&tampered).is_none());
            tampered["path"]["segments"][0]["formula"] = json!("DepthRail+4 mm");
            assert!(chain_writes(&tampered).is_some());
            assert!(!route_regenerated(&old, &tampered));
        }
    }

    #[test]
    fn affine_pair_rejects_a_missing_reader_a_partial_edit_or_an_alias() {
        let g = affine_pair(4., false);
        for property in ["formula", "user"] {
            let mut changed = g.clone();
            changed["path"]["segments"][0]
                .as_object_mut()
                .unwrap()
                .remove(property);
            assert!(chain_writes(&changed).is_none());
        }
        let mut partial = g.clone();
        partial["path"]["segments"][1]["edited"] = json!(false);
        assert!(chain_writes(&partial).is_none());
        for invalid in [
            "DepthRail",
            "Other * 2 ul",
            "DepthRail^2 ul",
            "DepthRail - 8 mm",
        ] {
            let mut changed = g.clone();
            changed["parameters"][2][1] = json!(invalid);
            changed["path"]["segments"][1]["formula"] = json!(invalid);
            assert!(chain_writes(&changed).is_none(), "{invalid}");
        }
    }

    fn independent_pair(mm: [f64; 2], edited: [bool; 2], listed: [bool; 2]) -> Value {
        let mut g = affine_pair(mm[0], false);
        chain_user(&mut g, 1, "ExitRail", "exit-key", mm[1]);
        g["parameters"][2][1] = json!("ExitRail * 2 ul");
        g["path"]["segments"][1]["formula"] = json!("ExitRail * 2 ul");
        for i in [1, 0] {
            g["path"]["segments"][i]["edited"] = json!(edited[i]);
            if listed[i] {
                let u = &g["path"]["segments"][i]["user"];
                let row = json!([u["name"], u["expression"]]);
                g["parameters"].as_array_mut().unwrap().push(row);
            }
        }
        g
    }

    #[test]
    fn independent_formula_writes_follow_selection_even_when_user_history_is_optional() {
        for listed in [[false, false], [true, false], [false, true], [true, true]] {
            for edited in [[true, false], [false, true], [true, true]] {
                let old = independent_pair([4., 4.], edited, listed);
                let mm = [
                    if edited[0] { 6. } else { 4. },
                    if edited[1] { 7. } else { 4. },
                ];
                let new = independent_pair(mm, edited, listed);
                let expected = [0, 1]
                    .into_iter()
                    .filter(|&i| listed[i] && edited[i])
                    .map(|i| if i == 0 && listed[1] { 6 } else { 5 })
                    .collect::<Vec<usize>>();
                assert_eq!(chain_writes(&old).unwrap(), expected);
                assert_eq!(chain_writes(&new).unwrap(), expected);
                assert!(authorize_route(Some(&old), &old).unwrap());
                assert!(authorize_route(Some(&old), &new).is_err());
                assert!(route_regenerated(&old, &new));
                assert!(route_regenerated(&new, &old));
                assert!(chain_targets_match(&old, [8., 8.].into_iter()));
                let lengths = [mm[0] + 4., 2. * mm[1]];
                assert!(chain_targets_match(&new, lengths.into_iter()));
                assert!(!chain_targets_match(
                    &new,
                    [lengths[1], lengths[0]].into_iter()
                ));
                if edited[0] != edited[1] {
                    let other_moved = independent_pair([6., 7.], edited, listed);
                    assert!(!route_regenerated(&old, &other_moved));
                }
            }
        }
    }

    #[test]
    fn independent_formulas_allow_mixed_modes_but_reject_aliases_and_unapproved_changes() {
        let old = independent_pair([4., 4.], [true, false], [true, true]);
        let none = independent_pair([4., 4.], [false, false], [true, true]);
        assert!(chain_writes(&none).is_none());
        for (pointer, bad) in [
            ("/path/segments/0/user/key", json!("exit-key")),
            ("/path/segments/1/user/key", json!("param-1")),
            ("/path/segments/1/user/name", json!("DepthRail")),
            ("/path/segments/1/formula", json!("ExitRail*2 ul")),
            ("/parameters/5/1", json!("5 mm")),
            ("/parameters/6/0", json!("depthrail")),
        ] {
            let mut bad_guard = old.clone();
            *bad_guard.pointer_mut(pointer).unwrap() = bad;
            assert!(chain_writes(&bad_guard).is_none(), "{pointer}");
        }
        let mut mixed = old.clone();
        mixed["path"]["segments"][1]
            .as_object_mut()
            .unwrap()
            .remove("formula");
        mixed["parameters"][2][1] = json!("ExitRail");
        assert!(chain_writes(&mixed).is_some());
        assert!(chain_targets_match(&mixed, [8., 4.].into_iter()));
        assert!(!route_regenerated(&old, &mixed));
        mixed["path"]["segments"][1]
            .as_object_mut()
            .unwrap()
            .remove("user");
        mixed["parameters"][2][1] = json!("8 mm");
        assert!(chain_writes(&mixed).is_some());
        assert!(!route_regenerated(&old, &mixed));
        let mut replacement = old.clone();
        replacement["path"]["segments"][1]["user"]["key"] = json!("new-key");
        assert!(!route_regenerated(&old, &replacement));
        let mut formatted = old.clone();
        formatted["parameters"][2][1] = json!("ExitRail*2 ul");
        formatted["path"]["segments"][1]["formula"] = json!("ExitRail*2 ul");
        assert!(chain_writes(&formatted).is_some());
        assert!(!route_regenerated(&old, &formatted));
    }

    #[test]
    fn shared_formulas_cover_lines_and_radii_without_masking_angle_or_history() {
        for (mut before, flags) in [
            (chain_guard(), [true; 3]),
            (bend_guard(), [true; 3]),
            (turn_guard(), [false; 3]),
        ] {
            let set = |g: &mut Value, mm: f64| {
                for (i, (row, f)) in [(4, "Rail + 2 mm"), (2, "Rail / 2 ul"), (1, "Rail * 1.5 ul")]
                    .into_iter()
                    .enumerate()
                {
                    chain_user(g, i, "Rail", "rail-key", mm);
                    g["path"]["segments"][i]["edited"] = json!(flags[i]);
                    g["parameters"][row][1] = json!(f);
                    g["path"]["segments"][i]["formula"] = json!(f);
                }
            };
            set(&mut before, 4.);
            assert!(chain_writes(&before).is_some());
            assert!(chain_targets_match(&before, [6., 2., 6.].into_iter()));
            let mut after = before.clone();
            set(&mut after, 6.);
            assert_eq!(route_regenerated(&before, &after), flags[0]);
            assert!(chain_targets_match(&after, [8., 3., 9.].into_iter()));
            assert!(!chain_targets_match(
                &after,
                [8., 3. * std::f64::consts::FRAC_PI_2, 9.].into_iter()
            ));
            let mut missing = after.clone();
            missing["path"]["segments"][1]["edited"] = json!(!flags[1]);
            assert!(chain_writes(&missing).is_none());
            after["parameters"][2][1] = json!("Rail / 3 ul");
            after["path"]["segments"][1]["formula"] = json!("Rail / 3 ul");
            assert!(!route_regenerated(&before, &after));
        }
    }

    #[test]
    fn shared_direct_and_formula_references_require_the_same_selected_input() {
        let mut g = shared_chain(4., true);
        g["parameters"][4][1] = json!("Depth * 2 ul");
        g["path"]["segments"][0]["formula"] = json!("Depth * 2 ul");
        assert_eq!(chain_writes(&g).unwrap(), [5]);
        assert!(chain_targets_match(&g, [8., 15., 4.].into_iter()));
        g["path"]["segments"][2]["edited"] = json!(false);
        assert!(chain_writes(&g).is_none());
    }

    // A two-input radius connects a single-input formula and a direct reader.
    fn coupled_bend(depth: f64, exit: f64, listed: bool) -> Value {
        let mut g = bend_guard();
        chain_user(&mut g, 0, "DepthRail", "depth-key", depth);
        chain_user(&mut g, 2, "ExitRail", "exit-key", exit);
        let segments = &mut g["path"]["segments"];
        let inputs = json!([segments[0]["user"], segments[2]["user"]]);
        segments[1]["users"] = inputs;
        for (leg, row, raw) in [
            (0, 4, "DepthRail + 2 mm"),
            (1, 2, "(DepthRail + ExitRail) / 5 ul"),
        ] {
            g["path"]["segments"][leg]["formula"] = json!(raw);
            g["parameters"][row][1] = json!(raw);
        }
        if listed {
            g["parameters"].as_array_mut().unwrap().extend([
                json!(["ExitRail", format!("{exit} mm")]),
                json!(["DepthRail", format!("{depth} mm")]),
            ]);
        }
        g
    }

    #[test]
    fn coupled_radius_rechecks_all_readers_and_writes_each_listed_input_once() {
        for listed in [false, true] {
            let old = coupled_bend(4., 6., listed);
            let new = coupled_bend(6., 9., listed);
            assert_eq!(
                chain_writes(&new).unwrap(),
                if listed { vec![6, 5] } else { vec![] }
            );
            assert!(authorize_route(Some(&old), &old).unwrap());
            assert!(authorize_route(Some(&old), &new).is_err());
            assert!(route_regenerated(&old, &new));
            assert!(route_regenerated(&new, &old));
            assert!(chain_targets_match(&old, [6., 2., 6.].into_iter()));
            assert!(chain_targets_match(&new, [8., 3., 9.].into_iter()));
            for wrong in [[6., 3., 9.], [8., 2., 9.], [8., 3., 6.]] {
                assert!(!chain_targets_match(&new, wrong.into_iter()));
            }
            for leg in 0..3 {
                let mut partial = old.clone();
                partial["path"]["segments"][leg]["edited"] = json!(false);
                assert!(authorize_route(None, &partial).is_err());
            }
        }
    }

    #[test]
    fn coupled_lines_preserve_case_sensitive_order_across_different_formulas() {
        let pair = |z: f64, a: f64| {
            let mut g = independent_pair([z, a], [true; 2], [false; 2]);
            for (leg, row, raw) in [(0, 4, "aPitch + ZSpan"), (1, 2, "ZSpan - aPitch")] {
                let segment = &mut g["path"]["segments"][leg];
                segment.as_object_mut().unwrap().remove("user");
                segment["users"] = json!([
                    {"name":"ZSpan","key":"z","expression":format!("{z} mm"),"units":"mm","value_mm":z},
                    {"name":"aPitch","key":"a","expression":format!("{a} mm"),"units":"mm","value_mm":a}
                ]);
                segment["formula"] = json!(raw);
                g["parameters"][row][1] = json!(raw);
            }
            g
        };
        let old = pair(7., 1.);
        let mut new = pair(10., 2.);
        assert!(route_regenerated(&old, &new));
        assert!(chain_targets_match(&new, [12., 8.].into_iter()));
        assert!(!chain_targets_match(&new, [12., 9.].into_iter()));
        for segment in new["path"]["segments"].as_array_mut().unwrap() {
            segment["users"].as_array_mut().unwrap().reverse();
        }
        assert!(chain_writes(&new).is_none());
    }

    #[test]
    fn coupled_guards_require_distinct_sorted_inputs_and_the_exact_formula() {
        let g = coupled_bend(4., 6., true);
        let inputs = &g["path"]["segments"][1]["users"];
        for bad in [
            Value::Null,
            json!([]),
            json!([inputs[0]]),
            json!([inputs[1], inputs[0]]),
            json!([inputs[0], inputs[0], inputs[1]]),
        ] {
            let mut changed = g.clone();
            changed["path"]["segments"][1]["users"] = bad;
            assert!(chain_writes(&changed).is_none());
            assert!(!chain_targets_match(&changed, [6., 2., 6.].into_iter()));
        }
        for raw in [
            "DepthRail + 2 mm",
            "DepthRail + ExitRail + Unknown",
            "DepthRail * ExitRail",
            "DepthRail - ExitRail",
        ] {
            let mut changed = g.clone();
            changed["parameters"][2][1] = json!(raw);
            changed["path"]["segments"][1]["formula"] = json!(raw);
            assert!(chain_writes(&changed).is_none(), "{raw}");
        }
        let mut changed = g.clone();
        changed["path"]["segments"][1]["user"] = inputs[0].clone();
        assert!(chain_writes(&changed).is_none());
        let mut changed = g.clone();
        changed["path"]["segments"][1]
            .as_object_mut()
            .unwrap()
            .remove("formula");
        assert!(chain_writes(&changed).is_none());
        let mut turn = turn_guard();
        turn["path"]["segments"][1]["angle"]["users"] = inputs.clone();
        assert!(chain_writes(&turn).is_none());
    }

    #[test]
    fn coupled_guards_keep_history_keys_order_and_unselected_inputs_exact() {
        let old = coupled_bend(4., 6., true);
        for (pointer, bad) in [
            ("/parameters/2/1", json!("DepthRail + ExitRail")),
            ("/parameters/5/1", json!("0.6 cm")),
            ("/path/segments/1/users/0/key", json!("exit-key")),
            ("/path/segments/1/users/1/value_mm", json!(7.)),
            ("/path/segments/1/users/1/expression", json!("0.6 cm")),
        ] {
            let mut changed = old.clone();
            *changed.pointer_mut(pointer).unwrap() = bad;
            assert!(chain_writes(&changed).is_none(), "{pointer}");
        }
        let mut changed = old.clone();
        changed["parameters"].as_array_mut().unwrap().swap(5, 6);
        assert!(chain_writes(&changed).is_some());
        assert!(!route_regenerated(&old, &changed));
        let mut changed = old.clone();
        changed["path"]["segments"][1]["users"][0]["key"] = json!("new");
        changed["path"]["segments"][0]["user"]["key"] = json!("new");
        assert!(chain_writes(&changed).is_some());
        assert!(!route_regenerated(&old, &changed));
        let mut changed = old.clone();
        changed["path"]["segments"][1]["formula"] = json!("(DepthRail+ExitRail) / 5 ul");
        changed["parameters"][2][1] = json!("(DepthRail+ExitRail) / 5 ul");
        assert!(chain_writes(&changed).is_some());
        assert!(!route_regenerated(&old, &changed));

        // Leave the two-input component untouched and edit only the literal exit.
        let literal_exit = |mut g: Value, mm: &str| {
            for leg in 0..2 {
                g["path"]["segments"][leg]["edited"] = json!(false);
            }
            g["path"]["segments"][2]
                .as_object_mut()
                .unwrap()
                .remove("user");
            g["parameters"][1][1] = json!(mm);
            g
        };
        let old = literal_exit(coupled_bend(4., 6., false), "6 mm");
        let new = literal_exit(coupled_bend(4., 6., false), "9 mm");
        assert_eq!(chain_writes(&old).unwrap(), [1]);
        assert!(route_regenerated(&old, &new));
        let moved = literal_exit(coupled_bend(4., 9., false), "9 mm");
        assert!(!route_regenerated(&old, &moved));
    }

    fn shared_chain(mm: f64, listed: bool) -> Value {
        let mut guard = chain_guard();
        for leg in [0, 2] {
            chain_user(&mut guard, leg, "Depth", "user-key", mm);
        }
        if listed {
            guard["parameters"]
                .as_array_mut()
                .unwrap()
                .push(json!(["Depth", format!("{mm} mm")]));
        }
        guard
    }

    #[test]
    fn shared_length_uses_one_literal_and_checks_every_approved_target() {
        for listed in [false, true] {
            let old = shared_chain(8., listed);
            let new = shared_chain(12., listed);
            assert_eq!(
                chain_writes(&old).unwrap(),
                if listed { vec![5usize] } else { vec![] }
            );
            assert!(!authorize_route(None, &old).unwrap());
            assert!(authorize_route(Some(&old), &old).unwrap());
            assert!(authorize_route(Some(&old), &new).is_err());
            assert!(route_regenerated(&old, &new));
            assert!(route_regenerated(&new, &old));
            assert!(!route_regenerated(&old, &shared_chain(12., !listed)));
            assert!(chain_targets_match(&new, [12., 15., 12.].into_iter()));
            assert!(!chain_targets_match(&new, [12., 15., 10.].into_iter()));
            assert!(!chain_targets_match(&new, [10., 15., 10.].into_iter()));
            assert!(!chain_targets_match(&new, [12., 15.].into_iter()));
        }
    }

    #[test]
    fn mixed_chain_edits_direct_and_user_literals_but_keeps_other_drivers_exact() {
        let mut old = chain_guard();
        chain_user(&mut old, 0, "Depth", "key-a", 8.);
        chain_user(&mut old, 1, "Width", "key-b", 15.);
        let mut new = old.clone();
        chain_user(&mut new, 0, "Depth", "key-a", 12.7);
        new["path"]["segments"][0]["user"]["expression"] = json!("0.5 in");
        new["parameters"][1][1] = json!("11 mm");
        assert_eq!(chain_writes(&new).unwrap(), [1]);
        assert!(route_regenerated(&old, &new));
        new["path"]["segments"][1]["user"]["expression"] = json!("1.5 cm");
        assert!(!route_regenerated(&old, &new));

        let mut old = shared_chain(8., true);
        for i in 0..3 {
            old["path"]["segments"][i]["edited"] = json!(i == 1);
        }
        let mut new = old.clone();
        new["parameters"][2][1] = json!("20 mm");
        assert!(route_regenerated(&old, &new));
        for i in [0, 2] {
            chain_user(&mut new, i, "Depth", "user-key", 12.);
        }
        new["parameters"][5][1] = json!("12 mm");
        assert!(authorize_route(None, &new).is_ok());
        assert!(!route_regenerated(&old, &new));
    }

    #[test]
    fn shared_chain_rejects_partial_selection_aliases_and_unverified_formulas() {
        let old = shared_chain(8., true);
        for (pointer, bad) in [
            ("/path/segments/0/edited", json!(false)),
            ("/path/segments/2/user", json!(null)),
            ("/path/segments/0/user/key", json!("replacement")),
            ("/path/segments/0/user/value_mm", json!(9.)),
            ("/path/segments/0/user/units", json!("cm")),
            ("/parameters/1/1", json!("Depth + 0 mm")),
            ("/parameters/4/1", json!("8 mm")),
            ("/parameters/5/0", json!("DEPTH")),
            ("/parameters/5/1", json!("0.8 cm")),
            ("/parameters/0/0", json!("Depth")),
        ] {
            let mut wrong = old.clone();
            *wrong.pointer_mut(pointer).unwrap() = bad;
            assert!(authorize_route(None, &wrong).is_err(), "{pointer}");
            assert!(!route_regenerated(&old, &wrong), "{pointer}");
        }
        for (name, key) in [("Width", "user-key"), ("Width", "param-2"), ("D11", "key")] {
            let mut wrong = shared_chain(8., false);
            chain_user(&mut wrong, 2, name, key, 8.);
            assert!(authorize_route(None, &wrong).is_err());
        }
        let mut wrong = chain_guard();
        chain_user(&mut wrong, 0, "Depth", "key", 8.);
        for (field, bad) in [
            ("value_mm", json!(9.)),
            ("expression", json!("Pitch * 2 ul")),
            ("expression", json!("8 deg")),
            ("key", json!("")),
            ("units", json!(" ")),
        ] {
            let mut changed = wrong.clone();
            changed["path"]["segments"][0]["user"][field] = bad;
            assert!(authorize_route(None, &changed).is_err(), "{field}");
        }
    }

    #[test]
    fn all_user_chain_rejects_consistent_replacements_and_formula_spacing_changes() {
        let mut old = shared_chain(8., false);
        chain_user(&mut old, 1, "Width", "width-key", 15.);
        old["path"]["segments"][1]["edited"] = json!(true);
        let mut new = shared_chain(12., false);
        chain_user(&mut new, 1, "Width", "width-key", 16.);
        new["path"]["segments"][1]["edited"] = json!(true);
        assert!(route_regenerated(&old, &new));
        for field in ["key", "units"] {
            let mut changed = new.clone();
            for i in [0, 2] {
                changed["path"]["segments"][i]["user"][field] = json!("cm");
            }
            assert!(authorize_route(None, &changed).is_ok());
            assert!(!route_regenerated(&old, &changed));
        }
        new["parameters"][4][1] = json!(" Depth ");
        assert!(authorize_route(None, &new).is_ok());
        assert!(!route_regenerated(&old, &new));
    }

    fn user_guard(mm: f64, include_user: bool) -> Value {
        let literal = format!("{mm} mm");
        let mut guard = json!({
            "path":{"mode":"user_length","parameter":"d10","parameter_key":"dimension",
                "line_key":"line","units":"in","scope":{"model_state":"Primary"},
                "user":{"name":"MCP_ChannelDepth","key":"upstream","units":"mm",
                    "expression":literal,"value_mm":mm}},
            "parameters":[["d1","0 deg"],["d10","MCP_ChannelDepth"]]
        });
        if include_user {
            guard["parameters"]
                .as_array_mut()
                .unwrap()
                .push(json!(["MCP_ChannelDepth", literal]));
        }
        guard
    }

    #[test]
    fn direct_user_length_requires_exact_review_and_preserves_the_formula() {
        for listed in [false, true] {
            let current = user_guard(8., listed);
            let updated = user_guard(12., listed);
            assert!(!authorize_route(None, &current).unwrap());
            assert!(authorize_route(Some(&current), &current).unwrap());
            assert!(authorize_route(Some(&current), &updated).is_err());
            assert!(route_regenerated(&current, &updated));
            assert!(route_regenerated(&updated, &current));
            assert!(!route_regenerated(&current, &user_guard(12., !listed)));
            for pointer in [
                "/path/user/key",
                "/path/user/units",
                "/path/line_key",
                "/path/parameter_key",
                "/path/scope/model_state",
                "/parameters/0/1",
            ] {
                let mut wrong = updated.clone();
                *wrong.pointer_mut(pointer).unwrap() = json!("changed");
                assert!(!route_regenerated(&current, &wrong), "{pointer}");
            }
        }
    }

    #[test]
    fn reject_missing_duplicate_or_computed_distance_and_inconsistent_user_rows() {
        let current = user_guard(8., false);
        for rows in [
            json!([]),
            json!([["d10", "12 mm"]]),
            json!([["d10", "Other"]]),
            json!([["d10", "MCP_ChannelDepth + 0 mm"]]),
            json!([["d10", "MCP_ChannelDepth"], ["d10", "MCP_ChannelDepth"]]),
            json!([["d10", "MCP_ChannelDepth"], ["MCP_ChannelDepth", "8 mm"]]),
            json!([
                ["d10", "MCP_ChannelDepth"],
                ["MCP_ChannelDepth", "12 mm"],
                ["MCP_ChannelDepth", "12 mm"]
            ]),
        ] {
            let mut wrong = user_guard(12., false);
            wrong["parameters"] = rows;
            assert!(authorize_route(None, &wrong).is_err());
            assert!(!route_regenerated(&current, &wrong));
        }
        for (key, bad) in [
            ("expression", json!("8 mm")),
            ("expression", json!("Pitch * 2 ul")),
            ("expression", json!("12 ul")),
            ("value_mm", json!(0.)),
            ("name", json!("Other")),
            ("key", json!("dimension")),
        ] {
            let mut wrong = user_guard(12., false);
            wrong["path"]["user"][key] = bad;
            assert!(authorize_route(None, &wrong).is_err());
            assert!(!route_regenerated(&current, &wrong));
        }
    }

    #[test]
    fn user_length_nominal_and_display_units_are_independent() {
        assert!(sweep_literal("8 mm", Some(25.4), 8.));
        assert!(sweep_literal("0,8 cm", Some(1.), 8.));
        assert!(sweep_literal("0.5", Some(25.4), 12.7));
        assert!(!sweep_literal("0.5", Some(1.), 12.7));
        for expr in ["-8 mm", "0 mm", "8", "8 deg", "8 mm + 0 mm", "Pitch"] {
            assert!(!sweep_literal(expr, Some(25.4), 8.), "{expr}");
        }
        for bad in [f64::NAN, f64::INFINITY, -1., 0., EPS, 1_000_001.] {
            assert!(!sweep_literal("8 mm", Some(1.), bad));
        }
    }
    #[test]
    fn route_requires_complete_driver_history_before_writing() {
        let approved = json!({"path":{"mode":"driving_length","parameter":"d10","line_key":"same"},
                            "parameters":[["d1","0 deg"],["d10","8 mm"]]});
        assert!(!authorize_route(None, &approved).unwrap());
        assert!(authorize_route(Some(&approved), &approved).unwrap());
        let mut current = approved.clone();
        current["parameters"][1][1] = json!("12 mm");
        assert!(authorize_route(Some(&approved), &current).is_err());
        current = approved.clone();
        current["path"]["line_key"] = json!("other");
        assert!(authorize_route(Some(&approved), &current).is_err());
        for rows in [
            json!([]),
            json!([["d10", "8 mm"], ["d10", "8 mm"]]),
            json!([["d10", "span + 1 mm"]]),
        ] {
            current["parameters"] = rows;
            assert!(authorize_route(None, &current).is_err());
            assert!(authorize_route(Some(&current), &current).is_err());
        }
    }

    #[test]
    fn only_reviewed_dimension_can_change_after_solve() {
        let old = json!({"path":{"mode":"driving_length","parameter":"d10","line_key":"same"},
                       "parameters":[["d1","0 deg"],["d10","8 mm"]]});
        let mut new = old.clone();
        new["parameters"][1][1] = json!("12 mm");
        assert!(route_regenerated(&old, &new));
        for bad in [
            json!([["d1", "1 deg"], ["d10", "12 mm"]]),
            json!([["d10", "12 mm"], ["d1", "0 deg"]]),
            json!([["d1", "0 deg"], ["d10", "d5 * 2"]]),
            json!([["d1", "0 deg"], ["d11", "12 mm"]]),
            json!([["d1", "0 deg"], ["d10", "12 mm"], ["d10", "12 mm"]]),
        ] {
            let mut tampered = new.clone();
            tampered["parameters"] = bad;
            assert!(!route_regenerated(&old, &tampered));
        }
        new["path"]["line_key"] = json!("replaced");
        assert!(!route_regenerated(&old, &new));
        assert!(route_regenerated(
            &json!({"path":{"segments":[]}}),
            &json!({"path":{"segments":[]}})
        ));
    }
}
