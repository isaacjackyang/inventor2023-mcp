//! Assemble true sketch arcs and line segments. Validate both native
//! paths before adding the feature and again from the resulting definition.
use super::*;
mod iam;
pub(in crate::modeling::volumes::machining::native) use iam::projected;
pub(in crate::modeling::volumes::machining) mod refresh;
use travel::spatial::{Data, Leg3, Stage};
fn selected<'a>(d: &'a Data, stage: Option<&Stage>) -> &'a [Leg3] {
    stage.map_or(&d.path[..], |s| std::slice::from_ref(&d.path[s.index]))
}
fn data(tool: &Tool) -> Result<&Data> {
    tool.travel
        .as_ref()
        .and_then(|t| t.spatial.as_ref())
        .context("Missing spatial sweep")
}
pub(in crate::modeling::volumes::machining::native) fn arc_midpoint(entity: &Obj) -> Result<P3> {
    let evaluator = entity.obj("Geometry3d")?.obj("Evaluator")?;
    let [a, b] = evaluator.out_numbers::<2>("GetParamExtents")?;
    evaluator.curve_value((a + b) / 2., false)
}
// Preserve the exact component curve. Never project an out-of-plane pole
// into an assembly sketch, or write into a referenced part.
pub(in crate::modeling::volumes::machining::native) fn source_proxy(
    c: &Obj,
    leg: &Leg3,
) -> Result<(Obj, String)> {
    let binding = leg
        .source_3d
        .as_ref()
        .context("Missing source_3d for 3D span")?;
    let (proxy, entity, part) = resolve_proxy(c, binding)?;
    verify_proxy(&proxy, leg)?;
    let key = references::hash(&serde_json::to_vec(&(
        part.text("ModelGeometryVersion")?,
        entity.read_key(0)?,
    ))?);
    Ok((proxy, key))
}
fn resolve_proxy(c: &Obj, binding: &travel::spatial::SplineRef) -> Result<(Obj, Obj, Obj)> {
    use travel::spatial::SplineKind;
    let occurrence = binding.occurrence.resolve(c)?;
    ensure!(!occurrence.flag("Suppressed")?, "Suppressed 3D source");
    let part = occurrence.obj("Definition")?;
    ensure!(
        !part.obj("Document")?.flag("RequiresUpdate")?,
        "Update the 3D source first"
    );
    let sketch = part.obj("Sketches3D")?.item(binding.sketch.as_str())?;
    ensure!(
        sketch.text("Name")? == binding.sketch,
        "3D sketch name mismatch"
    );
    let collection = match binding.spline {
        SplineKind::Fixed => "SketchFixedSplines3D",
        SplineKind::ControlPoint => "SketchControlPointSplines3D",
    };
    let entity = sketch.obj(collection)?.item(binding.index)?;
    let proxy = occurrence.proxy(&entity)?;
    Ok((proxy, entity, part))
}
fn verify_proxy(proxy: &Obj, leg: &Leg3) -> Result<()> {
    use travel::spatial::SplineKind;
    let binding = leg.source_3d.as_ref().context("Unbound 3D path")?;
    let owner = proxy.obj("ContainingOccurrence")?;
    ensure!(
        OccPath::native(&owner)? == binding.occurrence,
        "3D curve occurrence changed"
    );
    let native = proxy.obj("NativeObject")?;
    let sketch = native.obj("Parent")?;
    let collection = match binding.spline {
        SplineKind::Fixed => "SketchFixedSplines3D",
        SplineKind::ControlPoint => "SketchControlPointSplines3D",
    };
    ensure!(
        sketch.text("Name")? == binding.sketch
            && sketch.obj(collection)?.item(binding.index)?.identity()? == native.identity()?,
        "3D sketch source changed"
    );
    verify_cubic(&proxy.obj("Geometry")?, leg)
}
fn verify_cubic(g: &Obj, leg: &Leg3) -> Result<()> {
    let poles = leg.poles_world_mm.context("3D spline has no poles")?;
    let ([order, count, knots], [_, periodic, closed, _]) = g.spline_header(true)?;
    ensure!(
        order == 4 && count == 4 && knots == 8 && !periodic && !closed,
        "Expected one open cubic 3D span"
    );
    let eval = g.obj("Evaluator")?;
    let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
    ensure!(
        hi > lo && (eval.length_mm(lo, hi)? - leg.length_mm).abs() < 1e-5 + 2e-8 * leg.length_mm,
        "3D path length changed"
    );
    for i in 0..=12 {
        let t = i as f64 / 12.;
        let u = 1. - t;
        let [a, b, c, d] = poles;
        let expected = add(
            add(mul(a, u * u * u), mul(b, 3. * u * u * t)),
            add(mul(c, 3. * u * t * t), mul(d, t * t * t)),
        );
        ensure!(
            select::distance(expected, eval.curve_value(lo + (hi - lo) * t, false)?) < 1e-5,
            "3D source geometry or direction differs from the requested world poles"
        );
    }
    Ok(())
}
// The native curve key is local to a document. Pin the containing
// occurrence and document lineage separately without exposing file paths.
fn owner_key(proxy: &Obj) -> Result<String> {
    let owner = proxy.obj("ContainingOccurrence")?;
    let doc = owner.obj("Definition")?.obj("Document")?;
    let id = doc.text("InternalName")?;
    let key = owner.read_key(0)?;
    ensure!(
        !id.is_empty() && !key.is_empty(),
        "Missing proxy owner identity"
    );
    Ok(references::hash(&serde_json::to_vec(&(id, key))?))
}

// A path accepted span-by-span can still be reordered or reversed when
// Inventor assembles it. Check each complete path and rail separately.
fn ordered_proxy_chain(c: &Obj, legs: &[Leg3]) -> Result<Value> {
    let collection = c
        .obj("Application")?
        .obj("TransientObjects")?
        .make("CreateObjectCollection", vec![])?;
    let mut keys = Vec::with_capacity(legs.len());
    let mut owners = Vec::with_capacity(legs.len());
    for leg in legs {
        let (proxy, key) = source_proxy(c, leg)?;
        collection.call("Add", vec![proxy.as_arg()])?;
        // Missing owner keys disable replay but leave geometry diagnostics intact.
        owners.push(owner_key(&proxy).ok());
        keys.push(key);
    }
    let path = c
        .obj("Features")?
        .make("CreateSpecifiedPath", vec![collection.as_arg()])?;
    check_path(&path, legs)?;
    let length = legs.iter().map(|leg| leg.length_mm).sum::<f64>();
    let fingerprint = references::hash(&serde_json::to_vec(&(
        "assembly-proxy-chain-v1",
        &keys,
        legs,
    ))?);
    Ok(
        json!({"verified":true,"fingerprint":fingerprint,"length_mm":length,"source_keys":keys,"owner_keys":owners}),
    )
}
pub(in crate::modeling::volumes::machining) fn bindings(
    c: &Obj,
    tool: &Tool,
    active: bool,
    report: &mut Value,
) {
    let Ok(d) = data(tool) else { return };
    if let Some(binding) = &d.iam {
        match iam::plan(c, d, binding, active) {
            Ok(row) => report["iam_sources"] = row,
            Err(err) => {
                report["can_apply"] = json!(false);
                report["blocked_reason"] =
                    json!(format!("IAM source verification failed: {err:#}"));
                report["iam_sources"] = json!({"verified":false});
            }
        }
        return;
    }
    let mut checks = vec![];
    for leg in d
        .space_legs()
        .chain(d.source.iter().filter(|leg| leg.source_3d.is_some()))
    {
        let entry = if leg.source_3d.is_none() {
            json!({"verified":false,"reason":"Missing source_3d"})
        } else if !active {
            json!({"verified":false,"reason":"Requires an active assembly"})
        } else {
            match source_proxy(c, leg) {
                Ok((proxy, key)) => {
                    let oriented = c
                        .obj("Features")
                        .and_then(|f| f.make("CreatePath", vec![proxy.as_arg()]))
                        .and_then(|path| check_path(&path, std::slice::from_ref(leg)));
                    match oriented {
                        Ok(()) => json!({"verified":true,"key":key,"path_verified":true}),
                        Err(e) => {
                            json!({"verified":true,"key":key,"path_verified":false,"path_issue":format!("{e:#}")})
                        }
                    }
                }
                Err(e) => json!({"verified":false,"reason":format!("{e:#}")}),
            }
        };
        if entry["verified"] != true || (!d.source.is_empty() && entry["path_verified"] != true) {
            report["can_apply"] = json!(false);
        }
        checks.push(json!({"source_3d":leg.source_3d,"check":entry}));
    }
    if !checks.is_empty() {
        if active && checks.iter().all(|b| b["check"]["verified"] == true) {
            let mut chains = json!({});
            for (label, legs) in [
                ("path", d.path.as_slice()),
                ("guide", d.rail.as_deref().unwrap_or_default()),
                ("source", d.source.as_slice()),
            ] {
                if !legs.is_empty() && legs.iter().all(|l| l.spatial && l.source_3d.is_some()) {
                    chains[label] = ordered_proxy_chain(c, legs)
                        .unwrap_or_else(|e| json!({"verified":false,"issue":format!("{e:#}")}));
                    chains[label]["spans"] = json!(legs.len());
                }
            }
            report["ordered_proxy_chains"] = chains;
        }
        report["space_bindings"] = json!(checks);
        if !d.source.is_empty() {
            return;
        }
        // Both AddUsingPath and CreateSweepDefinition rejected occurrence
        // splines on 2023 build 270158000, including independent skeletons.
        report["can_apply"] = json!(false);
        report["blocked_reason"] = json!(
            "Inventor 2023 rejected native assembly sweeps using occurrence 3D sketch proxies. Geometry verification and volume estimates only."
        );
    }
}
fn check_path(path: &Obj, legs: &[Leg3]) -> Result<()> {
    ensure!(
        path.int("Count")? as usize == legs.len(),
        "Spatial path count changed"
    );
    for (i, leg) in legs.iter().enumerate() {
        let node = path.item(i as i32 + 1)?;
        if leg.spatial {
            // The proxy and its native owner are checked in source_proxy before
            // insertion. In Inventor 2023 PathEntity.SketchEntity can raise
            // E_UNEXPECTED for an occurrence proxy. PathEntity.Curve supplies
            // the actual oriented geometry in assembly coordinates.
            ensure!(
                node.int("CurveType")? == 5128 && !node.flag("OpposedToSketchEntity")?,
                "Expected a forward 3D spline at path segment {}",
                i + 1
            );
            verify_cubic(&node.obj("Curve")?, leg)
                .with_context(|| format!("Verify assembly path spline {}", i + 1))?;
            continue;
        }
        let entity = node.obj("SketchEntity")?;
        let mut a = xyz(&entity.obj("StartSketchPoint")?.obj("Geometry3d")?)?;
        let mut b = xyz(&entity.obj("EndSketchPoint")?.obj("Geometry3d")?)?;
        if node.flag("OpposedToSketchEntity")? {
            std::mem::swap(&mut a, &mut b);
        }
        let tol = 1e-5 + leg.length_mm * 2e-8;
        ensure!(
            select::distance(a, leg.start_world_mm) < 1e-5
                && select::distance(b, leg.end_world_mm) < 1e-5
                && (entity.number("Length")? * 10. - leg.length_mm).abs() < tol,
            "Spatial segment {} changed",
            i + 1
        );
        if let Some(mut poles) = leg.poles_world_mm {
            if entity.int("Type")? == 83896064 && iam::linear(&poles) {
                continue;
            }
            if node.flag("OpposedToSketchEntity")? {
                poles.reverse();
            }
            let g = entity.obj("Geometry3d")?;
            let eval = g.obj("Evaluator")?;
            let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
            let ([order, count, _], [_, periodic, closed, _]) = g.spline_header(true)?;
            ensure!(
                order == 4 && count == 4 && !periodic && !closed,
                "Expected clamped cubic spline"
            );
            for i in 0..=8 {
                let t = i as f64 / 8.;
                let u = 1. - t;
                let [p, q, r, s] = poles;
                let expected = add(
                    add(mul(p, u * u * u), mul(q, 3. * u * u * t)),
                    add(mul(r, 3. * u * t * t), mul(s, t * t * t)),
                );
                ensure!(
                    select::distance(expected, eval.curve_value(lo + (hi - lo) * t, false)?) < 1e-5,
                    "Native spatial Bezier changed"
                );
            }
        } else if let Some(mid) = leg.mid_world_mm {
            let center = xyz(&entity.obj("CenterSketchPoint")?.obj("Geometry3d")?)?;
            let turn = leg.turn_deg.to_radians();
            let r = leg.length_mm / turn.abs();
            let expected = add(a, mul(leg.normal, r * turn.signum()));
            ensure!(
                select::distance(center, expected) < 1e-5
                    && select::distance(arc_midpoint(&entity)?, mid) < 1e-5
                    && (entity.number("SweepAngle")?.abs() - turn.abs()).abs() < 1e-7,
                "Spatial arc {} changed",
                i + 1
            );
        }
    }
    Ok(())
}
// Inventor accepts a path across several sketches, but can then fail to
// consume it in an assembly sweep. Keep each planar chain in one sketch.
// A straight entry may have a different nominal normal from its first arc.
fn common_plane(legs: &[Leg3]) -> Option<&Leg3> {
    if legs.len() < 2 || legs.iter().any(|leg| leg.spatial) {
        return None;
    }
    let basis = legs
        .iter()
        .find(|leg| leg.mid_world_mm.is_some() || leg.poles_world_mm.is_some())
        .unwrap_or(&legs[0]);
    let n = unit(cross(basis.tangent, basis.normal)).ok()?;
    let on_plane = |p| dot(n, sub(p, basis.start_world_mm)).abs() < 1e-9;
    legs.iter()
        .all(|leg| {
            on_plane(leg.start_world_mm)
                && on_plane(leg.end_world_mm)
                && leg.mid_world_mm.is_none_or(on_plane)
                && leg
                    .poles_world_mm
                    .is_none_or(|poles| poles.into_iter().all(on_plane))
        })
        .then_some(basis)
}

fn path(x: &Ctx<'_>, all: &Obj, legs: &[Leg3]) -> Result<Obj> {
    let curves = x.collection()?;
    let make_sketch = |leg: &Leg3| -> Result<Obj> {
        let plane = x.c.obj("WorkPlanes")?.make(
            "AddFixed",
            vec![
                x.p3(leg.start_world_mm)?.as_arg(),
                x.unit(leg.tangent)?.as_arg(),
                x.unit(leg.normal)?.as_arg(),
                false.into(),
            ],
        )?;
        plane.set("Visible", false)?;
        x.c.obj("Sketches")?
            .make("Add", vec![plane.as_arg(), false.into()])
    };
    let shared = common_plane(legs).map(make_sketch).transpose()?;
    let mut previous = None;
    for leg in legs {
        if leg.spatial {
            let (entity, _) = source_proxy(x.c, leg)?;
            curves.call("Add", vec![entity.as_arg()])?;
            continue;
        }
        let sketch = match &shared {
            Some(s) => s.clone(),
            None => make_sketch(leg)?,
        };
        let xy = |p| sketch.make("ModelToSketchSpace", vec![x.p3(p)?.as_arg()]);
        let vertex = |p| -> Result<Obj> {
            let v = sketch
                .obj("SketchPoints")?
                .make("Add", vec![xy(p)?.as_arg(), false.into()])?;
            sketch
                .obj("GeometricConstraints")?
                .call("AddGround", vec![v.as_arg()])?;
            Ok(v)
        };
        let a = match previous.take() {
            Some(end) => end,
            None => vertex(leg.start_world_mm)?,
        };
        let b = vertex(leg.end_world_mm)?;
        let entity = if let Some(poles) = leg.poles_world_mm {
            let mut pts = vec![];
            for pole in poles {
                let point = xy(pole)?;
                pts.push([point.number("X")? * 10., point.number("Y")? * 10.]);
            }
            let spline = Nurbs {
                order: 4,
                poles_mm: pts,
                knots: vec![0., 0., 0., 0., 1., 1., 1., 1.],
                weights: None,
                periodic: None,
                require_native_periodic: None,
            };
            let g = spline.create(&x.a.obj("TransientGeometry")?)?;
            let curve = sketch
                .obj("SketchFixedSplines")?
                .make("Add", vec![g.as_arg(), a.as_arg(), b.as_arg()])?;
            spline.verify(&curve.obj("Geometry")?)?;
            curve
        } else if let Some(mid) = leg.mid_world_mm {
            sketch.obj("SketchArcs")?.make(
                "AddByThreePoints",
                vec![a.as_arg(), xy(mid)?.as_arg(), b.as_arg()],
            )?
        } else {
            sketch
                .obj("SketchLines")?
                .make("AddByTwoPoints", vec![a.as_arg(), b.as_arg()])?
        };
        sketch.call("Solve", vec![])?;
        curves.call("Add", vec![entity.as_arg()])?;
        if shared.is_some() {
            previous = Some(b);
        }
    }
    let path = all.make("CreateSpecifiedPath", vec![curves.as_arg()])?;
    check_path(&path, legs).context("Read back specified sweep path")?;
    Ok(path)
}
pub(in crate::modeling::volumes::machining::native) fn sweep(
    x: &Ctx<'_>,
    all: &Obj,
    sketch: &Obj,
    tool: &Tool,
    stage: Option<&Stage>,
    create: impl Fn(P2) -> Result<Obj>,
) -> Result<Obj> {
    let d = data(tool)?;
    let frame = stage.map_or(&tool.frame, |s| &s.frame);
    let in_part = crate::cad::kind(x.d)? == PART;
    ensure!(
        in_part || d.space_legs().next().is_none(),
        "A 3D occurrence spline is available for inspection only on Inventor 2023"
    );
    let profile = section_profile(x, sketch, tool, frame, d, create)?;
    if in_part {
        return super::super::variant::cut_part(x, &profile, d);
    }
    let primary = if let Some(binding) = &d.iam {
        iam::path(x.c, &d.path, &binding.path)?.0
    } else {
        path(x, all, selected(d, stage))?
    };
    let sweeps = all.obj("SweepFeatures")?;

    if let Some(rail) = &d.rail {
        let guide = if let Some(binding) = &d.iam {
            iam::path(
                x.c,
                rail,
                binding.guide.as_deref().context("Missing IAM guide")?,
            )?
            .0
        } else {
            path(x, all, rail)?
        };
        let scaling = if d.scaled { 59393 } else { 59395 };
        sweeps.make(
            "AddUsingPathAndGuideRail",
            vec![
                profile.as_arg(),
                primary.as_arg(),
                guide.as_arg(),
                Operation::Cut.code(),
                scaling.into(),
            ],
        )
    } else {
        sweeps.make(
            "AddUsingPath",
            vec![
                profile.as_arg(),
                primary.as_arg(),
                Operation::Cut.code(),
                59649.into(),
                0.0.into(),
            ],
        )
    }
}
pub(in crate::modeling::volumes::machining::native) fn verify(
    def: &Obj,
    tool: &Tool,
    stage: Option<&Stage>,
) -> Result<()> {
    let d = data(tool)?;
    if let Some(binding) = &d.iam {
        iam::verify(def, binding)?;
    }
    check_path(&def.obj("Path")?, selected(d, stage))
        .context("Read back native sweep feature path")?;
    if let Some(rail) = &d.rail {
        ensure!(
            def.int("SweepType")? == 104450
                && def.int("ProfileScaling")? == if d.scaled { 59393 } else { 59395 },
            "Sweep guide mode changed"
        );
        check_path(&def.obj("GuideRail")?, rail)
    } else {
        ensure!(
            def.int("SweepType")? == 104449 && def.int("ProfileOrientation")? == 59649,
            "Spatial sweep orientation changed"
        );
        Ok(())
    }
}

pub(in crate::modeling::volumes::machining::native) fn section_profile(
    x: &Ctx<'_>,
    sketch: &Obj,
    tool: &Tool,
    frame: &Frame,
    d: &Data,
    create: impl Fn(P2) -> Result<Obj>,
) -> Result<Obj> {
    let mut ids = vec![];
    let mut arcs = vec![];
    for (i, wire) in d.wires.iter().enumerate() {
        let vertices = wire
            .iter()
            .map(|e| create(e.start))
            .collect::<Result<Vec<_>>>()?;
        for (j, e) in wire.iter().enumerate() {
            let a = &vertices[j];
            let b = &vertices[(j + 1) % vertices.len()];
            let entity = if let Some(arc) = e.arc {
                let mid = sketch.make(
                    "ModelToSketchSpace",
                    vec![x.p3(frame.world(arc.mid()))?.as_arg()],
                )?;
                let curve = sketch.obj("SketchArcs")?.make(
                    "AddByThreePoints",
                    vec![a.as_arg(), mid.as_arg(), b.as_arg()],
                )?;
                arcs.push((curve.clone(), arc));
                curve
            } else {
                sketch
                    .obj("SketchLines")?
                    .make("AddByTwoPoints", vec![a.as_arg(), b.as_arg()])?
            };
            ids.push((entity.identity()?, i));
        }
    }
    let profile = tool
        .plan
        .as_ref()
        .context("No section plan")?
        .verify_profile(sketch, ids, |i| d.wires[i].len())?;
    for (curve, arc) in arcs {
        let center = xyz(&curve.obj("CenterSketchPoint")?.obj("Geometry3d")?)?;
        ensure!(
            select::distance(center, frame.world(arc.disk.center)) < 1e-5
                && select::distance(arc_midpoint(&curve)?, frame.world(arc.mid())) < 1e-5
                && (curve.number("Radius")? * 10. - arc.disk.radius).abs() < 1e-5
                && (curve.number("SweepAngle")?.abs() - arc.sweep_rad.abs()).abs() < 1e-7,
            "Section arc changed"
        );
    }
    Ok(profile)
}
