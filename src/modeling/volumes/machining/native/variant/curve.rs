//! A single continuous cubic B-spline per spine or rail. Elevate lines
//! and rational circle spans exactly. Never join raw multi-sketch paths
//! in Inventor 2023's guided SweepFeatures.Add call.
use super::*;
use travel::spatial::Leg3;

type Bezier = ([P3; 4], [f64; 4]);

fn spans(leg: &Leg3, out: &mut Vec<Bezier>) -> Result<()> {
    let a = leg.start_world_mm;
    let b = leg.end_world_mm;
    if let Some(p) = leg.poles_world_mm {
        out.push((p, [1.; 4]));
    } else if leg.mid_world_mm.is_some() {
        // Rational quadratic through the tangent intersection with middle
        // weight cos(theta/2). Elevate once in homogeneous coordinates.
        let angle = leg.turn_deg.to_radians();
        let count = (leg.turn_deg.abs() / 90.).ceil() as usize;
        ensure!((1..=4).contains(&count), "Invalid circular span");
        let step = angle / count as f64;
        let radius = leg.length_mm / angle.abs();
        let normal = leg.normal;
        let w = (step * 0.5).cos();
        let weights = [1., (1. + 2. * w) / 3., (1. + 2. * w) / 3., 1.];
        let mut p = a;
        for j in 0..count {
            let u = j as f64 * step;
            let v = u + step;
            let tangent = add(mul(leg.tangent, u.cos()), mul(normal, u.sin()));
            let q = add(p, mul(tangent, radius * (step / 2.).tan().abs()));
            let end = add(
                a,
                add(
                    mul(leg.tangent, radius * v.sin() * angle.signum()),
                    mul(normal, radius * (1. - v.cos()) * angle.signum()),
                ),
            );
            let promote = |p| mul(add(p, mul(q, 2. * w)), 1. / (1. + 2. * w));
            out.push(([p, promote(p), promote(end), end], weights));
            p = end;
        }
        ensure!(
            select::distance(p, b) < 1e-7,
            "Arc disagrees with sweep endpoint"
        );
    } else {
        let delta = mul(sub(b, a), 1. / 3.);
        out.push(([a, add(a, delta), sub(b, delta), b], [1.; 4]));
    }
    Ok(())
}

fn spline(legs: &[Leg3]) -> Result<Nurbs3d> {
    let mut seq = vec![];
    for leg in legs {
        spans(leg, &mut seq)?;
    }
    ensure!(
        (1..=64).contains(&seq.len()),
        "Use at most 64 exact cubic spans per path or guide"
    );
    nurbs::combine_beziers(&seq)
}

fn uses_arcs(legs: &[Leg3]) -> bool {
    legs.iter()
        .any(|l| l.mid_world_mm.is_some() && l.poles_world_mm.is_none())
}

pub(super) fn describe(d: &Data) -> Result<Value> {
    let describe = |legs: &[Leg3]| -> Result<Value> {
        let n = spline(legs)?;
        Ok(
            json!({"input_segments":legs.len(),"poles":n.poles_mm.len(),"rational":n.weights.is_some(),"native_chain":uses_arcs(legs),
            "length_mm":legs.iter().map(|l|l.length_mm).sum::<f64>(), "curve":{"order":n.order,"poles_mm":n.poles_mm,"weights":n.weights,"knots":n.knots,"periodic":false}}),
        )
    };
    Ok(
        json!({"path":describe(&d.path)?,"rail":d.rail.as_deref().map(describe).transpose()?,
        "one_feature_per_part":true,"associative_to_source":false}),
    )
}
// SketchFixedSplines3D.Add on 2023 can discard rational weights. Keep
// circular spans as native arcs with shared vertices. Use the same 3D
// sketch for all segments, including adjacent polynomial cubics.
fn chain(x: &Ctx<'_>, sketch: &Obj, legs: &[Leg3]) -> Result<Obj> {
    let points = sketch.obj("SketchPoints3D")?;
    let vertex = |v| points.make("Add", vec![x.p3(v)?.as_arg(), false.into()]);
    let list = x.collection()?;
    let mut a = vertex(legs[0].start_world_mm)?;
    for leg in legs {
        let b = vertex(leg.end_world_mm)?;
        let e = if let (Some(mid), None) = (leg.mid_world_mm, leg.poles_world_mm) {
            sketch.obj("SketchArcs3D")?.make(
                "AddByThreePoints",
                vec![a.as_arg(), x.p3(mid)?.as_arg(), b.as_arg()],
            )?
        } else if leg.poles_world_mm.is_some() {
            let n = spline(std::slice::from_ref(leg))?;
            let g = n.create(&x.a.obj("TransientGeometry")?)?;
            sketch
                .obj("SketchFixedSplines3D")?
                .make("Add", vec![g.as_arg(), a.as_arg(), b.as_arg()])?
        } else {
            sketch
                .obj("SketchLines3D")?
                .make("AddByTwoPoints", vec![a.as_arg(), b.as_arg(), false.into()])?
        };
        list.call("Add", vec![e.as_arg()])?;
        a = b;
    }
    sketch.call("Solve", vec![])?;
    let path =
        x.c.obj("Features")?
            .make("CreateSpecifiedPath", vec![list.as_arg()])?;
    check_chain(&path, legs).context("Verify 3D chain before sweep")?;
    Ok(path)
}

fn check_chain(path: &Obj, legs: &[Leg3]) -> Result<Value> {
    ensure!(
        path.int("Count")? as usize == legs.len(),
        "Wrong 3D chain length"
    );
    let sketch = path.item(1)?.obj("SketchEntity")?.obj("Parent")?;
    let mut keys = Vec::new();
    let mut length = 0.;
    for (i, leg) in legs.iter().enumerate() {
        let node = path.item(i as i32 + 1)?;
        let entity = node.obj("SketchEntity")?;
        ensure!(
            entity.obj("Parent")?.same(&sketch)?,
            "Multiple sketches in native path"
        );
        let g = node.obj("Curve")?;
        let e = g.obj("Evaluator")?;
        let [lo, hi] = e.out_numbers::<2>("GetParamExtents")?;
        let s = e.length_mm(lo, hi)?;
        let point = |t| e.curve_value(t, false);
        ensure!(
            (s - leg.length_mm).abs() < 1e-5 + leg.length_mm * 2e-8
                && select::distance(point(lo)?, leg.start_world_mm) < 1e-5
                && select::distance(point(hi)?, leg.end_world_mm) < 1e-5,
            "3D chain segment {} moved or reversed",
            i + 1
        );
        match (leg.mid_world_mm, leg.poles_world_mm, node.int("CurveType")?) {
            (Some(mid), None, 5125) => ensure!(
                select::distance(point((lo + hi) * 0.5)?, mid) < 1e-5,
                "Wrong circular span"
            ),
            (_, Some(_), 5128) => {
                spline(std::slice::from_ref(leg))?.verify(&g)?;
            }
            (None, None, 5123) => {}
            _ => bail!("Unexpected 3D curve type at segment {}", i + 1),
        }
        length += s;
        keys.push(feature_key(&entity)?);
    }
    Ok(
        json!({"sketch":feature_key(&sketch)?,"key":references::hash(&serde_json::to_vec(&keys)?),
        "entities":keys,"length_mm":length,"native_chain":true}),
    )
}

fn path(x: &Ctx<'_>, legs: &[Leg3]) -> Result<Obj> {
    let expected = spline(legs)?;
    let sketch = x.c.obj("Sketches3D")?.make("Add", vec![])?;
    if uses_arcs(legs) {
        return chain(x, &sketch, legs);
    }
    let g = expected.create(&x.a.obj("TransientGeometry")?)?;
    let entity = sketch
        .obj("SketchFixedSplines3D")?
        .make("Add", vec![g.as_arg()])?;
    expected.verify(&entity.obj("Geometry")?)?;
    let path =
        x.c.obj("Features")?
            .make("CreatePath", vec![entity.as_arg()])?;
    ensure!(
        path.int("Count")? == 1 && path.item(1)?.obj("SketchEntity")?.same(&entity)?,
        "Unexpected 3D chain"
    );
    Ok(path)
}
pub(in crate::modeling::volumes::machining::native) fn cut_part(
    x: &Ctx<'_>,
    profile: &Obj,
    d: &Data,
) -> Result<Obj> {
    ensure!(crate::cad::kind(x.d)? == PART, "Expect a part variant");
    let sw = x.c.obj("Features")?.obj("SweepFeatures")?;
    let primary = path(x, &d.path)?;
    if let Some(guide) = &d.rail {
        let rail = path(x, guide)?;
        return x.sweep_rail(
            profile.as_arg(),
            &primary,
            &rail,
            Operation::Cut,
            if d.scaled { Scaling::Xy } else { Scaling::None },
        );
    }
    let def = sw.make(
        "CreateSweepDefinition",
        vec![
            104449.into(),
            profile.as_arg(),
            primary.as_arg(),
            Operation::Cut.code(),
        ],
    )?;
    def.set("ProfileOrientation", 59649)?;
    sw.make("Add", vec![def.as_arg()])
        .context("Create exact component sweep")
}

fn check_path(path: &Obj, legs: &[Leg3]) -> Result<Value> {
    if uses_arcs(legs) {
        return check_chain(path, legs);
    }
    ensure!(path.int("Count")? == 1, "Expected a single merged spline");
    let node = path.item(1)?;
    ensure!(
        !node.flag("OpposedToSketchEntity")? && node.int("CurveType")? == 5128,
        "Wrong spline type or direction"
    );
    let spline_entity = node.obj("SketchEntity")?;
    let sketch = spline_entity.obj("Parent")?;
    ensure!(
        sketch
            .obj("SketchFixedSplines3D")?
            .item(1)?
            .same(&spline_entity)?,
        "Missing fixed spline"
    );
    let g = spline_entity.obj("Geometry")?;
    let expected = spline(legs)?;
    let report = expected.verify(&g)?;
    let length = report["length_mm"]
        .as_f64()
        .context("Missing spline length")?;
    let planned = legs.iter().map(|l| l.length_mm).sum::<f64>();
    ensure!(
        (length - planned).abs() < 1e-5 + 2e-8 * planned,
        "Path length changed"
    );
    Ok(
        json!({"sketch":feature_key(&sketch)?,"key":feature_key(&spline_entity)?,"length_mm":length,"poles":expected.poles_mm.len()}),
    )
}

pub(super) fn audit_part(c: &Obj, cut: &Machining, t: &Tool) -> Result<Value> {
    let d = data(t)?;
    let f = c
        .obj("Features")?
        .obj("SweepFeatures")?
        .item(cut.name.as_str())?;
    ensure!(
        f.text("Name")? == cut.name
            && !f.flag("Suppressed")?
            && f.int("HealthStatus")? == 11778
            && f.int("Operation")? == 20482,
        "Missing or unhealthy sweep cut"
    );
    let def = f.obj("Definition")?;
    let path = check_path(&def.obj("Path")?, &d.path).context("Audit component path")?;
    let rail = if let Some(rail) = &d.rail {
        ensure!(
            def.int("SweepType")? == 104450
                && def.int("ProfileScaling")? == if d.scaled { 59393 } else { 59395 },
            "Changed rail or scaling"
        );
        Some(check_path(&def.obj("GuideRail")?, rail).context("Audit guide rail")?)
    } else {
        ensure!(
            def.int("SweepType")? == 104449 && def.int("ProfileOrientation")? == 59649,
            "Changed path orientation"
        );
        None
    };
    let profile = f.obj("Profile")?;
    let area = super::super::audit::section(
        &profile,
        &t.frame,
        d,
        t.plan.as_ref().context("No section plan")?,
    )?;
    let ids = json!({"feature":feature_key(&f)?,"section":feature_key(&profile.obj("Parent")?)?,
        "path":[path["sketch"],path["key"]],"rail":rail.as_ref().map(|v|json!([v["sketch"],v["key"]]))});
    Ok(
        json!({"name":cut.name,"health":11778,"identities":ids,"path":path,"rail":rail,"section_mm2":area,"volume_mm3":volumes(c)?}),
    )
}
