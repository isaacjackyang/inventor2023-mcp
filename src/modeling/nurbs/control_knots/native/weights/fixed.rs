use super::*;
use crate::modeling::nurbs::{linked, live};

request!(FixedWeightsCopy {
    document_id:String, sketch:String, spatial:bool,
    /// One-based index in SketchFixedSplines or SketchFixedSplines3D.
    index:i32,
    /// Current fingerprint from inspect_nurbs.
    fingerprint:String,
    /// Absolute positive weight for each pole. Use all ones to return to a polynomial.
    weights:Vec<f64>,
    /// Require an exact force rebuild by default. Explicit snapshot mode is only
    /// for standalone sketch exchange. Sketch solve or full rebuild may discard the weights.
    snapshot_only:Option<bool>,
    /// Omit to review. Use that review fingerprint to write a separate IPT.
    confirm_copy:Option<String>
});

pub fn fixed_weights_copy(a: &Obj, p: FixedWeightsCopy) -> Result<Value> {
    let q = ControlWeightsCopy {
        document_id: p.document_id,
        sketch: p.sketch,
        spatial: p.spatial,
        index: p.index,
        fingerprint: p.fingerprint,
        weights: p.weights,
        confirm_copy: p.confirm_copy,
    };
    copy(
        a,
        q,
        if p.snapshot_only.unwrap_or_default() {
            Mode::FixedSnapshot
        } else {
            Mode::Fixed
        },
    )
}

pub(super) fn capture(x: &Ctx<'_>, p: &ControlWeightsCopy, mode: Mode) -> Result<Selection> {
    let (s, f) = live::fixed(x.c, &p.sketch, p.spatial, p.index)?;
    let state = live::snapshot(x, &s, &f, p.spatial, p.index)?;
    ensure!(
        state["reference"] == false
            && state["defined_by_edge"] == false
            && state["closed"] == false
            && state["native_periodic"] == false
            && !state["native_source"].is_object()
            && !record::contains(&f, linked::STORE)?,
        "Use an open independent fixed spline without a linked or bounded replacement"
    );
    let mut endpoints = Vec::new();
    for name in ["StartSketchPoint", "EndSketchPoint"] {
        let pt = f.obj(name)?;
        let mut neighbors = group(&pt, "AttachedEntities")?
            .iter()
            .map(key)
            .collect::<Result<Vec<_>>>()?;
        neighbors.sort();
        ensure!(neighbors.contains(&key(&f)?), "Unverified endpoint");
        endpoints.push(
            json!({"key":key(&pt)?,"constraints":constraint_keys(&pt,p.spatial)?,
            "neighbors":neighbors}),
        );
    }
    let (table, _) = sketch_constraints(&s, p.spatial)?;
    if mode == Mode::FixedSnapshot {
        // This mode intentionally skips Sketch.Solve. Only native endpoint
        // incidences can be verified without solving a new geometric relation.
        let mut ends = Vec::new();
        for field in ["StartSketchPoint", "EndSketchPoint"] {
            ends.push(key(&f.obj(field)?)?);
        }
        for id in constraint_keys(&f, p.spatial)? {
            let (constraint, _) = table.get(&id).context("Missing fixed-spline relation")?;
            // Inventor represents the fixed spline's own endpoints using
            // individual 2D fit constraints or one implicit 3D fit group.
            match (p.spatial, constraint.int("Type")?) {
                (false, 83900928) => {
                    let fit =
                        constraint.interface(crate::com::Dispatch::SplineFitPointConstraint)?;
                    ensure!(
                        ends.contains(&key(&fit.obj("Point")?)?),
                        "Non-endpoint fit point"
                    );
                    continue;
                }
                (true, 83955712) => {
                    // The Spline property is typed for fit splines only.
                    // The membership of this relation in f.Constraints3D is
                    // already checked. Check the actual linked points.
                    let fit =
                        constraint.interface(crate::com::Dispatch::SplineFitPointsConstraint3D)?;
                    for pt in group(&fit, "Points")? {
                        ensure!(ends.contains(&key(&pt)?), "Non-endpoint 3D fit point");
                    }
                    continue;
                }
                (false, 83900160) | (true, 83942144) => {}
                _ => bail!("Exchange snapshots cannot verify a constrained curve"),
            }
            let a = constraint.obj("EntityOne")?;
            let b = constraint.obj("EntityTwo")?;
            ensure!(
                (a.same(&f)? && ends.contains(&key(&b)?))
                    || (b.same(&f)? && ends.contains(&key(&a)?)),
                "Only endpoint incidences are allowed"
            );
        }
    }
    let constraints = table
        .into_iter()
        .map(|(k, (c, row))| -> Result<_> {
            let parameter = if row.get("parameter").is_some() {
                Some(key(&c.obj("Parameter")?)?)
            } else {
                None
            };
            Ok((k, (row, parameter)))
        })
        .collect::<Result<BTreeMap<_, _>>>()?;
    let mut dependents = BTreeMap::new();
    for dep in group(&s, "Dependents")? {
        ensure!(
            dep.int("HealthStatus")? == 11778,
            "Unhealthy downstream feature"
        );
        dependents.insert(key(&dep)?, dep.int("Type")?);
    }
    ensure!(
        mode != Mode::FixedSnapshot || dependents.is_empty(),
        "Exchange snapshots cannot drive downstream features"
    );
    let deps = json!({"sketch":key(&s)?,"curve":key(&f)?,"ends":endpoints,"constraints":constraints,
        "construction":state["construction"],"dependents":dependents});
    Ok(Selection {
        state,
        spline: f,
        dependencies: deps,
    })
}
