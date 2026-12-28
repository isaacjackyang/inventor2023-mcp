//! In-place pole editing on the existing basis. Compute all dimension
//! targets from the same final polygon, before writing the first driver.
use super::*;
mod formulas;

const EPS: f64 = 1e-6;

fn length(a: P3, b: P3, orientation: i64) -> Result<f64> {
    let mm = match orientation {
        19201 => (a[0] - b[0]).abs(),
        19202 => (a[1] - b[1]).abs(),
        19203 => distance(a, b),
        _ => bail!("Unsupported point distance orientation"),
    };
    ensure!(mm.is_finite() && mm > EPS, "Degenerate point distance");
    Ok(mm)
}

fn literal(s: &str) -> bool {
    s.trim()
        .strip_suffix("mm")
        .and_then(|v| v.trim().replace(',', ".").parse::<f64>().ok())
        .is_some_and(|v| v.is_finite() && v > 0.)
}

struct Change {
    rule: String,
    parameter: String,
    driven: bool,
    formula: bool,
    old: f64,
    new: f64,
}

fn check_guide(code: i64, a: P3, b: P3, points: &[P3]) -> Result<()> {
    let d = std::array::from_fn::<_, 3, _>(|i| b[i] - a[i]);
    let p = *points.first().context("Missing guided point")?;
    let length = distance(a, b);
    ensure!(length > EPS, "Cannot collapse a guide");
    let t = (0..3).map(|i| (p[i] - a[i]) * d[i]).sum::<f64>() / (length * length);
    let foot: P3 = std::array::from_fn(|i| a[i] + t * d[i]);
    let (actual, desired) = match code {
        83900160 | 83942144 => (p, foot),
        83902720 => (p, std::array::from_fn(|i| (a[i] + b[i]) / 2.)),
        83903488 => (
            *points.get(1).context("Missing symmetric point")?,
            std::array::from_fn(|i| 2. * foot[i] - p[i]),
        ),
        _ => bail!("Unsupported line binding"),
    };
    ensure!(
        distance(actual, desired) < EPS,
        "Control target conflicts with guide relation {code}"
    );
    Ok(())
}

fn changes(
    s: &State,
    moves: &BTreeMap<String, P3>,
    preserve_formulas: bool,
) -> Result<Vec<Change>> {
    let held = s
        .attachments
        .as_ref()
        .context("Missing attachment inventory")?;
    let mut changes = Vec::new();
    for (id, (_, info)) in held {
        if let Some(guide) = info.get("guide") {
            let position = |v: &Value| -> Result<P3> {
                let k = v.as_str().context("Missing guide point identity")?;
                let stored = &held.get(k).context("Missing guide point")?.1["position_mm"];
                Ok(moves
                    .get(k)
                    .copied()
                    .unwrap_or(serde_json::from_value(stored.clone())?))
            };
            let line = guide["line"].as_str().context("Missing guide")?;
            let ends = &held.get(line).context("Missing guide line")?.1["ends"];
            let pts = guide["points"]
                .as_array()
                .context("Missing points")?
                .iter()
                .map(position)
                .collect::<Result<Vec<_>>>()?;
            check_guide(
                info["signature"]["type"]
                    .as_i64()
                    .context("Missing guide relation")?,
                position(&ends[0])?,
                position(&ends[1])?,
                &pts,
            )?;
            continue;
        }
        if let Some(ground) = info["point"].as_str() {
            ensure!(
                !moves.contains_key(ground),
                "Cannot move a grounded control"
            );
        }
        let Some(pair) = info["points"]
            .as_array()
            .or_else(|| info["ends"].as_array())
        else {
            continue;
        };
        let get = |i: usize| -> Result<(P3, P3)> {
            let k = pair[i].as_str().context("Missing point identity")?;
            let old: P3 = serde_json::from_value(held[k].1["position_mm"].clone())?;
            Ok((old, moves.get(k).copied().unwrap_or(old)))
        };
        let ((a, p), (b, q)) = (get(0)?, get(1)?);
        if a == p && b == q {
            continue;
        }
        if info["ends"].is_array() {
            ensure!(distance(p, q) > EPS, "Cannot collapse a shared line");
            continue;
        }
        let signature = &info["signature"];
        match signature["type"]
            .as_i64()
            .context("Missing point relation type")?
        {
            83902464 => ensure!((p[1] - q[1]).abs() < EPS, "Horizontal alignment conflict"),
            83904256 => ensure!((p[0] - q[0]).abs() < EPS, "Vertical alignment conflict"),
            83900160 | 83942144 => ensure!(distance(p, q) < EPS, "Coincidence conflict"),
            code @ (83905792 | 83971328) => {
                let orientation = if code == 83971328 {
                    19203
                } else {
                    info["orientation"]
                        .as_i64()
                        .context("Missing planar orientation")?
                };
                let old = length(a, b, orientation)?;
                let new = length(p, q, orientation)?;
                ensure!(
                    (old - signature["value"].as_f64().context("Missing distance")? * 10.).abs()
                        < EPS,
                    "Nominal distance differs from geometry"
                );
                if (new - old).abs() < 1e-8 {
                    continue;
                }
                let parameter = info["dimension"]
                    .as_str()
                    .context("Missing distance parameter")?;
                let obj = &held[parameter].0;
                let driven = signature["driven"]
                    .as_bool()
                    .context("Missing dimension mode")?;
                if !preserve_formulas || driven {
                    ensure!(
                        obj.obj("Dependents")?.int("Count")? == 0,
                        "Cannot resize a shared dimension without a complete model-distance graph"
                    );
                }
                let formula = !driven && obj.obj("DrivenBy")?.int("Count")? > 0;
                if !driven {
                    ensure!(
                        obj.int("ParameterType")? == 11521
                            && obj.text("Units")? == "mm"
                            && if formula {
                                preserve_formulas
                            } else {
                                literal(&obj.text("Expression")?)
                            },
                        "Only independent literal millimeter drivers may be changed"
                    );
                }
                changes.push(Change {
                    rule: id.clone(),
                    parameter: parameter.to_owned(),
                    driven,
                    formula,
                    old,
                    new,
                });
            }
            code => bail!("Unsupported point relation {code}"),
        }
    }
    Ok(changes)
}

// Check only the approved deltas, then mask them in the private comparison
// tables. Keep after.state intact for the receipt and the next fingerprint.
fn verify(
    shape: &ControlShape,
    before: &State,
    after: &mut State,
    moves: &BTreeMap<String, P3>,
    changes: &[Change],
) -> Result<()> {
    ensure!(
        before.spline.same(&after.spline)?
            && before.sketch.same(&after.sketch)?
            && before.vertices.keys().eq(after.vertices.keys()),
        "Control spline or polygon changed identity"
    );
    for field in [
        "reference_hash",
        "control_keys",
        "endpoint_keys",
        "construction",
        "spline_constraints",
    ] {
        ensure!(before.state[field] == after.state[field], "Changed {field}");
    }
    let old = before
        .attachments
        .as_ref()
        .context("Missing original attachments")?;
    let held = after
        .attachments
        .as_mut()
        .context("Missing solved attachments")?;
    let ids: Vec<String> = serde_json::from_value(before.state["control_keys"].clone())?;
    for (i, id) in ids.iter().enumerate() {
        let index = i + 1;
        let a = &before.vertices[id];
        let b = after
            .vertices
            .get_mut(id)
            .context("Missing control point")?;
        let target = moves.get(id).copied().unwrap_or(a.location);
        ensure!(
            a.point.same(&b.point)?,
            "Control {index} retained its reference key but changed native identity"
        );
        ensure!(
            a.links == b.links,
            "Control {index} changed bindings from {} to {}",
            a.links,
            b.links
        );
        ensure!(
            distance(b.location, target) < EPS,
            "Control {index} moved from {:?} to {:?} mm, expected {target:?} mm",
            a.location,
            b.location
        );
        if moves.contains_key(id)
            && let Some((_, info)) = held.get_mut(id)
        {
            let p: P3 = serde_json::from_value(info["position_mm"].clone())?;
            ensure!(distance(p, target) < EPS, "Moved attachment missed target");
            info["position_mm"] = old[id].1["position_mm"].clone();
            b.location = a.location;
        }
    }
    for ch in changes {
        let (_, parameter) = held
            .get_mut(&ch.parameter)
            .context("Dimension parameter replaced")?;
        let restore_value = |v: &mut Value, original: &Value| -> Result<()> {
            ensure!(
                (v["value"].as_f64().context("Missing solved dimension")? * 10. - ch.new).abs()
                    < EPS,
                "Solved dimension missed target"
            );
            v["value"] = original["value"].clone();
            Ok(())
        };
        restore_value(parameter, &old[&ch.parameter].1)?;
        let (_, sig) = after
            .constraints
            .get_mut(&ch.rule)
            .context("Dimension replaced")?;
        let (_, info) = held
            .get_mut(&ch.rule)
            .context("Dimension lost point association")?;
        ensure!(
            info["signature"] == *sig,
            "Inconsistent dimension signature"
        );
        let previous = &before.constraints[&ch.rule].1;
        restore_value(sig, previous)?;
        if !ch.driven && !ch.formula {
            ensure!(
                sig["expression"].as_str().is_some_and(literal),
                "Unexpected driven expression"
            );
            sig["expression"] = previous["expression"].clone();
        }
        info["signature"] = sig.clone();
    }
    shape.verify_points(before, after)
}

pub(super) fn apply<const N: usize>(
    shape: &ControlShape,
    x: &Ctx<'_>,
    before: &State,
    actual: &Curve<N>,
    mut report: Value,
) -> Result<Value> {
    let ids: Vec<String> = serde_json::from_value(before.state["control_keys"].clone())?;
    let source = compact::<N>(
        &before
            .spline
            .obj("Geometry")?
            .fixed_spline_data(shape.spatial)?,
    )?;
    ensure!(
        ids.len() == source.count() && ids.len() == actual.count(),
        "Need a direct native control polygon"
    );
    let mut moves = BTreeMap::new();
    for (i, id) in ids.iter().enumerate() {
        let pt = &before.vertices[id];
        ensure!(
            distance(pt.location, to_xyz(&source.poles[i])) < EPS,
            "Invalid native pole mapping"
        );
        let p = to_xyz(&actual.poles[i]);
        if distance(p, pt.location) > 1e-8 {
            ensure!(
                pt.links["endpoint"] == false && pt.links["reference"] == false,
                "Cannot move endpoint or reference"
            );
            moves.insert(id.clone(), p);
        }
    }
    ensure!(
        moves.keys().any(|k| before.protected.contains_key(k)),
        "Expected a bound interior control to move"
    );
    let edits = changes(before, &moves, shape.preserve_formulas)?;
    let relations = if shape.preserve_formulas {
        Some(formulas::network(
            before,
            &edits,
            &shape.user_lengths,
            &shape.linked_dimensions,
        )?)
    } else {
        None
    };
    let held = before
        .attachments
        .as_ref()
        .context("Missing point bindings")?;
    let mut dimensions = vec![];
    lengths::write(before, &shape.user_lengths)?;
    for change in &edits {
        let (parameter, info) = &held[&change.parameter];
        if !change.driven && !change.formula {
            parameter.set("Value", change.new / 10.)?;
        }
        dimensions.push(json!({"parameter":info["name"],"driven":change.driven,"formula_preserved":change.formula,"before_mm":change.old,"after_mm":change.new}));
    }
    if edits.iter().any(|e| !e.driven) {
        before.sketch.call("Solve", vec![])?;
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
            "Dimension solve failed"
        );
    }
    // Reject inconsistent requested distances before any point drag.
    // Inventor evaluates its original formula and units on the scratch
    // document first. Never synthesize or replace a formula expression.
    for change in edits.iter().filter(|a| a.formula) {
        let (p, info) = &held[&change.parameter];
        ensure!(
            (p.number("Value")? * 10. - change.new).abs() < EPS,
            "The requested point distance conflicts with the original formula of {}",
            info["name"]
        );
    }
    // A driving dimension may also displace unconstrained neighbors. Solve
    // the bound targets first, then return the rest of the polygon to its
    // requested coordinates. Never drag an unrelated protected point.
    let mut corrections = 0;
    for pass in 0..3 {
        let mut dirty = false;
        for phase in [true, false] {
            for (i, id) in ids.iter().enumerate() {
                let bound = before.protected.contains_key(id);
                if bound != phase {
                    continue;
                }
                let vertex = &before.vertices[id];
                let pt = &vertex.point;
                let p = moves.get(id).copied().unwrap_or(vertex.location);
                let current = point(pt, shape.spatial)?;
                if distance(current, p) <= 1e-8 {
                    continue;
                }
                if !moves.contains_key(id) {
                    if bound
                        && !(vertex.links["endpoint"] == true
                            && vertex.links["reference"] == false
                            && vertex.links["attached"] == json!([])
                            && vertex.links["constraints"].as_array().is_some_and(|v| {
                                v.iter().all(|k| {
                                    before.state["spline_constraints"]
                                        .as_array()
                                        .is_some_and(|all| all.contains(k))
                                })
                            }))
                    {
                        continue;
                    }
                    corrections += 1;
                }
                let target = if shape.spatial {
                    x.p3(p)?
                } else {
                    x.p2([p[0], p[1]])?
                };
                pt.call("MoveTo", vec![target.as_arg()]).with_context(|| {
                    format!("Move control {} from {current:?} to {p:?} mm", i + 1)
                })?;
                dirty = true;
            }
        }
        if pass > 0 && !dirty {
            break;
        }
        before.sketch.call("Solve", vec![])?;
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                && !x.d.flag("RequiresUpdate")?,
            "Failed to rebuild dimensioned control polygon"
        );
    }
    let mut after = shape.read(x)?;
    if let Some(graph) = relations {
        ensure!(
            formulas::network(
                &after,
                &edits,
                &shape.user_lengths,
                &shape.linked_dimensions
            )? == graph,
            "Distance dependencies changed"
        );
        report["preserve_formulas"] = json!(true);
        report["formula_edges"] = serde_json::to_value(graph)?;
    }
    let links = lengths::linked_changes(before, &after, &shape.linked_dimensions)?;
    if !links.is_empty() {
        report["linked_dimension_changes"] = json!(links);
    }
    let driver_changes = lengths::confirm(before, &after, &shape.user_lengths)?;
    if !driver_changes.is_empty() {
        report["user_length_changes"] = json!(driver_changes);
    }
    verify(shape, before, &mut after, &moves, &edits)?;
    report["scope"] = json!(
        "Original spline, controls and bindings. Only requested control locations, reported distances and explicitly named user lengths may change."
    );
    report["solve_bindings"] = json!(true);
    report["restored_control_moves"] = json!(corrections);
    report["bindings_hash"] = before.state["bindings_hash"].clone();
    report["dimension_changes"] = json!(dimensions);
    report["bound_control_count"] = json!(before.protected.len() - 2);
    shape.finish(after, actual, report, moves.len())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mixed_geometric_guides_use_final_positions() -> Result<()> {
        let a = [0., 0., 0.];
        let b = [4., 2., 0.];
        check_guide(83902720, a, b, &[[2., 1., 0.]])?;
        check_guide(83900160, a, b, &[[3., 1.5, 0.]])?;
        check_guide(83942144, a, [4., 2., 2.], &[[2., 1., 1.]])?;
        check_guide(83903488, a, b, &[[1., 3., 0.], [3., -1., 0.]])?;
        assert!(check_guide(83902720, a, b, &[[1., 0.5, 0.]]).is_err());
        assert!(check_guide(83903488, a, b, &[[1., 3., 0.], [4., -1., 0.]]).is_err());
        assert!(check_guide(83900160, a, a, &[a]).is_err());
        Ok(())
    }
    #[test]
    fn dimensions_follow_final_coordinates() -> Result<()> {
        let (p, q) = ([1., 2., 3.], [-2., 6., 15.]);
        assert_eq!(length(p, q, 19201)?, 3.);
        assert_eq!(length(p, q, 19202)?, 4.);
        assert_eq!(length(p, q, 19203)?, 13.);
        assert!(length(p, p, 19203).is_err());
        assert!(length(p, q, 42).is_err());
        Ok(())
    }
    #[test]
    fn do_not_overwrite_formulas() {
        assert!(literal("10.2 mm") && literal("4,3 mm"));
        for s in ["d0", "d1 mm", "5 mm + 2 mm", "0 mm", "NaN mm", "2 cm"] {
            assert!(!literal(s));
        }
    }
}
