//! Drive independent distances without replacing dependent expressions.
use super::*;
mod expression;
mod network;
mod users;
#[cfg(test)]
pub(super) use expression::affine_length;
pub(super) use expression::{
    check_affine_length, evaluate_affine_length, sweep_goals, sweep_system, system_value,
};
pub(super) use network::Network;
pub(super) use users::UserParameter;

#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
pub struct UserWrite {
    /// Existing literal length parameter on the IAM itself.
    name: String,
    /// New positive length in millimeters, regardless of display units.
    value_mm: f64,
}

#[derive(Serialize, Deserialize, JsonSchema, Clone, PartialEq)]
#[serde(deny_unknown_fields)]
pub(super) struct Dimension {
    /// Exact parameter name of a horizontal or vertical distance.
    pub(super) name: String,
    /// Null identifies a literal distance measured from the shared datum.
    pub(super) expression: Option<String>,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum Axis {
    X,
    Y,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy)]
#[serde(deny_unknown_fields)]
pub struct DistanceWrite {
    /// One-based center index in the inspected sketch.
    index: usize,
    axis: Axis,
    /// Positive magnitude, preserving the current side of the datum.
    distance_mm: f64,
}
pub(super) struct Group {
    pub pairs: Vec<xy::Pair>,
    pub users: Vec<UserParameter>,
    pub(super) user_objects: Vec<Obj>,
    pub drivers: Option<Vec<[usize; 2]>>,
    pub dimensions: Vec<[Dimension; 2]>,
    pub identities: Value,
}
// Accept only a direct, same-axis reference, optionally plus/minus a length.
// Re-check the evaluated offset against native database units below.
fn offset(expression: &str, source: &str) -> Option<f64> {
    let tail = expression.trim().strip_prefix(source)?.trim();
    if tail.is_empty() {
        return Some(0.);
    }
    let (sign, length) = if let Some(s) = tail.strip_prefix('+') {
        (1., s)
    } else {
        (-1., tail.strip_prefix('-')?)
    };
    let text = length.trim().to_ascii_lowercase();
    for (unit, scale) in [
        ("mm", 1.),
        ("cm", 10.),
        ("in", 25.4),
        ("ft", 304.8),
        ("m", 1000.),
        ("公釐", 1.),
        ("英吋", 25.4),
    ] {
        if let Some(s) = text.strip_suffix(unit) {
            let n = s.trim().replace(',', ".").parse::<f64>().ok()?;
            return (n.is_finite() && n >= 0.).then_some(sign * n * scale);
        }
    }
    None
}
pub(super) fn inspect(c: &Obj, points: &Obj, n: i32) -> Result<Group> {
    ensure!((2..=128).contains(&n), "Expected 2-128 XY centers");
    inspect_groups(c, &[(points.clone(), n)])
}

// Keep native point order within each set. Only the dependency graph spans
// sets: each sketch datum must account for exactly its own XY dimensions.
pub(super) fn inspect_groups(c: &Obj, sets: &[(Obj, i32)]) -> Result<Group> {
    ensure!((1..=16).contains(&sets.len()), "Expected 1-16 hole groups");
    ensure!(
        sets.iter().all(|(_, n)| (1..=128).contains(n)),
        "Expected 1-128 centers per hole group"
    );
    let total = sets.iter().map(|(_, n)| *n as usize).sum::<usize>();
    ensure!((2..=128).contains(&total), "Expected 2-128 XY centers");
    let mut pairs = Vec::with_capacity(total);
    let mut anchors = Vec::<Obj>::with_capacity(sets.len());
    let mut anchor_keys = Vec::with_capacity(total);
    for (points, n) in sets {
        ensure!(points.int("Count")? == *n, "Hole center count changed");
        let start = pairs.len();
        for i in 1..=*n {
            pairs.push(xy::Pair::read_linked(&points.item(i)?, *n)?);
        }
        let anchor = &pairs[start].anchor;
        for other in &anchors {
            ensure!(!anchor.same(other)?, "Hole groups must use distinct datums");
        }
        for p in &pairs[start..] {
            ensure!(p.anchor.same(anchor)?, "Different datums");
        }
        anchors.push(anchor.clone());
        anchor_keys.extend(std::iter::repeat_n(live::key(anchor)?, *n as usize));
    }
    let mut dimensions = vec![];
    let mut values = vec![];
    let mut inputs = vec![];
    for p in &pairs {
        let mut read = |param: &Obj| -> Result<Dimension> {
            let expr = param.text("Expression")?;
            let by = param.obj("DrivenBy")?;
            let expression = if by.int("Count")? == 0 {
                ensure!(xy::literal(&expr), "Only literal primary dimensions");
                None
            } else {
                Some(expr)
            };
            values.push(param.number("Value")? * 10.);
            inputs.push(by);
            Ok(Dimension {
                name: param.text("Name")?,
                expression,
            })
        };
        dimensions.push([read(&p.parameters[0])?, read(&p.parameters[1])?]);
    }
    let (network, users, user_objects, user_keys) = match Network::compile(&dimensions) {
        Ok(network) => (network, vec![], vec![], json!([])),
        Err(_) => {
            let (users, objects, keys) = users::gather(c, &pairs)?;
            (
                Network::with_users(&dimensions, &users)?,
                users,
                objects,
                keys,
            )
        }
    };
    values.extend(users.iter().map(|u| u.value_mm));
    let native_parameters = pairs
        .iter()
        .flat_map(|p| p.parameters.iter())
        .chain(user_objects.iter())
        .collect::<Vec<_>>();
    for obj in &user_objects {
        inputs.push(obj.obj("DrivenBy")?);
    }
    network.solve(&mut values, true)?;
    let drivers = network.direct(&dimensions, &values);
    let check = |objects: &Obj, expected: &BTreeSet<usize>| -> Result<()> {
        let count = objects.int("Count")?;
        ensure!(
            count as usize == expected.len(),
            "Unexpected number of formula references"
        );
        let mut remaining = expected.clone();
        for i in 1..=count {
            let obj = objects.item(i)?;
            let &id = network
                .names
                .get(&obj.text("Name")?)
                .context("External parameter")?;
            ensure!(
                remaining.remove(&id) && obj.same(native_parameters[id])?,
                "Unverified parameter reference"
            );
        }
        Ok(())
    };
    let mut ids = vec![];
    let empty = BTreeSet::new();
    for (id, param) in native_parameters.iter().enumerate() {
        let upstream = network.expressions[id]
            .as_ref()
            .map_or(&empty, |e| &e.inputs);
        check(&inputs[id], upstream)?;
        check(&param.obj("Dependents")?, &network.dependents[id])?;
    }
    for (i, [x, y]) in dimensions.iter().enumerate() {
        let mut row = json!({"index":i+1,"anchor":anchor_keys[i],"parameters":[x.name,y.name],"formulas":[x.expression,y.expression]});
        if let Some(d) = &drivers {
            row["driver_indices"] = json!(d[i]);
        }
        ids.push(row);
    }
    let identities = if users.is_empty() {
        json!(ids)
    } else {
        json!({"xy":ids,"users":user_keys})
    };
    Ok(Group {
        pairs,
        users,
        user_objects,
        drivers,
        dimensions,
        identities,
    })
}

fn magnitudes(points: &[Center], origin: P2) -> Vec<f64> {
    points
        .iter()
        .flat_map(|p| [0, 1].map(|a| (p.position_mm[a] - origin[a]).abs()))
        .collect()
}
fn network(points: &[Center], users: &[UserParameter]) -> Result<Option<Network>> {
    if !points.iter().any(|p| p.xy_parameters.is_some()) {
        ensure!(
            users.is_empty(),
            "User parameters require an XY expression group"
        );
        return Ok(None);
    }
    let dims = points
        .iter()
        .map(|p| p.xy_parameters.clone().context("Missing XY formula row"))
        .collect::<Result<Vec<_>>>()?;
    Ok(Some(Network::with_users(&dims, users)?))
}
pub(super) fn validate(points: &[Center], users: &[UserParameter]) -> Result<()> {
    let shared = points.iter().any(|p| p.mobility == Mobility::Linked);
    let graph = network(points, users)?;
    for p in points {
        ensure!(
            (p.driver_indices.is_some() || p.xy_parameters.is_some())
                == (p.mobility == Mobility::Linked),
            "Select exactly one linked distance representation"
        );
        ensure!(
            p.driver_indices.is_none() || p.xy_parameters.is_none(),
            "Ambiguous distance definition"
        );
        if shared {
            ensure!(
                (2..=128).contains(&points.len())
                    && points[0].anchor_mm == p.anchor_mm
                    && p.mobility == Mobility::Linked,
                "Invalid shared datum"
            );
            if graph.is_none() {
                let row = p.driver_indices.context("Missing driver indices")?;
                for (axis, id) in row.into_iter().enumerate() {
                    ensure!(
                        (1..=points.len()).contains(&id)
                            && points[id - 1]
                                .driver_indices
                                .is_some_and(|root| root[axis] == id),
                        "Missing or indirect primary dimension"
                    );
                }
            }
        }
    }
    if let Some(g) = graph {
        let origin = points[0].anchor_mm.context("Missing datum")?;
        let mut values = magnitudes(points, origin);
        values.extend(users.iter().map(|p| p.value_mm));
        g.solve(&mut values, true)?;
    }
    Ok(())
}
fn commands(points: &[Center], change: &Change) -> Result<Vec<DistanceWrite>> {
    match change {
        Change::HoleDimensions { writes } => {
            ensure!(
                !writes.is_empty() && writes.len() <= 2 * points.len(),
                "Select at most one write per distance"
            );
            Ok(writes.clone())
        }
        Change::LinkedHole { driver } => {
            check::index(driver.index)?;
            check::coord(driver.position_mm)?;
            let id = driver.index as usize;
            let point = points.get(id - 1).context("Missing primary center")?;
            let origin = point.anchor_mm.context("Missing shared datum")?;
            let mut writes = vec![];
            for (a, axis) in [Axis::X, Axis::Y].into_iter().enumerate() {
                let from = point.position_mm[a] - origin[a];
                let to = driver.position_mm[a] - origin[a];
                if (from - to).abs() <= EPS {
                    continue;
                }
                ensure!(from * to > 0., "Cannot cross the fixed datum");
                writes.push(DistanceWrite {
                    index: id,
                    axis,
                    distance_mm: to.abs(),
                });
            }
            ensure!(!writes.is_empty(), "No driving distance changed");
            Ok(writes)
        }
        _ => bail!("Expected a linked distance edit"),
    }
}

fn moves(before: &[Center], after: &[Center]) -> Vec<Value> {
    let mut changes = vec![];
    for (i, (a, b)) in before.iter().zip(after).enumerate() {
        if a.position_mm != b.position_mm {
            changes.push(json!({"index":i+1,"from_mm":a.position_mm,"to_mm":b.position_mm}));
        }
    }
    changes
}

fn edits(
    points: &[Center],
    users: &[UserParameter],
    change: &Change,
) -> Result<Vec<(usize, f64, Value)>> {
    if let Change::HoleParameters { writes } = change {
        ensure!(
            !writes.is_empty() && writes.len() <= users.len(),
            "Select existing assembly length parameters"
        );
        return writes
            .iter()
            .map(|w| {
                let index = users
                    .iter()
                    .position(|u| u.name == w.name)
                    .context("Unknown assembly user parameter in this hole group")?;
                ensure!(
                    users[index].expression.is_none(),
                    "Never overwrite a dependent user parameter"
                );
                Ok((2 * points.len() + index, w.value_mm, json!(w)))
            })
            .collect();
    }
    commands(points, change)?
        .into_iter()
        .map(|w| {
            ensure!((1..=points.len()).contains(&w.index), "Unknown center");
            Ok(((w.index - 1) * 2 + w.axis as usize, w.distance_mm, json!(w)))
        })
        .collect()
}

fn run(
    points: &mut [Center],
    users: &mut [UserParameter],
    change: &Change,
    mut write: impl FnMut(usize, f64, &[Center], &[UserParameter]) -> Result<()>,
) -> Result<Value> {
    ensure!(
        (2..=128).contains(&points.len()) && points.iter().all(|p| p.mobility == Mobility::Linked),
        "Expected a linked XY group"
    );
    let origin = points[0].anchor_mm.context("Missing shared datum")?;
    let initial = points.to_vec();
    let graph = network(points, users)?;
    let mut values = magnitudes(points, origin);
    values.extend(users.iter().map(|p| p.value_mm));
    let mut steps = vec![];
    let mut touched = BTreeSet::new();
    for (id, distance_mm, command) in edits(points, users, change)? {
        ensure!(touched.insert(id), "Duplicate driving dimension");
        let old = values[id];
        let delta = distance_mm - old;
        ensure!(
            distance_mm.is_finite() && distance_mm > EPS && delta.abs() > EPS,
            "Expected a different positive distance"
        );
        let previous = points.to_vec();
        if let Some(g) = &graph {
            ensure!(
                g.expressions[id].is_none(),
                "Never overwrite a dependent formula"
            );
            values[id] = distance_mm;
            g.solve(&mut values, false)?;
        } else {
            let (index, a) = (id / 2 + 1, id % 2);
            ensure!(index <= points.len(), "Missing XY expression network");
            ensure!(
                points[index - 1].driver_indices.context("Missing driver")?[a] == index,
                "Change the primary dimension instead of a linked formula"
            );
            for (i, p) in points.iter().enumerate() {
                if p.driver_indices.context("Missing axes")?[a] == index {
                    values[i * 2 + a] += delta;
                    ensure!(
                        values[i * 2 + a] > EPS,
                        "Follower dimension would become zero or negative"
                    );
                }
            }
        }
        for (i, p) in points.iter_mut().enumerate() {
            for (j, &base) in origin.iter().enumerate() {
                let v = values[2 * i + j];
                let offset = p.position_mm[j] - base;
                if (offset.abs() - v).abs() > 1e-10 {
                    p.position_mm[j] = base + offset.signum() * v;
                }
            }
        }
        transition::check_positions(points)?;
        for (param, &v) in users.iter_mut().zip(&values[points.len() * 2..]) {
            param.value_mm = v;
        }
        write(id, distance_mm, points, users)?;
        steps.push(json!({"write":command,"previous_mm":old,"moves":moves(&previous,points)}));
    }
    let mut effects =
        json!({"moves":moves(&initial,points),"steps":steps,"preserve_expressions":true});
    if let Change::LinkedHole { driver } = change {
        let actual = points[driver.index as usize - 1].position_mm;
        ensure!(
            (0..2).all(|a| (actual[a] - driver.position_mm[a]).abs() < EPS),
            "Requested center is partly driven. Use hole_dimensions to set literal axes only"
        );
        effects["driver"] = json!(driver.index);
    }
    if let Some(g) = graph {
        let names = initial
            .iter()
            .filter_map(|p| p.xy_parameters.as_ref())
            .flatten()
            .map(|p| &p.name)
            .chain(users.iter().map(|p| &p.name))
            .collect::<Vec<_>>();
        effects["evaluation_order"] = json!(g.order.iter().map(|&k| names[k]).collect::<Vec<_>>());
    }
    Ok(effects)
}
pub(super) fn preview(
    points: &mut [Center],
    users: &mut [UserParameter],
    change: &Change,
) -> Result<Value> {
    run(points, users, change, |_, _, _, _| Ok(()))
}
pub(super) fn apply(
    x: &Ctx<'_>,
    feature: &Obj,
    points: &[Center],
    users: &[UserParameter],
    change: &Change,
    identities: &Value,
) -> Result<()> {
    let live_points = feature.obj("HoleCenterPoints")?;
    let group = inspect(x.c, &live_points, live_points.int("Count")?)?;
    ensure!(
        group.identities == identities["drivers"]
            && group.pairs.len() == points.len()
            && group.users == users,
        "Changed parameter references"
    );
    let sketch = live_points.item(1)?.obj("Parent")?;
    run(
        &mut points.to_vec(),
        &mut users.to_vec(),
        change,
        |id, value, predicted, predicted_users| {
            let param = if id < 2 * points.len() {
                &group.pairs[id / 2].parameters[id % 2]
            } else {
                group
                    .user_objects
                    .get(id - 2 * points.len())
                    .context("Missing native user parameter")?
            };
            ensure!(
                param.obj("DrivenBy")?.int("Count")? == 0
                    && xy::literal(&param.text("Expression")?),
                "Driver became a formula"
            );
            param.set("Value", value / 10.)?;
            sketch.call("Solve", vec![])?;
            ensure!(
                bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                    && !x.d.flag("RequiresUpdate")?
                    && feature.int("HealthStatus")? == 11778,
                "Unable to update driven hole dimensions"
            );
            for (obj, expected) in group.user_objects.iter().zip(predicted_users) {
                ensure!(
                    obj.text("Name")? == expected.name
                        && (obj.number("Value")? * 10. - expected.value_mm).abs() < EPS,
                    "Unexpected user parameter result at {}",
                    expected.name
                );
            }
            for (i, center) in predicted.iter().enumerate() {
                let geo = live_points.item(i as i32 + 1)?.obj("Geometry")?;
                for (a, key) in ["X", "Y"].into_iter().enumerate() {
                    ensure!(
                        (geo.number(key)? * 10. - center.position_mm[a]).abs() < EPS,
                        "Native {key} distance differs after writing {} at center {}",
                        param.text("Name")?,
                        i + 1
                    );
                }
            }
            Ok(())
        },
    )?;
    Ok(())
}
#[test]
fn offsets() {
    for (s, n) in [
        ("d10", 0.),
        ("d10 + 11 mm", 11.),
        ("d10 - 0.4 cm", -4.),
        ("d10 + 0,5 in", 12.7),
    ] {
        assert_eq!(offset(s, "d10"), Some(n));
    }
    for s in [
        "d101",
        "d10 / 2",
        "d10 + d1",
        "d10 + 1",
        "d10 - -2 mm",
        "d10 + 2 mm + 3 mm",
        "d10 + NaN mm",
    ] {
        assert_eq!(offset(s, "d10"), None);
    }
}
