//! Lock the identities and geometry on the far side of an interior
//! control point connection. Regenerated polygon sides are not attachments.
use super::*;
use sketch_guard::RuleTable;

fn remember(map: &mut RuleTable, obj: &Obj, state: Value) -> Result<String> {
    let id = key(obj)?;
    if let Some((other, previous)) = map.get(&id) {
        ensure!(
            obj.same(other)? && previous == &state,
            "Inconsistent attachment identity"
        );
    } else {
        ensure!(map.len() < 512, "Too many attached objects");
        map.insert(id.clone(), (obj.clone(), state));
    }
    Ok(id)
}

fn pin(map: &mut RuleTable, obj: &Obj, spatial: bool) -> Result<String> {
    let kind = obj.int("Type")?;
    ensure!(
        kind == if spatial { 83937792 } else { 83896576 },
        "Expected a native sketch point, got type {kind}"
    );
    let p = point(obj, spatial)?;
    ensure!(p.iter().all(|v| v.is_finite()), "Invalid point position");
    remember(
        map,
        obj,
        json!({"position_mm":p,"reference":obj.flag("Reference")?}),
    )
}

fn pair(
    map: &mut RuleTable,
    item: &Obj,
    fields: [&str; 2],
    spatial: bool,
    owner: &str,
) -> Result<Value> {
    let a = pin(map, &item.obj(fields[0])?, spatial)
        .with_context(|| format!("Invalid {}", fields[0]))?;
    let b = pin(map, &item.obj(fields[1])?, spatial)
        .with_context(|| format!("Invalid {}", fields[1]))?;
    ensure!(
        a != b && (a == owner || b == owner),
        "Expected direct control point incidence"
    );
    Ok(json!([a, b]))
}

// A point on a line need not be one of its endpoints. Retain both real
// endpoints, the line identity and all participating point identities.
fn guide(map: &mut RuleTable, line: &Obj, spatial: bool, points: Value) -> Result<Value> {
    ensure!(
        line.int("Type")? == if spatial { 83937280 } else { 83896064 }
            && !line.flag("Reference")?,
        "Expected a native guide line"
    );
    let a = pin(map, &line.obj("StartSketchPoint")?, spatial)?;
    let b = pin(map, &line.obj("EndSketchPoint")?, spatial)?;
    ensure!(a != b, "Guide endpoints coincide");
    let id = remember(
        map,
        line,
        json!({"ends":[a,b],"construction":line.flag("Construction")?}),
    )?;
    Ok(json!({"line":id,"points":points}))
}

pub(super) fn capture(
    vertices: &BTreeMap<String, Guard>,
    protected: &BTreeMap<String, Value>,
    constraints: &RuleTable,
    shared: &BTreeMap<String, Obj>,
    spatial: bool,
) -> Result<RuleTable> {
    let mut held = RuleTable::new();
    for id in protected.keys() {
        let vertex = &vertices[id];
        let links = &vertex.links;
        if links["endpoint"] == true {
            continue;
        }
        ensure!(
            links["reference"] == false,
            "Reference controls cannot be edited"
        );
        ensure!(
            pin(&mut held, &vertex.point, spatial)? == *id,
            "Control key changed"
        );
        for link in links["attached"]
            .as_array()
            .context("Missing attached geometry")?
        {
            let line = shared
                .get(link.as_str().context("Missing attached entity key")?)
                .context("Unresolved attached line")?;
            ensure!(
                line.int("Type")? == if spatial { 83937280 } else { 83896064 }
                    && !line.flag("Reference")?,
                "Expected a shared native straight segment"
            );
            let points = pair(
                &mut held,
                line,
                ["StartSketchPoint", "EndSketchPoint"],
                spatial,
                id,
            )?;
            remember(
                &mut held,
                line,
                json!({"ends":points,"construction":line.flag("Construction")?}),
            )?;
        }
        for binding in links["constraints"]
            .as_array()
            .context("Missing point constraints")?
        {
            let (rule, signature) = constraints
                .get(binding.as_str().context("Missing constraint key")?)
                .context("Unresolved point constraint")?;
            let code = rule.int("Type")?;
            let mut info = json!({"signature":signature});
            match (spatial, code) {
                (false, 83901952) | (true, 83965952) => {
                    ensure!(
                        rule.obj("Entity")?.same(&vertex.point)?,
                        "Invalid point ground"
                    );
                    info["point"] = json!(id);
                }
                (false, 83902464 | 83904256 | 83905792) | (true, 83971328) => {
                    info["points"] = pair(&mut held, rule, ["PointOne", "PointTwo"], spatial, id)?;
                    if matches!(code, 83905792 | 83971328) {
                        let parameter = rule.obj("Parameter")?;
                        info["dimension"] = json!(remember(
                            &mut held,
                            &parameter,
                            json!({
                                "name":parameter.text("Name")?, "units":parameter.text("Units")?,
                                "value":parameter.number("Value")?
                            })
                        )?);
                        if !spatial {
                            info["orientation"] = json!(rule.int("Orientation")?);
                        }
                    }
                }
                (false, 83902720) => {
                    ensure!(rule.obj("Point")?.same(&vertex.point)?, "Invalid midpoint");
                    info["guide"] = guide(&mut held, &rule.obj("Line")?, false, json!([id]))?;
                }
                (false, 83903488) => {
                    let points = pair(&mut held, rule, ["EntityOne", "EntityTwo"], false, id)?;
                    info["guide"] = guide(&mut held, &rule.obj("SymmetryLine")?, false, points)?;
                }
                (false, 83900160) | (true, 83942144) => {
                    let a = rule.obj("EntityOne")?;
                    let b = rule.obj("EntityTwo")?;
                    let other = if a.same(&vertex.point)? {
                        &b
                    } else {
                        ensure!(b.same(&vertex.point)?, "Invalid incidence");
                        &a
                    };
                    if other.int("Type")? == if spatial { 83937280 } else { 83896064 } {
                        info["guide"] = guide(&mut held, other, spatial, json!([id]))?;
                        info["incidence"] = json!([key(&a)?, key(&b)?]);
                    } else {
                        info["points"] =
                            pair(&mut held, rule, ["EntityOne", "EntityTwo"], spatial, id)?;
                    }
                }
                _ => bail!("Unsupported interior point relation {code}"),
            }
            remember(&mut held, rule, info)?;
        }
    }
    Ok(held)
}

// Expose the captured distance operands and expressions so a caller can
// plan all control targets before requesting a linked edit. This view
// includes only point distances from supported interior attachments.
// A null control index is a sketch point outside this control polygon.
pub(super) fn distances(held: &RuleTable, controls: &Value) -> Result<Value> {
    let polygon = controls.as_array().context("Missing polygon keys")?;
    let mut rows = vec![];
    for (rule, (_, data)) in held {
        let Some(parameter) = data["dimension"].as_str() else {
            continue;
        };
        let points = data["points"]
            .as_array()
            .context("Missing dimension operands")?;
        let indices = points
            .iter()
            .map(|p| polygon.iter().position(|k| k == p).map(|i| i + 1))
            .collect::<Vec<_>>();
        let (_, info) = held
            .get(parameter)
            .context("Missing captured model parameter")?;
        let signature = &data["signature"];
        let value = info["value"].as_f64().context("Missing distance")? * 10.;
        ensure!(value.is_finite(), "Invalid point distance");
        rows.push(json!({"constraint_key":rule,"parameter_key":parameter,
            "parameter":info["name"],"units":info["units"],"driven":signature["driven"],
            "expression":signature["expression"],"value_mm":value,
            "orientation":data["orientation"],"point_keys":points,"control_indices":indices}));
    }
    Ok(json!(rows))
}

pub(super) fn verify(before: &State, after: &State) -> Result<()> {
    let a = before
        .attachments
        .as_ref()
        .context("Missing original bindings")?;
    let b = after
        .attachments
        .as_ref()
        .context("Missing solved bindings")?;
    ensure!(a.len() == b.len(), "Attachment inventory changed");
    for (id, (obj, v)) in a {
        let (other, current) = b.get(id).context("Attachment was deleted")?;
        ensure!(
            obj.same(other)? && v == current,
            "Attached geometry, operand, or dimension changed"
        );
    }
    Ok(())
}
