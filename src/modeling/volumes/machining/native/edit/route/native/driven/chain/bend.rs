//! Verify both tangencies by identity and signed path traversal.
//! A two-line dimension can drive the turn independently of the radius.
use super::*;

fn tangent_turn(arc: Arc, incoming: P3, outgoing: P3, angular: bool) -> Result<()> {
    let tangent = cross(arc.axis, arc.radial);
    if angular {
        turn::minor(arc.angle.to_degrees())?;
    } else {
        ensure!(
            (arc.angle - std::f64::consts::FRAC_PI_2).abs() < 1e-8,
            "Tangent bends have a fixed angle. Edit radius_mm instead"
        );
    }
    ensure!(
        distance(unit(incoming)?, tangent) < EPS
            && distance(unit(outgoing)?, rotate(tangent, arc.axis, arc.angle)) < EPS,
        "Expected a tangent turn between oriented sweep lines"
    );
    Ok(())
}

fn tangencies(entity: &Obj, before: &Obj, after: &Obj) -> Result<[String; 2]> {
    let cs = entity.obj("Constraints")?;
    let mut keys = [None, None];
    for i in 1..=cs.int("Count")? {
        let item = cs.item(i)?;
        match item.int("Type")? {
            83900160 | 83900672 | 83906816 => continue,
            83903744 => {
                let tangent = item.interface(Dispatch::TangentSketchConstraint)?;
                let a = tangent.obj("EntityOne")?;
                let b = tangent.obj("EntityTwo")?;
                let other = if a.same(entity)? {
                    b
                } else {
                    ensure!(b.same(entity)?, "Unrelated arc tangency");
                    a
                };
                let slot = if other.same(before)? {
                    0
                } else {
                    ensure!(other.same(after)?, "Shared sweep tangency");
                    1
                };
                ensure!(
                    keys[slot].replace(key(&tangent)?).is_none(),
                    "Repeated tangency"
                );
            }
            _ => bail!("Unexpected constraint on sweep bend"),
        }
    }
    let [Some(a), Some(b)] = keys else {
        bail!("Both sweep bend ends must be tangent")
    };
    Ok([a, b])
}

pub(super) fn inspect(
    x: &Ctx<'_>,
    path: &Obj,
    legs: &[Leg],
    i: usize,
    entity: &Obj,
    dimensions: &mut Dimensions,
    requested: Option<f64>,
) -> Result<(Obj, f64, Value, Vertex, Option<turn::Turn>)> {
    ensure!(
        i > 0
            && i + 1 < legs.len()
            && legs[i - 1].source.assembly_line()
            && legs[i + 1].source.assembly_line(),
        "Each driven bend must join two straight sweep segments"
    );
    let arc = Arc::read(&legs[i])?;
    let direction = |l: &Leg| sub(l.to_mm, l.from_mm);
    let entry = path.item(i as i32)?.obj("SketchEntity")?;
    let exit = path.item(i as i32 + 2)?.obj("SketchEntity")?;
    let angle = dimensions.angles.remove(&edge(key(&entry)?, key(&exit)?)?);
    ensure!(
        requested.is_none() || angle.is_some(),
        "Tangent bends have a fixed angle. Edit radius_mm instead"
    );
    tangent_turn(
        arc,
        direction(&legs[i - 1]),
        direction(&legs[i + 1]),
        angle.is_some(),
    )?;
    let turn = angle
        .map(|dim| turn::read(x, path, i, entity, dim, arc, requested))
        .transpose()?;
    let tangents = tangencies(entity, &entry, &exit)?;
    let id = key(entity)?;
    let dim = dimensions
        .radii
        .remove(&id)
        .context("Missing driving radius")?;
    ensure!(
        dim.obj("Entity")?.same(entity)?,
        "Radius belongs to a different arc"
    );
    let mut center = Vertex::new(
        x,
        entity.obj("CenterSketchPoint")?,
        entity,
        arc.center,
        true,
    )?;
    let row = center.check(None)?;
    // Inventor reports the center through the arc-center constraint, not
    // AttachedEntities. Any attachment would mean another curve uses it.
    ensure!(
        center.ground.is_none() && center.point.obj("AttachedEntities")?.int("Count")? == 0,
        "Shared or fixed sweep arc center"
    );
    let mut identity = json!({"arc_key":id,"center_key":row["key"],"tangent_keys":tangents,"orientation":"quarter_turn"});
    if let Some(driver) = &turn {
        identity["orientation"] = json!("tangent_turn");
        identity["angle"] = driver.identity.clone();
    }
    Ok((dim, arc.radius, identity, center, turn))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn quarter_turn(arc: Arc, a: P3, b: P3) -> Result<()> {
        tangent_turn(arc, a, b, false)
    }
    #[test]
    fn tangent_quarter_turns_preserve_both_signed_directions() {
        for sign in [-1., 1.] {
            let mut arc = Arc {
                center: [0.; 3],
                axis: [0., 0., sign],
                radial: [1., 0., 0.],
                radius: 2.,
                angle: std::f64::consts::FRAC_PI_2,
            };
            let a = [0., sign * 6., 0.];
            let b = [-9., 0., 0.];
            quarter_turn(arc, a, b).unwrap();
            assert!(quarter_turn(arc, b, a).is_err());
            assert!(quarter_turn(arc, mul(a, -1.), b).is_err());
            assert!(quarter_turn(arc, a, mul(b, -1.)).is_err());
            assert!(quarter_turn(arc, a, [0.; 3]).is_err());
            arc.angle *= 3.;
            assert!(quarter_turn(arc, a, b).is_err());
        }
    }
}
