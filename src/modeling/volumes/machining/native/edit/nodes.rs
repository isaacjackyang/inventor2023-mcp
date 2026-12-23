//! Modify geometry of IAM sketch lines without rebinding the sweep.
//! Reject points used by other entities and never project silently.
use super::*;

fn position(pt: &Obj) -> Result<P3> {
    xyz(&pt.obj("Geometry3d")?)
}
fn endpoint(node: &Obj, end: bool) -> Result<Obj> {
    let forward = !node.flag("OpposedToSketchEntity")?;
    node.obj("SketchEntity")?.obj(if end == forward {
        "EndSketchPoint"
    } else {
        "StartSketchPoint"
    })
}
pub(super) fn relocate(x: &Ctx<'_>, path: &Obj, moves: &[NodeMove], write: bool) -> Result<()> {
    for m in moves {
        let i = m.after;
        let node = path.item(i)?;
        let point = endpoint(&node, true)?;
        let sketch = point.obj("Parent")?;
        let projected = sketch.make("ModelToSketchSpace", vec![x.p3(m.position_mm)?.as_arg()])?;
        let round_trip = xyz(&sketch.make("SketchToModelSpace", vec![projected.as_arg()])?)?;
        ensure!(
            select::distance(round_trip, m.position_mm) < EPS,
            "Target is outside the original sketch plane"
        );
        let mut allowed = vec![node.obj("SketchEntity")?];
        if i < path.int("Count")? {
            let next = path.item(i + 1)?;
            ensure!(
                endpoint(&next, false)?.same(&point)?,
                "The next leg does not share this native endpoint"
            );
            allowed.push(next.obj("SketchEntity")?);
        }
        let attached = point.obj("AttachedEntities")?;
        ensure!(
            attached.int("Count")? as usize == allowed.len() && !point.flag("Reference")?,
            "Cannot move shared or reference geometry"
        );
        for j in 1..=attached.int("Count")? {
            let owner = attached.item(j)?;
            ensure!(
                allowed.iter().any(|e| e.same(&owner).unwrap_or(false)),
                "Endpoint used outside this path"
            );
        }
        let constraints = point.obj("Constraints")?;
        let mut ground = None;
        for j in 1..=constraints.int("Count")? {
            let g = constraints.item(j)?;
            match g.int("Type")? {
                83901952 if ground.is_none() && g.obj("Entity")?.same(&point)? => ground = Some(g),
                // Inventor represents each incident segment as a coincidence.
                83900160 => {
                    let a = g.obj("EntityOne")?;
                    let b = g.obj("EntityTwo")?;
                    let owner = if a.same(&point)? {
                        b
                    } else {
                        ensure!(b.same(&point)?, "Unrelated coincidence");
                        a
                    };
                    ensure!(
                        allowed.iter().any(|e| e.same(&owner).unwrap_or(false)),
                        "Endpoint coincident with external geometry"
                    );
                }
                _ => bail!("Dimensioned or constrained endpoint. Edit the driving parameter"),
            }
        }
        if write {
            if let Some(g) = &ground {
                g.call("Delete", vec![])?;
            }
            point.call("MoveTo", vec![projected.as_arg()])?;
            if ground.is_some() {
                sketch
                    .obj("GeometricConstraints")?
                    .call("AddGround", vec![point.as_arg()])?;
            }
            sketch.call("Solve", vec![])?;
            ensure!(
                select::distance(position(&point)?, m.position_mm) < EPS,
                "Sweep vertex did not reach the requested position"
            );
        }
    }
    Ok(())
}
pub(super) fn preview(legs: &mut [Leg], moves: &[NodeMove]) -> Result<Value> {
    ensure!(
        !moves.is_empty() && moves.len() <= legs.len(),
        "Supply 1 or more unique endpoint moves"
    );
    let mut seen = BTreeSet::new();
    let mut rows = vec![];
    let length = |p: &[Leg]| p.iter().map(|v| v.length_mm).sum::<f64>();
    let before = length(legs);
    for m in moves {
        check::index(m.after)?;
        check::coord(m.position_mm)?;
        ensure!(seen.insert(m.after), "Duplicate path vertex");
        let i = m.after as usize - 1;
        let from = legs.get(i).context("Missing sweep leg")?.to_mm;
        let to = m.position_mm;
        ensure!(
            select::distance(from, to) > EPS
                && select::distance(legs[0].from_mm, to) > EPS
                && legs.iter().all(|v| select::distance(v.to_mm, to) > EPS),
            "Coincident path endpoint"
        );
        for (k, leg) in legs.iter_mut().skip(i).take(2).enumerate() {
            ensure!(
                leg.source.assembly_line(),
                "Move only an assembly line end or a joint between assembly lines"
            );
            if k == 0 {
                leg.to_mm = to;
            } else {
                leg.from_mm = to;
            }
            leg.length_mm = select::distance(leg.from_mm, leg.to_mm);
        }
        rows.push(json!({"after":m.after,"from_mm":from,"to_mm":to,"distance_mm":select::distance(from,to)}));
    }
    curves::validate(legs)?;
    let after = length(legs);
    Ok(json!({"before_mm":before,"after_mm":after,"delta_mm":after-before,"moves":rows}))
}
