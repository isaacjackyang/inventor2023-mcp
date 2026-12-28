//! Fully constrained, open IAM chains with oriented tangent bends. Distance collection
//! order, native line direction and sweep traversal can all be different.
use super::*;
mod bend;
mod clearance;
mod drivers;
mod joint;
mod turn;

fn edge(a: String, b: String) -> Result<(String, String)> {
    ensure!(a != b, "Sweep line needs two different sketch points");
    Ok(if a < b { (a, b) } else { (b, a) })
}

struct Distance {
    native: Obj,
    a: Obj,
    b: Obj,
}

#[derive(Default)]
struct Dimensions {
    spans: BTreeMap<(String, String), Distance>,
    radii: BTreeMap<String, Obj>,
    angles: BTreeMap<(String, String), Obj>,
    radial: BTreeMap<String, Obj>,
    angle_links: BTreeSet<(String, String)>,
}
fn distances(s: &Obj, n: i32, arcs: i32) -> Result<Dimensions> {
    let dims = s.obj("DimensionConstraints")?;
    let count = dims.int("Count")?;
    ensure!(
        (n..=n + arcs).contains(&count),
        "Expected one driving distance per line or radius per bend"
    );
    let mut dimensions = Dimensions::default();
    for i in 1..=count {
        let d = dims.item(i)?;
        if d.int("Type")? == 83906304 {
            let dim = d.interface(Dispatch::ThreePointAngleDimConstraint)?;
            let center = key(&dim.obj("PointTwo")?)?;
            ensure!(
                !dim.flag("Driven")? && dimensions.radial.insert(center, dim).is_none(),
                "Require one driving angular dimension per arc center"
            );
            continue;
        }
        if d.int("Type")? == 83906048 {
            let dim = d.interface(Dispatch::TwoLineAngleDimConstraint)?;
            let pair = edge(key(&dim.obj("LineOne")?)?, key(&dim.obj("LineTwo")?)?)?;
            let id = key(&dim)?;
            ensure!(
                !dim.flag("Driven")?
                    && dimensions.angle_links.insert((pair.0.clone(), id.clone()))
                    && dimensions.angle_links.insert((pair.1.clone(), id))
                    && dimensions.angles.insert(pair, dim).is_none(),
                "Require a unique two-line driver for each adjustable tangent turn"
            );
            continue;
        }
        if d.int("Type")? == 83906816 {
            let dim = d.interface(Dispatch::RadiusDimConstraint)?;
            let id = key(&dim.obj("Entity")?)?;
            ensure!(
                !dim.flag("Driven")? && dimensions.radii.insert(id, dim).is_none(),
                "Require one driving radius per bend"
            );
            continue;
        }
        ensure!(d.int("Type")? == 83905792, "Require two-point dimensions");
        let native = d.interface(Dispatch::TwoPointDistanceDimConstraint)?;
        ensure!(
            !native.flag("Driven")?,
            "Reference dimensions cannot drive a sweep"
        );
        let a = native.obj("PointOne")?;
        let b = native.obj("PointTwo")?;
        let pair = edge(key(&a)?, key(&b)?)?;
        ensure!(
            dimensions
                .spans
                .insert(pair, Distance { native, a, b })
                .is_none(),
            "Duplicate sweep distance"
        );
    }
    ensure!(
        (dimensions.angles.len() + dimensions.radial.len()) as i32 == count - n,
        "Unexpected sweep driver count"
    );
    Ok(dimensions)
}

// Project the proposed end into the frame of the old start before comparing
// signed spans. An upstream resize translates both ends of a later line.
fn signed_leg(i: usize, old: [P2; 2], next: [P2; 2], mm: f64, target: f64) -> Result<()> {
    let translated = std::array::from_fn(|k| old[0][k] + (next[1][k] - next[0][k]));
    check_span(i, old[0], old[1], translated, mm, target)
}

// Check every non-neighbouring pair. Two non-orthogonal turns may put
// separated legs in overlapping axis-aligned boxes.
fn simple(points: &[P2], centers: &BTreeMap<usize, P2>) -> Result<()> {
    let spans = points
        .windows(2)
        .enumerate()
        .map(|(i, p)| clearance::Span::new([p[0], p[1]], centers.get(&i).copied()))
        .collect::<Result<Vec<_>>>()?;
    let mut budget = 65_536;
    for (i, ab) in spans.iter().enumerate() {
        for cd in spans.iter().skip(i + 2) {
            ensure!(
                ab.separated(*cd, &mut budget),
                "Resized sweep centerline intersects itself or separation cannot be verified"
            );
        }
    }
    Ok(())
}

// A single user length can feed several native distances in the same sweep.
// Compare exact COM identities: dependents are neither ordered nor confined
// to dimension parameters. A reader outside this path must veto the write.
const LENGTH_RULE: &str = "Each sweep leg needs an independent IAM dimension without readers or a verified direct user length";

fn selection(edited: bool, selected: bool) -> Result<()> {
    ensure!(
        selected == edited,
        "Shared sweep length requires selecting every dependent line and radius"
    );
    Ok(())
}
fn unchanged(user: &str, expression: Option<&str>, current: f64, target: f64) -> Result<()> {
    if let Some(raw) = expression {
        linked::check_affine_length(raw, user, current, target)
    } else {
        ensure!(
            (current - target).abs() < EPS,
            "Unselected sweep user length would change"
        );
        Ok(())
    }
}

fn measured_mm(p: &Obj) -> Result<f64> {
    let value = p.number("Value")? * 10.;
    ensure!(
        (p.number("ModelValue")? * 10. - value).abs() < EPS,
        "Sweep formula requires matching nominal and model values"
    );
    Ok(value)
}

// A three-point radius recovered from a solved arc can be a few ulps off.
// Keep this measured value for validation only. Never write it as a literal.
fn reviewed_target(measured: f64, edit: Option<&SegmentSize>, arc: bool) -> Result<f64> {
    let Some(spec) = edit else {
        return Ok(measured);
    };
    let value = if arc { spec.radius_mm } else { spec.length_mm }.context("Missing sweep size")?;
    ensure!(
        value > 0. && (value - measured).abs() < EPS,
        "Sweep dimension disagrees with requested value"
    );
    Ok(value)
}

fn length(x: &Ctx<'_>, d: &Obj) -> Result<Obj> {
    let p = d.obj("Parameter")?;
    let name = p.text("Name")?;
    ensure!(
        p.int("Type")? == 50348544
            && p.int("ParameterType")? == 11521
            && x.c.obj("Parameters")?.item(name.as_str())?.same(&p)?
            && p.obj("Dependents")?.int("Count")? == 0,
        "{LENGTH_RULE}"
    );
    if p.obj("DrivenBy")?.int("Count")? > 0 {
        return Ok(p);
    }
    let units = p.text("Units")?;
    let scale = f64::try_from(&x.d.obj("UnitsOfMeasure")?.call(
        "ConvertUnits",
        vec![1.0.into(), units.as_str().into(), "mm".into()],
    )?)?;
    ensure!(
        scale.is_finite()
            && scale > 0.
            && live::sweep_literal(
                &p.text("Expression")?,
                Some(scale),
                p.number("Value")? * 10.
            ),
        "Sweep dimension must be a literal length"
    );
    Ok(p)
}

// Inspection collects the native references for a deferred write. A guided
// sweep must validate both chains and their combined history before touching
// either sketch.
pub(in crate::modeling::volumes::machining::native::edit::route::native) fn prepare(
    x: &Ctx<'_>,
    f: &Obj,
    path: &Obj,
    (legs, edits): (&[Leg], &[SegmentSize]),
    guard: &mut Value,
) -> Result<Option<impl FnOnce() -> Result<()> + use<>>> {
    let n = legs.len() as i32;
    ensure!(
        (1..=128).contains(&n) && path.int("Count")? == n,
        "Invalid polyline length"
    );
    let first = path.item(1)?.obj("SketchEntity")?;
    let arcs = legs.iter().filter(|l| l.source.assembly_arc()).count() as i32;
    let bends = arcs > 0;
    if !legs[0].source.assembly_line() || axis_constraint(&first, bends, None)?.is_none() {
        // The ordinary free-point handler checks ALL lines and points,
        // rejecting a partially constrained path before moving anything.
        return Ok(None);
    }
    let s = first.obj("Parent")?;
    let mut dimensions = distances(&s, n, arcs)?;
    let k = (dimensions.angles.len() + dimensions.radial.len()) as i32;
    let name = legs[0].source.planar()?;
    check_sketch(&s, &f.obj("Profile")?.obj("Parent")?, f, name)?;
    ensure!(
        s.text("Name")? == name
            && !s.flag("HasReferenceComponent")?
            && s.int("HealthStatus")? == 11778
            && s.int("ConstraintStatus")? == 51713
            && s.obj("SketchLines")?.int("Count")? == n - arcs
            && s.obj("SketchArcs")?.int("Count")? == arcs
            && s.obj("SketchPoints")?.int("Count")? == n + arcs + 1
            && s.obj("GeometricConstraints")?.int("Count")? == 3 * n + 2 * arcs + 1 - k,
        "Expected one dedicated, fully constrained IAM polyline"
    );
    let mut centers = Vec::new();
    let mut arc_positions = BTreeMap::new();
    let mut turns = BTreeMap::<usize, turn::Turn>::new();
    let mut vertices: Vec<Vertex> = Vec::new();
    let mut parameters = Vec::new();
    let mut drives = drivers::Network::default();
    let mut dims = Vec::new();
    let mut segments = Vec::new();
    let targets = edits
        .iter()
        .map(|e| (e.segment, e))
        .collect::<BTreeMap<_, _>>();
    for (i, leg) in legs.iter().enumerate() {
        let at = i as i32 + 1;
        let node = path.item(at)?;
        let entity = node.obj("SketchEntity")?;
        ensure!(
            leg.source.planar()? == name
                && entity.obj("Parent")?.same(&s)?
                && leg.source.entity(x.c)?.same(&entity)?
                && !entity.flag("Reference")?
                && !entity.flag("Construction")?,
            "Every curve must belong to the selected IAM sketch"
        );
        let reversed = node.flag("OpposedToSketchEntity")?;
        let mut a = entity.obj("StartSketchPoint")?;
        let mut b = entity.obj("EndSketchPoint")?;
        if reversed {
            std::mem::swap(&mut a, &mut b);
        }
        if let Some(last) = vertices.last_mut() {
            ensure!(
                last.point.same(&a)? && distance(last.position, leg.from_mm) < EPS,
                "Adjacent legs must share a single native point"
            );
            last.owners.push(entity.clone());
        } else {
            vertices.push(Vertex::new(x, a, &entity, leg.from_mm, false)?);
        }
        vertices.push(Vertex::new(x, b, &entity, leg.to_mm, false)?);
        let spec = targets.get(&at).copied();
        let (dim, target, mut segment) = if leg.source.assembly_arc() {
            let (dim, radius, mut row, mut center, turn) = bend::inspect(
                x,
                path,
                legs,
                i,
                &entity,
                &mut dimensions,
                spec.and_then(|e| e.angle_deg),
            )?;
            if let Some(turn) = turn {
                // All three point incidences must be present on this exact
                // dimension. A shared tangent vertex can belong to two turns.
                if let Some(d) = &turn.radial {
                    for v in &mut vertices[i..=i + 1] {
                        v.alignments.push(d.clone());
                    }
                    center.alignments.push(d.clone());
                }
                turns.insert(i, turn);
            }
            arc_positions.insert(i, xy_mm(&center.target)?);
            // The shared radial alignment fixes the *incoming* quarter
            // bend. The outgoing bend may have its own central angle.
            if legs[i - 1].source.assembly_arc() && !turns.contains_key(&(i - 1)) {
                row["joint_alignment"] = joint::inspect(
                    centers.last_mut().context("Missing preceding bend")?,
                    &mut vertices[i],
                    &mut center,
                )?;
            }
            centers.push(center);
            dims.push(None);
            ensure!(
                (entity.number("Radius")? - dim.obj("Parameter")?.number("Value")?).abs() * 10.
                    < EPS,
                "Native radius disagrees with driving dimension"
            );
            (dim, radius, row)
        } else {
            let direction = axis_constraint(&entity, bends, Some(&mut dimensions.angle_links))?;
            let start = &vertices[i];
            let end = &vertices[i + 1];
            let a = &start.point;
            let b = &end.point;
            let d = dimensions
                .spans
                .remove(&edge(key(a)?, key(b)?)?)
                .context("No driving distance for these endpoints")?;
            ensure!(
                (d.a.same(a)? && d.b.same(b)?) || (d.a.same(b)? && d.b.same(a)?),
                "Distance endpoint identity mismatch"
            );
            let old = [xy_mm(&a.obj("Geometry")?)?, xy_mm(&b.obj("Geometry")?)?];
            let next = [xy_mm(&start.target)?, xy_mm(&end.target)?];
            let mm = d.native.obj("Parameter")?.number("Value")? * 10.;
            let kind = d.native.int("Orientation")?;
            let row = if i > 0 && turns.contains_key(&(i - 1)) {
                ensure!(
                    direction.is_none() && kind == 19203,
                    "Expected an aligned exit length without an axis constraint"
                );
                turn::aligned(old, next, mm, leg.length_mm)?;
                json!({"line_key":key(&entity)?,"orientation":"aligned"})
            } else {
                let direction = direction.context("Missing horizontal or vertical constraint")?;
                let (index, orientation) = axis(direction.int("Type")?, kind)?;
                signed_leg(index, old, next, mm, leg.length_mm)?;
                json!({"line_key":key(&entity)?,"axis_key":key(&direction)?,"orientation":orientation})
            };
            dims.push(Some(d.native.clone()));
            (d.native, leg.length_mm, row)
        };
        let p = length(x, &dim)?;
        // Angle-only edits must leave the radius and all its readers untouched.
        let size = spec.filter(|e| e.radius_mm.is_some() || e.length_mm.is_some());
        let edited = size.is_some();
        let target = reviewed_target(target, size, leg.source.assembly_arc())?;
        ensure!(
            edited || (p.number("Value")? * 10. - target).abs() < EPS,
            "Unselected sweep dimension would change"
        );
        segment["dimension_key"] = json!(key(&dim)?);
        segment["parameter_key"] = json!(key(&p)?);
        segment["parameter"] = json!(p.text("Name")?);
        segment["units"] = json!(p.text("Units")?);
        segment["reversed"] = json!(reversed);
        segment["edited"] = json!(edited);
        let by = p.obj("DrivenBy")?;
        let direct = by.int("Count")? == 0;
        if !direct {
            drives.add(x, &p, &by, edited, target, &mut segment)?;
        }
        segments.push(segment);
        parameters.push((p, target, edited && direct));
    }
    ensure!(
        dimensions.spans.is_empty()
            && dimensions.radii.is_empty()
            && dimensions.angles.is_empty()
            && dimensions.radial.is_empty()
            && dimensions.angle_links.is_empty(),
        "Unexpected sweep dimensions"
    );
    for center in &mut centers {
        center.check(None)?;
        // Arc centers have a center incidence, not an AttachedEntity.
        ensure!(
            center.ground.is_none() && center.point.obj("AttachedEntities")?.int("Count")? == 0,
            "Shared or fixed sweep arc center"
        );
    }
    let solution = drives.prepare()?;
    let mut keys = Vec::new();
    let mut points = Vec::new();
    for (i, v) in vertices.iter_mut().enumerate() {
        let incident = &dims[i.saturating_sub(1)..(i + 1).min(dims.len())];
        let row = v.check_distances(incident.iter().flatten().collect())?;
        ensure!(
            v.ground.is_some() == (i == 0)
                && v.point.obj("AttachedEntities")?.int("Count")? as usize == incident.len(),
            "Only the oriented start may be grounded. No shared attachments"
        );
        keys.push(row["key"].clone());
        points.push(xy_mm(&v.target)?);
    }
    simple(&points, &arc_positions)?;
    ensure!(vertices[0].reached()?, "Grounded start would move");
    let ground = vertices[0]
        .ground
        .as_ref()
        .context("Missing ground")?
        .interface(Dispatch::GroundConstraint)?;
    let mode = if n == 1 {
        "driving_rail"
    } else if bends {
        "driving_bend"
    } else {
        "driving_chain"
    };
    *guard = json!({"mode":mode,"scope":live::user_length_scope(x.c)?,
        "sketch_key":key(&s)?,"ground_key":key(&ground)?,"vertex_keys":keys,"segments":segments});
    Ok(Some(move || {
        for (p, mm, edited) in &parameters {
            if *edited {
                p.set("Expression", format!("{mm} mm").as_str())?;
            }
        }
        drives.write(&solution)?;
        for t in turns.values().filter(|t| t.edited) {
            t.parameter
                .set("Expression", format!("{} deg", t.degrees).as_str())?;
        }
        s.call("Solve", vec![])?;
        for t in turns.values() {
            ensure!(
                (t.parameter.number("Value")?.to_degrees() - t.degrees).abs() < EPS
                    && (t.parameter.number("ModelValue")?.to_degrees() - t.degrees).abs() < EPS,
                "Unexpected two-line angle after solving sweep"
            );
        }
        drives.verify(&solution)?;
        for (p, mm, _) in &parameters {
            ensure!(
                (p.number("Value")? * 10. - mm).abs() < EPS,
                "Unexpected length after solving sweep"
            );
        }
        for v in vertices.into_iter().chain(centers) {
            ensure!(v.reached()?, "Solver moved the reviewed joint");
        }
        Ok(())
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn formula_goal(user: &str, a: (&str, f64), b: (&str, f64)) -> Result<f64> {
        linked::sweep_goals(user, [(Some(a.0), a.1), (Some(b.0), b.1)])
    }
    fn independent_goal(
        user: &str,
        expression: &str,
        target: f64,
        edited: bool,
        current: f64,
    ) -> Result<f64> {
        if edited {
            linked::sweep_goals(user, [(Some(expression), target)])
        } else {
            unchanged(user, Some(expression), current, target)?;
            Ok(current)
        }
    }
    #[test]
    fn affine_goals_accept_only_roundoff_on_the_input_and_both_outputs() -> Result<()> {
        let (a, b) = ("U + 0.2 mm", "U * 3 ul");
        let x = linked::affine_length(a, "U", 0.3)?;
        let y = linked::affine_length(b, "U", 0.3)?;
        assert_ne!(x, y);
        let ab = formula_goal("U", (a, 0.3), (b, 0.3))?;
        assert_eq!(ab, formula_goal("U", (b, 0.3), (a, 0.3))?);
        assert!(linked::sweep_goals("U", [(None, x), (None, y)]).is_err());
        assert!(formula_goal("U", (a, 0.3), (b, 0.3 + 1e-10)).is_err());
        let offset = ("U - 0.099 mm", 0.001);
        // No common root within output roundoff for two sensitive subtractions.
        assert!(formula_goal("U", offset, ("U - 0.098 mm", 0.002 + f64::EPSILON)).is_err());
        Ok(())
    }

    #[test]
    fn offset_cancellation_uses_the_more_accurate_root_in_either_order() -> Result<()> {
        let a = ("D + 7.92 mm", 8.04);
        let b = ("D * 100 ul", 12.);
        assert_eq!(formula_goal("D", a, b)?, 0.12);
        assert_eq!(formula_goal("D", b, a)?, 0.12);
        assert!(formula_goal("D", a, (b.0, 12. + 1e-10)).is_err());
        Ok(())
    }

    #[test]
    fn independent_formula_goals_allow_single_and_double_edits_in_both_directions() -> Result<()> {
        for selected in [[true, false], [false, true], [true, true]] {
            let mut solved = [4., 4.];
            for (i, (user, expression, goal, expected)) in [
                ("DepthRail", "DepthRail + 4 mm", 10., 6.),
                ("ExitRail", "ExitRail * 2 ul", 14., 7.),
            ]
            .into_iter()
            .enumerate()
            {
                let target = if selected[i] { goal } else { 8. };
                solved[i] = independent_goal(user, expression, target, selected[i], 4.)?;
                assert_eq!(solved[i], if selected[i] { expected } else { 4. });
                assert_eq!(
                    independent_goal(user, expression, 8., selected[i], solved[i])?,
                    4.
                );
            }
        }
        Ok(())
    }

    #[test]
    fn independent_formula_preserves_the_unselected_literal_and_rejects_other_inputs() -> Result<()>
    {
        let expression = "U + 0.2 mm";
        assert_eq!(independent_goal("U", expression, 0.3, false, 0.1)?, 0.1);
        assert!(independent_goal("U", expression, 0.31, false, 0.1).is_err());
        assert!(independent_goal("U", expression, 0.2, true, 0.1).is_err());
        let squared = "U * U / 1 mm";
        let root = independent_goal("U", squared, 10., true, 4.)?;
        assert!((root - 10_f64.sqrt()).abs() < 1e-12);
        assert_eq!(independent_goal("U", squared, 16., false, 4.)?, 4.);
        assert!(independent_goal("U", squared, 10., false, 4.).is_err());
        for wrong in [
            "V + 4 mm",
            "U + V",
            "U / 0 ul",
            "U",
            "U * U / 0 mm",
            "U * U / 1 ul",
            "U * U / U",
        ] {
            assert!(
                independent_goal("U", wrong, 10., true, 4.).is_err(),
                "{wrong}"
            );
        }
        Ok(())
    }

    #[test]
    fn shared_length_solves_entry_radius_exit_and_direct_references_in_any_order() -> Result<()> {
        for (mm, a, r, b) in [(4., 6., 2., 6.), (6., 8., 3., 9.)] {
            let mut goals = [
                (Some("Rail + 2 mm"), a),
                (Some("Rail / 2 ul"), r),
                (Some("Rail * 1.5 ul"), b),
                (None, mm),
            ];
            for _ in 0..4 {
                assert_eq!(linked::sweep_goals("Rail", goals)?, mm);
                assert_eq!(linked::sweep_goals("Rail", goals[..3].iter().copied())?, mm);
                let mut conflict = goals;
                conflict[0].1 += 1e-9;
                assert!(linked::sweep_goals("Rail", conflict).is_err());
                goals.rotate_left(1);
            }
        }
        Ok(())
    }

    #[test]
    fn all_readers_must_agree_including_repeats_and_nearly_equal_literals() -> Result<()> {
        let a = (Some("U + 1 mm"), 7.);
        let b = (Some("U+1 mm"), 7.);
        assert_eq!(linked::sweep_goals("U", [a, b])?, 6.);
        assert_eq!(linked::sweep_goals("U", [a; 128])?, 6.);
        assert!(linked::sweep_goals("U", [a; 129]).is_err());
        assert!(linked::sweep_goals("U", []).is_err());
        assert!(linked::sweep_goals("U", [a, (b.0, 7. + 1e-15)]).is_err());
        assert!(linked::sweep_goals("U", [a, (None, 6.), (None, 6. + 1e-15)]).is_err());
        assert!(linked::sweep_goals("U", [a, (Some("U * 0.001 ul"), 0.0060000001)]).is_err());
        assert!(linked::sweep_goals("U", [a, (None, f64::NAN)]).is_err());
        Ok(())
    }

    #[test]
    fn exact_request_survives_a_rounded_arc_reconstruction() {
        let req = SegmentSize {
            segment: 2,
            radius_mm: Some(3.),
            angle_deg: None,
            length_mm: None,
        };
        let measured = 2.999999999999996;
        let target = reviewed_target(measured, Some(&req), true).unwrap();
        assert_eq!(format!("{target} mm"), "3 mm");
        assert_eq!(reviewed_target(measured, None, true).unwrap(), measured);
        assert!(reviewed_target(3.01, Some(&req), true).is_err());
        assert!(reviewed_target(3., Some(&req), false).is_err());
        assert!(linked::sweep_goals("U", [(None, 8.), (None, 8. + EPS / 2.)]).is_err());
        unchanged("U", None, 8., 8. + EPS / 2.).unwrap();
    }

    #[test]
    fn a_shared_driver_cannot_move_unselected_legs() {
        for selected in [true, false] {
            selection(selected, selected).unwrap();
            assert!(selection(selected, !selected).is_err());
            for v in [8.01, f64::NAN] {
                assert!(unchanged("U", None, 8., v).is_err());
                assert!(linked::sweep_goals("U", [(None, 8.), (None, v)]).is_err());
            }
        }
    }
    #[test]
    fn distances_match_unordered_endpoints_but_reject_a_loop() {
        assert_eq!(
            edge("b".into(), "a".into()).unwrap(),
            edge("a".into(), "b".into()).unwrap()
        );
        assert!(edge("a".into(), "a".into()).is_err());
    }

    #[test]
    fn translated_and_reversed_legs_keep_the_same_signed_direction() {
        for axis in 0..2 {
            for sign in [-1., 1.] {
                let mut old = [[4., 7.]; 2];
                old[1][axis] += sign * 8.;
                let mut next = [[10., -9.]; 2];
                next[1][axis] += sign * 12.;
                assert!(signed_leg(axis, old, next, 8., 12.).is_ok());
                assert!(signed_leg(axis, next, old, 12., 8.).is_ok());
                let mut bad = next;
                bad[1][axis] -= sign * 24.;
                assert!(signed_leg(axis, old, bad, 8., 12.).is_err());
                bad = next;
                bad[1][1 - axis] -= 1.;
                assert!(signed_leg(axis, old, bad, 8., 12.).is_err());
            }
        }
    }

    #[test]
    fn orthogonal_route_cannot_cross_or_touch_a_previous_leg() {
        let mut path = vec![[0., 0.], [8., 0.], [8., 8.], [3., 8.]];
        assert!(simple(&path, &BTreeMap::new()).is_ok());
        path.push([3., 1.]);
        assert!(simple(&path, &BTreeMap::new()).is_ok());
        for end in [[3., 0.], [3., -3.]] {
            path[4] = end;
            assert!(simple(&path, &BTreeMap::new()).is_err());
            path.reverse();
            assert!(simple(&path, &BTreeMap::new()).is_err());
            path.reverse();
        }
    }
}
