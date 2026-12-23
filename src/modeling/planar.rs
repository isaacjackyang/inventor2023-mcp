use super::*;
mod endpoint;
mod labels;
use check::{Symbols, angle, coord, distinct, index, label};
pub use endpoint::*;
use inspect::xy;
pub use labels::*;
request!(SketchEdit {
    sketch: String,
    edit: PlanarChange
});
choices!(End { Start, End });
choices!(LineMode {
    Trim,
    Extend,
    Split
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum PlanarChange {
    /// Move the original endpoint to an on-curve point, distance or boundary crossing. Preserve original constraints.
    AdjustEndpoint(EndpointEdit),
    /// Remove the span containing pick_mm. Keep the original as a dimensioned construction driver.
    TrimSpan(TrimSpan),
    /// Trim or split an isolated arc, ellipse or spline by arc length. Spline results are fixed NURBS. keep uses 1-based piece indices.
    SliceCurve {
        entity: EntityRef,
        cuts: Vec<f64>,
        keep: Option<Vec<i32>>,
    },
    /// Add horizontal/vertical relations to axis-aligned lines and optional driven reference dimensions.
    AutoConstrain {
        entities: Vec<EntityRef>,
        tolerance_mm: f64,
        dimensions: Option<bool>,
    },
    Move {
        entities: Vec<EntityRef>,
        delta_mm: P2,
        copy: Option<bool>,
    },
    Rotate {
        entities: Vec<EntityRef>,
        center: P2,
        angle_deg: f64,
        copy: Option<bool>,
    },
    Grid {
        entities: Vec<EntityRef>,
        columns: u32,
        rows: u32,
        step_mm: P2,
    },
    Polar {
        entities: Vec<EntityRef>,
        center: P2,
        count: u32,
        step_deg: f64,
    },
    Offset {
        entities: Vec<EntityRef>,
        through: P2,
        connected: Option<bool>,
        constrain: Option<bool>,
    },
    /// Independent copies of lines, circles and arcs.
    Mirror {
        entities: Vec<EntityRef>,
        start: P2,
        end: P2,
    },
    /// Independent copies of lines, circles and arcs.
    ScaleCopy {
        entities: Vec<EntityRef>,
        center: P2,
        factor: f64,
    },
    Block {
        entities: Vec<EntityRef>,
        name: String,
        origin: P2,
    },
    InsertBlock {
        name: String,
        at: P2,
    },
    Fillet {
        first: EntityRef,
        second: EntityRef,
        radius_mm: f64,
        on_first: P2,
        on_second: P2,
    },
    /// Change a circular arc at an on-circle point. Split moves the selected free end to the join.
    Arc {
        arc: i32,
        mode: LineMode,
        end: End,
        at: P2,
    },
    /// Replace an unconstrained circle with a selected arc.
    OpenCircle {
        circle: i32,
        start_deg: f64,
        sweep_deg: f64,
    },
    /// Target must lie on the infinite line. Split moves the selected free end to the join.
    Line {
        line: i32,
        mode: LineMode,
        end: End,
        at: P2,
    },
    /// Rebuild two unconstrained lines with a shared corner.
    Chamfer {
        first: i32,
        second: i32,
        first_mm: f64,
        second_mm: f64,
    },
    /// Merge all uniquely matched free endpoints. Use sketch_gaps to confirm the expected pair count.
    CloseGaps {
        max_gap_mm: f64,
        expected_pairs: usize,
    },
    CloseGap {
        first_point: i32,
        second_point: i32,
        max_gap_mm: f64,
    },
    Ground {
        entities: Vec<EntityRef>,
    },
    Calibrate {
        image: i32,
        measured_mm: f64,
        actual_mm: f64,
    },
}
fn sub(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}
fn along(a: P2, b: P2, f: f64) -> P2 {
    [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f]
}
fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn dist(a: P2, b: P2) -> f64 {
    let v = sub(a, b);
    dot(v, v).sqrt()
}
fn mirror(p: P2, a: P2, b: P2) -> P2 {
    let v = sub(b, a);
    let projection = along(a, b, dot(sub(p, a), v) / dot(v, v));
    along(p, projection, 2.)
}
fn line_change(a: P2, b: P2, target: P2, end: End, mode: LineMode) -> Result<()> {
    distinct(a, b)?;
    distinct(a, target)?;
    distinct(b, target)?;
    let v = sub(b, a);
    let t = dot(sub(target, a), v) / dot(v, v);
    ensure!(dist(along(a, b, t), target) < 1e-6, "Target off line");
    ensure!(
        match mode {
            LineMode::Trim | LineMode::Split => t > 0. && t < 1.,
            LineMode::Extend =>
                if end == End::Start {
                    t < 0.
                } else {
                    t > 1.
                },
        },
        "Target outside allowed interval"
    );
    Ok(())
}
fn bevel(l: [P2; 2], r: [P2; 2], d: f64, e: f64) -> Result<[P2; 4]> {
    for i in 0..2 {
        for j in 0..2 {
            let o = l[i];
            if dist(o, r[j]) > 1e-6 {
                continue;
            }
            let a = l[1 - i];
            let b = r[1 - j];
            ensure!(dist(o, a) > d && dist(o, b) > e, "Chamfer exceeds line");
            let u = sub(a, o);
            let v = sub(b, o);
            ensure!((u[0] * v[1] - u[1] * v[0]).abs() > 1e-8, "Parallel lines");
            return Ok([
                a,
                along(o, a, d / dist(o, a)),
                along(o, b, e / dist(o, b)),
                b,
            ]);
        }
    }
    bail!("Lines do not meet")
}
pub(super) fn selection(v: &[EntityRef]) -> Result<usize> {
    ensure!((1..=256).contains(&v.len()), "Select 1-256 entities");
    let mut seen = HashSet::new();
    for r in v {
        index(r.index)?;
        ensure!(
            seen.insert((r.kind.collection(), r.index)),
            "Duplicate selection"
        );
    }
    Ok(v.len())
}
impl SketchEdit {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        s.needs("sketch", &self.sketch)?;
        use PlanarChange::*;
        s.budget += match &self.edit {
            AdjustEndpoint(p) => p.check()?,
            TrimSpan(p) => p.check()?,
            SliceCurve {
                entity,
                cuts: v,
                keep,
            } => cuts::check_slice(entity, v, keep)?,
            Move {
                entities, delta_mm, ..
            } => {
                distinct([0., 0.], *delta_mm)?;
                selection(entities)?
            }
            Rotate {
                entities,
                center,
                angle_deg,
                ..
            } => {
                coord(*center)?;
                angle(*angle_deg)?;
                selection(entities)?
            }
            Grid {
                entities,
                columns,
                rows,
                step_mm,
            } => {
                coord(*step_mm)?;
                ensure!(
                    (1..=256).contains(rows) && (1..=256).contains(columns) && rows * columns > 1,
                    "Check grid size"
                );
                if *columns > 1 {
                    positive(step_mm[0].abs())?;
                }
                if *rows > 1 {
                    positive(step_mm[1].abs())?;
                }
                selection(entities)? * (*rows as usize) * (*columns as usize)
            }
            Polar {
                entities,
                center,
                count,
                step_deg,
            } => {
                coord(*center)?;
                angle(*step_deg)?;
                ensure!(
                    (2..=512).contains(count) && step_deg.abs() * f64::from(count - 1) < 360.,
                    "Overlapping polar instances"
                );
                selection(entities)? * (*count as usize)
            }
            Offset {
                entities,
                through,
                connected,
                ..
            } => {
                coord(*through)?;
                ensure!(
                    !connected.unwrap_or(false) || entities.len() == 1,
                    "Connected offset takes one seed"
                );
                selection(entities)?
            }
            Mirror { entities, .. } | ScaleCopy { entities, .. } => {
                if let Mirror { start, end, .. } = &self.edit {
                    distinct(*start, *end)?;
                }
                if let ScaleCopy { center, factor, .. } = &self.edit {
                    coord(*center)?;
                    positive(*factor)?;
                }
                ensure!(
                    entities
                        .iter()
                        .all(|e| matches!(e.kind, Element::Line | Element::Circle | Element::Arc)),
                    "Use lines, arcs or circles"
                );
                selection(entities)?
            }
            Block {
                entities,
                name,
                origin,
            } => {
                label(name)?;
                coord(*origin)?;
                selection(entities)?
            }
            InsertBlock { name, at } => {
                label(name)?;
                coord(*at)?;
                1
            }
            AutoConstrain {
                entities,
                tolerance_mm,
                ..
            } => {
                ensure!(
                    *tolerance_mm > 0. && *tolerance_mm <= 1.,
                    "Specify a tolerance in (0,1] mm"
                );
                ensure!(
                    entities
                        .iter()
                        .all(|r| matches!(r.kind, Element::Line | Element::Circle)),
                    "Use lines and circles"
                );
                selection(entities)?
            }
            Ground { entities } => selection(entities)?,
            Fillet {
                first,
                second,
                radius_mm,
                on_first,
                on_second,
            } => {
                index(first.index)?;
                index(second.index)?;
                ensure!(
                    first.kind != second.kind || first.index != second.index,
                    "Use two entities"
                );
                positive(*radius_mm)?;
                distinct(*on_first, *on_second)?;
                1
            }
            OpenCircle {
                circle,
                start_deg,
                sweep_deg,
            } => {
                index(*circle)?;
                ensure!(
                    start_deg.abs() <= 360. && sweep_deg.abs() > 1e-6 && sweep_deg.abs() < 360.,
                    "Invalid circle arc angles"
                );
                1
            }
            Arc { arc: line, at, .. } | Line { line, at, .. } => {
                index(*line)?;
                coord(*at)?;
                2
            }
            Chamfer {
                first,
                second,
                first_mm,
                second_mm,
            } => {
                check::indices(&[*first, *second])?;
                positive(*first_mm)?;
                positive(*second_mm)?;
                3
            }
            CloseGaps {
                max_gap_mm,
                expected_pairs,
            } => {
                ensure!(
                    *max_gap_mm > 0. && *max_gap_mm <= 10.,
                    "Gap tolerance must be in (0, 10] mm"
                );
                ensure!(
                    (1..=256).contains(expected_pairs),
                    "Use 1-256 unambiguous pairs"
                );
                *expected_pairs
            }
            CloseGap {
                first_point,
                second_point,
                max_gap_mm,
            } => {
                check::indices(&[*first_point, *second_point])?;
                ensure!(
                    *max_gap_mm > 0. && *max_gap_mm <= 10.,
                    "Gap tolerance must be in (0, 10] mm"
                );
                1
            }
            Calibrate {
                image,
                measured_mm,
                actual_mm,
            } => {
                index(*image)?;
                positive(*measured_mm)?;
                positive(*actual_mm)?;
                1
            }
        };
        Ok(())
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let s = x.sketch(&self.sketch)?;
        let get = |r: &EntityRef| s.obj(r.kind.collection())?.item(r.index);
        let selected = |v: &[EntityRef]| -> Result<Obj> {
            let items = x.collection()?;
            for r in v {
                items.call("Add", vec![get(r)?.as_arg()])?;
            }
            Ok(items)
        };
        let p = |v: P2| -> Result<V> {
            coord(v)?;
            Ok(x.p2(v)?.as_arg())
        };
        let shift = |items: &Obj, delta: P2, copy: bool| -> Result<()> {
            let v = x.a.obj("TransientGeometry")?.make(
                "CreateVector2d",
                vec![(delta[0] / 10.).into(), (delta[1] / 10.).into()],
            )?;
            s.call(
                "MoveSketchObjects",
                vec![items.as_arg(), v.as_arg(), copy.into(), false.into()],
            )?;
            Ok(())
        };
        let rotate = |items: &Obj, center: P2, t: f64, copy: bool| -> Result<()> {
            s.call(
                "RotateSketchObjects",
                vec![
                    items.as_arg(),
                    p(center)?,
                    t.to_radians().into(),
                    copy.into(),
                    false.into(),
                ],
            )?;
            Ok(())
        };
        let ends = |line: &Obj| -> Result<[P2; 2]> {
            Ok([
                xy(&line.obj("StartSketchPoint")?)?,
                xy(&line.obj("EndSketchPoint")?)?,
            ])
        };
        let lines = s.obj("SketchLines")?;
        let points = s.obj("SketchPoints")?;
        let replace = |old: &[Obj], vertices: &[P2]| -> Result<()> {
            for o in old {
                ensure!(
                    !o.flag("Reference")?
                        && !o.flag("Construction")?
                        && o.obj("Constraints")?.int("Count")? == 0,
                    "Only unconstrained non-reference model lines can be rebuilt"
                );
            }
            for o in old {
                o.call("Delete", vec![])?;
            }
            let mut prev = p(vertices[0])?;
            for &v in &vertices[1..] {
                let line = lines.make("AddByTwoPoints", vec![prev, p(v)?])?;
                prev = line.obj("EndSketchPoint")?.as_arg();
            }
            Ok(())
        };
        use PlanarChange::*;
        let mut merged = None;
        let mut sliced = None;
        match &self.edit {
            AdjustEndpoint(edit) => return edit.run(x, &s),
            TrimSpan(edit) => return edit.run(x, &s),
            SliceCurve {
                entity,
                cuts: v,
                keep,
            } => sliced = Some(cuts::slice(x, &s, entity, v, keep)?),
            CloseGaps {
                max_gap_mm,
                expected_pairs,
            } => {
                merged = Some(merge_open_points(&s, *max_gap_mm, *expected_pairs)?);
            }
            Move {
                entities,
                delta_mm,
                copy,
            } => shift(&selected(entities)?, *delta_mm, copy.unwrap_or(false))?,
            Rotate {
                entities,
                center,
                angle_deg,
                copy,
            } => rotate(
                &selected(entities)?,
                *center,
                *angle_deg,
                copy.unwrap_or(false),
            )?,
            Grid {
                entities,
                columns,
                rows,
                step_mm,
            } => {
                let sel = selected(entities)?;
                for row in 0..*rows {
                    for col in 0..*columns {
                        if row + col != 0 {
                            shift(
                                &sel,
                                [f64::from(col) * step_mm[0], f64::from(row) * step_mm[1]],
                                true,
                            )?;
                        }
                    }
                }
            }
            Polar {
                entities,
                center,
                count,
                step_deg,
            } => {
                let sel = selected(entities)?;
                for i in 1..*count {
                    rotate(&sel, *center, step_deg * f64::from(i), true)?;
                }
            }
            Offset {
                entities,
                through,
                connected,
                constrain,
            } => {
                s.call(
                    "OffsetSketchEntitiesUsingPoint",
                    vec![
                        selected(entities)?.as_arg(),
                        p(*through)?,
                        connected.unwrap_or(false).into(),
                        constrain.unwrap_or(true).into(),
                    ],
                )?;
            }
            Mirror { entities, .. } | ScaleCopy { entities, .. } => {
                let transform = |v: P2| match &self.edit {
                    Mirror { start, end, .. } => mirror(v, *start, *end),
                    ScaleCopy { center, factor, .. } => along(*center, v, *factor),
                    _ => unreachable!(),
                };
                let mut vertices = std::collections::HashMap::new();
                let mut vertex = |v: P2| -> Result<V> {
                    let at = transform(v);
                    let key = at.map(|a| (a * 1e8).round() as i64);
                    if let Some(o) = vertices.get(&key) {
                        return Ok(Obj::as_arg(o));
                    }
                    let o = points.make("Add", vec![p(at)?, false.into()])?;
                    vertices.insert(key, o.clone());
                    Ok(o.as_arg())
                };
                for r in entities {
                    let o = get(r)?;
                    let copy = match r.kind {
                        Element::Line => {
                            let [a, b] = ends(&o)?;
                            lines.make("AddByTwoPoints", vec![vertex(a)?, vertex(b)?])?
                        }
                        Element::Circle => {
                            let center = xy(&o.obj("CenterSketchPoint")?)?;
                            let factor = if let ScaleCopy { factor, .. } = &self.edit {
                                *factor
                            } else {
                                1.
                            };
                            s.obj("SketchCircles")?.make(
                                "AddByCenterRadius",
                                vec![p(transform(center))?, (o.number("Radius")? * factor).into()],
                            )?
                        }
                        Element::Arc => {
                            let [a, b] = ends(&o)?;
                            let mid = cuts::midpoint(&o.obj("Geometry")?)?;
                            s.obj("SketchArcs")?.make(
                                "AddByThreePoints",
                                vec![vertex(a)?, p(transform(mid))?, vertex(b)?],
                            )?
                        }
                        _ => bail!("Invalid copy"),
                    };
                    if o.flag("Construction")? {
                        copy.set("Construction", true)?;
                    }
                }
            }
            Block {
                entities,
                name,
                origin,
            } => {
                s.obj("SketchBlocks")?.call(
                    "Add",
                    vec![
                        selected(entities)?.as_arg(),
                        name.as_str().into(),
                        p(*origin)?,
                    ],
                )?;
            }
            InsertBlock { name, at } => {
                let b = x.c.obj("SketchBlockDefinitions")?.item(name.as_str())?;
                s.obj("SketchBlocks")?
                    .call("AddByDefinition", vec![b.as_arg(), p(*at)?])?;
            }
            Fillet {
                first,
                second,
                radius_mm,
                on_first,
                on_second,
            } => {
                s.obj("SketchArcs")?.call(
                    "AddByFillet",
                    vec![
                        get(first)?.as_arg(),
                        get(second)?.as_arg(),
                        (radius_mm / 10.).into(),
                        p(*on_first)?,
                        p(*on_second)?,
                    ],
                )?;
            }
            Arc { arc, mode, end, at } => {
                return EndpointEdit::at(Element::Arc, *arc, *mode, *end, *at).run(x, &s);
            }
            OpenCircle {
                circle,
                start_deg,
                sweep_deg,
            } => {
                let c = s.obj("SketchCircles")?.item(*circle)?;
                free_curve(&c, false)?;
                let center = xy(&c.obj("CenterSketchPoint")?)?;
                let radius = c.number("Radius")? * 10.;
                let at = |deg: f64| {
                    let (y, x) = deg.to_radians().sin_cos();
                    [center[0] + radius * x, center[1] + radius * y]
                };
                c.call("Delete", vec![])?;
                s.obj("SketchArcs")?.call(
                    "AddByCenterStartEndPoint",
                    vec![
                        p(center)?,
                        p(at(*start_deg))?,
                        p(at(*start_deg + *sweep_deg))?,
                        (*sweep_deg > 0.).into(),
                    ],
                )?;
            }
            Line {
                line,
                mode,
                end,
                at,
            } => return EndpointEdit::at(Element::Line, *line, *mode, *end, *at).run(x, &s),
            Chamfer {
                first,
                second,
                first_mm,
                second_mm,
            } => {
                let a = lines.item(*first)?;
                let b = lines.item(*second)?;
                let vertices = bevel(ends(&a)?, ends(&b)?, *first_mm, *second_mm)?;
                replace(&[a, b], &vertices)?;
            }
            CloseGap {
                first_point,
                second_point,
                max_gap_mm,
            } => {
                let a = points.item(*first_point)?;
                let b = points.item(*second_point)?;
                ensure!(
                    dist(xy(&a)?, xy(&b)?) <= *max_gap_mm,
                    "Gap exceeds tolerance"
                );
                a.call("Merge", vec![b.as_arg()])?;
            }
            AutoConstrain {
                entities,
                tolerance_mm,
                dimensions,
            } => {
                let g = s.obj("GeometricConstraints")?;
                let dim = s.obj("DimensionConstraints")?;
                for r in entities {
                    let o = get(r)?;
                    if r.kind == Element::Line {
                        let [a, b] = ends(&o)?;
                        let d = sub(a, b);
                        if o.int("ConstraintStatus")? == 51714
                            && o.obj("Constraints")?.int("Count")? == 0
                            && d[0].abs().max(d[1].abs()) > *tolerance_mm
                        {
                            if d[0].abs() <= *tolerance_mm {
                                g.call("AddVertical", vec![o.as_arg()])?;
                            } else if d[1].abs() <= *tolerance_mm {
                                g.call("AddHorizontal", vec![o.as_arg()])?;
                            }
                        }
                        if dimensions.unwrap_or(false) {
                            let [a, b] = ends(&o)?;
                            let mut at = along(a, b, 0.5);
                            let length = dist(a, b);
                            ensure!(length > 1e-6, "Degenerate line");
                            at[0] += (b[1] - a[1]) / length * 5.;
                            at[1] -= (b[0] - a[0]) / length * 5.;
                            dim.call(
                                "AddTwoPointDistance",
                                vec![
                                    o.obj("StartSketchPoint")?.as_arg(),
                                    o.obj("EndSketchPoint")?.as_arg(),
                                    19203.into(),
                                    p(at)?,
                                    true.into(),
                                ],
                            )?;
                        }
                    } else if dimensions.unwrap_or(false) {
                        let [u, v] = xy(&o.obj("CenterSketchPoint")?)?;
                        dim.call(
                            "AddDiameter",
                            vec![
                                o.as_arg(),
                                p([u + o.number("Radius")? * 10. + 5., v + 5.])?,
                                true.into(),
                            ],
                        )?;
                    }
                }
            }
            Ground { entities } => {
                let c = s.obj("GeometricConstraints")?;
                for r in entities {
                    let o = get(r)?;
                    if o.int("ConstraintStatus")? == 51714 {
                        c.call("AddGround", vec![o.as_arg()])?;
                    }
                }
            }
            Calibrate {
                image,
                measured_mm,
                actual_mm,
            } => {
                let img = s.obj("SketchImages")?.item(*image)?;
                let width = img.number("Width")? * actual_mm / measured_mm;
                positive(width * 10.)?;
                img.set("Width", width)?;
            }
        }
        s.call("Solve", vec![])?;
        let status = s.int("ConstraintStatus")?;
        ensure!(status != 51715, "Over-constrained sketch");
        Ok(
            json!({"sketch":self.sketch,"merged_gaps":merged,"sliced":sliced,"constraint_status":status,"entities":s.obj("SketchEntities")?.int("Count")?}),
        )
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn transformed_geometry() {
        let a = [1., 1.];
        let b = [4., 4.];
        let p = [1., 3.];
        assert!(dist(mirror(p, a, b), [3., 1.]) < 1e-8);
        assert!(dist(mirror(mirror(p, a, b), a, b), p) < 1e-8);
        assert!(line_change(a, b, [2., 2.], End::End, LineMode::Split).is_ok());
        assert!(line_change(a, b, [3., 2.], End::Start, LineMode::Trim).is_err());
        assert!(line_change(a, b, [0., 0.], End::End, LineMode::Extend).is_err());
        assert!(line_change(a, b, [0., 0.], End::Start, LineMode::Extend).is_ok());
        let v = bevel([[10., 0.], [0., 0.]], [[0., 0.], [0., 5.]], 3., 2.).unwrap();
        assert_eq!(v, [[10., 0.], [3., 0.], [0., 2.], [0., 5.]]);
    }
}

fn free_curve(curve: &Obj, arc: bool) -> Result<()> {
    ensure!(
        !curve.flag("Reference")?
            && !curve.flag("Construction")?
            && curve.obj("Constraints")?.int("Count")? == 0,
        "Only unconstrained model curves can be rebuilt"
    );
    for name in ["CenterSketchPoint", "StartSketchPoint", "EndSketchPoint"]
        .into_iter()
        .take(if arc { 3 } else { 1 })
    {
        let p = curve.obj(name)?;
        ensure!(
            p.obj("AttachedEntities")?.int("Count")? <= 1
                && p.obj("Constraints")?.int("Count")? == 0,
            "Curve point is shared or constrained"
        );
    }
    Ok(())
}
fn sweep(c: P2, a: P2, b: P2, ccw: bool) -> f64 {
    let u = sub(a, c);
    let v = sub(b, c);
    let angle = (u[0] * v[1] - u[1] * v[0]).atan2(dot(u, v));
    (if ccw { angle } else { -angle }).rem_euclid(std::f64::consts::TAU)
}
fn arc_direction(c: P2, a: P2, b: P2, mid: P2) -> Result<bool> {
    ensure!(
        dist(mid, a) > 1e-8 && dist(mid, b) > 1e-8 && (dist(mid, c) - dist(a, c)).abs() < 1e-6,
        "Invalid arc midpoint"
    );
    Ok(sweep(c, a, mid, true) < sweep(c, a, b, true))
}
fn arc_change(c: P2, a: P2, b: P2, t: P2, mode: LineMode, end: End, ccw: bool) -> Result<Vec<P2>> {
    ensure!(
        (dist(c, t) - dist(c, a)).abs() < 1e-6 && dist(a, t) > 1e-6 && dist(t, b) > 1e-6,
        "Use a distinct on-circle point"
    );
    let inside = sweep(c, a, t, ccw) < sweep(c, a, b, ccw);
    ensure!(
        inside != (mode == LineMode::Extend),
        "Trim/split inside the arc or extend outside it"
    );
    Ok(match (mode, end) {
        (LineMode::Split, _) => vec![a, t, b],
        (_, End::Start) => vec![t, b],
        (_, End::End) => vec![a, t],
    })
}
request!(SketchGaps{document_id:String,sketch:String,max_gap_mm:f64,offset:Option<usize>});
struct Endpoint<T> {
    index: i32,
    owner: T,
    at: P2,
    editable: bool,
}
fn endpoints(s: &Obj) -> Result<Vec<Endpoint<windows::core::IUnknown>>> {
    let pts = s.obj("SketchPoints")?;
    let count = pts.int("Count")?;
    ensure!(count <= 4096, "Use a sketch with up to 4096 points");
    let mut ends = vec![];
    for i in 1..=count {
        let pt = pts.item(i)?;
        let attached = pt.obj("AttachedEntities")?;
        if pt.flag("Reference")? || attached.int("Count")? != 1 {
            continue;
        }
        let entity = attached.item(1)?;
        if entity.flag("Construction")? {
            continue;
        }
        if ["StartSketchPoint", "EndSketchPoint"]
            .iter()
            .any(|key| entity.obj(key).and_then(|e| pt.same(&e)).unwrap_or(false))
        {
            let editable = !pt.flag("HoleCenter")?
                && !entity.flag("Reference")?
                && pt.obj("Constraints")?.int("Count")? == 0
                && entity.obj("Constraints")?.int("Count")? == 0;
            ends.push(Endpoint {
                index: i,
                owner: entity.identity()?,
                at: xy(&pt)?,
                editable,
            });
        }
    }
    Ok(ends)
}
struct Matches {
    pairs: Vec<(usize, usize)>,
    degree: Vec<usize>,
}
impl Matches {
    fn eligible<T>(&self, ends: &[Endpoint<T>], (i, j): (usize, usize)) -> bool {
        self.degree[i] == 1 && self.degree[j] == 1 && ends[i].editable && ends[j].editable
    }
    fn ready<T>(&self, ends: &[Endpoint<T>], expected: usize) -> Result<()> {
        ensure!(
            expected > 0 && expected <= 256 && self.pairs.len() == expected,
            "Expected {expected} pairs, found {}. Inspect sketch_gaps again",
            self.pairs.len()
        );
        ensure!(
            self.pairs.iter().all(|pair| self.eligible(ends, *pair)),
            "Ambiguous or constrained endpoints. Reduce tolerance or review each pair"
        );
        Ok(())
    }
}
fn gap_matches<T: PartialEq>(ends: &[Endpoint<T>], tol: f64) -> Result<Matches> {
    let mut pairs = vec![];
    let mut degree = vec![0; ends.len()];
    for (i, a) in ends.iter().enumerate() {
        for (j, b) in ends.iter().enumerate().skip(i + 1) {
            if dist(a.at, b.at) > tol {
                continue;
            }
            // A second endpoint of the same short curve makes a nearby merge ambiguous too.
            degree[i] += 1;
            degree[j] += 1;
            if a.owner != b.owner {
                ensure!(
                    pairs.len() < 65536,
                    "Too many gap candidates. Reduce tolerance"
                );
                pairs.push((i, j));
            }
        }
    }
    Ok(Matches { pairs, degree })
}
fn merge_open_points(s: &Obj, tol: f64, expected: usize) -> Result<Vec<Value>> {
    let ends = endpoints(s)?;
    let candidates = gap_matches(&ends, tol)?;
    candidates.ready(&ends, expected)?;
    let pts = s.obj("SketchPoints")?;
    let start = pts.int("Count")?;
    // Retain COM objects before the first merge renumbers the collection.
    let objects = candidates
        .pairs
        .iter()
        .map(|&(i, j)| Ok((pts.item(ends[i].index)?, pts.item(ends[j].index)?)))
        .collect::<Result<Vec<_>>>()?;
    let mut merged = vec![];
    for ((i, j), (a, b)) in candidates.pairs.into_iter().zip(objects) {
        let (x, y) = (xy(&a)?, xy(&b)?);
        ensure!(
            dist(x, ends[i].at) < 1e-6 && dist(y, ends[j].at) < 1e-6 && dist(x, y) <= tol,
            "Endpoint moved during repair"
        );
        a.call("Merge", vec![b.as_arg()])?;
        merged.push(json!({"from":x,"to":y,"gap_mm":dist(x,y)}));
    }
    s.call("Solve", vec![])?;
    ensure!(
        pts.int("Count")? == start - expected as i32
            && endpoints(s)?.len() + 2 * expected == ends.len(),
        "Unexpected topology after merge"
    );
    Ok(merged)
}
pub fn sketch_gaps(a: &Obj, p: SketchGaps) -> Result<Value> {
    positive(p.max_gap_mm)?;
    let d = target(a, &p.document_id, &[PART])?;
    let s = d
        .obj("ComponentDefinition")?
        .obj("Sketches")?
        .item(p.sketch.as_str())?;
    let ends = endpoints(&s)?;
    let m = gap_matches(&ends, p.max_gap_mm)?;
    let total = m.pairs.len();
    let offset = p.offset.unwrap_or(0);
    let mut rows = vec![];
    for &(i, j) in m.pairs.iter().skip(offset).take(100) {
        let (a, b) = (&ends[i], &ends[j]);
        rows.push(json!({"first_point":a.index,"second_point":b.index,"gap_mm":dist(a.at,b.at),"from":a.at,"to":b.at,"eligible":m.eligible(&ends,(i,j))}));
    }
    Ok(
        json!({"total":total,"candidates":rows,"free_endpoints":ends.len(),"batch_ready":p.max_gap_mm<=10. && m.ready(&ends,total).is_ok(),"next_offset":(total>offset.saturating_add(100)).then_some(offset.saturating_add(100)),"scope":"Different non-construction curves only. For close_gaps require batch_ready and set expected_pairs to total. Indices change after edits."}),
    )
}
#[test]
fn gap_repair_guards() -> Result<()> {
    let endpoint = |id, x| Endpoint {
        index: id,
        at: [x, 0.],
        owner: id,
        editable: true,
    };
    let mut points = vec![
        endpoint(1, 0.),
        endpoint(2, 0.1),
        endpoint(3, 10.),
        endpoint(4, 10.1),
    ];
    let m = gap_matches(&points, 0.11)?;
    assert_eq!(m.pairs, vec![(0, 1), (2, 3)]);
    m.ready(&points, 2)?;
    assert!(m.ready(&points, 1).is_err());
    points[0].editable = false;
    assert!(m.ready(&points, 2).is_err());
    points[0].editable = true;
    points.push(endpoint(5, 0.05));
    let m = gap_matches(&points, 0.11)?;
    assert!(m.ready(&points, m.pairs.len()).is_err());
    points[4].owner = 1;
    let m = gap_matches(&points, 0.11)?;
    assert!(!m.pairs.contains(&(0, 4)));
    assert!(m.ready(&points, m.pairs.len()).is_err());
    assert!(gap_matches(&points, 0.01)?.pairs.is_empty());
    Ok(())
}
#[test]
fn arc_operations() {
    assert!(arc_direction([0., 0.], [1., 0.], [-1., 0.], [0., 1.]).unwrap());
    assert!(!arc_direction([0., 0.], [1., 0.], [-1., 0.], [0., -1.]).unwrap());
    let c = [0.; 2];
    let a = [1., 0.];
    let b = [0., 1.];
    let q = 0.5f64.sqrt();
    assert!(arc_change(c, a, b, [q, q], LineMode::Split, End::End, true).is_ok());
    assert!(arc_change(c, a, b, [-1., 0.], LineMode::Trim, End::Start, true).is_err());
    assert!(arc_change(c, a, b, [-1., 0.], LineMode::Extend, End::End, true).is_ok());
    assert!(arc_change(c, a, b, [q, q], LineMode::Split, End::Start, false).is_err());
}
