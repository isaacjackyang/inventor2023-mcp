//! Arc length based planar curve subdivision, shared by preview and sketch edits.
use super::*;
use check::{index, indices};
use std::f64::consts::TAU;
request!(CurvePlan{
    /// Only arc, elliptical_arc, ellipse or nurbs.
    curve:Entity,
    /// Ascending fractions of arc length in (0,1). Index the resulting pieces from 1.
    cuts:Vec<f64>,keep:Option<Vec<i32>>
});
pub(super) fn validate_cuts(cuts: &[f64], keep: &Option<Vec<i32>>) -> Result<usize> {
    ensure!(
        (1..=64).contains(&cuts.len())
            && cuts.iter().all(|x| *x > 0. && *x < 1.)
            && cuts.windows(2).all(|p| p[0] < p[1]),
        "Use 1-64 strictly increasing arc-length fractions in (0,1)"
    );
    if let Some(ids) = keep {
        indices(ids)?;
        ensure!(
            ids.iter().all(|n| *n as usize <= cuts.len() + 1),
            "Piece index exceeds segment count"
        );
    }
    Ok(cuts.len() + 1)
}
pub(super) fn check_slice(r: &EntityRef, cuts: &[f64], keep: &Option<Vec<i32>>) -> Result<usize> {
    index(r.index)?;
    ensure!(
        matches!(
            r.kind,
            Element::Spline
                | Element::FixedSpline
                | Element::ControlSpline
                | Element::Arc
                | Element::Ellipse
                | Element::EllipticalArc
        ),
        "Expected arc, ellipse, elliptical_arc or spline"
    );
    validate_cuts(cuts, keep)
}
struct Segment {
    id: i32,
    start: P2,
    mid: P2,
    end: P2,
    length: f64,
    partial: Option<Obj>,
}
fn distance(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
fn length(o: &Obj) -> Result<f64> {
    let e = o.obj("Evaluator")?;
    let [a, b] = e.out_numbers::<2>("GetParamExtents")?;
    e.length_mm(a, b)
}
pub(super) fn midpoint(g: &Obj) -> Result<P2> {
    let e = g.obj("Evaluator")?;
    let [a, b] = e.out_numbers::<2>("GetParamExtents")?;
    e.curve_point2((a + b) / 2.)
}
fn pieces(
    g: &Obj,
    spline: bool,
    cuts: &[f64],
    keep: &Option<Vec<i32>>,
) -> Result<(f64, Vec<Segment>)> {
    validate_cuts(cuts, keep)?;
    let e = g.obj("Evaluator")?;
    let [a, b] = e.out_numbers::<2>("GetParamExtents")?;
    let full = e.length_mm(a, b)?;
    ensure!(full > 1e-6, "Degenerate curve");
    let mut out = vec![];
    let mut start = a;
    for (i, fraction) in cuts.iter().copied().chain([1.]).enumerate() {
        let stop = if fraction == 1. {
            b
        } else {
            e.parameter_at_mm(a, full * fraction)?
        };
        ensure!(stop > start && stop <= b, "Invalid curve parameter");
        let len = e.length_mm(start, stop)?;
        ensure!(len > 1e-6, "Segment too short");
        let id = i as i32 + 1;
        if keep.as_ref().is_none_or(|v| v.contains(&id)) {
            let first = e.curve_point2(start)?;
            let last = e.curve_point2(stop)?;
            let partial = if spline {
                let part = g.make("ExtractPartial", vec![start.into(), stop.into()])?;
                let ev = part.obj("Evaluator")?;
                let [lo, hi] = ev.out_numbers::<2>("GetParamExtents")?;
                ensure!(
                    distance(first, ev.curve_point2(lo)?) < 1e-5
                        && distance(last, ev.curve_point2(hi)?) < 1e-5
                        && (length(&part)? - len).abs() < 1e-5 + len * 1e-7,
                    "Extracted spline differs from source"
                );
                Some(part)
            } else {
                None
            };
            out.push(Segment {
                id,
                start: first,
                mid: e.curve_point2(e.parameter_at_mm(start, len / 2.)?)?,
                end: last,
                length: len,
                partial,
            });
        }
        start = stop;
    }
    Ok((full, out))
}
fn summary(full: f64, pieces: &[Segment]) -> Value {
    let rows=pieces.iter().map(|k|json!({"piece":k.id,"start_mm":k.start,"mid_length_mm":k.mid,"end_mm":k.end,"length_mm":k.length})).collect::<Vec<_>>();
    json!({"length_mm":full,"kept_length_mm":pieces.iter().map(|s|s.length).sum::<f64>(),"segments":rows})
}
// Apprentice CreateArc2dByThreePoints can select the complementary half.
// Solve in a frame relative to the first point and specify a signed sweep.
fn through_three(a: P2, m: P2, b: P2) -> Result<(P2, f64, f64, f64)> {
    let [u, v] = [m[0] - a[0], m[1] - a[1]];
    let [s, t] = [b[0] - a[0], b[1] - a[1]];
    let det = 2. * (u * t - v * s);
    ensure!(det.abs() > 1e-8, "Collinear arc points");
    let p = u * u + v * v;
    let q = s * s + t * t;
    let center = [a[0] + (p * t - q * v) / det, a[1] + (u * q - s * p) / det];
    let radius = distance(a, center);
    ensure!(radius > 1e-8 && radius <= 1e8, "Unstable arc radius");
    let angle = |pt: P2| (pt[1] - center[1]).atan2(pt[0] - center[0]);
    let start = angle(a);
    let span = (angle(b) - start).rem_euclid(TAU);
    let sweep = if (angle(m) - start).rem_euclid(TAU) < span {
        span
    } else {
        span - TAU
    };
    Ok((center, radius, start, sweep))
}
pub fn curve_plan(p: CurvePlan) -> Result<Value> {
    use Entity::*;
    ensure!(
        matches!(
            p.curve,
            Arc { .. } | Ellipse { .. } | EllipticalArc { .. } | Nurbs(_)
        ),
        "Preview supports arc, ellipse, elliptical_arc and nurbs"
    );
    p.curve.check()?;
    validate_cuts(&p.cuts, &p.keep)?;
    let a = Obj::apprentice()?;
    let tg = a.obj("TransientGeometry")?;
    let point = |[x, y]: P2| tg.make("CreatePoint2d", vec![(x / 10.).into(), (y / 10.).into()]);
    let spline = matches!(p.curve, Nurbs(_));
    let g = match p.curve {
        Arc { start, mid, end } => {
            let (center, radius, angle, sweep) = through_three(start, mid, end)?;
            let arc = tg.make(
                "CreateArc2d",
                vec![
                    point(center)?.as_arg(),
                    (radius / 10.).into(),
                    angle.into(),
                    sweep.into(),
                ],
            )?;
            let e = arc.obj("Evaluator")?;
            let [a, b] = e.out_numbers::<2>("GetParamExtents")?;
            ensure!(
                distance(e.curve_point2(a)?, start) < 1e-5
                    && distance(e.curve_point2(b)?, end) < 1e-5,
                "Arc endpoints mismatch"
            );
            arc
        }
        Nurbs(n) => n.create(&tg)?,
        Ellipse {
            center,
            major_radius_mm: u,
            minor_radius_mm: v,
            rotation_deg,
        } => {
            let (s, c) = rotation_deg.unwrap_or_default().to_radians().sin_cos();
            let axis = tg.make(
                "CreateVector2d",
                vec![(u * c / 10.).into(), (u * s / 10.).into()],
            )?;
            tg.make(
                "CreateEllipseFull2d",
                vec![point(center)?.as_arg(), axis.as_arg(), (v / u).into()],
            )?
        }
        EllipticalArc {
            center,
            major_radius_mm: u,
            minor_radius_mm: v,
            rotation_deg,
            start_deg,
            sweep_deg,
        } => {
            let (s, c) = rotation_deg.to_radians().sin_cos();
            let axis = tg.make("CreateUnitVector2d", vec![c.into(), s.into()])?;
            tg.make(
                "CreateEllipticalArc2d",
                vec![
                    point(center)?.as_arg(),
                    axis.as_arg(),
                    (u / 10.).into(),
                    (v / 10.).into(),
                    (start_deg.to_radians() * sweep_deg.signum()).into(),
                    sweep_deg.to_radians().into(),
                ],
            )?
        }
        _ => bail!("Unsupported curve"),
    };
    let (full, parts) = pieces(&g, spline, &p.cuts, &p.keep)?;
    Ok(summary(full, &parts))
}
fn free(pt: &Obj) -> Result<()> {
    ensure!(
        !pt.flag("Reference")?
            && pt.obj("AttachedEntities")?.int("Count")? <= 1
            && pt.obj("Constraints")?.int("Count")? == 0,
        "Control point is shared or constrained"
    );
    Ok(())
}
struct Oval {
    center: P2,
    axis: P2,
    major: f64,
    minor: f64,
}
impl Oval {
    fn angles(&self, k: &Segment) -> Result<(f64, f64)> {
        let angle = |[x, y]: P2| {
            let [u, v] = self.axis;
            let (a, b) = (x - self.center[0], y - self.center[1]);
            ((b * u - a * v) / self.minor).atan2((a * u + b * v) / self.major)
        };
        let (lo, mid, hi) = (angle(k.start), angle(k.mid), angle(k.end));
        let span = (hi - lo).rem_euclid(TAU);
        ensure!(
            span > 1e-9 && TAU - span > 1e-9,
            "Degenerate ellipse segment"
        );
        Ok(if (mid - lo).rem_euclid(TAU) < span {
            (lo, span)
        } else {
            (hi, TAU - span)
        })
    }
}
pub(super) fn slice(
    x: &Ctx<'_>,
    s: &Obj,
    r: &EntityRef,
    cuts: &[f64],
    keep: &Option<Vec<i32>>,
) -> Result<Value> {
    let o = s.obj(r.kind.collection())?.item(r.index)?;
    ensure!(
        !o.flag("Reference")?
            && !o.flag("Construction")?
            && o.obj("Constraints")?.int("Count")? == 0,
        "Only an unconstrained model curve may be replaced"
    );
    let spline = matches!(
        r.kind,
        Element::Spline | Element::FixedSpline | Element::ControlSpline
    );
    if r.kind != Element::Ellipse {
        free(&o.obj("StartSketchPoint")?)?;
        free(&o.obj("EndSketchPoint")?)?;
    }
    if !spline {
        free(&o.obj("CenterSketchPoint")?)?;
    }
    if r.kind == Element::Spline || r.kind == Element::ControlSpline {
        let (n, key) = if r.kind == Element::Spline {
            ("FitPointCount", "FitPoint")
        } else {
            ("ControlPointCount", "ControlPoint")
        };
        for i in 1..=o.int(n)? {
            free(&o.indexed(key, i)?)?;
        }
    }
    let oval = if matches!(r.kind, Element::Ellipse | Element::EllipticalArc) {
        let axis = o.obj("MajorAxisVector")?;
        Some(Oval {
            center: inspect::xy(&o.obj("CenterSketchPoint")?)?,
            axis: [axis.number("X")?, axis.number("Y")?],
            major: o.number("MajorRadius")? * 10.,
            minor: o.number("MinorRadius")? * 10.,
        })
    } else {
        None
    };
    let (full, segments) = pieces(&o.obj("Geometry")?, spline, cuts, keep)?;
    o.call("Delete", vec![])?;
    let mut nodes: Vec<(P2, Obj)> = vec![];
    let mut created = vec![];
    for k in &segments {
        let point = |p: P2| -> Result<Obj> {
            if let Some((_, pt)) = nodes.iter().find(|(a, _)| distance(*a, p) < 1e-7) {
                Ok(pt.clone())
            } else {
                x.p2(p)
            }
        };
        let item = if let Some(part) = &k.partial {
            let mut args = vec![part.as_arg()];
            if let Some((_, pt)) = nodes.iter().find(|(a, _)| distance(*a, k.start) < 1e-7) {
                args.push(pt.as_arg());
            }
            s.obj("SketchFixedSplines")?.make("Add", args)?
        } else if let Some(el) = &oval {
            let (a, b) = el.angles(k)?;
            let (a, b) = super::ellipse_angles::sketch_angles(el.major, el.minor, a, b);
            let u =
                x.a.obj("TransientGeometry")?
                    .make("CreateUnitVector2d", el.axis.map(V::from).to_vec())?;
            s.obj("SketchEllipticalArcs")?.make(
                "Add",
                vec![
                    x.p2(el.center)?.as_arg(),
                    u.as_arg(),
                    (el.major / 10.).into(),
                    (el.minor / 10.).into(),
                    a.into(),
                    b.into(),
                ],
            )?
        } else {
            let (center, _, _, sweep) = through_three(k.start, k.mid, k.end)?;
            s.obj("SketchArcs")?.make(
                "AddByCenterStartEndPoint",
                vec![
                    x.p2(center)?.as_arg(),
                    point(k.start)?.as_arg(),
                    point(k.end)?.as_arg(),
                    (sweep > 0.).into(),
                ],
            )?
        };
        for key in ["StartSketchPoint", "EndSketchPoint"] {
            let pt = item.obj(key)?;
            let pos = inspect::xy(&pt)?;
            if let Some((_, existing)) = nodes.iter().find(|(a, _)| distance(*a, pos) < 1e-7) {
                if !pt.same(existing)? {
                    existing.call("Merge", vec![pt.as_arg()])?;
                }
            } else {
                nodes.push((pos, pt));
            }
        }
        created.push(item);
    }
    s.call("Solve", vec![])?;
    for (item, k) in created.iter().zip(&segments) {
        let g = item.obj("Geometry")?;
        let a = inspect::xy(&item.obj("StartSketchPoint")?)?;
        let b = inspect::xy(&item.obj("EndSketchPoint")?)?;
        let err = 1e-5 + k.length * 1e-7;
        let e = g.obj("Evaluator")?;
        let [lo, hi] = e.out_numbers::<2>("GetParamExtents")?;
        let len = e.length_mm(lo, hi)?;
        let mid = e.curve_point2(e.parameter_at_mm(lo, len / 2.)?)?;
        ensure!(
            (len - k.length).abs() < err
                && distance(mid, k.mid) < err
                && ((distance(a, k.start) < err && distance(b, k.end) < err)
                    || (distance(b, k.start) < err && distance(a, k.end) < err)),
            "Rebuilt piece {} differs from source",
            k.id
        );
    }
    let mut report = summary(full, &segments);
    report["result_kind"] = json!(if spline {
        "fixed_spline"
    } else if oval.is_some() {
        "elliptical_arc"
    } else {
        "arc"
    });
    Ok(report)
}
