//! Shape edits on native assembly path and guide splines. Neither the sketch
//! entities nor the sweep are deleted. Re-inspect all sources after rebuilding.
use super::*;
use crate::modeling::sketch_guard::{group, key};
use crate::modeling::{NurbsOp, control::Polygon};
use select::distance;
mod fit;
pub(super) use fit::{Fit, resolve_fits};

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Kind {
    Fit,
    Fixed,
    Control,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SplineEdit {
    /// One-based segment along this path or guide.
    segment: usize,
    /// Ordered operations. Point coordinates use assembly XYZ in mm.
    /// Control-point splines accept set_pole only.
    #[serde(default)]
    edits: Vec<NurbsOp>,
    /// For a fit spline, use all fit points in traversal order, including
    /// the unchanged ends. Do not specify pole operations. Native solve
    /// determines the interpolant and verifies endpoint tangent directions.
    #[serde(skip_serializing_if = "Option::is_none")]
    fit_points_mm: Option<Vec<P3>>,
    /// Defaults to true. False permits different end tangents on a single segment.
    preserve_tangents: Option<bool>,
    /// Explicitly allow converting a weighted target to a nonrational spline
    /// within this pointwise distance in mm. Omit for an exact preview.
    polynomial_tolerance_mm: Option<f64>,
}
pub(super) fn preview(legs: &mut [Leg], changes: &[SplineEdit]) -> Result<Value> {
    let n = legs.len();
    ensure!(
        !changes.is_empty() && changes.len() <= n,
        "Specify edits for existing spline segments"
    );
    ensure!(
        changes.iter().map(|e| e.edits.len()).sum::<usize>() <= 128,
        "At most 128 spline operations per chain"
    );
    let mut seen = BTreeSet::new();
    let mut rows = vec![];
    let mut pending = false;
    let length = |legs: &[Leg]| legs.iter().map(|l| l.length_mm).sum::<f64>();
    let before = length(legs);
    for entry in changes {
        let segment = entry.segment;
        ensure!(
            (1..=n).contains(&segment) && seen.insert(segment),
            "Unknown or repeated spline segment"
        );
        let leg = &mut legs[segment - 1];
        let kind = leg
            .source
            .spline()
            .context("Select a fixed or control-point spline within an IAM sketch")?;
        let keep = entry.preserve_tangents.unwrap_or(true);
        ensure!(
            keep || n == 1,
            "Keep endpoint tangent directions at segment joints"
        );
        if kind == Kind::Fit {
            rows.push(fit::preview(leg, entry)?);
            pending = true;
            continue;
        }
        ensure!(
            entry.fit_points_mm.is_none(),
            "Fit points require a native fit spline"
        );
        let shape = leg
            .nurbs
            .as_ref()
            .context("Missing clamped spline data. Inspect the path in Inventor")?;
        if kind == Kind::Control {
            ensure!(
                entry
                    .edits
                    .iter()
                    .all(|e| matches!(e, NurbsOp::SetPole { .. })),
                "Only set_pole is supported on native control-point splines"
            );
        }
        ensure!(
            kind == Kind::Fixed || entry.polynomial_tolerance_mm.is_none(),
            "Only fixed splines can be converted"
        );
        let (next, after, mut effects) =
            shape.revise(&entry.edits, keep, entry.polynomial_tolerance_mm)?;
        effects["segment"] = json!(segment);
        effects["before_mm"] = json!(leg.length_mm);
        effects["after_mm"] = json!(after);
        effects["delta_mm"] = json!(after - leg.length_mm);
        rows.push(effects);
        leg.nurbs = Some(next);
        leg.length_mm = after;
    }
    let after = length(legs);
    if pending {
        return Ok(json!({"before_mm":before,"after_mm":null,"delta_mm":null,
             "length_lower_bound_mm":after,"requires_native_fit":true,"segments":rows,
             "requires_native_weights":rows.iter().any(|r| r["requires_native_weights"]==true)}));
    }
    let needs_weights = rows
        .iter()
        .any(|row| row["requires_native_weights"] == true);
    Ok(
        json!({"before_mm":before,"after_mm":after,"delta_mm":after-before,"segments":rows,"requires_native_weights":needs_weights}),
    )
}

// Explicit control polygon sides are a more reliable ownership test than
// OwnedBy, which is empty for some Inventor 2023 assembly control splines.
fn polygon(e: &Obj, shape: &SplineGeometry) -> Result<(Vec<Obj>, Value)> {
    let poly = Polygon::read(e, 256)?;
    let n = poly.points.len();
    ensure!(
        !poly.closed && !poly.construction && n == shape.poles_mm.len(),
        "Control polygon and NURBS basis differ"
    );
    let mut sides = vec![];
    let mut side_keys = vec![];
    for i in 1..n {
        let side = e.indexed("ControlPolygonSide", i as i32)?;

        side_keys.push(key(&side)?);
        sides.push(side);
    }
    let mut keys = vec![];
    for (i, p) in poly.points.iter().enumerate() {
        keys.push(key(p)?);
        let end = i == 0 || i + 1 == n;
        ensure!(!p.flag("Reference")?, "Referenced control point");
        if !end {
            let partners = group(p, "AttachedEntities")?;
            ensure!(partners.len() == 2, "Control point is shared");
            for other in partners {
                ensure!(
                    other.same(&sides[i - 1])? || other.same(&sides[i])?,
                    "Control point has external geometry"
                );
            }
        }
    }
    Ok((poly.points, json!({"points":keys,"sides":side_keys})))
}

enum Write {
    Fixed {
        curve: Obj,
        geometry: Obj,
        ends: [Obj; 2],
    },
    Control(Vec<(Obj, Obj)>),
}
struct Job {
    sketch: Obj,
    action: Write,
    signature: Value,
}
impl Job {
    fn prepare(x: &Ctx<'_>, f: &Obj, node: &Obj, leg: &Leg) -> Result<Self> {
        let e = node.obj("SketchEntity")?;
        let s = e.obj("Parent")?;
        let name = leg.source.planar()?;
        let kind = leg.source.spline().context("Missing spline source")?;
        ensure!(
            s.text("Name")? == name
                && !e.flag("Reference")?
                && !e.flag("Construction")?
                && e.obj("AttributeSets")?.int("Count")? == 0,
            "Use an ordinary IAM spline without external attributes"
        );
        ensure!(
            !s.same(&f.obj("Profile")?.obj("Parent")?)? && !s.flag("DeferUpdates")?,
            "Keep path separate from the section, with sketch solving enabled"
        );
        for dep in group(&s, "Dependents")? {
            // Consumed assembly sketches also return the unnamed, internal sweep.
            ensure!(
                dep.same(f)?
                    || (dep.int("Type")? == f.int("Type")? && dep.text("Name")?.is_empty()),
                "Another dependent consumes {name}"
            );
        }
        let reversed = node.flag("OpposedToSketchEntity")?;
        let ends = [e.obj("StartSketchPoint")?, e.obj("EndSketchPoint")?];
        let mut signature = json!({"curve":key(&e)?,"sketch":key(&s)?,"reversed":reversed,
          "ends":[key(&ends[0])?,key(&ends[1])?]});
        let mut constraints = vec![];
        ensure!(
            s.obj("DimensionConstraints")?.int("Count")? == 0,
            "Dimension-driven spline sketch"
        );
        if kind == Kind::Fit {
            return fit::prepare(x, e, s, leg, reversed, signature);
        }
        let mut shape = leg.nurbs.clone().context("Missing clamped NURBS")?;
        if reversed {
            shape.reverse();
        }
        for co in group(&s, "GeometricConstraints")? {
            let ty = co.int("Type")?;
            match ty {
                83901952 => {
                    let p = co.obj("Entity")?;
                    ensure!(
                        ends[0].same(&p)? || ends[1].same(&p)?,
                        "Fixed internal control point"
                    );
                    constraints.push((ty, key(&p)?));
                }
                // Constraints on individual control points and polygon sides
                // return E_UNEXPECTED on Inventor 2023. Inspect all sketch
                // constraints, allowing only incidences to the original ends.
                83900160 if kind == Kind::Control => {
                    let a = co.obj("EntityOne")?;
                    let b = co.obj("EntityTwo")?;
                    let point = if a.same(&e)? {
                        b
                    } else {
                        ensure!(b.same(&e)?, "Unexpected control polygon constraint");
                        a
                    };
                    ensure!(
                        ends[0].same(&point)? || ends[1].same(&point)?,
                        "Constrained internal pole"
                    );
                    constraints.push((ty, key(&point)?));
                }
                83900928 if kind == Kind::Fixed => {
                    let point = co.obj("Point")?;
                    ensure!(
                        ends[0].same(&point)? || ends[1].same(&point)?,
                        "Another fixed spline is attached to the sketch"
                    );
                    constraints.push((ty, key(&point)?));
                }
                _ => bail!("Additional geometric constraints in {name}"),
            }
        }
        for end in &ends {
            let id = key(end)?;
            ensure!(
                constraints
                    .iter()
                    .filter(|(ty, k)| *ty != 83901952 && k == &id)
                    .count()
                    == 1,
                "Missing native spline incidence"
            );
        }
        constraints.sort();
        signature["constraints"] = json!(constraints);
        let to_local = |pos: P3| -> Result<Obj> {
            let target = s.make("ModelToSketchSpace", vec![x.p3(pos)?.as_arg()])?;
            let back = xyz(&s.make("SketchToModelSpace", vec![target.as_arg()])?)?;
            ensure!(
                distance(pos, back) < 1e-6,
                "Control pole leaves its sketch plane"
            );
            Ok(target)
        };
        let action = match kind {
            Kind::Fit => bail!("Fit spline requires native fit points"),
            Kind::Fixed => {
                // Obtain the rigid sketch frame once, even for dense control nets.
                let world = |p| xyz(&s.make("SketchToModelSpace", vec![x.p2(p)?.as_arg()])?);
                let zero = world([0., 0.])?;
                let u = unit(sub(world([10., 0.])?, zero))?;
                let v = unit(sub(world([0., 10.])?, zero))?;
                ensure!(dot(u, v).abs() < 1e-8, "Nonorthogonal sketch frame");
                let mut xy = vec![];
                for &p in &shape.poles_mm {
                    let rel = sub(p, zero);
                    let uv = [dot(rel, u), dot(rel, v)];
                    let back = add(zero, add(mul(u, uv[0]), mul(v, uv[1])));
                    ensure!(
                        distance(back, p) < 1e-6,
                        "Control pole leaves its sketch plane"
                    );
                    xy.push(uv);
                }
                let geometry = shape.sketch_geometry(xy, &x.a.obj("TransientGeometry")?)?;
                Write::Fixed {
                    curve: e,
                    geometry,
                    ends,
                }
            }
            Kind::Control => {
                let (points, info) = polygon(&e, &shape)?;
                signature["polygon"] = info;
                let mut moves = vec![];
                let n = points.len();
                for (i, (point, &target)) in points.into_iter().zip(&shape.poles_mm).enumerate() {
                    let current = xyz(&point.obj("Geometry3d")?)?;
                    if distance(current, target) > 1e-7 {
                        ensure!(i > 0 && i + 1 < n, "Cannot move a polygon endpoint");
                        moves.push((point, to_local(target)?));
                    }
                }
                Write::Control(moves)
            }
        };
        Ok(Self {
            sketch: s,
            action,
            signature,
        })
    }
    fn commit(self) -> Result<()> {
        match self.action {
            Write::Fixed {
                curve,
                geometry,
                ends,
            } => {
                curve.call(
                    "Edit",
                    vec![geometry.as_arg(), ends[0].as_arg(), ends[1].as_arg()],
                )?;
                ensure!(
                    curve.obj("StartSketchPoint")?.same(&ends[0])?
                        && curve.obj("EndSketchPoint")?.same(&ends[1])?,
                    "Spline endpoints were replaced"
                );
            }
            Write::Control(moves) => {
                for (p, to) in moves {
                    p.call("MoveTo", vec![to.as_arg()])?;
                }
            }
        }
        self.sketch.call("Solve", vec![])?;
        Ok(())
    }
}
pub(super) fn apply(
    x: &Ctx<'_>,
    f: &Obj,
    change: &Change,
    next: &State,
    approved: Option<&Value>,
) -> Result<Value> {
    let (Change::SweepSpline { path: p, guide: g }, Definition::Sweep { path, guide }) =
        (change, &next.definition)
    else {
        bail!("Expected a spline edit")
    };
    let def = f.obj("Definition")?;
    let mut guard = rebuild::route_history(x.c, f)?;
    let mut jobs = vec![];
    for (role, field, edits, chain) in [
        ("path", "Path", p, Some(path)),
        ("guide", "GuideRail", g, guide.as_ref()),
    ] {
        let Some(changes) = edits else { continue };
        let legs = chain.context("Missing sweep chain")?;
        let path = def.obj(field)?;
        ensure!(path.int("Count")? as usize == legs.len(), "Changed chain");
        let mut signatures = vec![];
        for change in changes {
            let i = change.segment;
            ensure!((1..=legs.len()).contains(&i), "Invalid spline segment");
            let job = Job::prepare(x, f, &path.item(i as i32)?, &legs[i - 1])
                .with_context(|| format!("Review {role} spline {i}"))?;
            signatures.push(json!({"segment":i,"identity":job.signature}));
            jobs.push(job);
        }
        guard[role] = json!(signatures);
    }
    if live::authorize_route(approved, &guard)? {
        for job in jobs {
            job.commit()?;
        }
    }
    Ok(guard)
}
