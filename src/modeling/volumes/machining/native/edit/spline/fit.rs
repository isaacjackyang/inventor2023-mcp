//! Inventor interpolates fit points according to FitMethod. These points
//! are not poles. Only native regeneration determines the resulting poles,
//! knots, tangent directions and total length.
use super::*;
use crate::com::Dispatch;

#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
pub struct Fit {
    pub points_mm: Vec<P3>,
    method: i32,
    plane_normal: P3,
    /// In a proposal only, length_mm is the length of the interpolation
    /// polygon. A successful native trial returns the integrated curve.
    #[serde(
        default,
        skip_deserializing,
        skip_serializing_if = "std::ops::Not::not"
    )]
    length_is_lower_bound: bool,
}

impl Fit {
    pub fn read(e: &Obj) -> Result<Self> {
        let n = e.int("FitPointCount")?;
        ensure!(
            (3..=128).contains(&n) && !e.flag("Closed")?,
            "Expected 3-128 points on an open fit spline"
        );
        let normal = e
            .obj("Parent")?
            .obj("PlanarEntityGeometry")?
            .obj("Normal")?;
        Ok(Self {
            points_mm: (1..=n)
                .map(|i| xyz(&e.indexed("FitPoint", i)?.obj("Geometry3d")?))
                .collect::<Result<_>>()?,
            method: e.int("FitMethod")?,
            plane_normal: unit([
                normal.number("X")?,
                normal.number("Y")?,
                normal.number("Z")?,
            ])?,
            length_is_lower_bound: false,
        })
    }
    fn bound(&self) -> f64 {
        self.points_mm
            .windows(2)
            .map(|p| distance(p[0], p[1]))
            .sum()
    }
    pub fn validate(&self, leg: &Leg) -> Result<()> {
        let pts = &self.points_mm;
        ensure!(
            (3..=128).contains(&pts.len())
                && (26369..=26371).contains(&self.method)
                && (dot(self.plane_normal, self.plane_normal) - 1.).abs() < 1e-7,
            "Invalid interpolation method, count or normal"
        );
        ensure!(
            distance(pts[0], leg.from_mm) < 1e-6 && distance(pts[pts.len() - 1], leg.to_mm) < 1e-6,
            "Keep the original oriented fit spline ends"
        );
        for (i, &p) in pts.iter().enumerate() {
            check::coord(p)?;
            ensure!(
                dot(sub(p, leg.from_mm), self.plane_normal).abs() < 1e-6
                    && pts[..i].iter().all(|&q| distance(p, q) > EPS),
                "Fit points must be distinct and coplanar"
            );
        }
        ensure!(
            leg.length_mm + EPS >= self.bound(),
            "Spline is shorter than its interpolation polygon"
        );
        Ok(())
    }
    pub fn matches(&self, b: &Self) -> bool {
        self.method == b.method
            && self.length_is_lower_bound == b.length_is_lower_bound
            && distance(self.plane_normal, b.plane_normal) < 1e-7
            && self.points_mm.len() == b.points_mm.len()
            && self
                .points_mm
                .iter()
                .zip(&b.points_mm)
                .all(|(&p, &q)| distance(p, q) < 1e-6)
    }
}

pub(super) fn preview(leg: &mut Leg, edit: &SplineEdit) -> Result<Value> {
    let fit = leg
        .fit
        .as_mut()
        .context("Inspect an open fit spline first")?;
    let pts = edit
        .fit_points_mm
        .as_ref()
        .context("Provide fit_points_mm, including both ends")?;
    ensure!(
        edit.edits.is_empty()
            && edit.polynomial_tolerance_mm.is_none()
            && pts.len() == fit.points_mm.len(),
        "Keep fit point count and omit NURBS operations"
    );
    ensure!(leg.nurbs.is_some(), "An audited clamped spline is required");
    let changed = pts
        .iter()
        .zip(&fit.points_mm)
        .enumerate()
        .filter_map(|(i, (&p, &q))| (distance(p, q) > EPS).then_some(i + 1))
        .collect::<Vec<_>>();
    ensure!(!changed.is_empty(), "Unchanged fit points");
    fit.points_mm.clone_from(pts);
    fit.length_is_lower_bound = true;
    let old = leg.length_mm;
    leg.length_mm = fit.bound();
    leg.nurbs = None;
    leg.validate()?;
    Ok(
        json!({"segment":edit.segment,"before_mm":old,"after_mm":null,"length_lower_bound_mm":leg.length_mm,
        "changed_fit_points":changed,"requires_native_fit":true,"preserve_tangents":edit.preserve_tangents.unwrap_or(true)}),
    )
}

// Accept solved lengths and clamped control nets only for the reviewed
// interpolations. State::matches still checks every point, method, plane,
// curve, endpoint, participant and every unaffected leg.
pub fn resolve_fits(
    next: &mut State,
    before: &Definition,
    actual: &State,
    change: &Change,
) -> Result<()> {
    let (
        Change::SweepSpline { path: p, guide: g },
        Definition::Sweep { path, guide },
        Definition::Sweep { path: a, guide: b },
        Definition::Sweep { path: c, guide: d },
    ) = (change, &mut next.definition, before, &actual.definition)
    else {
        return Ok(());
    };
    for (edits, target, old, new) in [
        (p, Some(path), Some(a), Some(c)),
        (g, guide.as_mut(), b.as_ref(), d.as_ref()),
    ] {
        let Some(edits) = edits else { continue };
        let target = target.context("Missing approved rail")?;
        let old = old.context("Missing old rail")?;
        let new = new.context("Missing solved rail")?;
        ensure!(
            target.len() == new.len() && old.len() == new.len(),
            "Changed spline chain"
        );
        for e in edits.iter().filter(|e| e.fit_points_mm.is_some()) {
            let i = e.segment - 1;
            let fit = target[i].fit.as_mut().context("Missing fit targets")?;
            ensure!(fit.length_is_lower_bound, "Unexpected fit write");
            fit.length_is_lower_bound = false;
            let solved = new[i]
                .nurbs
                .as_ref()
                .context("Missing solved clamped spline")?;
            new[i].validate()?;
            if e.preserve_tangents.unwrap_or(true) {
                let initial = old[i]
                    .nurbs
                    .as_ref()
                    .context("Missing initial clamped spline")?;
                let tangents = |shape: &SplineGeometry| -> Result<[P3; 2]> {
                    let pts = &shape.poles_mm;
                    let k = pts.len() - 1;
                    Ok([unit(sub(pts[1], pts[0]))?, unit(sub(pts[k], pts[k - 1]))?])
                };
                ensure!(
                    tangents(initial)?
                        .into_iter()
                        .zip(tangents(solved)?)
                        .all(|(u, v)| distance(u, v) < 1e-6),
                    "Native interpolation changed the endpoint tangent"
                );
            }
            target[i].length_mm = new[i].length_mm;
            target[i].nurbs = Some(solved.clone());
        }
    }
    Ok(())
}

pub(super) fn prepare(
    x: &Ctx<'_>,
    e: Obj,
    s: Obj,
    leg: &Leg,
    reversed: bool,
    mut signature: Value,
) -> Result<Job> {
    let fit = leg.fit.as_ref().context("Missing fit points")?;
    let n = fit.points_mm.len();
    ensure!(
        e.int("FitMethod")? == fit.method
            && e.int("FitPointCount")? as usize == n
            && !e.flag("Closed")?
            && !e.flag("HasReferenceComponent")?
            && s.obj("SketchPoints")?.int("Count")? as usize == n
            && s.obj("SketchSplines")?.int("Count")? == 1,
        "Use an open fit spline on a dedicated sketch"
    );
    let mut moves = Vec::new();
    let mut ordered = Vec::new();
    let mut all = BTreeSet::new();
    for i in 0..n {
        let point = e.indexed("FitPoint", i as i32 + 1)?;
        let id = key(&point)?;
        ensure!(
            all.insert(id.clone())
                && !point.flag("Reference")?
                && !point.flag("HasReferenceComponent")?
                && point.obj("Parent")?.same(&s)?
                && !bool::try_from(&e.call("GetHandleStatus", vec![point.as_arg()])?)?,
            "Projected point, duplicate point or active spline handle"
        );
        for other in group(&point, "AttachedEntities")? {
            ensure!(other.same(&e)?, "Shared fit point");
        }
        let pos = fit.points_mm[if reversed { n - 1 - i } else { i }];
        if distance(xyz(&point.obj("Geometry3d")?)?, pos) > 1e-7 {
            ensure!(i > 0 && i + 1 < n, "Cannot move fit spline ends");
            let to = s.make("ModelToSketchSpace", vec![x.p3(pos)?.as_arg()])?;
            ensure!(
                distance(pos, xyz(&s.make("SketchToModelSpace", vec![to.as_arg()])?)?) < 1e-6,
                "Fit point leaves its plane"
            );
            moves.push((point, to));
        }
        ordered.push(id);
    }
    ensure!(
        signature["ends"][0] == ordered[0] && signature["ends"][1] == ordered[n - 1],
        "Fit endpoint identity mismatch"
    );
    let mut fixed = BTreeSet::new();
    for co in group(&s, "GeometricConstraints")? {
        match co.int("Type")? {
            83900928 => {
                let incidence = co.interface(Dispatch::SplineFitPointConstraint)?;
                ensure!(
                    incidence.obj("Spline")?.same(&e)?
                        && all.remove(&key(&incidence.obj("Point")?)?),
                    "Foreign or duplicate fit incidence"
                );
            }
            83901952 => {
                let anchor = key(&co.obj("Entity")?)?;
                ensure!(
                    (ordered[0] == anchor || ordered[n - 1] == anchor) && fixed.insert(anchor),
                    "Only fit endpoints may be grounded"
                );
            }
            _ => bail!("Unexpected fit spline constraint"),
        }
    }
    ensure!(all.is_empty(), "Missing fit constraint");
    signature["fit"] = json!({"points":ordered,"grounded":fixed,"method":fit.method});
    Ok(Job {
        sketch: s,
        action: Write::Control(moves),
        signature,
    })
}
