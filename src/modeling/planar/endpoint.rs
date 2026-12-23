//! Endpoint geometry shared by offline planning, aborted trials and committed edits.
mod oval;
mod trim;
use super::*;
use oval::Oval;
use std::f64::consts::TAU;
pub use trim::*;

const EPS: f64 = 1e-6;
#[derive(Deserialize, serde::Serialize, JsonSchema, Clone, Copy, Debug)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Guide {
    Line {
        start: P2,
        end: P2,
    },
    Arc {
        center: P2,
        start: P2,
        end: P2,
        ccw: bool,
    },
    /// An ellipse with optional directed arc. For moving endpoints use line or arc as source.
    Ellipse(Oval),
    Circle {
        center: P2,
        radius_mm: f64,
    },
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum EndpointTarget {
    Point {
        at: P2,
    },
    /// Positive distance along the actual curve from the selected end.
    Distance {
        distance_mm: f64,
    },
    /// Choose a finite boundary crossing, ranked from the selected end.
    Intersection {
        boundary: Guide,
        choice: Option<i32>,
        extend_boundary: Option<bool>,
    },
    /// Read a boundary from the same live sketch.
    Entity {
        boundary: EntityRef,
        choice: Option<i32>,
        extend_boundary: Option<bool>,
    },
}
request!(EndpointPlan {
    curve: Guide,
    mode: LineMode,
    end: End,
    target: EndpointTarget
});
request!(EndpointEdit{
    entity:EntityRef,mode:LineMode,end:End,target:EndpointTarget,
    /// Check the entire original line or arc before moving anything.
    expected:Option<Guide>,
    /// Allow a shared point to move with its attached lines. Not applicable to split.
    allow_shared:Option<bool>
});
request!(EndpointProbe{document_id:String,geometry_version:Option<String>,sketch:String,edit:EndpointEdit});

impl EndpointTarget {
    fn validate(&self) -> Result<()> {
        match self {
            Self::Point { at } => coord(*at),
            Self::Distance { distance_mm } => positive(*distance_mm),
            Self::Intersection {
                boundary, choice, ..
            } => {
                boundary.check()?;
                check_choice(*choice, matches!(boundary, Guide::Ellipse(_)))
            }
            Self::Entity {
                boundary, choice, ..
            } => {
                ensure!(
                    matches!(
                        boundary.kind,
                        Element::Line
                            | Element::Arc
                            | Element::Circle
                            | Element::Ellipse
                            | Element::EllipticalArc
                    ),
                    "Use a line, circular or elliptical boundary"
                );
                index(boundary.index)?;
                check_choice(
                    *choice,
                    matches!(boundary.kind, Element::Ellipse | Element::EllipticalArc),
                )
            }
        }
    }
}
fn check_choice(choice: Option<i32>, ellipse: bool) -> Result<()> {
    let max = if ellipse { 4 } else { 2 };
    ensure!(
        (1..=max).contains(&choice.unwrap_or(1)),
        "Select crossing 1 to {max}"
    );
    Ok(())
}
fn cross(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn rotate(c: P2, p: P2, angle: f64) -> P2 {
    let (s, t) = angle.sin_cos();
    let [x, y] = sub(p, c);
    [c[0] + x * t - y * s, c[1] + x * s + y * t]
}
fn sign(end: End, mode: LineMode) -> f64 {
    if (end == End::Start) ^ (mode == LineMode::Extend) {
        1.
    } else {
        -1.
    }
}
impl Guide {
    fn check(self) -> Result<()> {
        match self {
            Self::Ellipse(o) => o.check()?,
            Self::Line { start, end } => distinct(start, end)?,
            Self::Arc {
                center, start, end, ..
            } => {
                distinct(start, end)?;
                distinct(center, start)?;
                coord(end)?;
                ensure!(
                    (dist(center, start) - dist(center, end)).abs() < EPS,
                    "Arc endpoints must share a radius"
                );
            }
            Self::Circle { center, radius_mm } => {
                coord(center)?;
                positive(radius_mm)?;
            }
        }
        Ok(())
    }
    fn ends(self) -> Result<[P2; 2]> {
        match self {
            Self::Line { start, end } | Self::Arc { start, end, .. } => Ok([start, end]),
            Self::Ellipse(o) => {
                let a = o.arc.context("Expected an open elliptical arc")?;
                Ok([a.start, a.end])
            }
            _ => bail!("Select a line or arc to edit"),
        }
    }
    fn circle(self) -> Result<(P2, f64)> {
        match self {
            Self::Circle { center, radius_mm } => Ok((center, radius_mm)),
            Self::Arc { center, start, .. } => Ok((center, dist(center, start))),
            _ => bail!("Expected circle or arc"),
        }
    }
    fn length(self) -> f64 {
        match self {
            Self::Line { start, end } => dist(start, end),
            Self::Arc {
                center,
                start,
                end,
                ccw,
            } => dist(center, start) * sweep(center, start, end, ccw),
            Self::Circle { radius_mm, .. } => TAU * radius_mm,
            Self::Ellipse(o) => o.length(),
        }
    }
    fn contains(self, p: P2) -> bool {
        match self {
            Self::Ellipse(o) => o.contains(p),
            Self::Line { start, end } => {
                let d = sub(end, start);
                let t = dot(sub(p, start), d) / dot(d, d);
                dist(along(start, end, t.clamp(0., 1.)), p) <= EPS
            }
            Self::Arc {
                center,
                start,
                end,
                ccw,
            } => {
                dist(start, p) <= EPS
                    || dist(end, p) <= EPS
                    || sweep(center, start, p, ccw) < sweep(center, start, end, ccw)
            }
            _ => true,
        }
    }
    fn step(self, end: End, mode: LineMode, amount: f64) -> Result<P2> {
        let [a, b] = self.ends()?;
        let origin = if end == End::Start { a } else { b };
        let length = self.length();
        ensure!(
            mode == LineMode::Extend || amount < length - EPS,
            "Change would consume the entire curve"
        );
        let advance = sign(end, mode) * amount;
        if let Self::Arc { center, ccw, .. } = self {
            let r = dist(center, a);
            ensure!(
                mode != LineMode::Extend || length + amount < TAU * r - EPS,
                "Extension would wrap the arc"
            );
            Ok(rotate(
                center,
                origin,
                if ccw { advance / r } else { -advance / r },
            ))
        } else {
            Ok(along(
                a,
                b,
                if end == End::Start {
                    advance / length
                } else {
                    1. + advance / length
                },
            ))
        }
    }
    fn piece(self, a: P2, b: P2) -> Self {
        match self {
            Self::Ellipse(o) => o.piece(a, b),
            Self::Circle { center, .. } => Self::Arc {
                center,
                start: a,
                end: b,
                ccw: true,
            },
            Self::Arc { center, ccw, .. } => Self::Arc {
                center,
                start: a,
                end: b,
                ccw,
            },
            _ => Self::Line { start: a, end: b },
        }
    }
    fn change(self, at: P2, end: End, mode: LineMode) -> Result<Change> {
        coord(at)?;
        let [a, b] = self.ends()?;
        if let Self::Arc { center, ccw, .. } = self {
            arc_change(center, a, b, at, mode, end, ccw)?;
        } else {
            line_change(a, b, at, end, mode)?;
        }
        let (kept, other) = if end == End::End {
            (self.piece(a, at), self.piece(at, b))
        } else {
            (self.piece(at, b), self.piece(a, at))
        };
        let delta = kept.length() - self.length();
        ensure!(
            kept.length() > EPS
                && if mode == LineMode::Extend {
                    delta > EPS
                } else {
                    delta < -EPS
                },
            "Change is too small or reverses direction"
        );
        Ok(Change {
            at,
            kept,
            added: (mode == LineMode::Split).then_some(other),
            delta,
        })
    }
    fn matches(self, wanted: Self) -> Result<()> {
        if let (Self::Ellipse(a), Self::Ellipse(b)) = (self, wanted) {
            return a.matches(b);
        }
        if let (
            Self::Circle {
                center: a,
                radius_mm: r,
            },
            Self::Circle {
                center: b,
                radius_mm: s,
            },
        ) = (self, wanted)
        {
            ensure!(
                dist(a, b) < EPS && (r - s).abs() < EPS,
                "Sketch circle differs from the requested geometry"
            );
            return Ok(());
        }
        let [a, b] = self.ends()?;
        let [c, d] = wanted.ends()?;
        let same = match (self, wanted) {
            (Self::Line { .. }, Self::Line { .. }) => true,
            (
                Self::Arc {
                    center: x, ccw: cx, ..
                },
                Self::Arc {
                    center: y, ccw: cy, ..
                },
            ) => cx == cy && dist(x, y) < EPS,
            _ => false,
        };
        ensure!(
            same && dist(a, c) < EPS
                && dist(b, d) < EPS
                && (self.length() - wanted.length()).abs() < 1e-5,
            "Sketch geometry or orientation differs from the requested curve"
        );
        Ok(())
    }
}
// Intersect the supporting curves first, then clip both finite domains
// and reject solutions inconsistent with the editing direction.
fn crossings(a: Guide, b: Guide) -> Result<Vec<P2>> {
    match (a, b) {
        (Guide::Ellipse(o), g) | (g, Guide::Ellipse(o)) => o.intersections(g),
        (Guide::Line { start: p, end: q }, Guide::Line { start: r, end: s }) => {
            let (u, v) = (sub(q, p), sub(s, r));
            let det = cross(u, v);
            ensure!(
                det.abs() > 1e-12 * dist(p, q) * dist(r, s),
                "Parallel or coincident boundaries"
            );
            Ok(vec![along(p, q, cross(sub(r, p), v) / det)])
        }
        (Guide::Line { start: p, end: q }, other) | (other, Guide::Line { start: p, end: q }) => {
            let (c, r) = other.circle()?;
            let u = sub(q, p);
            let foot = dot(sub(c, p), u) / dot(u, u);
            let separation = dist(along(p, q, foot), c);
            if separation > r + 1e-9 {
                return Ok(vec![]);
            }
            let span = ((r - separation) * (r + separation)).max(0.).sqrt() / dist(p, q);
            Ok(vec![along(p, q, foot - span), along(p, q, foot + span)])
        }
        _ => {
            let ((p, r), (q, s)) = (a.circle()?, b.circle()?);
            let d = dist(p, q);
            if d <= 1e-9 || d > r + s + 1e-9 || d < (r - s).abs() - 1e-9 {
                return Ok(vec![]);
            }
            let off = (d + (r - s) * (r + s) / d) * 0.5;
            let base = along(p, q, off / d);
            let h = ((r - off) * (r + off)).max(0.).sqrt() / d;
            let [x, y] = sub(q, p);
            Ok(vec![
                [base[0] - y * h, base[1] + x * h],
                [base[0] + y * h, base[1] - x * h],
            ])
        }
    }
}
#[derive(Clone, Copy)]
struct Change {
    at: P2,
    kept: Guide,
    added: Option<Guide>,
    delta: f64,
}
struct Plan {
    change: Change,
    report: Value,
}
fn plan(
    curve: Guide,
    mode: LineMode,
    end: End,
    target: &EndpointTarget,
    bound: Option<Guide>,
) -> Result<Plan> {
    curve.check()?;
    ensure!(
        matches!(curve, Guide::Line { .. } | Guide::Arc { .. }),
        "Use trim_plan for full circles and ellipses"
    );
    curve.ends()?;
    target.validate()?;
    let (choice, mut changes) = match *target {
        EndpointTarget::Point { at } => (1, vec![curve.change(at, end, mode)?]),
        EndpointTarget::Distance { distance_mm } => (
            1,
            vec![curve.change(curve.step(end, mode, distance_mm)?, end, mode)?],
        ),
        EndpointTarget::Intersection {
            choice,
            extend_boundary,
            ..
        }
        | EndpointTarget::Entity {
            choice,
            extend_boundary,
            ..
        } => {
            let boundary = match *target {
                EndpointTarget::Intersection { boundary, .. } => boundary,
                _ => bound.context("Use explicit boundary geometry for an offline preview")?,
            };
            boundary.check()?;
            let mut results = vec![];
            for p in crossings(curve, boundary)? {
                if (extend_boundary == Some(true) || boundary.contains(p))
                    && let Ok(change) = curve.change(p, end, mode)
                    && !results.iter().any(|c: &Change| dist(p, c.at) < EPS)
                {
                    results.push(change);
                }
            }
            (choice.unwrap_or(1), results)
        }
    };
    changes.sort_by(|a, b| a.delta.abs().total_cmp(&b.delta.abs()));
    let change = *changes
        .get(choice as usize - 1)
        .context("No matching crossing in the selected direction")?;
    let options = changes
        .iter()
        .map(|c| json!({"at":c.at,"distance_mm":c.delta.abs()}))
        .collect::<Vec<_>>();
    let report = json!({"before":curve,"at":change.at,"retained":change.kept,"added":change.added,
        "original_length_mm":curve.length(),"retained_length_mm":change.kept.length(),
        "added_length_mm":change.added.map_or(0.,Guide::length),"delta_mm":change.delta,
        "choice":choice,"candidates":options});
    Ok(Plan { change, report })
}
pub fn endpoint_plan(p: EndpointPlan) -> Result<Value> {
    Ok(plan(p.curve, p.mode, p.end, &p.target, None)?.report)
}
use std::collections::BTreeMap;
use windows::core::{IUnknown, Interface};

fn read(o: &Obj, kind: Element) -> Result<Guide> {
    if matches!(kind, Element::Ellipse | Element::EllipticalArc) {
        return Ok(Guide::Ellipse(Oval::read(o, kind)?));
    }
    if kind == Element::Circle {
        return Ok(Guide::Circle {
            center: xy(&o.obj("CenterSketchPoint")?)?,
            radius_mm: o.number("Radius")? * 10.,
        });
    }
    let start = xy(&o.obj("StartSketchPoint")?)?;
    let end = xy(&o.obj("EndSketchPoint")?)?;
    if kind == Element::Line {
        return Ok(Guide::Line { start, end });
    }
    ensure!(kind == Element::Arc, "Expected line or arc");
    let center = xy(&o.obj("CenterSketchPoint")?)?;
    let ccw = arc_direction(center, start, end, cuts::midpoint(&o.obj("Geometry")?)?)?;
    Ok(Guide::Arc {
        center,
        start,
        end,
        ccw,
    })
}
pub(in crate::modeling) fn trim_geometry(o: &Obj, kind: Element) -> Result<Value> {
    Ok(json!(read(o, kind)?))
}
fn object_id(o: &Obj) -> Result<usize> {
    Ok(o.identity()?.as_raw() as usize)
}
#[derive(Debug, PartialEq)]
struct Dimension {
    name: String,
    driven: bool,
    expression: Option<String>,
}
fn items(s: &Obj, key: &str) -> Result<Vec<Obj>> {
    let list = s.obj(key)?;
    let count = list.int("Count")?;
    ensure!((0..=8192).contains(&count), "Unsupported {key} count");
    (1..=count).map(|i| list.item(i)).collect()
}
// Use canonical IUnknown identities only inside this STA. Hold strong
// references throughout the trial so pointer reuse cannot mask a replacement.
#[derive(Default)]
struct State {
    owners: Vec<IUnknown>,
    points: BTreeMap<usize, P2>,
    geometry: BTreeMap<usize, i32>,
    radii: BTreeMap<usize, f64>,
    construction: BTreeMap<usize, bool>,
    ovals: BTreeMap<usize, Oval>,
    constraints: BTreeMap<usize, i32>,
    coincident: BTreeMap<usize, [usize; 2]>,
    dimensions: BTreeMap<usize, Dimension>,
}
impl State {
    fn capture(s: &Obj) -> Result<Self> {
        let mut state = Self::default();
        let mut pin = |o: &Obj| -> Result<usize> {
            let id = o.identity()?;
            let key = id.as_raw() as usize;
            state.owners.push(id);
            Ok(key)
        };
        for point in items(s, "SketchPoints")? {
            state.points.insert(pin(&point)?, xy(&point)?);
        }
        for entity in items(s, "SketchEntities")? {
            let key = pin(&entity)?;
            let kind = entity.int("Type")?;
            state.geometry.insert(key, kind);
            if matches!(kind, 83896064 | 83899648 | 83898880 | 83899392 | 83904768) {
                state.construction.insert(key, entity.flag("Construction")?);
            }
        }
        // SketchEntities exposes the base interface, which lacks Radius.
        for collection in ["SketchArcs", "SketchCircles"] {
            for entity in items(s, collection)? {
                state
                    .radii
                    .insert(pin(&entity)?, entity.number("Radius")? * 10.);
            }
        }
        for kind in [Element::Ellipse, Element::EllipticalArc] {
            for e in items(s, kind.collection())? {
                state.ovals.insert(pin(&e)?, Oval::read(&e, kind)?);
            }
        }
        for rule in items(s, "GeometricConstraints")? {
            let id = pin(&rule)?;
            let kind = rule.int("Type")?;
            state.constraints.insert(id, kind);
            if kind == 83900160 {
                let typed = rule.interface(crate::com::Dispatch::CoincidentConstraint)?;
                let mut pair = [
                    pin(&typed.obj("EntityOne")?)?,
                    pin(&typed.obj("EntityTwo")?)?,
                ];
                pair.sort_unstable();
                state.coincident.insert(id, pair);
            }
        }
        for dim in items(s, "DimensionConstraints")? {
            let par = dim.obj("Parameter")?;
            let driven = dim.flag("Driven")?;
            let d = Dimension {
                name: par.text("Name")?,
                driven,
                expression: if driven {
                    None
                } else {
                    Some(par.text("Expression")?)
                },
            };
            state.dimensions.insert(pin(&dim)?, d);
        }
        Ok(state)
    }
    fn has_coincidence(&self, a: usize, b: usize) -> bool {
        let pair = [a.min(b), a.max(b)];
        self.coincident.values().any(|v| *v == pair)
    }
    fn verify(&self, after: &Self, moved: Option<(usize, P2)>, split: bool) -> Result<()> {
        ensure!(
            self.construction
                .iter()
                .all(|(k, v)| after.construction.get(k) == Some(v)),
            "Construction state changed"
        );
        ensure!(
            self.constraints == after.constraints && self.coincident == after.coincident,
            "Geometric constraints changed"
        );
        ensure!(
            self.dimensions == after.dimensions,
            "A dimension or driving expression changed"
        );
        ensure!(
            self.geometry
                .iter()
                .all(|(k, v)| after.geometry.get(k) == Some(v)),
            "An original sketch entity changed identity"
        );
        ensure!(
            if split {
                after.geometry.len() > self.geometry.len()
            } else {
                after.geometry.len() == self.geometry.len()
            },
            "Unexpected entity count"
        );
        ensure!(
            after.points.len() == self.points.len() + usize::from(split),
            "Unexpected sketch point count"
        );
        ensure!(
            self.radii
                .iter()
                .all(|(k, r)| after.radii.get(k).is_some_and(|v| (v - r).abs() < EPS)),
            "A circle or arc radius changed"
        );
        for (k, o) in &self.ovals {
            after
                .ovals
                .get(k)
                .context("An ellipse was replaced")?
                .matches(*o)?
        }
        if let Some((key, _)) = moved {
            ensure!(
                self.points.contains_key(&key),
                "Endpoint not found in sketch"
            );
        }
        for (id, p) in &self.points {
            let expected = match moved {
                Some((key, pos)) if key == *id => pos,
                _ => *p,
            };
            let actual = *after
                .points
                .get(id)
                .context("A sketch point was replaced")?;
            ensure!(
                dist(actual, expected) < EPS,
                "Solver moved a protected point or missed the target. Expected {expected:?}, read {actual:?}"
            );
        }
        Ok(())
    }
}
impl EndpointEdit {
    pub(super) fn check(&self) -> Result<usize> {
        index(self.entity.index)?;
        ensure!(
            matches!(self.entity.kind, Element::Line | Element::Arc),
            "Edit a line or arc"
        );
        ensure!(
            self.mode != LineMode::Split || self.allow_shared != Some(true),
            "A split needs an unshared free endpoint"
        );
        self.target.validate()?;
        if let EndpointTarget::Entity { boundary, .. } = &self.target {
            ensure!(
                boundary.kind != self.entity.kind || boundary.index != self.entity.index,
                "Use a different boundary entity"
            );
        }
        if let Some(expected) = self.expected {
            expected.check()?;
            ensure!(
                matches!(
                    (expected, self.entity.kind),
                    (Guide::Line { .. }, Element::Line) | (Guide::Arc { .. }, Element::Arc)
                ),
                "Expected geometry doesn't match entity kind"
            );
            if !matches!(self.target, EndpointTarget::Entity { .. }) {
                plan(expected, self.mode, self.end, &self.target, None)?;
            }
        }
        Ok(2)
    }
    pub(super) fn at(kind: Element, index: i32, mode: LineMode, end: End, at: P2) -> Self {
        Self {
            entity: EntityRef { kind, index },
            mode,
            end,
            target: EndpointTarget::Point { at },
            expected: None,
            allow_shared: None,
        }
    }
    pub(super) fn run(&self, x: &Ctx<'_>, s: &Obj) -> Result<Value> {
        self.check()?;
        ensure!(
            !s.flag("DeferUpdates")?,
            "Finish deferred sketch changes first"
        );
        let kind = self.entity.kind;
        let original = s.obj(kind.collection())?.item(self.entity.index)?;
        ensure!(
            !original.flag("Reference")?,
            "A projected curve cannot be moved"
        );
        let construction = original.flag("Construction")?;
        let curve = read(&original, kind)?;
        if let Some(expected) = self.expected {
            curve.matches(expected)?;
        }
        let boundary = if let EndpointTarget::Entity { boundary, .. } = &self.target {
            let obj = s.obj(boundary.kind.collection())?.item(boundary.index)?;
            Some((obj, boundary.kind))
        } else {
            None
        };
        let guide = boundary.as_ref().map(|(o, k)| read(o, *k)).transpose()?;
        let Plan { change, mut report } = plan(curve, self.mode, self.end, &self.target, guide)?;
        let key = if self.end == End::Start {
            "StartSketchPoint"
        } else {
            "EndSketchPoint"
        };
        let pt = original.obj(key)?;
        ensure!(
            !pt.flag("Reference")? && !pt.flag("HoleCenter")?,
            "Endpoint is a reference or hole center"
        );
        let attached = items(&pt, "AttachedEntities")?;
        ensure!(!attached.is_empty(), "Endpoint has no owner");
        if attached.len() > 1 {
            ensure!(
                self.allow_shared == Some(true),
                "Endpoint is shared. Review attached lines before using allow_shared"
            );
            for owner in &attached {
                if !original.same(owner)? {
                    ensure!(
                        owner.int("Type")? == 83896064 && !owner.flag("Reference")?,
                        "Only adjacent non-reference lines can share the moving point"
                    );
                    if let Some((b, _)) = &boundary {
                        ensure!(
                            !b.same(owner)?,
                            "Moving point belongs to the selected boundary"
                        );
                    }
                }
            }
        }
        if self.mode == LineMode::Split {
            ensure!(
                pt.obj("Constraints")?.int("Count")? == 0,
                "Split requires an unconstrained moving endpoint"
            );
        }
        let before = State::capture(s)?;
        let moved = object_id(&pt)?;
        pt.call("MoveTo", vec![x.p2(change.at)?.as_arg()])?;
        ensure!(
            dist(xy(&pt)?, change.at) < EPS,
            "Constraints prevented the requested move"
        );
        let extra = if let Some(segment) = change.added {
            let [a, b] = segment.ends()?;
            let (first, last) = if self.end == End::End {
                (pt.as_arg(), x.p2(b)?.as_arg())
            } else {
                (x.p2(a)?.as_arg(), pt.as_arg())
            };
            let new = if let Guide::Arc { ccw, .. } = segment {
                let center = original.obj("CenterSketchPoint")?;
                s.obj("SketchArcs")?.make(
                    "AddByCenterStartEndPoint",
                    vec![center.as_arg(), first, last, ccw.into()],
                )?
            } else {
                s.obj("SketchLines")?
                    .make("AddByTwoPoints", vec![first, last])?
            };
            if construction {
                new.set("Construction", true)?;
            }
            Some((new, segment))
        } else {
            None
        };
        s.call("Solve", vec![])?;
        if x.d.flag("RequiresUpdate")? {
            ensure!(
                bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
                "Downstream update failed"
            );
        }
        let status = s.int("ConstraintStatus")?;
        ensure!(
            matches!(status, 51713 | 51714),
            "Unexpected constraint status {status}"
        );
        before.verify(
            &State::capture(s)?,
            Some((moved, change.at)),
            extra.is_some(),
        )?;
        ensure!(
            pt.same(&original.obj(key)?)? && original.flag("Construction")? == construction,
            "Endpoint or construction state changed"
        );
        read(&original, kind)?.matches(change.kept)?;
        if let Some((piece, expected)) = extra {
            read(&piece, kind)?.matches(expected)?;
            let join = if self.end == End::End {
                "StartSketchPoint"
            } else {
                "EndSketchPoint"
            };
            ensure!(
                pt.same(&piece.obj(join)?)? && piece.flag("Construction")? == construction,
                "Split endpoints are not shared"
            );
        }
        if let (Some((b, k)), Some(expected)) = (boundary, guide) {
            let now = read(&b, k)?;
            now.matches(expected)?;
        }
        report["constraints_preserved"] = json!(before.constraints.len());
        report["dimensions_preserved"] = json!(before.dimensions.len());
        report["attached_entities"] = json!(attached.len());
        report["construction"] = json!(construction);
        Ok(
            json!({"sketch":s.text("Name")?,"constraint_status":status,"entities":s.obj("SketchEntities")?.int("Count")?,"endpoint":report,"merged_gaps":null,"sliced":null}),
        )
    }
}
pub fn probe_endpoint(a: &Obj, p: EndpointProbe) -> Result<Value> {
    p.edit.check()?;
    trial(
        a,
        &p.document_id,
        p.geometry_version.as_deref(),
        &p.sketch,
        |x, s| p.edit.run(x, s),
    )
}
fn trial(
    a: &Obj,
    document_id: &str,
    geometry_version: Option<&str>,
    sketch: &str,
    run: impl FnOnce(&Ctx<'_>, &Obj) -> Result<Value>,
) -> Result<Value> {
    let d = target(a, document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let version = c.text("ModelGeometryVersion")?;
    ensure!(
        geometry_version.is_none_or(|v| v == version),
        "Stale geometry version"
    );
    let tm = a.obj("TransactionManager")?;
    ensure!(
        d.flag("IsModifiable")?
            && !d.flag("RequiresUpdate")?
            && tm.pending_transaction()?.is_none(),
        "Use an updated, idle part"
    );
    let x = Ctx { a, d: &d, c: &c };
    let s = x.sketch(sketch)?;
    let initial = State::capture(&s)?;
    let dirty = d.flag("Dirty")?;
    let history = crate::modeling::isolation::History::read(&tm)?;
    let execute = |doc: &Obj, root: &Obj| -> Result<Value> {
        let current = Ctx { a, d: doc, c: root };
        let sketch = current.sketch(sketch)?;
        let tx = tm.make(
            "StartTransaction",
            vec![doc.as_arg(), "MCP sketch trial".into()],
        )?;
        let result = run(&current, &sketch);
        tx.call("Abort", vec![])
            .context("Sketch rollback failed. Inspect active sketch immediately")?;
        Ok(match result {
            Ok(r) => json!({"fits":true,"trial":r}),
            Err(e) => json!({"fits":false,"error":format!("{e:#}")}),
        })
    };
    // Inventor can mark a saved IPT dirty despite Abort. Rebind the
    // sketch on a private copy without changing the original or its history.
    let result = if dirty {
        execute(&d, &c)
    } else {
        crate::modeling::isolation::isolated(a, &tm, &d, execute)
    };
    ensure!(
        tm.pending_transaction()?.is_none()
            && id(&active(a)?)? == document_id
            && d.flag("Dirty")? == dirty
            && !d.flag("RequiresUpdate")?
            && version == c.text("ModelGeometryVersion")?
            && history == crate::modeling::isolation::History::read(&tm)?,
        "Part state or history differs after rollback. Inspect before continuing"
    );
    initial
        .verify(&State::capture(&x.sketch(sketch)?)?, None, false)
        .context("Could not verify restored sketch")?;
    let mut report = result?;
    report["rollback_verified"] = json!(true);
    report["geometry_version"] = json!(version);
    report["history_verified"] = json!(true);
    report["trial_mode"] = json!(if dirty {
        "active_transaction"
    } else {
        "isolated_copy"
    });
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn snapshot() -> State {
        State {
            points: BTreeMap::from([(1, [1., 1.]), (2, [8., 1.])]),
            geometry: BTreeMap::from([(3, 83896064), (4, 83899648)]),
            construction: BTreeMap::from([(3, false), (4, true)]),
            radii: BTreeMap::from([(4, 4.)]),
            constraints: BTreeMap::from([(5, 1)]),
            dimensions: BTreeMap::from([(
                6,
                Dimension {
                    name: "Rad".into(),
                    driven: false,
                    expression: Some("4 mm".into()),
                },
            )]),
            ..Default::default()
        }
    }
    #[test]
    fn preserve_constraints_and_protected_geometry() {
        let before = snapshot();
        let mut after = snapshot();
        let moved = Some((2, [6., 1.]));
        assert!(before.verify(&after, moved, false).is_err());
        after.points.insert(2, [6., 1.]);
        before.verify(&after, moved, false).unwrap();
        after.points.insert(7, [8., 1.]);
        assert!(before.verify(&after, moved, false).is_err());
        after.geometry.insert(8, 83896064);
        before.verify(&after, moved, true).unwrap();
        after.points.insert(1, [1., 2.]);
        assert!(before.verify(&after, moved, true).is_err());
        for i in 0..7 {
            let mut changed = snapshot();
            match i {
                0 => changed.constraints.clear(),
                1 => changed.dimensions.clear(),
                2 => changed.dimensions.get_mut(&6).unwrap().expression = Some("2+2".into()),
                3 => {
                    changed.radii.insert(4, 3.);
                }
                4 => {
                    changed.geometry.remove(&3);
                    changed.geometry.insert(7, 83896064);
                }
                5 => {
                    changed.construction.insert(3, true);
                }
                _ => {
                    changed.points.remove(&1);
                    changed.points.insert(7, [1., 1.]);
                }
            }
            assert!(before.verify(&changed, None, false).is_err());
        }
    }
    #[test]
    fn rejects_redirected_coincidence() {
        let mut source = snapshot();
        source.coincident.insert(5, [1, 3]);
        assert!(source.has_coincidence(3, 1));
        assert!(!source.has_coincidence(1, 4));
        let mut changed = snapshot();
        changed.coincident.insert(5, [1, 4]);
        assert!(source.verify(&changed, None, false).is_err());
    }
    #[test]
    fn precondition_uses_arc_orientation() {
        let a = Guide::Arc {
            center: [0., 0.],
            start: [1., 0.],
            end: [-1., 0.],
            ccw: true,
        };
        let b = Guide::Arc {
            center: [0., 0.],
            start: [1., 0.],
            end: [-1., 0.],
            ccw: false,
        };
        a.matches(a).unwrap();
        assert!(a.matches(b).is_err());
    }
}
