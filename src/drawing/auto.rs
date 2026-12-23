//! Sheet-wide, associative dimensions. Coordinates are sheet mm until projected
//! back onto a model axis for duplicate detection and native value checks.
use super::*;
use crate::com::Dispatch;
use anyhow::Context;
use std::collections::{BTreeMap, BTreeSet};

request!(AutoDimension {
    document_id: String,
    sheet: String,
    /// Read geometry and report proposals without changing the drawing.
    preview: bool,
    /// Existing 1-based orthographic views, in priority order. Defaults to all.
    views: Option<Vec<i32>>,
    /// Overall extents, enabled by default.
    overall: Option<bool>,
    /// Diameters of visible full circles, enabled by default.
    diameters: Option<bool>,
    /// Radii of visible circular arcs, enabled by default.
    radii: Option<bool>,
    /// Baseline X/Y locations of circle centers, enabled by default.
    centers: Option<bool>,
    /// Also locate intermediate straight horizontal/vertical edges. Default false.
    steps: Option<bool>,
    /// Maximum dimensions per transaction, 1..256, default 128.
    max_dimensions: Option<usize>,
});

type Pt = [f64; 2];
const EPS: f64 = 1e-5;
const START: i32 = 57857;
const END: i32 = 57858;
const CENTER: i32 = 57860;
const HOR: i32 = 60162;
const VER: i32 = 60163;
const LINEAR: i32 = 117474560;
const DIAMETER: i32 = 117475328;
const RADIUS: i32 = 117475072;

impl AutoDimension {
    fn select(&self, n: i32) -> Result<Vec<i32>> {
        let mut seen = BTreeSet::new();
        let ids = match &self.views {
            Some(v) => v.clone(),
            None => {
                ensure!(n <= 100, "Select up to 100 views");
                (1..=n).collect()
            }
        };
        ensure!(
            (1..=100).contains(&ids.len())
                && ids.iter().all(|i| (1..=n).contains(i) && seen.insert(*i)),
            "Select distinct existing drawing views"
        );
        ensure!(
            (1..=256).contains(&self.max_dimensions.unwrap_or(128)),
            "max_dimensions must be 1..256"
        );
        ensure!(
            self.overall.unwrap_or(true)
                || self.centers.unwrap_or(true)
                || self.diameters.unwrap_or(true)
                || self.radii.unwrap_or(true)
                || self.steps.unwrap_or(false),
            "Select at least one dimension category"
        );
        Ok(ids)
    }
}

// A projection maps each sheet axis to one signed model axis. This preserves
// distinct equal dimensions on e.g. a cube, even in mirrored views and at
// different scales. Oblique, isometric and broken views cannot use this map.
#[derive(Debug, Clone)]
struct Projection {
    source: String,
    origin: Pt,
    axes: [usize; 2],
    signed_scale: Pt,
}

// Scope each cache to ONE immutable sheet snapshot. Hold the IUnknown alive
// during the scan so a recycled pointer or a renamed view cannot alias it.
struct Projections<'a> {
    tg: &'a Obj,
    entries: Vec<(windows::core::IUnknown, Option<Projection>)>,
}
impl<'a> Projections<'a> {
    fn new(tg: &'a Obj) -> Self {
        Self {
            tg,
            entries: Vec::new(),
        }
    }
    fn get(&mut self, view: &Obj) -> Result<Option<Projection>> {
        let id = view.identity()?;
        if let Some((_, projection)) = self.entries.iter().find(|(key, _)| key == &id) {
            return Ok(projection.clone());
        }
        let projection = Projection::read(self.tg, view)?;
        self.entries.push((id, projection.clone()));
        Ok(projection)
    }
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Measurement {
    Span(usize, i64, i64),
    Radial([Option<i64>; 3], i32, i64),
}
type Key = (String, Measurement);
fn quantize(v: f64) -> i64 {
    (v / EPS).round() as i64
}

impl Projection {
    fn derive(source: String, origin: Pt, projected: [Pt; 3], scale: f64) -> Option<Self> {
        if !scale.is_finite() || scale <= 0. {
            return None;
        }
        let mut axes = [0; 2];
        let mut signed_scale = [0.; 2];
        for k in 0..2 {
            let row = projected.map(|p| (p[k] - origin[k]) / (10. * scale));
            let major = row.iter().position(|v| (v.abs() - 1.).abs() < 1e-6)?;
            if row
                .iter()
                .enumerate()
                .any(|(i, v)| i != major && v.abs() > 1e-6)
            {
                return None;
            }
            axes[k] = major;
            signed_scale[k] = scale.copysign(row[major]);
        }
        (axes[0] != axes[1]).then_some(Self {
            source,
            origin,
            axes,
            signed_scale,
        })
    }

    fn read(tg: &Obj, view: &Obj) -> Result<Option<Self>> {
        if !matches!(view.int("ViewType")?, 10497 | 10498 | 10501 | 10504)
            || view.flag("Suppressed")?
            || view.int("ViewType")? == 10498 && view.obj("Camera")?.flag("Perspective")?
            || view.obj("BreakOperations")?.int("Count")? != 0
        {
            return Ok(None);
        }
        ensure!(
            view.flag("IsUpdateComplete")? && view.flag("UpToDate")?,
            "Update the drawing views before dimensioning"
        );
        let source = view
            .obj("ReferencedDocumentDescriptor")?
            .text("FullDocumentName")?;
        ensure!(!source.is_empty(), "A resolved model reference is required");
        let key = format!(
            "{}|{}|{}|{}",
            source.to_lowercase(),
            view.text("ActiveModelState").unwrap_or_default(),
            view.text("ActivePositionalRepresentation")
                .unwrap_or_default(),
            view.flag("IsFlatPatternView")?
        );
        let project = |x: f64, y: f64, z: f64| {
            let p = tg.make("CreatePoint", vec![x.into(), y.into(), z.into()])?;
            xy(&view.make("ModelToSheetSpace", vec![p.as_arg()])?)
        };
        Ok(Self::derive(
            key,
            project(0., 0., 0.)?,
            [
                project(1., 0., 0.)?,
                project(0., 1., 0.)?,
                project(0., 0., 1.)?,
            ],
            view.number("Scale")?,
        ))
    }

    fn coord(&self, k: usize, u: f64) -> i64 {
        quantize((u - self.origin[k]) / self.signed_scale[k])
    }
    fn span(&self, k: usize, a: f64, b: f64) -> Key {
        let (x, y) = (self.coord(k, a), self.coord(k, b));
        (
            self.source.clone(),
            Measurement::Span(self.axes[k], x.min(y), x.max(y)),
        )
    }
    fn radial(&self, center: Pt, kind: i32, value: f64) -> Key {
        let mut p = [None; 3];
        for (k, coordinate) in center.into_iter().enumerate() {
            p[self.axes[k]] = Some(self.coord(k, coordinate));
        }
        (
            self.source.clone(),
            Measurement::Radial(p, kind, quantize(value)),
        )
    }
}

#[derive(Debug, Clone, Copy)]
struct Anchor {
    curve: i32,
    intent: i32,
    at: Pt,
}

#[derive(Default)]
struct Geometry {
    anchors: Vec<Anchor>,
    circles: Vec<(Anchor, f64)>,
    arcs: Vec<(Anchor, f64, Pt)>,
    steps: Vec<(usize, Anchor)>,
    hidden: usize,
    unsupported: usize,
}

impl Geometry {
    fn line(&mut self, i: i32, a: Pt, b: Pt, step: bool) {
        let one = Anchor {
            curve: i,
            intent: START,
            at: a,
        };
        let two = Anchor {
            curve: i,
            intent: END,
            at: b,
        };
        self.anchors.extend([one, two]);
        if step {
            for k in 0..2 {
                if (a[k] - b[k]).abs() < EPS && (a[1 - k] - b[1 - k]).abs() > EPS {
                    self.steps
                        .push((k, if a[1 - k] <= b[1 - k] { one } else { two }));
                }
            }
        }
    }

    fn circle(&mut self, i: i32, at: Pt, r: f64) {
        self.circles.push((
            Anchor {
                curve: i,
                intent: CENTER,
                at,
            },
            r,
        ));
        for (intent, delta) in [
            (57861, [-r, 0.]),
            (57862, [r, 0.]),
            (57863, [0., r]),
            (57864, [0., -r]),
        ] {
            self.anchors.push(Anchor {
                curve: i,
                intent,
                at: [at[0] + delta[0], at[1] + delta[1]],
            });
        }
    }

    fn arc(&mut self, i: i32, center: Pt, a: Pt, mid: Pt, b: Pt) -> bool {
        // Never report a chord length or an ellipse's major axis as a radius.
        let radial = |p: Pt| (p[0] - center[0]).hypot(p[1] - center[1]);
        let r = radial(mid);
        if !(r.is_finite()
            && r > EPS
            && (radial(a) - r).abs() < EPS
            && (radial(b) - r).abs() < EPS
            && (a[0] - b[0]).hypot(a[1] - b[1]) > EPS)
        {
            return false;
        }
        self.line(i, a, b, false);
        self.arcs.push((
            Anchor {
                curve: i,
                intent: CENTER,
                at: center,
            },
            r,
            mid,
        ));
        true
    }

    fn scan(&mut self, i: i32, c: &Obj, steps: bool) -> Result<()> {
        let segments = c.obj("Segments")?;
        let n = segments.int("Count")?;
        let mut visible = 0;
        let mut radius = None;
        let ty = c.int("ProjectedCurveType")?;
        for j in 1..=n {
            let seg = segments.item(j)?;
            if seg.flag("Visible")? && !seg.flag("HiddenLine")? {
                visible += 1;
                if ty == 5252 && radius.is_none() {
                    radius = Some(seg.obj("Geometry")?.number("Radius")? * 10.);
                }
            }
        }
        if visible == 0 {
            self.hidden += 1;
        } else if visible < n || matches!(c.int("EdgeType")?,82689..=82694 | 82696..=82697) {
            // Avoid anchoring a witness point to a hidden or cosmetic edge.
            self.unsupported += 1;
        } else if ty == 5252 {
            let r = radius.context("No radius on circle geometry")?;
            ensure!(r.is_finite() && r > 0., "Invalid projected radius");
            self.circle(i, xy(&c.obj("CenterPoint")?)?, r);
        } else if ty == 5253 && c.int("CurveType")? == 5125 {
            if let (Some(center), Some(a), Some(mid), Some(b)) = (
                c.optional("CenterPoint")?,
                c.optional("StartPoint")?,
                c.optional("MidPoint")?,
                c.optional("EndPoint")?,
            ) && self.arc(i, xy(&center)?, xy(&a)?, xy(&mid)?, xy(&b)?)
            {
                return Ok(());
            }
            self.unsupported += 1;
        } else if matches!(ty, 5250 | 5251) {
            if let (Some(a), Some(b)) = (c.optional("StartPoint")?, c.optional("EndPoint")?) {
                self.line(
                    i,
                    xy(&a)?,
                    xy(&b)?,
                    steps && matches!(c.int("CurveType")?, 5122 | 5123),
                );
            } else {
                self.unsupported += 1;
            }
        } else {
            self.unsupported += 1;
        }
        Ok(())
    }

    fn extreme(&self, k: usize, boundary: f64) -> Option<Anchor> {
        self.anchors
            .iter()
            .filter(|a| (a.at[k] - boundary).abs() < 0.001)
            .min_by(|a, b| {
                (a.intent > END)
                    .cmp(&(b.intent > END))
                    .then_with(|| a.at[1 - k].total_cmp(&b.at[1 - k]))
            })
            .copied()
    }
}

fn point_of(intent: &Obj) -> Result<Pt> {
    if let Some(p) = intent.optional("PointOnSheet")? {
        return xy(&p);
    }
    let g = intent.obj("Geometry")?;
    let prop = match intent.int("Intent")? {
        START => "StartPoint",
        END => "EndPoint",
        CENTER => "CenterPoint",
        _ => anyhow::bail!("Not a point intent"),
    };
    xy(&g.obj(prop)?)
}

fn check_value(actual: f64, expected: f64) -> Result<()> {
    ensure!(
        actual.is_finite() && actual > 0. && (actual - expected).abs() < EPS.max(expected * 1e-7),
        "Drawing dimension value {actual} mm does not match projection {expected} mm"
    );
    Ok(())
}

// Read native references rather than caching indexes/values in attributes.
// This also recognizes hand-added associative dimensions after reload.
fn measured(projections: &mut Projections<'_>, dim: &Obj) -> Result<Key> {
    let kind = dim.int("Type")?;
    let dim = dim.interface(match kind {
        LINEAR => Dispatch::LinearGeneralDimension,
        DIAMETER => Dispatch::DiameterGeneralDimension,
        RADIUS => Dispatch::RadiusGeneralDimension,
        _ => anyhow::bail!("Unsupported dimension"),
    })?;
    let first = dim.obj(if kind == LINEAR {
        "IntentOne"
    } else {
        "Intent"
    })?;
    let curve = first.obj("Geometry")?;
    let view = curve.obj("Parent")?;
    let proj = projections
        .get(&view)?
        .context("Not an orthographic model view")?;
    let model_mm = dim.number("ModelValue")? * 10.;
    if kind == DIAMETER || kind == RADIUS {
        return Ok(proj.radial(xy(&curve.obj("CenterPoint")?)?, kind, model_mm));
    }
    let (p, q) = if let Some(second) = dim.optional("IntentTwo")? {
        ensure!(
            view.same(&second.obj("Geometry")?.obj("Parent")?)?,
            "Mixed view references"
        );
        (point_of(&first)?, point_of(&second)?)
    } else {
        (xy(&curve.obj("StartPoint")?)?, xy(&curve.obj("EndPoint")?)?)
    };
    let k = match dim.int("DimensionType")? {
        HOR => 0,
        VER => 1,
        60161 if (p[1] - q[1]).abs() < EPS => 0,
        60161 if (p[0] - q[0]).abs() < EPS => 1,
        _ => anyhow::bail!("Non-axis dimension"),
    };
    check_value(model_mm, (p[k] - q[k]).abs() / proj.signed_scale[k].abs())?;
    Ok(proj.span(k, p[k], q[k]))
}

#[derive(Debug)]
struct Proposal {
    view: i32,
    role: &'static str,
    axis: Option<usize>,
    from: Anchor,
    to: Option<Anchor>,
    position: Pt,
    value: f64,
    key: Key,
}
impl Proposal {
    fn as_json(&self) -> Value {
        json!({
            "view_index":self.view, "role":self.role,
            "dimension":match self.axis { Some(0) => "horizontal", Some(_) => "vertical", None => self.role },
            "center_mm":self.axis.is_none().then_some(self.from.at),
            "curve_index":self.from.curve, "from_mm":self.from.at,
            "second_curve_index":self.to.map(|a|a.curve), "to_mm":self.to.map(|a|a.at),
            "model_value_mm":self.value, "origin_mm":self.position
        })
    }
    fn create(&self, a: &Obj, sheet: &Obj, curves: &Obj, general: &Obj) -> Result<Obj> {
        let at = pos(a, sheet, self.position[0], self.position[1])?;
        let intent = |anchor: Anchor| {
            let curve = curves.item(anchor.curve)?;
            sheet.make(
                "CreateGeometryIntent",
                vec![curve.as_arg(), anchor.intent.into()],
            )
        };
        if let (Some(to), Some(k)) = (self.to, self.axis) {
            let (p, q) = (intent(self.from)?, intent(to)?);
            general.make(
                "AddLinear",
                vec![at.as_arg(), p.as_arg(), q.as_arg(), [HOR, VER][k].into()],
            )
        } else {
            let curve = curves.item(self.from.curve)?;
            let c = sheet.make("CreateGeometryIntent", vec![curve.as_arg()])?;
            let method = if self.role == "radius" {
                "AddRadius"
            } else {
                "AddDiameter"
            };
            general.make(method, vec![at.as_arg(), c.as_arg()])
        }
    }
}

#[derive(Default)]
struct Plan {
    pending: Vec<Proposal>,
    covered: BTreeSet<Key>,
    existing: BTreeSet<Key>,
    satisfied: usize,
    duplicates: usize,
    missing: usize,
    skipped: Vec<Value>,
}
impl Plan {
    fn submit(&mut self, p: Proposal) {
        if self.existing.contains(&p.key) {
            self.satisfied += 1;
        } else if self.covered.insert(p.key.clone()) {
            self.pending.push(p);
        } else {
            self.duplicates += 1;
        }
    }
    fn skip(&mut self, view: i32, curve: Option<i32>, reason: &str) {
        self.missing += 1;
        if self.skipped.len() < 100 {
            self.skipped
                .push(json!({"view_index":view, "curve_index":curve, "reason":reason}));
        }
    }
}

struct Frame {
    view: i32,
    projection: Projection,
    paper: Pt,
    lo: Pt,
    hi: Pt,
}

impl Frame {
    fn propose(&self, plan: &mut Plan, data: &Geometry, opts: &AutoDimension) {
        let scale = self.projection.signed_scale[0].abs();
        let mut lanes = [0usize; 2];
        let mut span = |plan: &mut Plan, k: usize, start: Anchor, end: Anchor, role| {
            let value = (start.at[k] - end.at[k]).abs() / scale;
            if value <= EPS {
                return;
            }
            let other = 1 - k;
            let mut pos = [0.; 2];
            pos[k] = (start.at[k] + end.at[k]) / 2.;
            let gap = 9. + 7. * lanes[k] as f64;
            let low = self.lo[other] - gap;
            let high = self.hi[other] + gap;
            pos[other] = if low > 5. || high > self.paper[other] - 5. {
                low.max(5.)
            } else {
                high
            };
            let before = plan.pending.len();
            plan.submit(Proposal {
                view: self.view,
                role,
                axis: Some(k),
                from: start,
                to: Some(end),
                position: pos,
                value,
                key: self.projection.span(k, start.at[k], end.at[k]),
            });
            if before != plan.pending.len() {
                lanes[k] += 1;
            }
        };
        for k in 0..2 {
            // Locate centers from the model minimum, even on a mirrored sheet.
            let mut start = data.extreme(k, self.lo[k]);
            let mut end = data.extreme(k, self.hi[k]);
            if self.projection.signed_scale[k] < 0. {
                std::mem::swap(&mut start, &mut end);
            }
            let outer = start
                .zip(end)
                .filter(|(a, b)| a.curve == b.curve && a.intent > END);
            if opts.centers.unwrap_or(true) {
                // A round outer profile uses its axis as datum.
                let datum = if let Some((a, _)) = outer {
                    data.circles
                        .iter()
                        .find(|(c, _)| c.curve == a.curve)
                        .map(|(c, _)| *c)
                } else {
                    start
                };
                for &(circle, _) in &data.circles {
                    if let Some(origin) = datum {
                        span(plan, k, origin, circle, "center");
                    } else {
                        plan.skip(
                            self.view,
                            Some(circle.curve),
                            ["no_x_datum", "no_y_datum"][k],
                        );
                    }
                }
            }
            if opts.steps.unwrap_or(false) {
                for &(axis, target) in &data.steps {
                    if axis == k
                        && target.at[k] > self.lo[k] + EPS
                        && target.at[k] < self.hi[k] - EPS
                    {
                        if let Some(origin) = start {
                            span(plan, k, origin, target, "step");
                        } else {
                            plan.skip(
                                self.view,
                                Some(target.curve),
                                ["no_x_datum", "no_y_datum"][k],
                            );
                        }
                    }
                }
            }
            if opts.overall.unwrap_or(true) && outer.is_none() {
                if let Some((a, b)) = start.zip(end) {
                    span(plan, k, a, b, "overall");
                } else {
                    plan.skip(
                        self.view,
                        None,
                        ["no_visible_x_extrema", "no_visible_y_extrema"][k],
                    );
                }
            }
        }
        if opts.diameters.unwrap_or(true) {
            for &(circle, r) in &data.circles {
                let value = r * 2. / scale;
                let position = std::array::from_fn(|k| {
                    let positive = circle.at[k] > (self.lo[k] + self.hi[k]) / 2.;
                    let offset = if positive {
                        self.hi[k] + 12.
                    } else {
                        self.lo[k] - 12.
                    };
                    offset.clamp(5., self.paper[k] - 5.)
                });
                plan.submit(Proposal {
                    view: self.view,
                    role: "diameter",
                    axis: None,
                    from: circle,
                    to: None,
                    position,
                    value,
                    key: self.projection.radial(circle.at, DIAMETER, value),
                });
            }
        }
        if opts.radii.unwrap_or(true) {
            for &(arc, r, mid) in &data.arcs {
                let value = r / scale;
                // Keep corner radii out of the diagonal lane used by circle
                // diameters, particularly near the upper paper border.
                let direction = [(mid[0] - arc.at[0]) / r, (mid[1] - arc.at[1]) / r];
                let corner = (0..2).all(|k| {
                    let edge = if direction[k] < 0. {
                        self.lo[k]
                    } else {
                        self.hi[k]
                    };
                    ((arc.at[k] - edge).abs() - r).abs() < EPS && direction[k].abs() > 0.5
                });
                let position = std::array::from_fn(|k| {
                    let extension = if corner {
                        [17., 3.][k] * direction[k].signum()
                    } else {
                        12. * direction[k]
                    };
                    (mid[k] + extension).clamp(5., self.paper[k] - 5.)
                });
                plan.submit(Proposal {
                    view: self.view,
                    role: "radius",
                    axis: None,
                    from: arc,
                    to: None,
                    position,
                    value,
                    key: self.projection.radial(arc.at, RADIUS, value),
                });
            }
        }
    }
}

pub fn auto_dimension(a: &Obj, p: AutoDimension) -> Result<Value> {
    let (doc, s) = sheet(a, &p.document_id, &p.sheet)?;
    let views = s.obj("DrawingViews")?;
    let ids = p.select(views.int("Count")?)?;
    let tg = a.obj("TransientGeometry")?;
    let mut projections = Projections::new(&tg);
    let dims = s.obj("DrawingDimensions")?;
    let general = dims.obj("GeneralDimensions")?;
    let paper = [s.number("Width")? * 10., s.number("Height")? * 10.];
    ensure!(
        paper.iter().all(|v| (10.0..=1e6).contains(v)),
        "Invalid sheet size"
    );
    let mut plan = Plan::default();
    let mut unknown = 0;
    let count = dims.int("Count")?;
    ensure!(
        count <= 2000,
        "Select a sheet with at most 2000 existing dimensions"
    );
    for i in 1..=count {
        let d = dims.item(i)?;
        if matches!(d.int("Type")?, LINEAR | DIAMETER | RADIUS) {
            if d.flag("Attached")?
                && !d.flag("ModelValueOverridden")?
                && let Ok(key) = measured(&mut projections, &d)
            {
                plan.existing.insert(key);
            } else {
                unknown += 1;
            }
        }
    }
    let mut view_rows = vec![];
    let mut scanned = 0;
    let mut sets = BTreeMap::new();
    for i in ids {
        let v = views.item(i)?;
        let Some(projection) = projections
            .get(&v)
            .with_context(|| format!("Cannot resolve projection for view {i}"))?
        else {
            plan.skip(i, None, "non_orthographic_or_excluded_view");
            continue;
        };
        let curves = v.obj("DrawingCurves")?;
        let n = curves.int("Count")?;
        scanned += n;
        ensure!(
            scanned <= 10000,
            "Select fewer views for one scan (10000 curve limit)"
        );
        let mut data = Geometry::default();
        for j in 1..=n {
            data.scan(j, &curves.item(j)?, p.steps.unwrap_or(false))
                .with_context(|| {
                    format!("Failed to inspect visible geometry in view {i}, curve {j}")
                })?;
        }
        let center = xy(&v.obj("Center")?)?;
        let half = [v.number("Width")? * 5., v.number("Height")? * 5.];
        let frame = Frame {
            view: i,
            projection,
            paper,
            lo: std::array::from_fn(|k| center[k] - half[k]),
            hi: std::array::from_fn(|k| center[k] + half[k]),
        };
        let before = plan.pending.len();
        frame.propose(&mut plan, &data, &p);
        view_rows.push(json!({"view_index":i, "name":v.text("Name")?, "curves":n,
            "hidden_curves":data.hidden, "unsupported_or_partial_curves":data.unsupported,
            "visible_circles":data.circles.len(), "visible_arcs":data.arcs.len(),
            "planned":plan.pending.len()-before}));
        sets.insert(i, curves);
    }
    drop(projections);
    let planned = plan.pending.len();
    let limit = p.max_dimensions.unwrap_or(128);
    let mut result = json!({
        "preview":p.preview, "planned":planned, "created":0, "sheet_dimensions":count,
        "existing_matches":plan.satisfied, "unclassified_existing":unknown,
        "duplicates_omitted":plan.duplicates, "views":view_rows, "skipped":plan.skipped,
        "skipped_count":plan.missing, "max_dimensions":limit, "over_limit":planned>limit,
        "items":plan.pending.iter().take(limit).map(Proposal::as_json).collect::<Vec<_>>(),
        "scope":"Visible orthographic edges, full circles and circular arcs on this sheet. Review hidden, freeform, threaded, depth and specialty features manually."
    });
    if p.preview {
        return Ok(result);
    }
    ensure!(
        planned <= limit,
        "{planned} proposals exceed max_dimensions={limit}. Select fewer views or dimension categories."
    );
    if planned == 0 {
        return Ok(json!({"committed":false,"result":result}));
    }
    transaction(a, &doc, "MCP automatic drawing dimensions", || {
        let mut created = Vec::with_capacity(planned);
        for proposal in &plan.pending {
            let curves = sets.get(&proposal.view).context("Missing drawing curves")?;
            let dim = proposal.create(a, &s, curves, &general).with_context(|| {
                format!(
                    "Cannot dimension view {} {} at curve {}",
                    proposal.view, proposal.role, proposal.from.curve
                )
            })?;
            created.push(dim);
        }
        s.call("Update", vec![])?;
        result["layout"] = super::avoid::arrange_new(a, &s, &created)?;
        s.call("Update", vec![])?;
        let total = dims.int("Count")?;
        ensure!(
            total == count + planned as i32,
            "Drawing dimension count changed unexpectedly"
        );
        // Re-read the model transformations after Inventor has updated the sheet.
        let mut after = Projections::new(&tg);
        for (i, (d, item)) in created.iter().zip(&plan.pending).enumerate() {
            ensure!(
                d.flag("Attached")? && !d.flag("ModelValueOverridden")?,
                "Dimension {} is detached or its value is overridden",
                i + 1
            );
            check_value(d.number("ModelValue")? * 10., item.value).with_context(|| {
                format!(
                    "View {}, {} dimension on curve {}",
                    item.view, item.role, item.from.curve
                )
            })?;
            ensure!(
                measured(&mut after, d).with_context(|| format!(
                    "Cannot verify native {} references in view {}",
                    item.role, item.view
                ))? == item.key,
                "Created dimension {} no longer measures the selected geometry",
                i + 1
            );
            let text = d.obj("Text")?;
            result["items"][i]["origin_mm"] = json!(xy(&text.obj("Origin")?)?);
            result["items"][i]["display"] = json!(text.text("Text")?);
            result["items"][i]["attached"] = json!(true);
        }
        result["sheet_dimensions"] = json!(total);
        result["created"] = json!(planned);
        Ok(result)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn opts() -> AutoDimension {
        serde_json::from_value(json!({"document_id":"drawing", "sheet":"Sheet:1", "preview":true}))
            .unwrap()
    }

    fn plate() -> (Frame, Geometry) {
        let frame = Frame {
            view: 1,
            paper: [420., 297.],
            lo: [20., 40.],
            hi: [60., 60.],
            projection: Projection::derive(
                "plate".into(),
                [20., 40.],
                [[25., 40.], [20., 45.], [20., 40.]],
                0.5,
            )
            .unwrap(),
        };
        let mut data = Geometry::default();
        data.line(1, [20., 40.], [60., 40.], true);
        data.line(2, [60., 40.], [60., 60.], true);
        data.line(3, [60., 60.], [20., 60.], true);
        data.line(4, [20., 60.], [20., 40.], true);
        data.circle(5, [30., 45.], 2.);
        (frame, data)
    }

    #[test]
    fn auto_dimensions_are_scaled_and_idempotent() {
        let (frame, data) = plate();
        let mut plan = Plan::default();
        frame.propose(&mut plan, &data, &opts());
        let mut values = plan.pending.iter().map(|p| p.value).collect::<Vec<_>>();
        values.sort_by(f64::total_cmp);
        assert_eq!(values, [8., 10., 20., 40., 80.]);
        assert_eq!(plan.missing, 0);
        let mut retry = Plan {
            existing: plan.covered,
            ..Plan::default()
        };
        frame.propose(&mut retry, &data, &opts());
        assert_eq!(retry.satisfied, 5);
        assert!(retry.pending.is_empty());
    }

    #[test]
    fn auto_dimensions_use_signed_axes_not_just_equal_values() {
        let (frame, data) = plate();
        let mut plan = Plan::default();
        frame.propose(&mut plan, &data, &opts());
        let mut mirrored = Frame { view: 2, ..frame };
        mirrored.projection.origin[0] = 60.;
        mirrored.projection.signed_scale[0] = -0.5;
        let (_, mut other) = plate();
        other.circles.clear();
        other.circle(6, [50., 45.], 2.);
        mirrored.propose(&mut plan, &other, &opts());
        assert_eq!(plan.duplicates, 5);
        mirrored.projection.axes = [0, 2];
        mirrored.propose(&mut plan, &other, &opts());
        // Only model X was covered, despite identical lengths on model Z.
        assert_eq!(plan.pending.len(), 8);
        mirrored.projection.source = "different_model".into();
        mirrored.propose(&mut plan, &other, &opts());
        assert_eq!(plan.pending.len(), 13);
    }

    #[test]
    fn auto_rows_keep_separate_diameters_and_shared_baseline() {
        let (frame, mut data) = plate();
        data.circle(6, [40., 45.], 2.);
        data.circle(7, [40., 45.], 2.);
        data.circle(8, [30., 45.], 3.);
        let mut plan = Plan::default();
        frame.propose(&mut plan, &data, &opts());
        let count = |role| plan.pending.iter().filter(|p| p.role == role).count();
        assert_eq!(count("diameter"), 3);
        assert_eq!(count("center"), 3);
        assert_eq!(count("overall"), 2);
    }

    #[test]
    fn auto_round_profile_uses_center_and_omits_linear_diameter() {
        let (mut frame, _) = plate();
        frame.hi[0] = 40.;
        let mut data = Geometry::default();
        data.circle(1, [30., 50.], 10.);
        data.circle(2, [30., 50.], 4.);
        data.circle(3, [36., 50.], 1.);
        let mut plan = Plan::default();
        frame.propose(&mut plan, &data, &opts());
        assert_eq!(plan.pending.len(), 4);
        assert_eq!(plan.pending[0].role, "center");
        assert_eq!(plan.pending[0].value, 12.);
        assert!(plan.pending[1..].iter().all(|p| p.role == "diameter"));
    }

    #[test]
    fn auto_steps_do_not_turn_partial_geometry_into_overall_dimensions() {
        let (mut frame, mut data) = plate();
        frame.hi[0] = 65.;
        data.line(6, [40., 47.], [40., 58.], true);
        let mut plan = Plan::default();
        let options = AutoDimension {
            steps: Some(true),
            centers: Some(false),
            diameters: Some(false),
            ..opts()
        };
        frame.propose(&mut plan, &data, &options);
        assert_eq!(plan.missing, 1);
        assert_eq!(plan.skipped[0]["reason"], "no_visible_x_extrema");
        assert!(
            plan.pending
                .iter()
                .any(|p| p.role == "step" && p.value == 40.)
        );
        assert!(
            !plan
                .pending
                .iter()
                .any(|p| p.role == "overall" && p.axis == Some(0))
        );
    }

    #[test]
    fn auto_arc_radius_uses_center_not_chord_and_keeps_concentric_diameters() {
        let (frame, mut data) = plate();
        // Concentric R8 arc and Ø8 circle at 1:2 scale.
        assert!(data.arc(6, [30., 45.], [26., 45.], [30., 49.], [34., 45.]));
        assert!(data.arc(7, [30., 45.], [34., 45.], [30., 49.], [26., 45.]));
        assert!(!data.arc(8, [30., 45.], [26., 45.], [30., 48.], [34., 45.]));
        assert!(!data.arc(9, [30., 45.], [26., 45.], [30., 49.], [26., 45.]));
        let mut plan = Plan::default();
        frame.propose(&mut plan, &data, &opts());
        let arcs = plan
            .pending
            .iter()
            .filter(|p| p.role == "radius")
            .collect::<Vec<_>>();
        assert_eq!(arcs.len(), 1);
        assert_eq!(arcs[0].value, 8.);
        assert_eq!(arcs[0].as_json()["center_mm"], json!([30., 45.]));
        assert!(
            plan.pending
                .iter()
                .any(|p| p.role == "diameter" && p.value == 8.)
        );
        let mut no_arcs = Plan::default();
        frame.propose(
            &mut no_arcs,
            &data,
            &AutoDimension {
                radii: Some(false),
                ..opts()
            },
        );
        assert_eq!(no_arcs.pending.len(), 5);
    }

    #[test]
    fn auto_rejects_ambiguous_views_and_invalid_guards() {
        assert!(
            Projection::derive("iso".into(), [0.; 2], [[7., 7.], [-7., 7.], [0., 10.]], 1.)
                .is_none()
        );
        assert!(
            Projection::derive("bad".into(), [0.; 2], [[10., 10.], [0., 0.], [0., 0.]], 1.)
                .is_none()
        );
        let mut p = opts();
        assert_eq!(p.select(3).unwrap(), vec![1, 2, 3]);
        for bad in [vec![], vec![0], vec![1, 1], vec![4]] {
            p.views = Some(bad);
            assert!(p.select(3).is_err());
        }
        p.views = None;
        p.max_dimensions = Some(257);
        assert!(p.select(3).is_err());
        assert!(check_value(12.3, 12.4).is_err());
        assert!(check_value(f64::NAN, 1.).is_err());
    }
}
