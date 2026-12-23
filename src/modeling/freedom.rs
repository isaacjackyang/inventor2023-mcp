//! Infinitesimal freedom of a planar, indexed sketch at the supplied coordinates.
//! Explicit constraints must already hold. Never move points to hide a mismatch.
use super::*;
mod handle_dimensions;
mod handle_dof;
use handle_dof::FitAxis;
mod planar_splines;
mod spline_spec;
pub(in crate::modeling) use spline_spec::FitMethod;
use spline_spec::{ControlSpec, FitSpline};
mod spatial_dof;
pub use spatial_dof::*;
mod alignment;
mod conics;
use conics::ConicRef;
pub(super) use conics::stationary;
pub(super) use elliptical_arc::arc_length;
mod ellipse;
mod ellipse_links;
use ellipse_links::Families;
pub(in crate::modeling) use ellipse_links::verify_radius_source;
mod elliptical_arc;
use elliptical_arc::{EllipseTrim, EndCurve};
mod planar;
use ellipse::IndexedEllipse;
mod round;
pub use planar::DimensionStrategy;
pub use round::RoundRef;
mod native;
pub use native::*;
use serde::Serialize;

request!(IndexedCircle {
    center: usize,
    radius_mm: f64
});
request!(IndexedArc{center:usize,start:usize,end:usize,counterclockwise:Option<bool>});
request!(SketchNetwork{
    /// Coordinates in the sketch frame. All point, line and circle indices start at 1.
    points_mm:Vec<P2>,
    /// Each line reuses two point indices, including at shared vertices.
    lines:Option<Vec<[usize;2]>>,
    /// 1-based line indices excluded from model profiles. They still participate in all constraints.
    construction_lines:Option<Vec<usize>>,
    circles:Option<Vec<IndexedCircle>>,
    /// Full ellipses and elliptical arcs. Use point indices for centers and optional arc endpoints.
    ellipses:Option<Vec<IndexedEllipse>>,
    /// Reuse a point index for a shared center or endpoint.
    arcs:Option<Vec<IndexedArc>>,
    /// Open control splines as one-based ID arrays or {points,closed,construction}. Do not repeat the seam point.
    control_splines:Option<Vec<ControlSpec>>,
    /// Interpolating splines with shared point IDs and optional tangent handles.
    fit_splines:Option<Vec<FitSpline>>,
    /// Constraints at the current geometry. Distance and radius dimensions capture current values.
    constraints:Option<Vec<SketchRule>>,
    /// Angular prefers included angles between connected lines and lengths. Cartesian is the default.
    dimension_strategy:Option<DimensionStrategy>
});
request!(ConstrainedSketch{
    name:String, plane:Option<String>,face:Option<FaceRef>,network:SketchNetwork,
    /// Apply the independent constraints proposed by inventor_sketch_dof. Default false.
    auto_complete:Option<bool>,
    /// Optional ASCII parameter prefix. Dimensions are named prefix_1, prefix_2, etc.
    parameter_prefix:Option<String>
});
#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum SketchRule {
    /// Ground an entire control spline including all its shared points.
    GroundSpline {
        spline: usize,
    },
    /// Ground a handle and its shared fit vertex. Point is the 1-based local fit slot.
    GroundFitHandle {
        spline: usize,
        point: usize,
    },
    /// Parallel (default) or perpendicular. At least one axis must be a tangent handle.
    FitHandleRelation {
        axes: [FitAxis; 2],
        #[serde(default)]
        perpendicular: bool,
    },
    /// Angle from either a line or an active fit handle to the other axis.
    /// The handle ray follows the fit order. Reverse either ray to choose a quadrant.
    FitHandleAngle {
        axes: [FitAxis; 2],
        reverse: Option<[bool; 2]>,
    },
    /// Capture the current full handle length in mm. Ground all fit vertices.
    /// The length is only known after Inventor creates the spline.
    FitHandleLength {
        spline: usize,
        point: usize,
    },
    GroundFitSpline {
        spline: usize,
    },
    /// Tangent at one shared endpoint. Pair an elliptical arc with another arc, or an open control spline with a line, arc or open control spline.
    TangentEnds {
        curves: [EndCurve; 2],
    },
    /// Fix the supporting ellipse (center, axes and radii). Arc ends still slide.
    GroundEllipse {
        ellipse: usize,
    },
    EllipseRadius {
        ellipse: usize,
        major: bool,
    },
    /// One of two radius links from a retained arc to its construction parent. Also supply ellipse_axes with parallel major axes. Source may have driving or reference dimensions.
    LinkedEllipseRadius {
        source: usize,
        ellipse: usize,
        major: bool,
    },
    /// Angle of the major axis from positive X modulo 180 deg. Adds two dimensioned construction rays.
    EllipseAngle {
        ellipse: usize,
    },
    EllipseHorizontal {
        ellipse: usize,
        major: bool,
    },
    EllipseVertical {
        ellipse: usize,
        major: bool,
    },
    EllipseParallel {
        ellipse: usize,
        major: bool,
        line: usize,
    },
    EllipsePerpendicular {
        ellipse: usize,
        major: bool,
        line: usize,
    },
    /// Align the selected ellipse or elliptical arc axis with the infinite line through both endpoints.
    EllipseCollinear {
        ellipse: usize,
        major: bool,
        line: usize,
    },
    /// Selected axes must be parallel and pass through both centers. One axis choice per ellipse.
    CollinearEllipseAxes {
        ellipses: [usize; 2],
        major: [bool; 2],
    },
    /// Reflect two full ellipses or two elliptical arcs across a sketch line, including the trimmed sweeps.
    SymmetricEllipses {
        ellipses: [usize; 2],
        axis: usize,
    },
    /// Reflect two circular arcs across a sketch line, including the trimmed sweeps.
    SymmetricArcs {
        arcs: [usize; 2],
        axis: usize,
    },
    EllipseAxes {
        ellipses: [usize; 2],
        major: [bool; 2],
        perpendicular: bool,
    },
    OnEllipse {
        point: usize,
        ellipse: usize,
    },
    TangentEllipse {
        line: usize,
        ellipse: usize,
    },
    Ground {
        point: usize,
    },
    Horizontal {
        line: usize,
    },
    Vertical {
        line: usize,
    },
    Parallel {
        lines: [usize; 2],
    },
    Perpendicular {
        lines: [usize; 2],
    },
    EqualLength {
        lines: [usize; 2],
    },
    HorizontalAlign {
        points: [usize; 2],
    },
    VerticalAlign {
        points: [usize; 2],
    },
    Midpoint {
        point: usize,
        line: usize,
    },
    OnLine {
        point: usize,
        line: usize,
    },
    OnCircle {
        point: usize,
        circle: usize,
    },
    Tangent {
        line: usize,
        circle: usize,
    },
    OnArc {
        point: usize,
        arc: usize,
    },
    ArcMidpoint {
        point: usize,
        arc: usize,
    },
    TangentArc {
        line: usize,
        arc: usize,
    },
    /// A single isolated tangency on two conics. Include at least one ellipse or elliptical arc. Both arc sweeps must include the contact.
    TangentConics {
        curves: [ConicRef; 2],
    },
    TangentCurves {
        curves: [RoundRef; 2],
    },
    EqualCurveRadius {
        curves: [RoundRef; 2],
    },
    ArcLength {
        arc: usize,
    },
    EqualRadius {
        circles: [usize; 2],
    },
    Distance {
        points: [usize; 2],
    },
    DistanceX {
        points: [usize; 2],
    },
    DistanceY {
        points: [usize; 2],
    },
    Radius {
        circle: usize,
    },
    ArcRadius {
        arc: usize,
    },
    Diameter {
        circle: usize,
    },
    ArcDiameter {
        arc: usize,
    },
    Collinear {
        lines: [usize; 2],
    },
    SymmetricPoints {
        points: [usize; 2],
        axis: usize,
    },
    SymmetricLines {
        lines: [usize; 2],
        axis: usize,
    },
    SymmetricCircles {
        circles: [usize; 2],
        axis: usize,
    },
    /// Angle between directed lines. Optionally reverse either ray to select the dimension quadrant.
    Angle {
        lines: [usize; 2],
        reverse: Option<[bool; 2]>,
    },
    /// Middle point is the vertex. Rays point toward the first and third points.
    ThreePointAngle {
        points: [usize; 3],
        reverse: Option<[bool; 2]>,
    },
    PointOffset {
        point: usize,
        line: usize,
        linear_diameter: Option<bool>,
    },
    /// Perpendicular spacing. Also enforces parallelism.
    LineOffset {
        lines: [usize; 2],
        linear_diameter: Option<bool>,
    },
}

use SketchRule::*;
type Row = Vec<f64>;
const FIT: f64 = 1e-7;
const RANK: f64 = 1e-9;

fn index<T>(items: &[T], id: usize) -> Result<&T> {
    items
        .get(id.wrapping_sub(1))
        .with_context(|| format!("Invalid index {id}, expected 1..={}", items.len()))
}
fn minus(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}
fn scale(a: P2, k: f64) -> P2 {
    [a[0] * k, a[1] * k]
}
fn rot(a: P2) -> P2 {
    [-a[1], a[0]]
}
fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn len(a: P2) -> f64 {
    a[0].hypot(a[1])
}
fn unit(a: P2) -> Result<P2> {
    let l = len(a);
    ensure!(l > FIT, "Coincident or degenerate points");
    Ok(scale(a, l.recip()))
}
fn diff(a: Row, b: Row) -> Row {
    a.into_iter().zip(b).map(|(x, y)| x - y).collect()
}
fn norm(a: &Row) -> f64 {
    a.iter().map(|x| x * x).sum::<f64>().sqrt()
}

#[derive(Default)]
struct Basis(Vec<Row>);
impl Basis {
    // Two passes of modified Gram-Schmidt. Normalize input rows to remove equation scale.
    fn remainder(&self, mut v: Row) -> Row {
        let length = norm(&v);
        if length == 0. {
            return v;
        }
        for x in &mut v {
            *x /= length;
        }
        for _ in 0..2 {
            for q in &self.0 {
                let projection = q.iter().zip(&v).map(|(x, y)| x * y).sum::<f64>();
                if projection != 0. {
                    for (x, y) in v.iter_mut().zip(q) {
                        *x -= projection * y;
                    }
                }
            }
        }
        v
    }
    fn insert(&mut self, rows: Vec<Row>) -> bool {
        let start = self.0.len();
        for row in rows {
            let mut residual = self.remainder(row);
            let n = norm(&residual);
            if n <= RANK {
                self.0.truncate(start);
                return false;
            }
            for v in &mut residual {
                *v /= n;
            }
            self.0.push(residual);
        }
        true
    }
}

struct Plan {
    variables: usize,
    intrinsic: usize,
    families: Families,
    rank: usize,
    dependent: Vec<usize>,
    mobile: Vec<Value>,
    spline_mobile: Vec<Value>,
    fit_spline_mobile: Vec<Value>,
    suggestions: Vec<SketchRule>,
    remaining: usize,
}
impl Plan {
    fn report(&self) -> Value {
        json!({"variables":self.variables,"intrinsic_rank":self.intrinsic,"rank":self.rank,
        "degrees_of_freedom":self.variables-self.rank,"mobile":self.mobile,"spline_mobile":self.spline_mobile,"fit_spline_mobile":self.fit_spline_mobile,
        "dependent_constraints":self.dependent,"suggestions":self.suggestions,
        "remaining_after_suggestions":self.remaining,
        "scope":"First-order local mobility at the supplied coordinates, including rigid motion. Dependent rows may indicate singular geometry. No global rigidity or unique solution is implied."})
    }
}

impl SketchNetwork {
    fn lines(&self) -> &[[usize; 2]] {
        self.lines.as_deref().unwrap_or_default()
    }
    fn circles(&self) -> &[IndexedCircle] {
        self.circles.as_deref().unwrap_or_default()
    }
    fn arcs(&self) -> &[IndexedArc] {
        self.arcs.as_deref().unwrap_or_default()
    }
    fn rules(&self) -> &[SketchRule] {
        self.constraints.as_deref().unwrap_or_default()
    }
    fn n(&self) -> usize {
        2 * self.points_mm.len()
            + self.circles().len()
            + 3 * self.ellipses().len()
            + 2 * handle_dof::count(self.fits())
    }
    fn point(&self, id: usize) -> Result<P2> {
        Ok(*index(&self.points_mm, id)?)
    }
    fn line(&self, id: usize) -> Result<[usize; 2]> {
        Ok(*index(self.lines(), id)?)
    }
    fn circle(&self, id: usize) -> Result<&IndexedCircle> {
        index(self.circles(), id)
    }
    fn vector(&self, [a, b]: [usize; 2]) -> Result<P2> {
        Ok(minus(self.point(b)?, self.point(a)?))
    }
    fn gradient(&self, parts: &[(usize, P2)]) -> Result<Row> {
        let mut g = vec![0.; self.n()];
        for &(i, d) in parts {
            self.point(i)?;
            for j in 0..2 {
                g[(i - 1) * 2 + j] += d[j];
            }
        }
        Ok(g)
    }
    fn pair(&self, [a, b]: [usize; 2], d: P2) -> Result<Row> {
        self.gradient(&[(a, scale(d, -1.)), (b, d)])
    }
    fn length(&self, pts: [usize; 2]) -> Result<Row> {
        self.pair(pts, unit(self.vector(pts)?)?)
    }
    fn radius(&self, c: usize) -> Result<Row> {
        self.circle(c)?;
        let mut r = vec![0.; self.n()];
        r[self.points_mm.len() * 2 + c - 1] = 1.;
        Ok(r)
    }
    fn rows(&self, rule: SketchRule) -> Result<Vec<Row>> {
        let x = [1., 0.];
        let y = [0., 1.];
        let fits = |error: f64| -> Result<()> {
            ensure!(
                error.abs() <= FIT,
                "Input does not satisfy {rule:?}, residual {error}"
            );
            Ok(())
        };
        let row = match rule {
            GroundSpline { spline } => {
                return self.ground_vertices(index(self.controls(), spline)?.points());
            }
            FitHandleLength { spline, point } => self.handle_span_row(spline, point)?,
            GroundFitSpline { spline } => return self.handles().ground(spline, None),
            GroundFitHandle { spline, point } => return self.handles().ground(spline, Some(point)),
            FitHandleRelation {
                axes,
                perpendicular,
            } => {
                return self
                    .handles()
                    .relation(axes, perpendicular, self.lines(), &self.points_mm);
            }
            EllipseCollinear { .. }
            | CollinearEllipseAxes { .. }
            | SymmetricEllipses { .. }
            | SymmetricArcs { .. } => return self.alignment(rule),
            GroundEllipse { .. }
            | EllipseRadius { .. }
            | LinkedEllipseRadius { .. }
            | EllipseAngle { .. }
            | EllipseHorizontal { .. }
            | EllipseVertical { .. }
            | EllipseParallel { .. }
            | EllipsePerpendicular { .. }
            | EllipseAxes { .. }
            | OnEllipse { .. } => return self.ellipse_rows(rule),
            TangentEnds { .. } | TangentConics { .. } | TangentEllipse { .. } => {
                self.joint(rule)?.row
            }
            Ground { point } => {
                return Ok(vec![
                    self.gradient(&[(point, x)])?,
                    self.gradient(&[(point, y)])?,
                ]);
            }
            Horizontal { line } => {
                return self.rows(HorizontalAlign {
                    points: self.line(line)?,
                });
            }
            Vertical { line } => {
                return self.rows(VerticalAlign {
                    points: self.line(line)?,
                });
            }
            HorizontalAlign { points }
            | VerticalAlign { points }
            | DistanceX { points }
            | DistanceY { points } => {
                let v = self.vector(points)?;
                unit(v)?;
                let axis = if matches!(rule, VerticalAlign { .. } | DistanceX { .. }) {
                    x
                } else {
                    y
                };
                let value = dot(v, axis);
                if matches!(rule, HorizontalAlign { .. } | VerticalAlign { .. }) {
                    fits(value)?;
                } else {
                    ensure!(value.abs() > FIT, "Zero projected distance, use alignment");
                }
                self.pair(points, axis)?
            }
            Distance { points } => self.length(points)?,
            Radius { circle } | Diameter { circle } => self.radius(circle)?,
            ArcRadius { arc } | ArcDiameter { arc } => {
                let a = index(self.arcs(), arc)?;
                self.length([a.center, a.start])?
            }
            EqualRadius { circles: [a, b] } => {
                fits(self.circle(a)?.radius_mm - self.circle(b)?.radius_mm)?;
                diff(self.radius(a)?, self.radius(b)?)
            }
            Parallel { lines: [i, j] }
            | Perpendicular { lines: [i, j] }
            | EqualLength { lines: [i, j] } => {
                let (a, b) = (self.line(i)?, self.line(j)?);
                let (u, v) = (self.vector(a)?, self.vector(b)?);
                if matches!(rule, EqualLength { .. }) {
                    fits(len(u) - len(v))?;
                    diff(self.length(a)?, self.length(b)?)
                } else {
                    let (un, vn) = (unit(u)?, unit(v)?);
                    fits(dot(
                        if matches!(rule, Parallel { .. }) {
                            rot(un)
                        } else {
                            un
                        },
                        vn,
                    ))?;
                    // Difference of angular velocities, independent of line orientation.
                    diff(
                        self.pair(a, scale(rot(un), 1. / len(u)))?,
                        self.pair(b, scale(rot(vn), 1. / len(v)))?,
                    )
                }
            }
            Angle { .. } | ThreePointAngle { .. } | FitHandleAngle { .. } => {
                self.angle_row(rule)?
            }
            SymmetricPoints { .. } | SymmetricLines { .. } | SymmetricCircles { .. } => {
                return self.symmetry_rows(rule);
            }
            Collinear { lines: [a, b] } => {
                ensure!(a != b, "Use different lines");
                let first = self.line(a)?;
                let mut rows = vec![];
                for point in self.line(b)? {
                    if !first.contains(&point) {
                        let (v, g) = self.offset(a, point)?;
                        fits(v)?;
                        rows.push(g);
                    }
                }
                return Ok(rows);
            }
            PointOffset { .. } | LineOffset { .. } => {
                let (line, point, _) = self.offset_point(rule)?;
                let (distance, g) = self.offset(line, point)?;
                ensure!(
                    distance.abs() > FIT,
                    "Zero offset. Use on_line or collinear"
                );
                if let LineOffset { lines, .. } = rule {
                    let mut rows = self.rows(Parallel { lines })?;
                    rows.push(g);
                    return Ok(rows);
                }
                g
            }
            Midpoint { point, line } => {
                let [a, b] = self.line(line)?;
                let mid = minus(self.point(point)?, self.point(a)?);
                fits(len(minus(mid, scale(self.vector([a, b])?, 0.5))))?;
                let row = |axis| {
                    self.gradient(&[
                        (point, axis),
                        (a, scale(axis, -0.5)),
                        (b, scale(axis, -0.5)),
                    ])
                };
                return Ok(vec![row(x)?, row(y)?]);
            }
            OnCircle { point, circle } => {
                let c = self.circle(circle)?;
                let radial = [c.center, point];
                fits(len(self.vector(radial)?) - c.radius_mm)?;
                diff(self.length(radial)?, self.radius(circle)?)
            }
            OnLine { point, line } => {
                let (d, g) = self.offset(line, point)?;
                fits(d)?;
                g
            }
            OnArc { point, arc } | ArcMidpoint { point, arc } => {
                return self.arc_incidence(arc, point, matches!(rule, ArcMidpoint { .. }));
            }
            Tangent { .. } | TangentArc { .. } | TangentCurves { .. } => self.joint(rule)?.row,
            EqualCurveRadius { curves } => self.equal_round(curves)?,
            ArcLength { arc } => self.arc_length_row(arc)?,
        };
        Ok(vec![row])
    }
}

impl SketchNetwork {
    fn plan(&self) -> Result<Plan> {
        let n = self.n();
        ensure!(
            (1..=96).contains(&self.points_mm.len())
                && self.circles().len() <= 32
                && self.ellipses().len() <= 16
                && self.lines().len() + self.arcs().len() <= 128
                && self.rules().len() <= 256,
            "Use 1-96 points, up to 32 circles, 16 ellipses, 128 lines and arcs combined and 256 constraints"
        );
        for (i, &point) in self.points_mm.iter().enumerate() {
            check::coord(point)?;
            for &other in &self.points_mm[..i] {
                ensure!(
                    len(minus(point, other)) > FIT,
                    "Repeated point at index {}, reuse a shared index",
                    i + 1
                );
            }
        }
        let mut seen = HashSet::new();
        let mut construction = HashSet::new();
        for &id in self.construction_lines.iter().flatten() {
            self.line(id)?;
            ensure!(construction.insert(id), "Duplicate construction line {id}");
        }
        for &[a, b] in self.lines() {
            unit(self.vector([a, b])?)?;
            ensure!(seen.insert([a.min(b), a.max(b)]), "Duplicate line");
        }
        for (i, c) in self.circles().iter().enumerate() {
            self.point(c.center)?;
            positive(c.radius_mm)?;
            ensure!(
                !self.circles()[..i]
                    .iter()
                    .any(|a| a.center == c.center && (a.radius_mm - c.radius_mm).abs() <= FIT),
                "Duplicate circle"
            );
        }
        let mut families = self.validate_ellipses()?;
        let lifted = |i| {
            let [x, y] = self.point(i)?;
            Ok([x, y, 0.])
        };
        spline_spec::validate_controls(self.controls(), lifted)?;
        spline_spec::validate_fits(self.fits(), false, lifted)?;
        let mut basis = Basis::default();
        for (i, a) in self.arcs().iter().enumerate() {
            let start = [a.center, a.start];
            let end = [a.center, a.end];
            ensure!(a.start != a.end, "Use a circle instead of a full arc");
            let r = len(self.vector(start)?);
            positive(r)?;
            ensure!(
                (r - len(self.vector(end)?)).abs() <= FIT,
                "Arc {} endpoints require the same radius",
                i + 1
            );
            let directed = |a: &IndexedArc| {
                if a.counterclockwise.unwrap_or(true) {
                    [a.center, a.start, a.end]
                } else {
                    [a.center, a.end, a.start]
                }
            };
            ensure!(
                !self.arcs()[..i]
                    .iter()
                    .any(|other| directed(other) == directed(a)),
                "Duplicate arc"
            );
            basis.insert(vec![diff(self.length(start)?, self.length(end)?)]);
        }
        self.ellipse_intrinsic(&mut basis, &mut families)?;
        let intrinsic = basis.0.len();
        let mut dependent = vec![];
        for (i, &rule) in self.rules().iter().enumerate() {
            let rows = self
                .rows(rule)
                .with_context(|| format!("Constraint {}", i + 1))?;
            // Even a partly dependent user rule may constrain one additional direction.
            let mut redundant = false;
            for (j, row) in rows.into_iter().enumerate() {
                // Line offset implies parallelism, which may already be explicit.
                if !(basis.insert(vec![row]) || j == 0 && matches!(rule, LineOffset { .. })) {
                    redundant = true;
                }
            }
            if redundant {
                dependent.push(i + 1);
            }
        }
        let rank = basis.0.len();
        let mut mobile = vec![];
        let free = |i: usize| {
            let mut row = vec![0.; n];
            row[i] = 1.;
            norm(&basis.remainder(row)) > RANK
        };
        for i in 0..self.points_mm.len() {
            let (x, y) = (free(2 * i), free(2 * i + 1));
            if x || y {
                mobile.push(json!({"point":i+1,"x":x,"y":y}));
            }
        }
        for i in 0..self.circles().len() {
            if free(2 * self.points_mm.len() + i) {
                mobile.push(json!({"circle":i+1,"radius":true}));
            }
        }
        for ellipse in 1..=self.ellipses().len() {
            let base = self.ellipse_base(ellipse);
            let (major, minor, rotation) = (free(base), free(base + 1), free(base + 2));
            if major || minor || rotation {
                mobile.push(json!({"ellipse":ellipse,"major_radius":major,"minor_radius":minor,"rotation":rotation}));
            }
        }
        let (spline_mobile, fit_spline_mobile) = self.spline_mobility(&basis)?;
        let mut suggestions = vec![];
        for (i, f) in self.fits().iter().enumerate() {
            for h in &f.handles {
                let rule = GroundFitHandle {
                    spline: i + 1,
                    point: h.point,
                };
                if basis.0.len() < n && basis.insert(self.rows(rule)?) {
                    suggestions.push(rule);
                }
            }
        }
        let grounded_handle = self
            .rules()
            .iter()
            .chain(&suggestions)
            .find_map(|r| match *r {
                GroundFitHandle { spline, point } => {
                    Some(self.fits()[spline - 1].points[point - 1])
                }
                _ => None,
            });
        let mut propose = |rule: SketchRule| -> Result<()> {
            if basis.0.len() < n && basis.insert(self.rows(rule)?) {
                suggestions.push(rule);
            }
            Ok(())
        };
        // Ground one point only when no anchor was supplied. Prefer sketch origin.
        let anchor = self
            .rules()
            .iter()
            .find_map(|r| {
                if let GroundSpline { spline } = *r {
                    return Some(self.controls()[spline - 1].points()[0]);
                }
                if let GroundFitSpline { spline } = *r {
                    return Some(self.fits()[spline - 1].points[0]);
                }
                if let GroundEllipse { ellipse } = *r {
                    return Some(self.ellipses()[ellipse - 1].center);
                }
                if let Ground { point } = *r {
                    Some(point)
                } else {
                    None
                }
            })
            .or(grounded_handle)
            .unwrap_or_else(|| {
                self.points_mm
                    .iter()
                    .position(|&p| p == [0., 0.])
                    .unwrap_or(0)
                    + 1
            });
        // A trimmed open arc may share an end with a child whose two
        // radii depend on the parent. Driving both parent radii then
        // prevents Inventor from solving the endpoint alignments. Keep
        // those references and fix the free support as a single rule.
        // Basis::insert rejects it if any of the five rows are dependent.
        for (k, e) in self.ellipses().iter().enumerate() {
            let ellipse = k + 1;
            if let Some(a) = e.arc
                && !families.child(ellipse)
                && self.ellipses().iter().enumerate().any(|(j, child)| {
                    j != k
                        && families.root(j + 1) == ellipse
                        && child.arc.is_some_and(|b| {
                            [b.start, b.end]
                                .iter()
                                .any(|p| *p == a.start || *p == a.end)
                        })
                })
            {
                propose(GroundEllipse { ellipse })?;
            }
        }
        propose(Ground { point: anchor })?;
        for (i, &points) in self.lines().iter().enumerate() {
            let v = self.vector(points)?;
            if v[0].abs() <= FIT {
                propose(Vertical { line: i + 1 })?;
            }
            if v[1].abs() <= FIT {
                propose(Horizontal { line: i + 1 })?;
            }
        }
        for r in self.ellipse_candidates(&families)? {
            propose(r)?;
        }
        for circle in 1..=self.circles().len() {
            propose(Radius { circle })?;
        }
        for arc in 1..=self.arcs().len() {
            propose(ArcRadius { arc })?;
        }
        let angular = self.dimension_strategy.unwrap_or_default() == DimensionStrategy::Angular;
        if angular {
            for arc in 1..=self.arcs().len() {
                propose(ArcLength { arc })?;
            }
            for r in self.angular_candidates()? {
                propose(r)?;
            }
        }
        for &points in self.lines() {
            let v = self.vector(points)?;
            if angular || v[0].abs() <= FIT || v[1].abs() <= FIT {
                propose(Distance { points })?;
            }
        }
        for points in self
            .controls()
            .iter()
            .flat_map(ControlSpec::edges)
            .chain(self.fits().iter().flat_map(FitSpline::chords))
        {
            propose(Distance { points })?;
        }
        for p in 1..=self.points_mm.len() {
            if p == anchor {
                continue;
            }
            let points = [anchor, p];
            let v = self.vector(points)?;
            propose(if v[0].abs() <= FIT {
                VerticalAlign { points }
            } else {
                DistanceX { points }
            })?;
            propose(if v[1].abs() <= FIT {
                HorizontalAlign { points }
            } else {
                DistanceY { points }
            })?;
        }
        Ok(Plan {
            variables: n,
            intrinsic,
            families,
            rank,
            dependent,
            mobile,
            spline_mobile,
            fit_spline_mobile,
            suggestions,
            remaining: n - basis.0.len(),
        })
    }
    pub fn analyze(&self) -> Result<Value> {
        self.analysis(&self.plan()?)
    }
    fn analysis(&self, p: &Plan) -> Result<Value> {
        let mut report = p.report();
        report["dimension_strategy"] = json!(self.dimension_strategy.unwrap_or_default());
        report["dimensions"] = json!(self.dimension_report(self.rules(), 0)?);
        report["suggested_dimensions"] =
            json!(self.dimension_report(&p.suggestions, self.rules().len())?);
        self.round_report(&mut report)?;
        self.alignment_report(&mut report)?;
        if !self.ellipses().is_empty() {
            report["ellipse_trim_links"] = json!(p.families.report());
            report["shared_ellipse_incidence"] = json!(p.families.shared);
            report["ellipse_geometry"] = json!(self.ellipse_report()?);
            report["angle_guides"] = json!(
                self.guides(self.rules().iter().chain(&p.suggestions).copied())?
                    .iter()
                    .map(ellipse::Guides::description)
                    .collect::<Vec<_>>()
            );
        }
        Ok(report)
    }
}
impl ConstrainedSketch {
    pub(super) fn validate(&self, s: &mut check::Symbols) -> Result<()> {
        s.support(&self.plane, &self.face)?;
        s.add("sketch", &self.name)?;
        s.fit_counts.insert(
            ("sketch", self.name.to_lowercase()),
            self.network
                .fits()
                .iter()
                .map(|f| {
                    (!f.construction).then_some(FitLayout {
                        count: f.points.len(),
                        closed: f.closed,
                    })
                })
                .collect(),
        );
        s.control_counts.insert(
            ("sketch", self.name.to_lowercase()),
            self.network
                .controls()
                .iter()
                .map(|c| c.points().len())
                .collect(),
        );
        let p = self.network.plan()?;
        ensure!(
            p.dependent.is_empty(),
            "Dependent or singular constraints {:?}, inspect inventor_sketch_dof",
            p.dependent
        );
        ensure!(
            !self.auto_complete.unwrap_or(false) || p.remaining == 0,
            "No full-rank completion found"
        );
        if let Some(prefix) = &self.parameter_prefix {
            ensure!(
                !prefix.is_empty()
                    && prefix.len() <= 50
                    && prefix.as_bytes()[0].is_ascii_alphabetic()
                    && prefix
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b == b'_'),
                "Invalid parameter prefix"
            );
            let mut i = 0;
            for rule in self.rules(&p) {
                if rule.dimension() {
                    i += 1;
                    s.add("parameter", &format!("{prefix}_{i}"))?;
                }
            }
        }
        let extra = self.network.guides(self.rules(&p))?.len();
        ensure!(
            self.network.fits_guides(extra, self.rules(&p).count()),
            "Ellipse construction guides exceed sketch analysis limits"
        );
        s.budget += 10 * extra
            + self.network.n()
            + self.network.lines().len()
            + self
                .network
                .controls()
                .iter()
                .map(|c| c.points().len())
                .sum::<usize>()
            + self
                .network
                .fits()
                .iter()
                .map(|s| s.points.len())
                .sum::<usize>()
            + self.network.arcs().len()
            + self.rules(&p).count();
        Ok(())
    }
    fn rules<'a>(&'a self, p: &'a Plan) -> impl Iterator<Item = SketchRule> + 'a {
        self.network
            .rules()
            .iter()
            .chain(
                p.suggestions
                    .iter()
                    .filter(|_| self.auto_complete.unwrap_or(false)),
            )
            .copied()
    }
}
impl SketchRule {
    fn dimension(self) -> bool {
        matches!(
            self,
            EllipseRadius { .. }
                | LinkedEllipseRadius { .. }
                | EllipseAngle { .. }
                | Radius { .. }
                | ArcRadius { .. }
                | Diameter { .. }
                | ArcDiameter { .. }
                | ArcLength { .. }
                | Angle { .. }
                | ThreePointAngle { .. }
                | FitHandleAngle { .. }
                | FitHandleLength { .. }
                | PointOffset { .. }
                | LineOffset { .. }
                | Distance { .. }
                | DistanceX { .. }
                | DistanceY { .. }
        )
    }
}

impl SketchNetwork {
    // The smooth interpolator can resample unconstrained interior points
    // each time a constraint is inserted. Capture driving distances from
    // the original seeds by submitting this group in one native solve.
    fn batch_fit_dimensions(&self) -> bool {
        !self.fits().is_empty()
            && self
                .fits()
                .iter()
                .all(|f| !f.closed && f.handles.is_empty())
            && self.controls().is_empty()
            && self.arcs().is_empty()
            && self.circles().is_empty()
            && self.ellipses().is_empty()
            && self
                .rules()
                .iter()
                .any(|r| matches!(r, Distance { .. } | DistanceX { .. } | DistanceY { .. }))
    }

    fn restore_free_fit_points(&self, x: &Ctx<'_>, points: &[Obj]) -> Result<()> {
        for f in self.fits() {
            for &id in &f.points[1..f.points.len() - 1] {
                let p = index(points, id)?;
                let seed = self.point(id)?;
                let drift = len(minus(xy(p)?, seed));
                ensure!(
                    drift <= 1e-3,
                    "Fit solve displaced point {id} by {drift} mm"
                );
                if drift > 1e-5 && p.int("ConstraintStatus")? == 51714 {
                    p.call("MoveTo", vec![x.p2(seed)?.as_arg()])?;
                }
            }
        }
        Ok(())
    }

    fn bind_center(&self, e: &Obj, id: usize, points: &[Obj]) -> Result<()> {
        // The native builder can duplicate a supplied sketch point. Do
        // not let a new curve acquire a separate degree of freedom.
        let center = index(points, id)?;
        let generated = e.obj("CenterSketchPoint")?;
        if !generated.same(center)? {
            ensure!(
                len(minus(xy(&generated)?, self.point(id)?)) <= 1e-5,
                "Generated curve center differs from the requested center"
            );
            for p in points {
                ensure!(
                    !generated.same(p)?,
                    "Curve center unexpectedly bound to another network point"
                );
            }
            generated.call("Merge", vec![center.as_arg()])?;
            ensure!(
                e.obj("CenterSketchPoint")?.same(center)?,
                "Unable to bind curve center"
            );
        }
        Ok(())
    }
}

impl ConstrainedSketch {
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        self.execute_on(x, x.start_sketch(&self.plane, &self.face)?)
    }
    pub(super) fn execute_on(&self, x: &Ctx<'_>, sketch: Obj) -> Result<Value> {
        let net = &self.network;
        let plan = net.plan()?;
        sketch.set("Name", self.name.as_str())?;
        let (points, controls) = net.create_vertices(x, &sketch)?;
        let point = |i| index(&points, i).map(Obj::as_arg);
        let lines_coll = sketch.obj("SketchLines")?;
        let lines = net
            .lines()
            .iter()
            .map(|&[a, b]| lines_coll.make("AddByTwoPoints", vec![point(a)?, point(b)?]))
            .collect::<Result<Vec<_>>>()?;
        for &id in net.construction_lines.iter().flatten() {
            index(&lines, id)?.set("Construction", true)?;
        }
        let circles_coll = sketch.obj("SketchCircles")?;
        let circles = net
            .circles()
            .iter()
            .map(|c| {
                let circle = circles_coll.make(
                    "AddByCenterRadius",
                    vec![point(c.center)?, (c.radius_mm / 10.).into()],
                )?;
                net.bind_center(&circle, c.center, &points)?;
                Ok(circle)
            })
            .collect::<Result<Vec<_>>>()?;
        let arcs_coll = sketch.obj("SketchArcs")?;
        let arcs = net
            .arcs()
            .iter()
            .map(|a| {
                let arc = arcs_coll.make(
                    "AddByCenterStartEndPoint",
                    vec![
                        point(a.center)?,
                        point(a.start)?,
                        point(a.end)?,
                        a.counterclockwise.unwrap_or(true).into(),
                    ],
                )?;
                net.bind_center(&arc, a.center, &points)?;
                Ok(arc)
            })
            .collect::<Result<Vec<_>>>()?;
        let ellipses = net
            .ellipses()
            .iter()
            .map(|e| e.create(x, &sketch, net, &points))
            .collect::<Result<Vec<_>>>()?;
        for &rule in net.rules() {
            if let Ground { point: id } = rule
                && net.early_ground(rule)
            {
                sketch
                    .obj("GeometricConstraints")?
                    .call("AddGround", vec![point(id)?])?;
            }
        }
        let fits = net.create_fits(x, &sketch, &points)?;
        NativeSketch {
            internal: Vec::new(),
            controls,
            fits,
            ellipses,
            sketch,
            points,
            lines,
            circles,
            arcs,
        }
        .apply(x, self, &plan, true)
    }
}

struct NativeSketch {
    internal: Vec<Obj>,
    controls: Vec<Obj>,
    fits: Vec<Obj>,
    sketch: Obj,
    points: Vec<Obj>,
    lines: Vec<Obj>,
    circles: Vec<Obj>,
    arcs: Vec<Obj>,
    ellipses: Vec<Obj>,
}
impl NativeSketch {
    fn apply(
        &self,
        x: &Ctx<'_>,
        job: &ConstrainedSketch,
        plan: &Plan,
        new_sketch: bool,
    ) -> Result<Value> {
        let net = &job.network;
        let Self {
            internal: _,
            controls,
            fits,
            sketch,
            points,
            lines,
            circles,
            arcs,
            ellipses,
        } = self;
        let ellipse_obj = |i| index(ellipses, i).map(Obj::as_arg);
        let point = |i| index(points, i).map(Obj::as_arg);
        let line = |i| index(lines, i).map(Obj::as_arg);
        let circle = |i| index(circles, i).map(Obj::as_arg);
        let arc_obj = |i| index(arcs, i).map(Obj::as_arg);
        let end_curve = |r: EndCurve| match r {
            EndCurve::Line { index: i } => line(i),
            EndCurve::ControlSpline { index: i } => index(controls, i).map(Obj::as_arg),
            EndCurve::Arc { index: i } => arc_obj(i),
            EndCurve::Ellipse { index: i } => ellipse_obj(i),
        };
        let curve = |r: RoundRef| match r {
            RoundRef::Circle { index: i } => circle(i),
            RoundRef::Arc { index: i } => arc_obj(i),
        };
        ensure!(
            !sketch.flag("DeferUpdates")?,
            "Finish deferred sketch changes before applying constraints"
        );
        let batched = new_sketch && net.batch_fit_dimensions();
        if batched {
            sketch.set("DeferUpdates", true)?;
        }
        let geom = sketch.obj("GeometricConstraints")?;
        let dims = sketch.obj("DimensionConstraints")?;
        let mut params = vec![];
        let mut verify_dims = vec![];
        let mut applied = 0;
        let skip = if new_sketch { 0 } else { net.rules().len() };
        let guides = net.guides(job.rules(plan).skip(skip))?;
        ensure!(
            net.fits_guides(guides.len(), job.rules(plan).count()),
            "Ellipse construction guides exceed sketch analysis limits"
        );
        let linked = net
            .rules()
            .iter()
            .any(|r| matches!(r, LinkedEllipseRadius { .. }));
        let mut original_radii = (linked && !new_sketch)
            .then(|| ellipse_links::Radii::read(self))
            .transpose()?;
        // Inventor 2023 rejects converting these dimensions after adding
        // the suggested ground or alignment constraints. Convert reviewed
        // reference radii first, but keep plan order and indices in the report.
        let mut promotions = std::collections::BTreeMap::new();
        if let Some(table) = original_radii.as_mut() {
            for (i, rule) in job.rules(plan).enumerate().skip(skip) {
                if let EllipseRadius { ellipse, major } = rule
                    && let Some(dim) =
                        table.promote_source(net, ellipse, major).with_context(|| {
                            format!("Convert existing radius for constraint {}", i + 1)
                        })?
                {
                    promotions.insert(i, dim);
                }
            }
        }
        let mut created = Vec::new();
        let mut handle_rules = vec![];
        for (i, r) in job.rules(plan).enumerate().skip(skip) {
            if new_sketch && i < net.rules().len() && net.early_ground(r) {
                applied += 1;
                continue;
            }
            let offset = 5. + 3. * ((params.len() % 6) as f64);
            let label = |p: P2| -> Result<V> { Ok(x.p2([p[0] + offset, p[1] + offset])?.as_arg()) };
            let (method, args) = match r {
                GroundSpline { spline } => ("AddGround", vec![index(controls, spline)?.as_arg()]),
                GroundFitHandle { spline, point } => (
                    "AddGround",
                    vec![
                        FitAxis::Handle { spline, point }
                            .object(lines, fits)?
                            .as_arg(),
                    ],
                ),
                FitHandleRelation {
                    axes: [a, b],
                    perpendicular,
                } => (
                    if perpendicular {
                        "AddPerpendicular"
                    } else {
                        "AddParallel"
                    },
                    vec![
                        a.object(lines, fits)?.as_arg(),
                        b.object(lines, fits)?.as_arg(),
                    ],
                ),
                GroundFitSpline { spline } => ("AddGround", vec![index(fits, spline)?.as_arg()]),
                GroundEllipse { ellipse } => ("AddGround", vec![ellipse_obj(ellipse)?]),
                EllipseRadius { ellipse, major } | LinkedEllipseRadius { ellipse, major, .. } => {
                    let e = net.ellipse(ellipse)?;
                    let pos = minus(
                        net.point(e.center)?,
                        scale(e.axis(major), -e.radius(major) - offset),
                    );
                    (
                        "AddEllipseRadius",
                        vec![
                            ellipse_obj(ellipse)?,
                            major.into(),
                            x.p2(pos)?.as_arg(),
                            true.into(),
                            false.into(),
                        ],
                    )
                }
                EllipseAngle { ellipse } => {
                    let guide = guides
                        .get(created.len())
                        .context("Missing ellipse guides")?;
                    ensure!(guide.ellipse == ellipse, "Wrong angle guide");
                    let (lines, pos) = guide.create(x, self, net)?;
                    let args = vec![
                        lines[0].as_arg(),
                        lines[1].as_arg(),
                        x.p2(pos)?.as_arg(),
                        false.into(),
                    ];
                    created.push(lines);
                    ("AddTwoLineAngle", args)
                }
                EllipseHorizontal { ellipse, major } => {
                    ("AddHorizontal", vec![ellipse_obj(ellipse)?, major.into()])
                }
                EllipseVertical { ellipse, major } => {
                    ("AddVertical", vec![ellipse_obj(ellipse)?, major.into()])
                }
                EllipseParallel {
                    ellipse,
                    major,
                    line: l,
                }
                | EllipsePerpendicular {
                    ellipse,
                    major,
                    line: l,
                } => (
                    if matches!(r, EllipseParallel { .. }) {
                        "AddParallel"
                    } else {
                        "AddPerpendicular"
                    },
                    vec![ellipse_obj(ellipse)?, line(l)?, major.into(), true.into()],
                ),
                EllipseAxes {
                    ellipses: [a, b],
                    major: [first, second],
                    perpendicular,
                } => (
                    if perpendicular {
                        "AddPerpendicular"
                    } else {
                        "AddParallel"
                    },
                    vec![
                        ellipse_obj(a)?,
                        ellipse_obj(b)?,
                        first.into(),
                        second.into(),
                    ],
                ),
                OnEllipse { point: p, ellipse } => {
                    ("AddCoincident", vec![point(p)?, ellipse_obj(ellipse)?])
                }
                TangentConics { curves: [a, b] } => {
                    let conic = |r: ConicRef| match r {
                        ConicRef::Ellipse { index } => ellipse_obj(index),
                        ConicRef::Circle { index } => circle(index),
                        ConicRef::Arc { index } => arc_obj(index),
                    };
                    ("AddTangent", vec![conic(a)?, conic(b)?])
                }
                TangentEnds { curves: [a, b] } => {
                    ("AddTangent", vec![end_curve(a)?, end_curve(b)?])
                }
                TangentEllipse { line: l, ellipse } => (
                    "AddTangent",
                    vec![
                        line(l)?,
                        ellipse_obj(ellipse)?,
                        x.p2(net.joint(r)?.point)?.as_arg(),
                    ],
                ),
                Ground { point: p } => ("AddGround", vec![point(p)?]),
                Horizontal { line: l } => ("AddHorizontal", vec![line(l)?]),
                Vertical { line: l } => ("AddVertical", vec![line(l)?]),
                Parallel { lines: [a, b] } => ("AddParallel", vec![line(a)?, line(b)?]),
                Perpendicular { lines: [a, b] } => ("AddPerpendicular", vec![line(a)?, line(b)?]),
                EqualLength { lines: [a, b] } => ("AddEqualLength", vec![line(a)?, line(b)?]),
                HorizontalAlign { points: [a, b] } => {
                    ("AddHorizontalAlign", vec![point(a)?, point(b)?])
                }
                VerticalAlign { points: [a, b] } => {
                    ("AddVerticalAlign", vec![point(a)?, point(b)?])
                }
                Midpoint { point: p, line: l } => ("AddMidpoint", vec![point(p)?, line(l)?]),
                OnLine { point: p, line: l } => ("AddCoincident", vec![point(p)?, line(l)?]),
                OnCircle {
                    point: p,
                    circle: c,
                } => ("AddCoincident", vec![point(p)?, circle(c)?]),
                OnArc { point: p, arc: i } => ("AddCoincident", vec![point(p)?, arc_obj(i)?]),
                ArcMidpoint { point: p, arc: i } => {
                    ("AddMidPointToArc", vec![point(p)?, arc_obj(i)?])
                }
                TangentArc { line: l, arc: i } => ("AddTangent", vec![line(l)?, arc_obj(i)?]),
                TangentCurves { curves: [a, b] } => ("AddTangent", vec![curve(a)?, curve(b)?]),
                EqualCurveRadius { curves: [a, b] } => {
                    ("AddEqualRadius", vec![curve(a)?, curve(b)?])
                }
                ArcLength { arc: i } => (
                    "AddArcLength",
                    vec![
                        arc_obj(i)?,
                        x.p2(net.arc(i)?.mid(net, offset)?)?.as_arg(),
                        false.into(),
                    ],
                ),
                Tangent { line: l, circle: c } => ("AddTangent", vec![line(l)?, circle(c)?]),
                EqualRadius { circles: [a, b] } => ("AddEqualRadius", vec![circle(a)?, circle(b)?]),
                EllipseCollinear {
                    ellipse,
                    major,
                    line: l,
                } => (
                    "AddCollinear",
                    vec![ellipse_obj(ellipse)?, line(l)?, major.into(), true.into()],
                ),
                CollinearEllipseAxes {
                    ellipses: [a, b],
                    major: [m, n],
                } => (
                    "AddCollinear",
                    vec![ellipse_obj(a)?, ellipse_obj(b)?, m.into(), n.into()],
                ),
                SymmetricEllipses {
                    ellipses: [a, b],
                    axis,
                } => (
                    "AddSymmetry",
                    vec![ellipse_obj(a)?, ellipse_obj(b)?, line(axis)?],
                ),
                SymmetricArcs { arcs: [a, b], axis } => {
                    ("AddSymmetry", vec![arc_obj(a)?, arc_obj(b)?, line(axis)?])
                }
                Collinear { lines: [a, b] } => ("AddCollinear", vec![line(a)?, line(b)?]),
                SymmetricPoints {
                    points: [a, b],
                    axis,
                } => ("AddSymmetry", vec![point(a)?, point(b)?, line(axis)?]),
                SymmetricLines {
                    lines: [a, b],
                    axis,
                } => ("AddSymmetry", vec![line(a)?, line(b)?, line(axis)?]),
                SymmetricCircles {
                    circles: [a, b],
                    axis,
                } => ("AddSymmetry", vec![circle(a)?, circle(b)?, line(axis)?]),
                FitHandleLength { spline, point } => {
                    let h = FitAxis::Handle { spline, point }.object(lines, fits)?;
                    let a = h.obj("StartSketchPoint")?;
                    let b = h.obj("EndSketchPoint")?;
                    let v = minus(xy(&b)?, xy(&a)?);
                    let at = minus(
                        minus(xy(&a)?, scale(v, -0.5)),
                        scale(rot(unit(v)?), -offset),
                    );
                    (
                        "AddTwoPointDistance",
                        vec![
                            a.as_arg(),
                            b.as_arg(),
                            19203.into(),
                            x.p2(at)?.as_arg(),
                            false.into(),
                        ],
                    )
                }
                FitHandleAngle { axes: [a, b], .. } => (
                    "AddTwoLineAngle",
                    vec![
                        a.object(lines, fits)?.as_arg(),
                        b.object(lines, fits)?.as_arg(),
                        x.p2(net.dimension_label(r, offset)?)?.as_arg(),
                        false.into(),
                    ],
                ),
                Angle { lines: [a, b], .. } => (
                    "AddTwoLineAngle",
                    vec![
                        line(a)?,
                        line(b)?,
                        x.p2(net.dimension_label(r, offset)?)?.as_arg(),
                        false.into(),
                    ],
                ),
                ThreePointAngle {
                    points: [a, b, c], ..
                } => (
                    "AddThreePointAngle",
                    vec![
                        point(a)?,
                        point(b)?,
                        point(c)?,
                        x.p2(net.dimension_label(r, offset)?)?.as_arg(),
                        false.into(),
                    ],
                ),
                PointOffset { .. } | LineOffset { .. } => {
                    let (l, p, dia) = net.offset_point(r)?;
                    let other = if let LineOffset { lines: [_, b], .. } = r {
                        line(b)?
                    } else {
                        point(p)?
                    };
                    (
                        "AddOffset",
                        vec![
                            line(l)?,
                            other,
                            x.p2(net.dimension_label(r, offset)?)?.as_arg(),
                            dia.into(),
                            false.into(),
                        ],
                    )
                }
                Radius { circle: c } | Diameter { circle: c } => {
                    let center = net.point(net.circle(c)?.center)?;
                    (
                        if matches!(r, Diameter { .. }) {
                            "AddDiameter"
                        } else {
                            "AddRadius"
                        },
                        vec![circle(c)?, label(center)?, false.into()],
                    )
                }
                ArcRadius { arc } | ArcDiameter { arc } => {
                    let center = net.point(index(net.arcs(), arc)?.center)?;
                    (
                        if matches!(r, ArcDiameter { .. }) {
                            "AddDiameter"
                        } else {
                            "AddRadius"
                        },
                        vec![index(arcs, arc)?.as_arg(), label(center)?, false.into()],
                    )
                }
                Distance { points: [a, b] }
                | DistanceX { points: [a, b] }
                | DistanceY { points: [a, b] } => {
                    let u = net.point(a)?;
                    let v = net.vector([a, b])?;
                    let (orientation, normal) = match r {
                        DistanceX { .. } => (19201, [0., 1.]),
                        DistanceY { .. } => (19202, [1., 0.]),
                        _ => (19203, rot(unit(v)?)),
                    };
                    let at = minus(minus(u, scale(v, -0.5)), scale(normal, -offset));
                    (
                        "AddTwoPointDistance",
                        vec![
                            point(a)?,
                            point(b)?,
                            orientation.into(),
                            x.p2(at)?.as_arg(),
                            false.into(),
                        ],
                    )
                }
            };
            let coll = if r.dimension() { &dims } else { &geom };
            let promoted = promotions.remove(&i);
            let reused = promoted.is_some();
            let constraint = match promoted {
                Some(existing) => existing,
                None => coll
                    .make(method, args)
                    .with_context(|| format!("Constraint {} {r:?}", i + 1))?,
            };
            if matches!(
                r,
                GroundFitHandle { .. }
                    | FitHandleRelation { .. }
                    | FitHandleAngle { .. }
                    | FitHandleLength { .. }
            ) {
                handle_rules.push((constraint.clone(), r));
            }
            if r.dimension() {
                ensure!(
                    !constraint.flag("Driven")?,
                    "Expected driving dimension at constraint {}",
                    i + 1
                );
                let par = constraint.obj("Parameter")?;
                if let Some(prefix) = &job.parameter_prefix {
                    par.set("Name", format!("{prefix}_{}", params.len() + 1).as_str())?;
                }
                let (value, unit) = self.measured_dimension(net, r)?;
                let mut item = json!({"constraint":i+1,"rule":r,"name":par.text("Name")?,"expression":par.text("Expression")?,"value":value,"unit":unit});
                if reused {
                    item["promoted_reference"] = json!(true);
                }
                params.push(item);
                verify_dims.push((par, value, unit, i + 1));
            }
            applied += 1;
        }
        if linked && new_sketch {
            self.bind_radii(x, net, &mut params)?;
        }
        if batched {
            sketch.set("DeferUpdates", false)?;
        }
        sketch.call("Solve", vec![])?;
        if batched {
            net.restore_free_fit_points(x, points)?;
        }
        for (constraint, expected) in handle_rules {
            let actual = self.rule(&constraint, net)?;
            let valid = match (expected, actual) {
                (
                    GroundFitHandle {
                        spline: a,
                        point: b,
                    },
                    GroundFitHandle {
                        spline: c,
                        point: d,
                    },
                ) => (a, b) == (c, d),
                (
                    FitHandleRelation {
                        axes: a,
                        perpendicular: b,
                    },
                    FitHandleRelation {
                        axes: c,
                        perpendicular: d,
                    },
                ) => b == d && (a == c || a == [c[1], c[0]]),
                (
                    FitHandleLength {
                        spline: a,
                        point: b,
                    },
                    FitHandleLength {
                        spline: c,
                        point: d,
                    },
                ) => (a, b) == (c, d),
                (
                    FitHandleAngle {
                        axes: a,
                        reverse: ar,
                    },
                    FitHandleAngle {
                        axes: b,
                        reverse: br,
                    },
                ) => {
                    let p = ar.unwrap_or_default();
                    let q = br.unwrap_or_default();
                    // Opposite quadrants represent the same included angle.
                    (a == b || a == [b[1], b[0]]) && (p[0] ^ p[1]) == (q[0] ^ q[1])
                }
                _ => false,
            };
            ensure!(
                valid,
                "Native planar handle constraint changed from {expected:?} to {actual:?}"
            );
        }
        if linked {
            self.verify_radii(net, original_radii.as_ref())?;
        }
        for (par, value, unit, idx) in verify_dims {
            let db = par.number("Value")?;
            let actual = if unit == "deg" {
                db.to_degrees()
            } else {
                db * 10.
            };
            ensure!(
                (actual - value).abs() <= 1e-5,
                "Dimension {idx} mismatch, expected {value} {unit}, measured {actual}"
            );
        }
        let status = sketch.int("ConstraintStatus")?;
        ensure!(
            matches!(status, 51713 | 51714),
            "Native constraint status {status}"
        );
        let verified_profile = status == 51714
            && plan.rank == plan.variables
            && !job.auto_complete.unwrap_or(false)
            && self.confirmed_handle_profile(net)?;
        if job.auto_complete.unwrap_or(false) || plan.rank == plan.variables {
            ensure!(
                status == 51713 || verified_profile,
                "Inventor did not confirm a fully constrained sketch, status {status}, point states {:?}, ellipse states {:?}",
                self.points
                    .iter()
                    .map(|p| p.int("ConstraintStatus").ok())
                    .collect::<Vec<_>>(),
                self.ellipses
                    .iter()
                    .map(|e| e.int("ConstraintStatus").ok())
                    .collect::<Vec<_>>()
            );
        }
        let construction = net.construction_lines.as_deref().unwrap_or_default();
        for (i, line) in lines.iter().enumerate() {
            ensure!(
                line.flag("Construction")? == construction.contains(&(i + 1)),
                "Construction state changed on line {}",
                i + 1
            );
        }
        for (i, (point, &expected)) in points.iter().zip(&net.points_mm).enumerate() {
            ensure!(
                len(minus(xy(point)?, expected)) <= 1e-5,
                "Native solve moved point {}",
                i + 1
            );
        }
        for (lines, guide) in created.iter().zip(&guides) {
            guide.verify(lines)?;
        }
        for (i, (e, expected)) in ellipses.iter().zip(net.ellipses()).enumerate() {
            expected.verify_span(net, points, e)?;
            let measured = IndexedEllipse::read(e, expected.center)?;
            ensure!(
                index(points, expected.center)?.same(&e.obj("CenterSketchPoint")?)?
                    && (measured.major_radius_mm - expected.major_radius_mm).abs() <= 1e-5
                    && (measured.minor_radius_mm - expected.minor_radius_mm).abs() <= 1e-5
                    && dot(measured.axis(false), expected.axis(true)).abs() <= 1e-7
                    && measured.construction.unwrap_or_default()
                        == expected.construction.unwrap_or_default(),
                "Native solve changed ellipse {}",
                i + 1
            );
        }
        for (i, arc) in arcs.iter().enumerate() {
            let expected = net.arc(i + 1)?;
            let radius = arc.number("Radius")? * 10.;
            let sweep = arc.number("SweepAngle")?;
            let (s, c) = (arc.number("StartAngle")? + 0.5 * sweep).sin_cos();
            let mid = minus(net.point(expected.center)?, scale([c, s], -radius));
            ensure!(
                arc.obj("CenterSketchPoint")?
                    .same(index(points, expected.center)?)?
                    && (radius - expected.radius).abs() <= 1e-5
                    && (radius * sweep.abs() - expected.length()).abs() <= 1e-5
                    && len(minus(mid, expected.mid(net, 0.)?)) <= 1e-5,
                "Native solve changed radius, sweep or midpoint of arc {}",
                i + 1
            );
        }
        for (i, (c, expected)) in circles.iter().zip(net.circles()).enumerate() {
            ensure!(
                c.obj("CenterSketchPoint")?
                    .same(index(points, expected.center)?)?
                    && (c.obj("Geometry")?.number("Radius")? * 10. - expected.radius_mm).abs()
                        <= 1e-5,
                "Native solve changed radius {}",
                i + 1
            );
        }
        let splines = self.verify_splines(net)?;
        let mut result = json!({"sketch":job.name,"splines":splines,"initial_dof":plan.variables-plan.rank,"constraint_status":status,"constraints_applied":applied,"dimensions":params,"angle_guides":guides.iter().map(ellipse::Guides::description).collect::<Vec<_>>()});
        if verified_profile {
            result["constraint_scope"] = json!("profile_only");
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn verify(mut net: SketchNetwork, expected: usize) -> Result<()> {
        let plan = net.plan()?;
        assert_eq!(plan.variables - plan.rank, expected);
        assert!(plan.dependent.is_empty(), "{:?}", plan.dependent);
        assert_eq!(plan.remaining, 0);
        net.constraints
            .get_or_insert_default()
            .extend(plan.suggestions);
        let solved = net.plan()?;
        assert!(solved.dependent.is_empty());
        assert_eq!(solved.variables, solved.rank);
        Ok(())
    }
    #[test]
    fn mechanisms() -> Result<()> {
        let square: SketchNetwork = serde_json::from_value(json!({
            "points_mm":[[0,0],[10,0],[10,10],[0,10]],"lines":[[1,2],[2,3],[3,4],[4,1]],
            "constraints":[{"kind":"distance","points":[1,2]},{"kind":"equal_length","lines":[1,2]},
            {"kind":"equal_length","lines":[2,3]},{"kind":"equal_length","lines":[3,4]}]
        }))?;
        let mut fixed: SketchNetwork = serde_json::from_value(json!({
            "points_mm":[[0,0],[10,0],[10,10],[0,10]],"lines":[[1,2],[2,3],[3,4],[4,1]]
        }))?;
        fixed.constraints = square.constraints.clone();
        verify(square, 4)?;
        fixed
            .constraints
            .as_mut()
            .unwrap()
            .push(Perpendicular { lines: [1, 2] });
        verify(fixed, 3)?;
        let arc = serde_json::from_value(
            json!({"points_mm":[[2,3],[5,7],[-2,6]],"arcs":[{"center":1,"start":2,"end":3}]}),
        )?;
        verify(arc, 5)?;
        let triangle = serde_json::from_value(json!({"points_mm":[[0,0],[3,0],[3,4]],
            "constraints":[{"kind":"distance","points":[1,2]},{"kind":"distance","points":[2,3]},{"kind":"distance","points":[1,3]}]}))?;
        verify(triangle, 3)
    }
    #[test]
    fn contacts_and_midpoints() -> Result<()> {
        let net: SketchNetwork = serde_json::from_value(
            json!({"points_mm":[[0,0],[10,0],[5,0],[5,5],[10,5],[2,0],[15,5]],
            "lines":[[1,2],[4,5]],"circles":[{"center":4,"radius_mm":5},{"center":7,"radius_mm":5}],
            "constraints":[{"kind":"midpoint","point":3,"line":1},{"kind":"parallel","lines":[1,2]},
              {"kind":"on_line","point":6,"line":1},{"kind":"on_circle","point":5,"circle":1},
              {"kind":"equal_radius","circles":[1,2]},{"kind":"tangent","line":1,"circle":1}]}),
        )?;
        let v = net.rows(Tangent { line: 1, circle: 1 })?;
        assert_eq!([v[0][1], v[0][3], v[0][7], v[0][14]], [-0.5, -0.5, 1., -1.]);
        verify(net, 9)
    }
    #[test]
    fn singular_and_partial() -> Result<()> {
        let mut net: SketchNetwork = serde_json::from_value(
            json!({"points_mm":[[0,0],[1,0],[2,0]],"constraints":[
            {"kind":"distance","points":[1,2]},{"kind":"distance","points":[2,3]},{"kind":"distance","points":[3,1]}]}),
        )?;
        let p = net.plan()?;
        assert_eq!(p.dependent, vec![3]);
        assert_eq!(p.rank, 2);
        net.constraints = Some(vec![
            Ground { point: 1 },
            HorizontalAlign { points: [1, 2] },
            Ground { point: 2 },
        ]);
        let p = net.plan()?;
        assert_eq!(p.dependent, vec![3]);
        assert_eq!(p.rank, 4);
        Ok(())
    }
}
