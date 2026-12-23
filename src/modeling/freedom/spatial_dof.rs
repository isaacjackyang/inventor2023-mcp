//! First-order motion of spatial points, line segments, circular/elliptical curves, control and fit splines. Distances use mm.
use super::super::*;
use super::{Basis, FIT, FitAxis, RANK, Row, diff, handle_dof, index, norm};
use cage::{cross, mul};
use select::{distance, dot, norm as length, sub, unit};
use serde::Serialize;
mod curves;
mod ellipses;
use curves::SpatialCurveSpec;
use ellipses::SpatialEllipse;
mod joints;
pub use joints::SpatialJoints;
mod live;
mod motion_plan;
pub use motion_plan::*;
mod splines;
use super::spline_spec::{self, ControlSpec, FitSpline};
pub use live::*;

request!(SpatialNetwork{
    /// Positions in the part frame. Indices start at 1. Reuse a point for connected lines.
    points_mm:Vec<P3>,
    lines:Vec<[usize;2]>,
    /// One-based mixed circle/arc list. Centers are independent, arc endpoints reference points_mm.
    curves:Option<Vec<SpatialCurveSpec>>,
    /// Up to 12 spatial ellipses or directed elliptical arcs. Each creates a hidden fixed plane and a source sketch.
    ellipses:Option<Vec<SpatialEllipse>>,
    /// Open splines accept one-based point ID arrays. For closed or construction curves use {points,closed,construction}. Do not repeat the first ID.
    control_splines:Option<Vec<ControlSpec>>,
    /// Up to 16 interpolating splines using shared point IDs. Optional tangent handles.
    fit_splines:Option<Vec<FitSpline>>,
    /// Existing geometry must already satisfy geometric relations. Dimensions capture current measurements.
    constraints:Option<Vec<SpatialRule>>
});
request!(ConstrainedPath{
    name:String,network:SpatialNetwork,
    auto_complete:Option<bool>,
    /// Driving dimensions are named prefix_1, prefix_2 and so on.
    parameter_prefix:Option<String>
});

#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy, Debug, PartialEq, Eq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum SpatialRule {
    GroundEllipse {
        ellipse: usize,
    },
    EllipseXy {
        ellipse: usize,
    },
    EllipseXz {
        ellipse: usize,
    },
    EllipseYz {
        ellipse: usize,
    },
    OnEllipse {
        point: usize,
        ellipse: usize,
    },
    TangentEllipse {
        line: usize,
        ellipse: usize,
    },
    /// Two elliptical arcs with one shared endpoint.
    TangentEllipses {
        ellipses: [usize; 2],
    },
    TangentEllipseArc {
        ellipse: usize,
        curve: usize,
    },
    TangentEllipseSpline {
        ellipse: usize,
        spline: usize,
    },
    /// Ground the 3D handle direction and weight. Use a separate ground for its shared vertex. Point is the 1-based local fit slot.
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
    GroundFitSpline {
        spline: usize,
    },
    GroundSpline {
        spline: usize,
    },
    TangentSpline {
        line: usize,
        spline: usize,
    },
    TangentSplineArc {
        spline: usize,
        curve: usize,
    },
    TangentSplines {
        splines: [usize; 2],
    },
    GroundCurve {
        curve: usize,
    },
    Radius {
        curve: usize,
    },
    EqualRadius {
        curves: [usize; 2],
    },
    CurveXy {
        curve: usize,
    },
    CurveXz {
        curve: usize,
    },
    CurveYz {
        curve: usize,
    },
    OnCurve {
        point: usize,
        curve: usize,
    },
    Tangent {
        line: usize,
        curve: usize,
    },
    TangentArcs {
        curves: [usize; 2],
    },
    Ground {
        point: usize,
    },
    GroundLine {
        line: usize,
    },
    AlongX {
        line: usize,
    },
    AlongY {
        line: usize,
    },
    AlongZ {
        line: usize,
    },
    ParallelXy {
        line: usize,
    },
    ParallelXz {
        line: usize,
    },
    ParallelYz {
        line: usize,
    },
    Parallel {
        lines: [usize; 2],
    },
    Perpendicular {
        lines: [usize; 2],
    },
    Collinear {
        lines: [usize; 2],
    },
    EqualLength {
        lines: [usize; 2],
    },
    OnLine {
        point: usize,
        line: usize,
    },
    Midpoint {
        point: usize,
        line: usize,
    },
    Distance {
        points: [usize; 2],
    },
    Length {
        line: usize,
    },
    Angle {
        lines: [usize; 2],
    },
    DistanceX {
        point: usize,
    },
    DistanceY {
        point: usize,
    },
    DistanceZ {
        point: usize,
    },
}
use SpatialRule::*;
impl SpatialRule {
    fn dimension(self) -> bool {
        matches!(
            self,
            Radius { .. }
                | Distance { .. }
                | Length { .. }
                | Angle { .. }
                | DistanceX { .. }
                | DistanceY { .. }
                | DistanceZ { .. }
        )
    }
}
struct Solution {
    dof: usize,
    dependent: Vec<usize>,
    suggestions: Vec<SpatialRule>,
    remaining: usize,
    report: Value,
}

const AXES: [P3; 3] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
pub(super) fn transverse(v: P3) -> Result<[P3; 2]> {
    let d = unit(v)?;
    let i = (0..3)
        .min_by(|&i, &j| d[i].abs().total_cmp(&d[j].abs()))
        .unwrap();
    let u = unit(cross(d, AXES[i]))?;
    Ok([u, cross(d, u)])
}

impl SpatialNetwork {
    fn point(&self, i: usize) -> Result<P3> {
        Ok(*index(&self.points_mm, i)?)
    }
    fn ends(&self, i: usize) -> Result<[usize; 2]> {
        Ok(*index(&self.lines, i)?)
    }
    fn delta(&self, [a, b]: [usize; 2]) -> Result<P3> {
        ensure!(a != b, "Repeated point");
        Ok(sub(self.point(b)?, self.point(a)?))
    }
    fn rules(&self) -> &[SpatialRule] {
        self.constraints.as_deref().unwrap_or_default()
    }
    pub(super) fn n(&self) -> usize {
        self.points_mm.len() * 3
            + 6 * self.curves().len()
            + 8 * self.ellipses().len()
            + 3 * handle_dof::count(self.fits())
    }
    fn row(&self, terms: &[(usize, P3)]) -> Row {
        let mut r = vec![0.; self.n()];
        for &(i, w) in terms {
            for j in 0..3 {
                r[(i - 1) * 3 + j] += w[j];
            }
        }
        r
    }
    fn vector_row(&self, [a, b]: [usize; 2], w: P3) -> Row {
        self.row(&[(a, mul(w, -1.)), (b, w)])
    }
    fn on_line(&self, p: usize, [a, b]: [usize; 2]) -> Result<Vec<Row>> {
        ensure!(p != a && p != b, "Endpoint already on its own line");
        let d = self.delta([a, b])?;
        let v = self.delta([a, p])?;
        let t = dot(d, v) / dot(d, d);
        ensure!(length(sub(v, mul(d, t))) <= FIT, "Point is not on line");
        Ok(transverse(d)?
            .into_iter()
            .map(|w| self.row(&[(p, w), (a, mul(w, t - 1.)), (b, mul(w, -t))]))
            .collect())
    }
    fn rows(&self, rule: SpatialRule) -> Result<Vec<Row>> {
        Ok(match rule {
            GroundEllipse { .. }
            | EllipseXy { .. }
            | EllipseXz { .. }
            | EllipseYz { .. }
            | OnEllipse { .. }
            | TangentEllipses { .. }
            | TangentEllipseArc { .. }
            | TangentEllipseSpline { .. }
            | TangentEllipse { .. } => self.ellipse_rows(rule)?,
            GroundFitHandle { spline, point } => self.handles().ground(spline, Some(point))?,
            FitHandleRelation {
                axes,
                perpendicular,
            } => self
                .handles()
                .relation(axes, perpendicular, &self.lines, &self.points_mm)?,
            GroundFitSpline { .. }
            | GroundSpline { .. }
            | TangentSpline { .. }
            | TangentSplineArc { .. }
            | TangentSplines { .. } => self.spline_rows(rule)?,
            GroundCurve { .. }
            | Radius { .. }
            | EqualRadius { .. }
            | CurveXy { .. }
            | CurveXz { .. }
            | CurveYz { .. }
            | OnCurve { .. }
            | Tangent { .. }
            | TangentArcs { .. } => self.curve_rows(rule)?,
            Ground { point } => {
                self.point(point)?;
                AXES.map(|w| self.row(&[(point, w)])).to_vec()
            }
            GroundLine { line } => {
                let [a, b] = self.ends(line)?;
                [a, b]
                    .into_iter()
                    .flat_map(|i| AXES.map(|w| self.row(&[(i, w)])))
                    .collect()
            }
            DistanceX { point } | DistanceY { point } | DistanceZ { point } => {
                let k = match rule {
                    DistanceX { .. } => 0,
                    DistanceY { .. } => 1,
                    _ => 2,
                };
                ensure!(
                    self.point(point)?[k].abs() > FIT,
                    "Point lies on the dimension plane"
                );
                vec![self.row(&[(point, AXES[k])])]
            }
            Length { line } => self.rows(Distance {
                points: self.ends(line)?,
            })?,
            Distance { points } => vec![self.vector_row(points, unit(self.delta(points)?)?)],
            AlongX { line }
            | AlongY { line }
            | AlongZ { line }
            | ParallelXy { line }
            | ParallelXz { line }
            | ParallelYz { line } => {
                let idx: &[usize] = match rule {
                    AlongX { .. } => &[1, 2],
                    AlongY { .. } => &[0, 2],
                    AlongZ { .. } => &[0, 1],
                    ParallelXy { .. } => &[2],
                    ParallelXz { .. } => &[1],
                    _ => &[0],
                };
                let pair = self.ends(line)?;
                let d = self.delta(pair)?;
                ensure!(
                    idx.iter().all(|&k| d[k].abs() <= FIT),
                    "Line does not match the requested direction"
                );
                idx.iter()
                    .map(|&i| self.vector_row(pair, AXES[i]))
                    .collect()
            }
            Midpoint { point, line } => {
                let [a, b] = self.ends(line)?;
                let err = sub(self.delta([a, point])?, mul(self.delta([a, b])?, 0.5));
                ensure!(length(err) <= FIT, "Not at midpoint");
                AXES.map(|w| self.row(&[(point, w), (a, mul(w, -0.5)), (b, mul(w, -0.5))]))
                    .to_vec()
            }
            OnLine { point, line } => self.on_line(point, self.ends(line)?)?,
            Parallel { lines }
            | Collinear { lines }
            | Perpendicular { lines }
            | Angle { lines }
            | EqualLength { lines } => {
                ensure!(lines[0] != lines[1], "Repeated line");
                let a = self.ends(lines[0])?;
                let b = self.ends(lines[1])?;
                let (u, v) = (self.delta(a)?, self.delta(b)?);
                let (m, n) = (length(u), length(v));
                let (s, t) = (unit(u)?, unit(v)?);
                let cos = dot(s, t);
                match rule {
                    EqualLength { .. } => {
                        ensure!((m - n).abs() <= FIT, "Unequal lengths");
                        vec![diff(self.vector_row(a, s), self.vector_row(b, t))]
                    }
                    Parallel { .. } | Collinear { .. } => {
                        let mut out = self.parallel_rows(a, b)?;
                        if matches!(rule, Collinear { .. }) && !b.iter().any(|i| a.contains(i)) {
                            out.extend(self.on_line(b[0], a)?);
                        }
                        out
                    }
                    _ => {
                        if matches!(rule, Perpendicular { .. }) {
                            ensure!(cos.abs() <= 1e-8, "Lines are not perpendicular");
                        } else {
                            let z = unit(cross(s, t))
                                .context("Parallel lines cannot define a regular angle")?;
                            ensure!(
                                dot(z, sub(self.point(b[0])?, self.point(a[0])?)).abs() <= FIT,
                                "Angle requires coplanar lines"
                            );
                        }
                        // d(cos theta) = d(s).t + s.d(t) at the given geometry.
                        let g = mul(sub(t, mul(s, cos)), 1. / m);
                        let h = mul(sub(s, mul(t, cos)), 1. / n);
                        vec![diff(self.vector_row(a, g), self.vector_row(b, mul(h, -1.)))]
                    }
                }
            }
        })
    }

    fn geometry(
        &self,
        allow_repeated: bool,
    ) -> Result<(Basis, Vec<curves::Frame>, Vec<ellipses::Ellipse>)> {
        let count = self.points_mm.len();
        ensure!(
            (count > 0 || !self.curves().is_empty() || !self.ellipses().is_empty())
                && self.ellipses().len() <= 12
                && count <= 64
                && self.curves().len() <= 24
                && self.lines.len() <= 96
                && self.rules().len() <= 384,
            "Use at least one point, circle or ellipse, up to 64 points, 96 lines, 24 circular curves, 12 ellipses and 384 constraints"
        );
        for (i, &p) in self.points_mm.iter().enumerate() {
            check::coord(p)?;
            ensure!(
                allow_repeated || self.points_mm[..i].iter().all(|&q| distance(p, q) > FIT),
                "Repeated point at index {}, share a point index instead",
                i + 1
            );
        }
        let mut seen = HashSet::new();
        for &[a, b] in &self.lines {
            ensure!(length(self.delta([a, b])?) > FIT, "Degenerate line");
            ensure!(seen.insert((a.min(b), a.max(b))), "Duplicate line");
        }
        spline_spec::validate_controls(self.splines(), |i| self.point(i))?;
        spline_spec::validate_fits(self.fits(), true, |i| self.point(i))?;
        let mut basis = Basis::default();
        let frames = self.geometry_basis(&mut basis)?;
        let ellipses = self.ellipse_basis(&mut basis)?;
        Ok((basis, frames, ellipses))
    }
    fn solve(&self) -> Result<Solution> {
        let count = self.points_mm.len();
        let (mut basis, frames, ellipses) = self.geometry(false)?;
        let intrinsic_rank = basis.0.len();
        let mut dependent = vec![];
        let mut increments = vec![];
        for (i, &rule) in self.rules().iter().enumerate() {
            let rows = self
                .rows(rule)
                .with_context(|| format!("Constraint {}", i + 1))?;
            let m = rows.len();
            let start = basis.0.len();
            for row in rows {
                basis.insert(vec![row]);
            }
            let gained = basis.0.len() - start;
            increments.push(gained);
            if gained < m {
                dependent.push(i + 1);
            }
        }
        let rank = basis.0.len();
        let n = self.n();
        let mut mobile = vec![];
        let mut example = None;
        for point in 1..=count {
            let directions = AXES.map(|w| {
                let v = basis.remainder(self.row(&[(point, w)]));
                let m = norm(&v);
                if m > RANK && example.is_none() {
                    example = Some(v.iter().map(|x| x / m).collect::<Row>());
                }
                m > RANK
            });
            let [x, y, z] = directions;
            if x || y || z {
                mobile.push(json!({"point":point,"x":x,"y":y,"z":z}));
            }
        }
        let spline_mobile = self.spline_mobility(&basis)?;
        let fit_spline_mobile = self.fit_mobility(&basis)?;
        let curve_mobile = frames
            .iter()
            .enumerate()
            .map(|(i, f)| f.mobility(self, &basis, &mut example, i + 1))
            .collect::<Vec<_>>();
        let ellipse_mobile = ellipses
            .iter()
            .enumerate()
            .map(|(i, f)| f.mobility(self, &basis, &mut example, i + 1))
            .collect::<Vec<_>>();
        let handle_motion = self.handles().motion(&basis, &mut example)?;
        let ellipse_motion = example
            .as_ref()
            .map(|v| ellipses.iter().map(|f| f.motion(v)).collect::<Vec<_>>());
        let point_motion = example.as_ref().map(|v| {
            v[..count * 3]
                .chunks_exact(3)
                .map(|p| [p[0], p[1], p[2]])
                .collect::<Vec<_>>()
        });
        let curve_motion = example
            .as_ref()
            .map(|v| frames.iter().map(|f| f.motion(v)).collect::<Vec<_>>());
        let mut suggestions = vec![];
        for (i, f) in self.fits().iter().enumerate() {
            for h in &f.handles {
                let rule = GroundFitHandle {
                    spline: i + 1,
                    point: h.point,
                };
                if basis.0.len() < n && basis.insert(self.rows(rule)?) {
                    suggestions.push(rule);
                    let pivot = Ground {
                        point: *index(&f.points, h.point)?,
                    };
                    if basis.0.len() < n && basis.insert(self.rows(pivot)?) {
                        suggestions.push(pivot);
                    }
                }
            }
        }
        let handle_anchor = !suggestions.is_empty()
            || self
                .rules()
                .iter()
                .any(|r| matches!(r, GroundFitHandle { .. }));
        let mut try_rule = |basis: &mut Basis, r| -> Result<()> {
            if basis.0.len() < n && basis.insert(self.rows(r)?) {
                suggestions.push(r);
            }
            Ok(())
        };
        // Use a single independent datum first, preferring the origin. Avoid
        // grounding an arbitrary second point just to consume residual DOFs.
        if !handle_anchor
            && let Some(anchor) = self.points_mm.iter().position(|&p| length(p) <= FIT)
        {
            try_rule(&mut basis, Ground { point: anchor + 1 })?;
        } else if !handle_anchor
            && count > 0
            && self.rules().iter().all(|r| {
                !matches!(
                    r,
                    Ground { .. }
                        | GroundLine { .. }
                        | GroundFitSpline { .. }
                        | GroundSpline { .. }
                        | GroundCurve { .. }
                        | GroundEllipse { .. }
                        | DistanceX { .. }
                        | DistanceY { .. }
                        | DistanceZ { .. }
                )
            })
        {
            try_rule(&mut basis, Ground { point: 1 })?;
        }
        for (i, &pair) in self.lines.iter().enumerate() {
            let line = i + 1;
            let d = self.delta(pair)?;
            let planes = [
                ParallelYz { line },
                ParallelXz { line },
                ParallelXy { line },
            ];
            let axes = [AlongX { line }, AlongY { line }, AlongZ { line }];
            for (k, axis) in axes.into_iter().enumerate() {
                if (0..3).all(|j| j == k || d[j].abs() <= FIT) {
                    try_rule(&mut basis, axis)?;
                }
            }
            for (k, plane) in planes.into_iter().enumerate() {
                if d[k].abs() <= FIT {
                    try_rule(&mut basis, plane)?;
                }
            }
        }
        for (i, frame) in frames.iter().enumerate() {
            let curve = i + 1;
            for (k, rule) in [CurveYz { curve }, CurveXz { curve }, CurveXy { curve }]
                .into_iter()
                .enumerate()
            {
                if length(cross(frame.normal, AXES[k])) <= 1e-8 {
                    try_rule(&mut basis, rule)?;
                }
            }
            try_rule(&mut basis, Radius { curve })?;
        }
        for (j, f) in ellipses.iter().enumerate() {
            let ellipse = j + 1;
            if self.ellipses()[j].linked {
                continue;
            }
            for (k, rule) in [
                EllipseYz { ellipse },
                EllipseXz { ellipse },
                EllipseXy { ellipse },
            ]
            .into_iter()
            .enumerate()
            {
                if length(cross(f.n, AXES[k])) <= 1e-8 {
                    try_rule(&mut basis, rule)?;
                }
            }
        }
        for line in 1..=self.lines.len() {
            try_rule(&mut basis, Length { line })?;
        }
        for spline in self.splines() {
            for points in spline.edges() {
                try_rule(&mut basis, Distance { points })?;
            }
        }
        for fit in self.fits() {
            for points in fit.chords() {
                try_rule(&mut basis, Distance { points })?;
            }
        }
        for point in 1..=count {
            let p = self.point(point)?;
            for (k, r) in [
                DistanceX { point },
                DistanceY { point },
                DistanceZ { point },
            ]
            .into_iter()
            .enumerate()
            {
                if p[k].abs() > FIT {
                    try_rule(&mut basis, r)?;
                }
            }
        }
        // Only a nonzero coordinate difference can constrain a residual axis.
        // Pick one off-plane witness per axis instead of testing every pair.
        for k in 0..3 {
            if basis.0.len() == n {
                break;
            }
            let witness = self
                .points_mm
                .iter()
                .enumerate()
                .max_by(|(_, a), (_, b)| a[k].abs().total_cmp(&b[k].abs()));
            if let Some((j, p)) = witness
                && p[k].abs() > FIT
            {
                for (i, q) in self.points_mm.iter().enumerate() {
                    if q[k].abs() <= FIT {
                        try_rule(
                            &mut basis,
                            Distance {
                                points: [i + 1, j + 1],
                            },
                        )?;
                    }
                }
            }
        }
        let remaining = n - basis.0.len();
        let dof = n - rank;
        let report = json!({"variables":n,"rank":rank,"degrees_of_freedom":dof,"mobile":mobile,
            "handle_unit_motion":handle_motion,"ellipse_unit_motion":ellipse_motion,"ellipse_mobile":ellipse_mobile,"ellipse_contacts":self.ellipse_contacts()?,"ellipse_arcs":self.ellipse_arcs()?,
            "unit_motion":point_motion,"curve_unit_motion":curve_motion,"curve_mobile":curve_mobile,"spline_mobile":spline_mobile,"fit_spline_mobile":fit_spline_mobile,"intrinsic_rank":intrinsic_rank,"rank_gains":increments,"dependent_constraints":dependent,
            "suggestions":suggestions,"remaining_after_suggestions":remaining,
            "scope":"First-order mobility of 3D points, lines, circles, arcs, ellipses, open/closed control splines and interpolating fit points including rigid motion. Active handles contribute two direction rates and one scalar weight rate. Grounded handles also fix the shared fit point. Chords give a lower bound on length. Linked ellipse sources are held fixed. Ellipse rotations use world angular velocity in radians. Joint normalized tangent across point, center, unit-normal and radius variables. Arc endpoint equations are included in intrinsic_rank. Dependence can indicate a singular pose."});
        Ok(Solution {
            dof,
            dependent,
            suggestions,
            remaining,
            report,
        })
    }
    pub fn analyze(&self) -> Result<Value> {
        Ok(self.solve()?.report)
    }
}
impl ConstrainedPath {
    fn rules<'a>(&'a self, s: &'a Solution) -> impl Iterator<Item = SpatialRule> + 'a {
        self.network
            .rules()
            .iter()
            .chain(
                s.suggestions
                    .iter()
                    .filter(|_| self.auto_complete.unwrap_or(false)),
            )
            .copied()
    }
    pub(in crate::modeling) fn validate(&self, s: &mut check::Symbols) -> Result<()> {
        s.add("path", &self.name)?;
        s.fit_counts.insert(
            ("path", self.name.to_lowercase()),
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
            ("path", self.name.to_lowercase()),
            self.network
                .splines()
                .iter()
                .map(|c| c.points().len())
                .collect(),
        );
        let plan = self.network.solve()?;
        ensure!(
            plan.dependent.is_empty(),
            "Dependent or singular constraints {:?}. Inspect inventor_spatial_dof",
            plan.dependent
        );
        ensure!(
            !self.auto_complete.unwrap_or(false) || plan.remaining == 0,
            "No independent full completion found"
        );
        self.network.check_linked_ends()?;
        for (j, e) in self.network.ellipses().iter().enumerate() {
            let id = j + 1;
            s.add("plane", &format!("{}_E{id}_Plane", self.name))?;
            s.add("sketch", &format!("{}_E{id}_Source", self.name))?;
            if e.linked
                && let Some(prefix) = &self.parameter_prefix
            {
                for suffix in ["Major", "Minor"] {
                    s.add("parameter", &format!("{prefix}_E{id}_{suffix}"))?;
                }
            }
        }
        let count = self.rules(&plan).count();
        ensure!(count <= 384, "Completed network exceeds 384 constraints");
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
            for i in 1..=self.rules(&plan).filter(|r| r.dimension()).count() {
                s.add("parameter", &format!("{prefix}_{i}"))?;
            }
        }
        s.budget += 8 * self.network.ellipses().len()
            + self.network.n()
            + self.network.lines.len()
            + self
                .network
                .splines()
                .iter()
                .map(|s| s.points().len())
                .sum::<usize>()
            + self
                .network
                .fits()
                .iter()
                .map(|f| f.points.len())
                .sum::<usize>()
            + count;
        Ok(())
    }
}
