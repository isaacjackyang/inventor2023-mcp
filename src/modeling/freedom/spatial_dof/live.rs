//! Explicit, fail-closed translation between Inventor's sketch and the spatial network.
use super::super::native::{group, locate, pair};
use super::*;
use crate::com::Dispatch;
use spline_spec::{fit_count, normalize_fit};
mod repair;
pub use repair::*;
const ELLIPTICAL_ARC: i32 = 83939584;
const ELLIPSE: i32 = 83939328;
const POINT: i32 = 83937792;
const LINE: i32 = 83937280;
const CIRCLE: i32 = 83939840;
const FIT_HANDLE: i32 = 83980032;
const FIT_SPLINE: i32 = 83939072;
const CONTROL: i32 = control::SPLINE_TYPE;
const ARC: i32 = 83938304;

request!(ReadSpatial {
    document_id: String,
    path: String
});
request!(CompleteSpatial {
    document_id: String,
    path: String,
    fingerprint: String
});

#[derive(Clone)]
struct PathObjects {
    sketch: Obj,
    points: Vec<Obj>,
    lines: Vec<Obj>,
    curves: Vec<Obj>,
    ellipses: Vec<Obj>,
    splines: Vec<Obj>,
    fits: Vec<Obj>,
}

// Keep references to arc slots, never to a point that may be invalidated by
// ConnectTo. Re-read all slots, including those merged earlier in a closed loop.
fn connect_ellipses(
    net: &SpatialNetwork,
    objects: &[Obj],
) -> Result<(std::collections::BTreeMap<usize, Obj>, Vec<Value>)> {
    #[derive(Clone, Copy)]
    struct Slot {
        arc: usize,
        key: &'static str,
        linked: bool,
    }
    let mut groups = std::collections::BTreeMap::<usize, Vec<Slot>>::new();
    let get = |slot: Slot| objects[slot.arc].obj(slot.key);
    let at = |slot: Slot| xyz(&get(slot)?.obj("Geometry")?);
    for (arc, e) in net.ellipses().iter().enumerate() {
        let Some(trim) = e.arc else { continue };
        let mut slots = ["StartSketchPoint", "EndSketchPoint"].map(|key| Slot {
            arc,
            key,
            linked: e.linked,
        });
        let start = net.point(trim.start)?;
        if distance(at(slots[1])?, start) < distance(at(slots[0])?, start) {
            slots.swap(0, 1);
        }
        for (i, slot) in [trim.start, trim.end].into_iter().zip(slots) {
            ensure!(
                distance(at(slot)?, net.point(i)?) <= 1e-5,
                "Incorrect included endpoint {i}"
            );
            groups.entry(i).or_default().push(slot);
        }
    }
    let mut connections = Vec::new();
    for (&i, slots) in groups.iter_mut().filter(|(_, s)| s.len() > 1) {
        // Only a free point may be constrained to a linked reference.
        slots.sort_by_key(|s| !s.linked);
        let anchor = slots[0];
        for &slot in &slots[1..] {
            let target = get(anchor)?;
            let free = get(slot)?;
            if !target.same(&free)? {
                ensure!(!slot.linked, "Cannot move linked endpoint {i}");
                free.call("ConnectTo", vec![target.as_arg()])
                    .with_context(|| format!("Connecting elliptical arcs at point {i}"))?;
            }
        }
        connections.push(json!({"point":i,"ellipses":slots.iter().map(|s|s.arc+1).collect::<Vec<_>>(),"linked_anchor":anchor.linked}));
    }
    let mut points = std::collections::BTreeMap::new();
    for (i, slots) in groups {
        let point = get(slots[0])?;
        ensure!(
            distance(at(slots[0])?, net.point(i)?) <= 1e-5,
            "Connection moved point {i}"
        );
        for &slot in &slots[1..] {
            ensure!(
                point.same(&get(slot)?)?,
                "Inventor did not merge point {i} into a single native endpoint"
            );
        }
        points.insert(i, point);
    }
    Ok((points, connections))
}

impl ConstrainedPath {
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let plan = self.network.solve()?;
        let sources = (1..=self.network.ellipses().len())
            .map(|i| ellipse_source(self, x, i))
            .collect::<Result<Vec<_>>>()?;
        let sketch = x.c.obj("Sketches3D")?.make("Add", vec![])?;
        sketch.set("Name", self.name.as_str())?;
        let pts = sketch.obj("SketchPoints3D")?;
        let mut points = vec![];
        self.network.check_linked_ends()?;
        let mut ellipses = Vec::new();
        let mut counts = [0; 2];
        for ((src, _), spec) in sources.iter().zip(self.network.ellipses()) {
            let id = &mut counts[usize::from(spec.arc.is_some())];
            *id += 1;
            ellipses.push(include_ellipse(&sketch, src, spec, *id)?);
        }
        let (mut owned, connections) = connect_ellipses(&self.network, &ellipses)?;
        for (i, &p) in self.network.points_mm.iter().enumerate() {
            points.push(if let Some(end) = owned.remove(&(i + 1)) {
                end
            } else {
                pts.make("Add", vec![x.p3(p)?.as_arg(), false.into()])?
            });
        }
        let coll = sketch.obj("SketchLines3D")?;
        let mut lines = vec![];
        for &[a, b] in &self.network.lines {
            lines.push(coll.make(
                "AddByTwoPoints",
                vec![
                    index(&points, a)?.as_arg(),
                    index(&points, b)?.as_arg(),
                    false.into(),
                ],
            )?);
        }
        let curves = (1..=self.network.curves().len())
            .map(|i| create_curve(&self.network, i, x, &sketch, &points))
            .collect::<Result<Vec<_>>>()?;
        let mut splines = vec![];
        for spec in self.network.splines() {
            let ids = spec.points();
            let poles = x.collection()?;
            for &id in ids.iter().chain(spec.closed().then(|| &ids[0])) {
                poles.call("Add", vec![index(&points, id)?.as_arg()])?;
            }
            let spline = sketch
                .obj("SketchControlPointSplines3D")?
                .make("Add", vec![poles.as_arg()])?;
            if spec.construction() {
                spline.set("Construction", true)?;
            }
            splines.push(spline);
        }
        let mut fits = vec![];
        for spec in self.network.fits() {
            let fit_points = x.collection()?;
            for &id in &spec.points {
                fit_points.call("Add", vec![index(&points, id)?.as_arg()])?;
            }
            let f = sketch
                .obj("SketchSplines3D")?
                .make("Add", vec![fit_points.as_arg(), spec.method.code().into()])?;
            if spec.closed {
                f.set("Closed", true)?;
            }
            if spec.construction {
                f.set("Construction", true)?;
            }
            spec.activate(&f, x, true)?;
            fits.push(f);
        }
        let native = PathObjects {
            fits,
            ellipses,
            splines,
            curves,
            sketch,
            points,
            lines,
        };
        let mut result = native.apply(
            x,
            &self.network,
            &plan,
            self.rules(&plan),
            self.parameter_prefix.as_deref(),
            self.auto_complete.unwrap_or(false),
        )?;
        result["ellipse_connections"] = json!(connections);
        result["ellipse_sources"] = json!(sources.into_iter().map(|(_, v)| v).collect::<Vec<_>>());
        Ok(result)
    }
}

// Inventor 2023 returns kUnknownConstraintStatus for fit points with no
// independent constraints. Only tolerate this on vertices verified against a
// native fit spline. It never counts as evidence of a fully constrained point.
fn valid_point_states(points: &[i32], net: &SpatialNetwork) -> bool {
    points.len() == net.points_mm.len()
        && points.iter().enumerate().all(|(i, &state)| {
            matches!(state, 51713 | 51714)
                || (state == 51716 && net.fits().iter().any(|f| f.points.contains(&(i + 1))))
        })
}

impl PathObjects {
    fn statuses(&self) -> Result<(Vec<i32>, Vec<i32>)> {
        let states = |items: &[Obj]| {
            items
                .iter()
                .map(|o| o.int("ConstraintStatus"))
                .collect::<Result<Vec<_>>>()
        };
        Ok((states(&self.points)?, states(&self.lines)?))
    }
    fn apply(
        &self,
        x: &Ctx<'_>,
        net: &SpatialNetwork,
        plan: &Solution,
        rules: impl Iterator<Item = SpatialRule>,
        prefix: Option<&str>,
        auto: bool,
    ) -> Result<Value> {
        let p = |id| -> Result<V> { Ok(index(&self.points, id)?.as_arg()) };
        let l = |id| -> Result<V> { Ok(index(&self.lines, id)?.as_arg()) };
        let sp = |id| -> Result<V> { Ok(index(&self.splines, id)?.as_arg()) };
        let el = |id| -> Result<V> { Ok(index(&self.ellipses, id)?.as_arg()) };
        let cv = |id| -> Result<V> { Ok(index(&self.curves, id)?.as_arg()) };
        let geom = self.sketch.obj("GeometricConstraints3D")?;
        let dims = self.sketch.obj("DimensionConstraints3D")?;
        let mut parameters = vec![];
        let mut applied = 0;
        let mut ellipse_joints = Vec::new();
        let mut handle_rules = vec![];
        for (i, rule) in rules.enumerate() {
            let (method, args) = match rule {
                GroundEllipse { ellipse } => ("AddGround", vec![el(ellipse)?]),
                EllipseXy { ellipse } => ("AddParallelToXYPlane", vec![el(ellipse)?]),
                EllipseXz { ellipse } => ("AddParallelToXZPlane", vec![el(ellipse)?]),
                EllipseYz { ellipse } => ("AddParallelToYZPlane", vec![el(ellipse)?]),
                OnEllipse { point, ellipse } => ("AddCoincident", vec![p(point)?, el(ellipse)?]),
                TangentEllipse { line, ellipse } => ("AddTangent", vec![l(line)?, el(ellipse)?]),
                TangentEllipses { ellipses: [a, b] } => ("AddTangent", vec![el(a)?, el(b)?]),
                TangentEllipseArc { ellipse, curve } => {
                    ("AddTangent", vec![el(ellipse)?, cv(curve)?])
                }
                TangentEllipseSpline { ellipse, spline } => {
                    ("AddTangent", vec![el(ellipse)?, sp(spline)?])
                }
                GroundFitHandle { spline, point } => (
                    "AddGround",
                    vec![
                        FitAxis::Handle { spline, point }
                            .object(&self.lines, &self.fits)?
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
                        a.object(&self.lines, &self.fits)?.as_arg(),
                        b.object(&self.lines, &self.fits)?.as_arg(),
                    ],
                ),
                GroundFitSpline { spline } => {
                    ("AddGround", vec![index(&self.fits, spline)?.as_arg()])
                }
                GroundSpline { spline } => ("AddGround", vec![sp(spline)?]),
                TangentSpline { line, spline } => ("AddTangent", vec![l(line)?, sp(spline)?]),
                TangentSplineArc { spline, curve } => ("AddTangent", vec![sp(spline)?, cv(curve)?]),
                TangentSplines { splines: [a, b] } => ("AddTangent", vec![sp(a)?, sp(b)?]),
                GroundCurve { curve } => ("AddGround", vec![cv(curve)?]),
                Radius { curve } => ("AddRadius", vec![cv(curve)?]),
                EqualRadius { curves: [a, b] } => ("AddEqual", vec![cv(a)?, cv(b)?]),
                CurveXy { curve } => ("AddParallelToXYPlane", vec![cv(curve)?]),
                CurveXz { curve } => ("AddParallelToXZPlane", vec![cv(curve)?]),
                CurveYz { curve } => ("AddParallelToYZPlane", vec![cv(curve)?]),
                OnCurve { point, curve } => ("AddCoincident", vec![p(point)?, cv(curve)?]),
                Tangent { line, curve } => ("AddTangent", vec![l(line)?, cv(curve)?]),
                TangentArcs { curves: [a, b] } => ("AddTangent", vec![cv(a)?, cv(b)?]),
                Ground { point } => ("AddGround", vec![p(point)?]),
                GroundLine { line } => ("AddGround", vec![l(line)?]),
                AlongX { line } => ("AddParallelToXAxis", vec![l(line)?]),
                AlongY { line } => ("AddParallelToYAxis", vec![l(line)?]),
                AlongZ { line } => ("AddParallelToZAxis", vec![l(line)?]),
                ParallelXy { line } => ("AddParallelToXYPlane", vec![l(line)?]),
                ParallelXz { line } => ("AddParallelToXZPlane", vec![l(line)?]),
                ParallelYz { line } => ("AddParallelToYZPlane", vec![l(line)?]),
                Parallel { lines: [a, b] } => ("AddParallel", vec![l(a)?, l(b)?]),
                Perpendicular { lines: [a, b] } => ("AddPerpendicular", vec![l(a)?, l(b)?]),
                Collinear { lines: [a, b] } => ("AddCollinear", vec![l(a)?, l(b)?]),
                EqualLength { lines: [a, b] } => ("AddEqual", vec![l(a)?, l(b)?]),
                OnLine { point, line } => ("AddCoincident", vec![p(point)?, l(line)?]),
                Midpoint { point, line } => ("AddMidpoint", vec![p(point)?, l(line)?]),
                Length { line } => ("AddLineLength", vec![l(line)?]),
                Angle { lines: [a, b] } => ("AddTwoLineAngle", vec![l(a)?, l(b)?]),
                Distance { points: [a, b] } => ("AddTwoPointDistance", vec![p(a)?, p(b)?]),
                DistanceX { point } | DistanceY { point } | DistanceZ { point } => {
                    let name = match rule {
                        DistanceX { .. } => "YZ",
                        DistanceY { .. } => "XZ",
                        _ => "XY",
                    };
                    (
                        "AddPointAndPlaneDistance",
                        vec![p(point)?, x.plane(name)?.as_arg()],
                    )
                }
            };
            let collection = if rule.dimension() { &dims } else { &geom };
            let c = collection
                .make(method, args)
                .with_context(|| format!("3D constraint {} {rule:?}", i + 1))?;
            if matches!(rule, GroundFitHandle { .. } | FitHandleRelation { .. }) {
                handle_rules.push((c.clone(), rule));
            }
            if let TangentEllipses { ellipses } = rule {
                ellipse_joints.push((c.clone(), ellipses));
            }
            if rule.dimension() {
                ensure!(!c.flag("Driven")?, "Expected a driving dimension");
                let par = c.obj("Parameter")?;
                if let Some(prefix) = prefix {
                    par.set(
                        "Name",
                        format!("{prefix}_{}", parameters.len() + 1).as_str(),
                    )?;
                }
                parameters.push(json!({"constraint":i+1,"rule":rule,"name":par.text("Name")?,"expression":par.text("Expression")?}));
            }
            applied += 1;
        }
        self.sketch.call("Solve", vec![])?;
        let mut health = self.sketch.int("HealthStatus")?;
        // Solving a 3D handle relation can leave the sketch out of date until
        // Inventor regenerates its part. Never accept the pending state itself.
        if health == 11779 {
            ensure!(
                bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
                "Failed to regenerate part after 3D sketch solve"
            );
            health = self.sketch.int("HealthStatus")?;
        }
        ensure!(health == 11778, "Native 3D sketch health {health}");
        let (points, lines) = self.statuses()?;
        self.verify_curves(net)?;
        self.verify_ellipses(net)?;
        for (constraint, expected) in handle_rules {
            let actual = self.decode(x, &constraint)?;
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
                _ => false,
            };
            ensure!(valid, "Native spatial handle constraint changed");
        }
        for (constraint, mut expected) in ellipse_joints {
            let TangentEllipses { mut ellipses } = self.decode(x, &constraint)? else {
                bail!("Expected native ellipse tangency")
            };
            ellipses.sort();
            expected.sort();
            ensure!(
                ellipses == expected,
                "Native elliptical arc tangency changed"
            );
        }
        let ellipses = self.ellipse_states()?;
        let curves = self.curve_states()?;
        let (splines, lengths) = spline_info(&self.splines)?;
        let native_controls = self.control_geometry()?;
        let (fits, fit_lengths) = spline_info(&self.fits)?;
        spline_spec::verify_fits(&self.read_fits()?, net.fits(), true)?;
        ensure!(
            self.read_splines()? == net.splines(),
            "Native spline controls changed"
        );
        let complete = points
            .iter()
            .chain(&lines)
            .chain(&curves)
            .chain(&ellipses)
            .chain(&fits)
            .chain(&splines)
            .all(|&v| v == 51713);
        ensure!(
            valid_point_states(&points, net)
                && lines
                    .iter()
                    .chain(&curves)
                    .chain(&ellipses)
                    .chain(&fits)
                    .chain(&splines)
                    .all(|v| matches!(*v, 51713 | 51714)),
            "Unexpected entity status. Points {points:?}, lines {lines:?}, curves {curves:?}, ellipses {ellipses:?}, fits {fits:?}, controls {splines:?}"
        );
        ensure!(
            !(auto || plan.dof == 0) || complete,
            "Inventor did not confirm full constraint. Points {points:?}, lines {lines:?}, curves {curves:?}, ellipses {ellipses:?}, fits {fits:?}, controls {splines:?}"
        );
        for (i, (point, &expected)) in self.points.iter().zip(&net.points_mm).enumerate() {
            ensure!(
                distance(xyz(&point.obj("Geometry")?)?, expected) <= 1e-5,
                "Solve moved point {}",
                i + 1
            );
        }
        Ok(
            json!({"path":self.sketch.text("Name")?,"health":health,"initial_dof":plan.dof,
            "constraints_applied":applied,"dimensions":parameters,"fully_constrained":complete,
            "point_status":points,"line_status":lines,"curve_status":curves,"ellipse_status":ellipses,"spline_status":splines,"fit_spline_status":fits,"fit_spline_lengths_mm":fit_lengths,"spline_lengths_mm":lengths,"control_geometry":native_controls}),
        )
    }

    fn read(sketch: Obj) -> Result<Self> {
        let fits = group(&sketch, "SketchSplines3D", 16)?;
        let handles = handle_dof::Owned::collect(&fits)?;
        for item in group(&sketch, "SketchEntities3D", 1252)? {
            let ty = item.int("Type")?;
            if ty == FIT_HANDLE {
                handles.check(&item)?;
                continue;
            }
            ensure!(
                matches!(
                    ty,
                    POINT | LINE | CIRCLE | ARC | CONTROL | FIT_SPLINE | ELLIPSE | ELLIPTICAL_ARC
                ),
                "Unsupported 3D entity {ty}"
            );
        }
        let mut points = handles.filter(group(&sketch, "SketchPoints3D", 576)?, 64)?;
        let splines = group(&sketch, "SketchControlPointSplines3D", 16)?;
        // Some collections expose owned polygon edges and some omit owned points.
        // Preserve all native point indices, adding only genuinely missing identities.
        let mut owned = vec![];
        let mut ids = points
            .iter()
            .map(Obj::identity)
            .collect::<Result<Vec<_>>>()?;
        let mut ellipses = group(&sketch, "SketchEllipses3D", 12)?;
        let arcs = group(&sketch, "SketchEllipticalArcs3D", 12)?;
        ensure!(
            ellipses.len() + arcs.len() <= 12,
            "Too many spatial ellipses"
        );
        for o in &arcs {
            for key in ["StartSketchPoint", "EndSketchPoint"] {
                let p = o.obj(key)?;
                let id = p.identity()?;
                if !ids.contains(&id) {
                    ensure!(points.len() < 64, "Too many 3D points");
                    ids.push(id);
                    points.push(p);
                }
            }
        }
        ellipses.extend(arcs);
        for fit in &fits {
            for j in 1..=fit_count(fit)? {
                let p = fit.indexed("FitPoint", j)?;
                let id = p.identity()?;
                if !ids.contains(&id) {
                    ensure!(points.len() < 64, "Too many 3D points");
                    ids.push(id);
                    points.push(p);
                }
            }
        }
        let mut count = 0;
        let mut check_ownership = false;
        for sp in &splines {
            ensure!(
                !sp.flag("Reference")?,
                "External control spline is unsupported"
            );
            let polygon = control::Polygon::read(sp, 64)?;
            let n = polygon.points.len();
            count += n;
            ensure!(count <= 256, "Too many control points");
            for pole in &polygon.points {
                let id = pole.identity()?;
                if !ids.contains(&id) {
                    ensure!(points.len() < 64, "Too many 3D points");
                    ids.push(id);
                    points.push(pole.clone());
                }
            }
            for i in 1..polygon.slots {
                owned.push(sp.indexed("ControlPolygonSide", i)?.identity()?);
            }
            // Some closed polygons may omit the repeated pole. Never exclude
            // a user line just because it has the same endpoints as the seam.
            if polygon.closed && n == polygon.slots as usize {
                check_ownership = true;
            }
        }
        let mut lines = vec![];
        for line in group(&sketch, "SketchLines3D", 608)? {
            if handles.is_handle(&line)? || owned.contains(&line.identity()?) {
                continue;
            }
            if !check_ownership || !control::is_polygon_side(&line)? {
                lines.push(line);
            }
        }
        ensure!(lines.len() <= 96, "Too many 3D lines");
        for line in &lines {
            ensure!(!line.flag("Reference")?, "Unsupported external line");
        }
        let mut curves = group(&sketch, "SketchCircles3D", 24)?;
        curves.extend(group(&sketch, "SketchArcs3D", 24)?);
        ensure!(curves.len() <= 24, "Use up to 24 circular curves");
        for o in &curves {
            ensure!(!o.flag("Reference")?, "Unsupported external circular curve");
        }
        Ok(Self {
            fits,
            ellipses,
            splines,
            curves,
            sketch,
            points,
            lines,
        })
    }
    fn decode(&self, x: &Ctx<'_>, raw: &Obj) -> Result<SpatialRule> {
        let ty = raw.int("Type")?;
        let dispatcher = match ty {
            83955968 => Dispatch::TangentConstraint3D,
            84008704 => Dispatch::RadiusDimConstraint3D,
            83965952 => Dispatch::GroundConstraint3D,
            83965696 => Dispatch::ParallelConstraint3D,
            83965440 => Dispatch::PerpendicularConstraint3D,
            84055808 => Dispatch::EqualConstraint3D,
            83942144 => Dispatch::CoincidentConstraint3D,
            84000000 => Dispatch::MidpointConstraint3D,
            84059904 => Dispatch::ParallelToXAxisConstraint3D,
            84060160 => Dispatch::ParallelToYAxisConstraint3D,
            84060416 => Dispatch::ParallelToZAxisConstraint3D,
            84060672 => Dispatch::ParallelToXYPlaneConstraint3D,
            84061184 => Dispatch::ParallelToXZPlaneConstraint3D,
            84060928 => Dispatch::ParallelToYZPlaneConstraint3D,
            83971072 => Dispatch::TwoLineAngleDimConstraint3D,
            83971584 => Dispatch::PointAndPlaneDistanceDimConstraint3D,
            83971328 => Dispatch::TwoPointDistanceDimConstraint3D,
            83971840 => Dispatch::LineLengthDimConstraint3D,
            83966208 => Dispatch::CollinearConstraint3D,
            _ => bail!("Unsupported 3D constraint type {ty}"),
        };
        let obj = raw.interface(dispatcher)?;
        let line = |field: &str| locate(&self.lines, &obj.obj(field)?);
        let point = |field: &str| locate(&self.points, &obj.obj(field)?);
        let lines = || pair(&obj, &self.lines, "EntityOne", "EntityTwo");
        Ok(match dispatcher {
            Dispatch::GroundConstraint3D => match obj.obj("Entity")?.int("Type")? {
                POINT => Ground {
                    point: point("Entity")?,
                },
                LINE => GroundLine {
                    line: line("Entity")?,
                },
                ELLIPSE | ELLIPTICAL_ARC => GroundEllipse {
                    ellipse: locate(&self.ellipses, &obj.obj("Entity")?)?,
                },
                FIT_HANDLE => {
                    let (spline, point) = FitAxis::read_ground(&obj.obj("Entity")?, &self.fits)?;
                    GroundFitHandle { spline, point }
                }
                FIT_SPLINE => GroundFitSpline {
                    spline: locate(&self.fits, &obj.obj("Entity")?)?,
                },
                CONTROL => GroundSpline {
                    spline: locate(&self.splines, &obj.obj("Entity")?)?,
                },
                CIRCLE | ARC => GroundCurve {
                    curve: locate(&self.curves, &obj.obj("Entity")?)?,
                },
                _ => bail!("Unsupported ground entity"),
            },
            Dispatch::ParallelConstraint3D | Dispatch::PerpendicularConstraint3D => {
                let perpendicular = matches!(dispatcher, Dispatch::PerpendicularConstraint3D);
                let a = obj.obj("EntityOne")?;
                let b = obj.obj("EntityTwo")?;
                if a.int("Type")? == FIT_HANDLE || b.int("Type")? == FIT_HANDLE {
                    FitHandleRelation {
                        axes: [
                            FitAxis::read(&a, &self.lines, &self.fits)?,
                            FitAxis::read(&b, &self.lines, &self.fits)?,
                        ],
                        perpendicular,
                    }
                } else if perpendicular {
                    Perpendicular { lines: lines()? }
                } else {
                    Parallel { lines: lines()? }
                }
            }
            Dispatch::CollinearConstraint3D => Collinear { lines: lines()? },
            Dispatch::RadiusDimConstraint3D => Radius {
                curve: locate(&self.curves, &obj.obj("Entity")?)?,
            },
            Dispatch::EqualConstraint3D => {
                if obj.obj("EntityOne")?.int("Type")? == LINE {
                    EqualLength { lines: lines()? }
                } else {
                    EqualRadius {
                        curves: pair(&obj, &self.curves, "EntityOne", "EntityTwo")?,
                    }
                }
            }
            Dispatch::TangentConstraint3D => {
                let (mut a, mut b) = (obj.obj("EntityOne")?, obj.obj("EntityTwo")?);
                if a.int("Type")? == CONTROL || b.int("Type")? == CONTROL {
                    if b.int("Type")? != CONTROL {
                        std::mem::swap(&mut a, &mut b);
                    }
                    let spline = locate(&self.splines, &b)?;
                    return Ok(match a.int("Type")? {
                        LINE => TangentSpline {
                            line: locate(&self.lines, &a)?,
                            spline,
                        },
                        ELLIPTICAL_ARC => TangentEllipseSpline {
                            ellipse: locate(&self.ellipses, &a)?,
                            spline,
                        },
                        ARC => TangentSplineArc {
                            curve: locate(&self.curves, &a)?,
                            spline,
                        },
                        CONTROL => TangentSplines {
                            splines: [locate(&self.splines, &a)?, spline],
                        },
                        _ => bail!("Unsupported control spline tangency"),
                    });
                }
                if b.int("Type")? == LINE {
                    std::mem::swap(&mut a, &mut b);
                }
                if a.int("Type")? == ELLIPTICAL_ARC {
                    std::mem::swap(&mut a, &mut b);
                }
                if a.int("Type")? == ELLIPTICAL_ARC && b.int("Type")? == ELLIPTICAL_ARC {
                    TangentEllipses {
                        ellipses: [locate(&self.ellipses, &a)?, locate(&self.ellipses, &b)?],
                    }
                } else if a.int("Type")? == ARC && b.int("Type")? == ELLIPTICAL_ARC {
                    TangentEllipseArc {
                        ellipse: locate(&self.ellipses, &b)?,
                        curve: locate(&self.curves, &a)?,
                    }
                } else if a.int("Type")? == LINE
                    && matches!(b.int("Type")?, ELLIPSE | ELLIPTICAL_ARC)
                {
                    TangentEllipse {
                        line: locate(&self.lines, &a)?,
                        ellipse: locate(&self.ellipses, &b)?,
                    }
                } else if a.int("Type")? == LINE {
                    Tangent {
                        line: locate(&self.lines, &a)?,
                        curve: locate(&self.curves, &b)?,
                    }
                } else {
                    TangentArcs {
                        curves: [locate(&self.curves, &a)?, locate(&self.curves, &b)?],
                    }
                }
            }
            Dispatch::CoincidentConstraint3D => {
                let (mut p, mut l) = (obj.obj("EntityOne")?, obj.obj("EntityTwo")?);
                if p.int("Type")? != POINT {
                    std::mem::swap(&mut p, &mut l);
                }
                let point = locate(&self.points, &p)?;
                if matches!(l.int("Type")?, ELLIPSE | ELLIPTICAL_ARC) {
                    OnEllipse {
                        point,
                        ellipse: locate(&self.ellipses, &l)?,
                    }
                } else if l.int("Type")? == LINE {
                    OnLine {
                        point,
                        line: locate(&self.lines, &l)?,
                    }
                } else {
                    OnCurve {
                        point,
                        curve: locate(&self.curves, &l)?,
                    }
                }
            }
            Dispatch::MidpointConstraint3D => Midpoint {
                point: point("Point")?,
                line: line("Line")?,
            },
            Dispatch::ParallelToXAxisConstraint3D => AlongX {
                line: line("Line")?,
            },
            Dispatch::ParallelToYAxisConstraint3D => AlongY {
                line: line("Line")?,
            },
            Dispatch::ParallelToZAxisConstraint3D => AlongZ {
                line: line("Line")?,
            },
            Dispatch::ParallelToXYPlaneConstraint3D => self.plane_rule(&obj.obj("Entity")?, 2)?,
            Dispatch::ParallelToXZPlaneConstraint3D => self.plane_rule(&obj.obj("Entity")?, 1)?,
            Dispatch::ParallelToYZPlaneConstraint3D => self.plane_rule(&obj.obj("Entity")?, 0)?,
            Dispatch::TwoLineAngleDimConstraint3D => Angle {
                lines: pair(&obj, &self.lines, "LineOne", "LineTwo")?,
            },
            Dispatch::TwoPointDistanceDimConstraint3D => Distance {
                points: pair(&obj, &self.points, "PointOne", "PointTwo")?,
            },
            Dispatch::LineLengthDimConstraint3D => Length {
                line: line("Line")?,
            },
            Dispatch::PointAndPlaneDistanceDimConstraint3D => {
                let plane = obj.obj("Plane")?;
                let point = point("Point")?;
                if plane.same(&x.plane("YZ")?)? {
                    DistanceX { point }
                } else if plane.same(&x.plane("XZ")?)? {
                    DistanceY { point }
                } else if plane.same(&x.plane("XY")?)? {
                    DistanceZ { point }
                } else {
                    bail!("Only the three part origin planes are supported")
                }
            }
            _ => bail!("Unexpected constraint dispatch"),
        })
    }
}

impl PathObjects {
    fn control_geometry(&self) -> Result<Vec<Value>> {
        self.splines.iter().map(control::geometry).collect()
    }
    fn read_splines(&self) -> Result<Vec<ControlSpec>> {
        spline_spec::read_controls(&self.splines, &self.points)
    }
    fn read_fit(&self, o: &Obj) -> Result<FitSpline> {
        spline_spec::read_fit(o, &self.points, true)
    }
    fn read_fits(&self) -> Result<Vec<FitSpline>> {
        self.fits.iter().map(|o| self.read_fit(o)).collect()
    }
    // Points already bound to native FitPoint slots share the spline's
    // coordinates. Endpoints shared by consecutive splines can be
    // deletable, so verify the actual fit slot rather than that flag.
    fn implicit_fit_joint(&self, raw: &Obj, specs: &[FitSpline]) -> Result<bool> {
        if raw.int("Type")? != 83942144 {
            return Ok(false);
        }
        let c = raw.interface(Dispatch::CoincidentConstraint3D)?;
        let mut point = c.obj("EntityOne")?;
        let mut owner = c.obj("EntityTwo")?;
        if point.int("Type")? != POINT {
            std::mem::swap(&mut point, &mut owner);
        }
        if point.int("Type")? != POINT {
            return Ok(false);
        }
        match owner.int("Type")? {
            FIT_SPLINE => {
                let id = locate(&self.fits, &owner)?;
                let vertex = locate(&self.points, &point)?;
                Ok(index(specs, id)?.points.contains(&vertex))
            }
            FIT_HANDLE => {
                FitAxis::read_ground(&owner, &self.fits)?;
                owner.obj("FitPoint")?.same(&point)
            }
            _ => Ok(false),
        }
    }

    // Inventor creates this relation implicitly. Check it against the
    // spline's ordered FitPoint slots, without adding redundant rank rows.
    fn fit_binding(&self, raw: &Obj) -> Result<Option<usize>> {
        let dispatch = match raw.int("Type")? {
            83955712 => Dispatch::SplineFitPointsConstraint3D,
            _ => return Ok(None),
        };
        let o = raw.interface(dispatch)?;
        let id = locate(&self.fits, &o.obj("Spline")?)?;
        let spec = self.read_fit(index(&self.fits, id)?)?;
        let mut ids = group(&o, "Points", 65)?
            .iter()
            .map(|p| locate(&self.points, p))
            .collect::<Result<Vec<_>>>()?;
        normalize_fit(&mut ids, spec.closed)?;
        ensure!(
            ids == spec.points,
            "Native fit constraint and point order disagree on spline {id}"
        );
        Ok(Some(id))
    }
}
fn spline_info(objects: &[Obj]) -> Result<(Vec<i32>, Vec<f64>)> {
    let mut states = vec![];
    let mut lengths = vec![];
    for o in objects {
        states.push(o.int("ConstraintStatus")?);
        let mm = o.number("Length")? * 10.;
        ensure!(mm.is_finite() && mm > 0., "Invalid native spline length");
        lengths.push(mm);
    }
    Ok((states, lengths))
}

struct Review {
    native: PathObjects,
    network: SpatialNetwork,
    solution: Solution,
    report: Value,
}
struct Capture {
    native: PathObjects,
    network: SpatialNetwork,
    report: Value,
    healthy: bool,
    underconstrained: bool,
}
fn capture(x: &Ctx<'_>, name: &str) -> Result<Capture> {
    check::label(name)?;
    ensure!(
        !x.d.flag("RequiresUpdate")?,
        "Update part before reviewing the 3D sketch"
    );
    let version = x.c.text("ModelGeometryVersion")?;
    let native = PathObjects::read(x.c.obj("Sketches3D")?.item(name)?)?;
    let (points, lines) = native.statuses()?;
    let curves = native.curve_states()?;
    let ellipses = native.ellipse_states()?;
    let (splines, lengths) = spline_info(&native.splines)?;
    let (fits, fit_lengths) = spline_info(&native.fits)?;
    let mut bindings = Vec::new();
    let mut constraints = vec![];
    let mut sources = vec![];
    let mut ignored = 0;
    let specs = native.read_ellipses()?;
    let mut points_mm = vec![];
    for (i, p) in native.points.iter().enumerate() {
        points_mm.push(xyz(&p.obj("Geometry")?)?);
        if p.flag("Reference")? {
            ensure!(points[i] == 51713, "Unresolved external point {}", i + 1);
            if specs
                .iter()
                .any(|e| e.linked && e.arc.is_some_and(|a| [a.start, a.end].contains(&(i + 1))))
            {
                continue;
            }
            constraints.push(Ground { point: i + 1 });
            sources.push(json!({"fixed_reference_point":i+1}));
        }
    }
    let segments = native
        .lines
        .iter()
        .map(|l| pair(l, &native.points, "StartSketchPoint", "EndSketchPoint"))
        .collect::<Result<Vec<_>>>()?;
    let fit_specs = native.read_fits()?;
    let mut fit_joints = vec![];
    for collection in ["GeometricConstraints3D", "DimensionConstraints3D"] {
        for (i, o) in group(&native.sketch, collection, 400)?.iter().enumerate() {
            if native.implicit_fit_joint(o, &fit_specs)? {
                fit_joints.push(i + 1);
                continue;
            }
            if let Some(fit) = native.fit_binding(o)? {
                ensure!(!bindings.contains(&fit), "Duplicate fit binding");
                bindings.push(fit);
                continue;
            }
            let mut entry = json!({"collection":collection,"index":i+1,"type":o.int("Type")?});
            if collection == "DimensionConstraints3D" {
                if o.flag("Driven")? {
                    ignored += 1;
                    continue;
                }
                let par = o.obj("Parameter")?;
                entry["parameter"] = json!(par.text("Name")?);
                entry["expression"] = json!(par.text("Expression")?);
            }
            let rule = native
                .decode(x, o)
                .with_context(|| format!("{collection} item {}", i + 1))?;
            sources.push(entry);
            constraints.push(rule);
        }
    }
    let health = native.sketch.int("HealthStatus")?;
    let network = SpatialNetwork {
        points_mm,
        lines: segments,
        curves: Some(native.read_curves()?),
        ellipses: Some(specs),
        control_splines: Some(native.read_splines()?),
        fit_splines: Some(fit_specs),
        constraints: Some(constraints),
    };
    let healthy = health == 11778
        && valid_point_states(&points, &network)
        && lines
            .iter()
            .chain(&curves)
            .chain(&ellipses)
            .chain(&fits)
            .chain(&splines)
            .all(|s| matches!(*s, 51713 | 51714));
    let underconstrained = points
        .iter()
        .chain(&lines)
        .chain(&curves)
        .chain(&ellipses)
        .chain(&fits)
        .chain(&splines)
        .any(|v| *v == 51714);
    let report = json!({"path":name,"geometry_version":version,
        "network":network.snapshot(),
        "health":health,"point_status":points,"line_status":lines,"curve_status":curves,"ellipse_status":ellipses,"spline_status":splines,"fit_spline_status":fits,"fit_spline_lengths_mm":fit_lengths,"spline_lengths_mm":lengths,"control_geometry":native.control_geometry()?,"native_fit_bindings":bindings,"native_fit_joints":fit_joints,"constraint_sources":sources,
        "ignored_driven_dimensions":ignored});
    ensure!(
        x.c.text("ModelGeometryVersion")? == version,
        "Geometry changed while reading 3D sketch"
    );
    Ok(Capture {
        native,
        network,
        report,
        healthy,
        underconstrained,
    })
}
fn review(x: &Ctx<'_>, name: &str) -> Result<Review> {
    let Capture {
        native,
        network,
        mut report,
        healthy,
        underconstrained,
    } = capture(x, name)?;
    let solution = network.solve()?;
    let eligible = healthy
        && underconstrained
        && solution.dependent.is_empty()
        && solution.remaining == 0
        && solution.dof > 0
        && network.rules().len() + solution.suggestions.len() <= 384;
    report["analysis"] = solution.report.clone();
    report["can_complete"] = json!(eligible);
    report["fingerprint"] = json!(references::hash(
        json!(["spatial", id(x.d)?, report]).to_string().as_bytes()
    ));
    Ok(Review {
        native,
        network,
        solution,
        report,
    })
}

pub fn inspect_spatial(a: &Obj, p: ReadSpatial) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    Ok(review(&Ctx { a, d: &d, c: &c }, &p.path)?.report)
}
pub fn complete_spatial(a: &Obj, p: CompleteSpatial) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    transaction(a, &d, "MCP complete 3D sketch", || {
        let r = review(&x, &p.path)?;
        ensure!(
            r.report["fingerprint"] == p.fingerprint,
            "Stale 3D sketch. Review inventor_inspect_spatial_freedom again"
        );
        ensure!(
            r.report["can_complete"] == true,
            "3D sketch not eligible for automatic completion"
        );
        r.native.apply(
            &x,
            &r.network,
            &r.solution,
            r.solution.suggestions.iter().copied(),
            None,
            true,
        )
    })
}
fn create_curve(
    net: &SpatialNetwork,
    id: usize,
    x: &Ctx<'_>,
    s: &Obj,
    points: &[Obj],
) -> Result<Obj> {
    let f = net.frame(id)?;
    let center = x.p3(f.center)?;
    let normal = x.unit(f.normal)?;
    if let Some([a, b]) = f.ends {
        s.obj("SketchArcs3D")?.make(
            "AddByCenterStartEndPoint",
            vec![
                center.as_arg(),
                index(points, a)?.as_arg(),
                index(points, b)?.as_arg(),
                normal.as_arg(),
                true.into(),
            ],
        )
    } else {
        s.obj("SketchCircles3D")?.make(
            "AddByCenterRadius",
            vec![center.as_arg(), normal.as_arg(), (f.radius / 10.).into()],
        )
    }
}

fn curve_geometry(o: &Obj) -> Result<(P3, P3, f64, Option<f64>)> {
    let g = o.obj("Geometry")?;
    let mut normal = unit(inspect::vector(&g.obj("Normal")?)?)?;
    let sweep = if o.int("Type")? == ARC {
        let angle = g.number("SweepAngle")?;
        if angle < 0. {
            normal = mul(normal, -1.);
        }
        Some(angle.abs())
    } else {
        None
    };
    Ok((
        xyz(&o.obj("CenterPoint")?)?,
        normal,
        o.number("Radius")? * 10.,
        sweep,
    ))
}
impl PathObjects {
    fn curve_states(&self) -> Result<Vec<i32>> {
        self.curves
            .iter()
            .map(|o| o.int("ConstraintStatus"))
            .collect()
    }
    fn read_curves(&self) -> Result<Vec<SpatialCurveSpec>> {
        self.curves
            .iter()
            .map(|o| {
                let (center_mm, normal, radius_mm, sweep) = curve_geometry(o)?;
                if let Some(sweep) = sweep {
                    let [start, end] = pair(o, &self.points, "StartSketchPoint", "EndSketchPoint")?;
                    let a = xyz(&index(&self.points, start)?.obj("Geometry")?)?;
                    let b = xyz(&index(&self.points, end)?.obj("Geometry")?)?;
                    let u = sub(a, center_mm);
                    let v = sub(b, center_mm);
                    let predicted = dot(normal, cross(u, v))
                        .atan2(dot(u, v))
                        .rem_euclid(std::f64::consts::TAU);
                    ensure!(
                        (predicted - sweep).abs() < 1e-7 && (length(u) - radius_mm).abs() < 1e-6,
                        "Native arc sweep or radius disagrees with endpoints"
                    );
                    Ok(SpatialCurveSpec::Arc {
                        center_mm,
                        normal,
                        start,
                        end,
                    })
                } else {
                    Ok(SpatialCurveSpec::Circle {
                        center_mm,
                        normal,
                        radius_mm,
                    })
                }
            })
            .collect()
    }
    fn verify_curves(&self, net: &SpatialNetwork) -> Result<()> {
        ensure!(
            self.curves.len() == net.curves().len(),
            "Unexpected curve count"
        );
        for (i, o) in self.curves.iter().enumerate() {
            let expected = net.frame(i + 1)?;
            let (center, normal, radius, sweep) = curve_geometry(o)?;
            ensure!(
                distance(expected.center, center) <= 1e-5
                    && (radius - expected.radius).abs() <= 1e-5
                    && length(cross(normal, expected.normal)) <= 1e-7,
                "Solve changed curve {}",
                i + 1
            );
            if let Some(ends) = expected.ends {
                ensure!(
                    pair(o, &self.points, "StartSketchPoint", "EndSketchPoint")? == ends
                        && dot(normal, expected.normal) > 0.
                        && sweep.is_some_and(|v| (v - expected.sweep).abs() <= 1e-7),
                    "Solve changed arc orientation or endpoints"
                );
            } else {
                ensure!(sweep.is_none(), "Expected a circle");
            }
        }
        Ok(())
    }
    fn plane_rule(&self, entity: &Obj, k: usize) -> Result<SpatialRule> {
        if matches!(entity.int("Type")?, ELLIPSE | ELLIPTICAL_ARC) {
            let ellipse = locate(&self.ellipses, entity)?;
            Ok([
                EllipseYz { ellipse },
                EllipseXz { ellipse },
                EllipseXy { ellipse },
            ][k])
        } else if entity.int("Type")? == LINE {
            let line = locate(&self.lines, entity)?;
            Ok([
                ParallelYz { line },
                ParallelXz { line },
                ParallelXy { line },
            ][k])
        } else {
            let curve = locate(&self.curves, entity)?;
            Ok([CurveYz { curve }, CurveXz { curve }, CurveXy { curve }][k])
        }
    }
}

// SketchEllipses3D has no Add in Interop 27.0. Create the planar source
// before its consumer in the part history, then Include into the new 3D sketch.
fn ellipse_source(job: &ConstrainedPath, x: &Ctx<'_>, i: usize) -> Result<(Obj, Value)> {
    let e = index(job.network.ellipses(), i)?;
    let f = job.network.ellipse(i)?;
    let plane = x.c.obj("WorkPlanes")?.make(
        "AddFixed",
        vec![
            x.p3(f.c)?.as_arg(),
            x.unit(f.u)?.as_arg(),
            x.unit(f.v)?.as_arg(),
            false.into(),
        ],
    )?;
    let plane_name = format!("{}_E{i}_Plane", job.name);
    let sketch_name = format!("{}_E{i}_Source", job.name);
    plane.set("Name", plane_name.as_str())?;
    plane.set("Visible", false)?;
    let s =
        x.c.obj("Sketches")?
            .make("Add", vec![plane.as_arg(), false.into()])?;
    s.set("Name", sketch_name.as_str())?;
    let project = |p| s.make("ModelToSketchSpace", vec![x.p3(p)?.as_arg()]);
    let center = project(f.c)?;
    let along = project(cage::add(f.c, mul(f.u, 1.)))?;
    let local = |p: &Obj| -> Result<P2> { Ok([p.number("X")? * 10., p.number("Y")? * 10.]) };
    let origin = local(&center)?;
    let axis = super::super::unit(super::super::minus(local(&along)?, origin))?;
    let vector =
        x.a.obj("TransientGeometry")?
            .make("CreateUnitVector2d", vec![axis[0].into(), axis[1].into()])?;
    let pts = s.obj("SketchPoints")?;
    // Inventor 2023 creates its own CenterSketchPoint for an elliptical
    // arc even when Add receives a sketch point. Ground the actual center.
    let mut args = vec![
        center.as_arg(),
        vector.as_arg(),
        (f.a / 10.).into(),
        (f.b / 10.).into(),
    ];
    let o = if let Some(mut span) = f.span(&job.network)? {
        let minor = super::super::minus(local(&project(cage::add(f.c, f.v))?)?, origin);
        if axis[0] * minor[1] - axis[1] * minor[0] < 0. {
            span.start = (-span.start).rem_euclid(std::f64::consts::TAU);
            span.sweep = -span.sweep;
        }
        let (_, start, sweep) = span.native();
        let (start, sweep) = crate::modeling::ellipse_angles::sketch_angles(f.a, f.b, start, sweep);
        args.extend([V::from(start), V::from(sweep)]);
        s.obj("SketchEllipticalArcs")?.make("Add", args)?
    } else {
        s.obj("SketchEllipses")?.make("Add", args)?
    };
    let geom = s.obj("GeometricConstraints")?;
    let mut dimensions = vec![];
    if e.linked {
        let c = o.obj("CenterSketchPoint")?;
        // The witness fixes the axis even if Inventor chose a different sketch basis.
        let witness = pts.make("Add", vec![along.as_arg(), false.into()])?;
        let guide = s
            .obj("SketchLines")?
            .make("AddByTwoPoints", vec![c.as_arg(), witness.as_arg()])?;
        guide.set("Construction", true)?;
        for point in [&c, &witness] {
            geom.call("AddGround", vec![point.as_arg()])?;
        }
        geom.call(
            "AddParallel",
            vec![o.as_arg(), guide.as_arg(), true.into(), true.into()],
        )?;
        if e.arc.is_some() {
            // Preserve endpoint polar directions when the two radii change.
            let mut guides = vec![(axis, guide)];
            for property in ["StartSketchPoint", "EndSketchPoint"] {
                let p = o.obj(property)?;
                let direction =
                    super::super::unit(super::super::minus(local(&p.obj("Geometry")?)?, origin))?;
                let pos = guides
                    .iter()
                    .position(|(v, _)| (v[0] * direction[1] - v[1] * direction[0]).abs() < 1e-12);
                let j = if let Some(k) = pos {
                    k
                } else {
                    let end =
                        super::super::minus(origin, super::super::scale(direction, -f.a - 5.));
                    let pin = pts.make("Add", vec![x.p2(end)?.as_arg(), false.into()])?;
                    let ray = s
                        .obj("SketchLines")?
                        .make("AddByTwoPoints", vec![c.as_arg(), pin.as_arg()])?;
                    ray.set("Construction", true)?;
                    geom.call("AddGround", vec![pin.as_arg()])?;
                    guides.push((direction, ray));
                    guides.len() - 1
                };
                geom.call("AddCoincident", vec![p.as_arg(), guides[j].1.as_arg()])?;
            }
        }
        for (major, suffix, radius, dir) in [
            (true, "Major", f.a, axis),
            (false, "Minor", f.b, super::super::rot(axis)),
        ] {
            let pos = super::super::minus(origin, super::super::scale(dir, -radius - 5.));
            let dim = s.obj("DimensionConstraints")?.make(
                "AddEllipseRadius",
                vec![
                    o.as_arg(),
                    major.into(),
                    x.p2(pos)?.as_arg(),
                    true.into(),
                    false.into(),
                ],
            )?;
            ensure!(!dim.flag("Driven")?, "Expected a driving ellipse radius");
            let par = dim.obj("Parameter")?;
            if let Some(prefix) = &job.parameter_prefix {
                par.set("Name", format!("{prefix}_E{i}_{suffix}").as_str())?;
            }
            ensure!(
                (par.number("Value")? * 10. - radius).abs() <= 1e-5,
                "Source radius mismatch"
            );
            dimensions.push(json!({"major":major,"name":par.text("Name")?,"expression":par.text("Expression")?,"radius_mm":radius}));
        }
    } else {
        geom.call("AddGround", vec![o.as_arg()])?;
    }
    s.call("Solve", vec![])?;
    s.set("Visible", false)?;
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
        "Failed to solve ellipse source"
    );
    let source_status = s.int("ConstraintStatus")?;
    let arc_status = o.int("ConstraintStatus")?;
    let actual_sketch = s.text("Name")?;
    let actual_plane = plane.text("Name")?;
    ensure!(
        actual_sketch == sketch_name && actual_plane == plane_name,
        "Unexpected source names {actual_sketch} or {actual_plane}"
    );
    ensure!(
        source_status == 51713,
        "Ellipse source status {source_status} (ellipse {arc_status}, center {})",
        o.obj("CenterSketchPoint")?.int("ConstraintStatus")?
    );
    Ok((
        o,
        json!({"ellipse":i,"plane":plane_name,"sketch":sketch_name,"linked":e.linked,"dimensions":dimensions,"source_status":source_status,"ellipse_status":arc_status}),
    ))
}

fn include_ellipse(sketch: &Obj, source: &Obj, spec: &SpatialEllipse, id: usize) -> Result<Obj> {
    let item = sketch.make("Include", vec![source.as_arg()])?;
    let group = if spec.arc.is_some() {
        "SketchEllipticalArcs3D"
    } else {
        "SketchEllipses3D"
    };
    let e = sketch.obj(group)?.item(id as i32)?;
    ensure!(
        item.same(&e)?,
        "Ellipse inclusion returned unexpected geometry"
    );
    if !spec.linked && e.flag("Reference")? {
        e.set("Reference", false)?;
    }
    if spec.linked {
        ensure!(
            e.flag("Reference")? && e.obj("ReferencedEntity")?.same(source)?,
            "Ellipse link did not resolve to its source"
        );
    }
    if e.flag("Construction")? != spec.construction {
        e.set("Construction", spec.construction)?;
    }
    Ok(e)
}

impl PathObjects {
    fn ellipse_states(&self) -> Result<Vec<i32>> {
        self.ellipses
            .iter()
            .map(|o| {
                let status = o.int("ConstraintStatus")?;
                if o.flag("Reference")? {
                    ensure!(
                        status == 51713 && o.obj("ReferencedEntity").is_ok(),
                        "Unresolved reference ellipse"
                    );
                }
                Ok(status)
            })
            .collect()
    }
    fn read_ellipses(&self) -> Result<Vec<SpatialEllipse>> {
        self.ellipses
            .iter()
            .map(|o| {
                let geo = o.obj("Geometry")?;
                let (normal, arc) = if o.int("Type")? == ELLIPTICAL_ARC {
                    let n = unit(cross(
                        inspect::vector(&geo.obj("MajorAxis")?)?,
                        inspect::vector(&geo.obj("MinorAxis")?)?,
                    ))?;
                    let [start, end] = pair(o, &self.points, "StartSketchPoint", "EndSketchPoint")?;
                    let sweep = o.number("SweepAngle")?;
                    (
                        n,
                        Some(super::super::EllipseTrim {
                            start,
                            end,
                            counterclockwise: Some(sweep > 0.),
                        }),
                    )
                } else {
                    (unit(inspect::vector(&geo.obj("Normal")?)?)?, None)
                };
                let spec = SpatialEllipse {
                    center_mm: xyz(&o.obj("CenterPoint")?)?,
                    normal,
                    arc,
                    major_axis: unit(inspect::vector(&o.obj("MajorAxisVector")?)?)?,
                    major_radius_mm: o.number("MajorRadius")? * 10.,
                    minor_radius_mm: o.number("MinorRadius")? * 10.,
                    linked: o.flag("Reference")?,
                    construction: o.flag("Construction")?,
                };
                if let Some(a) = arc {
                    let sweep = o.number("SweepAngle")?;
                    let span = super::super::elliptical_arc::Span {
                        ends: [a.start, a.end],
                        start: o.number("StartAngle")?.rem_euclid(std::f64::consts::TAU),
                        sweep,
                    };
                    let f = spec.frame(0)?;
                    ensure!(
                        sweep.abs() > 1e-10 && sweep.abs() < std::f64::consts::TAU,
                        "Invalid elliptical arc sweep"
                    );
                    for (id, t) in [(a.start, span.start), (a.end, span.start + sweep)] {
                        let actual = xyz(&index(&self.points, id)?.obj("Geometry")?)?;
                        let expected = cage::add(
                            f.c,
                            cage::add(mul(f.u, f.a * t.cos()), mul(f.v, f.b * t.sin())),
                        );
                        ensure!(
                            distance(actual, expected) <= 1e-5,
                            "Native elliptical arc endpoint mismatch"
                        );
                    }
                    let len = span.measure(f.a, f.b).0;
                    ensure!(
                        (o.number("Length")? * 10. - len).abs() <= 1e-6 * len.max(1.),
                        "Native elliptical arc length mismatch"
                    );
                    return Ok(spec);
                }
                let area = std::f64::consts::PI * spec.major_radius_mm * spec.minor_radius_mm;
                ensure!(
                    (o.number("Area")? * 100. - area).abs() <= 1e-6 * area.max(1.),
                    "Native ellipse area mismatch"
                );
                Ok(spec)
            })
            .collect()
    }
    fn verify_ellipses(&self, net: &SpatialNetwork) -> Result<()> {
        let actual = self.read_ellipses()?;
        ensure!(
            actual.len() == net.ellipses().len()
                && self.sketch.obj("SketchEllipses3D")?.int("Count")?
                    + self.sketch.obj("SketchEllipticalArcs3D")?.int("Count")?
                    == actual.len() as i32,
            "Ellipse count changed"
        );
        for (i, (want, got)) in net.ellipses().iter().zip(actual).enumerate() {
            ensure!(
                want.frame(0)?.same_trim(net, got.frame(0)?)?
                    && want.linked == got.linked
                    && want.construction == got.construction
                    && want.frame(0)?.same(got.frame(0)?, 1e-5),
                "Solve changed spatial ellipse {}",
                i + 1
            );
        }
        Ok(())
    }
}

#[cfg(test)]
mod fit_tests {
    use super::*;

    #[test]
    fn only_indexed_fit_points_may_have_unknown_constraint_status() -> Result<()> {
        let network: SpatialNetwork = serde_json::from_value(json!({
            "points_mm": [[0,0,0],[1,1,1],[2,0,2],[3,0,1]],
            "lines": [[3,4]],
            "fit_splines": [{"points":[1,2,3]}]
        }))?;
        assert!(valid_point_states(&[51716, 51716, 51714, 51713], &network));
        assert!(!valid_point_states(&[51713, 51713, 51714, 51716], &network));
        assert!(!valid_point_states(&[51715, 51713, 51714, 51713], &network));
        assert!(!valid_point_states(&[51716, 51716, 51714], &network));
        Ok(())
    }

    #[test]
    fn normalize_seam_only_when_closed() -> Result<()> {
        let mut ids = vec![3, 1, 2, 3];
        assert!(normalize_fit(&mut ids, false).is_err());
        normalize_fit(&mut ids, true)?;
        assert_eq!(ids, [3, 1, 2]);
        for mut bad in [
            vec![],
            vec![1, 2],
            vec![1, 2, 1],
            vec![1, 2, 2, 3],
            vec![1, 2, 3, 1, 1],
            (1..=65).collect(),
        ] {
            assert!(normalize_fit(&mut bad, true).is_err());
        }
        Ok(())
    }
}
