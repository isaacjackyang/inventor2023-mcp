//! Read-only frames from explicit geometry, IAM sketches or an IPT occurrence.
use super::*;
use crate::modeling::nurbs::sweep_shape::SplineGeometry;
mod ellipse;
mod fixed;
mod part;

request!(PathFrames {
    source: FrameSource
});

#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum FrameSource {
    Route {
        path: route::Route,
        /// Assembly position of the first station, in mm.
        origin_mm: P3,
        direction: P3,
        x_direction: P3,
    },
    Helix(super::helix::HelixRail),
    Sketch {
        document_id: String,
        guide: GuidePath,
    },
    /// Native line, arc or spline on a saved standalone IPT. Frames use root IAM space.
    PartSketch {
        document_id: String,
        /// Exact top-level occurrence name from assembly_tree.
        occurrence: String,
        guide: GuidePath,
    },
    /// Native line, arc or spline inside a rigid chain of grounded IAM occurrences.
    NestedPartSketch {
        document_id: String,
        /// 2-32 exact occurrence names, from root subassembly to leaf IPT.
        path: Vec<String>,
        guide: GuidePath,
    },
}

impl PathFrames {
    pub fn needs_inventor(&self) -> bool {
        matches!(
            self.source,
            FrameSource::Sketch { .. }
                | FrameSource::PartSketch { .. }
                | FrameSource::NestedPartSketch { .. }
        )
    }
}

#[derive(Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GuidePath {
    pub sketch: String,
    /// Connected traversal order in one unconsumed planar sketch.
    pub curves: Vec<GuideCurve>,
    pub locations: route::Locations,
}

#[derive(Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GuideCurve {
    pub kind: GuideKind,
    /// One-based index within the selected sketch collection.
    pub index: usize,
    /// Travel from EndSketchPoint to StartSketchPoint.
    #[serde(default)]
    pub reverse: bool,
    /// For an external IPT fixed_spline only. Supply nonuniform weights for
    /// guidance when Inventor retained only the polynomial control net.
    /// First inspect fixed_splines without this field. Never modifies the IPT.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fixed_weights: Option<fixed::FixedWeights>,
}

#[derive(Clone, Copy, Serialize, Deserialize, JsonSchema, PartialEq, Eq, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
pub enum GuideKind {
    Line,
    Arc,
    /// Native open elliptical arc. Resolved into exact rational spans.
    EllipticalArc,
    /// Open planar clamped spline, degree 1-3, with positive weights.
    FixedSpline,
    /// Open planar control point spline with the same restrictions.
    ControlPointSpline,
    /// Open fit spline, if represented by supported clamped spans.
    Spline,
}

pub(super) struct Resolved {
    pub points: Vec<P3>,
    pub identities: Value,
    pub report: Value,
}

fn evaluate(path: &route::Route, frame: &Frame, identities: Value) -> Result<Resolved> {
    check::coord(frame.origin)?;
    let sample = path.sample()?;
    let frames = path.frames(&sample, frame.origin, frame.x, frame.y)?;
    let [a, b] = sample.points_mm[0];
    let points: Vec<_> = sample
        .points_mm
        .iter()
        .map(|&[u, v]| frame.world([u - a, v - b]))
        .collect();
    let report = json!({
        "path":path, "frames":frames, "sample":sample, "points_mm":points,
        "origin_mm":frame.origin,"x_direction":frame.x,"y_direction":frame.y,"direction":frame.z,
        "identities":identities,"can_apply":false
    });
    Ok(Resolved {
        points,
        identities,
        report,
    })
}

pub fn assembly_path_frames(a: Option<&Obj>, p: PathFrames) -> Result<Value> {
    match p.source {
        FrameSource::Route {
            path,
            origin_mm,
            direction,
            x_direction,
        } => {
            let x = unit(x_direction)?;
            let z = unit(direction)?;
            ensure!(dot(x, z).abs() < 1e-9, "Path axes must be perpendicular");
            let frame = Frame {
                origin: origin_mm,
                x,
                y: unit(cross(z, x))?,
                z,
            };
            let mut report = evaluate(&path, &frame, Value::Null)?.report;
            report["kind"] = json!("route");
            Ok(report)
        }
        FrameSource::Helix(rail) => rail.evaluate(),
        FrameSource::Sketch { document_id, guide } => sketch_report(a, &document_id, &guide, None),
        FrameSource::PartSketch {
            document_id,
            occurrence,
            guide,
        } => sketch_report(
            a,
            &document_id,
            &guide,
            Some(std::slice::from_ref(&occurrence)),
        ),
        FrameSource::NestedPartSketch {
            document_id,
            path,
            guide,
        } => {
            GuidePath::check_nested_path(&path)?;
            sketch_report(a, &document_id, &guide, Some(&path))
        }
    }
}

fn sketch_report(
    a: Option<&Obj>,
    document_id: &str,
    guide: &GuidePath,
    occurrence: Option<&[String]>,
) -> Result<Value> {
    let a = a.context("Reading an assembly guide sketch requires Inventor")?;
    let d = target(a, document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    ensure!(
        !d.flag("RequiresUpdate")?,
        "Update before reading the guide"
    );
    let version = c.text("ModelGeometryVersion")?;
    let x = Ctx { a, d: &d, c: &c };
    let mut report = match occurrence {
        Some(names) => guide.part_frame_report(&x, names)?,
        None => guide.frame_report(&x)?,
    };
    ensure!(
        !d.flag("RequiresUpdate")? && version == c.text("ModelGeometryVersion")?,
        "Assembly changed while reading the guide"
    );
    report["geometry_version"] = json!(version);
    report["document_id"] = json!(document_id);
    Ok(report)
}

fn axes(x: &Ctx<'_>, sketch: &Obj) -> Result<Frame> {
    let at = |uv| xyz(&sketch.make("SketchToModelSpace", vec![x.p2(uv)?.as_arg()])?);
    let origin = at([0., 0.])?;
    let u = sub(at([1., 0.])?, origin);
    let v = sub(at([0., 1.])?, origin);
    ensure!(
        (dot(u, u) - 1.).abs() < 1e-8 && (dot(v, v) - 1.).abs() < 1e-8 && dot(u, v).abs() < 1e-9,
        "Invalid sketch coordinate system"
    );
    Ok(Frame {
        origin,
        x: unit(u)?,
        y: unit(v)?,
        z: unit(cross(u, v))?,
    })
}

fn point_on_plane(frame: &Frame, pt: &Obj) -> Result<P2> {
    let uv = inspect::xy(pt)?;
    check::coord(uv)?;
    ensure!(
        select::distance(frame.world(uv), xyz(&pt.obj("Geometry3d")?)?) < EPS,
        "Guide point is off the sketch plane or has inconsistent coordinates"
    );
    Ok(uv)
}

fn separation(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn rotated(center: P2, start: P2, radians: f64) -> P2 {
    let (s, c) = radians.sin_cos();
    let (u, v) = (start[0] - center[0], start[1] - center[1]);
    [center[0] + u * c - v * s, center[1] + v * c + u * s]
}

fn signed_sweep(axis: P3, normal: P3, sweep: f64, opposed: bool) -> Result<f64> {
    let normal = unit(normal)?;
    let sense = dot(axis, normal);
    ensure!(
        select::norm(cross(axis, normal)) < 1e-8,
        "Guide arc is off the sketch plane"
    );
    ensure!(
        sweep.abs() > 0. && sweep.abs() < std::f64::consts::TAU,
        "Invalid guide arc sweep"
    );
    Ok(sweep * sense.signum() * if opposed { -1. } else { 1. })
}

fn local_pole(frame: &Frame, p: P3) -> Result<P2> {
    let dir = sub(p, frame.origin);
    let xy = [dot(dir, frame.x), dot(dir, frame.y)];
    check::coord(xy)?;
    ensure!(
        select::distance(frame.world(xy), p) < 1e-6,
        "Guide spline control point is off the sketch plane"
    );
    Ok(xy)
}

// Keep one identity per native curve. For station sampling, split only at
// native knots and elevate the degree without fitting or flattening.
fn spline_segments(
    shape: &SplineGeometry,
    frame: &Frame,
    start: P2,
    end: P2,
) -> Result<Vec<route::Leg>> {
    let mut legs = Vec::new();
    let mut current = start;
    for ([p0, p1, p2, p3], weights) in shape.guide_cubics()? {
        ensure!(
            separation(local_pole(frame, p0)?, current) < 1e-6,
            "Discontinuous guide spans"
        );
        current = local_pole(frame, p3)?;
        let control1_mm = local_pole(frame, p1)?;
        let control2_mm = local_pole(frame, p2)?;
        legs.push(if weights.iter().all(|w| *w == weights[0]) {
            route::Leg::Cubic {
                control1_mm,
                control2_mm,
                end_mm: current,
            }
        } else {
            route::Leg::RationalCubic {
                control1_mm,
                control2_mm,
                end_mm: current,
                weights,
            }
        });
    }
    ensure!(
        !legs.is_empty() && separation(current, end) < 1e-6,
        "Invalid guide spline end"
    );
    Ok(legs)
}

fn native_spline(
    entity: &Obj,
    frame: &Frame,
    start: P2,
    end: P2,
) -> Result<(SplineGeometry, bool, f64)> {
    ensure!(
        !entity.flag("Reference")?,
        "Use a local sketch spline without projections"
    );
    let shape = SplineGeometry::read(entity)?;
    let a = frame.world(start);
    let b = frame.world(end);
    let first = *shape.poles_mm.first().context("Missing spline poles")?;
    let reverse = select::distance(first, b) < 1e-6;
    let (lo, hi) = if reverse { (b, a) } else { (a, b) };
    let length = entity.number("Length")? * 10.;
    shape.validate(lo, hi, length)?;
    Ok((shape, reverse, length))
}

impl GuidePath {
    fn validate(&self) -> Result<()> {
        check::label(&self.sketch)?;
        ensure!(
            (1..=128).contains(&self.curves.len()),
            "Use 1-128 guide curves"
        );
        let mut seen = BTreeSet::new();
        for c in &self.curves {
            ensure!(
                (1..=i32::MAX as usize).contains(&c.index),
                "Use one-based guide curve indices"
            );
            ensure!(seen.insert((c.kind, c.index)), "Duplicate guide curve");
            if let Some(explicit) = &c.fixed_weights {
                ensure!(
                    c.kind == GuideKind::FixedSpline,
                    "fixed_weights requires fixed_spline"
                );
                explicit.validate()?;
            }
        }
        Ok(())
    }

    pub(in crate::modeling) fn frame_report(&self, x: &Ctx<'_>) -> Result<Value> {
        Ok(self.resolve(x)?.report)
    }

    pub(super) fn resolve(&self, x: &Ctx<'_>) -> Result<Resolved> {
        self.validate()?;
        let sketch = x.sketch(&self.sketch)?;
        self.resolve_sketch(x, &sketch, None)
    }

    fn resolve_sketch(
        &self,
        x: &Ctx<'_>,
        sketch: &Obj,
        source: Option<&part::Source>,
    ) -> Result<Resolved> {
        ensure!(
            sketch.text("Name")? == self.sketch
                && sketch.int("HealthStatus")? == 11778
                && !sketch.flag("DeferUpdates")?
                && !sketch.flag("Consumed")?
                && !sketch.flag("IsOwnedByFeature")?,
            "Use a healthy, up-to-date, unconsumed and unowned {} guide sketch",
            if source.is_some() { "part" } else { "assembly" }
        );
        let mut frame = axes(x, sketch)?;
        let mut fixed_splines = Vec::new();
        let mut segments = Vec::new();
        let mut ids = Vec::new();
        let mut curve_indices = Vec::new();
        let mut map_spans = false;
        let mut seen = BTreeSet::new();
        let mut first = None;
        let mut previous = None;
        for (index, sel) in self.curves.iter().enumerate() {
            ensure!(
                sel.fixed_weights.is_none() || source.is_some(),
                "fixed_weights requires an external IPT guide"
            );
            let collection = match sel.kind {
                GuideKind::Line => "SketchLines",
                GuideKind::Arc => "SketchArcs",
                GuideKind::EllipticalArc => "SketchEllipticalArcs",
                GuideKind::FixedSpline => "SketchFixedSplines",
                GuideKind::ControlPointSpline => "SketchControlPointSplines",
                GuideKind::Spline => "SketchSplines",
            };
            let e = sketch.obj(collection)?.item(sel.index as i32)?;
            let curve = key(&e)?;
            ensure!(
                e.obj("Parent")?.same(sketch)? && seen.insert(curve.clone()),
                "Duplicate or foreign guide curve"
            );
            let a = e.obj("StartSketchPoint")?;
            let b = e.obj("EndSketchPoint")?;
            if source.is_some() {
                for native in [&e, &a, &b] {
                    part::require_native(native)?;
                }
            }
            let mut identity = json!({"kind":sel.kind,"index":sel.index,"reverse":sel.reverse,
                "curve":curve,"start":key(&a)?,"end":key(&b)?});
            let mut start = point_on_plane(&frame, &a)?;
            let mut end = point_on_plane(&frame, &b)?;
            if sel.reverse {
                std::mem::swap(&mut start, &mut end);
            }
            ensure!(separation(start, end) > EPS, "Ambiguous guide endpoints");
            if let Some(prev) = previous {
                ensure!(
                    separation(start, prev) < EPS,
                    "Disconnected guide curves or wrong traversal order"
                );
                start = prev;
            }
            first.get_or_insert(start);
            let prior = segments.len();
            if matches!(sel.kind, GuideKind::Line | GuideKind::Arc) {
                let geometry = e.obj("Geometry3d")?;
                let g0 = xyz(&geometry.obj("StartPoint")?)?;
                let g1 = xyz(&geometry.obj("EndPoint")?)?;
                let agrees = |p, q| {
                    select::distance(g0, frame.world(p)) < EPS
                        && select::distance(g1, frame.world(q)) < EPS
                };
                let opposed = agrees(end, start);
                ensure!(
                    agrees(start, end) != opposed,
                    "Guide geometry endpoints disagree with its sketch points"
                );
                let length = e.number("Length")? * 10.;
                if sel.kind == GuideKind::Line {
                    ensure!(
                        (length - separation(start, end)).abs() < EPS,
                        "Guide line length changed"
                    );
                    segments.push(route::Leg::Line { end_mm: end });
                } else {
                    let cp = e.obj("CenterSketchPoint")?;
                    if source.is_some() {
                        part::require_native(&cp)?;
                    }
                    identity["center"] = json!(key(&cp)?);
                    let center = point_on_plane(&frame, &cp)?;
                    let radius = separation(start, center);
                    let turn = signed_sweep(
                        frame.z,
                        inspect::vector(&geometry.obj("Normal")?)?,
                        geometry.number("SweepAngle")?,
                        opposed,
                    )?;
                    let expected = rotated(center, start, turn);
                    let mid = frame.world(rotated(center, start, turn * 0.5));
                    let evaluator = geometry.obj("Evaluator")?;
                    let [lo, hi] = evaluator.out_numbers::<2>("GetParamExtents")?;
                    ensure!(
                        select::distance(frame.world(center), xyz(&geometry.obj("Center")?)?) < EPS
                            && (radius - geometry.number("Radius")? * 10.).abs() < EPS
                            && (length - radius * turn.abs()).abs() < EPS
                            && (e.number("SweepAngle")?.abs() - turn.abs()).abs() < 1e-8
                            && separation(expected, end) < EPS
                            && select::distance(
                                mid,
                                evaluator.curve_value((lo + hi) * 0.5, false)?
                            ) < EPS,
                        "Guide arc center, radius, signed sweep or endpoints disagree"
                    );
                    segments.push(route::Leg::Arc {
                        center_mm: center,
                        sweep_deg: turn.to_degrees(),
                    });
                    end = expected;
                }
            } else if sel.kind == GuideKind::EllipticalArc {
                map_spans = true;
                let cp = e.obj("CenterSketchPoint")?;
                if source.is_some() {
                    part::require_native(&cp)?;
                }
                identity["center"] = json!(key(&cp)?);
                let center = point_on_plane(&frame, &cp)?;
                segments.extend(ellipse::read(&e, &frame, center, start, end, sel.reverse)?);
            } else {
                map_spans = true;
                if source.is_some() {
                    part::check_spline_points(&e, sketch, &frame, sel.kind, &mut identity)?;
                }
                let (mut shape, reverse, length) = native_spline(&e, &frame, start, end)?;
                if sel.kind == GuideKind::FixedSpline
                    && let Some(owner) = source
                {
                    let mut info = fixed::review(
                        &owner.identity,
                        &identity,
                        &mut shape,
                        length,
                        sel.fixed_weights.as_ref(),
                    )?;
                    info["curve_index"] = json!(index + 1);
                    fixed_splines.push(info);
                }
                if reverse {
                    shape.reverse();
                }
                segments.extend(spline_segments(&shape, &frame, start, end)?);
            }
            ensure!(
                segments.len() <= 128,
                "Use at most 128 resolved guide spans"
            );
            curve_indices.extend(std::iter::repeat_n(index + 1, segments.len() - prior));
            ids.push(identity);
            previous = Some(end);
        }
        let start_mm = first.context("Missing guide start")?;
        let path = route::Route {
            start_mm,
            segments,
            locations: self.locations.clone(),
        };
        // All native checks above use the sketch owner's model space. Lift the
        // validated basis once, before evaluating stations in assembly space.
        let mut identities = if let Some(part) = source {
            frame = part.in_assembly(frame)?;
            part.identity.clone()
        } else {
            json!({})
        };
        identities["sketch"] = json!(key(sketch)?);
        identities["curves"] = json!(ids);
        let sketch_origin = frame.origin;
        frame.origin = frame.world(start_mm);
        let mut result = evaluate(&path, &frame, identities)?;
        if map_spans {
            result.report["segment_curve_indices"] = json!(curve_indices);
        }
        if !fixed_splines.is_empty() {
            result.report["fixed_splines"] = json!(fixed_splines);
        }
        result.report["kind"] = json!(source.map_or("sketch", part::Source::kind));
        result.report["guide"] = json!(self);
        result.report["sketch_origin_mm"] = json!(sketch_origin);
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn route_is_offline_and_anchors_the_first_station_in_assembly_space() {
        let mut request = json!({"source":{
            "kind":"route", "origin_mm":[10,20,30],"direction":[2,0,0],"x_direction":[0,3,0],
            "path":{"start_mm":[3,5],"segments":[{"kind":"line","end_mm":[3,15]}],
                    "locations":{"kind":"equal","count":3}}
        }});
        let p: PathFrames = serde_json::from_value(request.clone()).unwrap();
        assert!(!p.needs_inventor());
        let report = assembly_path_frames(None, p).unwrap();
        assert_eq!(report["can_apply"], false);
        assert_eq!(
            report["points_mm"],
            json!([[10., 20., 30.], [10., 20., 35.], [10., 20., 40.]])
        );
        assert_eq!(report["frames"][2]["center_mm"], report["points_mm"][2]);
        assert_eq!(report["sample"]["points_mm"][0], json!([3., 5.]));
        request["source"]["direction"] = json!([0, 3, 1]);
        assert!(assembly_path_frames(None, serde_json::from_value(request).unwrap()).is_err());
    }

    #[test]
    fn sketch_needs_inventor_and_indices_are_unique_per_collection() {
        let source = json!({"kind":"sketch","document_id":"iam","guide":{
            "sketch":"Guide", "curves":[{"kind":"line","index":1},{"kind":"arc","index":1,"reverse":true}],
            "locations":{"kind":"pitch","count":3,"spacing_mm":4}
        }});
        let p: PathFrames = serde_json::from_value(json!({"source":source})).unwrap();
        assert!(p.needs_inventor());
        assert!(assembly_path_frames(None, p).is_err());
        let mut guide: GuidePath = serde_json::from_value(source["guide"].clone()).unwrap();
        assert!(!guide.curves[0].reverse && guide.curves[1].reverse);
        guide.validate().unwrap();
        guide.curves[1].kind = GuideKind::Line;
        assert!(guide.validate().is_err());
        guide.curves[1].index = 0;
        assert!(guide.validate().is_err());
    }

    #[test]
    fn guide_spline_controls_project_in_the_original_sketch_frame() {
        let frame = Frame {
            origin: [10., 20., 30.],
            x: [0., 0., 1.],
            y: [-1., 0., 0.],
            z: [0., -1., 0.],
        };
        assert_eq!(local_pole(&frame, [3., 20., 34.]).unwrap(), [4., 7.]);
        assert!(local_pole(&frame, [3., 20.01, 34.]).is_err());
        let mut p: GuidePath = serde_json::from_value(json!({"sketch":"Guide",
            "curves":[{"kind":"control_point_spline","index":1},
                {"kind":"fixed_spline","index":1},{"kind":"spline","index":1}],
            "locations":{"kind":"equal","count":4}}))
        .unwrap();
        p.validate().unwrap();
        p.curves[2].kind = GuideKind::ControlPointSpline;
        p.curves[2].reverse = true;
        assert!(p.validate().is_err());
    }

    #[test]
    fn major_arc_reversal_uses_native_normal_and_preserves_midpoint() {
        let z = [0., 0., 1.];
        let nz = [0., 0., -1.];
        let sweep = 270_f64.to_radians();
        let turn = signed_sweep(z, nz, sweep, false).unwrap();
        assert_eq!(turn, -sweep);
        let back = signed_sweep(z, nz, sweep, true).unwrap();
        assert_eq!(back, sweep);
        let center = [0., 0.];
        let start = [3., 0.];
        let end = rotated(center, start, turn);
        assert!(separation(end, [0., 3.]) < 1e-9);
        assert!(
            separation(
                rotated(center, start, turn / 2.),
                rotated(center, end, back / 2.)
            ) < 1e-9
        );
        assert!(signed_sweep(z, [1., 0., 0.], sweep, false).is_err());
        assert!(signed_sweep(z, z, 0., false).is_err());
    }
}
