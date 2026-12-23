//! Native 2023 IAM ToFace can extend even a trimmed half-cylinder to the
//! farther crossing. A static, explicitly requested transverse section avoids
//! that ambiguity. No substitute parts, extra participants or mesh cuts.
use super::*;
use crate::modeling::record;

const TAG: &str = "Inventor2023McpNearSectionV1";
#[cfg(test)]
mod tests;
const EPS: f64 = 1e-6;
type Cubic = [P2; 4];

#[derive(Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Shape {
    Circular { center_mm: P2, radius_mm: f64 },
    Cubic { control_mm: Cubic },
}

#[derive(Serialize)]
pub(super) struct Section {
    method: &'static str,
    associative: bool,
    source_occurrence: OccPath,
    source_body: i32,
    source_face: i32,
    source_face_id: String,
    surface_type: i32,
    frame: Frame,
    width_range_mm: [f64; 2],
    length_mm: Option<f64>,
    floor: Shape,
}

fn eval(c: &Cubic, t: f64) -> P2 {
    let h = 1. - t;
    std::array::from_fn(|i| {
        h * h * h * c[0][i]
            + 3. * h * h * t * c[1][i]
            + 3. * h * t * t * c[2][i]
            + t * t * t * c[3][i]
    })
}

fn derivative(c: &Cubic, t: f64) -> P2 {
    let h = 1. - t;
    std::array::from_fn(|i| {
        3. * (h * h * (c[1][i] - c[0][i])
            + 2. * h * t * (c[2][i] - c[1][i])
            + t * t * (c[3][i] - c[2][i]))
    })
}

fn trim(c: &Cubic, a: f64, b: f64) -> Cubic {
    // Exact reparametrization, including descending spans.
    let (p, q) = (eval(c, a), eval(c, b));
    let (u, v) = (derivative(c, a), derivative(c, b));
    let h = (b - a) / 3.;
    [
        p,
        [p[0] + u[0] * h, p[1] + u[1] * h],
        [q[0] - v[0] * h, q[1] - v[1] * h],
        q,
    ]
}

fn parameter(c: &Cubic, x: f64, mut a: f64, mut b: f64) -> f64 {
    let increasing = eval(c, a)[0] < eval(c, b)[0];
    for _ in 0..56 {
        let t = (a + b) / 2.;
        if (eval(c, t)[0] < x) == increasing {
            a = t
        } else {
            b = t
        }
    }
    (a + b) / 2.
}

fn extrema([x, y, z, w]: [f64; 4]) -> Vec<f64> {
    // Quadratic derivative coefficients from adjacent differences to
    // avoid cancellation on assemblies offset far from their origin.
    let (d, e, f) = (y - x, z - y, w - z);
    let (a, b) = (f - 2. * e + d, 2. * (e - d));
    let mut stops = vec![0., 1.];
    if a.abs() < 1e-12 {
        if b.abs() > 1e-12 {
            stops.push(-d / b);
        }
    } else {
        let discr = b * b - 4. * a * d;
        if discr >= 0. {
            let q = -0.5 * (b + discr.sqrt().copysign(b));
            stops.push(q / a);
            if q != 0. {
                stops.push(d / q);
            }
        }
    }
    stops.retain(|t| (0.0..=1.0).contains(t));
    stops.sort_by(f64::total_cmp);
    stops.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
    stops
}

fn branches(c: Cubic, [lo, hi]: [f64; 2]) -> Vec<Cubic> {
    // Split at every stationary transverse coordinate. A candidate must
    // span the entire slot with no tangency at either wall.
    let stops = extrema(c.map(|p| p[0]));
    let mut result = Vec::new();
    for pair in stops.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let (x, y) = (eval(&c, a)[0], eval(&c, b)[0]);
        if x.min(y) > lo + 1e-8
            || x.max(y) < hi - 1e-8
            || [(a, x), (b, y)].iter().any(|&(t, u)| {
                ((u - lo).abs().min((u - hi).abs()) < 1e-8) && derivative(&c, t)[0].abs() <= EPS
            })
        {
            continue;
        }
        let l = parameter(&c, lo, a, b);
        let r = parameter(&c, hi, a, b);
        if derivative(&c, l)[0].abs() > EPS && derivative(&c, r)[0].abs() > EPS {
            result.push(trim(&c, l, r));
        }
    }
    result
}

fn strip(net: [[P3; 4]; 2]) -> Result<(P3, [P3; 4])> {
    let [a, b] = net;
    let delta = sub(b[0], a[0]);
    let axis = unit(delta)?;
    ensure!(
        a.into_iter()
            .zip(b)
            .all(|(p, q)| select::distance(sub(q, p), delta) < EPS
                && dot(sub(p, a[0]), axis).abs() < EPS),
        "Expected a straight extrusion of one planar polynomial cubic"
    );
    Ok((axis, a))
}

fn rectangle(cut: &Footprint, f: &Frame, axis: P3) -> Result<(Frame, [f64; 2], f64)> {
    ensure!(
        dot(f.z, axis).abs() < 1e-9,
        "Slot direction must be perpendicular to the extrusion axis"
    );
    let vertices = match cut {
        Footprint::Polygon { vertices_mm } => vertices_mm,
        Footprint::Contours { loops_mm } if loops_mm.len() == 1 => &loops_mm[0],
        _ => bail!("A cylindrical or cubic near section requires one rectangular polygon"),
    };
    ensure!(vertices.len() == 4, "A near-side slot needs four corners");
    let mut side = Frame {
        origin: f.origin,
        x: unit(cross(f.z, axis))?,
        y: f.z,
        z: axis,
    };
    let points = vertices
        .iter()
        .map(|&p| side.local(f.world(p)))
        .collect::<Vec<_>>();
    let [lo, hi] = span(&points, 0);
    let [a, b] = span(&points, 2);
    for x in [lo, hi] {
        for z in [a, b] {
            ensure!(
                points.iter().any(|p| (p[0] - x).hypot(p[2] - z) < 1e-7),
                "The rectangle must be aligned with the extrusion axis"
            );
        }
    }
    ensure!(hi - lo > EPS && b - a > EPS, "Degenerate slot");
    side.origin = add(side.origin, mul(axis, a));
    Ok((side, [lo, hi], b - a))
}
fn span(points: &[P3], i: usize) -> [f64; 2] {
    points
        .iter()
        .fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], p| {
            [a.min(p[i]), b.max(p[i])]
        })
}

impl Shape {
    fn in_front(&self, [lo, hi]: [f64; 2]) -> bool {
        // The analytic floor may cross the start between two mesh vertices.
        match self {
            Self::Circular {
                center_mm: [x, _], ..
            } => [lo, hi, x.clamp(lo, hi)]
                .into_iter()
                .all(|u| self.depth(u).is_some_and(|z| z > EPS)),
            Self::Cubic { control_mm: c } => extrema(c.map(|p| p[1]))
                .into_iter()
                .all(|t| eval(c, t)[1] > EPS),
        }
    }
    fn depth(&self, u: f64) -> Option<f64> {
        match self {
            Self::Circular {
                center_mm: [x, z],
                radius_mm: r,
            } => {
                let h = (r - (u - x).abs()) * (r + (u - x).abs());
                (h > 1e-12).then(|| z - h.sqrt())
            }
            Self::Cubic { control_mm: c } => (u >= c[0][0] - EPS && u <= c[3][0] + EPS)
                .then(|| eval(c, parameter(c, u, 0., 1.))[1]),
        }
    }
}
fn identity(face: &Obj) -> Result<String> {
    let id = face.obj("NativeObject")?.text("InternalName")?;
    ensure!(!id.is_empty(), "No source face identity");
    Ok(id)
}

impl Section {
    pub(super) fn read(cut: &Machining, f: &Frame, t: &face::Termination) -> Result<Self> {
        ensure!(
            cut.pattern.is_none() && t.covered,
            "A near section requires complete trimmed coverage and no pattern"
        );
        let source_occurrence: OccPath = serde_json::from_value(t.report["occurrence"].clone())?;
        ensure!(
            !cut.participants.contains(&source_occurrence),
            "The near-side guide may not be a participant"
        );
        let source_body = serde_json::from_value(t.report["body"].clone())?;
        let source_face = serde_json::from_value(t.report["face"].clone())?;
        let face = t.native()?;
        let source_face_id = identity(face)?;
        let env = t.curved.as_ref().context("Missing curved termination")?;
        let surface_type = face.int("SurfaceType")?;
        let g = face.obj("Geometry")?;
        let (frame, width_range_mm, length_mm, floor) = match surface_type {
            5891 => {
                let axis = unit(inspect::vector(&g.obj("AxisVector")?)?)?;
                let (s, span, len) = rectangle(&cut.profile, f, axis)?;
                let [x, z, _] = s.local(xyz(&g.obj("BasePoint")?)?);
                (
                    s,
                    span,
                    Some(len),
                    Shape::Circular {
                        center_mm: [x, z],
                        radius_mm: g.number("Radius")? * 10.,
                    },
                )
            }
            5896 => {
                let Footprint::Drill {
                    centers_mm,
                    diameter_mm: Some(d),
                    clearance: None,
                    tap: None,
                    recess: None,
                    tip_deg: None,
                    minimum_floor_mm: None,
                } = &cut.profile
                else {
                    bail!("Use one plain concentric spherical-ended bore without a recess");
                };
                ensure!(centers_mm.len() == 1, "Use one concentric bore");
                let origin = f.world(centers_mm[0]);
                let delta = sub(xyz(&g.obj("CenterPoint")?)?, origin);
                ensure!(
                    select::norm(cross(f.z, delta)) < 1e-7,
                    "The bore axis must pass through the sphere center"
                );
                let s = Frame {
                    origin,
                    x: f.x,
                    y: f.z,
                    z: unit(cross(f.x, f.z))?,
                };
                (
                    s,
                    [0., d / 2.],
                    None,
                    Shape::Circular {
                        center_mm: [0., dot(delta, f.z)],
                        radius_mm: g.number("Radius")? * 10.,
                    },
                )
            }
            5897 => {
                let (axis, controls) = strip(g.cubic_strip_mm()?)?;
                let (s, span, len) = rectangle(&cut.profile, f, axis)?;
                let c = controls.map(|p| {
                    let [u, v, _] = s.local(p);
                    [u, v]
                });
                let mut candidates = branches(c, span)
                    .into_iter()
                    .map(|control_mm| Shape::Cubic { control_mm })
                    .filter(|shape| env.check_section(|p| shape.depth(s.local(p)[0])).is_ok());
                let floor = candidates
                    .next()
                    .context("No cubic branch matching the complete nearest surface")?;
                ensure!(
                    candidates.next().is_none(),
                    "Ambiguous cubic branch. Reduce chord_mm"
                );
                (s, span, Some(len), floor)
            }
            _ => bail!(
                "Nearest sections support cylinders, spheres and single-span cubic extrusions"
            ),
        };
        let section = Self {
            method: if length_mm.is_some() {
                "extrude"
            } else {
                "revolve"
            },
            associative: false,
            source_occurrence,
            source_body,
            source_face,
            source_face_id,
            surface_type,
            frame,
            width_range_mm,
            length_mm,
            floor,
        };
        ensure!(
            section.floor.in_front(width_range_mm),
            "The section meets the start plane or leaves the surface"
        );
        // Every cubic candidate was already tested against the full envelope.
        if matches!(section.floor, Shape::Circular { .. }) {
            env.check_section(|p| section.depth(p))?;
        }
        Ok(section)
    }
    fn depth(&self, p: P3) -> Option<f64> {
        let [u, _, s] = self.frame.local(p);
        self.floor.depth(if self.length_mm.is_some() {
            u
        } else {
            u.hypot(s)
        })
    }
    pub(super) fn build(&self, x: &Ctx<'_>, name: &str) -> Result<Obj> {
        let f = &self.frame;
        let plane = x.c.obj("WorkPlanes")?.make(
            "AddFixed",
            vec![
                x.p3(f.origin)?.as_arg(),
                x.unit(f.x)?.as_arg(),
                x.unit(f.y)?.as_arg(),
                false.into(),
            ],
        )?;
        plane.set("Visible", false)?;
        let sketch =
            x.c.obj("Sketches")?
                .make("Add", vec![plane.as_arg(), false.into()])?;
        let points = sketch.obj("SketchPoints")?;
        let constraints = sketch.obj("GeometricConstraints")?;
        let local = |p: P2| sketch.make("ModelToSketchSpace", vec![x.p3(f.world(p))?.as_arg()]);
        let vertex = |p: P2, fixed: bool| -> Result<Obj> {
            let pt = points.make("Add", vec![local(p)?.as_arg(), false.into()])?;
            if fixed {
                constraints.call("AddGround", vec![pt.as_arg()])?;
            }
            ensure!(
                select::distance(xyz(&pt.obj("Geometry3d")?)?, f.world(p)) < EPS,
                "Section point changed"
            );
            Ok(pt)
        };
        let point = |p: P2| vertex(p, true);
        let lines = sketch.obj("SketchLines")?;
        let line = |p: &Obj, q: &Obj| lines.make("AddByTwoPoints", vec![p.as_arg(), q.as_arg()]);
        let [lo, hi] = self.width_range_mm;
        let top = |u| -> Result<P2> {
            Ok([u, self.floor.depth(u).context("Slot wall outside surface")?])
        };
        let a = point([lo, 0.])?;
        let b = point([hi, 0.])?;
        let cubic = matches!(self.floor, Shape::Cubic { .. });
        let left = vertex(top(lo)?, cubic)?;
        let right = vertex(top(hi)?, cubic)?;
        line(&a, &b)?;
        line(&b, &right)?;
        line(&left, &a)?;
        match &self.floor {
            Shape::Circular { radius_mm, .. } => {
                let mid = top((lo + hi) / 2.)?;
                let arc = sketch.obj("SketchArcs")?.make(
                    "AddByThreePoints",
                    vec![left.as_arg(), local(mid)?.as_arg(), right.as_arg()],
                )?;
                ensure!(
                    (arc.number("Radius")? * 10. - radius_mm).abs() < EPS,
                    "Wrong section radius"
                );
                constraints.call("AddGround", vec![arc.as_arg()])?;
            }
            Shape::Cubic { control_mm: c } => {
                let list = x.collection()?;
                // Inventor copies interior SketchPoint inputs. Supply transient
                // poles and constrain the two vertices owned by the spline.
                for p in [&left, &local(c[1])?, &local(c[2])?, &right] {
                    list.call("Add", vec![p.as_arg()])?;
                }
                let spline = sketch
                    .obj("SketchControlPointSplines")?
                    .make("Add", vec![list.as_arg()])?;
                let polygon = crate::modeling::control::Polygon::read(&spline, 4)?;
                ensure!(
                    !polygon.closed
                        && !polygon.construction
                        && polygon.points.len() == 4
                        && left.same(&polygon.points[0])?
                        && right.same(&polygon.points[3])?,
                    "Section spline endpoints changed"
                );
                for p in &polygon.points[1..3] {
                    constraints.call("AddGround", vec![p.as_arg()])?;
                }
                for (p, &expected) in polygon.points.iter().zip(c) {
                    ensure!(
                        select::distance(xyz(&p.obj("Geometry3d")?)?, f.world(expected)) < EPS,
                        "Section control point changed"
                    );
                }
            }
        }
        let axis = if self.length_mm.is_none() {
            let l = line(&point([0., -1.])?, &point([0., -11.])?)?;
            l.set("Construction", true)?;
            Some(l)
        } else {
            None
        };
        sketch.call("Solve", vec![])?;
        let profile = sketch
            .obj("Profiles")?
            .make("AddForSolid", vec![true.into()])?;
        ensure!(profile.int("Count")? == 1, "Expected a single section loop");
        let all = x.c.obj("Features")?;
        let feature = if let Some(len) = self.length_mm {
            let world = |p| -> Result<P3> {
                xyz(&sketch.make("SketchToModelSpace", vec![x.p2(p)?.as_arg()])?)
            };
            let p = world([0., 0.])?;
            let n = cross(sub(world([1., 0.])?, p), sub(world([0., 1.])?, p));
            let s = dot(n, f.z);
            ensure!(s.abs() > 1. - 1e-8, "Wrong section normal");
            let dir = if s > 0. {
                Direction::Positive
            } else {
                Direction::Negative
            };
            all.obj("ExtrudeFeatures")?.make(
                "AddByDistanceExtent",
                vec![
                    profile.as_arg(),
                    drill_mm(len),
                    dir.code(),
                    Operation::Cut.code(),
                ],
            )?
        } else {
            let axis = axis.context("Missing rotation axis")?;
            let feature = all.obj("RevolveFeatures")?.make(
                "AddFull",
                vec![profile.as_arg(), axis.as_arg(), Operation::Cut.code()],
            )?;
            ensure!(
                feature.obj("AxisEntity")?.same(&axis)?,
                "Revolution axis changed"
            );
            feature
        };
        feature.set("Name", name)?;
        Ok(feature)
    }
    pub(super) fn verify(&self, c: &Obj, t: &face::Termination, feature: &Obj) -> Result<Value> {
        let original =
            face::faces(c, &self.source_occurrence, self.source_body)?.item(self.source_face)?;
        ensure!(
            identity(&original)? == self.source_face_id
                && original.int("SurfaceType")? == self.surface_type,
            "Near-side source reference changed during machining"
        );
        let env = t.curved.as_ref().context("Missing curved envelope")?;
        if let Some(len) = self.length_mm {
            ensure!(
                feature.int("ExtentType")? == 20737
                    && (feature.obj("Extent")?.obj("Distance")?.number("Value")? * 10. - len).abs()
                        < EPS,
                "Wrong section extrusion distance"
            );
        } else {
            ensure!(
                feature.int("ExtentType")? == 20739,
                "Expected full section revolution"
            );
        }
        let mut floors = Vec::new();
        let mut diameter = None;
        let faces = feature.obj("Faces")?;
        for i in 1..=faces.int("Count")? {
            let face = faces.item(i)?;
            let ty = face.int("SurfaceType")?;
            if ty == 5891 && self.length_mm.is_none() {
                let g = face.obj("Geometry")?;
                let r = g.number("Radius")? * 10.;
                let axis = unit(inspect::vector(&g.obj("AxisVector")?)?)?;
                ensure!(
                    (r - self.width_range_mm[1]).abs() < EPS
                        && dot(axis, self.frame.y).abs() > 1. - 1e-9
                        && select::norm(cross(
                            axis,
                            sub(xyz(&g.obj("BasePoint")?)?, self.frame.origin)
                        )) < EPS,
                    "Bore axis or radius changed"
                );
                diameter = Some(r * 2.);
            }
            if ty != self.surface_type {
                continue;
            }
            let p = xyz(&face.obj("PointOnFace")?)?;
            let z = self.frame.local(p)[1];
            ensure!(
                env.on_section(p) && self.depth(p).is_some_and(|h| (z - h).abs() < 1e-5),
                "Native floor differs from the reviewed nearest branch"
            );
            floors.push(p);
        }
        ensure!(
            !floors.is_empty() && (self.length_mm.is_some() || diameter.is_some()),
            "Missing native near-side floor or bore"
        );
        let data = serde_json::to_vec(self)?;
        record::write(feature, TAG, &data)?;
        ensure!(
            record::read(feature, TAG)? == data,
            "Near-side reference record mismatch"
        );
        Ok(
            json!({"verification":"native_section_floor","source_face_id":self.source_face_id,
            "record_sha256":references::hash(&data),"native_face_reference_verified":false,
            "feature_kind":self.method,"points_mm":floors,"diameter_mm":diameter}),
        )
    }
}
