use super::*;
use std::collections::BTreeSet;
pub(super) fn label(s: &str) -> Result<()> {
    ensure!(
        !s.trim().is_empty() && s.trim() == s && s.len() <= 256 && !s.chars().any(char::is_control),
        "Invalid name or empty reference"
    );
    Ok(())
}
pub(super) fn expression(s: &str) -> Result<()> {
    ensure!(
        !s.trim().is_empty()
            && s.len() <= 512
            && s.chars()
                .all(|c| c.is_alphanumeric() || " _+-*/^().,".contains(c)),
        "Invalid numeric Inventor expression"
    );
    Ok(())
}
pub(super) fn coord<const N: usize>(p: [f64; N]) -> Result<()> {
    ensure!(
        p.iter().all(|x| x.abs() <= 1e6),
        "Coordinates must be finite and within +/-1000000 mm"
    );
    Ok(())
}
pub(super) fn vector(v: P3) -> Result<()> {
    coord(v)?;
    ensure!(v.iter().any(|n| n.abs() > 1e-9), "Zero direction");
    Ok(())
}
pub(super) fn distinct<const N: usize>(a: [f64; N], b: [f64; N]) -> Result<()> {
    coord(a)?;
    coord(b)?;
    ensure!(
        a.iter().zip(b).any(|(u, v)| (u - v).abs() > 1e-6),
        "Repeated point or zero-length segment"
    );
    Ok(())
}
pub(super) fn chain<const N: usize>(v: &[[f64; N]], min: usize) -> Result<()> {
    ensure!((min..=256).contains(&v.len()), "Expected {min}-256 points");
    for pair in v.windows(2) {
        distinct(pair[0], pair[1])?;
    }
    Ok(())
}
fn arc3(a: P3, b: P3, c: P3) -> Result<()> {
    distinct(a, b)?;
    distinct(b, c)?;
    distinct(c, a)?;
    let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    ensure!(
        (0..3).any(|i| {
            let j = (i + 1) % 3;
            (u[i] * v[j] - v[i] * u[j]).abs() > 1e-8
        }),
        "Arc points must not be collinear"
    );
    Ok(())
}
pub(super) fn angle(deg: f64) -> Result<()> {
    ensure!(
        deg.abs() > 1e-6 && deg.abs() <= 360.,
        "Expected nonzero angle within +/-360 degrees"
    );
    Ok(())
}
pub(super) fn taper(deg: f64) -> Result<()> {
    ensure!(
        deg.abs() < 90.,
        "Taper/draft angle must be below 90 degrees"
    );
    Ok(())
}
pub(super) fn index(i: i32) -> Result<()> {
    ensure!(i > 0, "Indices start at 1");
    Ok(())
}
pub(super) fn indices(v: &[i32]) -> Result<()> {
    ensure!((1..=512).contains(&v.len()), "Expected 1-512 indices");
    let mut seen = HashSet::new();
    for &i in v {
        index(i)?;
        ensure!(seen.insert(i), "Duplicate index {i}");
    }
    Ok(())
}
fn thread(t: &ThreadSpec) -> Result<()> {
    label(&t.standard)?;
    label(&t.designation)?;
    if t.tapered.unwrap_or(false) {
        ensure!(t.class.is_none(), "Tapered threads do not accept a class");
        Ok(())
    } else {
        label(
            t.class
                .as_deref()
                .context("Straight thread class required")?,
        )
    }
}
fn bool_op(op: Operation) -> Result<()> {
    ensure!(
        matches!(op, Operation::Join | Operation::Cut | Operation::Intersect),
        "Choose join, cut or intersect"
    );
    Ok(())
}
pub(super) fn equations(parts: &[&str], min: f64, max: f64) -> Result<()> {
    ensure!(
        min < max && min.abs() <= 1e6 && max.abs() <= 1e6,
        "Invalid equation interval"
    );
    for eq in parts {
        expression(eq)?;
    }
    Ok(())
}
impl Entity {
    pub(super) fn check(&self) -> Result<usize> {
        use Entity::*;
        match self {
            RegularPolygon {
                center,
                vertex,
                sides,
                ..
            } => {
                distinct(*center, *vertex)?;
                ensure!((3..=256).contains(sides), "Use 3-256 sides");
                return Ok(*sides as usize);
            }
            EllipticalArc {
                center,
                major_radius_mm,
                minor_radius_mm,
                rotation_deg,
                start_deg,
                sweep_deg,
            } => {
                coord(*center)?;
                positive(*minor_radius_mm)?;
                positive(*major_radius_mm)?;
                angle(*sweep_deg)?;
                ensure!(
                    major_radius_mm > minor_radius_mm
                        && rotation_deg.abs() <= 360.
                        && start_deg.abs() <= 360.
                        && sweep_deg.abs() < 360.,
                    "Invalid elliptical arc"
                );
            }
            Equation { x, y, min, max, .. } => {
                equations(&[x, y], *min, *max)?;
            }
            Text {
                at,
                text,
                height_mm,
                rotation_deg,
            } => {
                coord(*at)?;
                ensure!(
                    !text.trim().is_empty()
                        && text.len() <= 4096
                        && !text.chars().any(char::is_control)
                        && rotation_deg.unwrap_or(0.).abs() <= 360.,
                    "Invalid text or rotation"
                );
                if let Some(h) = height_mm {
                    positive(*h)?;
                }
            }
            Image { path, at, width_mm } => {
                coord(*at)?;
                positive(*width_mm)?;
                local(path, &["png", "jpg", "jpeg", "bmp"])?;
            }
            Nurbs(n) => return n.validate(),
            ControlSpline { points } => {
                chain(points, 3)?;
                return Ok(points.len());
            }
            Point { at } => coord(*at)?,
            Line { start, end, .. } => distinct(*start, *end)?,
            Rectangle { a, b } => {
                distinct(*a, *b)?;
                positive((a[0] - b[0]).abs())?;
                positive((a[1] - b[1]).abs())?;
            }
            Circle {
                center,
                diameter_mm,
            } => {
                coord(*center)?;
                positive(*diameter_mm)?;
            }
            Ellipse {
                center,
                major_radius_mm,
                minor_radius_mm,
                rotation_deg,
            } => {
                coord(*center)?;
                positive(*major_radius_mm)?;
                positive(*minor_radius_mm)?;
                ensure!(
                    major_radius_mm > minor_radius_mm && rotation_deg.unwrap_or(0.).abs() <= 360.,
                    "Check ellipse radii and rotation"
                );
            }
            Slot {
                start,
                end,
                width_mm,
            } => {
                distinct(*start, *end)?;
                positive(*width_mm)?;
            }
            Arc { start, mid, end }
            | ArcSlot {
                start, mid, end, ..
            } => {
                let xyz = |p: P2| [p[0], p[1], 0.];
                arc3(xyz(*start), xyz(*mid), xyz(*end))?;
                if let ArcSlot { width_mm, .. } = self {
                    positive(*width_mm)?;
                }
            }
            Polygon { points } => {
                crate::profile::Profile {
                    document_id: None,
                    mode: crate::profile::Mode::NewPart,
                    vertices_mm: points.clone(),
                    additional_loops_mm: None,
                    depth_mm: Some(1.),
                    angle_deg: None,
                }
                .validate()?;
                return Ok(points.len());
            }
            Polyline { points } => {
                chain(points, 2)?;
                return Ok(points.len());
            }
            Spline { points, .. } => {
                chain(points, 3)?;
                return Ok(points.len());
            }
            ProjectCut { name } => label(name)?,
            ProjectEdge { body, edge } => {
                index(*body)?;
                index(*edge)?;
            }
        }
        Ok(1)
    }
}
#[derive(Default)]
pub(super) struct Symbols {
    existing: bool,
    trace: Option<impact::Trace>,
    known: BTreeSet<(&'static str, String)>,
    external: BTreeSet<String>,
    dependencies: std::collections::BTreeMap<String, Vec<String>>,
    fixed_axes: std::collections::BTreeMap<String, (P3, P3)>,
    fixed_planes: std::collections::BTreeMap<String, (P3, P3)>,
    fixed_points: std::collections::BTreeMap<String, P3>,
    pub(super) fit_counts:
        std::collections::BTreeMap<(&'static str, String), Vec<Option<FitLayout>>>,
    pub(super) control_counts: std::collections::BTreeMap<(&'static str, String), Vec<usize>>,
    pub(super) fixed_curves: std::collections::BTreeMap<(&'static str, String), Vec<Value>>,
    axis_plane_checks: Vec<Value>,
    pub(super) budget: usize,
}
impl Symbols {
    pub(super) fn work_dependencies(
        &mut self,
        kind: &str,
        name: &str,
        inputs: Vec<String>,
    ) -> Result<()> {
        let target = format!("{kind}:{}", name.to_lowercase());
        ensure!(
            !matches!(
                target.as_str(),
                "plane:xy" | "plane:xz" | "plane:yz" | "axis:x" | "axis:y" | "axis:z"
            ),
            "Origin geometry is reserved"
        );
        let mut visited = HashSet::new();
        let mut pending: Vec<_> = inputs
            .iter()
            .map(|input| (input, format!("{target} -> {input}")))
            .collect();
        while let Some((input, path)) = pending.pop() {
            ensure!(
                *input != target,
                "Circular work geometry dependency: {path}"
            );
            if visited.insert(input)
                && let Some(parents) = self.dependencies.get(input)
            {
                for parent in parents {
                    pending.push((parent, format!("{path} -> {parent}")));
                }
            }
        }
        if let Some(t) = &mut self.trace {
            t.write(kind, name);
        }
        self.dependencies.insert(target, inputs);
        Ok(())
    }
    pub(super) fn sector_frame(&self, axis: &str, plane: &str, point: Option<&str>) -> Result<()> {
        let Some(&(root, dir)) = self.fixed_axes.get(&axis.to_lowercase()) else {
            return Ok(());
        };
        let u = select::unit(dir)?;
        let at = match point {
            None => Some([0.; 3]),
            Some(p) => self.fixed_points.get(&p.to_lowercase()).copied(),
        };
        if let Some(o) = at {
            ensure!(
                select::norm(cage::cross(select::sub(o, root), u)) <= 1e-6,
                "Sector origin is off axis"
            );
        }
        if let Some(&(p, n)) = self.fixed_planes.get(&plane.to_lowercase()) {
            ensure!(
                select::dot(n, u).abs() < 1e-9
                    && select::dot(n, select::sub(root, p)).abs() <= 1e-6,
                "Sector axis must lie in reference plane"
            );
        }
        Ok(())
    }
    pub(super) fn external() -> Self {
        Self {
            existing: true,
            ..Default::default()
        }
    }
    pub(super) fn add(&mut self, kind: &'static str, name: &str) -> Result<()> {
        label(name)?;
        if let Some(t) = &mut self.trace {
            t.write(kind, name);
        }
        let name = name.to_lowercase();
        ensure!(
            self.known.insert((kind, name.clone())),
            "Duplicate {kind} name {name}"
        );
        Ok(())
    }
    pub(super) fn needs(&mut self, kind: &'static str, name: &str) -> Result<()> {
        label(name)?;
        if let Some(t) = &mut self.trace {
            t.read(kind, name);
        }
        if !self.known.contains(&(kind, name.to_lowercase())) {
            ensure!(self.existing, "Unknown {kind} '{name}'. Define it earlier.");
            self.external.insert(format!("{kind} {name}"));
        }
        Ok(())
    }
    pub(super) fn support(&mut self, p: &Option<String>, f: &Option<FaceRef>) -> Result<()> {
        match (p, f) {
            (Some(name), None) => self.needs("plane", name),
            (None, Some(face)) => {
                index(face.body)?;
                index(face.face)
            }
            _ => bail!("Choose either plane or face"),
        }
    }
    pub(super) fn group(&mut self, kind: &'static str, names: &[String]) -> Result<()> {
        ensure!((1..=128).contains(&names.len()), "Use 1-128 references");
        let mut seen = HashSet::new();
        for n in names {
            ensure!(seen.insert(n.to_lowercase()), "Repeated {kind}");
            self.needs(kind, n)?;
        }
        Ok(())
    }
    fn spacing(&mut self, s: &Spacing) -> Result<()> {
        self.needs("axis", &s.axis)?;
        positive(s.spacing_mm)?;
        ensure!(
            (2..=1000).contains(&s.count),
            "Pattern count must be 2-1000"
        );
        Ok(())
    }
    fn step(&mut self, cmd: &Step) -> Result<()> {
        let feature = match cmd {
            Step::Constrained(p) => return p.validate(self),
            Step::Revision(p) => return p.validate(self),
            Step::MetalFeature(p) => return p.validate(self),
            Step::RuleFillet(p) => return p.validate(self, self.existing),
            Step::Plastic(p) => return p.validate(self),
            Step::BendPart(p) => return p.validate(self),
            Step::MarkPart(p) => return p.validate(self),
            Step::PartDecal(p) => return p.validate(self),
            Step::CoreCavity(p) => return p.validate(self),
            Step::Composite(p) => return p.validate(self),

            Step::PlanarSolid(p) => return p.validate(self),
            Step::Freeform(p) => return p.validate(self),

            Step::InsertFeature(p) => return p.validate(self),
            Step::StyleBatch(p) => return p.validate(self),

            Step::Direct(p) => return p.validate(self),
            Step::StepImport(p) => return p.validate(self),

            Step::SurfaceEdit(p) => return p.validate(self),

            Step::ThreadCut(p) => return p.validate(self),

            Step::Derive(p) => return p.validate(self),

            Step::Blend(p) => return p.validate(self),
            Step::AdvancedPattern(p) => return p.validate(self),

            Step::SolidSweep(p) => return p.validate(self),

            Step::ImportSketch(p) => return p.validate(self),

            Step::ConstrainedPath(p) => return p.validate(self),
            Step::SpaceCurve(p) => {
                p.validate(self)?;
                let key = ("path", p.name.to_lowercase());
                if !p.append.unwrap_or(false) {
                    self.fit_counts.insert(key.clone(), vec![]);
                    self.control_counts.insert(key.clone(), vec![]);
                    self.fixed_curves.insert(key.clone(), vec![]);
                }
                if let (
                    Some(counts),
                    Space::ControlSpline {
                        points_mm, closed, ..
                    },
                ) = (self.control_counts.get_mut(&key), &p.curve)
                {
                    counts.push(control::direct_input(points_mm, *closed)?.0.len());
                }
                if matches!(&p.curve, Space::JoinSplines { .. }) {
                    self.fixed_curves.remove(&key);
                }
                if let (Some(items), Space::Nurbs(n)) = (self.fixed_curves.get_mut(&key), &p.curve)
                {
                    items.push(n.compact()?);
                }
                return Ok(());
            }
            Step::FitHandles(p) => return p.validate(self),
            Step::FitInsert(p) => return p.validate(self),
            Step::FitSplit(p) => return p.validate(self),
            Step::ControlKnots(p) => return p.validate(self),
            Step::FixedEdit(p) => return p.validate(self),
            Step::SpaceConstraint(p) => return p.validate(self),
            Step::SplineEdit(p) => return p.validate(self),

            Step::SketchEdit(p) => return p.validate(self),

            Step::Work(w) => {
                match w {
                    Work::Derived {
                        name,
                        method,
                        refs,
                        near_mm,
                        redefine,
                    } => {
                        method.validate(self, name, refs, *near_mm, redefine.unwrap_or(false))?;
                        // A derived reference may depend on mutable topology.
                        // Don't reuse earlier fixed coordinates after a redefinition.
                        match method.spec().0 {
                            "plane" => {
                                self.fixed_planes.remove(&name.to_lowercase());
                            }
                            "axis" => {
                                self.fixed_axes.remove(&name.to_lowercase());
                            }
                            "point" => {
                                self.fixed_points.remove(&name.to_lowercase());
                            }
                            _ => {}
                        }
                        if *method == Datum::PlaneThroughAxisPoint {
                            let preview =
                                if let [Support::Axis { name: a }, Support::Point { name: b }] =
                                    refs.as_slice()
                                    && let Some(&(origin_mm, direction)) =
                                        self.fixed_axes.get(&a.to_lowercase())
                                    && let Some(&point_mm) =
                                        self.fixed_points.get(&b.to_lowercase())
                                {
                                    Some(axis_plane_plan(AxisPlanePlan {
                                        origin_mm,
                                        direction,
                                        point_mm,
                                    })?)
                                } else {
                                    None
                                };
                            self.axis_plane_checks.push(json!({"name":name,"construction_axis":redefine.unwrap_or(false),"preview":preview}));
                        }
                    }
                    Work::OffsetPlane {
                        name,
                        plane,
                        offset_mm,
                    } => {
                        self.needs("plane", plane)?;
                        positive(offset_mm.abs())?;
                        self.add("plane", name)?;
                        self.work_dependencies(
                            "plane",
                            name,
                            vec![format!("plane:{}", plane.to_lowercase())],
                        )?;
                    }
                    Work::AnglePlane {
                        name,
                        plane,
                        axis,
                        angle_deg,
                    } => {
                        self.needs("plane", plane)?;
                        self.needs("axis", axis)?;
                        angle(*angle_deg)?;
                        self.add("plane", name)?;
                        self.work_dependencies(
                            "plane",
                            name,
                            vec![
                                format!("plane:{}", plane.to_lowercase()),
                                format!("axis:{}", axis.to_lowercase()),
                            ],
                        )?;
                    }
                    Work::Axis {
                        name,
                        origin_mm,
                        direction,
                    } => {
                        coord(*origin_mm)?;
                        vector(*direction)?;
                        self.add("axis", name)?;
                        self.fixed_axes
                            .insert(name.to_lowercase(), (*origin_mm, *direction));
                    }
                    Work::Point { name, at_mm } => {
                        coord(*at_mm)?;
                        self.add("point", name)?;
                        self.fixed_points.insert(name.to_lowercase(), *at_mm);
                    }
                    Work::FaceAxis { name, body, face } => {
                        index(*body)?;
                        index(*face)?;
                        self.add("axis", name)?;
                    }
                    Work::FixedPlane {
                        name,
                        origin_mm,
                        x_direction: x,
                        y_direction: y,
                    } => {
                        coord(*origin_mm)?;
                        vector(*x)?;
                        vector(*y)?;
                        ensure!(
                            x.iter().zip(y).map(|(u, v)| u * v).sum::<f64>().abs() < 1e-8,
                            "Plane axes must be perpendicular"
                        );
                        self.add("plane", name)?;
                        self.fixed_planes.insert(
                            name.to_lowercase(),
                            (
                                *origin_mm,
                                select::unit(cage::cross(select::unit(*x)?, select::unit(*y)?))?,
                            ),
                        );
                    }
                }
                return Ok(());
            }
            Step::Sketch(p) => {
                self.support(&p.plane, &p.face)?;
                ensure!(
                    (1..=256).contains(&p.entities.len()),
                    "Use 1-256 sketch entities"
                );
                ensure!(
                    p.entities
                        .iter()
                        .filter(|e| matches!(e, Entity::ProjectCut { .. }))
                        .count()
                        <= 1,
                    "Use only one projected cut per sketch"
                );
                for (i, e) in p.entities.iter().enumerate() {
                    self.budget += e.check().with_context(|| format!("Entity {}", i + 1))?;
                }
                let fits = p
                    .entities
                    .iter()
                    .filter_map(|e| {
                        if let Entity::Spline { points, closed } = e {
                            Some(Some(FitLayout {
                                count: points.len(),
                                closed: closed.unwrap_or(false),
                            }))
                        } else {
                            None
                        }
                    })
                    .collect();
                self.fit_counts
                    .insert(("sketch", p.name.to_lowercase()), fits);
                let controls = p
                    .entities
                    .iter()
                    .filter_map(|e| {
                        if let Entity::ControlSpline { points } = e {
                            Some(points.len())
                        } else {
                            None
                        }
                    })
                    .collect();
                self.control_counts
                    .insert(("sketch", p.name.to_lowercase()), controls);
                let mut fixed = vec![];
                for e in &p.entities {
                    if let Entity::Nurbs(n) = e {
                        fixed.push(n.compact()?);
                    }
                }
                self.fixed_curves
                    .insert(("sketch", p.name.to_lowercase()), fixed);
                return self.add("sketch", &p.name);
            }
            Step::Path3(p) => {
                if let Some(r) = p.bend_radius_mm {
                    positive(r)?;
                    ensure!(
                        p.curve == Curve::Polyline && p.points_mm.len() >= 3,
                        "Auto-bend requires a polyline with at least three points"
                    );
                }
                chain(&p.points_mm, if p.curve == Curve::Polyline { 2 } else { 3 })?;
                if p.curve == Curve::Arc {
                    ensure!(p.points_mm.len() == 3, "Arc requires 3 points");
                    arc3(p.points_mm[0], p.points_mm[1], p.points_mm[2])?;
                }
                self.fit_counts.insert(
                    ("path", p.name.to_lowercase()),
                    if p.curve == Curve::Spline {
                        vec![Some(FitLayout {
                            count: p.points_mm.len(),
                            closed: false,
                        })]
                    } else {
                        vec![]
                    },
                );
                self.budget += p.points_mm.len();
                return self.add("path", &p.name);
            }
            Step::Constraint(p) => {
                use Relation::*;
                self.needs("sketch", &p.sketch)?;
                let unary = matches!(
                    p.relation,
                    Ground | Horizontal | Vertical | Radius | Diameter
                );
                let dimension = matches!(
                    p.relation,
                    Radius | Diameter | Distance | DistanceX | DistanceY | Angle
                );
                ensure!(
                    p.second.is_none() == unary,
                    "Wrong number of constraint entities"
                );
                index(p.first.index)?;
                let pair = (p.first.kind, p.second.as_ref().map(|v| v.kind));
                let valid = match p.relation {
                    Angle | EqualLength | Collinear => {
                        matches!(pair, (Element::Line, Some(Element::Line)))
                    }
                    Distance | DistanceX | DistanceY | HorizontalAlign | VerticalAlign => {
                        matches!(pair, (Element::Point, Some(Element::Point)))
                    }
                    Midpoint => matches!(pair, (Element::Point, Some(Element::Line))),
                    Diameter | Radius => matches!(pair.0, Element::Arc | Element::Circle),
                    _ => true,
                };
                ensure!(valid, "Entity type does not match sketch constraint");
                if let Some(b) = &p.second {
                    index(b.index)?;
                    ensure!(
                        b.kind != p.first.kind || b.index != p.first.index,
                        "Constraint references the same entity twice"
                    );
                }
                ensure!(
                    dimension == p.text_mm.is_some(),
                    "Only dimensions require a text position"
                );
                if let Some(at) = p.text_mm {
                    coord(at)?;
                }
                if let Some(s) = &p.expression {
                    ensure!(dimension, "Only dimensions support expressions");
                    expression(s)?;
                }
                if let Some(n) = &p.parameter {
                    ensure!(dimension, "Only dimensions have parameters");
                    self.add("parameter", n)?;
                }
                return Ok(());
            }
            Step::Extrude(p) => {
                self.needs("sketch", &p.sketch)?;
                let thru = p.through_all.unwrap_or(false);
                ensure!(
                    usize::from(thru)
                        + usize::from(p.limit.is_some())
                        + usize::from(p.to_plane.is_some())
                        + usize::from(p.distance_mm.is_some())
                        == 1,
                    "Specify exactly one extrusion extent"
                );
                self.limits(
                    &p.limit,
                    &p.contours,
                    &p.affected_bodies,
                    p.operation,
                    p.direction,
                    false,
                )?;
                if let Some(n) = p.distance_mm {
                    positive(n)?;
                }
                if let Some(n) = p.opposite_mm {
                    positive(n)?;
                    ensure!(
                        p.distance_mm.is_some() && p.direction != Direction::Symmetric,
                        "Opposite distance requires a one-sided distance"
                    );
                }
                if let Some(n) = &p.to_plane {
                    self.needs("plane", n)?;
                }
                if thru {
                    ensure!(p.operation == Operation::Cut, "Use cut for through-all");
                }
                if let Some(t) = p.taper_deg {
                    taper(t)?;
                }
                &p.name
            }
            Step::SectorRevolve(p) => return p.validate(self),
            Step::Revolve(p) => {
                self.needs("sketch", &p.sketch)?;
                self.needs("axis", &p.axis)?;
                ensure!(
                    p.angle_deg.is_some() != p.limit.is_some(),
                    "Choose angle_deg or limit"
                );
                self.limits(
                    &p.limit,
                    &p.contours,
                    &p.affected_bodies,
                    p.operation,
                    p.direction,
                    true,
                )?;
                if let Some(n) = p.angle_deg {
                    angle(n)?;
                    ensure!(n > 0., "Use direction for negative rotation");
                }
                p.sector_check(self)?;
                &p.name
            }
            Step::Loft(p) => {
                ensure!(
                    p.sections.len() >= if p.closed.unwrap_or(false) { 3 } else { 2 },
                    "Not enough sections"
                );
                self.group("sketch", &p.sections)?;
                p.options(self)?;
                &p.name
            }
            Step::Sweep(p) => {
                p.options(self)?;
                self.needs("sketch", &p.sketch)?;
                if let Some(t) = p.taper_deg {
                    taper(t)?;
                }
                if let Some(t) = p.twist_deg {
                    ensure!(t.abs() <= 36000., "Twist exceeds 100 turns");
                }
                &p.name
            }
            Step::Coil(p) => {
                self.needs("sketch", &p.sketch)?;
                self.needs("axis", &p.axis)?;
                p.options()?;
                &p.name
            }
            Step::Hole(p) => {
                self.support(&p.plane, &p.face)?;
                ensure!(
                    p.placement.is_some() != p.centers_mm.is_some(),
                    "Specify placement or centers_mm"
                );
                if let Some(v) = &p.centers_mm {
                    ensure!((1..=256).contains(&v.len()), "Use 1-256 hole centers");
                    for (i, &pt) in v.iter().enumerate() {
                        coord(pt)?;
                        for &other in &v[..i] {
                            distinct(other, pt)?;
                        }
                    }
                    self.budget += v.len();
                }
                if let Some(method) = &p.placement {
                    match method {
                        Placement::Concentric { body, edge } => {
                            index(*body)?;
                            index(*edge)?;
                        }
                        Placement::Linear {
                            body,
                            edges,
                            distances_mm,
                            bias_mm,
                        } => {
                            index(*body)?;
                            indices(edges)?;
                            positive(distances_mm[0])?;
                            positive(distances_mm[1])?;
                            coord(*bias_mm)?;
                        }
                    }
                }
                if let Some(f) = &p.to_face {
                    index(f.body)?;
                    index(f.face)?;
                    ensure!(p.depth_mm.is_none(), "Choose depth or termination face");
                }
                ensure!(
                    p.extend.is_none() || p.to_face.is_some(),
                    "Extend requires to_face"
                );
                if let Some(a) = p.tip_deg {
                    ensure!(
                        (p.depth_mm.is_some() || p.to_face.is_some()) && a > 0. && a < 180.,
                        "Invalid drill tip or through-all hole"
                    );
                }
                let clearance_diameter =
                    p.clearance.as_ref().map(Clearance::diameter).transpose()?;
                ensure!(
                    p.direction != Direction::Symmetric
                        && usize::from(p.diameter_mm.is_some())
                            + usize::from(p.tap.is_some())
                            + usize::from(p.clearance.is_some())
                            == 1,
                    "Use positive or negative, and exactly one diameter, clearance or tap specification"
                );
                if let Some(d) = p.diameter_mm {
                    positive(d)?;
                }
                if let Some(t) = &p.tap {
                    thread(t)?;
                }
                if let Some(h) = p.depth_mm {
                    positive(h)?;
                }
                if let Some(r) = &p.recess {
                    r.dimensions(p.diameter_mm.or(clearance_diameter), p.depth_mm)?;
                }
                &p.name
            }
            Step::Thread(p) => {
                index(p.body)?;
                index(p.face)?;
                index(p.local_edge)?;
                thread(&p.spec)?;
                if let Some(h) = p.depth_mm {
                    positive(h)?;
                }
                &p.name
            }
            Step::Rib(p) => {
                if let Some(v) = p.draft_deg {
                    taper(v)?;
                }
                if let Some(b) = p.body {
                    index(b)?;
                }
                self.needs("sketch", &p.sketch)?;
                positive(p.thickness_mm)?;
                &p.name
            }
            Step::Emboss(p) => {
                if let Some(r) = &p.wrap {
                    index(r.body)?;
                    index(r.face)?;
                }
                self.needs("sketch", &p.sketch)?;
                positive(p.depth_mm)?;
                ensure!(p.direction != Direction::Symmetric, "Select one direction");
                &p.name
            }
            Step::Grid(p) => {
                self.group("feature", &p.features)?;
                self.spacing(&p.first)?;
                if let Some(s) = &p.second {
                    self.spacing(s)?;
                    ensure!(
                        !s.axis.eq_ignore_ascii_case(&p.first.axis),
                        "Choose distinct axes"
                    );
                }
                let count = p.first.count * p.second.as_ref().map_or(1, |s| s.count);
                ensure!(count <= 1000, "Pattern exceeds 1000 occurrences");
                self.budget += count as usize;
                &p.name
            }
            Step::Polar(p) => {
                self.group("feature", &p.features)?;
                self.needs("axis", &p.axis)?;
                angle(p.angle_deg)?;
                ensure!(
                    p.angle_deg > 0. && (2..=1000).contains(&p.count),
                    "Expected 2-1000 instances and positive angle"
                );
                self.budget += p.count as usize;
                &p.name
            }
            Step::Mirror(p) => {
                self.group("feature", &p.features)?;
                self.needs("plane", &p.plane)?;
                &p.name
            }
            Step::Shell(p) => {
                if let Some(sets) = &p.thickness_sets {
                    ensure!((1..=128).contains(&sets.len()), "Use 1-128 wall groups");
                    let mut all = p.open_faces.clone();
                    for g in sets {
                        indices(&g.faces)?;
                        positive(g.thickness_mm)?;
                        all.extend_from_slice(&g.faces);
                    }
                    indices(&all)?;
                }
                index(p.body)?;
                if !p.open_faces.is_empty() {
                    indices(&p.open_faces)?;
                }
                positive(p.thickness_mm)?;
                &p.name
            }
            Step::Draft(p) => {
                index(p.body)?;
                indices(&p.faces)?;
                p.options(self)?;
                angle(p.angle_deg)?;
                taper(p.angle_deg)?;
                &p.name
            }
            Step::Thicken(p) => {
                ensure!(
                    p.operation != Operation::NewBody,
                    "Thicken supports join, cut, intersect or surface"
                );
                index(p.body)?;
                indices(&p.faces)?;
                positive(p.distance_mm)?;
                &p.name
            }
            Step::Patch(p) => {
                self.needs("sketch", &p.sketch)?;
                &p.name
            }
            Step::Split(p) => {
                index(p.body)?;
                ensure!(
                    p.plane.is_some() != p.work_surface.is_some(),
                    "Specify plane or surface_body"
                );
                if let Some(n) = &p.plane {
                    self.needs("plane", n)?;
                }
                if let Some(b) = p.work_surface {
                    index(b)?;
                }
                if let Some(faces) = &p.faces {
                    indices(faces)?;
                    ensure!(
                        p.remove_positive.is_none(),
                        "Face split cannot remove material"
                    );
                }
                &p.name
            }
            Step::Combine(p) => {
                index(p.base)?;
                indices(&p.tools)?;
                ensure!(!p.tools.contains(&p.base), "Base must not be a tool body");
                bool_op(p.operation)?;
                &p.name
            }
            Step::Move(p) => {
                indices(&p.bodies)?;
                ensure!(
                    p.translation_mm.is_some() || p.rotation.is_some(),
                    "Specify a translation or rotation"
                );
                if let Some(v) = p.translation_mm {
                    vector(v)?;
                }
                if let Some(r) = &p.rotation {
                    self.needs("axis", &r.axis)?;
                    angle(r.angle_deg)?;
                }
                &p.name
            }
            Step::Finish(p) => {
                index(p.body)?;
                indices(&p.edges)?;
                positive(p.size_mm)?;
                &p.name
            }
            Step::Edit(p) => {
                self.needs("feature", &p.feature)?;
                ensure!(
                    p.suppressed.is_some() || p.new_name.is_some(),
                    "No edit specified"
                );
                if let Some(n) = &p.new_name {
                    self.known.remove(&("feature", p.feature.to_lowercase()));
                    self.add("feature", n)?;
                }
                return Ok(());
            }
            Step::Parameter(p) => {
                expression(&p.expression)?;
                label(&p.units)?;
                return self.add("parameter", &p.name);
            }
            Step::Material(p) => {
                if let Some(n) = &p.library {
                    label(n)?;
                }
                return label(&p.asset);
            }
        };
        self.add("feature", feature)
    }
}
impl Job {
    pub fn check(&self) -> Result<Value> {
        self.check_internal(false).map(|v| v.0)
    }
    pub(super) fn trace(&self) -> Result<impact::Trace> {
        self.check_internal(true)?.1.context("Missing recipe trace")
    }
    fn check_internal(&self, capture: bool) -> Result<(Value, Option<impact::Trace>)> {
        if let Some(n) = &self.key {
            label(n)?;
        } else {
            ensure!(
                self.version.is_none(),
                "Geometry version requires an existing part"
            );
        }
        let mut s = Symbols {
            existing: self.key.is_some(),
            ..Default::default()
        };
        for (i, plane) in ["yz", "xz", "xy"].into_iter().enumerate() {
            s.add("plane", plane)?;
            let mut n = [0.; 3];
            n[i] = 1.;
            s.fixed_planes.insert(plane.to_string(), ([0.; 3], n));
        }
        for (i, axis) in ["x", "y", "z"].into_iter().enumerate() {
            s.add("axis", axis)?;
            let mut direction = [0.; 3];
            direction[i] = 1.;
            s.fixed_axes.insert(axis.to_string(), ([0.; 3], direction));
        }
        if capture {
            s.trace = Some(impact::Trace::default());
        }
        for (i, step) in self.steps.iter().enumerate() {
            ensure!(
                !matches!(step, Step::Plastic(_)) || (i == 0 && !self.needs_metal()),
                "plastic must be the first step of a standard part"
            );
            s.step(step).with_context(|| format!("Step {}", i + 1))?;
            if let Some(t) = &mut s.trace {
                t.commit(step);
            }
            ensure!(
                s.budget <= 4096,
                "Model exceeds per-request complexity limit"
            );
        }
        Ok((
            json!({"valid":true,"steps":self.steps.len(),"new_part":!s.existing,"requires_sheet_metal":self.needs_metal(),"existing_references":s.external,"work_dependencies":s.dependencies,
            "axis_plane_checks":s.axis_plane_checks,"scope":"Inputs, symbolic references and available axis/point plane previews. Topology, solver and material availability require Inventor."}),
            s.trace,
        ))
    }
}
