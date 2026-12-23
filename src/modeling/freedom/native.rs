//! Strict translation of supported native sketch constraints into the same network as the offline tool.
use super::*;
mod implicit;
use crate::com::Dispatch;

request!(ReadFreedom {
    document_id: String,
    sketch: String,
    dimension_strategy:Option<DimensionStrategy>
});
request!(CompleteFreedom {
    document_id: String,
    sketch: String,
    /// Use the exact fingerprint returned by inventor_inspect_freedom for the reviewed plan.
    fingerprint: String,
    /// Match the dimension strategy used in the reviewed inspection.
    dimension_strategy:Option<DimensionStrategy>
});

const ELLIPTICAL_ARC: i32 = 83904768;
const ELLIPSE: i32 = 83899392;
const CONTROL: i32 = 84017920;
const FIT_HANDLE: i32 = 83984128;
const FIT_SPLINE: i32 = 83899136;
const POINT: i32 = 83896576;
const LINE: i32 = 83896064;
const CIRCLE: i32 = 83899648;
const ARC: i32 = 83898880;
pub(super) fn group(s: &Obj, name: &str, max: i32) -> Result<Vec<Obj>> {
    let list = s.obj(name)?;
    let n = list.int("Count")?;
    ensure!(
        (0..=max).contains(&n),
        "Unsupported {name} count {n}, limit {max}"
    );
    (1..=n).map(|i| list.item(i)).collect()
}
pub(super) fn locate(items: &[Obj], needle: &Obj) -> Result<usize> {
    let id = needle.identity()?;
    for (i, item) in items.iter().enumerate() {
        if item.identity()? == id {
            return Ok(i + 1);
        }
    }
    bail!("Constraint or geometry references an entity outside the indexed collection")
}
pub(super) fn pair(c: &Obj, items: &[Obj], first: &str, second: &str) -> Result<[usize; 2]> {
    Ok([
        locate(items, &c.obj(first)?)?,
        locate(items, &c.obj(second)?)?,
    ])
}
fn typed(c: &Obj) -> Result<(i32, Obj)> {
    let ty = c.int("Type")?;
    let dispatch = match ty {
        83900928 => Dispatch::SplineFitPointConstraint,
        83924224 => Dispatch::EllipseRadiusDimConstraint,
        84014336 => Dispatch::ArcLengthDimConstraint,
        83903488 => Dispatch::SymmetryConstraint,
        83900416 => Dispatch::CollinearConstraint,
        83906048 => Dispatch::TwoLineAngleDimConstraint,
        83906304 => Dispatch::ThreePointAngleDimConstraint,
        83905536 => Dispatch::OffsetDimConstraint,
        83901952 => Dispatch::GroundConstraint,
        83902208 => Dispatch::HorizontalConstraint,
        83904000 => Dispatch::VerticalConstraint,
        83901440 => Dispatch::EqualLengthConstraint,
        83902976 => Dispatch::ParallelConstraint,
        83903232 => Dispatch::PerpendicularConstraint,
        83901696 => Dispatch::EqualRadiusConstraint,
        83903744 => Dispatch::TangentSketchConstraint,
        83902720 => Dispatch::MidpointConstraint,
        83900160 => Dispatch::CoincidentConstraint,
        83902464 => Dispatch::HorizontalAlignConstraint,
        83904256 => Dispatch::VerticalAlignConstraint,
        83905792 => Dispatch::TwoPointDistanceDimConstraint,
        83906816 => Dispatch::RadiusDimConstraint,
        83906560 => Dispatch::DiameterDimConstraint,
        _ => bail!("Unsupported native constraint type {ty}. No numeric DOF estimate available"),
    };
    Ok((ty, c.interface(dispatch)?))
}
impl NativeSketch {
    pub(super) fn rule(&self, obj: &Obj, net: &SketchNetwork) -> Result<SketchRule> {
        let (ty, c) = typed(obj)?;
        let point = |name: &str| locate(&self.points, &c.obj(name)?);
        let line = |name: &str| locate(&self.lines, &c.obj(name)?);
        let entities = |items: &[Obj]| pair(&c, items, "EntityOne", "EntityTwo");
        let points = || pair(&c, &self.points, "PointOne", "PointTwo");
        let round = |e: &Obj| -> Result<RoundRef> {
            match e.int("Type")? {
                CIRCLE => Ok(RoundRef::Circle {
                    index: locate(&self.circles, e)?,
                }),
                ARC => Ok(RoundRef::Arc {
                    index: locate(&self.arcs, e)?,
                }),
                _ => bail!("Expected a circular arc or circle"),
            }
        };
        Ok(match ty {
            83924224 => EllipseRadius {
                ellipse: locate(&self.ellipses, &c.obj("Entity")?)?,
                major: c.flag("MajorRadius")?,
            },
            83901952 | 83902208 | 83904000
                if matches!(c.obj("Entity")?.int("Type")?, ELLIPSE | ELLIPTICAL_ARC) =>
            {
                let ellipse = locate(&self.ellipses, &c.obj("Entity")?)?;
                match ty {
                    83901952 => GroundEllipse { ellipse },
                    83902208 => EllipseHorizontal {
                        ellipse,
                        major: c.flag("UseEllipseMajorAxis")?,
                    },
                    _ => EllipseVertical {
                        ellipse,
                        major: c.flag("UseEllipseMajorAxis")?,
                    },
                }
            }
            84014336 => ArcLength {
                arc: locate(&self.arcs, &c.obj("Entity")?)?,
            },
            83903488 => {
                let axis = line("SymmetryLine")?;
                match c.obj("EntityOne")?.int("Type")? {
                    POINT => SymmetricPoints {
                        points: entities(&self.points)?,
                        axis,
                    },
                    LINE => SymmetricLines {
                        lines: entities(&self.lines)?,
                        axis,
                    },
                    ELLIPSE | ELLIPTICAL_ARC => SymmetricEllipses {
                        ellipses: entities(&self.ellipses)?,
                        axis,
                    },
                    ARC => SymmetricArcs {
                        arcs: entities(&self.arcs)?,
                        axis,
                    },
                    CIRCLE => SymmetricCircles {
                        circles: entities(&self.circles)?,
                        axis,
                    },
                    _ => bail!("Unsupported symmetry operands"),
                }
            }
            83905536 => {
                let l = line("Line")?;
                let linear_diameter = Some(c.flag("LinearDiameter")?);
                match c.obj("Entity")?.int("Type")? {
                    LINE => LineOffset {
                        lines: [l, line("Entity")?],
                        linear_diameter,
                    },
                    POINT => PointOffset {
                        point: point("Entity")?,
                        line: l,
                        linear_diameter,
                    },
                    _ => bail!("Unsupported offset dimension"),
                }
            }
            83906048 | 83906304 => {
                let mut rule = if ty == 83906048 {
                    let (a, b) = (c.obj("LineOne")?, c.obj("LineTwo")?);
                    if a.int("Type")? == FIT_HANDLE || b.int("Type")? == FIT_HANDLE {
                        let axis = |o: &Obj| FitAxis::read(o, &self.lines, &self.fits);
                        FitHandleAngle {
                            axes: [axis(&a)?, axis(&b)?],
                            reverse: None,
                        }
                    } else {
                        Angle {
                            lines: [locate(&self.lines, &a)?, locate(&self.lines, &b)?],
                            reverse: None,
                        }
                    }
                } else {
                    ThreePointAngle {
                        points: [point("PointOne")?, point("PointTwo")?, point("PointThree")?],
                        reverse: None,
                    }
                };
                let text = c.obj("TextPoint")?;
                let sector = net.sector(rule)?;
                let at = [text.number("X")? * 10., text.number("Y")? * 10.];
                let quadrant = if matches!(rule, FitHandleAngle { .. }) {
                    sector.handle_quadrant(at, c.obj("Parameter")?.number("Value")?.to_degrees())?
                } else {
                    sector.quadrant(at)?
                };
                if let Angle { reverse, .. }
                | ThreePointAngle { reverse, .. }
                | FitHandleAngle { reverse, .. } = &mut rule
                {
                    *reverse = Some(quadrant);
                }
                rule
            }
            83901952 => {
                let o = c.obj("Entity")?;
                match o.int("Type")? {
                    CONTROL => GroundSpline {
                        spline: locate(&self.controls, &o)?,
                    },
                    FIT_HANDLE => {
                        let (spline, point) = FitAxis::read_ground(&o, &self.fits)?;
                        GroundFitHandle { spline, point }
                    }
                    FIT_SPLINE => GroundFitSpline {
                        spline: locate(&self.fits, &o)?,
                    },
                    POINT => Ground {
                        point: locate(&self.points, &o)?,
                    },
                    _ => bail!("Unsupported grounded sketch entity"),
                }
            }
            83902208 => Horizontal {
                line: line("Entity")?,
            },
            83904000 => Vertical {
                line: line("Entity")?,
            },
            83901440 => EqualLength {
                lines: pair(&c, &self.lines, "LineOne", "LineTwo")?,
            },
            83900416 | 83902976 | 83903232 => {
                let a = c.obj("EntityOne")?;
                let b = c.obj("EntityTwo")?;
                let perpendicular = ty == 83903232;
                let collinear = ty == 83900416;
                match (a.int("Type")?, b.int("Type")?) {
                    (FIT_HANDLE, FIT_HANDLE | LINE) | (LINE, FIT_HANDLE) if !collinear => {
                        FitHandleRelation {
                            axes: [
                                FitAxis::read(&a, &self.lines, &self.fits)?,
                                FitAxis::read(&b, &self.lines, &self.fits)?,
                            ],
                            perpendicular,
                        }
                    }
                    (ELLIPSE | ELLIPTICAL_ARC, ELLIPSE | ELLIPTICAL_ARC) => {
                        let ellipses = entities(&self.ellipses)?;
                        let major = [
                            c.flag("UseEllipseOneMajorAxis")?,
                            c.flag("UseEllipseTwoMajorAxis")?,
                        ];
                        if collinear {
                            CollinearEllipseAxes { ellipses, major }
                        } else {
                            EllipseAxes {
                                ellipses,
                                major,
                                perpendicular,
                            }
                        }
                    }
                    (ELLIPSE | ELLIPTICAL_ARC, LINE) | (LINE, ELLIPSE | ELLIPTICAL_ARC) => {
                        let (e, l, key) = if matches!(a.int("Type")?, ELLIPSE | ELLIPTICAL_ARC) {
                            (&a, &b, "UseEllipseOneMajorAxis")
                        } else {
                            (&b, &a, "UseEllipseTwoMajorAxis")
                        };
                        let (ellipse, line, major) = (
                            locate(&self.ellipses, e)?,
                            locate(&self.lines, l)?,
                            c.flag(key)?,
                        );
                        if collinear {
                            EllipseCollinear {
                                ellipse,
                                major,
                                line,
                            }
                        } else if perpendicular {
                            EllipsePerpendicular {
                                ellipse,
                                major,
                                line,
                            }
                        } else {
                            EllipseParallel {
                                ellipse,
                                major,
                                line,
                            }
                        }
                    }
                    (LINE, LINE) if collinear => Collinear {
                        lines: entities(&self.lines)?,
                    },
                    (LINE, LINE) if perpendicular => Perpendicular {
                        lines: entities(&self.lines)?,
                    },
                    (LINE, LINE) => Parallel {
                        lines: entities(&self.lines)?,
                    },
                    _ => bail!("Unsupported collinear, parallel or perpendicular operands"),
                }
            }
            83901696 => match [round(&c.obj("EntityOne")?)?, round(&c.obj("EntityTwo")?)?] {
                [RoundRef::Circle { index: a }, RoundRef::Circle { index: b }] => {
                    EqualRadius { circles: [a, b] }
                }
                curves => EqualCurveRadius { curves },
            },
            83902720 => match c.obj("Arc") {
                Ok(a) => ArcMidpoint {
                    point: point("Point")?,
                    arc: locate(&self.arcs, &a)?,
                },
                Err(_) => Midpoint {
                    point: point("Point")?,
                    line: line("Line")?,
                },
            },
            83902464 => HorizontalAlign { points: points()? },
            83904256 => VerticalAlign { points: points()? },
            83905792 => match c.int("Orientation")? {
                19201 => DistanceX { points: points()? },
                19202 => DistanceY { points: points()? },
                19203 => match points() {
                    Ok(points) => Distance { points },
                    Err(_) if !self.fits.is_empty() => {
                        self.span_rule(net, c.obj("PointOne")?, c.obj("PointTwo")?)?
                    }
                    Err(e) => return Err(e),
                },
                _ => bail!("Unknown distance orientation"),
            },
            83906816 | 83906560 => {
                let e = c.obj("Entity")?;
                match e.int("Type")? {
                    CIRCLE if ty == 83906560 => Diameter {
                        circle: locate(&self.circles, &e)?,
                    },
                    ARC if ty == 83906560 => ArcDiameter {
                        arc: locate(&self.arcs, &e)?,
                    },
                    CIRCLE => Radius {
                        circle: locate(&self.circles, &e)?,
                    },
                    ARC => ArcRadius {
                        arc: locate(&self.arcs, &e)?,
                    },
                    _ => bail!("Unsupported radial dimension"),
                }
            }
            83903744 | 83900160 => {
                let (mut a, mut b) = (c.obj("EntityOne")?, c.obj("EntityTwo")?);
                let first = if ty == 83903744 { LINE } else { POINT };
                if a.int("Type")? != first && b.int("Type")? == first {
                    std::mem::swap(&mut a, &mut b);
                }
                match (ty, a.int("Type")?, b.int("Type")?) {
                    (
                        83903744,
                        ELLIPSE | ELLIPTICAL_ARC,
                        ELLIPSE | ELLIPTICAL_ARC | ARC | CIRCLE,
                    )
                    | (83903744, ARC | CIRCLE, ELLIPSE | ELLIPTICAL_ARC) => {
                        let conic = |e: &Obj| -> Result<ConicRef> {
                            Ok(match e.int("Type")? {
                                ELLIPSE | ELLIPTICAL_ARC => ConicRef::Ellipse {
                                    index: locate(&self.ellipses, e)?,
                                },
                                ARC => ConicRef::Arc {
                                    index: locate(&self.arcs, e)?,
                                },
                                CIRCLE => ConicRef::Circle {
                                    index: locate(&self.circles, e)?,
                                },
                                _ => bail!("Unsupported conic"),
                            })
                        };
                        net.conic_rule([conic(&a)?, conic(&b)?])?
                    }
                    (83903744, CONTROL, CONTROL | ELLIPTICAL_ARC | ARC)
                    | (83903744, ARC | ELLIPTICAL_ARC | LINE, CONTROL) => {
                        let curve = |e: &Obj| -> Result<EndCurve> {
                            Ok(match e.int("Type")? {
                                LINE => EndCurve::Line {
                                    index: locate(&self.lines, e)?,
                                },
                                CONTROL => EndCurve::ControlSpline {
                                    index: locate(&self.controls, e)?,
                                },
                                ARC => EndCurve::Arc {
                                    index: locate(&self.arcs, e)?,
                                },
                                ELLIPTICAL_ARC => EndCurve::Ellipse {
                                    index: locate(&self.ellipses, e)?,
                                },
                                _ => bail!("Unsupported shared endpoint"),
                            })
                        };
                        TangentEnds {
                            curves: [curve(&a)?, curve(&b)?],
                        }
                    }
                    (83903744, LINE, ELLIPSE | ELLIPTICAL_ARC) => TangentEllipse {
                        line: locate(&self.lines, &a)?,
                        ellipse: locate(&self.ellipses, &b)?,
                    },
                    (83900160, POINT, ELLIPSE | ELLIPTICAL_ARC) => OnEllipse {
                        point: locate(&self.points, &a)?,
                        ellipse: locate(&self.ellipses, &b)?,
                    },
                    (83903744, LINE, ARC) => TangentArc {
                        line: locate(&self.lines, &a)?,
                        arc: locate(&self.arcs, &b)?,
                    },
                    (83903744, ARC | CIRCLE, ARC | CIRCLE) => TangentCurves {
                        curves: [round(&a)?, round(&b)?],
                    },
                    (83900160, POINT, ARC) => OnArc {
                        point: locate(&self.points, &a)?,
                        arc: locate(&self.arcs, &b)?,
                    },
                    (83903744, LINE, CIRCLE) => Tangent {
                        line: locate(&self.lines, &a)?,
                        circle: locate(&self.circles, &b)?,
                    },
                    (83900160, POINT, LINE) => OnLine {
                        point: locate(&self.points, &a)?,
                        line: locate(&self.lines, &b)?,
                    },
                    (83900160, POINT, CIRCLE) => OnCircle {
                        point: locate(&self.points, &a)?,
                        circle: locate(&self.circles, &b)?,
                    },
                    _ => bail!("Unsupported tangent or coincidence operands"),
                }
            }
            _ => bail!("No decoder for constraint type {ty}"),
        })
    }
    pub(super) fn read(s: Obj) -> Result<Self> {
        ensure!(
            s.obj("SketchBlocks")?.int("Count")? == 0,
            "Sketch blocks require a separate analysis"
        );
        let fits = group(&s, "SketchSplines", 16)?;
        let handles = handle_dof::Owned::collect(&fits)?;
        let entities = group(&s, "SketchEntities", 1408)?;
        for e in &entities {
            let kind = e.int("Type")?;
            if kind == FIT_HANDLE {
                handles.check(e)?;
                continue;
            }
            ensure!(
                matches!(
                    kind,
                    POINT | LINE | CIRCLE | ARC | ELLIPSE | ELLIPTICAL_ARC | CONTROL | FIT_SPLINE
                ),
                "Unsupported sketch entity {kind}"
            );
        }
        let mut ellipses = group(&s, "SketchEllipses", 16)?;
        ellipses.extend(group(&s, "SketchEllipticalArcs", 16)?);
        ensure!(
            ellipses.len() <= 16,
            "Up to 16 ellipses and elliptical arcs combined"
        );
        let controls = group(&s, "SketchControlPointSplines", 16)?;
        let mut points = handles.filter(group(&s, "SketchPoints", 608)?, 96)?;
        let mut ids = points
            .iter()
            .map(Obj::identity)
            .collect::<Result<Vec<_>>>()?;
        let mut include = |p: Obj| -> Result<()> {
            let id = p.identity()?;
            if !ids.contains(&id) {
                ensure!(
                    points.len() < 96,
                    "Too many sketch points including spline vertices"
                );
                points.push(p);
                ids.push(id);
            }
            Ok(())
        };
        let mut owned = vec![];
        let mut check_seam = false;
        let mut count = 0;
        for curve in &controls {
            let polygon = control::Polygon::read(curve, 64)?;
            count += polygon.points.len();
            ensure!(count <= 256, "Too many control point references");
            check_seam |= polygon.closed && polygon.points.len() == polygon.slots as usize;
            for p in polygon.points {
                include(p)?;
            }
            for i in 1..polygon.slots {
                owned.push(curve.indexed("ControlPolygonSide", i)?.identity()?);
            }
        }
        for curve in &fits {
            for i in 1..=spline_spec::fit_count(curve)? {
                include(curve.indexed("FitPoint", i)?)?;
            }
        }
        let mut lines = vec![];
        for line in group(&s, "SketchLines", 640)? {
            if handles.is_handle(&line)? || owned.contains(&line.identity()?) {
                continue;
            }
            if check_seam && control::owned_by(&line, CONTROL)? {
                continue;
            }
            lines.push(line);
        }
        ensure!(lines.len() <= 128, "Too many independent sketch lines");
        let mut sketch = Self {
            internal: Vec::new(),
            controls,
            fits,
            points,
            lines,
            circles: group(&s, "SketchCircles", 32)?,
            ellipses,
            arcs: group(&s, "SketchArcs", 128)?,
            sketch: s,
        };
        sketch.collect_internal_geometry()?;
        Ok(sketch)
    }
    fn describe(&self, strategy: Option<DimensionStrategy>) -> Result<(SketchNetwork, Value)> {
        let points_mm = self.points.iter().map(xy).collect::<Result<Vec<_>>>()?;
        let mut constraints = vec![];
        let mut origins = vec![];
        for (i, p) in self.points.iter().enumerate() {
            if p.flag("Reference")? {
                ensure!(
                    p.int("ConstraintStatus")? == 51713,
                    "Unresolved external point {}",
                    i + 1
                );
                constraints.push(Ground { point: i + 1 });
                origins.push(json!({"fixed_reference_point":i+1}));
            }
        }
        for e in self
            .lines
            .iter()
            .chain(&self.circles)
            .chain(&self.arcs)
            .chain(&self.ellipses)
            .chain(&self.controls)
            .chain(&self.fits)
        {
            ensure!(
                !e.flag("Reference")?,
                "Projected curves cannot be treated as free geometry"
            );
        }
        let lines = self
            .lines
            .iter()
            .map(|l| pair(l, &self.points, "StartSketchPoint", "EndSketchPoint"))
            .collect::<Result<Vec<_>>>()?;
        let center = |e: &Obj| locate(&self.points, &e.obj("CenterSketchPoint")?);
        let ellipses = self
            .ellipses
            .iter()
            .map(|e| {
                let mut oval = IndexedEllipse::read(e, center(e)?)?;
                if e.int("Type")? == ELLIPTICAL_ARC {
                    let [start, end] = pair(e, &self.points, "StartSketchPoint", "EndSketchPoint")?;
                    oval.arc = Some(EllipseTrim {
                        start,
                        end,
                        counterclockwise: Some(e.number("SweepAngle")? > 0.),
                    });
                }
                Ok(oval)
            })
            .collect::<Result<Vec<_>>>()?;
        let circles = self
            .circles
            .iter()
            .map(|c| {
                Ok(IndexedCircle {
                    center: center(c)?,
                    radius_mm: c.number("Radius")? * 10.,
                })
            })
            .collect::<Result<Vec<_>>>()?;
        let arcs = self
            .arcs
            .iter()
            .map(|arc| {
                let [start, end] = pair(arc, &self.points, "StartSketchPoint", "EndSketchPoint")?;
                Ok(IndexedArc {
                    center: center(arc)?,
                    start,
                    end,
                    counterclockwise: Some(arc.number("SweepAngle")? > 0.),
                })
            })
            .collect::<Result<Vec<_>>>()?;
        let mut construction = Vec::new();
        for (i, line) in self.lines.iter().enumerate() {
            if line.flag("Construction")? {
                construction.push(i + 1);
            }
        }
        let mut net = SketchNetwork {
            control_splines: Some(spline_spec::read_controls(&self.controls, &self.points)?),
            fit_splines: Some(self.read_fits()?),
            construction_lines: Some(construction),
            points_mm,
            lines: Some(lines),
            ellipses: Some(ellipses),
            circles: Some(circles),
            arcs: Some(arcs),
            constraints: None,
            dimension_strategy: strategy,
        };
        for (item, spec) in self.ellipses.iter().zip(net.ellipses()) {
            spec.verify_span(&net, &self.points, item)?;
        }
        let radii = ellipse_links::Radii::read(self)?;
        let mut driven = 0;
        let mut bindings = std::collections::BTreeSet::new();
        for name in ["GeometricConstraints", "DimensionConstraints"] {
            let limit = if name == "GeometricConstraints" {
                512
            } else {
                256
            };
            for (i, c) in group(&self.sketch, name, limit)?.iter().enumerate() {
                if name == "GeometricConstraints" && self.internal_relation(c)? {
                    continue;
                }
                // Inventor creates an implicit relation for each fitted point.
                // The shared XY variables already model this association.
                if name == "GeometricConstraints" && c.int("Type")? == 83900928 {
                    let (_, link) = typed(c)?;
                    let spline = locate(&self.fits, &link.obj("Spline")?)?;
                    let point = locate(&self.points, &link.obj("Point")?)?;
                    ensure!(
                        index(net.fits(), spline)?.points.contains(&point),
                        "Fit binding refers to a point outside the spline"
                    );
                    ensure!(
                        bindings.insert((spline, point)),
                        "Duplicate fit point binding"
                    );
                    continue;
                }
                if name == "DimensionConstraints" && c.flag("Driven")? {
                    driven += 1;
                    continue;
                }
                constraints.push(
                    self.rule(c, &net)
                        .with_context(|| format!("{name} item {}", i + 1))?,
                );
                let mut src = json!({"collection":name,"index":i+1,"type":c.int("Type")?});
                if name == "DimensionConstraints" {
                    let par = c.obj("Parameter")?;
                    let rule = constraints.last_mut().context("Missing dimension")?;
                    radii.decode(&net, rule, &mut src)?;
                    let (value, unit) = self.measured_dimension(&net, *rule)?;
                    let db = par.number("Value")?;
                    let actual = if unit == "deg" {
                        db.to_degrees()
                    } else {
                        db * 10.
                    };
                    ensure!(
                        (value - actual).abs() <= 1e-5,
                        "Native dimension {} conflicts with measured geometry",
                        i + 1
                    );
                    src["parameter"] = json!({"name":par.text("Name")?,"expression":par.text("Expression")?,"value":actual,"unit":unit});
                }
                origins.push(src);
            }
        }
        let data = json!({"points_mm":net.points_mm,"lines":net.lines,"construction_lines":net.construction_lines,"dimension_strategy":strategy.unwrap_or_default(),
            "ellipses":net.ellipses().iter().map(IndexedEllipse::describe).collect::<Vec<_>>(),
            "circles":net.circles().iter().map(|c|json!({"center":c.center,"radius_mm":c.radius_mm})).collect::<Vec<_>>(),
            "arcs":net.arcs().iter().map(|a|json!({"center":a.center,"start":a.start,"end":a.end,"counterclockwise":a.counterclockwise})).collect::<Vec<_>>(),
            "control_splines":net.controls(),"fit_splines":net.fits(),"constraints":constraints});
        let geometry = self.spline_geometry(&net)?;
        net.constraints = Some(constraints);
        Ok((
            net,
            json!({"network":data,"splines":geometry,"native_fit_bindings":bindings,"internal_relations":self.internal.len(),"constraint_sources":origins,"ignored_driven_dimensions":driven}),
        ))
    }
}
fn fingerprint(doc: &str, name: &str, v: &str, report: &Value) -> String {
    let payload = json!([doc, name, v, report]).to_string();
    references::hash(payload.as_bytes())
}

fn inspect(
    x: &Ctx<'_>,
    name: &str,
    strategy: Option<DimensionStrategy>,
) -> Result<(NativeSketch, SketchNetwork, Value)> {
    check::label(name)?;
    ensure!(
        !x.d.flag("RequiresUpdate")?,
        "Update document before inspecting sketch freedom"
    );
    let v = x.c.text("ModelGeometryVersion")?;
    let native = NativeSketch::read(x.sketch(name)?)?;
    let (net, mut report) = native.describe(strategy)?;
    let plan = net.plan()?;
    let status = native.sketch.int("ConstraintStatus")?;
    let deferred = native.sketch.flag("DeferUpdates")?;
    report["deferred_updates"] = json!(deferred);
    let eligible = status == 51714
        && !deferred
        && net.fits_guides(
            net.guides(plan.suggestions.iter().copied())?.len(),
            net.rules().len() + plan.suggestions.len(),
        )
        && plan.dependent.is_empty()
        && plan.remaining == 0
        && plan.variables > plan.rank;
    report["native_constraint_status"] = json!(status);
    report["analysis"] = net.analysis(&plan)?;
    if net.dimensioned_handles() {
        report["analysis"]["dimensions"] = json!(
            net.rules()
                .iter()
                .enumerate()
                .filter(|(_, r)| r.dimension())
                .map(|(i, &r)| -> Result<Value> {
                    let (value, unit) = native.measured_dimension(&net, r)?;
                    Ok(json!({"constraint":i+1,"rule":r,"value":value,"unit":unit}))
                })
                .collect::<Result<Vec<_>>>()?
        );
        if status == 51714
            && plan.variables == plan.rank
            && native.confirmed_handle_profile(&net)?
        {
            report["constraint_scope"] = json!("profile_only");
        }
    }
    report["can_complete"] = json!(eligible);
    report["geometry_version"] = json!(v);
    report["sketch"] = json!(name);
    ensure!(
        v == x.c.text("ModelGeometryVersion")?,
        "Geometry changed while reading the sketch"
    );
    report["fingerprint"] = json!(fingerprint(&id(x.d)?, name, &v, &report));
    Ok((native, net, report))
}
pub fn read_freedom(a: &Obj, p: ReadFreedom) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let (_, _, report) = inspect(&Ctx { a, d: &d, c: &c }, &p.sketch, p.dimension_strategy)?;
    Ok(report)
}
pub fn complete_freedom(a: &Obj, p: CompleteFreedom) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    transaction(a, &d, "MCP complete planar sketch", || {
        let (native, network, report) = inspect(&x, &p.sketch, p.dimension_strategy)?;
        ensure!(
            report["fingerprint"] == p.fingerprint,
            "Stale sketch. Review inventor_inspect_freedom again"
        );
        ensure!(
            report["can_complete"] == true,
            "Sketch is not eligible for automatic completion"
        );
        let plan = network.plan()?;
        let job = ConstrainedSketch {
            name: p.sketch,
            plane: None,
            face: None,
            network,
            auto_complete: Some(true),
            parameter_prefix: None,
        };
        native.apply(&x, &job, &plan, false)
    })
}
#[test]
fn binds_approval_to_sketch() {
    let r = json!({"network":{"points_mm":[[0,0]]}});
    let f = fingerprint("part", "s", "v", &r);
    for changed in [
        fingerprint("other", "s", "v", &r),
        fingerprint("part", "t", "v", &r),
        fingerprint("part", "s", "w", &r),
        fingerprint("part", "s", "v", &json!({})),
    ] {
        assert_ne!(f, changed);
    }
}
