//! Elliptical arcs keep the parent ellipse's 3 shape variables. Each endpoint
//! is an ordinary shared point with one intrinsic conic incidence equation.
use super::*;
use std::f64::consts::{FRAC_PI_2, TAU};

#[derive(Serialize, Deserialize, JsonSchema, Debug, Clone, Copy)]
#[serde(deny_unknown_fields)]
pub struct EllipseTrim {
    pub start: usize,
    pub end: usize,
    #[serde(default)]
    pub counterclockwise: Option<bool>,
}
#[derive(Serialize, Deserialize, JsonSchema, Debug, Clone, Copy, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum EndCurve {
    Line { index: usize },
    ControlSpline { index: usize },
    Arc { index: usize },
    Ellipse { index: usize },
}

#[derive(Clone, Copy)]
pub(super) struct Span {
    pub ends: [usize; 2],
    pub start: f64,
    pub sweep: f64,
}
impl Span {
    pub(super) fn native(self) -> ([usize; 2], f64, f64) {
        if self.sweep > 0. {
            (self.ends, self.start, self.sweep)
        } else {
            (
                [self.ends[1], self.ends[0]],
                (self.start + self.sweep).rem_euclid(TAU),
                -self.sweep,
            )
        }
    }
    pub(super) fn overlaps(self, other: Self) -> bool {
        let (_, a, s) = self.native();
        let (_, b, t) = other.native();
        [-TAU, 0., TAU]
            .into_iter()
            .any(|shift| (a + s).min(b + shift + t) - a.max(b + shift) > 1e-10)
    }
    pub(super) fn contains(self, t: f64) -> bool {
        let d = ((t - self.start) * self.sweep.signum()).rem_euclid(TAU);
        d <= self.sweep.abs() + 1e-10 || TAU - d <= 1e-10
    }
}

impl IndexedEllipse {
    fn parameter(&self, center: P2, p: P2) -> Result<f64> {
        let q = minus(p, center);
        let x = dot(q, self.axis(true)) / self.major_radius_mm;
        let y = dot(q, self.axis(false)) / self.minor_radius_mm;
        ensure!(
            (x.hypot(y) - 1.).abs() * self.major_radius_mm <= FIT,
            "Point is not on ellipse"
        );
        Ok(y.atan2(x).rem_euclid(TAU))
    }
    pub(super) fn span(&self, net: &SketchNetwork) -> Result<Option<Span>> {
        let Some(arc) = self.arc else { return Ok(None) };
        ensure!(
            arc.start != arc.end,
            "Use a full ellipse for coincident endpoints"
        );
        let center = net.point(self.center)?;
        let start = self.parameter(center, net.point(arc.start)?)?;
        let end = self.parameter(center, net.point(arc.end)?)?;
        let sense = if arc.counterclockwise.unwrap_or(true) {
            1.
        } else {
            -1.
        };
        let sweep = sense * ((end - start) * sense).rem_euclid(TAU);
        ensure!(
            sweep.abs() > 1e-10 && TAU - sweep.abs() > 1e-10,
            "Degenerate elliptical arc"
        );
        Ok(Some(Span {
            ends: [arc.start, arc.end],
            start,
            sweep,
        }))
    }
    pub(super) fn contains(&self, net: &SketchNetwork, p: P2) -> Result<()> {
        if let Some(span) = self.span(net)? {
            let t = self.parameter(net.point(self.center)?, p)?;
            ensure!(
                span.contains(t)
                    || len(minus(net.point(span.ends[0])?, p)) <= FIT
                    || len(minus(net.point(span.ends[1])?, p)) <= FIT,
                "Contact outside the selected elliptical arc"
            );
        }
        Ok(())
    }
    pub(super) fn verify_span(
        &self,
        net: &SketchNetwork,
        points: &[Obj],
        item: &Obj,
    ) -> Result<()> {
        let Some(span) = self.span(net)? else {
            return Ok(());
        };
        let (ends, _, sweep) = span.native();
        // SketchEllipticalArc reports polar angles. Its Geometry uses
        // the same ellipse parameter as Span.
        let actual = item.obj("Geometry")?.number("SweepAngle")?;
        let ordered = if actual > 0. {
            ends
        } else {
            [ends[1], ends[0]]
        };
        ensure!(
            (actual.abs() - sweep).abs() <= 1e-7
                && item
                    .obj("StartSketchPoint")?
                    .same(index(points, ordered[0])?)?
                && item
                    .obj("EndSketchPoint")?
                    .same(index(points, ordered[1])?)?,
            "Native elliptical arc endpoints or sweep differ from the requested segment"
        );
        Ok(())
    }
    fn position(&self, c: P2, t: f64) -> P2 {
        let (s, k) = t.sin_cos();
        minus(
            minus(c, scale(self.axis(true), -k * self.major_radius_mm)),
            scale(self.axis(false), -s * self.minor_radius_mm),
        )
    }
    pub(super) fn segment_report(&self, net: &SketchNetwork, span: Span) -> Result<Value> {
        let c = net.point(self.center)?;
        let (length, mid, area) = span.measure(self.major_radius_mm, self.minor_radius_mm);
        let midpoint = self.position(c, mid);
        Ok(
            json!({"start":span.ends[0],"end":span.ends[1],"start_parameter_deg":span.start.to_degrees(),
            "sweep_parameter_deg":span.sweep.to_degrees(),"length_mm":length,"midpoint_mm":midpoint,
            "chord_mm":len(net.vector(span.ends)?),"segment_area_mm2":area}),
        )
    }
}
pub(in crate::modeling) fn arc_length(
    major_radius_mm: f64,
    minor_radius_mm: f64,
    start: f64,
    sweep: f64,
) -> f64 {
    Radii {
        major_radius_mm,
        minor_radius_mm,
    }
    .integral(start, start + sweep)
}
struct Radii {
    major_radius_mm: f64,
    minor_radius_mm: f64,
}
impl Radii {
    // Split at speed extrema before adaptive Gauss integration so that very
    // eccentric ellipses never hide the narrow minimum inside a panel.
    fn integral(&self, lo: f64, hi: f64) -> f64 {
        fn gauss(e: &Radii, l: f64, r: f64) -> f64 {
            let m = (r + l) / 2.;
            let half = (r - l) / 2.;
            let speed = |t: f64| {
                let (s, c) = t.sin_cos();
                (e.major_radius_mm * s).hypot(e.minor_radius_mm * c)
            };
            half * [
                (0.1834346424956498, 0.362683783378362),
                (0.525532409916329, 0.3137066458778873),
                (0.7966664774136267, 0.2223810344533745),
                (0.9602898564975363, 0.1012285362903763),
            ]
            .into_iter()
            .map(|(x, w)| w * (speed(m + x * half) + speed(m - x * half)))
            .sum::<f64>()
        }
        fn integrate(e: &Radii, l: f64, r: f64, whole: f64, depth: usize) -> f64 {
            let m = (r + l) * 0.5;
            let a = gauss(e, l, m);
            let b = gauss(e, m, r);
            if depth == 0 || (a + b - whole).abs() <= 1e-11 + whole * 1e-13 {
                return a + b;
            }
            integrate(e, l, m, a, depth - 1) + integrate(e, m, r, b, depth - 1)
        }
        let (mut l, r) = (lo.min(hi), lo.max(hi));
        let mut total = 0.;
        for k in -4..=8 {
            let boundary = (k as f64 * FRAC_PI_2).min(r);
            if boundary > l {
                total += integrate(self, l, boundary, gauss(self, l, boundary), 18);
                l = boundary;
            }
            if l >= r {
                break;
            }
        }
        total
    }
}
impl Span {
    pub(super) fn measure(self, a: f64, b: f64) -> (f64, f64, f64) {
        let span = self;
        let radii = Radii {
            major_radius_mm: a,
            minor_radius_mm: b,
        };
        let start = span.start;
        let end = start + span.sweep;
        let length = radii.integral(start, end);
        let (mut lo, mut hi) = (0., 1.);
        for _ in 0..46 {
            let t = (lo + hi) * 0.5;
            if radii.integral(start, start + span.sweep * t) < length * 0.5 {
                lo = t;
            } else {
                hi = t;
            }
        }
        let midpoint = start + span.sweep * (lo + hi) * 0.5;
        let theta = span.sweep.abs();
        let factor = if theta < 0.01 {
            theta.powi(3) * (1. / 6. - theta * theta / 120. + theta.powi(4) / 5040.)
        } else {
            theta - theta.sin()
        };
        (length, midpoint, 0.5 * a * b * factor)
    }
}

impl SketchNetwork {
    pub(super) fn ellipse_intrinsic(
        &self,
        basis: &mut Basis,
        families: &mut Families,
    ) -> Result<()> {
        let mut seen = HashSet::new();
        for (k, e) in self.ellipses().iter().enumerate() {
            if let Some(span) = e.span(self)? {
                for point in span.ends {
                    // Shared parent and child endpoints have the same conic
                    // equation after the explicit shape links are applied.
                    let root = families.root(k + 1);
                    if !seen.insert((root, point)) {
                        families
                            .shared
                            .push(json!({"root":root,"point":point,"ellipse":k+1}));
                        continue;
                    }
                    ensure!(
                        basis.insert(self.ellipse_rows(OnEllipse {
                            ellipse: root,
                            point
                        })?),
                        "Singular elliptical arc endpoint at point {point}"
                    );
                }
            }
        }
        Ok(())
    }
    // atan2(y/b², x/a²) + axis rotation is the direction of the normal.
    // The contact-distance derivative alone loses rank at a shared endpoint.
    pub(super) fn ellipse_normal(&self, i: usize, p: usize) -> Result<(P2, Row)> {
        let e = self.ellipse(i)?;
        let d = self.vector([e.center, p])?;
        let (a, b) = (e.major_radius_mm, e.minor_radius_mm);
        let (u, v) = (e.axis(true), e.axis(false));
        let (x, y) = (dot(d, u), dot(d, v));
        let (s, t) = (x / (a * a), y / (b * b));
        let m = s * s + t * t;
        let (kx, ky) = (-t / (m * a * a), s / (m * b * b));
        let mut row = self.pair([e.center, p], minus(scale(u, kx), scale(v, -ky)))?;
        let base = self.ellipse_base(i);
        row[base..base + 3].copy_from_slice(&[
            2. * s * t / (a * m),
            -2. * s * t / (b * m),
            1. + kx * y - ky * x,
        ]);
        Ok((unit(minus(scale(u, s), scale(v, -t)))?, row))
    }
    pub(super) fn tangent_ends(&self, [a, b]: [EndCurve; 2]) -> Result<round::Joint> {
        let control = matches!(a, EndCurve::ControlSpline { .. })
            || matches!(b, EndCurve::ControlSpline { .. });
        let arc_pair = matches!(
            (a, b),
            (
                EndCurve::Ellipse { .. },
                EndCurve::Arc { .. } | EndCurve::Ellipse { .. }
            ) | (EndCurve::Arc { .. }, EndCurve::Ellipse { .. })
        );
        ensure!(
            a != b && (control || arc_pair),
            "Choose two different curves including an open control spline, or two arcs including an elliptical arc"
        );
        let ends = |r| -> Result<[usize; 2]> {
            Ok(match r {
                EndCurve::Line { index: i } => self.line(i)?,
                EndCurve::ControlSpline { index: i } => {
                    let ids = self.open_controls(i)?;
                    [ids[0], ids[ids.len() - 1]]
                }
                EndCurve::Arc { index: i } => {
                    let a = index(self.arcs(), i)?;
                    [a.start, a.end]
                }
                EndCurve::Ellipse { index: i } => {
                    self.ellipse(i)?
                        .span(self)?
                        .context("Expected an elliptical arc")?
                        .ends
                }
            })
        };
        let other = ends(b)?;
        let mut common = ends(a)?.into_iter().filter(|p| other.contains(p));
        let p = common.next().context("Curves require a shared endpoint")?;
        ensure!(common.next().is_none(), "Ambiguous common endpoints");
        let normal = |r| -> Result<(P2, Row)> {
            match r {
                EndCurve::Line { index: i } => self.edge_normal(self.line(i)?),
                EndCurve::ControlSpline { index: i } => {
                    self.edge_normal(spline_spec::handle(self.open_controls(i)?, p))
                }
                EndCurve::Arc { index: i } => {
                    let pair = [index(self.arcs(), i)?.center, p];
                    Ok((unit(self.vector(pair)?)?, self.omega(pair)?))
                }
                EndCurve::Ellipse { index: i } => self.ellipse_normal(i, p),
            }
        };
        let (u, du) = normal(a)?;
        let (v, dv) = normal(b)?;
        ensure!(
            dot(rot(u), v).abs() <= 1e-8,
            "Curves are not tangent at the shared endpoint"
        );
        Ok(round::Joint {
            row: diff(du, dv),
            shared: Some(p),
            point: self.point(p)?,
            relation: if control {
                "control_spline"
            } else if dot(u, v) > 0. {
                "internal"
            } else {
                "external"
            },
        })
    }
}
