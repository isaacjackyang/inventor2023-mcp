//! Round-curve incidence and tangent joints on a planar sketch.
//! A shared endpoint is a positional identity. At that point the derivative
//! of the usual distance-equals-radius equation vanishes. Constrain relative
//! angular velocity instead so that the tangent joint retains its rank.
use super::*;
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum RoundRef {
    Circle { index: usize },
    Arc { index: usize },
}
pub(super) struct Round {
    pub center: usize,
    pub radius: f64,
    dr: Row,
    ends: Option<[usize; 2]>,
    angle: f64,
    pub sweep: f64,
}
impl Round {
    pub fn length(&self) -> f64 {
        self.radius * self.sweep.abs()
    }
    pub fn mid(&self, net: &SketchNetwork, extra: f64) -> Result<P2> {
        let (s, c) = (self.angle + self.sweep / 2.).sin_cos();
        Ok(minus(
            net.point(self.center)?,
            scale([c, s], -self.radius - extra),
        ))
    }
    pub(super) fn contains(&self, net: &SketchNetwork, point: P2) -> Result<()> {
        let v = minus(point, net.point(self.center)?);
        ensure!(
            (len(v) - self.radius).abs() <= FIT,
            "Contact does not lie on the supporting circle"
        );
        if let Some([a, b]) = self.ends {
            let distance = ((v[1].atan2(v[0]) - self.angle) * self.sweep.signum()).rem_euclid(TAU);
            ensure!(
                distance <= self.sweep.abs()
                    || len(minus(net.point(a)?, point)) <= FIT
                    || len(minus(net.point(b)?, point)) <= FIT,
                "Contact outside the selected arc sweep"
            );
        }
        Ok(())
    }
    fn shared(&self, other: Option<[usize; 2]>) -> Option<usize> {
        let ends = other?;
        self.ends?.into_iter().find(|p| ends.contains(p))
    }
}
pub(super) struct Joint {
    pub point: P2,
    pub relation: &'static str,
    pub shared: Option<usize>,
    pub row: Row,
}

impl SketchNetwork {
    pub(super) fn round(&self, r: RoundRef) -> Result<Round> {
        Ok(match r {
            RoundRef::Circle { index: i } => {
                let c = self.circle(i)?;
                Round {
                    center: c.center,
                    radius: c.radius_mm,
                    dr: self.radius(i)?,
                    ends: None,
                    angle: 0.,
                    sweep: TAU,
                }
            }
            RoundRef::Arc { index: i } => {
                let a = index(self.arcs(), i)?;
                let v = self.vector([a.center, a.start])?;
                let w = self.vector([a.center, a.end])?;
                let angle = v[1].atan2(v[0]);
                let sign = if a.counterclockwise.unwrap_or(true) {
                    1.
                } else {
                    -1.
                };
                let sweep = sign * ((w[1].atan2(w[0]) - angle) * sign).rem_euclid(TAU);
                ensure!(
                    len(v) > FIT && sweep.abs() > 0. && sweep.abs() < TAU,
                    "Degenerate arc"
                );
                Round {
                    center: a.center,
                    radius: len(v),
                    dr: self.length([a.center, a.start])?,
                    ends: Some([a.start, a.end]),
                    angle,
                    sweep,
                }
            }
        })
    }
    pub(super) fn arc(&self, i: usize) -> Result<Round> {
        self.round(RoundRef::Arc { index: i })
    }
    pub(super) fn omega(&self, pair: [usize; 2]) -> Result<Row> {
        let v = self.vector(pair)?;
        self.pair(pair, scale(rot(unit(v)?), 1. / len(v)))
    }
    pub(super) fn arc_length_row(&self, i: usize) -> Result<Row> {
        let a = self.arc(i)?;
        let [s, e] = a.ends.context("Missing arc endpoints")?;
        let angular = diff(self.omega([a.center, e])?, self.omega([a.center, s])?);
        Ok(angular
            .into_iter()
            .zip(&a.dr)
            .map(|(w, r)| r * a.sweep.abs() + a.radius * a.sweep.signum() * w)
            .collect())
    }
    pub(super) fn arc_incidence(&self, i: usize, p: usize, midpoint: bool) -> Result<Vec<Row>> {
        let a = self.arc(i)?;
        let point = self.point(p)?;
        a.contains(self, point)?;
        let mut rows = vec![diff(self.length([a.center, p])?, a.dr.clone())];
        if midpoint {
            ensure!(
                len(minus(a.mid(self, 0.)?, point)) <= FIT,
                "Expected the midpoint along the selected arc"
            );
            let [s, e] = a.ends.context("Missing arc endpoints")?;
            let first = self.omega([a.center, s])?;
            let last = self.omega([a.center, e])?;
            let mean = first
                .into_iter()
                .zip(last)
                .map(|(x, y)| 0.5 * (x + y))
                .collect();
            rows.push(diff(self.omega([a.center, p])?, mean));
        }
        Ok(rows)
    }
    pub(super) fn equal_round(&self, [first, second]: [RoundRef; 2]) -> Result<Row> {
        ensure!(first != second, "Select two distinct curves");
        let (a, b) = (self.round(first)?, self.round(second)?);
        ensure!(
            (a.radius - b.radius).abs() <= FIT,
            "Circle or arc radii differ"
        );
        Ok(diff(a.dr, b.dr))
    }
    fn line_contact(&self, line: usize, a: Round) -> Result<Joint> {
        let points = self.line(line)?;
        let direction = unit(self.vector(points)?)?;
        let (signed, g) = self.offset(line, a.center)?;
        ensure!(
            (signed.abs() - a.radius).abs() <= FIT,
            "Line is not tangent to this curve"
        );
        let point = minus(self.point(a.center)?, scale(rot(direction), signed));
        a.contains(self, point)?;
        let shared = a.shared(Some(points));
        let row = if let Some(p) = shared {
            ensure!(
                len(minus(self.point(p)?, point)) <= FIT,
                "Shared endpoint must be the tangent point"
            );
            diff(self.omega(points)?, self.omega([a.center, p])?)
        } else {
            diff(g, a.dr.into_iter().map(|x| x * signed.signum()).collect())
        };
        Ok(Joint {
            row,
            point,
            relation: "line",
            shared,
        })
    }
    fn pair_contact(&self, [first, second]: [RoundRef; 2]) -> Result<Joint> {
        ensure!(first != second, "Select two distinct curves");
        let (a, b) = (self.round(first)?, self.round(second)?);
        let centers = [a.center, b.center];
        let delta = self.vector(centers)?;
        let direction = unit(delta).context("Concentric curves have no isolated tangent point")?;
        let d = len(delta);
        let outer = (d - a.radius - b.radius).abs() <= FIT;
        let sign = if outer {
            1.
        } else {
            ensure!(
                (d - (a.radius - b.radius).abs()).abs() <= FIT,
                "Curves are neither internally nor externally tangent"
            );
            (a.radius - b.radius).signum()
        };
        let point = minus(self.point(a.center)?, scale(direction, -sign * a.radius));
        a.contains(self, point)?;
        b.contains(self, point)?;
        let shared = a.shared(b.ends);
        let row = if let Some(p) = shared {
            ensure!(
                len(minus(self.point(p)?, point)) <= FIT,
                "Shared endpoint must be the tangent point"
            );
            diff(self.omega([a.center, p])?, self.omega([b.center, p])?)
        } else {
            let dr =
                a.dr.into_iter()
                    .zip(b.dr)
                    .map(|(x, y)| if outer { x + y } else { sign * (x - y) })
                    .collect();
            diff(self.length(centers)?, dr)
        };
        Ok(Joint {
            point,
            row,
            relation: if outer { "external" } else { "internal" },
            shared,
        })
    }
    pub(super) fn joint(&self, rule: SketchRule) -> Result<Joint> {
        match rule {
            TangentConics { curves } => self.conic_joint(curves),
            TangentEnds { curves } => self.tangent_ends(curves),
            TangentEllipse { line, ellipse } => self.ellipse_joint(line, ellipse),
            Tangent { line, circle } => {
                self.line_contact(line, self.round(RoundRef::Circle { index: circle })?)
            }
            TangentArc { line, arc } => self.line_contact(line, self.arc(arc)?),
            TangentCurves { curves } => self.pair_contact(curves),
            _ => bail!("Expected tangency"),
        }
    }
    pub(super) fn round_report(&self, report: &mut Value) -> Result<()> {
        let mut contacts = vec![];
        for (i, &r) in self.rules().iter().enumerate() {
            if matches!(
                r,
                TangentEnds { .. }
                    | TangentConics { .. }
                    | TangentEllipse { .. }
                    | Tangent { .. }
                    | TangentArc { .. }
                    | TangentCurves { .. }
            ) {
                let joint = self.joint(r)?;
                contacts.push(json!({"constraint":i+1,"relation":joint.relation,"point_mm":joint.point,"shared_point":joint.shared}));
            }
        }
        let mut arcs = vec![];
        for i in 1..=self.arcs().len() {
            let arc = self.arc(i)?;
            arcs.push(json!({"arc":i,"sweep_deg":arc.sweep.to_degrees(),"radius_mm":arc.radius,"length_mm":arc.length(),"midpoint_mm":arc.mid(self,0.)?}));
        }
        report["contacts"] = json!(contacts);
        report["arc_geometry"] = json!(arcs);
        Ok(())
    }
}
