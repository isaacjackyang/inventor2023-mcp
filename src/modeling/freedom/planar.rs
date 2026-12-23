//! Planar dimension measurements and differential constraints. Rays point
//! along the indexed line unless reversed. Three-point angles use the middle
//! vertex and the rays from it to the first and last points.
use super::*;

#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum DimensionStrategy {
    #[default]
    Cartesian,
    Angular,
}

fn cross2(a: P2, b: P2) -> f64 {
    dot(rot(a), b)
}
fn add2(a: P2, b: P2) -> P2 {
    [a[0] + b[0], a[1] + b[1]]
}

pub(super) struct Sector {
    vertex: P2,
    rays: [P2; 2],
}
impl Sector {
    fn directed(&self, reverse: Option<[bool; 2]>) -> [P2; 2] {
        let reverse = reverse.unwrap_or_default();
        std::array::from_fn(|i| {
            if reverse[i] {
                scale(self.rays[i], -1.)
            } else {
                self.rays[i]
            }
        })
    }
    fn degrees(&self, reverse: Option<[bool; 2]>) -> f64 {
        let [u, v] = self.directed(reverse);
        cross2(u, v).abs().atan2(dot(u, v)).to_degrees()
    }
    fn text(&self, reverse: Option<[bool; 2]>, distance: f64) -> Result<P2> {
        let [u, v] = self.directed(reverse);
        let p = add2(self.vertex, scale(unit(add2(u, v))?, distance));
        check::coord(p)?;
        Ok(p)
    }
    // Inventor can move the label outside a narrow angular sector to fit
    // the text. Use the measured included angle to distinguish supplements.
    pub(super) fn handle_quadrant(&self, text: P2, measured: f64) -> Result<[bool; 2]> {
        let mut hint = self.quadrant(text).unwrap_or_default();
        if (self.degrees(Some(hint)) - measured).abs() > 1e-5 {
            hint[1] = !hint[1];
        }
        ensure!(
            (self.degrees(Some(hint)) - measured).abs() <= 1e-5,
            "Handle dimension disagrees with the measured axis directions"
        );
        Ok(hint)
    }
    pub(super) fn quadrant(&self, text: P2) -> Result<[bool; 2]> {
        let d = unit(minus(text, self.vertex))?;
        let [u, v] = self.rays;
        let det = cross2(u, v);
        let a = cross2(d, v) / det;
        let b = cross2(u, d) / det;
        ensure!(
            a.abs() > RANK && b.abs() > RANK,
            "Dimension text lies on an angle boundary"
        );
        Ok([a < 0., b < 0.])
    }
}

impl SketchNetwork {
    fn arms(&self, rule: SketchRule) -> Result<[[usize; 2]; 2]> {
        Ok(match rule {
            Angle { lines: [a, b], .. } => [self.line(a)?, self.line(b)?],
            ThreePointAngle {
                points: [a, v, b], ..
            } => [[v, a], [v, b]],
            _ => bail!("Expected angular dimension"),
        })
    }
    pub(super) fn sector(&self, rule: SketchRule) -> Result<Sector> {
        let ray =
            |pair: [usize; 2]| -> Result<(usize, P2)> { Ok((pair[0], unit(self.vector(pair)?)?)) };
        let [(a, u), (b, v)] = if let FitHandleAngle { axes, .. } = rule {
            ensure!(
                axes[0] != axes[1] && axes.iter().any(|a| matches!(a, FitAxis::Handle { .. })),
                "Use two distinct axes including an active fit handle"
            );
            let arm = |axis| match axis {
                FitAxis::Handle { spline, point } => self.handles().planar_ray(spline, point),
                FitAxis::Line { line } => ray(self.line(line)?),
            };
            [arm(axes[0])?, arm(axes[1])?]
        } else {
            let [a, b] = self.arms(rule)?;
            [ray(a)?, ray(b)?]
        };
        let det = cross2(u, v);
        ensure!(
            det.abs() > 1e-6,
            "Angle is parallel or too close to 0 or 180 degrees"
        );
        let t = cross2(self.vector([a, b])?, v) / det;
        let vertex = add2(self.point(a)?, scale(u, t));
        check::coord(vertex).context("Angle vertex outside the sketch range")?;
        Ok(Sector {
            vertex,
            rays: [u, v],
        })
    }
    pub(super) fn angle_row(&self, rule: SketchRule) -> Result<Row> {
        self.sector(rule)?;
        if let FitHandleAngle { axes, .. } = rule {
            let rotation = |axis| match axis {
                FitAxis::Line { line } => self.omega(self.line(line)?),
                FitAxis::Handle { spline, point } => self.handles().rotation(spline, point),
            };
            return Ok(diff(rotation(axes[0])?, rotation(axes[1])?));
        }
        let [a, b] = self.arms(rule)?;
        Ok(diff(self.omega(a)?, self.omega(b)?))
    }
    // Signed perpendicular distance to a moving line. Its angle and origin
    // both contribute to the derivative, including for a projected foot beyond an endpoint.
    pub(super) fn offset(&self, line: usize, p: usize) -> Result<(f64, Row)> {
        let [a, b] = self.line(line)?;
        let v = self.vector([a, b])?;
        let normal = rot(unit(v)?);
        let rel = self.vector([a, p])?;
        let t = dot(v, rel) / dot(v, v);
        Ok((
            dot(rel, normal),
            self.gradient(&[
                (a, scale(normal, t - 1.)),
                (b, scale(normal, -t)),
                (p, normal),
            ])?,
        ))
    }
    pub(super) fn offset_point(&self, rule: SketchRule) -> Result<(usize, usize, bool)> {
        let (line, point, dia) = match rule {
            PointOffset {
                point,
                line,
                linear_diameter,
            } => (line, point, linear_diameter),
            LineOffset {
                lines: [first, second],
                linear_diameter,
            } => (first, self.line(second)?[0], linear_diameter),
            _ => bail!("Expected an offset"),
        };
        Ok((line, point, dia.unwrap_or(false)))
    }
    pub(super) fn mirror_pair(&self, axis: usize, [p, q]: [usize; 2]) -> Result<Vec<Row>> {
        let line = self.line(axis)?;
        let (a, first) = self.offset(axis, p)?;
        if p == q {
            ensure!(a.abs() <= FIT, "Shared point must lie on the symmetry axis");
            return Ok(if line.contains(&p) {
                vec![]
            } else {
                vec![first]
            });
        }
        let (b, second) = self.offset(axis, q)?;
        let v = self.vector(line)?;
        let u = unit(v)?;
        let d = self.vector([p, q])?;
        ensure!(
            (a + b).abs() <= FIT && dot(d, u).abs() <= FIT,
            "Expected reflected points {p} and {q} across axis {axis}"
        );
        // Midpoint on the axis, and point-to-point vector normal to the moving axis.
        let mid = first
            .into_iter()
            .zip(second)
            .map(|(x, y)| (x + y) * 0.5)
            .collect();
        let direction = self.pair([p, q], u)?;
        let angular = self.pair(line, scale(rot(u), dot(d, rot(u)) / len(v)))?;
        Ok(vec![
            mid,
            direction
                .into_iter()
                .zip(angular)
                .map(|(x, y)| x + y)
                .collect(),
        ])
    }
    pub(super) fn symmetry_rows(&self, rule: SketchRule) -> Result<Vec<Row>> {
        match rule {
            SymmetricPoints { points, axis } => {
                ensure!(points[0] != points[1], "Use two distinct points");
                self.mirror_pair(axis, points)
            }
            SymmetricCircles {
                circles: [a, b],
                axis,
            } => {
                ensure!(a != b, "Use two distinct circles");
                let mut rows =
                    self.mirror_pair(axis, [self.circle(a)?.center, self.circle(b)?.center])?;
                rows.extend(self.rows(EqualRadius { circles: [a, b] })?);
                Ok(rows)
            }
            SymmetricLines {
                lines: [a, b],
                axis,
            } => {
                ensure!(
                    a != b && a != axis && b != axis,
                    "Use two distinct lines and a separate symmetry axis"
                );
                let [p, q] = self.line(a)?;
                let [r, s] = self.line(b)?;
                let check = |i, j| -> Result<_> {
                    let mut rows = self.mirror_pair(axis, [p, i])?;
                    rows.extend(self.mirror_pair(axis, [q, j])?);
                    Ok(rows)
                };
                check(r, s).or_else(|_| check(s, r))
            }
            _ => bail!("Expected symmetry"),
        }
    }
    pub(super) fn dimension_value(&self, rule: SketchRule) -> Result<(f64, &'static str)> {
        let value = match rule {
            Angle { reverse, .. }
            | ThreePointAngle { reverse, .. }
            | FitHandleAngle { reverse, .. } => {
                return Ok((self.sector(rule)?.degrees(reverse), "deg"));
            }
            Distance { points } => len(self.vector(points)?),
            DistanceX { points } => self.vector(points)?[0].abs(),
            DistanceY { points } => self.vector(points)?[1].abs(),
            EllipseRadius { ellipse, major } | LinkedEllipseRadius { ellipse, major, .. } => {
                self.ellipse(ellipse)?.radius(major)
            }
            EllipseAngle { ellipse } => return Ok((self.ellipse(ellipse)?.rotation(), "deg")),
            Radius { circle } => self.circle(circle)?.radius_mm,
            Diameter { circle } => 2. * self.circle(circle)?.radius_mm,
            ArcLength { arc } => self.arc(arc)?.length(),
            ArcRadius { arc } | ArcDiameter { arc } => {
                let a = index(self.arcs(), arc)?;
                let r = len(self.vector([a.center, a.start])?);
                if matches!(rule, ArcDiameter { .. }) {
                    2. * r
                } else {
                    r
                }
            }
            PointOffset { .. } | LineOffset { .. } => {
                let (l, p, dia) = self.offset_point(rule)?;
                self.offset(l, p)?.0.abs() * if dia { 2. } else { 1. }
            }
            _ => bail!("Expected a driving dimension"),
        };
        Ok((value, "mm"))
    }
    pub(super) fn dimension_label(&self, rule: SketchRule, offset: f64) -> Result<P2> {
        match rule {
            Angle { reverse, .. }
            | ThreePointAngle { reverse, .. }
            | FitHandleAngle { reverse, .. } => self.sector(rule)?.text(reverse, offset + 5.),
            PointOffset { .. } | LineOffset { .. } => {
                let (line, point, dia) = self.offset_point(rule)?;
                let v = unit(self.vector(self.line(line)?)?)?;
                let d = self.offset(line, point)?.0;
                let mid = minus(
                    self.point(point)?,
                    scale(rot(v), if dia { d } else { d * 0.5 }),
                );
                let text = add2(mid, scale(v, offset));
                check::coord(text)?;
                Ok(text)
            }
            _ => bail!("Expected angular or offset dimension"),
        }
    }
    pub(super) fn dimension_report(&self, rules: &[SketchRule], base: usize) -> Result<Vec<Value>> {
        let mut result = vec![];
        for (i, &r) in rules.iter().enumerate().filter(|(_, r)| r.dimension()) {
            if matches!(r, FitHandleLength { .. }) {
                result.push(json!({"constraint":base+i+1,"rule":r,"value":null,"unit":"mm","measurement":"native_endpoints"}));
                continue;
            }
            let (value, unit) = self.dimension_value(r)?;
            result.push(json!({"constraint":base+i+1,"rule":r,"value":value,"unit":unit}));
        }
        Ok(result)
    }
    pub(super) fn angular_candidates(&self) -> Result<Vec<SketchRule>> {
        let mut candidates = vec![];
        let mut spokes = vec![vec![]; self.points_mm.len()];
        for (i, &[p, q]) in self.lines().iter().enumerate() {
            spokes[p - 1].push((i + 1, false));
            spokes[q - 1].push((i + 1, true));
        }
        // Use rays pointing away from the shared vertex, independent of drawing order.
        for group in spokes {
            let Some(&(first, flip)) = group.first() else {
                continue;
            };
            for &(second, rev) in &group[1..] {
                let rule = Angle {
                    lines: [first, second],
                    reverse: Some([flip, rev]),
                };
                if self.sector(rule).is_ok() {
                    candidates.push(rule);
                }
            }
        }
        Ok(candidates)
    }
}

#[cfg(test)]
mod handle_tests {
    use super::*;

    #[test]
    fn handle_label_outside_the_wedge_does_not_select_the_supplement() -> Result<()> {
        let (sin, cos) = 10f64.to_radians().sin_cos();
        let sector = Sector {
            vertex: [20. - 8. * cos / sin, 0.],
            rays: [[1., 0.], [cos, sin]],
        };
        let moved = [-19.1586065988, -7.8368003915];
        let text = sector.quadrant(moved)?;
        assert!((sector.degrees(Some(text)) - 170.).abs() < 1e-8);
        let chosen = sector.handle_quadrant(moved, 10.)?;
        assert!((sector.degrees(Some(chosen)) - 10.).abs() < 1e-8);
        assert_eq!(sector.handle_quadrant(moved, 170.)?, text);
        assert!(sector.handle_quadrant(moved, 43.).is_err());
        Ok(())
    }
}
