//! Spatial circles and arcs. Use three center coordinates, two local
//! normal perturbations and a radius. Endpoints remain ordinary shared points.
use super::*;
use std::f64::consts::TAU;

#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy, Debug)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum SpatialCurveSpec {
    Circle {
        center_mm: P3,
        normal: P3,
        radius_mm: f64,
    },
    /// Positive sweep about normal from start to end. Reverse normal for the complementary arc.
    Arc {
        center_mm: P3,
        normal: P3,
        start: usize,
        end: usize,
    },
}
#[derive(Clone, Copy)]
pub(super) struct Frame {
    pub center: P3,
    pub normal: P3,
    pub radius: f64,
    pub ends: Option<[usize; 2]>,
    pub sweep: f64,
    basis: [P3; 2],
    base: usize,
}
const ZERO: P3 = [0.; 3];
fn angle(n: P3, u: P3, v: P3) -> f64 {
    dot(n, cross(u, v)).atan2(dot(u, v)).rem_euclid(TAU)
}
pub(super) fn common(a: [usize; 2], b: [usize; 2]) -> Result<usize> {
    let mut it = a.into_iter().filter(|p| b.contains(p));
    let p = it.next().context("Tangency requires a shared endpoint")?;
    ensure!(
        it.next().is_none(),
        "Ambiguous tangency at two shared endpoints"
    );
    Ok(p)
}
impl Frame {
    // Gradient in the local coordinates of the supporting circle.
    fn row(self, net: &SpatialNetwork, center: P3, normal: P3, radius: f64) -> Row {
        let mut row = vec![0.; net.n()];
        row[self.base..self.base + 3].copy_from_slice(&center);
        row[self.base + 3] = dot(normal, self.basis[0]);
        row[self.base + 4] = dot(normal, self.basis[1]);
        row[self.base + 5] = radius;
        row
    }
    fn size(self, net: &SpatialNetwork) -> Row {
        self.row(net, ZERO, ZERO, 1.)
    }
    fn incident(self, net: &SpatialNetwork, point: usize) -> Result<Vec<Row>> {
        let d = sub(net.point(point)?, self.center);
        ensure!(
            dot(d, self.normal).abs() <= FIT && (length(d) - self.radius).abs() <= FIT,
            "Point must be on the circular curve in its plane"
        );
        let u = unit(d)?;
        if let Some([s, e]) = self.ends
            && point != s
            && point != e
        {
            let a = sub(net.point(s)?, self.center);
            ensure!(
                angle(self.normal, a, d) <= self.sweep + 1e-10,
                "Point outside arc sweep"
            );
        }
        // d(n.(p-c)) and d(|p-c|-r).
        Ok(vec![
            diff(
                net.row(&[(point, self.normal)]),
                self.row(net, self.normal, mul(d, -1.), 0.),
            ),
            diff(net.row(&[(point, u)]), self.row(net, u, ZERO, 1.)),
        ])
    }
    pub(super) fn tangent(self, net: &SpatialNetwork, p: usize) -> Result<P3> {
        unit(cross(self.normal, sub(net.point(p)?, self.center)))
    }
    // Project d(n x (p-c)/r) on a vector perpendicular to the unit tangent.
    // The dr term is parallel to the tangent and disappears in that projection.
    pub(super) fn tangent_row(self, net: &SpatialNetwork, p: usize, w: P3) -> Result<Row> {
        let u = unit(sub(net.point(p)?, self.center))?;
        let factor = mul(cross(w, self.normal), 1. / self.radius);
        Ok(diff(
            net.row(&[(p, factor)]),
            self.row(net, factor, cross(w, u), 0.),
        ))
    }
    fn fixed(self, net: &SpatialNetwork) -> Result<Vec<Row>> {
        let mut result = AXES.map(|w| self.row(net, w, ZERO, 0.)).to_vec();
        result.extend(self.basis.map(|w| self.row(net, ZERO, w, 0.)));
        result.push(self.size(net));
        if let Some(points) = self.ends {
            for p in points {
                result.push(net.row(&[(p, self.tangent(net, p)?)]));
            }
        }
        Ok(result)
    }
    pub(super) fn motion(self, v: &[f64]) -> Value {
        let d = &v[self.base..self.base + 6];
        let normal = cage::add(mul(self.basis[0], d[3]), mul(self.basis[1], d[4]));
        json!({"center_mm":d[..3],"normal":normal,"radius_mm":d[5]})
    }
    pub(super) fn mobility(
        self,
        net: &SpatialNetwork,
        basis: &Basis,
        example: &mut Option<Row>,
        id: usize,
    ) -> Value {
        let mut mobile = |r: Row| {
            // A world component exactly parallel to n has no first derivative.
            // Avoid normalizing roundoff in an identically zero projection.
            if norm(&r) < 1e-12 {
                return false;
            }
            let v = basis.remainder(r);
            let m = norm(&v);
            if m > RANK && example.is_none() {
                *example = Some(v.iter().map(|x| x / m).collect());
            }
            m > RANK
        };
        let center = AXES.map(|w| mobile(self.row(net, w, ZERO, 0.)));
        let normal = AXES.map(|w| mobile(self.row(net, ZERO, w, 0.)));
        let radius = mobile(self.size(net));
        json!({"curve":id,"center":center,"normal":normal,"radius":radius,"radius_mm":self.radius,
            "sweep_deg":self.sweep.to_degrees(),"length_mm":self.radius*self.sweep})
    }
}

impl SpatialNetwork {
    pub(super) fn curves(&self) -> &[SpatialCurveSpec] {
        self.curves.as_deref().unwrap_or_default()
    }
    pub(super) fn frame(&self, id: usize) -> Result<Frame> {
        let (center, normal, radius, ends) = match *index(self.curves(), id)? {
            SpatialCurveSpec::Circle {
                center_mm,
                normal,
                radius_mm,
            } => (center_mm, normal, radius_mm, None),
            SpatialCurveSpec::Arc {
                center_mm,
                normal,
                start,
                end,
            } => {
                ensure!(start != end, "Arc endpoints must differ");
                (
                    center_mm,
                    normal,
                    distance(center_mm, self.point(start)?),
                    Some([start, end]),
                )
            }
        };
        check::coord(center)?;
        check::vector(normal)?;
        positive(radius)?;
        let normal = unit(normal)?;
        let sweep = if let Some([a, b]) = ends {
            let u = sub(self.point(a)?, center);
            let v = sub(self.point(b)?, center);
            ensure!(
                dot(u, normal).abs() <= FIT
                    && dot(v, normal).abs() <= FIT
                    && (length(v) - radius).abs() <= FIT,
                "Arc endpoints must share the specified plane and radius"
            );
            let sweep = angle(normal, u, v);
            ensure!(sweep > 1e-12 && TAU - sweep > 1e-12, "Degenerate arc sweep");
            sweep
        } else {
            TAU
        };
        Ok(Frame {
            center,
            normal,
            radius,
            ends,
            sweep,
            basis: transverse(normal)?,
            base: 3 * self.points_mm.len() + 6 * (id - 1),
        })
    }
    pub(super) fn geometry_basis(&self, basis: &mut Basis) -> Result<Vec<Frame>> {
        let mut frames = Vec::new();
        for i in 1..=self.curves().len() {
            let f = self.frame(i).with_context(|| format!("Curve {i}"))?;
            if let Some(ends) = f.ends {
                for point in ends {
                    ensure!(
                        basis.insert(f.incident(self, point)?),
                        "Singular intrinsic arc equations"
                    );
                }
            }
            frames.push(f);
        }
        Ok(frames)
    }
    pub(super) fn tangent_arc(&self, curve: usize, controls: &[usize]) -> Result<Vec<Row>> {
        let f = self.frame(curve)?;
        let n = controls.len();
        let p = common(
            f.ends.context("Use an arc with a shared endpoint")?,
            [controls[0], controls[n - 1]],
        )?;
        let ends = super::splines::handle(controls, p);
        let d = self.delta(ends)?;
        let t = f.tangent(self, p)?;
        let v = unit(d)?;
        ensure!(
            length(cross(t, v)) <= 1e-8,
            "Endpoint direction is not tangent to arc"
        );
        transverse(t)?
            .into_iter()
            .map(|w| {
                Ok(diff(
                    self.vector_row(ends, mul(w, 1. / length(d))),
                    f.tangent_row(self, p, mul(w, dot(t, v)))?,
                ))
            })
            .collect()
    }
    pub(super) fn curve_rows(&self, rule: SpatialRule) -> Result<Vec<Row>> {
        Ok(match rule {
            GroundCurve { curve } => self.frame(curve)?.fixed(self)?,
            Radius { curve } => vec![self.frame(curve)?.size(self)],
            EqualRadius { curves: [a, b] } => {
                ensure!(a != b, "Repeated curve");
                let (u, v) = (self.frame(a)?, self.frame(b)?);
                ensure!((u.radius - v.radius).abs() <= FIT, "Unequal radii");
                vec![diff(u.size(self), v.size(self))]
            }
            OnCurve { point, curve } => {
                let f = self.frame(curve)?;
                ensure!(
                    !f.ends.is_some_and(|e| e.contains(&point)),
                    "Arc already contains its own endpoint"
                );
                f.incident(self, point)?
            }
            CurveXy { curve } | CurveXz { curve } | CurveYz { curve } => {
                let n = match rule {
                    CurveXy { .. } => AXES[2],
                    CurveXz { .. } => AXES[1],
                    _ => AXES[0],
                };
                let f = self.frame(curve)?;
                ensure!(
                    length(cross(f.normal, n)) <= 1e-8,
                    "Curve is not parallel to this plane"
                );
                f.basis.map(|w| f.row(self, ZERO, w, 0.)).to_vec()
            }
            Tangent { line, curve } => self.tangent_arc(curve, &self.ends(line)?)?,
            TangentArcs { curves: [a, b] } => {
                let (u, v) = (self.frame(a)?, self.frame(b)?);
                let p = common(
                    u.ends.context("First curve must be an arc")?,
                    v.ends.context("Second curve must be an arc")?,
                )?;
                let (t, r) = (u.tangent(self, p)?, v.tangent(self, p)?);
                ensure!(length(cross(t, r)) <= 1e-8, "Arcs are not tangent");
                transverse(t)?
                    .into_iter()
                    .map(|w| {
                        Ok(diff(
                            u.tangent_row(self, p, w)?,
                            v.tangent_row(self, p, mul(w, dot(t, r)))?,
                        ))
                    })
                    .collect::<Result<Vec<_>>>()?
            }
            _ => bail!("Unexpected circular constraint"),
        })
    }
}
