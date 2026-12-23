//! A spatial ellipse has 3 translations, 3 infinitesimal rotations and 2 radii.
//! Orientations are differentiated by world angular velocity, avoiding Euler singularities.
use super::super::{EllipseTrim, elliptical_arc::Span};
use super::*;
use cage::add;
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SpatialEllipse {
    pub center_mm: P3,
    pub normal: P3,
    /// Direction of the major axis in the ellipse plane.
    pub major_axis: P3,
    pub major_radius_mm: f64,
    pub minor_radius_mm: f64,
    /// Optional one-based endpoints. Positive sweep about normal by default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub arc: Option<EllipseTrim>,
    /// Keep an associative reference to a dimensioned planar sketch. The 3D solver treats the source as fixed.
    #[serde(default)]
    pub linked: bool,
    #[serde(default)]
    pub construction: bool,
}
const ZERO: P3 = [0.; 3];
#[derive(Clone, Copy)]
pub(super) struct Ellipse {
    pub c: P3,
    pub u: P3,
    pub v: P3,
    pub n: P3,
    pub a: f64,
    pub b: f64,
    arc: Option<EllipseTrim>,
    base: usize,
}
impl SpatialEllipse {
    pub(super) fn frame(self, base: usize) -> Result<Ellipse> {
        check::coord(self.center_mm)?;
        check::vector(self.normal)?;
        check::vector(self.major_axis)?;
        let n = unit(self.normal)?;
        let axis = unit(self.major_axis)?;
        ensure!(
            dot(axis, n).abs() <= 1e-9,
            "Major axis must lie in the ellipse plane"
        );
        let v = unit(cross(n, axis))?;
        let u = cross(v, n);
        let (a, b) = (self.major_radius_mm, self.minor_radius_mm);
        positive(a)?;
        positive(b)?;
        ensure!(
            a - b > FIT,
            "Expected major radius > minor radius. Use a circle for equal radii"
        );
        Ok(Ellipse {
            c: self.center_mm,
            u,
            v,
            n,
            a,
            b,
            arc: self.arc,
            base,
        })
    }
}
impl Ellipse {
    pub(super) fn same(self, g: Self, tol: f64) -> bool {
        distance(self.c, g.c) <= tol
            && length(cross(self.u, g.u)) <= 1e-8
            && length(cross(self.n, g.n)) <= 1e-8
            && (self.a - g.a).abs() <= tol
            && (self.b - g.b).abs() <= tol
    }
    fn row(self, net: &SpatialNetwork, dc: P3, dw: P3, da: f64, db: f64) -> Row {
        let mut r = vec![0.; net.n()];
        let k = self.base;
        r[k..k + 3].copy_from_slice(&dc);
        r[k + 3..k + 6].copy_from_slice(&dw);
        r[k + 6] = da;
        r[k + 7] = db;
        r
    }
    fn fixed(self, net: &SpatialNetwork) -> Result<Vec<Row>> {
        let mut rows: Vec<Row> = (0..8)
            .map(|j| {
                let mut r = vec![0.; net.n()];
                r[self.base + j] = 1.;
                r
            })
            .collect();
        if let Some(ends) = self.ends() {
            for p in ends {
                rows.push(net.row(&[(p, unit(self.direction(net, p)?)?)]));
            }
        }
        Ok(rows)
    }
    fn plane(self, net: &SpatialNetwork, p: usize) -> Result<Row> {
        let d = sub(net.point(p)?, self.c);
        ensure!(
            dot(d, self.n).abs() <= FIT,
            "Point lies outside the ellipse plane"
        );
        Ok(diff(
            net.row(&[(p, self.n)]),
            self.row(net, self.n, cross(d, self.n), 0., 0.),
        ))
    }
    fn local(self, d: P3) -> P2 {
        [dot(self.u, d) / self.a, dot(self.v, d) / self.b]
    }
    // Differentiate an implicit function in the unit-circle frame. The
    // supporting points can be an endpoint or a weighted point on a moving line.
    fn residual(self, net: &SpatialNetwork, d: P3, w: P2, weights: &[(usize, f64)]) -> Row {
        let g = add(mul(self.u, w[0] / self.a), mul(self.v, w[1] / self.b));
        let [x, y] = self.local(d);
        let terms = weights
            .iter()
            .map(|&(i, k)| (i, mul(g, k)))
            .collect::<Vec<_>>();
        diff(
            net.row(&terms),
            self.row(net, g, cross(d, g), w[0] * x / self.a, w[1] * y / self.b),
        )
    }
    fn incident(self, net: &SpatialNetwork, p: usize) -> Result<Vec<Row>> {
        let plane = self.plane(net, p)?;
        let d = sub(net.point(p)?, self.c);
        let w = self.local(d);
        ensure!(
            (w[0].hypot(w[1]) - 1.).abs() * self.a <= FIT,
            "Point is not on ellipse"
        );
        Ok(vec![plane, self.residual(net, d, w, &[(p, 1.)])])
    }
    pub(super) fn tangent(self, net: &SpatialNetwork, line: usize) -> Result<(Vec<Row>, P3, f64)> {
        let [p, q] = net.ends(line)?;
        if let Some(ends) = self.ends()
            && (ends.contains(&p) || ends.contains(&q))
        {
            let point = curves::common(ends, [p, q])?;
            return Ok((
                self.handle_rows(net, point, [p, q])?,
                net.point(point)?,
                if point == p { 0. } else { 1. },
            ));
        }
        let mut rows = vec![self.plane(net, p)?, self.plane(net, q)?];
        let d = sub(net.point(p)?, self.c);
        let delta = net.delta([p, q])?;
        let [x, y] = self.local(d);
        let [dx, dy] = self.local(delta);
        let len = dx.hypot(dy);
        ensure!(len > 1e-14, "Tangent line is too short");
        let t = -(dx * x + dy * y) / (len * len);
        let w = [-dy / len, dx / len];
        let h = w[0] * x + w[1] * y;
        ensure!(
            (h.abs() - 1.).abs() * self.a <= FIT,
            "Line is not tangent to ellipse"
        );
        let radial = add(d, mul(delta, t));
        self.check_trim(net, add(self.c, radial))?;
        rows.push(self.residual(net, radial, w, &[(p, 1. - t), (q, t)]));
        Ok((rows, add(self.c, radial), t))
    }
    pub(super) fn motion(self, v: &[f64]) -> Value {
        let z = &v[self.base..self.base + 8];
        let w = [z[3], z[4], z[5]];
        json!({"center_mm":z[..3],"angular_rad":w,"normal":cross(w,self.n),"major_axis":cross(w,self.u),
        "major_radius_mm":z[6],"minor_radius_mm":z[7]})
    }
    pub(super) fn mobility(
        self,
        net: &SpatialNetwork,
        basis: &Basis,
        example: &mut Option<Row>,
        id: usize,
    ) -> Value {
        let mut free = |r: Row| {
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
        let center = AXES.map(|k| free(self.row(net, k, ZERO, 0., 0.)));
        let normal = AXES.map(|k| free(self.row(net, ZERO, cross(self.n, k), 0., 0.)));
        let major_axis = AXES.map(|k| free(self.row(net, ZERO, cross(self.u, k), 0., 0.)));
        let major = free(self.row(net, ZERO, ZERO, 1., 0.));
        let minor = free(self.row(net, ZERO, ZERO, 0., 1.));
        let ends = |v, r| [sub(self.c, mul(v, r)), add(self.c, mul(v, r))];
        let mut data = json!({"ellipse":id,"center":center,"normal":normal,"major_axis":major_axis,
            "major_radius":major,"minor_radius":minor,"area_mm2":std::f64::consts::PI*self.a*self.b,
            "major_endpoints_mm":ends(self.u,self.a),"minor_endpoints_mm":ends(self.v,self.b),
            "foci_mm":ends(self.u,((self.a-self.b)*(self.a+self.b)).sqrt())});
        if self.arc.is_some() {
            data["support_area_mm2"] = data.as_object_mut().unwrap().remove("area_mm2").unwrap();
        }
        data
    }
}
impl SpatialNetwork {
    pub(super) fn ellipses(&self) -> &[SpatialEllipse] {
        self.ellipses.as_deref().unwrap_or_default()
    }
    pub(super) fn ellipse(&self, i: usize) -> Result<Ellipse> {
        index(self.ellipses(), i)?
            .frame(3 * self.points_mm.len() + 6 * self.curves().len() + 8 * (i - 1))
    }
    pub(super) fn ellipse_basis(&self, basis: &mut Basis) -> Result<Vec<Ellipse>> {
        let mut frames = vec![];
        for (j, e) in self.ellipses().iter().enumerate() {
            let f = self
                .ellipse(j + 1)
                .with_context(|| format!("Ellipse {}", j + 1))?;
            if let Some(ends) = f.ends() {
                for p in ends {
                    for r in f.incident(self, p)? {
                        basis.insert(vec![r]);
                    }
                }
            }
            let span = f.span(self)?;
            for &g in &frames {
                if f.same(g, FIT) {
                    let (Some(s), Some(t)) = (span, f.in_frame(self, g)?) else {
                        bail!("Duplicate spatial ellipse")
                    };
                    ensure!(!s.overlaps(t), "Overlapping spatial elliptical arcs");
                }
            }
            if e.linked {
                for row in f.fixed(self)? {
                    basis.insert(vec![row]);
                }
            }
            frames.push(f);
        }
        Ok(frames)
    }
    pub(super) fn check_linked_ends(&self) -> Result<()> {
        let mut linked = HashSet::new();
        for e in self.ellipses() {
            if e.linked
                && let Some(a) = e.arc
            {
                for p in [a.start, a.end] {
                    ensure!(
                        linked.insert(p),
                        "Two independent linked sources cannot drive point {p}. Unlink at least one arc"
                    );
                }
            }
        }
        Ok(())
    }
    pub(super) fn ellipse_rows(&self, rule: SpatialRule) -> Result<Vec<Row>> {
        Ok(match rule {
            GroundEllipse { ellipse } => self.ellipse(ellipse)?.fixed(self)?,
            EllipseXy { ellipse } | EllipseXz { ellipse } | EllipseYz { ellipse } => {
                let f = self.ellipse(ellipse)?;
                let k = if matches!(rule, EllipseXy { .. }) {
                    2
                } else if matches!(rule, EllipseXz { .. }) {
                    1
                } else {
                    0
                };
                ensure!(
                    length(cross(f.n, AXES[k])) <= 1e-8,
                    "Ellipse is not parallel to the requested plane"
                );
                vec![
                    f.row(self, ZERO, f.u, 0., 0.),
                    f.row(self, ZERO, f.v, 0., 0.),
                ]
            }
            OnEllipse { point, ellipse } => {
                let f = self.ellipse(ellipse)?;
                ensure!(
                    !f.ends().is_some_and(|ends| ends.contains(&point)),
                    "Arc already contains its own endpoint"
                );
                let rows = f.incident(self, point)?;
                f.check_trim(self, self.point(point)?)?;
                rows
            }
            TangentEllipses { ellipses: [a, b] } => {
                let (f, g) = (self.ellipse(a)?, self.ellipse(b)?);
                let p = curves::common(
                    f.ends().context("Expected first elliptical arc")?,
                    g.ends().context("Expected second elliptical arc")?,
                )?;
                f.joint_rows(self, p, unit(g.direction(self, p)?)?, |w| {
                    g.tangent_row(self, p, w)
                })?
            }
            TangentEllipseArc { ellipse, curve } => {
                let f = self.ellipse(ellipse)?;
                let g = self.frame(curve)?;
                let p = curves::common(
                    f.ends().context("Expected elliptical arc")?,
                    g.ends.context("Expected circular arc")?,
                )?;
                f.joint_rows(self, p, g.tangent(self, p)?, |w| g.tangent_row(self, p, w))?
            }
            TangentEllipseSpline { ellipse, spline } => {
                let f = self.ellipse(ellipse)?;
                let ids = self.open_controls(spline)?;
                let p = curves::common(
                    f.ends().context("Expected elliptical arc")?,
                    [ids[0], ids[ids.len() - 1]],
                )?;
                f.handle_rows(self, p, splines::handle(ids, p))?
            }
            TangentEllipse { line, ellipse } => self.ellipse(ellipse)?.tangent(self, line)?.0,
            _ => bail!("Expected spatial ellipse rule"),
        })
    }
    pub(super) fn ellipse_contacts(&self) -> Result<Vec<Value>> {
        let mut out = vec![];
        for (i, &rule) in self.rules().iter().enumerate() {
            if let TangentEllipses { ellipses: [a, b] } = rule {
                let (f, g) = (self.ellipse(a)?, self.ellipse(b)?);
                let p = curves::common(
                    f.ends().context("Expected first elliptical arc")?,
                    g.ends().context("Expected second elliptical arc")?,
                )?;
                out.push(json!({"constraint":i+1,"ellipses":[a,b],"shared_point":p,"point_mm":self.point(p)?}));
            }
            if let TangentEllipse { ellipse, line } = rule {
                let (_, point, t) = self.ellipse(ellipse)?.tangent(self, line)?;
                out.push(json!({"constraint":i+1,"line":line,"ellipse":ellipse,"point_mm":point,"line_fraction":t,
                    "on_segment":(-1e-9..=1.+1e-9).contains(&t)}));
            }
        }
        Ok(out)
    }
}

impl Ellipse {
    fn ends(self) -> Option<[usize; 2]> {
        self.arc.map(|a| [a.start, a.end])
    }
    fn parameter(self, p: P3) -> f64 {
        let [x, y] = self.local(sub(p, self.c));
        y.atan2(x).rem_euclid(TAU)
    }
    // Express both intervals in one frame before checking overlap. Either
    // supporting axis may have been reversed by the native kernel.
    fn in_frame(self, net: &SpatialNetwork, g: Self) -> Result<Option<Span>> {
        let Some(a) = g.arc else { return Ok(None) };
        let start = self.parameter(net.point(a.start)?);
        let end = self.parameter(net.point(a.end)?);
        let sense = if a.counterclockwise.unwrap_or(true) == (dot(self.n, g.n) > 0.) {
            1.
        } else {
            -1.
        };
        let sweep = sense * ((end - start) * sense).rem_euclid(TAU);
        ensure!(
            sweep.abs() > 1e-10 && TAU - sweep.abs() > 1e-10,
            "Degenerate spatial elliptical arc"
        );
        Ok(Some(Span {
            ends: [a.start, a.end],
            start,
            sweep,
        }))
    }
    pub(super) fn span(self, net: &SpatialNetwork) -> Result<Option<Span>> {
        self.in_frame(net, self)
    }
    pub(super) fn same_trim(self, net: &SpatialNetwork, g: Self) -> Result<bool> {
        Ok(match (self.span(net)?, self.in_frame(net, g)?) {
            (None, None) => true,
            (Some(a), Some(b)) => {
                a.native().0 == b.native().0 && (a.sweep.abs() - b.sweep.abs()).abs() <= 1e-7
            }
            _ => false,
        })
    }
    fn check_trim(self, net: &SpatialNetwork, p: P3) -> Result<()> {
        if let Some(span) = self.span(net)? {
            ensure!(
                span.contains(self.parameter(p))
                    || distance(net.point(span.ends[0])?, p) <= FIT
                    || distance(net.point(span.ends[1])?, p) <= FIT,
                "Contact outside spatial elliptical arc"
            );
        }
        Ok(())
    }
    pub(super) fn direction(self, net: &SpatialNetwork, p: usize) -> Result<P3> {
        let [x, y] = self.local(sub(net.point(p)?, self.c));
        Ok(sub(mul(self.v, self.b * x), mul(self.u, self.a * y)))
    }
    // T = B (p-c), B = (b/a) v u^T - (a/b) u v^T. Project dT onto
    // the transverse plane; normalization then only divides by |T|.
    fn tangent_row(self, net: &SpatialNetwork, p: usize, w: P3) -> Result<Row> {
        let d = sub(net.point(p)?, self.c);
        let t = self.direction(net, p)?;
        let w = mul(w, 1. / length(t));
        let u = mul(self.u, dot(w, self.v) * self.b / self.a);
        let v = mul(self.v, dot(w, self.u) * self.a / self.b);
        let g = sub(u, v);
        let k = dot(add(u, v), d);
        Ok(diff(
            net.row(&[(p, g)]),
            self.row(
                net,
                g,
                sub(cross(d, g), cross(t, w)),
                k / self.a,
                -k / self.b,
            ),
        ))
    }
    fn joint_rows(
        self,
        net: &SpatialNetwork,
        p: usize,
        other: P3,
        other_row: impl Fn(P3) -> Result<Row>,
    ) -> Result<Vec<Row>> {
        let tangent = unit(self.direction(net, p)?)?;
        ensure!(
            length(cross(tangent, other)) <= 1e-8,
            "Not tangent at shared elliptical arc endpoint"
        );
        transverse(tangent)?
            .into_iter()
            .map(|w| {
                Ok(diff(
                    self.tangent_row(net, p, w)?,
                    other_row(mul(w, dot(tangent, other)))?,
                ))
            })
            .collect()
    }
    fn handle_rows(self, net: &SpatialNetwork, p: usize, edge: [usize; 2]) -> Result<Vec<Row>> {
        let v = net.delta(edge)?;
        self.joint_rows(net, p, unit(v)?, |w| {
            Ok(net.vector_row(edge, mul(w, 1. / length(v))))
        })
    }
}
impl SpatialNetwork {
    pub(super) fn ellipse_arcs(&self) -> Result<Vec<Value>> {
        let mut result = vec![];
        for i in 1..=self.ellipses().len() {
            let f = self.ellipse(i)?;
            if let Some(span) = f.span(self)? {
                let (len, mid, area) = span.measure(f.a, f.b);
                let (s, c) = mid.sin_cos();
                let midpoint = add(f.c, add(mul(f.u, f.a * c), mul(f.v, f.b * s)));
                result.push(json!({"ellipse":i,"start":span.ends[0],"end":span.ends[1],
                    "start_parameter_deg":span.start.to_degrees(),"sweep_parameter_deg":span.sweep.to_degrees(),
                    "length_mm":len,"midpoint_mm":midpoint,"chord_mm":length(self.delta(span.ends)?),"segment_area_mm2":area}));
            }
        }
        Ok(result)
    }
}
