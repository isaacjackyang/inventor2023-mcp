//! Planar ellipses and elliptical arcs: shared center coordinates, two semiaxes and one
//! counterclockwise rotation (the Jacobian uses radians).
use super::*;

request!(IndexedEllipse{
    center:usize,
    major_radius_mm:f64,
    minor_radius_mm:f64,
    /// Direction of the major axis in degrees. Zero is sketch X.
    rotation_deg:Option<f64>,
    /// Optional directed arc. Endpoints must be on the supporting ellipse.
    arc:Option<EllipseTrim>,
    construction:Option<bool>
});
impl IndexedEllipse {
    pub(super) fn rotation(&self) -> f64 {
        self.rotation_deg.unwrap_or_default().rem_euclid(180.)
    }
    pub(super) fn radius(&self, major: bool) -> f64 {
        if major {
            self.major_radius_mm
        } else {
            self.minor_radius_mm
        }
    }
    pub(super) fn axis(&self, major: bool) -> P2 {
        let (s, c) = self.rotation().to_radians().sin_cos();
        if major { [c, s] } else { [-s, c] }
    }
    pub(super) fn read(e: &Obj, center: usize) -> Result<Self> {
        let v = e.obj("MajorAxisVector")?;
        let u = unit([v.number("X")?, v.number("Y")?])?;
        Ok(Self {
            center,
            arc: None,
            major_radius_mm: e.number("MajorRadius")? * 10.,
            minor_radius_mm: e.number("MinorRadius")? * 10.,
            rotation_deg: Some(u[1].atan2(u[0]).to_degrees()),
            construction: Some(e.flag("Construction")?),
        })
    }
    pub(super) fn describe(&self) -> Value {
        let mut data = json!({"center":self.center,"major_radius_mm":self.major_radius_mm,"minor_radius_mm":self.minor_radius_mm,
        "rotation_deg":self.rotation(),"construction":self.construction.unwrap_or_default()});
        if let Some(arc) = self.arc {
            data["arc"] = json!(arc);
        }
        data
    }
    pub(super) fn create(
        &self,
        x: &Ctx<'_>,
        s: &Obj,
        net: &SketchNetwork,
        points: &[Obj],
    ) -> Result<Obj> {
        let [u, v] = self.axis(true);
        let vector =
            x.a.obj("TransientGeometry")?
                .make("CreateUnitVector2d", vec![u.into(), v.into()])?;
        let mut args = vec![
            index(points, self.center)?.as_arg(),
            vector.as_arg(),
            (self.major_radius_mm / 10.).into(),
            (self.minor_radius_mm / 10.).into(),
        ];
        let e = if let Some(span) = self.span(net)? {
            let (ends, start, sweep) = span.native();
            let (start, sweep) = crate::modeling::ellipse_angles::sketch_angles(
                self.major_radius_mm,
                self.minor_radius_mm,
                start,
                sweep,
            );
            args.extend([V::from(start), V::from(sweep)]);
            let item = s.obj("SketchEllipticalArcs")?.make("Add", args)?;
            for (key, id) in ["StartSketchPoint", "EndSketchPoint"].into_iter().zip(ends) {
                let existing = index(points, id)?;
                let generated = item.obj(key)?;
                let measured = xy(&generated)?;
                let expected = net.point(id)?;
                ensure!(
                    len(minus(measured, expected)) <= 1e-5,
                    "Inventor created a different elliptical arc endpoint {key}: {measured:?} mm, expected {expected:?} mm"
                );
                if !generated.same(existing)? {
                    generated.call("Merge", vec![existing.as_arg()])?;
                }
                ensure!(
                    item.obj(key)?.same(existing)?,
                    "Unable to bind elliptical arc endpoint"
                );
            }
            item
        } else {
            s.obj("SketchEllipses")?.make("Add", args)?
        };
        net.bind_center(&e, self.center, points)?;
        if self.construction.unwrap_or_default() {
            e.set("Construction", true)?;
        }
        Ok(e)
    }
}
impl SketchNetwork {
    pub(super) fn ellipses(&self) -> &[IndexedEllipse] {
        self.ellipses.as_deref().unwrap_or_default()
    }
    pub(super) fn ellipse(&self, i: usize) -> Result<&IndexedEllipse> {
        index(self.ellipses(), i)
    }
    pub(super) fn ellipse_base(&self, i: usize) -> usize {
        self.points_mm.len() * 2 + self.circles().len() + 3 * (i - 1)
    }
    pub(super) fn ellipse_row(&self, i: usize, column: usize) -> Result<Row> {
        self.ellipse(i)?;
        let mut row = vec![0.; self.n()];
        row[self.ellipse_base(i) + column] = 1.;
        Ok(row)
    }
    pub(super) fn validate_ellipses(&self) -> Result<Families> {
        for e in self.ellipses() {
            self.point(e.center)?;
            positive(e.major_radius_mm)?;
            positive(e.minor_radius_mm)?;
            ensure!(
                e.major_radius_mm - e.minor_radius_mm > FIT,
                "Require major radius > minor radius. Use a circle for equal radii"
            );
            ensure!(
                e.rotation_deg.unwrap_or(0.).abs() <= 360.,
                "Ellipse angle must be within +/-360 degrees"
            );
            e.span(self)?;
        }
        let families = Families::read(self)?;
        for i in 1..=self.ellipses().len() {
            for j in 1..i {
                families.check_pair(self, i, j)?;
            }
        }
        Ok(families)
    }
    pub(super) fn ellipse_rows(&self, r: SketchRule) -> Result<Vec<Row>> {
        let angle = |i| self.ellipse_row(i, 2);
        let axis = |i: usize, major| -> Result<P2> { Ok(self.ellipse(i)?.axis(major)) };
        let aligned = |u: P2, v: P2, perp: bool| -> Result<()> {
            ensure!(
                dot(u, if perp { v } else { rot(v) }).abs() <= RANK,
                "Ellipse axes do not satisfy {r:?}"
            );
            Ok(())
        };
        let row = match r {
            GroundEllipse { ellipse: i } => {
                let mut rows = self.rows(Ground {
                    point: self.ellipse(i)?.center,
                })?;
                for k in 0..3 {
                    rows.push(self.ellipse_row(i, k)?);
                }
                // Inventor 2023 grounds the supporting ellipse only. A planar
                // arc still slides at each end until the points are constrained.
                return Ok(rows);
            }
            LinkedEllipseRadius {
                source,
                ellipse,
                major,
            } => {
                let k = usize::from(!major);
                diff(self.ellipse_row(ellipse, k)?, self.ellipse_row(source, k)?)
            }
            EllipseRadius { ellipse: i, major } => self.ellipse_row(i, usize::from(!major))?,
            EllipseAngle { ellipse: i } => {
                ensure!(
                    axis(i, true)?[1].abs() > 1e-6,
                    "Angle too close to horizontal, use ellipse_horizontal for a horizontal axis"
                );
                angle(i)?
            }
            EllipseHorizontal { ellipse: i, major } | EllipseVertical { ellipse: i, major } => {
                aligned(
                    axis(i, major)?,
                    [1., 0.],
                    matches!(r, EllipseVertical { .. }),
                )?;
                angle(i)?
            }
            EllipseParallel {
                ellipse: i,
                major,
                line,
            }
            | EllipsePerpendicular {
                ellipse: i,
                major,
                line,
            } => {
                let pair = self.line(line)?;
                aligned(
                    axis(i, major)?,
                    unit(self.vector(pair)?)?,
                    matches!(r, EllipsePerpendicular { .. }),
                )?;
                diff(angle(i)?, self.omega(pair)?)
            }
            EllipseAxes {
                ellipses: [i, j],
                major: [a, b],
                perpendicular,
            } => {
                ensure!(i != j, "Choose distinct ellipses");
                aligned(axis(i, a)?, axis(j, b)?, perpendicular)?;
                diff(angle(i)?, angle(j)?)
            }
            OnEllipse { point, ellipse: i } => {
                let e = self.ellipse(i)?;
                e.contains(self, self.point(point)?)?;
                let p = self.vector([e.center, point])?;
                let (a, b) = (e.major_radius_mm, e.minor_radius_mm);
                let (u, v) = (e.axis(true), e.axis(false));
                let (x, y) = (dot(p, u), dot(p, v));
                let (s, t) = (x / a, y / b);
                ensure!(
                    (s.hypot(t) - 1.).abs() * a <= FIT,
                    "Point is not on ellipse"
                );
                let gradient = minus(scale(u, s / a), scale(v, -t / b));
                let mut row = self.pair([e.center, point], gradient)?;
                let base = self.ellipse_base(i);
                row[base..base + 3].copy_from_slice(&[
                    -s * s / a,
                    -t * t / b,
                    s * y / a - t * x / b,
                ]);
                row
            }
            _ => bail!("Expected an ellipse rule"),
        };
        Ok(vec![row])
    }

    // Distance to the tangent line equals the support function h(n).
    // Both the line normal and the ellipse axes rotate with their variables.
    pub(super) fn ellipse_joint(&self, line: usize, i: usize) -> Result<round::Joint> {
        let e = self.ellipse(i)?;
        let pair = self.line(line)?;
        let normal = rot(unit(self.vector(pair)?)?);
        let (u, v) = (e.axis(true), e.axis(false));
        let (a, b) = (e.major_radius_mm, e.minor_radius_mm);
        let (x, y) = (dot(normal, u), dot(normal, v));
        let h = (a * x).hypot(b * y);
        let (d, mut row) = self.offset(line, e.center)?;
        ensure!((d.abs() - h).abs() <= FIT, "Line is not tangent to ellipse");
        let q = minus(scale(u, a * a * x), scale(v, -b * b * y));
        let point = minus(self.point(e.center)?, scale(q, d.signum() / h));
        e.contains(self, point)?;
        if let Some(span) = e.span(self)?
            && let Some(p) = span.ends.into_iter().find(|p| pair.contains(p))
        {
            let (dir, omega) = self.ellipse_normal(i, p)?;
            ensure!(
                len(minus(self.point(p)?, point)) <= FIT && dot(rot(normal), dir).abs() <= 1e-8,
                "Shared endpoint must be the ellipse tangency point"
            );
            return Ok(round::Joint {
                row: diff(self.omega(pair)?, omega),
                point: self.point(p)?,
                relation: "line_ellipse",
                shared: Some(p),
            });
        }
        let dh = (a * a - b * b) * x * y / h;
        for (entry, w) in row.iter_mut().zip(self.omega(pair)?) {
            *entry = *entry * d.signum() + dh * w;
        }
        let base = self.ellipse_base(i);
        row[base..base + 3].copy_from_slice(&[-a * x * x / h, -b * y * y / h, -dh]);
        Ok(round::Joint {
            row,
            point,
            relation: "line_ellipse",
            shared: None,
        })
    }
    pub(super) fn ellipse_candidates(&self, families: &Families) -> Result<Vec<SketchRule>> {
        let mut rules = vec![];
        for (k, e) in self.ellipses().iter().enumerate() {
            let ellipse = k + 1;
            if families.child(ellipse) {
                continue;
            }
            for major in [true, false] {
                rules.push(EllipseRadius { ellipse, major });
            }
            let u = e.axis(true);
            if u[1].abs() <= RANK {
                rules.push(EllipseHorizontal {
                    ellipse,
                    major: true,
                });
            } else if u[0].abs() <= RANK {
                rules.push(EllipseVertical {
                    ellipse,
                    major: true,
                });
            } else {
                let count = rules.len();
                for (l, &pair) in self.lines().iter().enumerate() {
                    let w = unit(self.vector(pair)?)?;
                    if dot(rot(w), u).abs() <= RANK {
                        rules.push(EllipseParallel {
                            ellipse,
                            major: true,
                            line: l + 1,
                        });
                        break;
                    }
                    if dot(w, u).abs() <= RANK {
                        rules.push(EllipsePerpendicular {
                            ellipse,
                            major: true,
                            line: l + 1,
                        });
                        break;
                    }
                }
                if rules.len() == count && u[1].abs() > 1e-6 {
                    rules.push(EllipseAngle { ellipse });
                }
            }
        }
        Ok(rules)
    }
    pub(super) fn ellipse_report(&self) -> Result<Vec<Value>> {
        self.ellipses().iter().enumerate().map(|(i,e)|{
            let center=self.point(e.center)?;
            let (a,b)=(e.major_radius_mm,e.minor_radius_mm);
            let u=e.axis(true);
            let ends=|v:P2,r:f64|[minus(center,scale(v,-r)),minus(center,scale(v,r))];
            let c=((a-b)*(a+b)).sqrt();
            let mut data=json!({"ellipse":i+1,"center":e.center,"rotation_deg":e.rotation(),"major_endpoints_mm":ends(u,a),
                "minor_endpoints_mm":ends(rot(u),b),"foci_mm":ends(u,c),"construction":e.construction.unwrap_or_default()});
            let area=std::f64::consts::PI*a*b;
            if let Some(span)=e.span(self)?{
                data["arc"]=e.segment_report(self,span)?;
                data["support_area_mm2"]=json!(area);
            }else{data["area_mm2"]=json!(area);}
            Ok(data)
        }).collect()
    }
}

// Ellipse angle is realized by two short construction rays from the center.
// Both lengths are constrained, so the expanded network adds no hidden motion.
pub(super) struct Guides {
    pub ellipse: usize,
    ends: [P2; 2],
}
impl SketchNetwork {
    pub(super) fn fits_guides(&self, count: usize, total: usize) -> bool {
        count == 0
            || (self.points_mm.len() + 2 * count <= 96
                && self.lines().len() + self.arcs().len() + 2 * count <= 128
                && total + 4 * count <= 256)
    }
    pub(super) fn guides(&self, rules: impl Iterator<Item = SketchRule>) -> Result<Vec<Guides>> {
        let mut used = self.points_mm.clone();
        let mut guides = vec![];
        for rule in rules {
            let EllipseAngle { ellipse } = rule else {
                continue;
            };
            let e = self.ellipse(ellipse)?;
            let center = self.point(e.center)?;
            let mut ends = [[0.; 2]; 2];
            for (i, axis) in [[1., 0.], e.axis(true)].into_iter().enumerate() {
                let length = e.major_radius_mm.clamp(1., 40.);
                let end = (0..=used.len())
                    .map(|k| minus(center, scale(axis, -length * (0.55 + 0.005 * k as f64))))
                    .find(|&p| {
                        check::coord(p).is_ok() && used.iter().all(|&q| len(minus(p, q)) > 1e-5)
                    })
                    .context("Cannot place independent ellipse angle construction points")?;
                used.push(end);
                ends[i] = end;
            }
            guides.push(Guides { ellipse, ends });
        }
        Ok(guides)
    }
}
impl Guides {
    pub(super) fn description(&self) -> Value {
        json!({"ellipse":self.ellipse,"construction_endpoints_mm":self.ends,"auxiliary_length_dimensions":2})
    }
    pub(super) fn create(
        &self,
        x: &Ctx<'_>,
        native: &NativeSketch,
        net: &SketchNetwork,
    ) -> Result<([Obj; 2], P2)> {
        let e = net.ellipse(self.ellipse)?;
        let center = index(&native.points, e.center)?;
        let origin = net.point(e.center)?;
        let s = &native.sketch;
        let geom = s.obj("GeometricConstraints")?;
        let dims = s.obj("DimensionConstraints")?;
        let add = |end: P2| -> Result<Obj> {
            let p = s
                .obj("SketchPoints")?
                .make("Add", vec![x.p2(end)?.as_arg(), false.into()])?;
            let line = s
                .obj("SketchLines")?
                .make("AddByTwoPoints", vec![center.as_arg(), p.as_arg()])?;
            line.set("Construction", true)?;
            let v = minus(end, origin);
            let label = minus(minus(origin, scale(v, -0.5)), scale(rot(unit(v)?), 3.));
            let dim = dims.make(
                "AddTwoPointDistance",
                vec![
                    center.as_arg(),
                    p.as_arg(),
                    19203.into(),
                    x.p2(label)?.as_arg(),
                    false.into(),
                ],
            )?;
            ensure!(!dim.flag("Driven")?, "Expected driving construction length");
            Ok(line)
        };
        let lines = [add(self.ends[0])?, add(self.ends[1])?];
        geom.call("AddHorizontal", vec![lines[0].as_arg()])?;
        geom.call(
            "AddParallel",
            vec![
                index(&native.ellipses, self.ellipse)?.as_arg(),
                lines[1].as_arg(),
                true.into(),
                true.into(),
            ],
        )?;
        let half = (e.rotation() / 2.).to_radians();
        let label = minus(
            origin,
            scale(
                [half.cos(), half.sin()],
                -len(minus(self.ends[0], origin)) - 5.,
            ),
        );
        Ok((lines, label))
    }
    pub(super) fn verify(&self, lines: &[Obj; 2]) -> Result<()> {
        for (line, end) in lines.iter().zip(self.ends) {
            ensure!(
                line.flag("Construction")?
                    && len(minus(xy(&line.obj("EndSketchPoint")?)?, end)) <= 1e-5,
                "Changed construction line for ellipse {}",
                self.ellipse
            );
        }
        Ok(())
    }
}
