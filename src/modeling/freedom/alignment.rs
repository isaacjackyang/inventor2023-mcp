//! Planar collinearity and reflection with moving ellipse axes and arc trims.
use super::*;

#[derive(Clone, Copy)]
struct Trim {
    center: usize,
    ends: [usize; 2],
    sweep: f64,
}
impl Trim {
    fn ellipse(net: &SketchNetwork, id: usize) -> Result<Option<Self>> {
        let e = net.ellipse(id)?;
        Ok(e.span(net)?.map(|s| Self {
            center: e.center,
            ends: s.ends,
            sweep: s.sweep,
        }))
    }
    fn arc(net: &SketchNetwork, id: usize) -> Result<Self> {
        let a = index(net.arcs(), id)?;
        Ok(Self {
            center: a.center,
            ends: [a.start, a.end],
            sweep: net.arc(id)?.sweep,
        })
    }
    fn correspondence(self, mut other: Self) -> Result<[[usize; 2]; 2]> {
        // Reflection reverses handedness. Reversing the traversal on one
        // arc reverses it again. Matching endpoints alone admits the complement.
        ensure!(
            (self.sweep.abs() - other.sweep.abs()).abs() <= 1e-8,
            "Reflected arc sweeps differ"
        );
        if self.sweep.signum() == other.sweep.signum() {
            other.ends.reverse();
        }
        Ok([[self.ends[0], other.ends[0]], [self.ends[1], other.ends[1]]])
    }
}

impl SketchNetwork {
    // For an unoriented reflected axis, theta1 + theta2 = 2*phi (mod pi).
    // The same derivative holds for the polar direction to a trim point.
    fn reflected_rotation(&self, axis: usize, first: Row, second: Row) -> Result<Row> {
        let w = self.omega(self.line(axis)?)?;
        Ok(first
            .into_iter()
            .zip(second)
            .zip(w)
            .map(|((a, b), speed)| a + b - 2. * speed)
            .collect())
    }
    fn mirror_trim(
        &self,
        axis: usize,
        a: Trim,
        b: Trim,
        mut shape: Vec<Row>,
        intrinsic: Vec<Row>,
    ) -> Result<Vec<Row>> {
        for [p, q] in a.correspondence(b)? {
            self.mirror_pair(axis, [p, q])
                .context("Arc endpoints do not match the reflected sweep")?;
            // Intrinsic incidence already fixes one coordinate per end.
            // Mirroring both coordinates would count that row twice.
            shape.push(self.reflected_rotation(
                axis,
                self.omega([a.center, p])?,
                self.omega([b.center, q])?,
            )?);
        }
        // Arc ends can coincide on the axis. Remove only rows implied
        // by these two curves, never by unrelated user constraints.
        let mut local = Basis::default();
        for row in intrinsic {
            local.insert(vec![row]);
        }
        shape.retain(|r| local.insert(vec![r.clone()]));
        Ok(shape)
    }
    pub(super) fn alignment(&self, r: SketchRule) -> Result<Vec<Row>> {
        match r {
            EllipseCollinear {
                ellipse,
                major,
                line,
            } => {
                let mut rows = self.ellipse_rows(EllipseParallel {
                    ellipse,
                    major,
                    line,
                })?;
                let center = self.ellipse(ellipse)?.center;
                if !self.line(line)?.contains(&center) {
                    let (d, row) = self.offset(line, center)?;
                    ensure!(
                        d.abs() <= FIT,
                        "Ellipse center does not lie on the specified line"
                    );
                    rows.push(row);
                }
                Ok(rows)
            }
            CollinearEllipseAxes {
                ellipses: [i, j],
                major,
            } => {
                let mut rows = self.ellipse_rows(EllipseAxes {
                    ellipses: [i, j],
                    major,
                    perpendicular: false,
                })?;
                let a = self.ellipse(i)?;
                let b = self.ellipse(j)?;
                if a.center != b.center {
                    let pair = [a.center, b.center];
                    let u = a.axis(major[0]);
                    let v = self.vector(pair)?;
                    ensure!(
                        dot(rot(u), v).abs() <= FIT,
                        "Selected ellipse axes are parallel but offset"
                    );
                    // d (normal . delta) = normal . d(delta) - (u . delta) d(theta)
                    let mut row = self.pair(pair, rot(u))?;
                    row[self.ellipse_base(i) + 2] = -dot(u, v);
                    rows.push(row);
                }
                Ok(rows)
            }
            SymmetricEllipses {
                ellipses: [i, j],
                axis,
            } => {
                ensure!(i != j, "Select two distinct ellipses");
                let (a, b) = (self.ellipse(i)?, self.ellipse(j)?);
                let mut rows = self.mirror_pair(axis, [a.center, b.center])?;
                let u = unit(self.vector(self.line(axis)?)?)?;
                let reflected = minus(scale(u, 2. * dot(u, a.axis(true))), a.axis(true));
                ensure!(
                    dot(reflected, b.axis(false)).abs() <= RANK,
                    "Ellipse axes do not match the reflection"
                );
                for (column, major) in [true, false].into_iter().enumerate() {
                    ensure!(
                        (a.radius(major) - b.radius(major)).abs() <= FIT,
                        "Reflected ellipses require equal corresponding radii"
                    );
                    rows.push(diff(
                        self.ellipse_row(i, column)?,
                        self.ellipse_row(j, column)?,
                    ));
                }
                rows.push(self.reflected_rotation(
                    axis,
                    self.ellipse_row(i, 2)?,
                    self.ellipse_row(j, 2)?,
                )?);
                match (Trim::ellipse(self, i)?, Trim::ellipse(self, j)?) {
                    (None, None) => Ok(rows),
                    (Some(x), Some(y)) => {
                        let mut intrinsic = vec![];
                        for (ellipse, trim) in [(i, x), (j, y)] {
                            for point in trim.ends {
                                intrinsic.extend(self.ellipse_rows(OnEllipse { ellipse, point })?);
                            }
                        }
                        self.mirror_trim(axis, x, y, rows, intrinsic)
                    }
                    _ => bail!("Use two full ellipses or two elliptical arcs for symmetry"),
                }
            }
            SymmetricArcs { arcs: [i, j], axis } => {
                let (a, b) = (Trim::arc(self, i)?, Trim::arc(self, j)?);
                let mut rows = self.mirror_pair(axis, [a.center, b.center])?;
                rows.push(
                    self.equal_round([RoundRef::Arc { index: i }, RoundRef::Arc { index: j }])?,
                );
                let mut intrinsic = vec![];
                for arc in [a, b] {
                    intrinsic.push(diff(
                        self.length([arc.center, arc.ends[0]])?,
                        self.length([arc.center, arc.ends[1]])?,
                    ));
                }
                self.mirror_trim(axis, a, b, rows, intrinsic)
            }
            _ => bail!("Expected an axis or reflection constraint"),
        }
    }
    pub(super) fn alignment_report(&self, out: &mut Value) -> Result<()> {
        let mut alignments = vec![];
        for (k, &rule) in self.rules().iter().enumerate() {
            let mut entry = match rule {
                EllipseCollinear {
                    line,
                    ellipse,
                    major,
                } => {
                    let e = self.ellipse(ellipse)?;
                    let ends = self.line(line)?;
                    json!({"direction":e.axis(major),"centers":[e.center],"shared_center":ends.contains(&e.center)})
                }
                CollinearEllipseAxes {
                    ellipses: [i, j],
                    major,
                } => {
                    let a = self.ellipse(i)?;
                    let b = self.ellipse(j)?;
                    json!({"direction":a.axis(major[0]),"centers":[a.center,b.center],
                      "shared_center":a.center==b.center,"center_distance_mm":len(self.vector([a.center,b.center])?)})
                }
                SymmetricEllipses {
                    ellipses: [i, j], ..
                } => {
                    let mut entry =
                        json!({"centers":[self.ellipse(i)?.center,self.ellipse(j)?.center]});
                    if let (Some(a), Some(b)) = (Trim::ellipse(self, i)?, Trim::ellipse(self, j)?) {
                        entry["endpoint_pairs"] = json!(a.correspondence(b)?);
                    }
                    entry
                }
                SymmetricArcs { arcs: [i, j], .. } => {
                    let (a, b) = (Trim::arc(self, i)?, Trim::arc(self, j)?);
                    json!({"centers":[a.center,b.center],"endpoint_pairs":a.correspondence(b)?})
                }
                _ => continue,
            };
            entry["constraint"] = json!(k + 1);
            entry["rule"] = json!(rule);
            alignments.push(entry);
        }
        if !alignments.is_empty() {
            out["alignments"] = json!(alignments);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn null_motion(net: &SketchNetwork, r: SketchRule, v: &[f64]) -> Result<()> {
        let rows = net.alignment(r)?;
        for g in rows {
            assert_eq!(g.len(), v.len());
            let error = g.iter().zip(v).map(|(x, y)| x * y).sum::<f64>();
            assert!(error.abs() < 1e-10, "{r:?}: {g:?} dot {v:?} = {error}");
        }
        Ok(())
    }
    #[test]
    fn rotation_of_mirror_and_axes() -> Result<()> {
        let job: Value =
            serde_json::from_str(include_str!("../../../examples/mirrored_ovals.json"))?;
        for k in [0, 2, 3] {
            let net: SketchNetwork =
                serde_json::from_value(job["steps"][k]["input"]["network"].clone())?;
            let mut v = vec![0.; net.n()];
            for (a, p) in net.points_mm.iter().enumerate() {
                v[2 * a] = -p[1] + 2.5;
                v[2 * a + 1] = p[0] - 0.75;
            }
            for e in 1..=net.ellipses().len() {
                v[net.ellipse_base(e) + 2] = 1.;
            }
            for &r in net.rules() {
                if matches!(
                    r,
                    SymmetricEllipses { .. }
                        | SymmetricArcs { .. }
                        | EllipseCollinear { .. }
                        | CollinearEllipseAxes { .. }
                ) {
                    null_motion(&net, r, &v)?;
                }
            }
        }
        Ok(())
    }
    #[test]
    fn mirror_turns_twice_as_fast_as_axis() -> Result<()> {
        // Keep the left profile still and pivot the mirror about the origin.
        let net: SketchNetwork = serde_json::from_value(json!({
            "points_mm":[[0,0],[0,6],[-7,0],[7,0]],"lines":[[1,2]],
            "ellipses":[{"center":3,"major_radius_mm":3,"minor_radius_mm":2,"rotation_deg":40},
            {"center":4,"major_radius_mm":3,"minor_radius_mm":2,"rotation_deg":140}]}))?;
        let rule = SymmetricEllipses {
            ellipses: [1, 2],
            axis: 1,
        };
        let mut v = vec![0.; net.n()];
        v[2] = -6.;
        v[7] = 14.;
        v[net.ellipse_base(2) + 2] = 2.;
        null_motion(&net, rule, &v)?;
        v[net.ellipse_base(2) + 2] = 1.;
        let rows = net.alignment(rule)?;
        assert!(
            rows.iter()
                .any(|r| r.iter().zip(&v).map(|(x, y)| x * y).sum::<f64>().abs() > 0.9)
        );
        Ok(())
    }
}
