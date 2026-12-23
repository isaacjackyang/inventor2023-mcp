//! Extra first-order constraints over the same point IDs as spatial_dof.
//! Scalar terms are differentiated at the supplied geometry. Do not claim
//! that a locally satisfied relation can be created by the native solver.
use super::*;

request!(SketchMotionPlan{
    network:SpatialNetwork,
    /// Additional equations in order. Indices refer to network.points_mm.
    equations:Vec<MotionEquation>
});

#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum MotionEquation {
    /// Arc length of one rational Bezier span, 2 to 16 point IDs.
    BezierLength {
        points: Vec<usize>,
        weights: Option<Vec<f64>>,
        target_mm: Option<f64>,
    },
    /// One complete rational Bezier span on a sphere (no axis) or an infinite circular cylinder.
    BezierOnQuadric {
        points: Vec<usize>,
        weights: Option<Vec<f64>>,
        origin_mm: P3,
        axis: Option<P3>,
        radius_mm: f64,
    },
    /// Sum of weighted lengths. An optional length ratio scales each term.
    Formula {
        terms: Vec<LengthTerm>,
        target_mm: Option<f64>,
    },
    /// Project the source onto a fixed plane along direction. Omit direction for orthogonal projection.
    Projection {
        source: usize,
        image: usize,
        direction: Option<P3>,
        origin_mm: P3,
        normal: P3,
    },
    /// Keep all listed points on the same fixed plane.
    Plane {
        points: Vec<usize>,
        origin_mm: P3,
        normal: P3,
    },
    Sphere {
        points: Vec<usize>,
        center_mm: P3,
        radius_mm: f64,
    },
    Cylinder {
        points: Vec<usize>,
        origin_mm: P3,
        axis: P3,
        radius_mm: f64,
    },
    /// Preserve shape while allowing rigid translations and rotations.
    RigidBlock { points: Vec<usize> },
}
request!(LengthTerm{
    points:[usize;2],coefficient:f64,
    /// Optional numerator and denominator point pairs.
    ratio:Option<[[usize;2];2]>,
    /// Also multiply by cos of the angle between these directed point pairs.
    cosine: Option<[[usize; 2]; 2]>
});

fn add(row: &mut Row, other: &Row, k: f64) {
    for (v, w) in row.iter_mut().zip(other) {
        *v += k * w
    }
}

struct Arc<'a> {
    net: &'a SpatialNetwork,
    points: &'a [usize],
    weights: Vec<f64>,
}
impl Arc<'_> {
    fn velocity(&self, t: f64) -> Result<(f64, Row)> {
        let n = self.points.len() - 1;
        // Evaluate Bernstein polynomials of degree n-1 and differentiate
        // homogeneous basis functions by the quotient rule.
        let mut lower = [0.; 17];
        lower[0] = 1.;
        for k in 1..n {
            for i in (1..=k).rev() {
                lower[i] = (1. - t) * lower[i] + t * lower[i - 1]
            }
            lower[0] *= 1. - t;
        }
        let mut values = [0.; 16];
        let mut deriv = [0.; 16];
        let (mut den, mut slope) = (0., 0.);
        for i in 0..=n {
            let left = if i > 0 { lower[i - 1] } else { 0. };
            values[i] = self.weights[i] * (left * t + (1. - t) * lower[i]);
            deriv[i] = self.weights[i] * n as f64 * (left - lower[i]);
            den += values[i];
            slope += deriv[i];
        }
        let mut v = [0.; 3];
        let origin = self.net.point(self.points[0])?;
        for (i, &idx) in self.points.iter().enumerate() {
            deriv[i] = (deriv[i] - values[i] * slope / den) / den;
            let p = sub(self.net.point(idx)?, origin);
            for j in 0..3 {
                v[j] += p[j] * deriv[i]
            }
        }
        let tangent = unit(v).context("Singular Bezier speed")?;
        let mut row = vec![0.; self.net.n()];
        for (i, &idx) in self.points.iter().enumerate() {
            for j in 0..3 {
                row[3 * (idx - 1) + j] += deriv[i] * tangent[j]
            }
        }
        Ok((length(v), row))
    }
    fn gauss(&self, a: f64, b: f64, budget: &mut usize) -> Result<(f64, Row)> {
        ensure!(*budget >= 8, "Length quadrature budget exceeded");
        *budget -= 8;
        let mut sum = 0.;
        let mut row = vec![0.; self.net.n()];
        let half = (b - a) * 0.5;
        for (q, w) in [
            (0.9602898564975363, 0.1012285362903763),
            (0.7966664774136267, 0.2223810344533745),
            (0.525532409916329, 0.3137066458778873),
            (0.1834346424956498, 0.362683783378362),
        ] {
            for u in [-q, q] {
                let (speed, grad) = self.velocity(a + half * (1. + u))?;
                sum += speed * w * half;
                add(&mut row, &grad, w * half);
            }
        }
        Ok((sum, row))
    }
    fn integrate(
        &self,
        a: f64,
        b: f64,
        estimate: (f64, Row),
        depth: u8,
        budget: &mut usize,
    ) -> Result<(f64, Row)> {
        let mid = (a + b) * 0.5;
        let left = self.gauss(a, mid, budget)?;
        let right = self.gauss(mid, b, budget)?;
        let sum = left.0 + right.0;
        let mut gradient = left.1.clone();
        add(&mut gradient, &right.1, 1.);
        if (sum - estimate.0).abs() < 1e-9 * (b - a + sum)
            && gradient
                .iter()
                .zip(&estimate.1)
                .all(|(u, v)| (u - v).abs() < 1e-9 * (1. + u.abs()))
        {
            return Ok((sum, gradient));
        }
        ensure!(depth < 19, "Inconclusive length derivative");
        let (m, mut g) = self.integrate(a, mid, left, depth + 1, budget)?;
        let (n, h) = self.integrate(mid, b, right, depth + 1, budget)?;
        add(&mut g, &h, 1.);
        Ok((m + n, g))
    }
}
impl SpatialNetwork {
    fn chord_gradient(&self, pair: [usize; 2]) -> Result<(f64, Row)> {
        let d = self.delta(pair)?;
        Ok((length(d), self.vector_row(pair, unit(d)?)))
    }
    fn formula_gradient(&self, terms: &[LengthTerm]) -> Result<(f64, Row)> {
        ensure!((1..=32).contains(&terms.len()), "Use 1-32 length terms");
        let mut total = 0.;
        let mut row = vec![0.; self.n()];
        for term in terms {
            ensure!(term.coefficient.abs() <= 1e6, "Invalid coefficient");
            let (v, mut grad) = self.chord_gradient(term.points)?;
            let v = if let Some([first, second]) = term.cosine {
                let a = self.delta(first)?;
                let b = self.delta(second)?;
                let u = unit(a)?;
                let w = unit(b)?;
                let c = dot(u, w);
                let du = self.vector_row(first, sub(w, mul(u, c)));
                let dw = self.vector_row(second, sub(u, mul(w, c)));
                for entry in &mut grad {
                    *entry *= c;
                }
                add(&mut grad, &du, v / length(a));
                add(&mut grad, &dw, v / length(b));
                v * c
            } else {
                v
            };
            let mut k = term.coefficient;
            if let Some([top, bottom]) = term.ratio {
                let (x, dx) = self.chord_gradient(top)?;
                let (y, dy) = self.chord_gradient(bottom)?;
                k *= x / y;
                add(&mut row, &dx, k * v / x);
                add(&mut row, &dy, -k * v / y);
            }
            total += k * v;
            add(&mut row, &grad, k);
        }
        ensure!(
            total.is_finite() && row.iter().all(|v| v.is_finite()),
            "Invalid length formula"
        );
        Ok((total, row))
    }
    // In homogeneous coordinates Q(t) = |sum B_i w_i radial_i|² - R² W(t)².
    // The coefficient of B_{i+j,2n} in B_{i,n} B_{j,n} is C(n,i) C(n,j) / C(2n,i+j).
    // Divide each coefficient by that of W² * R, at least as large as the
    // radial distance residual anywhere on the span in the max norm.
    fn quadric(
        &self,
        ids: &[usize],
        weights: Option<Vec<f64>>,
        origin: P3,
        axis: Option<P3>,
        radius: f64,
    ) -> Result<EquationData> {
        ensure!((2..=16).contains(&ids.len()), "Use 2-16 Bezier poles");
        check::coord(origin)?;
        positive(radius)?;
        let axis = axis.map(unit).transpose()?;
        let weights = weights.unwrap_or_else(|| vec![1.; ids.len()]);
        ensure!(
            weights.len() == ids.len() && weights.iter().all(|w| (1e-6..=1e6).contains(w)),
            "Invalid Bezier weights"
        );
        let n = ids.len() - 1;
        let mut binomial = 1.;
        let mut coeff = vec![];
        let mut radial = vec![];
        for (i, &id) in ids.iter().enumerate() {
            let d = sub(self.point(id)?, origin);
            radial.push(if let Some(a) = axis {
                sub(d, mul(a, dot(a, d)))
            } else {
                d
            });
            coeff.push(binomial * weights[i]);
            binomial *= (n - i) as f64 / (i + 1) as f64;
        }
        let mut error = 0f64;
        let mut rows = vec![];
        for k in 0..=2 * n {
            let mut value = 0.;
            let mut den = 0.;
            let mut terms = vec![];
            for i in k.saturating_sub(n)..=n.min(k) {
                let j = k - i;
                let w = coeff[i] * coeff[j];
                value += w * (dot(radial[i], radial[j]) - radius * radius);
                den += w * radius;
                terms.push((ids[i], mul(radial[j], 2. * w)));
            }
            let mut row = self.row(&terms);
            for entry in &mut row {
                *entry /= den;
            }
            ensure!(
                (value / den).is_finite() && row.iter().all(|v| v.is_finite()),
                "Invalid quadric constraint"
            );
            error = error.max((value / den).abs());
            rows.push(row);
        }
        Ok(EquationData {
            rows,
            error,
            value: None,
        })
    }
    fn block_rows(&self, ids: &[usize]) -> Result<Vec<Row>> {
        check_ids(self, ids)?;
        ensure!((2..=24).contains(&ids.len()), "Use 2-24 block points");
        let origin = self.point(ids[0])?;
        let mut rigid = Basis::default();
        for axis in AXES {
            let terms = ids.iter().map(|&p| (p, axis)).collect::<Vec<_>>();
            rigid.insert(vec![self.row(&terms)]);
            let twist = ids
                .iter()
                .map(|&p| Ok((p, cross(axis, sub(self.point(p)?, origin)))))
                .collect::<Result<Vec<_>>>()?;
            rigid.insert(vec![self.row(&twist)]);
        }
        let mut locked = Basis::default();
        for &i in ids {
            for axis in AXES {
                let v = rigid.remainder(self.row(&[(i, axis)]));
                if norm(&v) > RANK {
                    locked.insert(vec![v]);
                }
            }
        }
        ensure!(
            locked.0.len() + rigid.0.len() == 3 * ids.len(),
            "Ambiguous rigid block rank"
        );
        Ok(locked.0)
    }
}
fn check_ids(net: &SpatialNetwork, ids: &[usize]) -> Result<()> {
    ensure!((1..=64).contains(&ids.len()), "Use 1-64 points");
    let mut seen = HashSet::new();
    for &i in ids {
        net.point(i)?;
        ensure!(seen.insert(i), "Repeated point");
    }
    Ok(())
}

struct EquationData {
    rows: Vec<Row>,
    error: f64,
    value: Option<f64>,
}
impl EquationData {
    fn scalar((v, row): (f64, Row), target: Option<f64>) -> Result<Self> {
        let error = (target.unwrap_or(v) - v).abs();
        ensure!(error.is_finite(), "Invalid target");
        Ok(Self {
            rows: vec![row],
            error,
            value: Some(v),
        })
    }
}
impl MotionEquation {
    fn data(self, net: &SpatialNetwork, budget: &mut usize) -> Result<EquationData> {
        use MotionEquation::*;
        let mut rows = vec![];
        let mut error = 0f64;
        match self {
            BezierLength {
                points,
                weights,
                target_mm,
            } => {
                ensure!((2..=16).contains(&points.len()), "Use 2-16 Bezier poles");
                for &p in &points {
                    net.point(p)?;
                }
                let weights = weights.unwrap_or_else(|| vec![1.; points.len()]);
                ensure!(
                    weights.len() == points.len()
                        && weights.iter().all(|w| (1e-6..=1e6).contains(w)),
                    "Invalid Bezier weights"
                );
                let arc = Arc {
                    net,
                    points: &points,
                    weights,
                };
                let estimate = arc.gauss(0., 1., budget)?;
                return EquationData::scalar(
                    arc.integrate(0., 1., estimate, 0, budget)?,
                    target_mm,
                );
            }
            BezierOnQuadric {
                points,
                weights,
                origin_mm,
                axis,
                radius_mm,
            } => return net.quadric(&points, weights, origin_mm, axis, radius_mm),
            Formula { terms, target_mm } => {
                return EquationData::scalar(net.formula_gradient(&terms)?, target_mm);
            }
            RigidBlock { points } => rows = net.block_rows(&points)?,
            Projection {
                source,
                image,
                direction,
                origin_mm,
                normal,
            } => {
                check::coord(origin_mm)?;
                let n = unit(normal)?;
                let d = sub(net.point(source)?, origin_mm);
                let y = sub(net.point(image)?, origin_mm);
                let dir = direction.map(unit).transpose()?.unwrap_or(n);
                let denominator = dot(dir, n);
                ensure!(
                    denominator.abs() > 1e-8,
                    "Projection direction parallel to plane"
                );
                error = distance(y, sub(d, mul(dir, dot(d, n) / denominator)));
                for axis in AXES {
                    let projected = sub(axis, mul(n, dot(axis, dir) / denominator));
                    rows.push(net.row(&[(image, axis), (source, mul(projected, -1.))]));
                }
            }
            Plane {
                points,
                origin_mm,
                normal,
            } => {
                check_ids(net, &points)?;
                check::coord(origin_mm)?;
                let n = unit(normal)?;
                for i in points {
                    error = error.max(dot(n, sub(net.point(i)?, origin_mm)).abs());
                    rows.push(net.row(&[(i, n)]));
                }
            }
            Sphere {
                points,
                center_mm,
                radius_mm,
            } => {
                check_ids(net, &points)?;
                check::coord(center_mm)?;
                positive(radius_mm)?;
                for i in points {
                    let d = sub(net.point(i)?, center_mm);
                    error = error.max((length(d) - radius_mm).abs());
                    rows.push(net.row(&[(i, unit(d)?)]));
                }
            }
            Cylinder {
                points,
                origin_mm,
                axis,
                radius_mm,
            } => {
                check_ids(net, &points)?;
                check::coord(origin_mm)?;
                positive(radius_mm)?;
                let n = unit(axis)?;
                for i in points {
                    let d = sub(net.point(i)?, origin_mm);
                    let radial = sub(d, mul(n, dot(n, d)));
                    error = error.max((length(radial) - radius_mm).abs());
                    rows.push(net.row(&[(i, unit(radial)?)]));
                }
            }
        }
        Ok(EquationData {
            rows,
            error,
            value: None,
        })
    }
}
pub fn sketch_motion_plan(p: SketchMotionPlan) -> Result<Value> {
    ensure!(
        (1..=64).contains(&p.equations.len()),
        "Supply 1-64 equations"
    );
    let net = &p.network;
    let (mut basis, _, _) = net.geometry(false)?;
    let mut dependent = vec![];
    for (i, &rule) in net.rules().iter().enumerate() {
        let rows = net.rows(rule)?;
        let mut redundant = false;
        for row in rows {
            redundant |= !basis.insert(vec![row]);
        }
        if redundant {
            dependent.push(i + 1);
        }
    }
    let initial = net.n() - basis.0.len();
    let mut diagnostics = vec![];
    let mut conflicts = vec![];
    let mut budget = 65536;
    let mut row_count = 0;
    for (i, equation) in p.equations.into_iter().enumerate() {
        let data = equation
            .data(net, &mut budget)
            .with_context(|| format!("Equation {}", i + 1))?;
        let start = basis.0.len();
        let count = data.rows.len();
        row_count += count;
        ensure!(row_count <= 512, "Use at most 512 extra scalar equations");
        let conflict = data.error > FIT;
        if conflict {
            conflicts.push(i + 1)
        } else {
            for row in data.rows {
                if norm(&row) > 1e-12 {
                    basis.insert(vec![row]);
                }
            }
        }
        let rank = basis.0.len() - start;
        diagnostics.push(
            json!({"index":i+1,"residual_mm":data.error,"value_mm":data.value,"rows":count,
            "rank_gain":rank,"conflict":conflict,"dependent":!conflict && rank<count}),
        );
    }
    let mobile = (1..=net.points_mm.len())
        .map(|i| AXES.map(|w| norm(&basis.remainder(net.row(&[(i, w)]))) > RANK))
        .collect::<Vec<_>>();
    let remaining = net.n() - basis.0.len();
    Ok(
        json!({"variables":net.n(),"initial_dof":initial,"dependent_network_constraints":dependent,
        "equations":diagnostics,"conflicts":conflicts,"consistent":conflicts.is_empty(),
        "degrees_of_freedom":if conflicts.is_empty(){Some(remaining)}else{None},
        "compatible_dof":remaining,"mobile_xyz":mobile,"length_samples":65536-budget,
        "scope":"First-order motion at the given coordinates. Conflicts are residuals at this pose, excluded from compatible_dof. bezier_on_quadric bounds the full span by normalized homogeneous coefficients. Other surface constraints apply at the listed points only."}),
    )
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn projected_block_and_formula_dependencies() -> Result<()> {
        let p = serde_json::from_value(json!({
        "network":{"points_mm":[[0,0,3],[0,0,0],[10,0,0],[10,10,0]],"lines":[]},
        "equations":[
          {"kind":"projection","source":1,"image":2,"origin_mm":[0,0,0],"normal":[0,0,1]},
          {"kind":"rigid_block","points":[2,3,4]},
          {"kind":"formula","terms":[{"points":[2,3],"coefficient":1,"ratio":[[3,4],[2,3]]}],"target_mm":10}
        ]}))?;
        let v = sketch_motion_plan(p)?;
        assert_eq!(v["degrees_of_freedom"], 6);
        assert_eq!(v["equations"][2]["dependent"], true);
        Ok(())
    }
    #[test]
    fn rational_quarter_circle_length_and_rank() -> Result<()> {
        let p = serde_json::from_value(json!({
            "network":{"points_mm":[[4,0,0],[4,4,0],[0,4,0]],"lines":[]},
            "equations":[{"kind":"bezier_length","points":[1,2,3],"weights":[1.,std::f64::consts::FRAC_1_SQRT_2,1.]}]
        }))?;
        let v = sketch_motion_plan(p)?;
        assert_eq!(v["degrees_of_freedom"], 8);
        assert!(
            (v["equations"][0]["value_mm"].as_f64().unwrap() - std::f64::consts::TAU).abs() < 1e-8
        );
        Ok(())
    }
}

#[cfg(test)]
mod quadric_tests {
    use super::*;
    fn solve(network: Value, equations: Value) -> Result<Value> {
        sketch_motion_plan(serde_json::from_value(
            json!({"network":network,"equations":equations}),
        )?)
    }
    #[test]
    fn quarter_circle_on_cylinder_and_wrong_weight() -> Result<()> {
        let net = json!({"points_mm":[[5,0,0],[5,5,1],[0,5,3]],"lines":[]});
        let mut eq = json!({"kind":"bezier_on_quadric","points":[1,2,3],"origin_mm":[0,0,0],"axis":[0,0,1],"radius_mm":5,"weights":[1,std::f64::consts::FRAC_1_SQRT_2,1]});
        let v = solve(net.clone(), json!([eq, eq]))?;
        assert_eq!(v["equations"][0]["rank_gain"], 5);
        assert_eq!(v["equations"][1]["rank_gain"], 0);
        assert_eq!(v["degrees_of_freedom"], 4);
        eq["weights"][1] = json!(1.);
        assert_eq!(solve(net, json!([eq]))?["conflicts"], json!([1]));
        Ok(())
    }
    #[test]
    fn oblique_projection_and_cosine_product() -> Result<()> {
        let net = json!({"points_mm":[[0,0,5],[5,0,0],[0,0,0],[1,0,0]],"lines":[]});
        let mut eq = json!({"kind":"projection","source":1,"image":2,"normal":[0,0,1],"origin_mm":[0,0,0],"direction":[1,0,-1]});
        let formula = json!({"kind":"formula","terms":[{"points":[1,2],"coefficient":1,"cosine":[[1,2],[3,4]]}],"target_mm":5});
        let lock = json!({"kind":"rigid_block","points":[3,4]});
        let v = solve(net.clone(), json!([eq, formula, lock]))?;
        assert_eq!(v["degrees_of_freedom"], 7);
        assert_eq!(v["equations"][1]["rank_gain"], 1);
        eq["direction"] = json!([1, 0, 0]);
        assert!(solve(net, json!([eq])).is_err());
        Ok(())
    }
}
