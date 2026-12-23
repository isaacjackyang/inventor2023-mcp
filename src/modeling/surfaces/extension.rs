//! A bounded G2 continuation is a native boundary patch with a designated
//! support rail. Check both the condition and the fitted shape at stations.
use super::*;
use select::unit;

request!(G2Extension {
    name: String,
    /// Ordered closed contour of open sheet edges, including the support rail.
    perimeter: Vec<BridgeEdge>,
    /// 1-based positions in perimeter where curvature continuity is required.
    supports: Vec<i32>,
    /// Interior stations per support edge (3..17).
    stations: Option<usize>,
    position_mm: f64,
    normal_degrees: f64,
    curvature_per_mm: f64
});
struct Jet {
    point: P3,
    n: P3,
    /// Oriented second fundamental form as a symmetric 3 by 3 matrix.
    tensor: [[f64; 3]; 3],
}
type Tensor = [P3; 3];
fn shape(n: P3, u: P3, v: P3, second: [P3; 3]) -> Result<Tensor> {
    // Duals of the (generally skew and non-unit) parametric tangent frame.
    // Project the second partials onto the oriented face normal and pull
    // the second fundamental form back to ambient model coordinates.
    let a = unit(u)?;
    let b = unit(v)?;
    let h = dot(a, b);
    let d = 1. - h * h;
    ensure!(
        d > 1e-12 && dot(a, n).abs() < 1e-6 && dot(b, n).abs() < 1e-6,
        "Singular or inconsistent surface derivatives"
    );
    let du = sub(a, b.map(|x| h * x)).map(|x| x / (d * select::norm(u)));
    let dv = sub(b, a.map(|x| h * x)).map(|x| x / (d * select::norm(v)));
    let [uu, uv, vv] = second.map(|vector| dot(n, vector));
    let tensor = std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            uu * du[i] * du[j] + uv * (du[i] * dv[j] + dv[i] * du[j]) + vv * dv[i] * dv[j]
        })
    });
    ensure!(
        tensor.iter().flatten().all(|x| x.is_finite()),
        "Invalid curvature tensor"
    );
    Ok(tensor)
}
fn principal_tensor(n: P3, t: P3, k: [f64; 2]) -> Result<Tensor> {
    let difference = k[0] - k[1];
    let axis = if difference.abs() < 1e-12 {
        [0.; 3]
    } else {
        unit(sub(t, n.map(|v| v * dot(t, n))))?
    };
    Ok(std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            let plane = if i == j { 1. } else { 0. };
            k[1] * (plane - n[i] * n[j]) + difference * axis[i] * axis[j]
        })
    }))
}
fn oriented(native: Tensor, reference: Tensor) -> Option<Tensor> {
    // Inventor's curvature signs can follow the carrier rather than the
    // oriented face. Preserve the principal values and axes; only their
    // simultaneous sign may change.
    let norm = |m: Tensor| m.into_iter().map(|v| dot(v, v)).sum::<f64>().sqrt();
    let limit = norm(native) * 0.001 + 1e-10;
    [native, native.map(|row| row.map(|v| -v))]
        .into_iter()
        .find(|m| norm(std::array::from_fn(|i| sub(m[i], reference[i]))) <= limit)
}
fn orientation_probe(e: &Obj, at: P2, n: P3, u: P3, v: P3) -> Result<Tensor> {
    // Some 2023 evaluators report incomplete GetSecondDerivatives arrays.
    // Use one-sided changes in the two native first derivatives solely to
    // resolve the sign, never as reported magnitudes or principal axes.
    let rect = e.obj("ParamRangeRect")?;
    let min = rect.obj("MinPoint")?;
    let max = rect.obj("MaxPoint")?;
    let partial = |i: usize, speed: f64| -> Result<[P3; 2]> {
        let key = ["X", "Y"][i];
        let left = at[i] - min.number(key)?;
        let right = max.number(key)? - at[i];
        let h = (0.001 / speed).min(left.max(right) * 1e-4) * if right > left { 1. } else { -1. };
        ensure!(
            h.is_finite() && at[i] + h != at[i],
            "Singular surface parameter"
        );
        let mut q = at;
        q[i] += h;
        let a = e.surface_jet(q)?;
        q[i] += h;
        let b = e.surface_jet(q)?;
        Ok(std::array::from_fn(|axis| {
            let start = [u, v][axis];
            std::array::from_fn(|j| {
                (4. * (a[axis + 1][j] - start[j]) - (b[axis + 1][j] - start[j])) / (2. * h)
            })
        }))
    };
    let [uu, vu] = partial(0, select::norm(u))?;
    let [uv, vv] = partial(1, select::norm(v))?;
    shape(
        n,
        u,
        v,
        [uu, std::array::from_fn(|i| (uv[i] + vu[i]) * 0.5), vv],
    )
}
impl Jet {
    fn read(face: &Obj, p: P3) -> Result<Self> {
        let evaluator = face.obj("Evaluator")?;
        let s = evaluator.probe_surface(p.map(|v| 0.1 * v))?;
        let n = unit(s.normal)?;
        let [point, u, v] = evaluator.surface_jet(s.uv)?;
        ensure!(
            distance(point, p) < 1e-5,
            "Surface evaluation missed the trim"
        );
        let tensor = if face.int("SurfaceType")? == 5890 {
            [[0.; 3]; 3]
        } else {
            let native = principal_tensor(n, s.tangent, s.k_cm.map(|k| k * 0.1))?;
            let checked = evaluator
                .surface_second(s.uv)
                .and_then(|d| shape(n, u, v, d))
                .ok()
                .and_then(|reference| oriented(native, reference));
            match checked {
                Some(t) => t,
                None => oriented(native, orientation_probe(&evaluator, s.uv, n, u, v)?)
                    .context("Principal curvatures disagree with native surface derivatives")?,
            }
        };
        Ok(Self { point, n, tensor })
    }
    fn error(&self, other: &Self) -> [f64; 3] {
        let cosine = dot(self.n, other.n).clamp(-1., 1.);
        let squared: f64 = self
            .tensor
            .iter()
            .flatten()
            .zip(other.tensor.iter().flatten())
            .map(|(a, b)| (a - cosine.signum() * b).powi(2))
            .sum();
        [
            distance(self.point, other.point),
            cosine.abs().acos().to_degrees(),
            squared.sqrt(),
        ]
    }
}

impl G2Extension {
    pub(super) fn validate(&self) -> Result<()> {
        check::label(&self.name)?;
        let n = self.stations.unwrap_or(7);
        ensure!(
            (3..=17).contains(&n) && (3..=64).contains(&self.perimeter.len()),
            "Use 3..17 stations and 3..64 perimeter edges"
        );
        indices(&self.supports)?;
        ensure!(
            self.supports.len() * n <= 256
                && self
                    .supports
                    .iter()
                    .all(|&k| k as usize <= self.perimeter.len()),
            "Check support indices and use at most 256 stations"
        );
        ensure!(
            (1e-6..=0.1).contains(&self.position_mm)
                && (1e-5..=5.).contains(&self.normal_degrees)
                && (1e-9..=0.1).contains(&self.curvature_per_mm),
            "Invalid G2 comparison tolerances"
        );
        let mut seen = HashSet::new();
        for e in &self.perimeter {
            e.target.validate()?;
            index(e.edge)?;
            ensure!(
                e.target.work_surface.is_some()
                    && seen.insert((e.target.work_surface, e.target.body, e.edge)),
                "Use distinct work-surface edges"
            );
        }
        Ok(())
    }
    pub(super) fn create(&self, x: &Ctx<'_>) -> Result<Value> {
        let chain = x.collection()?;
        let mut edges = vec![];
        let mut stations = vec![];
        let count = self.stations.unwrap_or(7);
        for (i, item) in self.perimeter.iter().enumerate() {
            let edge = item.target.get(x.c)?.obj("Edges")?.item(item.edge)?;
            let neighbors = edge.obj("Faces")?;
            ensure!(neighbors.int("Count")? == 1, "Use only free edges");
            if self.supports.contains(&(i as i32 + 1)) {
                let face = neighbors.item(1)?;
                let eval = edge.obj("Evaluator")?;
                let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
                let length = eval.length_mm(lo, hi)?;
                ensure!(length > 1e-5, "Degenerate support edge");
                for k in 1..=count {
                    let t = eval.parameter_at_mm(lo, length * k as f64 / (count + 1) as f64)?;
                    let p = eval.curve_value(t, false)?;
                    stations.push((i + 1, Jet::read(&face, p)?));
                }
            }
            chain.call("Add", vec![edge.as_arg()])?;
            edges.push(edge);
        }
        let coll = x.features()?.obj("BoundaryPatchFeatures")?;
        let def = coll.make("CreateBoundaryPatchDefinition", vec![])?;
        let path = def
            .obj("BoundaryPatchLoops")?
            .make("Add", vec![chain.as_arg()])?;
        for (i, e) in edges.iter().enumerate() {
            let code = if self.supports.contains(&(i as i32 + 1)) {
                63491
            } else {
                63489
            };
            path.call("SetBoundaryCondition", vec![e.as_arg(), code.into()])?;
            ensure!(
                i32::try_from(&path.call("GetBoundaryCondition", vec![e.as_arg()])?)? == code,
                "Native G2 condition not retained"
            );
        }
        let feature = coll.make("Add", vec![def.as_arg()])?;
        let mut result = finish_feature(feature.clone(), &self.name)?;
        let output = feature.obj("Faces")?;
        ensure!(
            output.int("Count")? == 1,
            "Expected a single G2 extension face"
        );
        let face = output.item(1)?;
        let mut rows = vec![];
        for (support, sample) in stations {
            let q = xyz(&face.make("GetClosestPointTo", vec![x.p3(sample.point)?.as_arg()])?)?;
            let other = Jet::read(&face, q)?;
            let [d, deg, k] = sample.error(&other);
            ensure!(
                d <= self.position_mm && deg <= self.normal_degrees && k <= self.curvature_per_mm,
                "G2 check failed on support {support}: position {d} mm, normal {deg} deg, curvature {k} per mm"
            );
            rows.push(json!({"support":support,"point_mm":sample.point,"distance_mm":d,"normal_degrees":deg,"curvature_error_per_mm":k}));
        }
        result["samples"] = json!(rows);
        result["scope"] = json!(
            "Native boundary patch, verified at interior stations on the designated rail. No claim for gaps between samples."
        );
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn curvature_handles_skewed_charts_and_normal_flips() -> Result<()> {
        let n = [0., 0., 1.];
        let u = [1., 0., 0.];
        let v = [0., 1., 0.];
        let jet = |n, u, v, second| -> Result<Jet> {
            Ok(Jet {
                point: [0.; 3],
                n,
                tensor: shape(n, u, v, second)?,
            })
        };
        let a = jet(n, u, v, [[0., 0., 0.2], [0.; 3], [0., 0., 0.1]])?;
        // Change chart to [2u, u + 3v] and flip the face normal.
        let b = jet(
            n.map(|x| -x),
            [2., 0., 0.],
            [1., 3., 0.],
            [[0., 0., 0.8], [0., 0., 0.4], [0., 0., 1.1]],
        )?;
        let c = jet(n, v, u, [[0., 0., 0.2], [0.; 3], [0., 0., 0.1]])?;
        assert!(a.error(&b)[2] < 1e-12);
        assert!(a.error(&c)[2] > 0.1);
        assert!(shape(n, u, u, [[0.; 3]; 3]).is_err());
        let opposite = principal_tensor(n, u, [-0.2, -0.1])?;
        assert_eq!(oriented(opposite, a.tensor), Some(a.tensor));
        assert_eq!(oriented(opposite, c.tensor), None);
        assert_eq!(oriented(opposite, [[0.; 3]; 3]), None);
        Ok(())
    }
}
