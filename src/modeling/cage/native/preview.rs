//! Read-only changes to the explicit rational support of a B-rep face.
use super::*;
request!(CarrierPreview {
    /// SHA-256 of the unchanged support, as returned by output_face.
    carrier_sha256:String,
    /// Up to 256 distinct poles at zero-based [u,v] indices.
    edits:Vec<CarrierEdit>,
    /// 1-256 relative parameter pairs in [0,1]^2 on the untrimmed carrier.
    samples_uv:Vec<P2>
});
request!(CarrierEdit {
    index_uv:[usize;2],
    /// Absolute unweighted position in part coordinates.
    point_mm:Option<P3>,
    /// Absolute, positive rational weight.
    weight:Option<f64>
});

pub(super) struct Net<'a> {
    pub order: [usize; 2],
    pub dims: [usize; 2],
    pub closed: [bool; 2],
    pub knots: &'a [Vec<f64>; 2],
    pub poles: Vec<P3>,
    pub weights: Vec<f64>,
}

// Nonzero Cox-de Boor functions at a clamped parameter. At a repeated
// internal knot use the span to its right. At 1 use the final left limit.
fn basis(k: &[f64], n: usize, order: usize, t: f64) -> Result<(usize, Vec<f64>)> {
    ensure!((0.0..=1.0).contains(&t), "Invalid relative UV");
    let degree = order - 1;
    let (lo, hi) = (k[degree], k[n]);
    ensure!(
        lo < hi
            && (hi - lo).is_finite()
            && k[0] == lo
            && k[n + degree] == hi
            && k[order] > lo
            && k[n - 1] < hi,
        "Preview requires an open, clamped basis"
    );
    let x = if t == 1. {
        hi
    } else {
        (hi - lo).mul_add(t, lo).min(hi)
    };
    let span = k[..n].partition_point(|v| *v <= x) - 1;
    let mut b = vec![0.; order];
    b[0] = 1.;
    for j in 1..order {
        let mut carry = 0.;
        for (r, w) in b.iter_mut().enumerate().take(j) {
            let (a, z) = (k[span + 1 + r - j], k[span + 1 + r]);
            ensure!(a < z, "Degenerate span");
            let next = *w * ((x - a) / (z - a));
            *w = carry + *w * ((z - x) / (z - a));
            carry = next;
        }
        b[j] = carry;
    }
    ensure!(
        (b.iter().sum::<f64>() - 1.).abs() < 1e-10,
        "Ill-conditioned carrier"
    );
    Ok((span - degree, b))
}

impl Net<'_> {
    pub(super) fn evaluate(&self, uv: P2) -> Result<P3> {
        let f = |i: usize| basis(&self.knots[i], self.dims[i], self.order[i], uv[i]);
        let (u, bu) = f(0)?;
        let (v, bv) = f(1)?;
        let mut sum = 0.;
        let mut p = [0.; 3];
        for (i, a) in bu.iter().enumerate() {
            for (j, b) in bv.iter().enumerate() {
                let idx = (u + i) * self.dims[1] + v + j;
                let w = *a * *b * self.weights[idx];
                sum += w;
                for (x, y) in p.iter_mut().zip(self.poles[idx]) {
                    *x += y * w;
                }
            }
        }
        ensure!(
            sum.is_finite() && sum > 0.,
            "Invalid homogeneous denominator"
        );
        let xyz = p.map(|x| x / sum);
        ensure!(xyz.iter().all(|x| x.is_finite()), "Invalid evaluation");
        Ok(xyz)
    }

    pub fn preview(&mut self, q: CarrierPreview, digest: &str) -> Result<Value> {
        ensure!(q.carrier_sha256 == digest, "Stale carrier");
        ensure!(
            self.closed == [false, false],
            "Closed or periodic seams are not supported"
        );
        ensure!(
            (1..=256).contains(&q.edits.len()) && (1..=256).contains(&q.samples_uv.len()),
            "Use 1-256 edits and 1-256 UV samples"
        );
        for p in &self.poles {
            coord(*p)?;
        }
        let before = q
            .samples_uv
            .iter()
            .map(|&uv| self.evaluate(uv))
            .collect::<Result<Vec<_>>>()?;
        let mut seen = BTreeSet::new();
        for e in q.edits {
            let [u, v] = e.index_uv;
            let [m, n] = self.dims;
            ensure!(
                u < m && v < n && seen.insert((u, v)),
                "Invalid or repeated pole"
            );
            let i = u * n + v;
            ensure!(
                e.point_mm.is_some() || e.weight.is_some(),
                "Provide an absolute point or weight"
            );
            if let Some(p) = e.point_mm {
                coord(p)?;
                self.poles[i] = p;
            }
            if let Some(w) = e.weight {
                ensure!((1e-9..=1e9).contains(&w), "Weight outside [1e-9,1e9]");
                self.weights[i] = w;
            }
        }
        let mut rows = vec![];
        let mut max = 0_f64;
        for (uv, p) in q.samples_uv.into_iter().zip(before) {
            let after = self.evaluate(uv)?;
            let d = distance(p, after);
            max = max.max(d);
            rows.push(json!({"uv":uv,"before_mm":p,"after_mm":after,"distance_mm":d}));
        }
        Ok(
            json!({"source_sha256":digest,"poles_mm":self.poles,"weights":self.weights,
         "samples":rows,"max_sample_distance_mm":max,"applied":false,
         "scope":"Untrimmed rational B-spline with original basis. Sample distances only. No topology or native Freeform edits."}),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn seams_and_rational_blend() -> Result<()> {
        let k = [0., 0., 0., 0.3, 0.3, 1., 1., 1.];
        assert_eq!(basis(&k, 5, 3, 0.3)?, (2, vec![1., 0., 0.]));
        assert_eq!(basis(&k, 5, 3, 1.)?, (2, vec![0., 0., 1.]));
        assert!(basis(&k, 5, 3, -0.1).is_err());
        let knots = [vec![2., 2., 4., 4.], vec![-1., -1., 2., 2.]];
        let mut net = Net {
            order: [2, 2],
            dims: [2, 2],
            closed: [false; 2],
            knots: &knots,
            poles: vec![[0.; 3], [0., 1., 0.], [1., 0., 0.], [1., 1., 0.]],
            weights: vec![1.; 4],
        };
        let r = net.preview(
            CarrierPreview {
                carrier_sha256: "test".into(),
                edits: vec![CarrierEdit {
                    index_uv: [1, 0],
                    point_mm: Some([1., 0., 2.]),
                    weight: Some(3.),
                }],
                samples_uv: vec![[0.5, 0.5], [1., 0.]],
            },
            "test",
        )?;
        assert_eq!(r["samples"][0]["after_mm"], json!([4. / 6., 1. / 3., 1.]));
        assert_eq!(r["samples"][1]["after_mm"], json!([1., 0., 2.]));
        Ok(())
    }
}
