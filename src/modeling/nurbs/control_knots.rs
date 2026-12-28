//! Shape-preserving edits to native control splines. The evaluator's poles
//! and the editable sketch vertices are deliberately tracked separately.
use super::*;
mod native;
pub(super) use native::compact;
pub use native::{
    ControlShape, ControlWeightsCopy, FixedWeightsCopy, control_weights_copy, fixed_weights_copy,
    inspect_control_spline, probe_control_knots, reshape_control,
};

request!(ReadControlSpline {
    document_id: String,
    sketch: String,
    spatial: bool,
    /// One-based within the control point spline collection.
    index: i32
});
request!(ControlKnotPlan{
    /// The basis returned by inventor_inspect_control_spline.
    source:NurbsSource,
    /// Normalized parameter fractions, not distances. Order is preserved.
    fractions:Vec<f64>
});
request!(ControlKnotTrial{
    document_id:String,geometry_version:Option<String>,edit:ControlKnots
});
request!(ControlKnots{
    sketch:String,spatial:bool,index:i32,
    /// 1-32 normalized parameter positions strictly between 0 and 1, in application order.
    fractions:Vec<f64>,
    /// Mandatory unless the control spline was created in this build.
    fingerprint:Option<String>
});

fn positions(f: &[f64]) -> Result<()> {
    ensure!(
        (1..=32).contains(&f.len()) && f.iter().all(|v| *v > 0. && *v < 1.),
        "Use 1-32 parameter fractions strictly inside (0,1)"
    );
    Ok(())
}
impl ControlKnots {
    pub(in crate::modeling) fn group(&self) -> &'static str {
        if self.spatial { "path" } else { "sketch" }
    }
    pub(in crate::modeling) fn validate(&self, s: &mut check::Symbols) -> Result<()> {
        check::index(self.index)?;
        positions(&self.fractions)?;
        s.needs(self.group(), &self.sketch)?;
        if let Some(fp) = &self.fingerprint {
            ensure!(
                fp.len() == 64 && fp.bytes().all(|b| b.is_ascii_hexdigit()),
                "Invalid control spline fingerprint"
            );
        }
        if let Some(list) = s
            .control_counts
            .get_mut(&(self.group(), self.sketch.to_lowercase()))
        {
            let n = list
                .get_mut(self.index as usize - 1)
                .context("No such control spline in the new sketch")?;
            *n += self.fractions.len();
            ensure!(*n <= 256, "Too many control points after insertion");
        } else {
            ensure!(
                self.fingerprint.is_some(),
                "Inspect the existing control spline and provide its fingerprint"
            );
        }
        s.budget += self.fractions.len() * 8;
        Ok(())
    }
}

struct Sequence<const N: usize> {
    stages: Vec<Curve<N>>,
    insertions: Vec<Value>,
}
impl<const N: usize> Curve<N> {
    fn sequence(&self, fractions: &[f64]) -> Result<Sequence<N>> {
        positions(fractions)?;
        let (a, b) = self.domain();
        let mut stages = Vec::new();
        let mut insertions = Vec::new();
        for (i, &f) in fractions.iter().enumerate() {
            let start = stages.last().unwrap_or(self);
            let mut u = a + (b - a) * f;
            // Recover an existing interior knot when the normalized
            // coordinate loses a few ulps on conversion back to the domain.
            let mut snap = None;
            for &k in &start.knots[start.order..start.poles.len()] {
                if ((k - a) / (b - a) - f).abs() <= 8. * f64::EPSILON {
                    ensure!(snap.is_none_or(|x| x == k), "Ambiguous knot fraction");
                    snap = Some(k);
                }
            }
            if let Some(k) = snap {
                u = k
            }
            let next = start
                .inserted(u)
                .with_context(|| format!("Control knot {}", i + 1))?;
            let multiplicity = start.knots.iter().filter(|&&k| k == u).count();
            let point = self.value(u)?;
            insertions.push(json!({"fraction":f,"parameter":u,"point_mm":&point[..N],
                "multiplicity_before":multiplicity,"multiplicity_after":multiplicity+1,
                "pole_count":next.count()}));
            stages.push(next);
        }
        Ok(Sequence { stages, insertions })
    }
    fn knot_preview(&self, fractions: &[f64]) -> Result<Value> {
        let plan = self.sequence(fractions)?;
        let result = plan.stages.last().context("No insertions")?;
        let app = Obj::apprentice()?;
        let tg = app.obj("TransientGeometry")?;
        let before = self.audit(&self.geometry(&tg)?, fractions, false)?;
        let after = result.audit(&result.geometry(&tg)?, fractions, false)?;
        let delta = after["length_mm"].as_f64().unwrap() - before["length_mm"].as_f64().unwrap();
        Ok(
            json!({"before":before,"after":after,"insertions":plan.insertions,"result":result.definition(),
            "change":self.compare(result)?,"native_length_delta_mm":delta,"fractions":fractions,
            "scope":"B-spline basis and evaluated geometry. Editable sketch vertices and constraints require a native trial."}),
        )
    }
    // An affine reparameterization and a common weight scale are harmless.
    // Check every coefficient, including repeated knots and periodic padding.
    pub(super) fn matches_basis(&self, other: &Self) -> Result<()> {
        ensure!(
            self.order == other.order
                && self.periodic == other.periodic
                && self.poles.len() == other.poles.len()
                && self.knots.len() == other.knots.len(),
            "Unexpected order, topology, pole or knot count"
        );
        let (a, b) = self.domain();
        let (c, d) = other.domain();
        for (i, (&u, &v)) in self.knots.iter().zip(&other.knots).enumerate() {
            ensure!(
                ((u - a) / (b - a) - (v - c) / (d - c)).abs() <= 1e-10
                    && (i == 0 || (u == self.knots[i - 1]) == (v == other.knots[i - 1])),
                "Wrong knot or multiplicity at index {}",
                i + 1
            );
        }
        for (i, (p, q)) in self.poles.iter().zip(&other.poles).enumerate() {
            let dist = p
                .iter()
                .zip(q)
                .map(|(a, b)| (a - b).powi(2))
                .sum::<f64>()
                .sqrt();
            let w = self.weights[i] / self.weights[0];
            let z = other.weights[i] / other.weights[0];
            ensure!(
                dist <= 1e-6 && (w - z).abs() <= 1e-9 * w.max(z),
                "Unexpected pole or weight {}",
                i + 1
            );
        }
        Ok(())
    }
}

pub fn control_knot_plan(p: ControlKnotPlan) -> Result<Value> {
    match p.source {
        NurbsSource::Planar(n) => n.expand()?.knot_preview(&p.fractions),
        NurbsSource::Spatial(n) => n.expand()?.knot_preview(&p.fractions),
    }
}
