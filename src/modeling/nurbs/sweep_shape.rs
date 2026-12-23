//! A clamped, open spline in assembly coordinates. The stored order follows
//! the sweep, even when the underlying sketch entity is traversed backwards.
use super::*;
use crate::com::SplineData;
use serde::Serialize;
mod sweep_guide;

#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
pub struct SplineGeometry {
    order: i32,
    /// Assembly XYZ, millimetres, ordered along the selected path or rail.
    pub(in crate::modeling) poles_mm: Vec<P3>,
    knots: Vec<f64>,
    weights: Vec<f64>,
    /// Unit normal of the source assembly sketch.
    plane_normal: P3,
}

// Positive B-spline basis products form a partition of unity. After an
// exact knot insertion, compare the rational result to the polynomial
// with the same control net via the existing common-basis bound.
fn polynomial(requested: &Curve<3>, tolerance: f64) -> Result<(Curve<3>, Value)> {
    ensure!(
        (1e-6..=1e3).contains(&tolerance),
        "Use an explicit polynomial tolerance from 0.000001 to 1000 mm"
    );
    ensure!(
        requested.weights.iter().any(|w| *w != requested.weights[0]),
        "Polynomial conversion requires nonuniform weights"
    );
    let mut refined = requested.clone();
    loop {
        let mut flat = refined.clone();
        flat.weights.fill(1.);
        let bound = refined.same_basis_bound(&flat)?;
        // Reserve room for floating-point error across the refinements.
        let padding = 1e-9 + refined.poles.iter().map(|p| norm(*p)).fold(0., f64::max) * 1e-12;
        if bound + padding <= tolerance {
            let report = json!({"tolerance_mm":tolerance,"bound_mm":bound+padding,
                "target_length_mm":arc::Table::build(requested)?.total,
                "inserted_knots":refined.count()-requested.count(),
                "target":requested.definition()["spatial"],
                "comparison":requested.compare(&flat)?});
            return Ok((flat, report));
        }
        let mut midpoints = vec![];
        for interval in refined.knots.windows(2) {
            let [a, b] = [interval[0], interval[1]];
            if a < b {
                let mid = a + 0.5 * (b - a);
                ensure!(
                    mid > a && mid < b,
                    "Insufficient precision to refine knot interval"
                );
                midpoints.push(mid);
            }
        }
        ensure!(
            !midpoints.is_empty() && refined.count() + midpoints.len() <= 256,
            "Cannot certify the requested tolerance within 256 poles"
        );
        for mid in midpoints {
            refined = refined.inserted(mid)?;
        }
    }
}

impl SplineGeometry {
    pub(in crate::modeling) fn read(entity: &Obj) -> Result<Self> {
        let g = entity.obj("Geometry3d")?;
        let data = g.spline_data()?;
        ensure!(
            !data.closed && !data.periodic,
            "Select an open, nonperiodic spline"
        );
        let plane = entity.obj("Parent")?.obj("PlanarEntityGeometry")?;
        let normal = plane.obj("Normal")?;
        let shape = Self {
            order: data.order,
            weights: data
                .weights
                .unwrap_or_else(|| vec![1.; data.poles_mm.len()]),
            poles_mm: data.poles_mm,
            knots: data.knots,
            plane_normal: select::unit([
                normal.number("X")?,
                normal.number("Y")?,
                normal.number("Z")?,
            ])?,
        };
        shape.curve()?.audit(&g, &[0.25, 0.5, 0.75], false)?;
        Ok(shape)
    }
    fn curve(&self) -> Result<Curve<3>> {
        let c = Curve::expand(
            self.order,
            &self.poles_mm,
            &self.knots,
            Some(&self.weights),
            false,
        )?;
        ensure!(
            (norm(self.plane_normal) - 1.).abs() < 1e-7,
            "Expected unit sketch plane normal"
        );
        for p in &self.poles_mm {
            ensure!(
                select::dot(select::sub(*p, self.poles_mm[0]), self.plane_normal).abs() < 1e-6,
                "Control point leaves the assembly sketch plane"
            );
        }
        Ok(c)
    }
    pub(in crate::modeling) fn validate(&self, start: P3, end: P3, length: f64) -> Result<()> {
        let c = self.curve()?;
        let [a, b] = c.endpoints()?;
        ensure!(
            distance(a, start) < 1e-6 && distance(b, end) < 1e-6,
            "Spline endpoints do not match the oriented segment"
        );
        let exact = arc::Table::build(&c)?.total;
        ensure!(
            (exact - length).abs() < 1e-5 + 1e-8 * exact,
            "Spline length differs from the integrated span lengths"
        );
        Ok(())
    }
    pub(in crate::modeling) fn reverse(&mut self) {
        self.poles_mm.reverse();
        self.weights.reverse();
        if let (Some(&lo), Some(&hi)) = (self.knots.first(), self.knots.last()) {
            self.knots.reverse();
            for k in &mut self.knots {
                *k = lo + (hi - *k);
            }
        }
    }
    fn arrays(&self) -> SplineData {
        SplineData {
            order: self.order,
            poles_mm: self.poles_mm.clone(),
            knots: self.knots.clone(),
            weights: Some(self.weights.clone()),
            periodic: false,
            closed: false,
            planar: true,
        }
    }
    pub(in crate::modeling) fn matches(&self, other: &Self) -> bool {
        distance(self.plane_normal, other.plane_normal) < 1e-7
            && live::verify_arrays(&self.arrays(), &other.arrays()).is_ok()
    }
    pub(in crate::modeling) fn revise(
        &self,
        edits: &[NurbsOp],
        keep_tangents: bool,
        polynomial_tolerance: Option<f64>,
    ) -> Result<(Self, f64, Value)> {
        let before = self.curve()?;
        let (requested, removals) = before.traced_edits(edits)?;
        let (after, conversion) = if let Some(tol) = polynomial_tolerance {
            let (out, v) = polynomial(&requested, tol)?;
            (out, Some(v))
        } else {
            (requested, None)
        };
        let result = Self {
            order: self.order,
            poles_mm: after.poles.clone(),
            knots: after.knots.clone(),
            weights: after.weights.clone(),
            plane_normal: self.plane_normal,
        };
        result.curve()?;
        ensure!(
            !self.matches(&result),
            "No change to the normalized spline definition"
        );
        let [s, t] = before.endpoints()?;
        let [u, v] = after.endpoints()?;
        ensure!(
            distance(s, u) < 1e-7 && distance(t, v) < 1e-7,
            "Keep both existing sketch endpoints"
        );
        let tangents = |p: &[P3]| -> Result<[P3; 2]> {
            let n = p.len();
            Ok([
                select::unit(select::sub(p[1], p[0]))?,
                select::unit(select::sub(p[n - 1], p[n - 2]))?,
            ])
        };
        let old = tangents(&self.poles_mm)?;
        let new = tangents(&result.poles_mm)?;
        let angles: [f64; 2] = std::array::from_fn(|i| {
            let chord = distance(old[i], new[i]);
            2. * (0.5 * chord).min(1.).asin().to_degrees()
        });
        ensure!(
            !keep_tangents || angles.iter().all(|&v| v < 1e-5),
            "Preserve endpoint tangent directions or explicitly release them"
        );
        let mut report = before.compare(&after)?;
        if let Some(v) = conversion {
            report["polynomial"] = v;
        }
        report["requires_native_weights"] =
            json!(result.weights.iter().any(|w| *w != result.weights[0]));
        report["tangent_change_deg"] = json!(angles);
        report["removals"] = json!(removals);
        let length = arc::Table::build(&after)?.total;
        Ok((result, length, report))
    }
    pub(in crate::modeling) fn sketch_geometry(&self, points: Vec<P2>, tg: &Obj) -> Result<Obj> {
        ensure!(
            points.len() == self.poles_mm.len(),
            "Incomplete projected spline"
        );
        let input = Nurbs {
            order: self.order,
            poles_mm: points,
            knots: self.knots.clone(),
            weights: Some(self.weights.clone()),
            periodic: None,
            require_native_periodic: None,
        };
        input.create(tg)
    }
}
