//! One exact period is represented by extending the first degree-many
//! homogeneous control points and the neighboring knot intervals.
//! Never close a curve by drawing a chord or by fitting a sampled polyline.
use super::*;
mod arc;
mod periodic;
mod section;
pub use section::*;
mod control_knots;
pub use control_knots::*;
mod join;
pub(super) use join::{combine_beziers, join_splines};
mod linked;
mod live;
mod reduction;
mod refine;
pub use linked::*;
mod segment;
pub(super) mod sweep_shape;
pub use live::*;
pub use refine::*;
pub use segment::*;
use select::{distance, norm};

macro_rules! nurbs_input {
    ($name:ident, $point:ty, $dim:literal)=>{
        request!($name{
            order:i32,poles_mm:Vec<$point>,
            /// Clamped: poles + order knots. Periodic: one cycle with poles + 1 breakpoints. Omit for uniform periodic knots.
            #[serde(default)]
            knots:Vec<f64>,
            weights:Option<Vec<f64>>,
            /// Supply each control point once. A full exact cycle is stored as a closed fixed spline.
            periodic:Option<bool>,
            /// When periodic=true request native periodic storage on creation and require the flag, seam derivatives and basis to survive readback.
            require_native_periodic:Option<bool>
        });
        impl $name {
            fn expand(&self)->Result<Curve<$dim>>{
                ensure!(self.require_native_periodic!=Some(true)||self.periodic==Some(true),"require_native_periodic requires periodic=true");
                Curve::expand(self.order,&self.poles_mm,&self.knots,self.weights.as_deref(),self.periodic.unwrap_or(false))
            }
            pub(super) fn compact(&self)->Result<Value>{Ok(self.expand()?.definition())}
            pub(super) fn validate(&self)->Result<usize>{Ok(self.expand()?.poles.len())}
            pub(super) fn create(&self,tg:&Obj)->Result<Obj>{
                let data=self.expand()?;
                let strict=self.require_native_periodic.unwrap_or(false);
                let g=data.create_checked(tg,strict)?;
                data.verify_checked(&g,strict,&[],false)?;
                Ok(g)
            }
            pub(super) fn verify(&self,g:&Obj)->Result<Value>{
                self.expand()?.verify_checked(g,self.require_native_periodic.unwrap_or(false),&[],false)
            }
        }
    }
}
nurbs_input!(Nurbs, P2, 2);
nurbs_input!(Nurbs3d, P3, 3);
request!(NurbsPlan{
    planar:Option<Nurbs>,spatial:Option<Nurbs3d>,
    /// Fractions from 0 through 1, monotonically increasing. Defaults to quarters.
    fractions:Option<Vec<f64>>,
    /// False samples the knot parameter. True samples arc length.
    by_length:Option<bool>
});
#[derive(Clone)]
struct Curve<const N: usize> {
    order: usize,
    poles: Vec<[f64; N]>,
    knots: Vec<f64>,
    weights: Vec<f64>,
    periodic: bool,
}
impl<const N: usize> Curve<N> {
    fn expand(
        order: i32,
        pts: &[[f64; N]],
        input: &[f64],
        w: Option<&[f64]>,
        periodic: bool,
    ) -> Result<Self> {
        let n = pts.len();
        check::chain(pts, if periodic { 3 } else { 2 })?;
        let order = order as usize;
        ensure!(
            (2..=n.min(16)).contains(&order),
            "Order must be 2-16 and at most the pole count"
        );
        let deg = order - 1;
        let mut weights = match w {
            None => vec![1.; n],
            Some(values) => {
                ensure!(
                    values.len() == n && values.iter().all(|v| (1e-9..=1e9).contains(v)),
                    "Provide one positive weight per pole"
                );
                values.to_vec()
            }
        };
        let mut poles = pts.to_vec();
        let expected = if periodic { n + 1 } else { n + order };
        let mut k = if periodic && input.is_empty() {
            (0..=n).map(|i| i as f64).collect()
        } else {
            ensure!(input.len() == expected, "Expected {expected} knots");
            input.to_vec()
        };
        ensure!(
            k.iter().all(|x| x.abs() <= 1e9) && k.windows(2).all(|p| p[0] <= p[1]),
            "Expected finite nondecreasing knots"
        );
        if periodic {
            check::distinct(pts[0], pts[n - 1]).context("Do not repeat the seam pole")?;
            ensure!(
                k[0] < k[1] && k[n - 1] < k[n],
                "Periodic seam knots must be simple"
            );
            let period = k[n] - k[0];
            let mut full = Vec::with_capacity(n + 2 * deg + 1);
            full.extend(k[n - deg..n].iter().map(|u| u - period));
            full.extend_from_slice(&k);
            full.extend(k[1..=deg].iter().map(|u| u + period));
            ensure!(
                full[deg - 1] < k[0] && full[n + deg + 1] > k[n],
                "Insufficient precision at seam"
            );
            k = full;
            poles.extend_from_slice(&pts[..deg]);
            weights.extend_from_within(..deg);
        } else {
            ensure!(
                k[0] == k[deg] && k[n] == k[n + deg] && k[0] < k[order] && k[n - 1] < k[n],
                "Expected a clamped non-periodic spline"
            );
        }
        ensure!(
            k[order..poles.len()].windows(order).all(|s| s[0] != s[deg]),
            "Interior knot multiplicity must be below order"
        );
        Ok(Self {
            order,
            poles,
            knots: k,
            weights,
            periodic,
        })
    }
    fn geometry(&self, tg: &Obj) -> Result<Obj> {
        // Inventor 2023 clamps extended knot vectors internally. That path
        // consumes homogeneous XYZ, whereas its already-clamped path takes
        // ordinary coordinates. Keep the public and de Boor inputs Cartesian.
        if self.periodic {
            let homogeneous = self
                .poles
                .iter()
                .zip(&self.weights)
                .map(|(pt, w)| pt.map(|x| x * w))
                .collect::<Vec<_>>();
            return tg.spline(self.order as i32, &homogeneous, &self.knots, &self.weights);
        }
        tg.spline(self.order as i32, &self.poles, &self.knots, &self.weights)
    }
    fn domain(&self) -> (f64, f64) {
        (self.knots[self.order - 1], self.knots[self.poles.len()])
    }
    // Rational de Boor evaluation in homogeneous coordinates, independent of Inventor.
    fn value(&self, u: f64) -> Result<P3> {
        let deg = self.order - 1;
        let k = &self.knots;
        let span = k
            .partition_point(|v| *v <= u)
            .saturating_sub(1)
            .clamp(deg, self.poles.len() - 1);
        let mut data = [[0.; 4]; 16];
        for (j, d) in data[..=deg].iter_mut().enumerate() {
            let i = span - deg + j;
            let w = self.weights[i];
            for (v, p) in d[..N].iter_mut().zip(self.poles[i]) {
                *v = w * p;
            }
            d[3] = w;
        }
        for level in 1..=deg {
            for j in (level..=deg).rev() {
                let i = span - deg + j;
                let den = k[i + self.order - level] - k[i];
                ensure!(den > 0., "Degenerate knot span");
                let a = (u - k[i]) / den;
                data[j] = std::array::from_fn(|q| (1. - a) * data[j - 1][q] + a * data[j][q]);
            }
        }
        let z = data[deg];
        ensure!(z[3] > 0., "Zero rational denominator");
        Ok([z[0] / z[3], z[1] / z[3], z[2] / z[3]])
    }
    fn audit(&self, g: &Obj, fractions: &[f64], by_length: bool) -> Result<Value> {
        let ([order, count, knots], [rational, native_periodic, closed, planar]) =
            g.spline_header(N == 3)?;
        let e = g.obj("Evaluator")?;
        let [a, b] = e.out_numbers::<2>("GetParamExtents")?;
        ensure!(b > a, "Invalid native spline domain");
        let length = e.length_mm(a, b)?;
        ensure!(length.is_finite() && length > 1e-6, "Degenerate NURBS");
        let pos = |t| -> Result<P3> {
            if N == 3 {
                e.curve_value(t, false)
            } else {
                let [x, y] = e.curve_point2(t)?;
                Ok([x, y, 0.])
            }
        };
        let gap = distance(pos(a)?, pos(b)?);
        ensure!(!self.periodic || gap <= 1e-5, "Periodic seam gap {gap} mm");
        let (start, end) = self.domain();
        let mut worst = 0_f64;
        let mut checked = 0;
        let mut check = |u: f64, t: f64| -> Result<P3> {
            let native = pos(t)?;
            let err = distance(native, self.value(u)?);
            ensure!(
                err <= 1e-5 + norm(native) * 1e-10,
                "Native spline differs by {err} mm at {u}"
            );
            worst = worst.max(err);
            checked += 1;
            Ok(native)
        };
        check(start, a)?;
        check(end, b)?;
        for pair in self.knots[self.order - 1..=self.poles.len()].windows(2) {
            if pair[0] == pair[1] {
                continue;
            }
            let u = (pair[0] + pair[1]) * 0.5;
            check(u, a + (b - a) * ((u - start) / (end - start)))?;
        }
        let mut samples = Vec::new();
        for &f in fractions {
            let t = if f == 0. {
                a
            } else if f == 1. {
                b
            } else if by_length {
                e.parameter_at_mm(a, length * f)?
            } else {
                a + (b - a) * f
            };
            ensure!((a..=b).contains(&t), "Invalid sample parameter");
            let u = if f == 1. {
                end
            } else {
                start + (end - start) * ((t - a) / (b - a))
            };
            let p = check(u, t)?;
            let s = if f == 0. { 0. } else { e.length_mm(a, t)? };
            if by_length {
                ensure!(
                    (s - length * f).abs() < 1e-5 + 1e-6 * length,
                    "Native length inversion failed"
                );
            }
            samples.push(json!({"fraction":f,"parameter":u,"distance_mm":s,"point_mm":&p[..N]}));
        }
        Ok(
            json!({"dimensions":N,"order":order,"length_mm":length,"rational":rational,
            "periodic_input":self.periodic,"native_periodic":native_periodic,"native_closed":closed,
            "native_poles":count,"native_knots":knots,"planar":N==2||planar,"parameter_range":[start,end],
            "seam_gap_mm":gap,"samples":samples,"by_length":by_length,"verified_points":checked,"max_sample_error_mm":worst}),
        )
    }
}
pub fn nurbs_plan(p: NurbsPlan) -> Result<Value> {
    let fractions = p.fractions.as_deref().unwrap_or(&[0., 0.25, 0.5, 0.75, 1.]);
    ensure!(
        (1..=256).contains(&fractions.len())
            && fractions.iter().all(|f| (0.0..=1.0).contains(f))
            && fractions.windows(2).all(|pair| pair[1] > pair[0]),
        "Use 1-256 strictly increasing fractions in [0,1]"
    );
    let by_length = p.by_length.unwrap_or(false);
    let a = Obj::apprentice()?;
    let tg = a.obj("TransientGeometry")?;
    match (p.planar, p.spatial) {
        (Some(n), None) => {
            let data = n.expand()?;
            let strict = n.require_native_periodic.unwrap_or(false);
            data.verify_checked(
                &data.create_checked(&tg, strict)?,
                strict,
                fractions,
                by_length,
            )
        }
        (None, Some(n)) => {
            let data = n.expand()?;
            let strict = n.require_native_periodic.unwrap_or(false);
            data.verify_checked(
                &data.create_checked(&tg, strict)?,
                strict,
                fractions,
                by_length,
            )
        }
        _ => bail!("Provide exactly one of planar or spatial"),
    }
}

// Use the same clamped knot and pole checks as the fixed-spline tool.
pub(super) fn sample_trim(
    degree: usize,
    poles: &[P3],
    expanded: &[f64],
    knots: &[f64],
    intervals: usize,
) -> Result<Vec<P3>> {
    let curve = Curve::<3>::expand((degree + 1) as i32, poles, expanded, None, false)?;
    let mut points = Vec::new();
    for span in knots.windows(2) {
        for i in 0..intervals {
            points.push(curve.value(span[0] + (span[1] - span[0]) * i as f64 / intervals as f64)?);
        }
    }
    points.push(curve.value(curve.domain().1)?);
    Ok(points)
}
