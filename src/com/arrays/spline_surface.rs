//! Native unweighted Cartesian coordinates in centimetres. Keep the rational
//! weights separate so conversion to homogeneous millimetres can round out.
use super::*;
use windows::Win32::Foundation::VARIANT_BOOL;

pub(crate) struct SurfaceNet {
    pub order: [usize; 2],
    pub dims: [usize; 2],
    pub points_cm: Vec<f64>,
    pub weights: Vec<f64>,
    pub knots: [Vec<f64>; 2],
}

impl Obj {
    pub(crate) fn surface_control_net(&self) -> Result<SurfaceNet> {
        let empty = || Array(std::ptr::null_mut());
        let (mut order, mut poles, mut knots) = (empty(), empty(), empty());
        let (mut periodic, mut closed, mut plane) = (empty(), empty(), empty());
        let mut rational = VARIANT_BOOL::default();
        let mut planar = VARIANT_BOOL::default();
        let flag = |slot: &mut VARIANT_BOOL| {
            let mut v = V::default();
            // Synchronous dispatch below borrows a distinct fixed stack slot
            // for each flag. No VARIANT or SAFEARRAY raw pointer escapes.
            unsafe {
                let arg = &mut *v.Anonymous.Anonymous;
                arg.vt = VT_BOOL | VT_BYREF;
                arg.Anonymous.pboolVal = slot;
            }
            v
        };
        unsafe {
            self.call(
                "GetBSplineInfo",
                vec![
                    order.byref(VT_I4),
                    poles.byref(VT_I4),
                    knots.byref(VT_I4),
                    flag(&mut rational),
                    periodic.byref(VT_BOOL),
                    closed.byref(VT_BOOL),
                    flag(&mut planar),
                    plane.byref(VT_R8),
                ],
            )?;
        }
        let pair = |a: &Array| -> Result<[usize; 2]> {
            let v = a.numbers::<i32>(2)?;
            Ok([v[0].try_into()?, v[1].try_into()?])
        };
        let (order, dims, nk) = (pair(&order)?, pair(&poles)?, pair(&knots)?);
        for k in 0..2 {
            ensure!(
                (2..=12).contains(&order[k])
                    && (order[k]..=512).contains(&dims[k])
                    && nk[k] == dims[k] + order[k],
                "Unsupported surface basis"
            );
        }
        let count = dims[0] * dims[1];
        ensure!(count <= 4096, "More than 4096 surface poles");
        let (mut p, mut u, mut v, mut w) = (empty(), empty(), empty(), empty());
        // All four [out] array slots stay separately owned until copied.
        unsafe {
            self.call(
                "GetBSplineData",
                vec![
                    p.byref(VT_R8),
                    u.byref(VT_R8),
                    v.byref(VT_R8),
                    w.byref(VT_R8),
                ],
            )?;
        }
        let points_cm = p.numbers::<f64>(3 * count)?;
        let weights = if rational.0 != 0 {
            w.numbers::<f64>(count)?
        } else {
            vec![1.; count]
        };
        Ok(SurfaceNet {
            order,
            dims,
            points_cm,
            weights,
            knots: [u.numbers(nk[0])?, v.numbers(nk[1])?],
        })
    }
    pub(crate) fn param_on_face(&self, uv: [f64; 2]) -> Result<bool> {
        ensure!(
            uv.iter().all(|v| v.is_finite()),
            "Non-finite surface parameters"
        );
        let mut param = Array::doubles(&uv)?;
        // Valid for the synchronous property call only.
        let value = self.property_at("IsParamOnFace", vec![unsafe { param.byref(VT_R8) }])?;
        Ok(bool::try_from(&value)?)
    }

    pub(crate) fn inside_body_cm(&self, pt: [f64; 3]) -> Result<bool> {
        let mut p = Array::doubles(&pt)?;
        // Borrow the array until the synchronous property call returns.
        let value = self.property_at(
            "IsPointInside",
            vec![unsafe { p.byref(VT_R8) }, false.into()],
        )?;
        Ok(i32::try_from(&value)? == 30978) // kInsideContainment, not kOnContainment
    }

    pub(crate) fn nearest_ray_point(&self, origin: &Obj, direction: &Obj) -> Result<Obj> {
        let (mut found, mut locations) = (None, None);
        let byref = |slot: &mut Option<IDispatch>| {
            let mut arg = V::default();
            // Both [out] IDispatch** slots remain stationary and valid
            // through Invoke; Option drops any partial result on failure.
            unsafe {
                let inner = &mut *arg.Anonymous.Anonymous;
                inner.vt = VT_DISPATCH | VT_BYREF;
                inner.Anonymous.ppdispVal = slot;
            }
            arg
        };
        self.call(
            "FindUsingRay",
            vec![
                origin.as_arg(),
                direction.as_arg(),
                0.0.into(),
                byref(&mut found),
                byref(&mut locations),
                true.into(),
            ],
        )?;
        let hits = Self(locations.context("Missing ray intersection points")?);
        ensure!(hits.int("Count")? > 0, "No native boundary intersection");
        hits.item(1)
    }
}
