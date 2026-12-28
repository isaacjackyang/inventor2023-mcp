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

impl Array {
    fn uv_flags(&self) -> Result<[bool; 2]> {
        use windows::Win32::System::Ole::SafeArrayGetVartype;
        // SAFETY: this owned array must contain exactly two Automation
        // booleans. Copy both while locked, without retaining the data pointer.
        unsafe {
            ensure!(
                !self.0.is_null()
                    && SafeArrayGetDim(self.0) == 1
                    && SafeArrayGetVartype(self.0)? == VT_BOOL
                    && (*self.0).cbElements as usize == std::mem::size_of::<VARIANT_BOOL>()
                    && i64::from(SafeArrayGetUBound(self.0, 1)?)
                        - i64::from(SafeArrayGetLBound(self.0, 1)?)
                        == 1,
                "Invalid U/V flag array"
            );
            let mut data = std::ptr::null_mut();
            SafeArrayAccessData(self.0, &mut data)?;
            let pair = data.cast::<[VARIANT_BOOL; 2]>().read_unaligned();
            SafeArrayUnaccessData(self.0)?;
            Ok(pair.map(|flag| flag.0 != 0))
        }
    }
}

impl Obj {
    /// Create a transient tensor-product surface from the supplied raw pole
    /// layout (mm). Caller verifies the native net and evaluator before use.
    pub(crate) fn open_sheet_support(
        &self,
        orders: [usize; 2],
        poles: &[[f64; 3]],
        knots: &[Vec<f64>; 2],
        weights: &[f64],
    ) -> Result<Self> {
        let mut n = 1;
        for i in 0..2 {
            ensure!(
                (2..=32).contains(&orders[i])
                    && (2 * orders[i]..=4096 + orders[i]).contains(&knots[i].len()),
                "Invalid surface dimensions"
            );
            n *= knots[i].len() - orders[i];
        }
        ensure!(
            n <= 4096 && n == weights.len() && n == poles.len(),
            "Invalid surface point count"
        );
        let mut order = Array(unsafe { SafeArrayCreateVector(VT_I4, 0, 2) });
        let mut periodic = Array(unsafe { SafeArrayCreateVector(VT_BOOL, 0, 2) });
        ensure!(
            !order.0.is_null() && !periodic.0.is_null(),
            "Cannot allocate order or periodicity flags"
        );
        // Two VT_I4 and two VT_BOOL slots are owned by these arrays.
        // Initialize nonperiodic flags explicitly, then unlock before Invoke.
        unsafe {
            let mut data = std::ptr::null_mut();
            SafeArrayAccessData(order.0, &mut data)?;
            data.cast::<[i32; 2]>()
                .write_unaligned(orders.map(|v| v as i32));
            SafeArrayUnaccessData(order.0)?;
            SafeArrayAccessData(periodic.0, &mut data)?;
            data.cast::<[VARIANT_BOOL; 2]>()
                .write_unaligned([VARIANT_BOOL(0); 2]);
            SafeArrayUnaccessData(periodic.0)?;
        }
        let cm = poles.iter().flatten().map(|v| v / 10.).collect::<Vec<_>>();
        let mut points = Array::doubles(&cm)?;
        let mut u = Array::doubles(&knots[0])?;
        let mut v = Array::doubles(&knots[1])?;
        let mut w = Array::doubles(weights)?;
        // Each BYREF argument is backed by distinct storage until Invoke returns.
        unsafe {
            self.make(
                "CreateBSplineSurface",
                vec![
                    order.byref(VT_I4),
                    points.byref(VT_R8),
                    u.byref(VT_R8),
                    v.byref(VT_R8),
                    w.byref(VT_R8),
                    periodic.byref(VT_BOOL),
                ],
            )
        }
    }
    pub(crate) fn surface_control_net(&self) -> Result<SurfaceNet> {
        Ok(self.surface_arrays(false)?.0)
    }

    pub(crate) fn exchange_surface(&self) -> Result<(SurfaceNet, [bool; 2])> {
        let (net, closed) = self.surface_arrays(true)?;
        Ok((net, closed.uv_flags()?))
    }
    fn surface_arrays(&self, for_mapping: bool) -> Result<(SurfaceNet, Array)> {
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
        // Allow larger control nets for interchange. Preserve the stricter
        // quality checker limits and reject unsupported compact bases.
        let (max_order, max_dim, max_count) = if for_mapping {
            (32, 4096, 65_536)
        } else {
            (12, 512, 4096)
        };
        for k in 0..2 {
            ensure!(
                (2..=max_order).contains(&order[k])
                    && (order[k]..=max_dim).contains(&dims[k])
                    && nk[k] == dims[k] + order[k],
                "Unsupported surface basis, order {order:?}, dimensions {dims:?}, knots {nk:?}"
            );
        }
        let count = dims[0] * dims[1];
        ensure!(count <= max_count, "More than {max_count} surface poles");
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
        Ok((
            SurfaceNet {
                order,
                dims,
                points_cm,
                weights,
                knots: [u.numbers(nk[0])?, v.numbers(nk[1])?],
            },
            closed,
        ))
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
        let (_, hits) = self.first_intersection(origin, direction)?;
        ensure!(hits.int("Count")? > 0, "No native boundary intersection");
        hits.item(1)
    }

    /// Preserve the paired native entity and point. At a silhouette Inventor
    /// can return an edge or vertex instead of a face.
    pub(crate) fn nearest_ray_hit(
        &self,
        origin: &Obj,
        direction: &Obj,
    ) -> Result<Option<(Obj, Obj)>> {
        let (found, hits) = self.first_intersection(origin, direction)?;
        let count = hits.int("Count")?;
        if count == 0 {
            return Ok(None);
        }
        let entities = found.context("Missing native ray entities")?;
        ensure!(
            entities.int("Count")? == count,
            "Mismatched native ray hits"
        );
        Ok(Some((entities.item(1)?, hits.item(1)?)))
    }

    fn first_intersection(&self, origin: &Obj, direction: &Obj) -> Result<(Option<Obj>, Obj)> {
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
        Ok((found.map(Self), hits))
    }
}
