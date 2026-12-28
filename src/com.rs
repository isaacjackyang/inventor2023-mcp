//! Late-bound automation. All COM objects stay inside one STA call.
use anyhow::{Context, Result, ensure};
use std::mem::ManuallyDrop;
use windows::{
    Win32::System::{Com::*, Ole::GetActiveObject, Variant::*},
    core::{BSTR, GUID, Interface, PCWSTR, w},
};
pub type V = VARIANT;
pub struct Apartment;
// In-process Apprentice shares state even across STA threads. Production
// calls are serialized by Server::sta. Mirror that for native unit tests.
#[cfg(test)]
pub(crate) static APPRENTICE_TEST: std::sync::Mutex<()> = std::sync::Mutex::new(());
impl Apartment {
    pub fn enter() -> Result<Self> {
        unsafe { CoInitializeEx(None, COINIT_APARTMENTTHREADED).ok()? };
        Ok(Self)
    }
}
impl Drop for Apartment {
    fn drop(&mut self) {
        unsafe { CoUninitialize() }
    }
}

#[derive(Clone)]
pub struct Obj(IDispatch);

impl Obj {
    pub fn active() -> Result<Option<Self>> {
        let mut unknown = None;
        unsafe {
            let clsid = CLSIDFromProgID(w!("Inventor.Application")).context(
                "Inventor.Application is not registered. Check the Inventor 2023 installation.",
            )?;
            match GetActiveObject(&clsid, None, &mut unknown) {
                Err(e) if e.code().0 as u32 == 0x800401e3 => return Ok(None),
                other => other?,
            }
        }
        let app = Self(unknown.context("Missing COM object")?.cast()?);
        let major = app.obj("SoftwareVersion")?.int("Major")?;
        ensure!(
            major == 27,
            "Inventor COM major {major} detected. Only Inventor 2023 (27) is supported."
        );
        Ok(Some(app))
    }

    pub fn as_arg(&self) -> V {
        self.0.clone().into()
    }

    fn invoke(&self, name: &str, flags: DISPATCH_FLAGS, mut args: Vec<V>) -> Result<V> {
        let wide: Vec<_> = name.encode_utf16().chain([0]).collect();
        let mut id = 0;
        let mut result = V::default();
        let mut exception = EXCEPINFO::default();
        let mut bad_arg = u32::MAX;
        // Automation's DISPPARAMS stores arguments in reverse order.
        args.reverse();
        let mut params = DISPPARAMS {
            rgvarg: args.as_mut_ptr(),
            cArgs: args.len() as u32,
            ..Default::default()
        };
        let mut put = -3; // DISPID_PROPERTYPUT
        if flags == DISPATCH_PROPERTYPUT || flags == DISPATCH_PROPERTYPUTREF {
            params.cNamedArgs = 1;
            params.rgdispidNamedArgs = &mut put;
        }
        // All pointers refer to local buffers kept alive until Invoke returns.
        unsafe {
            self.0
                .GetIDsOfNames(&GUID::zeroed(), &PCWSTR(wide.as_ptr()), 1, 0x400, &mut id)
                .with_context(|| format!("Unknown Inventor member {name}"))?;
            let call = self.0.Invoke(
                id,
                &GUID::zeroed(),
                0x400,
                flags,
                &params,
                Some(&mut result),
                Some(&mut exception),
                Some(&mut bad_arg),
            );
            let description = ManuallyDrop::take(&mut exception.bstrDescription);
            ManuallyDrop::drop(&mut exception.bstrSource);
            ManuallyDrop::drop(&mut exception.bstrHelpFile);
            call.with_context(|| {
                format!(
                    "Inventor.{name} {description} (scode {:#x})",
                    exception.scode
                )
            })?;
        }
        Ok(result)
    }
    pub fn property_at(&self, name: &str, args: Vec<V>) -> Result<V> {
        self.invoke(name, DISPATCH_PROPERTYGET, args)
    }
    pub fn get(&self, name: &str) -> Result<V> {
        self.invoke(name, DISPATCH_PROPERTYGET, vec![])
    }
    pub fn set(&self, name: &str, value: impl Into<V>) -> Result<()> {
        self.invoke(name, DISPATCH_PROPERTYPUT, vec![value.into()])?;
        Ok(())
    }
    pub fn call(&self, name: &str, args: Vec<V>) -> Result<V> {
        self.invoke(name, DISPATCH_METHOD, args)
    }
    fn decode(v: &V, name: &str) -> Result<Self> {
        IDispatch::try_from(v)
            .or_else(|_| windows::core::IUnknown::try_from(v)?.cast())
            .map(Self)
            .with_context(|| format!("{name} returned no automation object"))
    }
    pub fn obj(&self, name: &str) -> Result<Self> {
        Self::decode(&self.get(name)?, name)
    }
    pub fn optional(&self, name: &str) -> Result<Option<Self>> {
        let v = self.get(name)?;
        // Inventor returns Nothing as VT_DISPATCH with a null pointer.
        if matches!(v.vt(), VT_NULL | VT_EMPTY)
            || (v.vt() == VT_DISPATCH
                && unsafe { v.Anonymous.Anonymous.Anonymous.pdispVal.is_none() })
        {
            return Ok(None);
        }
        Self::decode(&v, name).map(Some)
    }
    pub fn make(&self, name: &str, args: Vec<V>) -> Result<Self> {
        Self::decode(&self.call(name, args)?, name)
    }
    pub fn indexed(&self, name: &str, key: impl Into<V>) -> Result<Self> {
        Self::decode(
            &self.invoke(name, DISPATCH_PROPERTYGET, vec![key.into()])?,
            name,
        )
    }
    pub fn item(&self, key: impl Into<V>) -> Result<Self> {
        self.indexed("Item", key)
    }
    pub fn int(&self, name: &str) -> Result<i32> {
        Ok(i32::try_from(&self.get(name)?)?)
    }
    pub fn number(&self, name: &str) -> Result<f64> {
        Ok(f64::try_from(&self.get(name)?)?)
    }
    pub fn flag(&self, name: &str) -> Result<bool> {
        Ok(bool::try_from(&self.get(name)?)?)
    }
    pub fn text(&self, name: &str) -> Result<String> {
        Ok(BSTR::try_from(&self.get(name)?)?.to_string())
    }
}
impl Obj {
    pub fn end_of_assembly_features(&self) -> Result<bool> {
        let mut after: Option<IDispatch> = None;
        let mut before: Option<IDispatch> = None;
        let mut left = V::default();
        let mut right = V::default();
        // The 2023 type library declares After and Before as [out] IDispatch**.
        // Both Option slots outlive Invoke, including on a COM error.
        unsafe {
            let a = &mut *left.Anonymous.Anonymous;
            a.vt = VT_DISPATCH | VT_BYREF;
            a.Anonymous.ppdispVal = &mut after;
            let b = &mut *right.Anonymous.Anonymous;
            b.vt = VT_DISPATCH | VT_BYREF;
            b.Anonymous.ppdispVal = &mut before;
        }
        self.call("GetEndOfFeaturesPosition", vec![left, right])?;
        Ok(before.is_none())
    }

    pub fn proxy(&self, geometry: &Obj) -> Result<Self> {
        let mut out: Option<IDispatch> = None;
        let mut arg = V::default();
        // CreateGeometryProxy takes [out] IDispatch**. The pointee outlives Invoke.
        unsafe {
            let inner = &mut *arg.Anonymous.Anonymous;
            inner.vt = VT_DISPATCH | VT_BYREF;
            inner.Anonymous.ppdispVal = &mut out;
        }
        self.call("CreateGeometryProxy", vec![geometry.as_arg(), arg])?;
        Ok(Self(out.context("No occurrence geometry proxy")?))
    }

    pub fn put_at(&self, name: &str, index: &str, value: impl Into<V>) -> Result<()> {
        self.invoke(name, DISPATCH_PROPERTYPUT, vec![index.into(), value.into()])?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn windows_dispatch_roundtrip() -> Result<()> {
        let _sta = Apartment::enter()?;
        let dict = Obj(unsafe {
            CoCreateInstance(
                &CLSIDFromProgID(w!("Scripting.Dictionary"))?,
                None,
                CLSCTX_INPROC_SERVER,
            )?
        });
        dict.set("CompareMode", 1)?;
        dict.call("Add", vec!["Test".into(), "尺寸".into()])?;
        assert_eq!(dict.int("Count")?, 1);
        assert!(bool::try_from(&dict.call("Exists", vec!["test".into()])?)?);
        dict.put_at("Item", "test", "底板")?;
        let item = dict.property_at("Item", vec!["Test".into()])?;
        assert_eq!(BSTR::try_from(&item)?.to_string(), "底板");
        assert!(dict.get("NotAMember").is_err());
        Ok(())
    }
}
impl Obj {
    pub fn apprentice() -> Result<Self> {
        let app = Self(unsafe {
            CoCreateInstance(
                &CLSIDFromProgID(w!("Inventor.ApprenticeServer"))?,
                None,
                CLSCTX_INPROC_SERVER,
            )?
        });
        ensure!(
            app.obj("SoftwareVersion")?.int("Major")? == 27,
            "Requires Autodesk Apprentice 2023"
        );
        Ok(app)
    }
}

// Dispatch interfaces from the 2023 type library (RxInventor.tlb / RxApprentice.tlb).
// GetIDsOfNames on an inherited interface can hide subtype-only methods.
#[derive(Clone, Copy)]
#[repr(u128)]
pub enum Dispatch {
    LinearGeneralDimension = 0xb0e8cb6f_9451_4afc_b8d3_a157acdcbb0f,
    DiameterGeneralDimension = 0x98d51e77_8775_4472_8ab0_50bca8f56023,
    RadiusGeneralDimension = 0x8c1619bb_08f8_458d_b1b9_dee4b63a3d07,
    FeatureParameterInput = 0x95b2dd02_374c_41c5_998c_7fcf8bdca452,
    FeatureEntityInput = 0x84526202_5e30_403f_8700_397646b4bbd0,
    FeatureWorkPlaneInput = 0xf21b5bbf_dba8_480a_95a6_83d27d52343b,
    FeatureSketchPlaneInput = 0x77244784_a1c1_429e_a61f_e6e480b8dfef,
    FeatureVectorInput = 0xf302d8d2_7df4_4ad2_9933_9037eb507a90,
    PlanarSketch = 0x2c16787f_83ff_11d4_8ddb_0010b541caa8,
    PointWorkPointDef = 0x28dd48d1_8d70_11d4_8dde_0010b541caa8,
    SplineFitPointConstraint = 0x8006a07a_ecc4_11d4_8de9_0010b541caa8,
    SplineFitPointsConstraint3D = 0x641d6ed0_4df1_4fa3_b04d_86107c00a62b,
    GroundConstraint3D = 0x38876920_588a_4f80_a4b1_1f2e3562fb19,
    ParallelConstraint3D = 0x73919dc1_220e_4ec9_b716_072d6046a3ad,
    PerpendicularConstraint3D = 0x2035e584_09e7_4b18_9698_014def44b10e,
    EqualConstraint3D = 0x0c797f20_90f4_42f3_89b2_786880d1883a,
    CoincidentConstraint3D = 0x843feeb5_a0ef_4c5b_8939_4f9b574119d8,
    MidpointConstraint3D = 0x4fab4f91_4998_4b1c_9717_8cdf1bd7377e,
    ParallelToXAxisConstraint3D = 0x8675c60e_ce43_4722_ab95_c41479862b66,
    ParallelToYAxisConstraint3D = 0x76fe6138_9b22_40e6_ae41_98ae40609a45,
    ParallelToZAxisConstraint3D = 0x50fb8693_ba00_47c5_bd0b_d03f1b545354,
    ParallelToXYPlaneConstraint3D = 0x879211bf_e1da_4ec6_bb14_35a030c132e7,
    ParallelToXZPlaneConstraint3D = 0x005e9b5e_b6e5_4670_97c6_0a6ea4b6ce2d,
    ParallelToYZPlaneConstraint3D = 0x35bb39d2_fbcf_4780_bc9c_6cf50b268eed,
    TwoLineAngleDimConstraint3D = 0x1ea98fe3_c2ea_4025_8b42_7f91bd2e8dfc,
    PointAndPlaneDistanceDimConstraint3D = 0x39930637_a840_4819_ab86_efe9ccb21bd1,
    TwoPointDistanceDimConstraint3D = 0xc124f1e0_1b29_481d_a0cb_ba8a8ab69764,
    LineLengthDimConstraint3D = 0x04a196fd_3fbb_43ef_9a79_2735b3b99214,
    RadiusDimConstraint3D = 0x90943b1a_d344_4227_8219_d1c6090697bb,
    TangentConstraint3D = 0x0456ff0d_196e_4c72_989d_d86e3dd32955,
    CollinearConstraint3D = 0xe8be2118_716c_40fd_8bc0_2517b253e4f9,
    EllipseRadiusDimConstraint = 0x6abb821f_4962_11d5_8dee_0010b541caa8,
    ArcLengthDimConstraint = 0xfd350f5e_e3c9_4268_bcf4_0dea91b6f8ef,
    SymmetryConstraint = 0x8006a08e_ecc4_11d4_8de9_0010b541caa8,
    CollinearConstraint = 0x8006a076_ecc4_11d4_8de9_0010b541caa8,
    TwoLineAngleDimConstraint = 0xc173a07b_012f_11d5_8dea_0010b541caa8,
    ThreePointAngleDimConstraint = 0xc173a07d_012f_11d5_8dea_0010b541caa8,
    OffsetDimConstraint = 0xc173a077_012f_11d5_8dea_0010b541caa8,
    GroundConstraint = 0x8006a082_ecc4_11d4_8de9_0010b541caa8,
    HorizontalConstraint = 0x8006a084_ecc4_11d4_8de9_0010b541caa8,
    VerticalConstraint = 0x8006a092_ecc4_11d4_8de9_0010b541caa8,
    EqualLengthConstraint = 0x8006a07e_ecc4_11d4_8de9_0010b541caa8,
    ParallelConstraint = 0x8006a08a_ecc4_11d4_8de9_0010b541caa8,
    PerpendicularConstraint = 0x8006a08c_ecc4_11d4_8de9_0010b541caa8,
    EqualRadiusConstraint = 0x8006a080_ecc4_11d4_8de9_0010b541caa8,
    TangentSketchConstraint = 0x8006a090_ecc4_11d4_8de9_0010b541caa8,
    OffsetConstraint = 0x8006a07c_ecc4_11d4_8de9_0010b541caa8,
    ConcentricConstraint = 0x8006a078_ecc4_11d4_8de9_0010b541caa8,
    MidpointConstraint = 0x8006a088_ecc4_11d4_8de9_0010b541caa8,
    CoincidentConstraint = 0x8006a074_ecc4_11d4_8de9_0010b541caa8,
    HorizontalAlignConstraint = 0x8006a086_ecc4_11d4_8de9_0010b541caa8,
    VerticalAlignConstraint = 0x8006a094_ecc4_11d4_8de9_0010b541caa8,
    TwoPointDistanceDimConstraint = 0xc173a079_012f_11d5_8dea_0010b541caa8,
    RadiusDimConstraint = 0xc173a081_012f_11d5_8dea_0010b541caa8,
    DiameterDimConstraint = 0xc173a07f_012f_11d5_8dea_0010b541caa8,
    Part = 0x29f0d463_c114_11d2_b77f_0060b0f159ef,
    Assembly = 0x29f0d465_c114_11d2_b77f_0060b0f159ef,
    Drawing = 0x29f0d467_c114_11d2_b77f_0060b0f159ef,
    ApprenticeDrawing = 0x4f589652_207c_11d4_b7a5_0060b0f159ef,
    PartDefinition = 0xda33f1a3_7c3f_11d3_b794_0060b0f159ef,
    AssemblyDefinition = 0xaa044aa1_d685_11d3_b7a0_0060b0f159ef,
    SheetDefinition = 0x0562b816_f05f_4293_af39_d2f640e42740,
    SheetFeatures = 0x41ade507_16d9_4103_bd0c_fa1c196b9daa,
    Translator = 0x6eccbc87_a50d_11d4_8de4_0010b541caa8,
    ImportedGeneric = 0x53196161_a966_4ee7_9080_3f75c7d5876d,
}
impl Obj {
    pub fn interface(&self, ty: Dispatch) -> Result<Self> {
        let mut raw = std::ptr::null_mut();
        // Only the verified IDispatch interfaces in Dispatch may be requested.
        unsafe {
            self.0.query(&GUID::from_u128(ty as u128), &mut raw).ok()?;
            ensure!(!raw.is_null(), "Null Inventor interface");
            Ok(Self(IDispatch::from_raw(raw)))
        }
    }
}

impl Obj {
    pub fn set_ref(&self, name: &str, value: &Self) -> Result<()> {
        match self.invoke(name, DISPATCH_PROPERTYPUTREF, vec![value.as_arg()]) {
            // Inventor exposes some object properties (including sweep
            // AffectedOccurrences) as propput only. Retry solely on
            // DISP_E_MEMBERNOTFOUND, never on a failed setter.
            Err(e)
                if e.downcast_ref::<windows::core::Error>()
                    .is_some_and(|err| err.code().0 as u32 == 0x80020003) =>
            {
                self.set(name, value.as_arg())
            }
            other => other.map(|_| ()),
        }
    }
}
/// COM optional argument placeholder VT_ERROR/DISP_E_PARAMNOTFOUND.
pub fn missing() -> V {
    let mut arg = V::default();
    unsafe {
        let inner = &mut *arg.Anonymous.Anonymous;
        inner.vt = VT_ERROR;
        inner.Anonymous.scode = 0x80020004u32 as i32;
    }
    arg
}

// SAFEARRAY storage belongs to the caller for BYREF Automation arguments.
// Do not expose a borrowed VARIANT outside a synchronous invocation.
pub struct SplineData {
    pub order: i32,
    pub poles_mm: Vec<[f64; 3]>,
    pub knots: Vec<f64>,
    pub weights: Option<Vec<f64>>,
    pub periodic: bool,
    pub closed: bool,
    pub planar: bool,
}
pub struct Facets {
    pub pts: Vec<[f64; 3]>,
    pub normals: Vec<[f64; 3]>,
    pub tris: Vec<[usize; 3]>,
}
#[derive(Debug)]
pub struct SurfaceData {
    pub uv: [f64; 2],
    pub point_cm: [f64; 3],
    pub normal: [f64; 3],
    pub tangent: [f64; 3],
    pub k_cm: [f64; 2],
}
mod arrays {
    mod spline_surface;
    use super::*;
    use windows::Win32::System::Ole::{
        SafeArrayAccessData, SafeArrayCreateVector, SafeArrayDestroy, SafeArrayGetDim,
        SafeArrayGetLBound, SafeArrayGetUBound, SafeArrayUnaccessData,
    };
    struct Array(*mut SAFEARRAY);
    impl Drop for Array {
        fn drop(&mut self) {
            if !self.0.is_null() {
                unsafe {
                    let _ = SafeArrayDestroy(self.0);
                }
            }
        }
    }
    impl Array {
        fn bytes(data: &[u8]) -> Result<Self> {
            let value = Self(unsafe { SafeArrayCreateVector(VT_UI1, 0, data.len().try_into()?) });
            ensure!(!value.0.is_null(), "Failed to allocate reference buffer");
            if !data.is_empty() {
                unsafe {
                    let mut raw = std::ptr::null_mut();
                    SafeArrayAccessData(value.0, &mut raw)?;
                    std::ptr::copy_nonoverlapping(data.as_ptr(), raw.cast::<u8>(), data.len());
                    SafeArrayUnaccessData(value.0)?;
                }
            }
            Ok(value)
        }
        fn copy(&self) -> Result<Vec<u8>> {
            unsafe {
                ensure!(
                    !self.0.is_null() && SafeArrayGetDim(self.0) == 1 && (*self.0).cbElements == 1,
                    "Expected an array of bytes"
                );
                let count = i64::from(SafeArrayGetUBound(self.0, 1)?)
                    - i64::from(SafeArrayGetLBound(self.0, 1)?)
                    + 1;
                ensure!(
                    (1..=16_777_216).contains(&count),
                    "Empty or oversized reference"
                );
                let mut raw = std::ptr::null_mut();
                SafeArrayAccessData(self.0, &mut raw)?;
                let data = std::slice::from_raw_parts(raw.cast::<u8>(), count as usize).to_vec();
                SafeArrayUnaccessData(self.0)?;
                Ok(data)
            }
        }
        // SAFETY: the slot must stay at its current address until Invoke returns.
        unsafe fn argument(&mut self) -> V {
            let mut v = V::default();
            unsafe {
                let inner = &mut *v.Anonymous.Anonymous;
                inner.vt = VT_ARRAY | VT_UI1 | VT_BYREF;
                inner.Anonymous.pparray = &mut self.0;
            }
            v
        }
    }
    // Sealed within this module. Only plain numeric types with no invalid bit patterns.
    trait Numeric: Copy + Default {}
    impl Numeric for f64 {}
    impl Numeric for i32 {}
    impl Array {
        // Only called for COM arrays containing plain [out] numeric values.
        fn numbers<T: Numeric>(&self, n: usize) -> Result<Vec<T>> {
            use windows::Win32::System::Ole::SafeArrayGetVartype;
            unsafe {
                ensure!(
                    !self.0.is_null()
                        && SafeArrayGetDim(self.0) == 1
                        && (*self.0).cbElements as usize == std::mem::size_of::<T>(),
                    "Unexpected array format"
                );
                let vt = SafeArrayGetVartype(self.0)?;
                ensure!(
                    (vt == VT_R8 && std::mem::size_of::<T>() == 8)
                        || (vt == VT_I4 && std::mem::size_of::<T>() == 4),
                    "Unexpected element type"
                );
                let count = i64::from(SafeArrayGetUBound(self.0, 1)?)
                    - i64::from(SafeArrayGetLBound(self.0, 1)?)
                    + 1;
                ensure!(
                    count == n as i64 && (1..=3_000_000).contains(&n),
                    "Expected {n} values, got {count}"
                );
                let mut data = vec![T::default(); n];
                let mut raw = std::ptr::null_mut();
                SafeArrayAccessData(self.0, &mut raw)?;
                std::ptr::copy_nonoverlapping(raw.cast::<T>(), data.as_mut_ptr(), n);
                SafeArrayUnaccessData(self.0)?;
                Ok(data)
            }
        }
    }
    impl Array {
        fn doubles(data: &[f64]) -> Result<Self> {
            let arr = Self(unsafe { SafeArrayCreateVector(VT_R8, 0, data.len().try_into()?) });
            ensure!(!arr.0.is_null(), "Cannot allocate double array");
            unsafe {
                let mut raw = std::ptr::null_mut();
                SafeArrayAccessData(arr.0, &mut raw)?;
                std::ptr::copy_nonoverlapping(data.as_ptr(), raw.cast::<f64>(), data.len());
                SafeArrayUnaccessData(arr.0)?;
            }
            Ok(arr)
        }
        unsafe fn byref(&mut self, vt: VARENUM) -> V {
            let mut v = V::default();
            unsafe {
                let arg = &mut *v.Anonymous.Anonymous;
                arg.vt = VT_ARRAY | vt | VT_BYREF;
                arg.Anonymous.pparray = &mut self.0;
            }
            v
        }
        fn double_values<const N: usize>(&self) -> Result<[f64; N]> {
            let data = self.numbers::<f64>(N)?;
            ensure!(data.iter().all(|x| x.is_finite()), "Undefined evaluation");
            Ok(std::array::from_fn(|i| data[i]))
        }
    }
    impl Obj {
        pub fn spline_header(&self, spatial: bool) -> Result<([i32; 3], [bool; 4])> {
            use windows::Win32::Foundation::VARIANT_BOOL;
            let mut sizes = [0i32; 3];
            let mut flags = [VARIANT_BOOL::default(); 4];
            let mut plane = Array(std::ptr::null_mut());
            let mut args = Vec::new();
            // COM [out] values reference fixed stack slots until synchronous Invoke returns.
            for slot in &mut sizes {
                let mut v = V::default();
                unsafe {
                    let arg = &mut *v.Anonymous.Anonymous;
                    arg.vt = VT_BYREF | VT_I4;
                    arg.Anonymous.plVal = slot;
                }
                args.push(v);
            }
            for slot in flags.iter_mut().take(if spatial { 4 } else { 3 }) {
                let mut v = V::default();
                unsafe {
                    let arg = &mut *v.Anonymous.Anonymous;
                    arg.vt = VT_BYREF | VT_BOOL;
                    arg.Anonymous.pboolVal = slot;
                }
                args.push(v);
            }
            if spatial {
                args.push(unsafe { plane.byref(VT_R8) });
            }
            self.call("GetBSplineInfo", args)?;
            let [order, count, num_knots] = sizes;
            ensure!(
                (2..=4096).contains(&count)
                    && (2..=count).contains(&order)
                    && (2..=8192).contains(&num_knots),
                "Unsupported spline data dimensions {sizes:?}"
            );
            Ok((sizes, flags.map(|v| v.0 != 0)))
        }
        pub fn spline_data(&self) -> Result<SplineData> {
            self.fixed_spline_data(true)
        }
        pub fn fixed_spline_data(&self, spatial: bool) -> Result<SplineData> {
            let ([order, count, num_knots], [rational, periodic, closed, planar]) =
                self.spline_header(spatial)?;
            let dim = if spatial { 3 } else { 2 };
            let mut poles = Array(std::ptr::null_mut());
            let mut knots = Array(std::ptr::null_mut());
            let mut weights = Array(std::ptr::null_mut());
            // The three SAFEARRAY holders own their respective outputs.
            unsafe {
                self.call(
                    "GetBSplineData",
                    vec![poles.byref(VT_R8), knots.byref(VT_R8), weights.byref(VT_R8)],
                )?;
            }
            let poles = poles.numbers::<f64>(count as usize * dim)?;
            let knots = knots.numbers::<f64>(num_knots as usize)?;
            let weights = rational
                .then(|| weights.numbers::<f64>(count as usize))
                .transpose()?;
            ensure!(
                poles
                    .iter()
                    .chain(&knots)
                    .chain(weights.iter().flatten())
                    .all(|x| x.is_finite()),
                "Invalid spline data"
            );
            let poles_mm = poles
                .chunks_exact(dim)
                .map(|p| {
                    [
                        p[0] * 10.,
                        p[1] * 10.,
                        if spatial { p[2] * 10. } else { 0. },
                    ]
                })
                .collect();
            Ok(SplineData {
                order,
                poles_mm,
                knots,
                weights,
                periodic,
                closed,
                planar,
            })
        }
        /// Read only a clamped, polynomial cubic-by-linear BSplineSurface.
        /// Inputs and output follow Inventor's U-major control net ordering.
        pub fn cubic_strip_mm(&self) -> Result<[[[f64; 3]; 4]; 2]> {
            let empty = || Array(std::ptr::null_mut());
            let (mut poles, mut u, mut v, mut weights) = (empty(), empty(), empty(), empty());
            // Separate owned SAFEARRAYs; their addresses remain stable across Invoke.
            unsafe {
                self.call(
                    "GetBSplineData",
                    vec![
                        poles.byref(VT_R8),
                        u.byref(VT_R8),
                        v.byref(VT_R8),
                        weights.byref(VT_R8),
                    ],
                )?;
            }
            let p = poles
                .numbers::<f64>(24)
                .context("Expected a 4 by 2 surface control net")?;
            ensure!(p.iter().all(|x| x.is_finite()), "Non-finite surface poles");
            if !weights.0.is_null() {
                let w = weights.numbers::<f64>(8)?;
                ensure!(
                    w[0].is_finite() && w[0] > 0. && w.iter().all(|&v| v == w[0]),
                    "A polynomial cubic section is required"
                );
            }
            let knots = |a: &Array, n: usize| -> Result<()> {
                let k = a.numbers::<f64>(2 * n)?;
                ensure!(
                    k[0].is_finite()
                        && k[n].is_finite()
                        && k[0] < k[n]
                        && k[..n].iter().all(|&v| v == k[0])
                        && k[n..].iter().all(|&v| v == k[n]),
                    "Expected a single clamped spline span"
                );
                Ok(())
            };
            let u_cubic = u.numbers::<f64>(8).is_ok();
            knots(&u, if u_cubic { 4 } else { 2 })?;
            knots(&v, if u_cubic { 2 } else { 4 })?;
            Ok(std::array::from_fn(|row| {
                std::array::from_fn(|i| {
                    let index = if u_cubic { 2 * i + row } else { 4 * row + i };
                    std::array::from_fn(|j| p[3 * index + j] * 10.)
                })
            }))
        }
        /// Oriented normal from a Face.Evaluator at a point on the trimmed face.
        pub fn face_normal_at_mm(&self, p: [f64; 3]) -> Result<[f64; 3]> {
            ensure!(p.iter().all(|x| x.is_finite()), "Invalid face point");
            let mut input = Array::doubles(&p.map(|x| x * 0.1))?;
            let mut output = Array(std::ptr::null_mut());
            // The two owned array slots are stable throughout Invoke.
            unsafe {
                self.call(
                    "GetNormalAtPoint",
                    vec![input.byref(VT_R8), output.byref(VT_R8)],
                )?;
            }
            output.double_values::<3>()
        }
        pub fn face_normal_at_uv(&self, uv: [f64; 2]) -> Result<[f64; 3]> {
            ensure!(uv.iter().all(|x| x.is_finite()), "Invalid face parameters");
            let mut input = Array::doubles(&uv)?;
            let mut output = Array(std::ptr::null_mut());
            // Independent SAFEARRAYs are live through this synchronous call.
            unsafe {
                self.call("GetNormal", vec![input.byref(VT_R8), output.byref(VT_R8)])?;
            }
            output.double_values::<3>()
        }
        /// Surface point and U, V first partials, with lengths in mm.
        pub fn surface_jet(&self, uv: [f64; 2]) -> Result<[[f64; 3]; 3]> {
            ensure!(
                uv.iter().all(|x| x.is_finite()),
                "Invalid surface parameter"
            );
            let mut param = Array::doubles(&uv)?;
            let mut values: [Array; 3] = std::array::from_fn(|_| Array(std::ptr::null_mut()));
            // Each output owns a separate SAFEARRAY. The input and all output
            // slots remain fixed for the duration of each synchronous Invoke.
            for (method, range) in [("GetPointAtParam", 0..1), ("GetFirstDerivatives", 1..3)] {
                unsafe {
                    let mut args = vec![param.byref(VT_R8)];
                    for output in &mut values[range] {
                        args.push(output.byref(VT_R8));
                    }
                    self.call(method, args)?;
                }
            }
            let mut out = [[0.; 3]; 3];
            for (item, dst) in values.iter().zip(&mut out) {
                *dst = item.double_values::<3>()?.map(|v| v * 10.);
            }
            Ok(out)
        }
        /// Unscaled UV derivatives of position for one point, converted to mm.
        pub fn surface_second(&self, uv: [f64; 2]) -> Result<[[f64; 3]; 3]> {
            ensure!(
                uv.iter().all(|v| v.is_finite()),
                "Invalid surface parameter"
            );
            let mut params = Array::doubles(&uv)?;
            let mut uu = Array(std::ptr::null_mut());
            let mut uv_mixed = Array(std::ptr::null_mut());
            let mut vv = Array(std::ptr::null_mut());
            // Separate SAFEARRAY slots live through the synchronous call.
            unsafe {
                self.call(
                    "GetSecondDerivatives",
                    vec![
                        params.byref(VT_R8),
                        uu.byref(VT_R8),
                        uv_mixed.byref(VT_R8),
                        vv.byref(VT_R8),
                    ],
                )?;
            }
            Ok([
                uu.double_values()?,
                uv_mixed.double_values()?,
                vv.double_values()?,
            ]
            .map(|d: [f64; 3]| d.map(|v| 10. * v)))
        }
        pub fn probe_surface(&self, point_cm: [f64; 3]) -> Result<SurfaceData> {
            let mut points = Array::doubles(&point_cm)?;
            let empty = || Array(std::ptr::null_mut());
            let mut guess = empty();
            let mut dev = empty();
            let mut uv = empty();
            let mut solutions = empty();
            // No BYREF variant escapes the synchronous call or outlives its array.
            unsafe {
                self.call(
                    "GetParamAtPoint",
                    vec![
                        points.byref(VT_R8),
                        guess.byref(VT_R8),
                        dev.byref(VT_R8),
                        uv.byref(VT_R8),
                        solutions.byref(VT_I4),
                    ],
                )?;
            }
            let mut reconstructed = empty();
            let mut normals = empty();
            let mut tangents = empty();
            let mut high = empty();
            let mut low = empty();
            unsafe {
                self.call(
                    "GetPointAtParam",
                    vec![uv.byref(VT_R8), reconstructed.byref(VT_R8)],
                )?;
                self.call("GetNormal", vec![uv.byref(VT_R8), normals.byref(VT_R8)])?;
                self.call(
                    "GetCurvatures",
                    vec![
                        uv.byref(VT_R8),
                        tangents.byref(VT_R8),
                        high.byref(VT_R8),
                        low.byref(VT_R8),
                    ],
                )?;
            }
            Ok(SurfaceData {
                uv: uv.double_values()?,
                point_cm: reconstructed.double_values()?,
                normal: normals.double_values()?,
                tangent: tangents.double_values()?,
                k_cm: [high.double_values::<1>()?[0], low.double_values::<1>()?[0]],
            })
        }
    }
    impl Obj {
        // Scalar [out] parameters use VT_BYREF and require a stable slot through Invoke.
        fn curve_scalar(&self, method: &str, a: f64, b: f64) -> Result<f64> {
            let mut value = 0.;
            let mut arg = V::default();
            unsafe {
                let inner = &mut *arg.Anonymous.Anonymous;
                inner.vt = VT_R8 | VT_BYREF;
                inner.Anonymous.pdblVal = &mut value;
            }
            self.call(method, vec![a.into(), b.into(), arg])?;
            ensure!(value.is_finite(), "Invalid curve evaluation");
            Ok(value)
        }
        pub fn strokes_mm(&self, lo: f64, hi: f64, tolerance: f64) -> Result<Vec<[f64; 3]>> {
            ensure!(
                lo.is_finite()
                    && hi.is_finite()
                    && hi > lo
                    && tolerance.is_finite()
                    && tolerance > 0.,
                "Invalid stroke range or tolerance"
            );
            let mut count = 0i32;
            let mut coords = Array(std::ptr::null_mut());
            let mut n = V::default();
            // Both [out] slots stay addressable until the synchronous Invoke returns.
            unsafe {
                let inner = &mut *n.Anonymous.Anonymous;
                inner.vt = VT_I4 | VT_BYREF;
                inner.Anonymous.plVal = &mut count;
                self.call(
                    "GetStrokes",
                    vec![
                        lo.into(),
                        hi.into(),
                        (tolerance / 10.).into(),
                        n,
                        coords.byref(VT_R8),
                    ],
                )?;
            }
            ensure!(
                (2..=131072).contains(&count),
                "Expected 2..131072 curve stroke vertices, got {count}"
            );
            let values = coords.numbers::<f64>(3 * count as usize)?;
            ensure!(
                values.iter().all(|x| (x * 10.).is_finite()),
                "Invalid stroke point"
            );
            Ok(values
                .as_chunks::<3>()
                .0
                .iter()
                .map(|p| std::array::from_fn(|i| p[i] * 10.))
                .collect())
        }
        pub fn length_mm(&self, a: f64, b: f64) -> Result<f64> {
            Ok(self.curve_scalar("GetLengthAtParam", a, b)? * 10.)
        }
        pub fn parameter_at_mm(&self, a: f64, length: f64) -> Result<f64> {
            self.curve_scalar("GetParamAtLength", a, length / 10.)
        }
        pub fn spline<const N: usize>(
            &self,
            order: i32,
            pts: &[[f64; N]],
            knots: &[f64],
            weights: &[f64],
        ) -> Result<Obj> {
            self.spline_with_periodicity(order, pts, knots, weights, false)
        }
        pub fn spline_with_periodicity<const N: usize>(
            &self,
            order: i32,
            pts: &[[f64; N]],
            knots: &[f64],
            weights: &[f64],
            periodic: bool,
        ) -> Result<Obj> {
            ensure!(N == 2 || N == 3, "Expected 2D or 3D spline");
            let poles = pts.iter().flatten().map(|x| x / 10.).collect::<Vec<_>>();
            let mut poles = Array::doubles(&poles)?;
            let mut knots = Array::doubles(knots)?;
            let mut weights = Array::doubles(weights)?;
            // Caller is a transient geometry factory. All arrays live through Invoke.
            unsafe {
                self.make(
                    if N == 2 {
                        "CreateBSplineCurve2d"
                    } else {
                        "CreateBSplineCurve"
                    },
                    vec![
                        order.into(),
                        poles.byref(VT_R8),
                        knots.byref(VT_R8),
                        weights.byref(VT_R8),
                        periodic.into(),
                    ],
                )
            }
        }
        pub fn spline_derivative_mm(&self, t: f64, spatial: bool) -> Result<[f64; 3]> {
            let mut param = Array::doubles(&[t])?;
            let mut output = Array(std::ptr::null_mut());
            // Both SAFEARRAYs remain alive until synchronous Invoke returns.
            unsafe {
                self.call(
                    "GetFirstDerivatives",
                    vec![param.byref(VT_R8), output.byref(VT_R8)],
                )?;
            }
            let d = output.numbers::<f64>(if spatial { 3 } else { 2 })?;
            ensure!(
                d.iter().all(|v| (v * 10.).is_finite()),
                "Invalid first derivative"
            );
            Ok([
                10. * d[0],
                10. * d[1],
                if spatial { 10. * d[2] } else { 0. },
            ])
        }
        pub fn curve_point2(&self, t: f64) -> Result<[f64; 2]> {
            let mut param = Array::doubles(&[t])?;
            let mut points = Array(std::ptr::null_mut());
            unsafe {
                self.call(
                    "GetPointAtParam",
                    vec![param.byref(VT_R8), points.byref(VT_R8)],
                )?;
            }
            Ok(points.double_values::<2>()?.map(|x| x * 10.))
        }
        pub fn curve_value(&self, t: f64, tangent: bool) -> Result<[f64; 3]> {
            let mut param = Array::doubles(&[t])?;
            let mut output = Array(std::ptr::null_mut());
            // Both arrays outlive the synchronous call.
            unsafe {
                self.call(
                    if tangent {
                        "GetTangent"
                    } else {
                        "GetPointAtParam"
                    },
                    vec![param.byref(VT_R8), output.byref(VT_R8)],
                )?;
            }
            let result = output.double_values::<3>()?;
            Ok(if tangent {
                result
            } else {
                result.map(|v| v * 10.)
            })
        }
        pub fn edge_samples(&self, steps: usize) -> Result<Vec<[f64; 3]>> {
            ensure!((2..=256).contains(&steps), "Use 2..256 intervals");
            let [a, b] = self.out_numbers::<2>("GetParamExtents")?;
            let params: Vec<f64> = (0..=steps)
                .map(|i| a + (b - a) * i as f64 / steps as f64)
                .collect();
            let mut uv = Array::doubles(&params)?;
            let mut points = Array(std::ptr::null_mut());
            unsafe {
                self.call(
                    "GetPointAtParam",
                    vec![uv.byref(VT_R8), points.byref(VT_R8)],
                )?;
            }
            let vals = points.numbers::<f64>(params.len() * 3)?;
            ensure!(
                vals.iter().all(|n| n.is_finite()),
                "Invalid edge coordinates"
            );
            Ok(vals
                .as_chunks::<3>()
                .0
                .iter()
                .map(|v| [v[0] * 10., v[1] * 10., v[2] * 10.])
                .collect())
        }
    }
    impl Obj {
        pub fn facets(&self, tolerance_mm: f64) -> Result<Facets> {
            let mut nv = 0i32;
            let mut nt = 0i32;
            let mut pts = Array(std::ptr::null_mut());
            let mut normals = Array(std::ptr::null_mut());
            let mut ids = Array(std::ptr::null_mut());
            // All five slots and their backing storage outlive the synchronous call.
            let mut args = vec![(tolerance_mm / 10.).into()];
            for ptr in [&mut nv, &mut nt] {
                let mut v = V::default();
                unsafe {
                    let arg = &mut *v.Anonymous.Anonymous;
                    arg.vt = VT_I4 | VT_BYREF;
                    arg.Anonymous.plVal = ptr;
                }
                args.push(v);
            }
            for (a, kind) in [(&mut pts, VT_R8), (&mut normals, VT_R8), (&mut ids, VT_I4)] {
                let mut v = V::default();
                unsafe {
                    let arg = &mut *v.Anonymous.Anonymous;
                    arg.vt = VT_ARRAY | kind | VT_BYREF;
                    arg.Anonymous.pparray = &mut a.0;
                }
                args.push(v);
            }
            self.call("CalculateFacets", args)?;
            ensure!(
                (1..=1_000_000).contains(&nv) && (1..=1_000_000).contains(&nt),
                "Body is empty or too large ({nv} vertices, {nt} facets). Increase tolerance."
            );
            let pts = pts.numbers::<f64>(3 * nv as usize)?;
            let normals = normals.numbers::<f64>(pts.len())?;
            let ids = ids.numbers::<i32>(3 * nt as usize)?;
            ensure!(
                pts.iter().chain(&normals).all(|x| x.is_finite())
                    && ids.iter().all(|&i| (1..=nv).contains(&i)),
                "Invalid tessellation data"
            );
            Ok(Facets {
                pts: pts
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .map(|p| [p[0] * 10., p[1] * 10., p[2] * 10.])
                    .collect(),
                normals: normals.as_chunks::<3>().0.to_vec(),
                tris: ids
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .map(|p| [p[0] as usize - 1, p[1] as usize - 1, p[2] as usize - 1])
                    .collect(),
            })
        }
    }
    impl Array {
        fn strings(items: &[String]) -> Result<Self> {
            use windows::Win32::System::Ole::SafeArrayPutElement;
            let array =
                Array(unsafe { SafeArrayCreateVector(VT_BSTR, 0, items.len().try_into()?) });
            ensure!(!array.0.is_null(), "Cannot allocate expression list");
            for (i, item) in items.iter().enumerate() {
                // New BSTR slots are null (empty). BSTR::as_ptr() on an empty
                // string points to a static slice with no BSTR length prefix.
                if item.is_empty() {
                    continue;
                }
                let b = BSTR::from(item.as_str());
                // SafeArrayPutElement copies BSTR data. For VT_BSTR pass the BSTR, not &BSTR.
                unsafe {
                    SafeArrayPutElement(array.0, &(i as i32), b.as_ptr().cast())?;
                }
            }
            Ok(array)
        }
    }
    #[test]
    fn custom_member_strings() -> Result<()> {
        use windows::Win32::System::Ole::{SafeArrayGetElement, SafeArrayGetVartype};
        let values = ["10 mm", "寬度 2", "", "3.141592 rad"].map(str::to_string);
        let data = Obj::string_array(&values)?;
        ensure!(
            data.vt() == (VT_ARRAY | VT_BSTR),
            "Wrong automation variant"
        );
        unsafe {
            let arr = data.Anonymous.Anonymous.Anonymous.parray;
            ensure!(
                SafeArrayGetVartype(arr)? == VT_BSTR
                    && SafeArrayGetLBound(arr, 1)? == 0
                    && SafeArrayGetUBound(arr, 1)? == 3,
                "Unexpected bounds"
            );
            for (i, value) in values.iter().enumerate() {
                let mut b = BSTR::new();
                SafeArrayGetElement(arr, &(i as i32), (&mut b as *mut BSTR).cast())?;
                assert_eq!(b.to_string(), *value);
            }
        }
        Ok(())
    }
    impl Obj {
        // CreateCustomMember takes an optional VARIANT by value. The returned
        // VARIANT owns the SAFEARRAY and releases it even if Invoke fails.
        pub fn string_array(items: &[String]) -> Result<V> {
            let array = ManuallyDrop::new(Array::strings(items)?);
            let mut v = V::default();
            unsafe {
                let inner = &mut *v.Anonymous.Anonymous;
                inner.vt = VT_ARRAY | VT_BSTR;
                inner.Anonymous.parray = array.0;
            }
            Ok(v)
        }
        pub fn set_choices(&self, items: &[String]) -> Result<()> {
            let mut array = Array::strings(items)?;
            let mut v = V::default();
            unsafe {
                let inner = &mut *v.Anonymous.Anonymous;
                inner.vt = VT_ARRAY | VT_BSTR | VT_BYREF;
                inner.Anonymous.pparray = &mut array.0;
            }
            self.call("SetExpressionList", vec![v, false.into()])?;
            Ok(())
        }
        pub fn read_key(&self, ctx: i32) -> Result<Vec<u8>> {
            let mut out = Array(std::ptr::null_mut());
            self.call(
                "GetReferenceKey",
                vec![unsafe { out.argument() }, ctx.into()],
            )?;
            out.copy()
        }
        pub fn save_context(&self, ctx: i32) -> Result<Vec<u8>> {
            let mut out = Array(std::ptr::null_mut());
            self.call(
                "SaveContextToArray",
                vec![ctx.into(), unsafe { out.argument() }],
            )?;
            out.copy()
        }
        pub fn load_context(&self, data: &[u8]) -> Result<i32> {
            let mut arr = Array::bytes(data)?;
            Ok(i32::try_from(&self.call(
                "LoadContextFromArray",
                vec![unsafe { arr.argument() }],
            )?)?)
        }
        pub fn bind_key(&self, data: &[u8], ctx: i32) -> Result<Self> {
            let mut arr = Array::bytes(data)?;
            self.make(
                "BindKeyToObject",
                vec![unsafe { arr.argument() }, ctx.into()],
            )
        }
    }
    #[test]
    #[ignore = "Requires Apprentice and the Autodesk IPT samples"]
    fn native_keys() -> Result<()> {
        let _exclusive = APPRENTICE_TEST.lock().unwrap();
        let _sta = Apartment::enter()?;
        let app = Obj::apprentice()?;
        let path = r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Web\my_part1.ipt";
        for (kind, expected) in [("Faces", 67119408), ("Edges", 67120176)] {
            let d = app.make("Open", vec![path.into()])?;
            let mgr = d.obj("ReferenceKeyManager")?;
            let ctx = i32::try_from(&mgr.call("CreateKeyContext", vec![])?)?;
            let obj = d
                .obj("ComponentDefinition")?
                .obj("SurfaceBodies")?
                .item(1)?
                .obj(kind)?
                .item(1)?;
            let key = obj.read_key(ctx)?;
            let buf = mgr.save_context(ctx)?;
            mgr.call("ReleaseKeyContext", vec![ctx.into()])?;
            d.call("Close", vec![])?;
            let reopened = app.make("Open", vec![path.into()])?;
            let mgr = reopened.obj("ReferenceKeyManager")?;
            let ctx = mgr.load_context(&buf)?;
            let hit = mgr.bind_key(&key, ctx)?;
            assert_eq!(hit.int("Type")?, expected);
            let first = reopened
                .obj("ComponentDefinition")?
                .obj("SurfaceBodies")?
                .item(1)?
                .obj(kind)?
                .item(1)?;
            assert_eq!(first.int("TransientKey")?, hit.int("TransientKey")?);
            mgr.call("ReleaseKeyContext", vec![ctx.into()])?;
            reopened.call("Close", vec![])?;
        }
        Ok(())
    }
}

// Write Matrix.Cell(row,column) and collect [out] doubles in a single STA call.
impl Obj {
    pub fn identity(&self) -> Result<windows::core::IUnknown> {
        Ok(self.0.cast()?)
    }
    pub fn same(&self, other: &Obj) -> Result<bool> {
        Ok(self.identity()? == other.identity()?)
    }
    /// WorkPlane.GetPosition returns the native origin and oriented X/Y basis.
    pub fn work_plane_position(&self) -> Result<[Obj; 3]> {
        let mut outputs: [Option<IDispatch>; 3] = [None, None, None];
        let mut args = Vec::with_capacity(3);
        // Point and two UnitVectors are [out] IDispatch**. The three slots
        // remain live through Invoke and release partial outputs on failure.
        for slot in &mut outputs {
            let mut v = V::default();
            unsafe {
                let data = &mut *v.Anonymous.Anonymous;
                data.vt = VT_DISPATCH | VT_BYREF;
                data.Anonymous.ppdispVal = slot;
            }
            args.push(v);
        }
        self.call("GetPosition", args)?;
        let [origin, x, y] = outputs;
        Ok([
            Obj(origin.context("No work plane origin")?),
            Obj(x.context("No work plane X direction")?),
            Obj(y.context("No work plane Y direction")?),
        ])
    }
    pub fn degrees_of_freedom(&self) -> Result<([i32; 2], [Option<Obj>; 3])> {
        let mut counts = [0i32; 2];
        let mut outputs: [Option<IDispatch>; 3] = [None, None, None];
        let mut args = vec![];
        // The enumerators and center are [out] IDispatch**, counts are [out] Long*.
        // None of these fixed stack slots move before the synchronous call returns.
        let mut counts_iter = counts.iter_mut();
        for slot in &mut outputs {
            if let Some(n) = counts_iter.next() {
                let mut v = V::default();
                unsafe {
                    let data = &mut *v.Anonymous.Anonymous;
                    data.vt = VT_I4 | VT_BYREF;
                    data.Anonymous.plVal = n;
                }
                args.push(v);
            }
            let mut v = V::default();
            unsafe {
                let data = &mut *v.Anonymous.Anonymous;
                data.vt = VT_DISPATCH | VT_BYREF;
                data.Anonymous.ppdispVal = slot;
            }
            args.push(v);
        }
        self.call("GetDegreesOfFreedom", args)?;
        ensure!(
            counts.iter().all(|n| (0..=3).contains(n)),
            "Unexpected freedom counts"
        );
        Ok((counts, outputs.map(|slot| slot.map(Obj))))
    }
    pub fn bend_order(&self) -> Result<[i32; 2]> {
        let mut out = [0i32; 2];
        // The two [out] slots are a Long and a 32-bit BendOrderSourceTypeEnum.
        let args = out
            .iter_mut()
            .map(|slot| {
                let mut arg = V::default();
                unsafe {
                    let inner = &mut *arg.Anonymous.Anonymous;
                    inner.vt = VT_I4 | VT_BYREF;
                    inner.Anonymous.plVal = slot;
                }
                arg
            })
            .collect();
        self.call("GetBendOrder", args)?;
        Ok(out)
    }
    pub fn precise_volume_cm3(&self) -> Result<f64> {
        Ok(f64::try_from(&self.invoke(
            "Volume",
            DISPATCH_PROPERTYGET,
            vec![1e-7f64.into()],
        )?)?)
    }
    pub fn volume_cm3(&self) -> Result<f64> {
        Ok(f64::try_from(&self.invoke(
            "Volume",
            DISPATCH_PROPERTYGET,
            vec![0.001f64.into()],
        )?)?)
    }
    pub fn matrix_cell(&self, row: i32, column: i32, value: f64) -> Result<()> {
        self.invoke(
            "Cell",
            DISPATCH_PROPERTYPUT,
            vec![row.into(), column.into(), value.into()],
        )?;
        Ok(())
    }
    /// Native BSTR results, including null strings for unbounded iFeature inputs.
    pub fn out_strings<const N: usize>(&self, method: &str) -> Result<[String; N]> {
        let mut out: [BSTR; N] = std::array::from_fn(|_| BSTR::new());
        let args = out
            .iter_mut()
            .map(|slot| {
                let mut arg = V::default();
                // SAFETY: Each initialized BSTR has its own stable slot through Invoke.
                // BYREF variants do not free it. Rust drops partial results on failure.
                unsafe {
                    let inner = &mut *arg.Anonymous.Anonymous;
                    inner.vt = VT_BSTR | VT_BYREF;
                    inner.Anonymous.pbstrVal = slot;
                }
                arg
            })
            .collect();
        self.call(method, args)?;
        Ok(out.map(|s| s.to_string()))
    }
    pub fn out_numbers<const N: usize>(&self, method: &str) -> Result<[f64; N]> {
        let mut out = [0.; N];
        let args = out
            .iter_mut()
            .map(|v| {
                let mut arg = V::default();
                // The fixed array stays alive and immobile until Invoke returns.
                unsafe {
                    let inner = &mut *arg.Anonymous.Anonymous;
                    inner.vt = VT_R8 | VT_BYREF;
                    inner.Anonymous.pdblVal = v;
                }
                arg
            })
            .collect();
        self.call(method, args)?;
        Ok(out)
    }
}
#[cfg(test)]
mod numeric_tests {
    use super::*;
    #[test]
    #[ignore = "Requires Inventor 2023 Apprentice"]
    fn scale_matrix() -> Result<()> {
        let _exclusive = APPRENTICE_TEST.lock().unwrap();
        let _sta = Apartment::enter()?;
        let a = Obj::apprentice()?;
        let tg = a.obj("TransientGeometry")?;
        let m = tg.make("CreateMatrix", vec![])?;
        for (i, n) in [2., 3., 4.].into_iter().enumerate() {
            m.matrix_cell(i as i32 + 1, i as i32 + 1, n)?;
        }
        m.matrix_cell(1, 4, -1.)?;
        let pt = tg.make("CreatePoint", vec![2.0.into(), 3.0.into(), 4.0.into()])?;
        pt.call("TransformBy", vec![m.as_arg()])?;
        assert_eq!(
            [pt.number("X")?, pt.number("Y")?, pt.number("Z")?],
            [3., 9., 16.]
        );
        Ok(())
    }
}
impl Obj {
    pub fn transient_body(&self, options: &Obj) -> Result<Obj> {
        let mut errors: Option<IDispatch> = None;
        let mut arg = V::default();
        // Errors is an [out] NameValueMap** and must remain alive through Invoke.
        unsafe {
            let inner = &mut *arg.Anonymous.Anonymous;
            inner.vt = VT_DISPATCH | VT_BYREF;
            inner.Anonymous.ppdispVal = &mut errors;
        }
        let result = self.make("CreateTransientSurfaceBody", vec![arg, options.as_arg()])?;
        if let Some(raw) = errors {
            let n = Obj(raw).int("Count")?;
            ensure!(n == 0, "BRep reported {n} errors");
        }
        Ok(result)
    }
}
