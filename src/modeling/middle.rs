//! Constant normal offsets between corresponding analytic supports.
use super::*;
use select::{distance, dot, norm, sub, unit};

request!(MidSurfacePlan{
    source:Source,body:i32,first:i32,second:i32,
    /// Optional point near the overlapping region of the first face, in model mm.
    near_mm:Option<P3>
});
const TOL: f64 = 1e-5;
fn scale(p: P3, v: f64) -> P3 {
    p.map(|x| x * v)
}
fn radial(p: P3, axis: P3) -> P3 {
    sub(p, scale(axis, dot(p, axis)))
}
fn coaxial(a: P3, b: P3, u: P3, v: P3) -> Result<()> {
    ensure!(
        norm(cage::cross(u, v)) < 1e-8 && norm(radial(sub(a, b), u)) <= TOL,
        "Faces are not coaxial"
    );
    Ok(())
}
fn geometry(kind: i32, a: &Obj, b: &Obj) -> Result<Option<[f64; 2]>> {
    let center = |g: &Obj| xyz(&g.obj("CenterPoint")?);
    let base = |g: &Obj| xyz(&g.obj("BasePoint")?);
    let axis = |g: &Obj| unit(inspect::vector(&g.obj("AxisVector")?)?);
    let radii =
        |prop: &str| -> Result<_> { Ok(Some([a.number(prop)? * 10., b.number(prop)? * 10.])) };
    match kind {
        5890 => Ok(None),
        5891 | 5893 => {
            let (u, v) = (axis(a)?, axis(b)?);
            coaxial(base(a)?, base(b)?, u, v)?;
            if kind == 5891 {
                return radii("Radius");
            }
            let slope = |g: &Obj| -> Result<f64> {
                let half = g.number("HalfAngle")?.abs();
                ensure!(
                    half > 1e-8 && half < std::f64::consts::FRAC_PI_2,
                    "Degenerate cone"
                );
                Ok(if g.flag("IsExpanding")? { half } else { -half })
            };
            ensure!(
                (slope(a)? - slope(b)? * dot(u, v).signum()).abs() < 1e-8,
                "Cones have different slopes"
            );
            Ok(None)
        }
        5896 => {
            ensure!(
                distance(center(a)?, center(b)?) <= TOL,
                "Spheres have different centers"
            );
            radii("Radius")
        }
        5895 => {
            ensure!(
                distance(center(a)?, center(b)?) <= TOL,
                "Tori have different centers"
            );
            coaxial(center(a)?, center(b)?, axis(a)?, axis(b)?)?;
            let (ra, rb) = (a.number("MajorRadius")?, b.number("MajorRadius")?);
            ensure!(
                (ra - rb).abs() * 10. <= TOL
                    && ra > a.number("MinorRadius")?
                    && rb > b.number("MinorRadius")?,
                "Use ring tori with equal major radius"
            );
            radii("MinorRadius")
        }
        _ => bail!(
            "Select parallel planes, coaxial cylinders, equal-slope cones, concentric spheres or matched ring tori"
        ),
    }
}
pub(super) fn face_normal(face: &Obj, p: P3) -> Result<P3> {
    let data = face.obj("Evaluator")?.probe_surface(scale(p, 0.1))?;
    ensure!(
        distance(scale(data.point_cm, 10.), p) <= TOL,
        "Face evaluation error"
    );
    unit(data.normal)
}
fn check_gap(p: P3, q: P3, n: P3, m: P3, radii: Option<[f64; 2]>) -> Result<f64> {
    let v = sub(q, p);
    let signed = dot(v, n);
    ensure!(signed.abs() > TOL, "Faces touch or coincide");
    ensure!(
        norm(radial(v, n)) <= TOL && dot(n, m) < -1. + 1e-8,
        "Opposed face normals do not align at this point. Choose near_mm inside the shared region"
    );
    if let Some([a, b]) = radii {
        ensure!(
            ((a - b).abs() - signed.abs()).abs() <= TOL,
            "Closest face is outside the corresponding radial region"
        );
    }
    Ok(signed / 2.)
}
pub(super) fn middle(
    a: &Obj,
    body: &Obj,
    first: i32,
    second: i32,
    near: Option<P3>,
) -> Result<(f64, Value)> {
    ensure!(body.flag("IsSolid")?, "Use a solid body");
    let faces = body.obj("Faces")?;
    let (f, g) = (faces.item(first)?, faces.item(second)?);
    let kind = f.int("SurfaceType")?;
    ensure!(
        kind == g.int("SurfaceType")?,
        "Choose faces of the same surface type"
    );
    let radii = geometry(kind, &f.obj("Geometry")?, &g.obj("Geometry")?)?;
    let witness = match near {
        Some(p) => f.make(
            "GetClosestPointTo",
            vec![quality::model_point(a, p)?.as_arg()],
        )?,
        None => f.obj("PointOnFace")?,
    };
    let paired = g.make("GetClosestPointTo", vec![witness.as_arg()])?;
    let p = xyz(&witness)?;
    let q = xyz(&paired)?;
    let n = face_normal(&f, p)?;
    let m = face_normal(&g, q)?;
    let offset = check_gap(p, q, n, m, radii)?;
    let direction = if offset > 0. { "positive" } else { "negative" };
    let out = json!({"type":inspect::surface(kind),"first":first,"second":second,
        "first_point_mm":p,"second_point_mm":q,"first_normal":n,"second_normal":m,
        "gap_mm":offset.abs()*2.,"offset_mm":offset.abs(),"direction":direction,
        "middle_point_mm":sub(p,scale(n,-offset)),"middle_radius_mm":radii.map(|[a,b]|(a+b)/2.),
        "scope":"Half the normal gap at corresponding analytic supports. The offset follows the first face trim. No full overlap or material continuity test."});
    Ok((offset, out))
}
pub fn mid_surface_plan(p: MidSurfacePlan) -> Result<Value> {
    check::index(p.body)?;
    check::indices(&[p.first, p.second])?;
    if let Some(v) = p.near_mm {
        check::coord(v)?;
    }
    p.source.read(|a, _, c| {
        let b = c.obj("SurfaceBodies")?.item(p.body)?;
        Ok(middle(a, &b, p.first, p.second, p.near_mm)?.1)
    })
}
#[test]
fn matched_supports() -> Result<()> {
    let origin = [0.; 3];
    let z = [0., 0., 1.];
    let x = [1., 0., 0.];
    let neg = scale(x, -1.);
    coaxial(origin, scale(z, 10.), z, scale(z, -1.))?;
    assert!(coaxial(origin, x, z, z).is_err());
    assert!(coaxial(origin, origin, z, x).is_err());
    let p = scale(x, 10.);
    let q = scale(x, 12.);
    assert_eq!(check_gap(p, q, neg, x, Some([10., 12.]))?, -1.);
    assert_eq!(check_gap(q, p, x, neg, Some([12., 10.]))?, -1.);
    assert!(check_gap(p, q, x, x, None).is_err());
    assert!(check_gap(p, q, x, neg, Some([10., 13.])).is_err());
    assert!(check_gap(p, scale(z, 12.), x, neg, None).is_err());
    Ok(())
}
