//! Intersect two closed, oriented triangle meshes by integrating their shared
//! vertical intervals. This avoids voxel resolution and sampled point tests.
use super::*;
mod machining;
use crate::com::Facets;
use cage::{add, bounds, mul};
pub use machining::*;
use select::sub;
use std::collections::HashMap;

request!(VolumeDifference{
    before:Source,after:Source,before_body:i32,after_body:i32,
    /// Default false. Use Inventor Boolean intersection on transient copies of two visible IPTs.
    native:Option<bool>,
    /// Mesh mode only. This controls Inventor tessellation, not a volume tolerance.
    chord_mm:Option<f64>
});
type Tri = [P3; 3];

#[derive(Default)]
struct Sum {
    value: f64,
    correction: f64,
}
impl Sum {
    fn add(&mut self, x: f64) {
        let y = x - self.correction;
        let t = self.value + y;
        self.correction = (t - self.value) - y;
        self.value = t;
    }
}
fn side(a: P3, b: P3, p: P3) -> f64 {
    (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
}
struct Facet {
    t: Tri,
    area2: f64,
    sign: f64,
    x: (f64, f64),
    y: (f64, f64),
}
impl Facet {
    fn height(&self, p: P3) -> f64 {
        let [a, b, c] = self.t;
        a[2] + (side(c, a, p) * (b[2] - a[2]) + side(a, b, p) * (c[2] - a[2])) / self.area2
    }
}

struct Surface {
    faces: Vec<Facet>,
    volume: f64,
}
impl Surface {
    fn project(m: &Facets, origin: P3) -> Result<Self> {
        ensure!(
            (1..=250_000).contains(&m.tris.len()),
            "Use 1-250000 facets per body. Adjust chord_mm"
        );
        let mut faces = vec![];
        let mut integral = Sum::default();
        let mut edges = HashMap::<[[i64; 3]; 2], (u32, i32)>::new();
        for tri in &m.tris {
            let mut t = tri.map(|i| sub(m.pts[i], origin));
            let keys = t.map(|p| p.map(|v| (v * 1e7).round() as i64));
            if keys[0] == keys[1] || keys[1] == keys[2] || keys[0] == keys[2] {
                continue;
            }
            for i in 0..3 {
                let (a, b) = (keys[i], keys[(i + 1) % 3]);
                let count = edges.entry([a.min(b), a.max(b)]).or_default();
                count.0 += 1;
                count.1 += if a < b { 1 } else { -1 };
            }
            let d = side(t[0], t[1], t[2]);
            if d == 0. {
                continue;
            }
            integral.add(d * (t[0][2] + t[1][2] + t[2][2]) / 6.);
            if d < 0. {
                t.swap(1, 2);
            }
            faces.push(Facet {
                t,
                sign: d.signum(),
                area2: d.abs(),
                x: bounds(&t, 0),
                y: bounds(&t, 1),
            });
        }
        let invalid = edges.values().filter(|&&v| v != (2, 0)).count();
        ensure!(
            invalid == 0,
            "Mesh has {invalid} unpaired, non-manifold or misoriented edges. Try a different chord_mm or native mode"
        );
        ensure!(
            integral.value > 1e-10 && integral.value.is_finite(),
            "Invalid oriented mesh volume"
        );
        faces.sort_unstable_by(|a, b| a.x.0.total_cmp(&b.x.0));
        Ok(Self {
            faces,
            volume: integral.value,
        })
    }
}
// Keep the part of a convex polygon in the supplied half-space. Points carry
// the height on the first plane and all clipping distances are affine.
fn clip(input: &[P3], out: &mut Vec<P3>, value: impl Fn(P3) -> f64) {
    out.clear();
    let Some(mut start) = input.last().copied() else {
        return;
    };
    let mut d = value(start);
    for &end in input {
        let e = value(end);
        if (d > 0. && e < 0.) || (d < 0. && e > 0.) {
            out.push(add(start, mul(sub(end, start), d / (d - e))));
        }
        if e >= 0. {
            out.push(end);
        }
        start = end;
        d = e;
    }
}
fn linear_integral(points: &[P3], height: impl Fn(P3) -> f64) -> f64 {
    if points.len() < 3 {
        return 0.;
    }
    let a = points[0];
    points[1..]
        .windows(2)
        .map(|pair| {
            let (b, c) = (pair[0], pair[1]);
            side(a, b, c) * (height(a) + height(b) + height(c)) / 6.
        })
        .sum()
}
// For a solid, its indicator at (x,y,z) is the signed sum of all faces
// above z. A pair contributes the lower height over their shared footprint.
// min(A,B) = A - max(A-B,0), so coplanar overlaps are counted exactly once.
fn column(a: &Facet, b: &Facet, poly: &mut Vec<P3>, temp: &mut Vec<P3>) -> f64 {
    poly.clear();
    poly.extend(a.t);
    for i in 0..3 {
        clip(poly, temp, |p| side(b.t[i], b.t[(i + 1) % 3], p));
        std::mem::swap(poly, temp);
        if poly.len() < 3 {
            return 0.;
        }
    }
    let delta = |p: P3| p[2] - b.height(p);
    clip(poly, temp, delta);
    (linear_integral(poly, |p| p[2]) - linear_integral(temp, delta)) * a.sign * b.sign
}
fn report(a: f64, b: f64, common: f64, rel: f64) -> Result<Value> {
    ensure!(
        [a, b, common].iter().all(|d| d.is_finite()) && a > 0. && b > 0.,
        "Non-finite or empty body"
    );
    let eps = rel * a.min(b) + 1e-8;
    ensure!(
        common >= -eps && common <= a.min(b) + eps,
        "Inconsistent intersection volume, try finer geometry"
    );
    let common = common.clamp(0., a.min(b));
    let removed = a - common;
    let added = b - common;
    Ok(
        json!({"before_mm3":a,"after_mm3":b,"common_mm3":common,"removed_mm3":removed,
    "added_mm3":added,"net_change_mm3":b-a,"symmetric_difference_mm3":removed+added,"union_mm3":a+added}),
    )
}
fn intersect(a: &Facets, b: &Facets) -> Result<Value> {
    let origin = a.pts.first().copied().context("Empty mesh")?;
    let a = Surface::project(a, origin)?;
    let b = Surface::project(b, origin)?;
    let (value, pairs) = common_volume(&a, &b)?;
    let mut v = report(a.volume, b.volume, value, 1e-7)?;
    v["projected_pairs"] = json!(pairs);
    Ok(v)
}
fn common_volume(a: &Surface, b: &Surface) -> Result<(f64, usize)> {
    let mut sum = Sum::default();
    let (mut poly, mut temp) = (Vec::with_capacity(9), Vec::with_capacity(9));
    let (mut scans, mut pairs) = (0usize, 0usize);
    let mut first = 0;
    for f in &a.faces {
        while first < b.faces.len() && b.faces[first].x.1 <= f.x.0 {
            first += 1;
        }
        for g in &b.faces[first..] {
            if g.x.0 >= f.x.1 {
                break;
            }
            scans += 1;
            ensure!(
                scans <= 100_000_000,
                "Too many face bounds. Increase chord_mm or use native mode"
            );
            if g.x.1 <= f.x.0 || f.y.0 >= g.y.1 || f.y.1 <= g.y.0 {
                continue;
            }
            pairs += 1;
            ensure!(
                pairs <= 10_000_000,
                "Too many facet pairs. Increase chord_mm or use native mode"
            );
            sum.add(column(f, g, &mut poly, &mut temp));
        }
    }
    Ok((sum.value, pairs))
}
fn solid(c: &Obj, index: i32) -> Result<Obj> {
    let b = c.obj("SurfaceBodies")?.item(index)?;
    ensure!(b.flag("IsSolid")?, "Requires a solid body");
    Ok(b)
}
fn visible(a: &Obj, source: &Source, index: i32) -> Result<(Obj, Obj, String)> {
    ensure!(
        source.path.is_none(),
        "Native comparison needs visible parts. Use document_id"
    );
    let d = find(
        a,
        source
            .document_id
            .as_deref()
            .context("Missing document_id")?,
    )?;
    ensure!(
        kind(&d)? == PART && !d.flag("RequiresUpdate")?,
        "Use an updated IPT"
    );
    let c = d.obj("ComponentDefinition")?;
    let version = c.text("ModelGeometryVersion")?;
    ensure!(
        source
            .geometry_version
            .as_ref()
            .is_none_or(|v| v == &version),
        "Geometry changed"
    );
    let b = solid(&c, index)?;
    Ok((c, b, version))
}
pub fn volume_difference(p: VolumeDifference) -> Result<Value> {
    check::index(p.before_body)?;
    check::index(p.after_body)?;
    let (mut result, va, vb) = if p.native.unwrap_or(false) {
        ensure!(p.chord_mm.is_none(), "chord_mm is for mesh mode");
        let app = connect()?;
        let kernel = app.obj("TransientBRep")?;
        let (ca, a, va) = visible(&app, &p.before, p.before_body)?;
        let (cb, b, vb) = visible(&app, &p.after, p.after_body)?;
        let copy = |body: &Obj| -> Result<Obj> {
            let tmp = kernel.make("Copy", vec![body.as_arg()])?;
            ensure!(tmp.flag("IsTransient")?, "Expected transient copy");
            Ok(tmp)
        };
        let x = copy(&a)?;
        let y = copy(&b)?;
        let (v1, v2) = (a.volume_cm3()? * 1000., b.volume_cm3()? * 1000.);
        let common = if a.same(&b)? {
            v1
        } else {
            kernel.call("DoBoolean", vec![x.as_arg(), y.as_arg(), 74243.into()])?;
            if x.obj("Faces")?.int("Count")? == 0 {
                0.
            } else {
                ensure!(
                    x.flag("IsSolid")?,
                    "Kernel did not return a solid intersection"
                );
                x.volume_cm3()? * 1000.
            }
        };
        ensure!(
            ca.text("ModelGeometryVersion")? == va && cb.text("ModelGeometryVersion")? == vb,
            "Geometry changed while comparing"
        );
        let mut r = report(v1, v2, common, 3e-5)?;
        r["method"] = json!("Inventor transient BRep intersection, volume precision 0.001 percent");
        (r, va, vb)
    } else {
        let chord = quality::chord(p.chord_mm)?;
        let read = |source: &Source, i: i32| -> Result<(Facets, String)> {
            let mut facets = None;
            let info = source.read(|_, _, c| {
                facets = Some(solid(c, i)?.facets(chord)?);
                Ok(json!({}))
            })?;
            Ok((
                facets.context("No mesh")?,
                info["geometry_version"]
                    .as_str()
                    .context("Missing version")?
                    .into(),
            ))
        };
        let (a, va) = read(&p.before, p.before_body)?;
        let (b, vb) = read(&p.after, p.after_body)?;
        let mut r = intersect(&a, &b)?;
        r["method"] = json!(
            "Shared vertical intervals of closed oriented triangle meshes. Curved surfaces are approximated."
        );
        r["chord_mm"] = json!(chord);
        (r, va, vb)
    };
    result["before_version"] = json!(va);
    result["after_version"] = json!(vb);
    result["alignment"] = json!("Shared model XYZ coordinates, no registration or scaling");
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    pub(super) fn block(lo: P3, hi: P3) -> Facets {
        let pts = (0..8)
            .map(|k| std::array::from_fn(|i| if k & (1 << i) == 0 { lo[i] } else { hi[i] }))
            .collect();
        let tris = vec![
            [0, 2, 3],
            [0, 3, 1],
            [4, 5, 7],
            [4, 7, 6],
            [0, 1, 5],
            [0, 5, 4],
            [2, 6, 7],
            [2, 7, 3],
            [0, 4, 6],
            [0, 6, 2],
            [1, 3, 7],
            [1, 7, 5],
        ];
        Facets {
            pts,
            normals: vec![],
            tris,
        }
    }
    fn near(v: &Value, e: f64) {
        assert!((v.as_f64().unwrap() - e).abs() < 1e-8, "{v} != {e}");
    }
    #[test]
    fn translated_and_hollow() -> Result<()> {
        let mut a = block([0.; 3], [3.; 3]);
        let b = block([1.; 3], [4.; 3]);
        let r = intersect(&a, &b)?;
        near(&r["common_mm3"], 8.);
        near(&r["added_mm3"], 19.);
        near(&r["removed_mm3"], 19.);
        near(&r["net_change_mm3"], 0.);
        near(&r["symmetric_difference_mm3"], 38.);
        for shift in [3., 4.] {
            near(
                &intersect(&a, &block([shift, 0., 0.], [7., 3., 3.]))?["common_mm3"],
                0.,
            );
        }
        let inner = block([1.; 3], [2.; 3]);
        a.pts.extend(&inner.pts);
        for &[i, j, k] in &inner.tris {
            a.tris.push([i + 8, k + 8, j + 8]);
        }
        near(&intersect(&a, &inner)?["common_mm3"], 0.);
        near(&intersect(&a, &a)?["common_mm3"], 26.);
        near(&intersect(&b, &a)?["common_mm3"], 7.);
        a.tris.pop();
        assert!(intersect(&a, &b).is_err());
        Ok(())
    }
    #[test]
    fn crossing_planes() -> Result<()> {
        // z <= 1-x-y in the unit simplex. Clip by z=0.5 in both orders.
        let mut a = Facets {
            pts: vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            normals: vec![],
            tris: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        };
        let mut b = block([0.; 3], [1., 1., 0.5]);
        for shift in [[0.; 3], [1e5, -1e5, 5e5]] {
            for p in a.pts.iter_mut().chain(&mut b.pts) {
                *p = add(*p, shift);
            }
            for (left, right) in [(&a, &b), (&b, &a)] {
                near(&intersect(left, right)?["common_mm3"], 7. / 48.);
            }
        }
        Ok(())
    }
}
