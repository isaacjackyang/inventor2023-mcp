//! Whole-body validity and wall/curvature coverage. Projection is exhaustive
//! on the input triangles, with separate flags for native analytic results.
use super::*;
mod bezier;
#[cfg(test)]
mod enclosure_tests;
mod interval;
mod native;
mod radial;
mod search;
pub use native::ExtremaBounds;
request!(BodyExtrema {
    source:Source, body:i32, chord_mm:Option<f64>,
    /// Maximum angular departure from opposite normals in degrees, default 10.
    opposed_deg:Option<f64>,
    /// Additional native curvature probes per non-constant-curvature face, 0 to 128.
    probes_per_face:Option<usize>,
    /// Enclose curvature and opposing-face Euclidean separation over complete parameter domains.
    bounds:Option<ExtremaBounds>
});
#[derive(Clone, Copy)]
struct Patch {
    pts: Triangle,
    n: P3,
    lo: P3,
    hi: P3,
}
impl Patch {
    fn new(p: Triangle) -> Result<Self> {
        let n = unit(cross(sub(p[1], p[0]), sub(p[2], p[0])))?;
        Ok(Self {
            pts: p,
            n,
            lo: std::array::from_fn(|k| bounds(&p, k).0),
            hi: std::array::from_fn(|k| bounds(&p, k).1),
        })
    }
    fn may_beat(self, b: Self, limit: f64) -> bool {
        (0..3).all(|k| self.lo[k] <= b.hi[k] + limit && b.lo[k] <= self.hi[k] + limit)
    }
    // Clip the opposite facet to the prism projected through our three
    // edges. Separation varies affinely on the remaining polygon.
    fn gap(self, b: Self) -> Option<(f64, P3, P3)> {
        let mut poly = b.pts.to_vec();
        for j in 0..3 {
            let origin = self.pts[j];
            let inward = cross(self.n, sub(self.pts[(j + 1) % 3], origin));
            let side = |p: P3| dot(inward, sub(p, origin));
            let mut out = Vec::with_capacity(6);
            let mut prev = *poly.last()?;
            for &cur in &poly {
                let (d, e) = (side(prev), side(cur));
                if (d < 0.) != (e < 0.) {
                    out.push(add(prev, mul(sub(cur, prev), d / (d - e))));
                }
                if e >= 0. {
                    out.push(cur);
                }
                prev = cur;
            }
            poly = out;
        }
        if poly.len() < 3 {
            return None;
        }
        let area = (1..poly.len() - 1)
            .map(|i| norm(cross(sub(poly[i], poly[0]), sub(poly[i + 1], poly[0]))))
            .sum::<f64>();
        if area < 1e-12 {
            return None;
        }
        let height = |p: P3| dot(sub(self.pts[0], p), self.n);
        let p = *poly
            .iter()
            .min_by(|&&p, &&q| height(p).total_cmp(&height(q)))?;
        let d = height(p);
        if d <= 1e-7 {
            return None;
        }
        let q = if poly.iter().all(|&v| (height(v) - d).abs() < 1e-9) {
            mul(
                poly.iter().copied().fold([0.; 3], add),
                1. / poly.len() as f64,
            )
        } else {
            p
        };
        Some((d, add(q, mul(self.n, d)), q))
    }
}
fn walls(m: &Facets, angle: f64) -> Result<Value> {
    let count = m.tris.len();
    ensure!(
        count <= 16000,
        "Use a larger chord tolerance for more than 16000 triangles"
    );
    let mut patches = vec![];
    for i in 0..count {
        if let Ok(p) = Patch::new(tri(m, i)) {
            patches.push((i, p));
        }
    }
    let cos = angle.to_radians().cos();
    let mut best = f64::INFINITY;
    let mut location = Value::Null;
    let mut tested = 0;
    for (k, &(i, u)) in patches.iter().enumerate() {
        for &(j, v) in &patches[k + 1..] {
            if dot(u.n, v.n) > -cos + 1e-12 || !u.may_beat(v, best) {
                continue;
            }
            tested += 1;
            ensure!(
                tested <= 5_000_000,
                "Too many opposing pairs. Increase chord tolerance."
            );
            for (a, b, first, last) in [(u, v, i, j), (v, u, j, i)] {
                if let Some((gap, p, q)) = a.gap(b)
                    && gap < best
                {
                    best = gap;
                    location = json!({"start_mm":p,"end_mm":q,"facets":[first+1,last+1]});
                }
            }
        }
    }
    Ok(
        json!({"minimum_projected_mm":best.is_finite().then_some(best),"location":location,
        "facets":count,"degenerate_skipped":count-patches.len(),"candidate_pairs":tested,
        "opposed_deg":angle,"scope":"Minimum positive normal separation over overlapping opposing facet footprints. Excludes zero-gap boundaries. Curves are tessellated. Does not certify arbitrary BRep thickness."}),
    )
}
// Independently remeasure a mesh witness on trimmed analytic supports.
// Use the normals as well as distance to reject adjacent end faces on an edge.
fn refine(a: &Obj, b: &Obj, w: &Value, t: f64) -> Result<Value> {
    let faces = b.obj("Faces")?;
    let count = faces.int("Count")?;
    ensure!(count <= 64, "Local analytic recheck is limited to 64 faces");
    let limit = 2. * t + 1e-5;
    let first: P3 = serde_json::from_value(w["location"]["start_mm"].clone())?;
    let last: P3 = serde_json::from_value(w["location"]["end_mm"].clone())?;
    let u = unit(sub(first, last))?;
    let identify = |p: P3, n: P3| -> Result<i32> {
        let mut best = (0, f64::INFINITY);
        let q = model_point(a, p)?;
        for i in 1..=count {
            let f = faces.item(i)?;
            let point = xyz(&f.make("GetClosestPointTo", vec![q.as_arg()])?)?;
            let d = distance(p, point);
            if d <= limit && d < best.1 && dot(middle::face_normal(&f, point)?, n) > 0.95 {
                best = (i, d);
            }
        }
        ensure!(
            best.0 > 0,
            "No aligned trimmed face within the witness tolerance"
        );
        Ok(best.0)
    };
    let i = identify(first, u)?;
    let j = identify(last, mul(u, -1.))?;
    ensure!(i != j, "Both witnesses belong to the same face");
    let (offset, report) = middle::middle(a, b, i, j, Some(first))?;
    let q: P3 = serde_json::from_value(report["second_point_mm"].clone())?;
    ensure!(
        offset < 0. && distance(q, last) <= limit,
        "Opposite witness does not match this analytic pair"
    );
    Ok(report)
}
fn curve_extrema(b: &Obj, probes: usize, chord: f64) -> Result<Value> {
    let faces = b.obj("Faces")?;
    let n = faces.int("Count")?;
    ensure!(n <= 4096, "Curvature search is limited to 4096 faces");
    let mut peak = -1.;
    let mut minimum = f64::INFINITY;
    let mut low_witness = Value::Null;
    let mut witness = Value::Null;
    let mut variable = vec![];
    let mut missed = vec![];
    let mut evaluated = 0;
    for i in 1..=n {
        let f = faces.item(i)?;
        let kind = f.int("SurfaceType")?;
        let point = xyz(&f.obj("PointOnFace")?)?;
        let mut observe = |pair: [f64; 2], p: P3| {
            let k = pair[0].max(pair[1]);
            let low = pair[0].min(pair[1]);
            if low < minimum {
                minimum = low;
                low_witness = json!({"face":i,"point_mm":p,"surface":inspect::surface(kind)});
            }
            evaluated += 1;
            if k > peak {
                peak = k;
                witness = json!({"face":i,"point_mm":p,"surface":inspect::surface(kind)});
            }
        };
        match kind {
            5890 => observe([0.; 2], point),
            5891 | 5896 => {
                let r = f.obj("Geometry")?.number("Radius")? * 10.;
                ensure!(r > 0., "Missing carrier radius");
                observe([1. / r, if kind == 5896 { 1. / r } else { 0. }], point);
            }
            _ => {
                variable.push(i);
                let ev = f.obj("Evaluator")?;
                let mut points = vec![point];
                if probes > 0
                    && let Ok(mesh) = f.facets(chord)
                {
                    let k = mesh.pts.len().min(probes);
                    for j in 0..k {
                        points.push(mesh.pts[j * mesh.pts.len() / k]);
                    }
                }
                for p in points {
                    match ev.probe_surface(mul(p, 0.1)) {
                        Ok(g)
                            if distance(p, mul(g.point_cm, 10.)) < 1e-4
                                && g.k_cm.iter().all(|v| v.is_finite()) =>
                        {
                            observe(g.k_cm.map(|v| v.abs() * 0.1), p)
                        }
                        _ => {
                            if missed.last() != Some(&i) {
                                missed.push(i);
                            }
                        }
                    }
                }
            }
        }
    }
    Ok(
        json!({"faces":n,"max_abs_per_mm":(peak>=0.).then_some(peak),
        "min_abs_per_mm":minimum.is_finite().then_some(minimum),"minimum_location":low_witness,
        "minimum_radius_mm":if peak>1e-12{Some(1./peak)}else{None},"location":witness,
        "analytically_complete":variable.is_empty() && n>0,"sampled_faces":variable,"probe_failures":missed,
        "evaluations":evaluated,"scope":"Face interiors only. Planes, cylinders and spheres have constant principal curvature. Other surfaces use native point samples."}),
    )
}
pub fn body_extrema(p: BodyExtrema) -> Result<Value> {
    let t = chord(p.chord_mm)?;
    let angle = p.opposed_deg.unwrap_or(10.);
    let probes = p.probes_per_face.unwrap_or(12);
    ensure!(
        (0.0..=45.).contains(&angle) && probes <= 128,
        "Use 0-45 degrees and 0-128 probes"
    );
    p.source.read(|a,_,c|{
        let version=c.text("ModelGeometryVersion")?;
        let (b,m)=surface(c,p.body,t)?;
        ensure!(b.flag("IsSolid")?,"Select a solid body");
        let check=b.call("IsEntityValid",vec![crate::com::missing(),7.into()]).and_then(|v|Ok(bool::try_from(&v)?));
        let kernel=match check {
            Ok(valid)=>json!({"level":7,"available":true,"valid":valid}),
            Err(e)=>json!({"level":7,"available":false,"error":format!("{e:#}")})
        };
        let mut walls=match walls(&m,angle) {
            Ok(v)=>v,
            Err(e) if p.bounds.is_some()=>json!({"minimum_projected_mm":null,
                "location":null,"available":false,"reason":format!("{e:#}")}),
            Err(e)=>return Err(e)
        };
        if !walls["location"].is_null(){
            walls["analytic_recheck"]=match refine(a,&b,&walls,t){
                Ok(pair)=>json!({"available":true,"pair":pair}),
                Err(e)=>json!({"available":false,"reason":format!("{e:#}")})
            };
        }
        let curvature=curve_extrema(&b,probes,t)?;
        let bounds=p.bounds.as_ref().map(|q|q.run(a,&b,angle,p.source.path.as_deref())).transpose()?;
        ensure!(version==c.text("ModelGeometryVersion")?,"Body changed during analysis");
        let mut out=json!({"body":p.body,"geometry_version":version,"chord_mm":t,"kernel":kernel,"wall":walls,"curvature":curvature,
            "validity_scope":"Level 7 includes face-to-face checks. A failure can also indicate other defects. No automatic writes."});
        if let Some(report)=bounds{out["bounds"]=report;}
        Ok(out)
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn clipped_sliver_missed_by_centroid() -> Result<()> {
        let a = Patch::new([[0., 0., 0.], [10., 0., 0.], [0., 10., 0.]])?;
        let b = Patch::new([[9.99, 0., -0.025], [9.99, 2., -0.025], [12., 0., -0.025]])?;
        let (d, p, _) = a.gap(b).unwrap();
        assert!((d - 0.025).abs() < 1e-12 && p[0] > 9.99);
        let outside = Patch::new([[11., 0., -0.001], [11., 2., -0.001], [12., 0., -0.001]])?;
        assert!(a.gap(outside).is_none());
        Ok(())
    }
}
