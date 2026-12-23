//! Sampled body analysis on Inventor's tessellated BRep. All coordinates are mm.
use super::*;
use super::{
    cage::{add, bounds, contact, cross, mul},
    select::{distance, dot, norm, sub, unit},
};
use crate::com::Facets;
type Triangle = [P3; 3];
request!(Quality{source:Source,body:i32,chord_mm:Option<f64>,pull:Option<P3>,min_draft_deg:Option<f64>,density_kg_m3:Option<f64>,wall_limit_mm:Option<f64>,samples:Option<usize>});
request!(Section{source:Source,body:i32,chord_mm:Option<f64>,point_mm:P3,normal:P3,offset:Option<usize>});
request!(CompareBodies{before:Source,after:Source,before_body:i32,after_body:i32,chord_mm:Option<f64>,samples:Option<usize>});
pub(super) fn chord(t: Option<f64>) -> Result<f64> {
    let t = t.unwrap_or(0.1);
    ensure!(
        (0.001..=10.).contains(&t),
        "Chord tolerance must be 0.001 to 10 mm"
    );
    Ok(t)
}
fn surface(c: &Obj, id: i32, t: f64) -> Result<(Obj, Facets)> {
    check::index(id)?;
    let b = c.obj("SurfaceBodies")?.item(id)?;
    let f = b.facets(t)?;
    Ok((b, f))
}
fn tri(m: &Facets, i: usize) -> Triangle {
    m.tris[i].map(|j| m.pts[j])
}
fn center(t: Triangle) -> P3 {
    mul(add(t[0], add(t[1], t[2])), 1. / 3.)
}
fn samples(m: &Facets, n: Option<usize>) -> Result<Vec<usize>> {
    let n = n.unwrap_or(256);
    ensure!((1..=4096).contains(&n), "Use 1..4096 samples");
    let k = n.min(m.tris.len()).min(24_000_000 / m.tris.len());
    Ok((0..k).map(|i| i * m.tris.len() / k).collect())
}
fn ray(origin: P3, dir: P3, [a, b, c]: Triangle) -> Option<f64> {
    let (e, f) = (sub(b, a), sub(c, a));
    let p = cross(dir, f);
    let det = dot(e, p);
    if det.abs() < 1e-12 {
        return None;
    }
    let s = sub(origin, a);
    let u = dot(s, p) / det;
    let q = cross(s, e);
    let v = dot(dir, q) / det;
    let d = dot(f, q) / det;
    (u >= -1e-9 && v >= -1e-9 && u + v <= 1. + 1e-9 && d > 1e-7).then_some(d)
}
fn wall(m: &Facets, n: Option<usize>, limit: f64) -> Result<Value> {
    let ids = samples(m, n)?;
    let mut valid = 0;
    let mut under = 0;
    let mut best = f64::INFINITY;
    let mut at = Value::Null;
    for &i in &ids {
        let t = tri(m, i);
        let p = center(t);
        let Ok(dir) = unit(cross(sub(t[2], t[0]), sub(t[1], t[0]))) else {
            continue;
        };
        let mut first = f64::INFINITY;
        for j in 0..m.tris.len() {
            if i != j
                && let Some(d) = ray(p, dir, tri(m, j))
            {
                first = first.min(d);
            }
        }
        if first.is_finite() {
            valid += 1;
            if first < limit {
                under += 1;
            }
            if first < best {
                best = first;
                at = json!({"facet":i+1,"start_mm":p,"end_mm":add(p,mul(dir,best))});
            }
        }
    }
    Ok(
        json!({"samples":ids.len(),"hits":valid,"minimum_sample_mm":best.is_finite().then_some(best),"below_limit":under,"limit_mm":limit,"location":at,"method":"First inward normal hit at sampled facet centroids. Not a global minimum."}),
    )
}
// Integrate tetrahedra relative to a nearby origin. Q = integral(x x^T) dV.
// Parallel-axis shift to centroid before converting to the inertia tensor.
fn integrals(m: &Facets, density: Option<f64>) -> Result<Value> {
    let origin = m.pts[0];
    let mut v = 0.;
    let mut first = [0.; 3];
    let mut q = [[0.; 3]; 3];
    for t in &m.tris {
        let r = t.map(|i| sub(m.pts[i], origin));
        let dv = dot(r[0], cross(r[1], r[2])) / 6.;
        let s = add(r[0], add(r[1], r[2]));
        v += dv;
        first = add(first, mul(s, dv / 4.));
        for i in 0..3 {
            for j in 0..3 {
                q[i][j] += dv / 20. * (s[i] * s[j] + r.iter().map(|p| p[i] * p[j]).sum::<f64>());
            }
        }
    }
    ensure!(
        v > 1e-10,
        "Nonpositive signed volume. Check winding and closure"
    );
    let c = mul(first, 1. / v);
    for i in 0..3 {
        for j in 0..3 {
            q[i][j] -= v * c[i] * c[j];
        }
    }
    let trace = q[0][0] + q[1][1] + q[2][2];
    for (i, row) in q.iter_mut().enumerate() {
        for (j, e) in row.iter_mut().enumerate() {
            *e = if i == j { trace - *e } else { -*e };
        }
    }
    let rho = density.map(|d| d * 1e-9);
    Ok(
        json!({"volume_mm3":v,"centroid_mm":add(c,origin),"density_kg_m3":density,"mass_kg":rho.map(|d|d*v),"volume_inertia_mm5":q,"inertia_kg_mm2":rho.map(|d|q.map(|r|r.map(|v|v*d))),"about":"centroid, model XYZ axes, uniform density, tessellated approximation"}),
    )
}
mod extrema;
pub use extrema::*;
fn contacts(m: &Facets) -> Value {
    let mut rows: Vec<_> = (0..m.tris.len())
        .map(|i| {
            let t = tri(m, i);
            (i, bounds(&t, 0), bounds(&t, 1), bounds(&t, 2))
        })
        .collect();
    rows.sort_unstable_by(|a, b| a.1.0.total_cmp(&b.1.0));
    let mut tested = 0;
    let mut pairs = vec![];
    let mut complete = true;
    'scan: for (k, &(i, (_, h), (u, v), (p, q))) in rows.iter().enumerate() {
        for &(j, (lo, _), (s, t), (x, y)) in &rows[k + 1..] {
            if lo > h + 1e-8 {
                break;
            }
            tested += 1;
            if tested > 12_000_000 || pairs.len() >= 50 {
                complete = false;
                break 'scan;
            }
            if s > v || t < u || x > q || y < p {
                continue;
            }
            let a = tri(m, i);
            let b = tri(m, j);
            if !a.iter().any(|&p| b.iter().any(|&q| distance(p, q) < 1e-7)) && contact(a, b) {
                pairs.push([i + 1, j + 1]);
            }
        }
    }
    json!({"candidate_facet_pairs":pairs,"complete":complete,"scope":"Tessellation screen excluding pairs sharing a point; includes touching facets."})
}
pub fn quality(p: Quality) -> Result<Value> {
    let t = chord(p.chord_mm)?;
    let pull = unit(p.pull.unwrap_or([0., 0., 1.]))?;
    let limit = p.min_draft_deg.unwrap_or(2.);
    let min = p.wall_limit_mm.unwrap_or(1.);
    ensure!(
        (0.0..=90.).contains(&limit)
            && min > 0.
            && p.density_kg_m3.is_none_or(|d| d > 0. && d < 1e7),
        "Invalid limit or density"
    );
    p.source.read(|_,_,c|{
  let (b,m)=surface(c,p.body,t)?;
  let solid=b.flag("IsSolid")?;
  let mut areas=[0.;3];let mut skipped=0;
  let mut curve=0f64;let mut edge=None;
  for (i,&indices) in m.tris.iter().enumerate(){
    let [a,b,c]=tri(&m,i);
    let n=cross(sub(b,a),sub(c,a));
    let Ok(dir)=unit(n) else{skipped+=1;continue};
    let deg=dot(dir,pull).clamp(-1.,1.).asin().to_degrees();
    areas[if deg.abs()<limit{1}else{usize::from(deg>=0.)*2}]+=norm(n)/2.;
    for j in 0..3{
      let (a,b)=(indices[j],indices[(j+1)%3]);
      let d=distance(m.pts[a],m.pts[b]);
      if d<1e-7 {continue}
      let k=distance(m.normals[a],m.normals[b])/d;
      if k>curve{curve=k;edge=Some([m.pts[a],m.pts[b]]);}
    }
  }
  Ok(json!({"chord_mm":t,"solid":solid,"facet_count":m.tris.len(),"degenerate_facets":skipped,
   "draft":{"pull":pull,"threshold_deg":limit,"negative_mm2":areas[0],"below_abs_threshold_mm2":areas[1],"positive_mm2":areas[2]},
   "curvature_estimate":{"max_normal_change_per_mm":curve,"edge_mm":edge,"scope":"Vertex-normal change per chord along facet edges"},
   "integrals":if solid{integrals(&m,p.density_kg_m3)?}else{Value::Null},
   "wall":if solid{wall(&m,p.samples,min)?}else{Value::Null},"intersections":contacts(&m)}))
 })
}

// The outward facet normal determines contour traversal. Hole boundaries
// wind opposite to the exterior, so signed moments subtract their area.
fn section_properties(lines: &[[P3; 2]], n: P3, coplanar: usize, solid: bool) -> Value {
    use std::collections::HashMap;
    let failed = |why: &str| json!({"available":false,"reason":why});
    if !solid {
        return failed("A solid is required");
    }
    if coplanar != 0 {
        return failed("Plane coincides with facets");
    }
    if lines.is_empty() {
        return failed("No section segments");
    }
    if lines.len() > 250000 {
        return failed("Too many segments to check contour topology");
    }
    let anchor = lines[0][0];
    let ref_axis = if n[0].abs() < 0.9 {
        [1., 0., 0.]
    } else {
        [0., 1., 0.]
    };
    let Ok(x) = unit(sub(ref_axis, mul(n, dot(n, ref_axis)))) else {
        return failed("Undefined section axes");
    };
    let y = cross(n, x);
    let local = |p: P3| {
        let r = sub(p, anchor);
        [dot(r, x), dot(r, y)]
    };
    let key = |p: P3| p.map(|x| (x * 1e7).round() as i64);
    let mut next = HashMap::new();
    let mut area = 0.;
    let mut moment = [0.; 2];
    let mut ix = 0.;
    let mut iy = 0.;
    let mut ixy = 0.;
    for &[a, b] in lines {
        if key(a) == key(b) || next.insert(key(a), key(b)).is_some() {
            return failed("Ambiguous or collapsed contour");
        }
        let [u, v] = local(a);
        let [s, t] = local(b);
        let f = u * t - s * v;
        area += f / 2.;
        moment[0] += (u + s) * f / 6.;
        moment[1] += (v + t) * f / 6.;
        ix += (v * v + v * t + t * t) * f / 12.;
        iy += (u * u + u * s + s * s) * f / 12.;
        ixy += (2. * u * v + u * t + s * v + 2. * s * t) * f / 24.;
    }
    let mut loops = 0;
    for &[start, _] in lines {
        let root = key(start);
        let Some(mut end) = next.remove(&root) else {
            continue;
        };
        while end != root {
            let Some(step) = next.remove(&end) else {
                return failed("Open or branching contour");
            };
            end = step;
        }
        loops += 1;
    }
    if area <= 1e-10 {
        return failed("Section is degenerate or winding is inconsistent");
    }
    let [cx, cy] = moment.map(|s| s / area);
    ix -= area * cy * cy;
    iy -= area * cx * cx;
    ixy -= area * cx * cy;
    if ix < 0. || iy < 0. {
        return failed("Inconsistent section moments");
    }
    json!({"available":true,"closed_loops":loops,"area_mm2":area,
        "centroid_mm":add(anchor,add(mul(x,cx),mul(y,cy))),"x_axis":x,"y_axis":y,
        "ix_mm4":ix,"iy_mm4":iy,"ixy_mm4":ixy,"polar_mm4":ix+iy,
        "scope":"Tessellated section. Centroidal area moments about the reported axes. Ixy integrates x*y."})
}

#[test]
fn hollow_section() {
    let n = [0., 0., 1.];
    let mut lines = Vec::new();
    for (r, sign) in [(2., 1.), (1., -1.)] {
        let p = [
            [-r, -r * sign, 3.],
            [r, -r * sign, 3.],
            [r, r * sign, 3.],
            [-r, r * sign, 3.],
        ];
        for i in 0..4 {
            lines.push([p[i], p[(i + 1) % 4]]);
        }
    }
    let properties = section_properties(&lines, n, 0, true);
    assert_eq!(properties["closed_loops"], 2);
    assert_eq!(properties["area_mm2"], 12.);
    assert!((properties["ix_mm4"].as_f64().unwrap() - 20.).abs() < 1e-8);
    assert!((properties["iy_mm4"].as_f64().unwrap() - 20.).abs() < 1e-8);
    assert_eq!(section_properties(&lines, n, 1, true)["available"], false);
    lines.pop();
    assert_eq!(section_properties(&lines, n, 0, true)["available"], false);
}

pub fn section(p: Section) -> Result<Value> {
    check::coord(p.point_mm)?;
    let n = unit(p.normal)?;
    let t = chord(p.chord_mm)?;
    p.source.read(|_,_,c|{
  let (body,m)=surface(c,p.body,t)?;
  let mut lines=Vec::new();let mut coplanar=0;
  let mut seen=std::collections::BTreeSet::new();
  for i in 0..m.tris.len(){
    let points=tri(&m,i);
    let d=points.map(|x|dot(sub(x,p.point_mm),n));
    if d.iter().all(|v|v.abs()<1e-8){coplanar+=1;continue}
    let mut cuts=vec![];
    for j in 0..3{
      let k=(j+1)%3;
      if d[j].abs()<1e-8{cuts.push(points[j]);}
      else if d[k].abs()>=1e-8 && d[j].signum()!=d[k].signum(){
       cuts.push(add(points[j],mul(sub(points[k],points[j]),d[j]/(d[j]-d[k]))));
      }
    }
    if let [a,b]=cuts[..] && distance(a,b)>1e-8{
       let mut key=[a,b].map(|p|p.map(|x|(x*1e7).round() as i64));key.sort();
       if seen.insert(key){
            let outward=cross(sub(points[1],points[0]),sub(points[2],points[0]));
            let forward=dot(cross(n,outward),sub(b,a))>0.;
            lines.push(if forward{[a,b]}else{[b,a]});
       }
    }
  }
  let start=p.offset.unwrap_or(0).min(lines.len());
  let end=(start+128).min(lines.len());
  Ok(json!({"chord_mm":t,"normal":n,"point_mm":p.point_mm,"properties":section_properties(&lines,n,coplanar,body.flag("IsSolid")?),"segment_count":lines.len(),"length_mm":lines.iter().map(|l|distance(l[0],l[1])).sum::<f64>(),"coplanar_facets_skipped":coplanar,"segments_mm":&lines[start..end],"next_offset":(end<lines.len()).then_some(end)}))
 })
}
fn segment_sq(p: P3, a: P3, b: P3) -> f64 {
    let ab = sub(b, a);
    let ap = sub(p, a);
    let d = sub(
        ap,
        mul(ab, (dot(ab, ap) / dot(ab, ab).max(1e-24)).clamp(0., 1.)),
    );
    dot(d, d)
}
fn dist_sq(p: P3, [a, b, c]: Triangle) -> f64 {
    let n = cross(sub(b, a), sub(c, a));
    let e = [(a, b), (b, c), (c, a)];
    if dot(n, n) > 1e-24
        && e.iter()
            .all(|&(a, b)| dot(n, cross(sub(b, a), sub(p, a))) >= 0.)
    {
        return dot(n, sub(p, a)).powi(2) / dot(n, n);
    }
    e.into_iter()
        .map(|(a, b)| segment_sq(p, a, b))
        .fold(f64::INFINITY, f64::min)
}
fn deviation(a: &Facets, b: &Facets, n: Option<usize>) -> Result<Value> {
    let ids = samples(a, n)?;
    let mut max = 0.;
    let mut sum = 0.;
    let mut at = None;
    let k = ids.len().min(24_000_000 / b.tris.len());
    for i in 0..k {
        let p = center(tri(a, ids[i * ids.len() / k]));
        let d = (0..b.tris.len())
            .map(|j| dist_sq(p, tri(b, j)))
            .fold(f64::INFINITY, f64::min);
        if d > max {
            max = d;
            at = Some(p)
        }
        sum += d;
    }
    Ok(json!({"samples":k,"max_mm":max.sqrt(),"rms_mm":(sum/k as f64).sqrt(),"max_at_mm":at}))
}
pub fn compare_bodies(p: CompareBodies) -> Result<Value> {
    let t = chord(p.chord_mm)?;
    let capture = |src: &Source, id: i32| -> Result<_> {
        let mut mesh = None;
        let report=src.read(|_,_,c|{
   let (b,m)=surface(c,id,t)?;
   let r=json!({"faces":b.obj("Faces")?.int("Count")?,"volume_mm3":b.volume_cm3().ok().map(|v|v*1000.),"facets":m.tris.len(),"bounds_mm":inspect::bounds(&b.obj("RangeBox")?)?});
   mesh=Some(m);Ok(r)
  })?;
        Ok((report, mesh.context("No geometry")?))
    };
    let (before, a) = capture(&p.before, p.before_body)?;
    let (after, b) = capture(&p.after, p.after_body)?;
    let dv = after["volume_mm3"]
        .as_f64()
        .zip(before["volume_mm3"].as_f64())
        .map(|(y, x)| y - x);
    Ok(
        json!({"before":before,"after":after,"chord_mm":t,"volume_change_mm3":dv,"before_to_after":deviation(&a,&b,p.samples)?,"after_to_before":deviation(&b,&a,p.samples)?,"scope":"Sampled facet centers to opposite mesh in shared model coordinates, without alignment. Zero sampled distance does not certify identity."}),
    )
}

choices!(Shade {
    Shaded,
    Zebra,
    Draft
});
request!(RenderBody{source:Option<Source>,body:Option<i32>,shape:Option<Shape>,chord_mm:Option<f64>,eye:Option<P3>,style:Option<Shade>,pull:Option<P3>,min_draft_deg:Option<f64>,size:Option<usize>});
pub fn render(p: RenderBody) -> Result<Vec<u8>> {
    render_mesh(p, None)
}
pub(super) fn render_mesh(
    p: RenderBody,
    assembly: Option<(Facets, Vec<[u8; 3]>)>,
) -> Result<Vec<u8>> {
    let size = p.size.unwrap_or(640);
    ensure!((128..=1200).contains(&size), "Use a 128-1200 pixel square");
    let z = unit(p.eye.unwrap_or([1., -1.4, 0.9]))?;
    let x = unit(cross(
        if z[2].abs() < 0.999 {
            [0., 0., 1.]
        } else {
            [0., 1., 0.]
        },
        z,
    ))?;
    let y = cross(z, x);
    let light = unit(add(add(mul(x, -0.5), y), z))?;
    let pull = unit(p.pull.unwrap_or([0., 0., 1.]))?;
    let limit = p.min_draft_deg.unwrap_or(2.);
    ensure!((0.0..=90.).contains(&limit), "Invalid threshold");
    let style = p.style.unwrap_or(Shade::Shaded);
    let mut colors = vec![];
    let m = if let Some((mesh, palette)) = assembly {
        ensure!(
            palette.len() == mesh.tris.len(),
            "Invalid assembly color table"
        );
        colors = palette;
        mesh
    } else {
        match (&p.source, &p.shape) {
            (Some(src), None) => {
                let mut m = None;
                src.read(|_, _, c| {
                    m = Some(surface(c, p.body.unwrap_or(1), chord(p.chord_mm)?)?.1);
                    Ok(json!({}))
                })?;
                m.context("Missing mesh")?
            }
            (None, Some(shape)) => {
                ensure!(
                    p.body.is_none() && p.chord_mm.is_none(),
                    "Only IPT accepts body and chord_mm"
                );
                cage::faceted(shape)?
            }
            _ => bail!("Specify either source or shape"),
        }
    };
    let mut screen: Vec<P3> = m
        .pts
        .iter()
        .map(|&q| [dot(q, x), -dot(q, y), dot(q, z)])
        .collect();
    let range = |k: usize| {
        screen
            .iter()
            .map(|q| q[k])
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), v| {
                (a.min(v), b.max(v))
            })
    };
    let (l, r) = range(0);
    let (u, d) = range(1);
    let extent = (r - l).max(d - u);
    ensure!(extent > 1e-8, "View has zero extent");
    let scale = 0.9 * size as f64 / extent;
    for q in &mut screen {
        q[0] = (q[0] - (r + l) / 2.) * scale + size as f64 / 2.;
        q[1] = (q[1] - (u + d) / 2.) * scale + size as f64 / 2.;
    }
    let mut rgb = [238u8, 243, 247].repeat(size * size);
    let mut depth = vec![f64::NEG_INFINITY; size * size];
    let mut budget = 0usize;
    for (triangle, &indices) in m.tris.iter().enumerate() {
        let t = indices.map(|i| screen[i]);
        let [a, b, c] = t;
        let e = sub(b, a);
        let f = sub(c, a);
        let det = e[0] * f[1] - e[1] * f[0];
        if det.abs() < 1e-9 {
            continue;
        }
        let (l, r) = bounds(&t, 0);
        let (u, d) = bounds(&t, 1);
        budget += (r.ceil() as usize - l as usize + 1) * (d.ceil() as usize - u as usize + 1);
        ensure!(budget <= 150_000_000, "View too dense, use a smaller size");
        let [na, nb, nc] = indices.map(|i| m.normals[i]);
        for v in u as usize..(d.ceil() as usize).min(size) {
            for h in l as usize..(r.ceil() as usize).min(size) {
                let s = h as f64 + 0.5 - a[0];
                let t = v as f64 + 0.5 - a[1];
                let i = (s * f[1] - t * f[0]) / det;
                let j = (e[0] * t - e[1] * s) / det;
                if i < -1e-9 || j < -1e-9 || i + j > 1. + 1e-9 {
                    continue;
                }
                let w = a[2] + i * e[2] + j * f[2];
                let k = v * size + h;
                if w <= depth[k] {
                    continue;
                }
                let Ok(n) = unit(add(mul(na, 1. - i - j), add(mul(nb, i), mul(nc, j)))) else {
                    continue;
                };
                depth[k] = w;
                let s = 0.47 + 0.53 * dot(n, light).max(0.);
                let color = match style {
                    Shade::Draft => {
                        let deg = dot(n, pull).clamp(-1., 1.).asin().to_degrees();
                        if deg.abs() < limit {
                            [249, 192, 48]
                        } else if deg < 0. {
                            [201, 55, 61]
                        } else {
                            [24, 154, 115]
                        }
                    }
                    Shade::Zebra => {
                        let r = sub(mul(n, 2. * dot(z, n)), z);
                        if (dot(x, r) * 36.).sin() >= 0. {
                            [254, 253, 242]
                        } else {
                            [23, 36, 50]
                        }
                    }
                    Shade::Shaded => colors
                        .get(triangle)
                        .copied()
                        .unwrap_or([95, 162, 210])
                        .map(|c| (f64::from(c) * s) as u8),
                };
                rgb[3 * k..3 * k + 3].copy_from_slice(&color);
            }
        }
    }
    ensure!(depth.iter().any(|z| z.is_finite()), "Empty projection");
    let mut bytes = vec![];
    {
        let mut encoder = png::Encoder::new(&mut bytes, size as u32, size as u32);
        encoder.set_color(png::ColorType::Rgb);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header()?;
        writer.write_image_data(&rgb)?;
        writer.finish()?;
    }
    Ok(bytes)
}

request!(FaceProbe{source:Source,target:BodyRef,face:i32,near_mm:Option<P3>,pull:Option<P3>});
pub(super) fn model_point(a: &Obj, p: P3) -> Result<Obj> {
    check::coord(p)?;
    a.obj("TransientGeometry")?
        .make("CreatePoint", p.map(|n| (n / 10.).into()).to_vec())
}
// A trimmed spherical face can return the longitude of the end of
// its UV interval even when GetClosestPointTo returns the exact point.
// Sphere curvature is constant. Recover only the coordinates and frame
// from the carrier, retaining the material side from the face evaluator.
fn sphere_frame(center: P3, radius: f64, at: P3, face_p: P3, face_n: P3) -> Result<P3> {
    ensure!(radius.is_finite() && radius > 1e-7, "Degenerate sphere");
    for p in [at, face_p] {
        ensure!(
            (distance(p, center) - radius).abs() < 1e-6,
            "Point off spherical carrier"
        )
    }
    let orientation = dot(unit(sub(face_p, center))?, unit(face_n)?);
    ensure!(
        orientation.abs() > 1. - 1e-8,
        "Inconsistent spherical face normal"
    );
    Ok(mul(unit(sub(at, center))?, orientation.signum()))
}
#[test]
fn spherical_frame_preserves_both_material_sides() {
    let center = [1., 2., 3.];
    for s in [-1., 1.] {
        let n = sphere_frame(center, 2., [1., 4., 3.], [3., 2., 3.], [s, 0., 0.]).unwrap();
        assert_eq!(n, [0., s, 0.])
    }
    for (p, n) in [([1., 4.01, 3.], [1., 0., 0.]), ([1., 4., 3.], [0., 1., 0.])] {
        assert!(sphere_frame(center, 2., p, [3., 2., 3.], n).is_err())
    }
}
pub fn probe_face(p: FaceProbe) -> Result<Value> {
    p.target.validate()?;
    check::index(p.face)?;
    let pull = unit(p.pull.unwrap_or([0., 0., 1.]))?;
    p.source.read(|a,_,c|{
  let face=p.target.get(c)?.obj("Faces")?.item(p.face)?;
  let point=match p.near_mm{
    None=>face.obj("PointOnFace")?,
    Some(q)=>face.make("GetClosestPointTo",vec![model_point(a,q)?.as_arg()])?
  };
  let at=xyz(&point)?;
  let mut g=face.obj("Evaluator")?.probe_surface(mul(at,0.1))?;
  let face_point=mul(g.point_cm,10.);
  let original=distance(at,face_point);
  let mut space="face";
  if original>=1e-6 && face.int("SurfaceType")?==5896{
      let sphere=face.obj("Geometry")?;
      let n=sphere_frame(xyz(&sphere.obj("CenterPoint")?)?,sphere.number("Radius")?*10.,at,face_point,g.normal)?;
      let raw=sphere.obj("Evaluator")?.probe_surface(mul(at,0.1))?;
      ensure!(distance(at,mul(raw.point_cm,10.))<1e-6 && dot(n,unit(raw.normal)?).abs()>1.-1e-8
        && dot(n,unit(raw.tangent)?).abs()<1e-6,"Spherical carrier evaluation disagrees with closest point");
      g.point_cm=raw.point_cm;
      g.normal=n;
      g.tangent=raw.tangent;
      g.uv=raw.uv;
      space="spherical_carrier";
  }
  let error=distance(at,mul(g.point_cm,10.));
  ensure!(error<1e-4,"Surface parameter solution differs from input by {error} mm");
  let n=unit(g.normal)?;
  let k=g.k_cm.map(|v|v*0.1);
  Ok(json!({"point_mm":at,"distance_mm":p.near_mm.map(|q|distance(at,q)),"type":inspect::surface(face.int("SurfaceType")?),
    "uv":g.uv,"parameter_space":space,"face_reconstruction_error_mm":original,"reconstruction_error_mm":error,"normal":n,"draft_deg":dot(n,pull).clamp(-1.,1.).asin().to_degrees(),
    "principal_curvature_per_mm":k,"principal_radius_mm":k.map(|v|if v.abs()>1e-12{Some(1./v.abs())}else{None}),
    "max_tangent":g.tangent,"gaussian_per_mm2":k[0]*k[1],"mean_per_mm":(k[0]+k[1])/2.}))
 })
}
