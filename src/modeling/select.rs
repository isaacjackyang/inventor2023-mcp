use super::*;
use std::collections::HashMap;

choices!(SortBy {
    Index,
    Largest,
    Smallest,
    Nearest,
    MaxX,
    MinX,
    MaxY,
    MinY,
    MaxZ,
    MinZ
});
request!(Select{
    source:Source,body:i32,selection:Selection,
    /// Plane, cylinder, circle, arc, line etc., as returned by inventor_geometry.
    geometry:Option<String>,radius_mm:Option<f64>,tolerance_mm:Option<f64>,
    /// Unit direction for a planar face's outward normal.
    normal:Option<P3>,angular_tolerance_deg:Option<f64>,
    min_area_mm2:Option<f64>,max_area_mm2:Option<f64>,
    /// Filter on inward-facing cylindrical walls, including partial bores.
    inward:Option<bool>,
    near_mm:Option<P3>,within_mm:Option<f64>,sort:Option<SortBy>,
    feature:Option<String>,offset:Option<usize>,limit:Option<usize>
});
request!(Related{
    source:Source,body:i32,selection:Selection,index:i32,
    /// Report possible mirrored counterparts across this origin plane.
    mirror_plane:Option<String>,tolerance_mm:Option<f64>
});
request!(Holes{source:Source,body:i32,tolerance_mm:Option<f64>});
fn point(p: &Obj) -> Result<P3> {
    Ok([p.number("X")?, p.number("Y")?, p.number("Z")?])
}
pub(super) fn dot(p: P3, q: P3) -> f64 {
    p.iter().zip(q).map(|(x, y)| x * y).sum()
}
pub(super) fn norm(p: P3) -> f64 {
    dot(p, p).sqrt()
}
pub(super) fn unit(p: P3) -> Result<P3> {
    let n = norm(p);
    ensure!(n > 1e-10 && n.is_finite(), "Invalid direction");
    Ok(p.map(|x| x / n))
}
pub(super) fn sub(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] - b[i])
}
pub(super) fn distance(a: P3, b: P3) -> f64 {
    norm(sub(a, b))
}
fn tol(v: Option<f64>) -> Result<f64> {
    let t = v.unwrap_or(0.001);
    ensure!(t > 0. && t <= 100., "Invalid tolerance");
    Ok(t)
}
pub(super) fn geo(obj: &Obj, kind: Selection) -> Result<&'static str> {
    Ok(if kind == Selection::Faces {
        inspect::surface(obj.int("SurfaceType")?)
    } else {
        match obj.int("GeometryType")? {
            5122 | 5123 => "line",
            5124 => "circle",
            5125 => "arc",
            5126 | 5127 => "ellipse",
            5128 => "bspline",
            _ => "other",
        }
    })
}
pub(super) fn radius(obj: &Obj, g: &str) -> Result<Option<f64>> {
    if matches!(g, "circle" | "arc" | "cylinder" | "sphere") {
        Ok(Some(obj.obj("Geometry")?.number("Radius")? * 10.))
    } else {
        Ok(None)
    }
}
// IsParamReversed describes parameterization and can be true on both
// an external shaft and a bore. Compare the oriented normal to the
// outward radial vector from the analytic axis instead.
pub(super) fn radial_inward(face: &Obj) -> Result<bool> {
    ensure!(
        matches!(face.int("SurfaceType")?, 5891 | 5893),
        "Expected a cylinder or cone"
    );
    let g = face.obj("Geometry")?;
    let p = xyz(&face.obj("PointOnFace")?)?;
    let delta = sub(p, xyz(&g.obj("BasePoint")?)?);
    let axis = unit(inspect::vector(&g.obj("AxisVector")?)?)?;
    let radial = unit(sub(delta, axis.map(|x| x * dot(delta, axis))))?;
    let n = middle::face_normal(face, p)?;
    let sign = dot(radial, n);
    ensure!(sign.abs() > 1e-7, "Ambiguous radial orientation");
    Ok(sign < 0.)
}
pub(super) fn normal(o: &Obj) -> Result<P3> {
    // Some imported planes already expose an oriented Geometry.Normal.
    // Applying IsParamReversed again can flip the material side.
    ensure!(o.int("SurfaceType")? == 5890, "Expected a planar face");
    middle::face_normal(o, xyz(&o.obj("PointOnFace")?)?)
}
pub(super) fn selection_bounds(obj: &Obj) -> Result<[P3; 2]> {
    let b = obj.obj("Evaluator")?.obj("RangeBox")?;
    Ok([xyz(&b.obj("MinPoint")?)?, xyz(&b.obj("MaxPoint")?)?])
}
pub(super) fn owner(o: &Obj) -> Option<String> {
    o.obj("CreatedByFeature").and_then(|f| f.text("Name")).ok()
}
pub fn select(p: Select) -> Result<Value> {
    let t = tol(p.tolerance_mm)?;
    let ang = p.angular_tolerance_deg.unwrap_or(0.1);
    ensure!((0.0..=180.).contains(&ang), "Invalid angular tolerance");
    let dir = p.normal.map(unit).transpose()?;
    let sort = p.sort.unwrap_or(if p.near_mm.is_some() {
        SortBy::Nearest
    } else {
        SortBy::Index
    });
    let n = p.limit.unwrap_or(25);
    ensure!((1..=200).contains(&n), "limit must be 1-200");
    if let Some(r) = p.radius_mm {
        positive(r)?;
    }
    if p.within_mm.is_some() || sort == SortBy::Nearest {
        ensure!(p.near_mm.is_some(), "Supply near_mm");
    }
    if let Some(r) = p.within_mm {
        ensure!(r >= 0., "within_mm cannot be negative");
    }
    if p.selection == Selection::Edges {
        ensure!(
            dir.is_none()
                && p.feature.is_none()
                && p.min_area_mm2.is_none()
                && p.max_area_mm2.is_none()
                && p.inward.is_none()
                && !matches!(sort, SortBy::Largest | SortBy::Smallest),
            "Area, feature, inward and normal filters require faces"
        );
    }
    p.source.read(|app,_,c|{
        let near=p.near_mm.map(|xyz|app.obj("TransientGeometry")?.make("CreatePoint",xyz.into_iter().map(|v|(v/10.).into()).collect())).transpose()?;
        let all=c.obj("SurfaceBodies")?.item(p.body)?.obj(p.selection.group())?;
        let mut rows=vec![];
        for i in 1..=all.int("Count")?{
            let o=all.item(i)?;
            let g=geo(&o,p.selection)?;
            if p.geometry.as_ref().is_some_and(|s|!s.eq_ignore_ascii_case(g)){continue;}
            if let Some(flag)=p.inward && (g!="cylinder"||radial_inward(&o)?!=flag){continue;}
            let rad=radius(&o,g)?;
            if let Some(r)=p.radius_mm && rad.is_none_or(|v|(r-v).abs()>t){continue;}
            let mut row=json!({"index":i,"type":g,"radius_mm":rad});
            if let Some(v)=dir{
                if g!="plane"{continue;}
                let u=normal(&o)?;
                if dot(u,v)+1e-12<ang.to_radians().cos(){continue;}
                row["normal"]=json!(u);
            }
            let mut area=0.;
            if p.selection==Selection::Faces{
                let feature=owner(&o);
                if p.feature.is_some()&&p.feature!=feature{continue;}
                row["feature"]=json!(feature);
                area=o.obj("Evaluator")?.number("Area")?*100.;
                if p.min_area_mm2.is_some_and(|x|area<x)||p.max_area_mm2.is_some_and(|x|area>x){continue;}
                row["area_mm2"]=json!(area);
            }
            let mut dist=0.;
            if let (Some(at),Some(q))=(p.near_mm,near.as_ref()){
                let closest=xyz(&o.make("GetClosestPointTo",vec![q.as_arg()])?)?;
                dist=distance(at,closest);
                if p.within_mm.is_some_and(|r|dist>r+t){continue;}
                row["nearest_mm"]=json!(closest);row["distance_mm"]=json!(dist);
            }
            let b=selection_bounds(&o)?;
            let center:P3=std::array::from_fn(|j|(b[0][j]+b[1][j])/2.);
            row["bounds_center_mm"]=json!(center);
            use SortBy::*;
            let k=match sort{
                Index=>i as f64,Largest=> -area,Smallest=>area,Nearest=>dist,
                MaxX=> -center[0],MaxY=> -center[1],MaxZ=> -center[2],
                MinX=>center[0],MinY=>center[1],MinZ=>center[2],
            };
            rows.push((k,row));
        }
        rows.sort_by(|(x,_),(y,_)|x.total_cmp(y));
        let total=rows.len();let offset=p.offset.unwrap_or(0).min(total);
        let items:Vec<_>=rows.into_iter().skip(offset).take(n).map(|(_,r)|r).collect();
        Ok(json!({"total":total,"body":p.body,"items":items,"next_offset":(offset+n<total).then_some(offset+n)}))
    })
}
pub(super) fn by_key(coll: &Obj) -> Result<HashMap<i32, i32>> {
    let mut out = HashMap::new();
    for i in 1..=coll.int("Count")? {
        out.insert(coll.item(i)?.int("TransientKey")?, i);
    }
    Ok(out)
}
pub(super) fn translate(coll: &Obj, map: &HashMap<i32, i32>) -> Result<Vec<i32>> {
    (1..=coll.int("Count")?)
        .map(|i| {
            map.get(&coll.item(i)?.int("TransientKey")?)
                .copied()
                .context("Object outside the body")
        })
        .collect()
}
pub fn related(p: Related) -> Result<Value> {
    let t = tol(p.tolerance_mm)?;
    p.source.read(|_,_,c|{
        let body=c.obj("SurfaceBodies")?.item(p.body)?;
        let edges=body.obj("Edges")?;let faces=body.obj("Faces")?;
        let fm=by_key(&faces)?;let em=by_key(&edges)?;
        let mut out=json!({"index":p.index,"body":p.body});
        let is_face=p.selection==Selection::Faces;
        let all=if is_face{&faces}else{&edges};
        let obj=all.item(p.index)?;
        let tangents=if is_face{"TangentiallyConnectedFaces"}else{"TangentiallyConnectedEdges"};
        let map=if is_face{&fm}else{&em};
        match obj.obj(tangents).and_then(|v|translate(&v,map)){
            Ok(chain)=>out["tangent_chain"]=json!(chain),
            Err(e)=>out["tangent_unavailable"]=json!(format!("{e:#}")),
        }
        if is_face{
            out["feature"]=json!(owner(&obj));
            let loops=obj.obj("EdgeLoops")?;
            let mut rows=vec![];
            for i in 1..=loops.int("Count")?{
                let item=loops.item(i)?;
                rows.push(json!({"outer":item.flag("IsOuterEdgeLoop")?,"edges":translate(&item.obj("Edges")?,&em)?}));
            }
            out["loops"]=json!(rows);
        }else{out["faces"]=json!(translate(&obj.obj("Faces")?,&fm)?);}
        if let Some(plane)=&p.mirror_plane{
            let axis=match plane.to_ascii_uppercase().as_str(){"XY"=>2,"XZ"=>1,"YZ"=>0,_=>bail!("Select XY, XZ or YZ")};
            let mut b=selection_bounds(&obj)?;
            (b[0][axis],b[1][axis])=(-b[1][axis],-b[0][axis]);
            let ty=geo(&obj,p.selection)?;
            let mut candidates=vec![];
            for j in 1..=all.int("Count")?{
                if j==p.index{continue;}
                let other=all.item(j)?;
                if geo(&other,p.selection)?!=ty{continue;}
                let test=selection_bounds(&other)?;
                if distance(b[0],test[0])<=t&&distance(b[1],test[1])<=t{candidates.push(j);}
            }
            out["mirror_candidates_by_bounds"]=json!(candidates);
        }
        Ok(out)
    })
}
pub fn holes(p: Holes) -> Result<Value> {
    let t = tol(p.tolerance_mm)?;
    p.source.read(|_,_,c|{
        let faces=c.obj("SurfaceBodies")?.item(p.body)?.obj("Faces")?;
        let mut groups:Vec<(f64,Vec<Value>)>=vec![];
        for i in 1..=faces.int("Count")?{
            let f=faces.item(i)?;
            if f.int("SurfaceType")?!=5891||!radial_inward(&f)?{continue;}
            let edges=f.obj("Edges")?;
            let mut circular=false;
            for j in 1..=edges.int("Count")?{
                if edges.item(j)?.int("GeometryType")?==5124{circular=true;break;}
            }
            let cyl=f.obj("Geometry")?;
            let axis=unit(point(&cyl.obj("AxisVector")?)?)?;
            let d=cyl.number("Radius")?*20.;
            let base=xyz(&cyl.obj("BasePoint")?)?;
            let r=json!({"face":i,"axis":axis,"axis_point_mm":base,"full_circle_boundary":circular,"feature":owner(&f)});
            if let Some((_,items))=groups.iter_mut().find(|(dia,_)|(*dia-d).abs()<=t){items.push(r);}else{groups.push((d,vec![r]));}
        }
        let rows:Vec<_>=groups.into_iter().map(|(dia,items)|json!({"diameter_mm":dia,"wall_count":items.len(),"walls":items})).collect();
        Ok(json!({"groups":rows,"basis":"Inward cylindrical faces. Partial walls and stepped holes may give more than one face per hole."}))
    })
}
