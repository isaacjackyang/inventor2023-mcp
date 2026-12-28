//! Reverse a checked family of constant-section solids into ordinary
//! Inventor features. Both input paths use the same boundary checks.
use super::*;
use cage::{add, cross, mul};
use select::{distance, dot, sub, unit};
use serde::Serialize;
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};
mod facets;
pub(super) mod infer;
mod machined;
pub(super) mod outline;
mod polyhedron;
mod radial;
mod recipe;
mod rounded;
pub use polyhedron::{PlanarSolid, planar_solid_plan};
choices!(RecoveryMode {
    Auto,
    Features,
    Turned,
    Hybrid,
    Rounded,
    Planar,
    Machined
});
mod step;
mod transverse;
mod turned;
const EPS: f64 = 1e-5;

request!(
    #[derive(Serialize)]
    ResizeBore {
        /// Recovered hole name in the unedited plan.
        feature: String,
        /// Both values are in the unscaled input, in mm.
        expected_diameter_mm: f64,
        diameter_mm: f64
    }
);
request!(ResizeStage{
    /// ID returned in bore_stages, ordered by increasing local Z within one axial bore.
    stage:String,
    /// Unscaled diameter and [low, high] local Z positions of this stage in the unmodified source.
    expected_diameter_mm:f64,
    expected_span_mm:P2,
    /// Optional diameter of a shoulder, internal groove or countersink mouth. For throats use bores. Internal tapers follow the adjacent cylinders.
    diameter_mm:Option<f64>,
    /// Optional new Z position of the shared shoulder between this cylinder and the next, before scaling.
    high_mm:Option<f64>
});
request!(
    #[derive(Serialize)]
    ResizeFlat {
        /// MachinedFlatNNN from model.flats.
        feature: String,
        /// Signed plane offsets along the returned outward normal, relative to center_mm, before scaling.
        expected_offset_mm: f64,
        offset_mm: f64
    }
);
#[derive(serde::Deserialize, rmcp::schemars::JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum RoundEdit {
    Flat {
        expected_offset_mm: f64,
        offset_mm: f64,
    },
    Slot {
        expected_width_mm: f64,
        expected_depth_mm: f64,
        width_mm: f64,
        depth_mm: f64,
    },
}
request!(Reconstruct{
    /// Use path for an absolute STEP, STP or IPT path. Use document_id for an active part. STEP supports a single part, in its own coordinates.
    source:Source,body:i32,
    /// auto tries extrusions and holes, then full revolutions or exact planar B-rep. features requires editable features. turned accepts a full revolution, optionally with centered, eccentric or oblique transverse through holes on separate axial intervals. planar uses base features. hybrid builds a planar core plus exact circular flanks and finite multi-axis holes. Use mode hybrid to edit HybridBoreNNN diameters. rounded recovers a rounded lathe profile with optional longitudinal flat or centered end slot.
    /// Explicit machined mode uses the local PythonOCC installation bundled with FreeCAD 1.1. Supply a metric STEP and set axis and center_mm to the stock axis. Supports intersecting or inclined through bores, turned shoulders and tapers, and multiple planar milling cuts. Review model.bores, model.flats and the residuals before applying.
    mode:Option<RecoveryMode>,
    /// Only in rounded mode. Edit the flat offset from the axis, or end slot width and depth in unscaled mm. Use model.cut from the reviewed source.
    round_cut:Option<RoundEdit>,
    /// Optional additional 1-based solid IDs in the same IPT. Up to 16 solids total. Uses planar mode, with a common frame and scale center.
    additional_bodies:Option<Vec<i32>>,
    /// World direction of the extrusion or turning axis. Inferred when omitted.
    axis:Option<P3>,
    /// Defines the local X axis in the section plane. Inferred from a perpendicular bore when present, otherwise the first suitable world axis.
    x_direction:Option<P3>,
    /// Independent positive multipliers in the reported local frame. Full revolutions, turned prism ends and pointed drill tips require equal X and Y factors.
    factors:Option<P3>,
    /// Fixed world-space point for scaling, default world origin.
    center_mm:Option<P3>,
    /// Optional edits to BoreNNN or CrossBoreNNN before scaling. For a shaft or sleeve, model.radial_drills lists CrossBoreNNN in increasing local Z. Preserve countersink entry diameter and included angle. For an internal transition the wide station stays fixed and both diameters follow their adjoining cylinders.
    bores:Option<Vec<ResizeBore>>,
    /// Change specific bore stages and shoulder positions before scaling. Use the stage IDs and expected values of the source plan.
    bore_stages:Option<Vec<ResizeStage>>,
    /// In turned mode only, change the diameters of the named cylindrical sections returned by model.diameters. Adjacent tapers keep their axial stations.
    turn_diameters:Option<Vec<ResizeBore>>,
    /// Only for mode machined. Resize named side flats. For its MachinedBoreNNN through holes use bores. Its factors must be uniform.
    machined_flats:Option<Vec<ResizeFlat>>
});
request!(ReconstructApply {
    review: Reconstruct,
    fingerprint: String
});

#[derive(Clone, Copy, Debug)]
enum Edge {
    Line(P3, P3),
    Arc {
        start: P3,
        mid: P3,
        end: P3,
        center: P3,
        r: f64,
        axis: P3,
        sweep: f64,
    },
}
#[derive(Clone, Debug)]
enum Boundary3 {
    Polygon(Vec<P3>),
    Circle(P3, f64),
    Mixed(Vec<Edge>),
}
#[derive(Debug)]
struct Plane {
    n: P3,
    loops: Vec<Boundary3>,
}
#[derive(Debug, Clone, Copy)]
struct Wall {
    a: P3,
    b: P3,
    r: f64,
    end_r: f64,
    inward: bool,
    sweep: f64,
    moment: P3,
}
#[derive(Default, Debug)]
struct Body {
    planes: Vec<Plane>,
    walls: Vec<Wall>,
    bands: Vec<Wall>,
    volume: Option<f64>,
}
fn parallel(a: P3, b: P3) -> bool {
    select::norm(cross(a, b)) < 1e-7
}
fn close(a: P3, b: P3) -> bool {
    distance(a, b) < EPS
}
fn boundary(edges: Vec<Edge>, normal: P3) -> Result<Boundary3> {
    ensure!(
        (1..=256).contains(&edges.len()),
        "Unsupported face loop size"
    );
    let mut rest = edges;
    let first = rest.remove(0);
    let (a, mut next) = first.ends();
    let mut chain = vec![first];
    while !rest.is_empty() {
        ensure!(!close(next, a), "Prematurely closed loop");
        let i = rest
            .iter()
            .position(|e| {
                let (p, q) = e.ends();
                close(p, next) || close(q, next)
            })
            .context("Open face loop")?;
        let mut edge = rest.swap_remove(i);
        if !close(edge.ends().0, next) {
            edge.reverse()
        }
        next = edge.ends().1;
        chain.push(edge);
    }
    ensure!(close(next, a), "Open face loop");
    for edge in &chain {
        let (start, end) = edge.ends();
        ensure!(
            [start, end]
                .iter()
                .all(|p| dot(sub(*p, a), normal).abs() < EPS),
            "Nonplanar loop"
        );
        if let Edge::Arc { center, axis, .. } = *edge {
            ensure!(
                parallel(normal, axis) && dot(sub(center, a), normal).abs() < EPS,
                "Nonplanar arc"
            );
        }
    }
    if chain.iter().all(|e| matches!(e, Edge::Line(..))) {
        ensure!(chain.len() >= 3, "Incomplete polygon");
        return Ok(Boundary3::Polygon(
            chain.iter().map(|e| e.ends().0).collect(),
        ));
    }
    if let Edge::Arc{center,r,..}=first
        && chain.iter().all(|e|matches!(e,Edge::Arc{center:c,r:radius,..} if close(center,*c)&&(r-radius).abs()<EPS)){
        let mut total=0.;
        let mut moment=[0.;3];
        for e in &chain{
            if let Edge::Arc{sweep,mid,..}=*e{
                total+=sweep;
                moment=add(moment,mul(unit(sub(mid,center))?,2.*(sweep/2.).sin()));
            }
        }
        ensure!((total-TAU).abs()<1e-6 && select::norm(moment)<1e-6,"Incomplete circular boundary");
        return Ok(Boundary3::Circle(center,r))
    }
    Ok(Boundary3::Mixed(chain))
}
#[derive(Debug)]
struct UnsupportedEdge;
impl std::fmt::Display for UnsupportedEdge {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Unsupported edge type")
    }
}
impl std::error::Error for UnsupportedEdge {}
impl Edge {
    fn ends(&self) -> (P3, P3) {
        match *self {
            Self::Line(p, q)
            | Self::Arc {
                start: p, end: q, ..
            } => (p, q),
        }
    }
    fn reverse(&mut self) {
        match self {
            Self::Line(p, q)
            | Self::Arc {
                start: p, end: q, ..
            } => std::mem::swap(p, q),
        }
    }
}
impl Body {
    fn plane(&mut self, n: P3, loops: Vec<Vec<Edge>>) -> Result<()> {
        ensure!(!loops.is_empty(), "Empty planar face");
        let n = unit(n)?;
        let loops = loops
            .into_iter()
            .map(|e| boundary(e, n))
            .collect::<Result<Vec<_>>>()?;
        self.planes.push(Plane { n, loops });
        Ok(())
    }
    fn wall(
        &mut self,
        base: P3,
        axis: P3,
        r: f64,
        slope: f64,
        inward: bool,
        edges: Vec<Edge>,
    ) -> Result<()> {
        let axis = unit(axis)?;
        ensure!(
            slope.is_finite() && (slope == 0. || slope.abs() > 1e-8),
            "Invalid wall taper"
        );
        if slope == 0. {
            positive(2. * r)?
        }
        let radius = |c| r + dot(sub(c, base), axis) * slope;
        let mut ends: Vec<(P3, f64, P3)> = vec![];
        let mut pole_seen = false;
        for e in edges {
            match e {
                Edge::Arc {
                    center,
                    r: rad,
                    axis: n,
                    sweep,
                    mid,
                    ..
                } => {
                    ensure!(
                        parallel(axis, n)
                            && rad > EPS
                            && (radius(center) - rad).abs() < EPS
                            && select::norm(cross(sub(center, base), axis)) < EPS,
                        "Wall boundary mismatch"
                    );
                    let moment = mul(unit(sub(mid, center))?, 2. * (sweep / 2.).sin());
                    if let Some(end) = ends.iter_mut().find(|(c, _, _)| close(*c, center)) {
                        end.1 += sweep;
                        end.2 = add(end.2, moment);
                    } else {
                        ends.push((center, sweep, moment))
                    }
                }
                Edge::Line(p, q) => {
                    pole_seen |= slope != 0.
                        && [p, q]
                            .iter()
                            .any(|&pt| close(pt, sub(base, mul(axis, r / slope))));
                    ensure!(
                        (dot(sub(p, q), axis)).abs() > EPS
                            && [p, q, mul(add(p, q), 0.5)]
                                .iter()
                                .all(
                                    |&pt| (select::norm(cross(sub(pt, base), axis)) - radius(pt))
                                        .abs()
                                        < EPS
                                ),
                        "Invalid wall seam"
                    );
                }
            }
        }
        if slope == 0. && ends.len() > 2 {
            self.bands.extend(
                polyhedron::hybrid::trim::split(ends, r, inward)
                    .context("Cylinder requires two matching rims")?,
            );
            return Ok(());
        }
        // An apex has no circular edge. STEP must witness it on a generator.
        // Native closed shells can omit seams, but must also match measured volume.
        let pointed = slope != 0.
            && ends.len() == 1
            && (pole_seen
                || (self.volume.is_some()
                    && (ends[0].1 - TAU).abs() < 1e-6
                    && select::norm(ends[0].2) < 1e-6));
        if pointed {
            ends.push((sub(base, mul(axis, r / slope)), ends[0].1, ends[0].2));
        }
        ensure!(
            ends.len() == 2
                && (ends[0].1 - ends[1].1).abs() < 1e-6
                && distance(ends[0].2, ends[1].2) < 1e-6
                && !close(ends[0].0, ends[1].0),
            "Cylinder requires two matching rims"
        );
        let (mut a, mut b) = (ends[0].0, ends[1].0);
        if radius(a) > radius(b) {
            std::mem::swap(&mut a, &mut b)
        }
        let (r, end_r) = (if pointed { 0. } else { radius(a) }, radius(b));
        ensure!(slope == 0. || end_r - r > EPS, "Degenerate tapered wall");
        if let Some(w) = self.walls.iter_mut().find(|w| {
            w.inward == inward
                && (w.end_r - end_r).abs() < EPS
                && (w.r - r).abs() < EPS
                && ((close(w.a, a) && close(w.b, b)) || (close(w.a, b) && close(w.b, a)))
        }) {
            w.sweep += ends[0].1;
            w.moment = add(w.moment, ends[0].2);
        } else {
            self.walls.push(Wall {
                a,
                b,
                r,
                inward,
                end_r,
                sweep: ends[0].1,
                moment: ends[0].2,
            });
        }
        Ok(())
    }
    fn native(b: &Obj) -> Result<Self> {
        Self::native_filtered(b, None)
    }
    fn native_filtered(b: &Obj, mut skip: Option<(P3, &mut radial::Rims)>) -> Result<Self> {
        ensure!(
            b.flag("IsSolid")? && b.obj("FaceShells")?.int("Count")? == 1,
            "Select a solid with one closed shell"
        );
        let mut body = Self {
            volume: Some(b.volume_cm3()? * 1000.),
            ..Self::default()
        };
        let faces = b.obj("Faces")?;
        ensure!(
            (2..=1024).contains(&faces.int("Count")?),
            "Unsupported face count"
        );
        for i in 1..=faces.int("Count")? {
            let f = faces.item(i)?;
            if let Some((axis, _)) = &skip
                && f.int("SurfaceType")? == 5891
                && radial::other_wall(&f, *axis)?
            {
                continue;
            }
            let result = || -> Result<(i32, Vec<Vec<Edge>>)> {
                let ty = f.int("SurfaceType")?;
                ensure!(matches!(ty, 5890 | 5891 | 5893), "Unsupported surface type");
                let sets = f.obj("EdgeLoops")?;
                let mut loops = vec![];
                ensure!(
                    (1..=256).contains(&sets.int("Count")?),
                    "Unsupported loop count"
                );
                for j in 1..=sets.int("Count")? {
                    let coll = sets.item(j)?.obj("Edges")?;
                    ensure!(
                        (1..=256).contains(&coll.int("Count")?),
                        "Unsupported edge count"
                    );
                    let mut edges = vec![];
                    for k in 1..=coll.int("Count")? {
                        let e = coll.item(k)?;
                        edges.push(match e.int("GeometryType")? {
                            5122 | 5123 => Edge::Line(
                                xyz(&e.obj("StartVertex")?.obj("Point")?)?,
                                xyz(&e.obj("StopVertex")?.obj("Point")?)?,
                            ),
                            5124 | 5125 => {
                                let g = e.obj("Geometry")?;
                                let r = g.number("Radius")? * 10.;
                                let ev = e.obj("Evaluator")?;
                                let [lo, hi] = ev.out_numbers::<2>("GetParamExtents")?;
                                let points = ev.edge_samples(2)?;
                                Edge::Arc {
                                    start: points[0],
                                    mid: points[1],
                                    end: points[2],
                                    center: xyz(&g.obj("Center")?)?,
                                    axis: unit(inspect::vector(&g.obj("Normal")?)?)?,
                                    r,
                                    sweep: ev.length_mm(lo, hi)? / r,
                                }
                            }
                            5128 if skip.is_some() && ty == 5891 => continue,
                            _ => bail!(UnsupportedEdge),
                        });
                    }
                    loops.push(edges);
                }
                Ok((ty, loops))
            };
            let (ty, loops) = result().with_context(|| format!("Read face {i}"))?;
            if ty == 5890 {
                body.plane(select::normal(&f)?, loops)
            } else {
                let g = f.obj("Geometry")?;
                let edges = loops.into_iter().flatten().collect();
                if let Some((_, rims)) = &mut skip {
                    ensure!(ty == 5891, "Expected a drilled cylinder");
                    rims.wall(
                        xyz(&g.obj("BasePoint")?)?,
                        inspect::vector(&g.obj("AxisVector")?)?,
                        g.number("Radius")? * 10.,
                        select::radial_inward(&f)?,
                        edges,
                    )?;
                    continue;
                }
                body.wall(
                    xyz(&g.obj("BasePoint")?)?,
                    inspect::vector(&g.obj("AxisVector")?)?,
                    g.number("Radius")? * 10.,
                    if ty == 5893 {
                        let half = g.number("HalfAngle")?.abs();
                        ensure!(half > 0. && half < PI / 2., "Invalid cone angle");
                        if g.flag("IsExpanding")? {
                            half.tan()
                        } else {
                            -half.tan()
                        }
                    } else {
                        0.
                    },
                    select::radial_inward(&f)?,
                    edges,
                )
            }
            .with_context(|| format!("Face {i}"))?;
        }
        Ok(body)
    }
}

fn recover(bodies: Vec<(i32, Body)>, p: &Reconstruct) -> Result<Value> {
    let mode = p.mode.unwrap_or(RecoveryMode::Auto);
    let editing_stages = p.bore_stages.as_ref().is_some_and(|s| !s.is_empty());
    ensure!(
        !editing_stages
            || (bodies.len() == 1 && matches!(mode, RecoveryMode::Auto | RecoveryMode::Features)),
        "Stage edits require a single feature-based body"
    );
    if bodies.iter().any(|(_, b)| !b.bands.is_empty()) {
        ensure!(
            bodies.len() == 1
                && matches!(mode, RecoveryMode::Auto | RecoveryMode::Hybrid)
                && !editing_stages
                && p.turn_diameters.as_ref().is_none_or(Vec::is_empty),
            "Interrupted cylinders require hybrid mode"
        );
        return polyhedron::hybrid::plan(&bodies[0].1, p);
    }
    if mode == RecoveryMode::Turned {
        ensure!(bodies.len() == 1, "Turned mode accepts a single body");
        return turned::plan(&bodies[0].1, p);
    }
    ensure!(
        p.turn_diameters.as_ref().is_none_or(Vec::is_empty),
        "Select turned mode to edit profile diameters"
    );
    if mode == RecoveryMode::Hybrid {
        ensure!(bodies.len() == 1, "Hybrid mode requires one solid");
        return polyhedron::hybrid::plan(&bodies[0].1, p);
    }
    if mode == RecoveryMode::Planar || bodies.len() > 1 {
        ensure!(
            mode != RecoveryMode::Features,
            "Multi-body reconstruction requires planar mode"
        );
        return polyhedron::plan(&bodies, p);
    }
    let b = &bodies[0].1;
    match infer::recover(b, p) {
        Ok(mut v) => {
            v["method"] = json!("features");
            v["body_count"] = json!(1);
            Ok(v)
        }
        Err(e)
            if mode == RecoveryMode::Auto
                && !editing_stages
                && b.walls.is_empty()
                && p.bores.as_ref().is_none_or(Vec::is_empty) =>
        {
            let mut v = polyhedron::plan(&bodies, p).with_context(|| {
                format!("Feature recognition failed ({e}). Planar reconstruction also failed")
            })?;
            v["fallback_reason"] = json!(e.to_string());
            Ok(v)
        }
        Err(e)
            if !editing_stages
                && !b.walls.is_empty()
                && p.bores.as_ref().is_none_or(Vec::is_empty) =>
        {
            if let Ok(v) = turned::plan(b, p) {
                return Ok(v);
            }
            if mode == RecoveryMode::Auto
                && let Ok(mut v) = polyhedron::hybrid::plan(b, p)
            {
                v["fallback_reason"] = json!(e.to_string());
                return Ok(v);
            }
            Err(e)
        }
        Err(e) => Err(e),
    }
}
fn read_plan(p: &Reconstruct) -> Result<Value> {
    ensure!(
        p.mode == Some(RecoveryMode::Machined) || p.machined_flats.is_none(),
        "Select machined mode to edit machined_flats"
    );
    let mut ids = vec![p.body];
    if let Some(extra) = &p.additional_bodies {
        ensure!(extra.len() < 16, "Select up to 16 bodies");
        ids.extend_from_slice(extra);
    }
    let mut seen = HashSet::new();
    for &id in &ids {
        check::index(id)?;
        ensure!(seen.insert(id), "Duplicate body index {id}");
    }
    ensure!(
        p.round_cut.is_none() || p.mode == Some(RecoveryMode::Rounded),
        "Select rounded mode to edit flat or slot"
    );
    if p.mode == Some(RecoveryMode::Rounded) {
        ensure!(ids.len() == 1, "Rounded mode accepts a single body")
    }
    if let Some(file) = p.source.path.as_ref().filter(|v| {
        v.to_ascii_lowercase().ends_with(".step") || v.to_ascii_lowercase().ends_with(".stp")
    }) {
        ensure!(
            p.source.document_id.is_none()
                && p.source.geometry_version.is_none()
                && p.body == 1
                && ids.len() == 1,
            "Use a single STEP solid, body 1 and path only"
        );
        let path = local(file, &["step", "stp"])?;
        let (mut v, sha) = step::read(&path, p)?;
        v["input"] = json!({"kind":"step","path":path,"sha256":sha});
        Ok(v)
    } else {
        ensure!(
            p.mode != Some(RecoveryMode::Machined),
            "Machined mode requires a single local STEP file"
        );
        p.source.read(|_,_,c|{
            let coll=c.obj("SurfaceBodies")?;
            let mut bodies=vec![];
            for &id in &ids{
                let b=coll.item(id)?;
                let rounded_plan=||->Result<Value>{
                    let mut v=rounded::native(&b,p)?;
                    v["input"]=json!({"kind":"inventor","document_id":p.source.document_id,"path":p.source.path,"body":p.body,"bodies":ids});
                    Ok(v)
                };
                if p.mode==Some(RecoveryMode::Rounded){return rounded_plan()}
                let native=Body::native(&b);
                if native.is_err() && ids.len()==1 && p.mode.unwrap_or(RecoveryMode::Auto)==RecoveryMode::Auto &&
                    rounded::has_torus(&b)? && let Ok(v)=rounded_plan(){return Ok(v)}
                if let Err(e)=&native && e.is::<UnsupportedEdge>() && ids.len()==1 &&
                    matches!(p.mode,None|Some(RecoveryMode::Auto|RecoveryMode::Hybrid)){
                    match polyhedron::hybrid::inclined::native(&b,p){
                        Ok(mut v)=>{
                            v["input"]=json!({"kind":"inventor","document_id":p.source.document_id,"path":p.source.path,"body":p.body,"bodies":ids});
                            return Ok(v)
                        }
                        Err(reason) if p.mode==Some(RecoveryMode::Hybrid)=>return Err(reason),
                        Err(_)=>()
                    }
                }
                match native {
                    Ok(body)=>bodies.push((id,body)),
                    Err(e) if ids.len()==1 && !matches!(p.mode,Some(RecoveryMode::Planar|RecoveryMode::Hybrid))
                        && e.is::<UnsupportedEdge>() => {
                        let mut v=match radial::read(&b){
                            Ok(input)=>input.plan(p)?,
                            Err(_) if !matches!(p.mode,Some(RecoveryMode::Turned))=>facets::plan(&b,p,e).with_context(||format!("Read body {id}"))?,
                            Err(reason)=>return Err(e.context(format!("Not a radial hole ({reason})"))),
                        };
                        v["input"]=json!({"kind":"inventor","document_id":p.source.document_id,"path":p.source.path,"body":p.body,"bodies":ids});
                        return Ok(v)
                    }
                    Err(e)=>return Err(e.context(format!("Read body {id}"))),
                }
            }
            let mut v=recover(bodies,p)?;
            v["input"]=json!({"kind":"inventor","document_id":p.source.document_id,"path":p.source.path,"body":p.body,"bodies":ids});
            Ok(v)
        })
    }
}
pub fn reconstruct_plan(p: Reconstruct) -> Result<Value> {
    let mut data = read_plan(&p)?;
    data["fingerprint"] = json!(references::hash(&serde_json::to_vec(&data)?));
    Ok(data)
}
pub fn reconstruct_part(a: &Obj, p: ReconstructApply) -> Result<Value> {
    let report = reconstruct_plan(p.review)?;
    ensure!(
        report["fingerprint"] == p.fingerprint,
        "Stale reconstruction. Review again"
    );
    recipe::build(a, report)
}
