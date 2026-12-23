//! Geometry-assisted review for stale or relocated selections. No automatic substitution.
use super::*;
use select::{distance, dot, sub, unit};

#[derive(Serialize, Deserialize, Clone)]
pub(super) struct Signature {
    kind: String,
    geometry_code: i32,
    bounds_mm: [P3; 2],
    center_mm: P3,
    area_mm2: Option<f64>,
    length_mm: Option<f64>,
    radius_mm: Option<f64>,
    direction: Option<P3>,
    adjacent_types: Vec<i32>,
    created_by: Option<String>,
}
pub(super) fn signature(e: &Obj, group: Selection) -> Result<Signature> {
    let face = group == Selection::Faces;
    let kind = select::geo(e, group)?;
    let range_box = select::selection_bounds(e)?;
    let center = std::array::from_fn(|i| (range_box[0][i] + range_box[1][i]) * 0.5);
    let ev = e.obj("Evaluator")?;
    let measure = if face {
        ev.number("Area")? * 100.
    } else {
        let [lo, hi] = ev.out_numbers::<2>("GetParamExtents")?;
        ev.length_mm(lo, hi)?
    };
    ensure!(
        measure.is_finite() && measure > 0. && range_box.iter().flatten().all(|n| n.is_finite()),
        "Invalid extent or measure"
    );
    let direction = match kind {
        "plane" => Some(select::normal(e)?),
        "line" => Some(unit(sub(
            xyz(&e.obj("StopVertex")?.obj("Point")?)?,
            xyz(&e.obj("StartVertex")?.obj("Point")?)?,
        ))?),
        "circle" | "arc" => Some(unit(inspect::vector(&e.obj("Geometry")?.obj("Normal")?)?)?),
        "cylinder" | "cone" | "torus" => Some(unit(inspect::vector(
            &e.obj("Geometry")?.obj("AxisVector")?,
        )?)?),
        _ => None,
    };
    let neighbors = e.obj(if face { "Edges" } else { "Faces" })?;
    let n = neighbors.int("Count")?;
    ensure!((0..=2048).contains(&n), "Too many neighboring entities");
    let mut adjacent_types = vec![];
    for i in 1..=n {
        adjacent_types.push(neighbors.item(i)?.int(if face {
            "GeometryType"
        } else {
            "SurfaceType"
        })?);
    }
    adjacent_types.sort_unstable();
    Ok(Signature {
        kind: kind.into(),
        geometry_code: e.int(if face { "SurfaceType" } else { "GeometryType" })?,
        bounds_mm: range_box,
        center_mm: center,
        area_mm2: face.then_some(measure),
        length_mm: (!face).then_some(measure),
        radius_mm: select::radius(e, kind)?,
        direction,
        adjacent_types,
        created_by: if face { select::owner(e) } else { None },
    })
}
request!(ReferenceCandidates{
    source:Source,reference:String,
    /// Search a specific current body. Candidate indices never cross body boundaries.
    body:i32,
    /// Maximum movement of bounding-box center from stored center, or from near_mm if given.
    max_distance_mm:f64, near_mm:Option<P3>,
    /// Allowed absolute percentage change of area or length, default 5.
    max_change_percent:Option<f64>,
    /// Direction tolerance in degrees, default 1. Plane normals are signed.
    angle_deg:Option<f64>,
    /// Default false. Changed boundary edge or adjacent face types require explicit opt-in.
    allow_topology_change:Option<bool>,
    /// Permit a relocated IPT only when its original absolute path is supplied and the internal document id matches.
    previous_path:Option<String>,
    offset:Option<usize>
});
request!(RebindGeometry {
    search: ReferenceCandidates,
    index: i32,
    /// Candidate fingerprint returned by inventor_reference_candidates. Never uses a score to choose.
    fingerprint: String
});
#[derive(Serialize)]
struct Evidence {
    center_distance_mm: f64,
    change_percent: f64,
    radius_change_mm: Option<f64>,
    direction_change_deg: Option<f64>,
    same_topology: bool,
    same_feature: Option<bool>,
    bounds_change_mm: f64,
}
impl Signature {
    fn compare(&self, c: &Self, p: &ReferenceCandidates) -> Option<Evidence> {
        if self.geometry_code != c.geometry_code || self.kind != c.kind {
            return None;
        }
        let center_distance_mm = distance(c.center_mm, p.near_mm.unwrap_or(self.center_mm));
        if center_distance_mm > p.max_distance_mm {
            return None;
        }
        let before = self.area_mm2.or(self.length_mm)?;
        let after = c.area_mm2.or(c.length_mm)?;
        let change_percent = (after - before) / before * 100.;
        if change_percent.abs() > p.max_change_percent.unwrap_or(5.) {
            return None;
        }
        let same_topology = self.adjacent_types == c.adjacent_types;
        if !same_topology && !p.allow_topology_change.unwrap_or(false) {
            return None;
        }
        let direction_change_deg = match (self.direction, c.direction) {
            (Some(a), Some(b)) => {
                let cosine = dot(a, b).clamp(-1., 1.);
                let angle = if self.kind == "plane" {
                    cosine
                } else {
                    cosine.abs()
                }
                .acos()
                .to_degrees();
                if angle > p.angle_deg.unwrap_or(1.) + 1e-6 {
                    return None;
                }
                Some(angle)
            }
            (None, None) => None,
            _ => return None,
        };
        let radius_change_mm = match (self.radius_mm, c.radius_mm) {
            (Some(a), Some(b)) => {
                if a <= 0. || 100. * (b - a).abs() / a > p.max_change_percent.unwrap_or(5.) {
                    return None;
                }
                Some(b - a)
            }
            (None, None) => None,
            _ => return None,
        };
        let size = |s: &Self| sub(s.bounds_mm[1], s.bounds_mm[0]);
        Some(Evidence {
            center_distance_mm,
            change_percent,
            radius_change_mm,
            direction_change_deg,
            same_topology,
            same_feature: self
                .created_by
                .as_ref()
                .zip(c.created_by.as_ref())
                .map(|(a, b)| a == b),
            bounds_change_mm: distance(size(self), size(c)),
        })
    }
}
impl ReferenceCandidates {
    fn validate(&self) -> Result<()> {
        check::index(self.body)?;
        ensure!(
            (0.0..=1e6).contains(&self.max_distance_mm),
            "Use a nonnegative center tolerance in mm"
        );
        ensure!(
            (0.0..=10000.).contains(&self.max_change_percent.unwrap_or(5.)),
            "Invalid percentage tolerance"
        );
        ensure!(
            (0.0..=180.).contains(&self.angle_deg.unwrap_or(1.)),
            "Invalid direction tolerance"
        );
        if let Some(v) = self.near_mm {
            check::coord(v)?;
        }
        Ok(())
    }
    fn run(&self, choice: Option<(i32, &str)>) -> Result<Value> {
        self.validate()?;
        let r = load(&self.reference)?;
        let old=r.signature.as_ref().context("Reference lacks a geometry signature. Remember it on the original model before editing.")?;
        self.source.read(|_,d,c|{
            let path=d.text("FullFileName")?;
            let moved=!r.path.is_empty()&&!r.path.eq_ignore_ascii_case(&path);
            if moved{
                ensure!(!path.is_empty()&&self.previous_path.as_ref().is_some_and(|v|v.eq_ignore_ascii_case(&r.path)),
                    "Path changed. Supply previous_path to review the relocated model");
            }
            let group=r.verify(d,moved)?;
            let manager=d.obj("ReferenceKeyManager")?;
            let native=r.bind(&manager,group);
            let version=c.text("ModelGeometryVersion")?;
            let entities=c.obj("SurfaceBodies")?.item(self.body)?.obj(group.group())?;
            let count=entities.int("Count")?;
            let mut items=vec![];
            let mut unresolved=vec![];
            let mut failures=0;
            let mut selected=None;
            let seq=if let Some((i,_))=choice{i..=i}else{1..=count};
            for i in seq{
                let obj=entities.item(i)?;
                let ty=obj.int(if group==Selection::Faces{"SurfaceType"}else{"GeometryType"})?;
                if ty!=old.geometry_code{continue;}
                let candidate=match signature(&obj,group){
                    Ok(s)=>s,
                    Err(e)=>{
                        failures+=1;
                        if unresolved.len()<10{unresolved.push(json!({"index":i,"error":format!("{e:#}")}));}
                        continue;
                    }
                };
                let Some(evidence)=old.compare(&candidate,self) else{continue};
                let native_match=native.as_ref().ok().map(|hit|hit.same(&obj)).transpose()?;
                let payload=json!([self.reference,r.internal,path,r.state,version,r.group,self.body,i,candidate,native_match]);
                let fingerprint=hash(&serde_json::to_vec(&payload)?);
                if let Some((_,expected))=choice{
                    ensure!(expected==fingerprint,"Candidate changed. Review the geometry again");
                    let updated=record(d,&manager,&obj,group,Some(candidate))?;
                    let rebound=updated.bind(&manager,group)?;
                    ensure!(rebound.same(&obj)?,"New native key did not return the chosen entity");
                    selected=Some(updated);
                    break;
                }
                let order=(evidence.center_distance_mm,evidence.change_percent.abs(),evidence.bounds_change_mm,i);
                items.push((order,json!({"index":i,"body":self.body,"signature":candidate,
                    "native_match":native_match,"comparison":evidence,"fingerprint":fingerprint})));
            }
            if let Some((index,_))=choice{
                let updated=selected.context("Selected candidate no longer passes the filters")?;
                ensure!(c.text("ModelGeometryVersion")?==version,"Geometry changed during confirmation");
                return Ok(json!({"previous_reference":self.reference,"reference":save(&updated)?,
                    "body":self.body,"index":index,"selection":group.group().to_lowercase(),"model_changed":false}));
            }
            items.sort_by(|a,b|a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
            let n=items.len();
            let start=self.offset.unwrap_or(0).min(n);
            let page:Vec<_>=items.into_iter().skip(start).take(25).map(|(_,row)|row).collect();
            Ok(json!({"reference":self.reference,"original":old,"relocated":moved,"body":self.body,"selection":group.group().to_lowercase(),
              "native_bound":native.is_ok(),"native_error":native.err().map(|e|format!("{e:#}")),
              "total":n,"unreadable_count":failures,"unreadable":unresolved,"items":page,
              "next_offset":(start+25<n).then_some(start+25),"automatic_replacement":false,
              "scope":"Geometric similarity alone cannot prove identity. Review the body, bounds, feature and neighbors before explicitly selecting one."}))
        })
    }
}
pub fn candidates(p: ReferenceCandidates) -> Result<Value> {
    p.run(None)
}
pub fn rebind(p: RebindGeometry) -> Result<Value> {
    check::index(p.index)?;
    ensure!(
        p.search
            .source
            .geometry_version
            .as_ref()
            .is_some_and(|v| !v.is_empty()),
        "Current geometry_version required"
    );
    ensure!(
        p.fingerprint.len() == 64 && p.fingerprint.bytes().all(|b| b.is_ascii_hexdigit()),
        "Invalid fingerprint"
    );
    p.search.run(Some((p.index, &p.fingerprint)))
}
