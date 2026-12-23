use super::*;
use taper::Profile;

request!(ThreadRuns {
    source:AssemblySource,
    occurrence:OccPath,
    body:i32,
    /// Number of body faces to skip. Returns up to 50.
    offset:Option<u32>
});

pub(super) struct Placement {
    rotation: [P3; 3],
    origin: P3,
}
impl Placement {
    pub(super) fn read(c: &Obj, path: &OccPath) -> Result<Self> {
        let m = path.resolve(c)?.obj("Transformation")?;
        Ok(Self {
            origin: xyz(&m.obj("Translation")?)?,
            rotation: iam::rotation(&m)?,
        })
    }
    fn vector(&self, v: P3) -> P3 {
        self.rotation.map(|row| dot(row, v))
    }
    fn point(&self, p: P3) -> P3 {
        add(self.origin, self.vector(p))
    }
}
#[derive(Clone, Serialize, Debug)]
pub(super) struct Spec {
    pub(super) standard: String,
    pub(super) designation: String,
    pub(super) right_handed: bool,
    pub(super) pitch_mm: f64,
    pub(super) internal: bool,
    pub(super) tapered: bool,
    pub(super) class: Option<String>,
}
#[derive(Serialize)]
pub(super) struct Mark {
    pub(super) spec: Spec,
    pub(super) start_mm: P3,
    pub(super) end_mm: P3,
    direction: P3,
    length_mm: f64,
    full_depth: bool,
    base_index: i32,
    thread_index: i32,
    offset_mm: f64,
    remaining_mm: f64,
}
fn project(pt: P3, origin: P3, axis: P3) -> Option<f64> {
    let v = sub(pt, origin);
    (select::norm(cross(v, axis)) <= EPS).then(|| dot(v, axis))
}
fn mark_geometry(w: &Wall, start: P3, delta: P3, full: bool) -> Result<Option<(f64, f64)>> {
    let dir = unit(delta)?;
    let [a, b] = w.ends_mm;
    let Some(s) = project(a, start, dir) else {
        return Ok(None);
    };
    let Some(t) = project(b, start, dir) else {
        return Ok(None);
    };
    let off = -s.min(t);
    let left = s.max(t) - select::norm(delta);
    ensure!(
        off >= -EPS && left >= -EPS && (!full || (off.abs() <= EPS && left.abs() <= EPS)),
        "Native thread interval falls outside its face or full depth is inconsistent"
    );
    Ok(Some((off.max(0.), left.max(0.))))
}
pub(super) fn marks(f: &Obj, w: &Wall, m: &Placement) -> Result<Vec<Mark>> {
    let Some(list) = f
        .optional("ThreadInfos")
        .context("Face thread information unavailable")?
    else {
        // Inventor and Apprentice return Nothing for an unmarked wall.
        return Ok(Vec::new());
    };
    let n = list.int("Count")?;
    ensure!((0..=64).contains(&n), "Invalid native thread count");
    let mut result = vec![];
    for index in 1..=n {
        let info = list.item(index)?;
        let internal = info.flag("Internal")?;
        let pitch = info.number("Pitch")? * if info.flag("Metric")? { 1. } else { 25.4 };
        positive(pitch)?;
        let tapered = match info.int("Type")? {
            83920128 | 83920384 => false,
            83920640 => true,
            other => bail!("Unsupported native thread info type {other}"),
        };
        ensure!(
            internal == w.inward && tapered == w.included_deg.is_some(),
            "Thread side or surface differs from native definition"
        );
        let spec = Spec {
            standard: info.text("ThreadTypeIdentifier")?,
            designation: info.text("ThreadDesignation")?,
            class: if tapered {
                None
            } else {
                Some(info.text("Class")?)
            },
            internal,
            right_handed: info.flag("RightHanded")?,
            pitch_mm: pitch,
            tapered,
        };
        let bases = info.obj("ThreadBasePoints")?;
        let total = bases.int("Count")?;
        ensure!(
            (1..=4096).contains(&total),
            "Unexpected native thread origins"
        );
        // FaceProxy reports the origin and length vector in the part's
        // local frame even for an IAM thread. B-rep edges are in root mm.
        let delta = mul(
            m.vector(inspect::vector(&info.obj("ThreadDirection")?)?),
            10.,
        );
        let direction = unit(delta)?;
        let full = info.flag("FullThreadDepth")?;
        let initial = result.len();
        for i in 1..=total {
            let start = m.point(xyz(&bases.item(i)?)?);
            if let Some((offset_mm, remaining_mm)) = mark_geometry(w, start, delta, full)? {
                result.push(Mark {
                    spec: spec.clone(),
                    start_mm: start,
                    end_mm: add(start, delta),
                    direction,
                    length_mm: select::norm(delta),
                    full_depth: full,
                    base_index: i,
                    thread_index: index,
                    offset_mm,
                    remaining_mm,
                });
            }
        }
        ensure!(
            result.len() == initial + 1,
            "Missing or ambiguous origin for native thread {index}"
        );
    }
    Ok(result)
}

// Use geometry, not thread vector sign, to identify the NPT gauge end.
// Full-depth thread direction can be reversed relative to the small end.
fn compare_taper(w: &Wall, spec: &Spec) -> Result<Value> {
    let profile = Profile::read(&spec.standard, &spec.designation, spec.internal)?;
    let start = usize::from((w.diameters_mm[0] > w.diameters_mm[1]) != spec.internal);
    let actual = [w.diameters_mm[start], w.diameters_mm[1 - start]];
    let predicted = [profile.diameter(0.)?, profile.diameter(w.length_mm)?];
    let residual = [actual[0] - predicted[0], actual[1] - predicted[1]];
    let measured = (actual[1] - actual[0]) / w.length_mm;
    let gauge = actual[0] + measured * profile.gauge_distance_mm;
    let included = w.included_deg.context("Expected a cone")?;
    Ok(
        json!({"profile":profile,"origin_mm":w.ends_mm[start],"end_mm":w.ends_mm[1-start],
        "face_diameters_mm":actual,"nominal_pitch_diameters_mm":predicted,"face_minus_nominal_mm":residual,
        "face_diameter_at_gauge_mm":gauge,"gauge_on_face":profile.gauge_distance_mm<=w.length_mm+EPS,
        "included_error_deg":included-profile.included_deg,"pitch_error_mm":spec.pitch_mm-profile.pitch_mm,
        "scope":"Reference at the physical wall end. Model diameters may represent crest, root or a nominal cone."}),
    )
}
pub fn thread_runs(p: ThreadRuns) -> Result<Value> {
    p.source.read(|c|{
        let version=c.text("ModelGeometryVersion")?;
        let placement=Placement::read(c,&p.occurrence)?;
        let list=face::faces(c,&p.occurrence,p.body)?;
        let mut report=inspect::page(&list,p.offset,|f|{
            let surface=f.int("SurfaceType")?;
            let mut row=json!({"surface":inspect::surface(surface)});
            if !matches!(surface,5891|5893){return Ok(row)}
            let wall=Wall::read(f)?;
            row["wall"]=json!(wall);
            let marks=match marks(f,&wall,&placement){
                Ok(m)=>m,
                Err(e)=>{row["thread_error"]=json!(format!("{e:#}"));return Ok(row)}
            };
            let origin=wall.ends_mm[0];
            let axis=unit(sub(wall.ends_mm[1],origin))?;
            let limits=[0.,wall.length_mm];
            let spans=union(marks.iter().map(|m|ordered(m.start_mm,m.end_mm,origin,axis)).collect());
            let bare=gaps(limits,&spans);
            row["runs"]=json!(marks);
            row["threaded_mm"]=json!(length(&spans));
            row["unthreaded_mm"]=json!(length(&bare));
            row["unthreaded_intervals_mm"]=json!(bare);
            row["unthreaded_endpoints_mm"]=json!(endpoints(&bare,origin,axis));
            if let Some(run)=marks.first().filter(|m|m.spec.tapered){
                match compare_taper(&wall,&run.spec){
                    Ok(v)=>row["taper_comparison"]=v,
                    Err(e)=>row["catalog_error"]=json!(format!("{e:#}"))
                }
            }
            Ok(row)
        })?;
        ensure!(c.text("ModelGeometryVersion")?==version,"Assembly changed during thread inspection");
        report["occurrence"]=json!(p.occurrence);
        report["body"]=json!(p.body);
        report["geometry_version"]=json!(version);
        report["scope"]=json!("Native cosmetic runs on complete cylindrical and conical walls. Root IAM mm. Intervals start at wall.ends_mm[0] toward [1]. An empty array means no thread metadata on that face. Errors are not unthreaded regions.");
        Ok(report)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rotated_partial_and_full_depth() -> Result<()> {
        let transform = Placement {
            rotation: [[1., 0., 0.], [0., 0.6, -0.8], [0., 0.8, 0.6]],
            origin: [160., 30., 20.],
        };
        let from = |s| transform.point([0., s, 0.]);
        let v = |s| transform.vector([0., s, 0.]);
        let w = Wall {
            ends_mm: [from(0.), from(12.)],
            diameters_mm: [8., 8.],
            length_mm: 12.,
            inward: false,
            included_deg: None,
        };
        assert_eq!(from(10.), [160., 36., 28.]);
        let (off, left) = mark_geometry(&w, from(10.), v(-8.), false)?.unwrap();
        assert!((off - 2.).abs() < EPS && (left - 2.).abs() < EPS);
        assert!(mark_geometry(&w, from(10.), v(-8.), true).is_err());
        assert!(mark_geometry(&w, from(10.), v(-11.), false).is_err());
        assert!(mark_geometry(&w, from(12.), v(-12.), true)?.is_some());
        assert!(mark_geometry(&w, [0., 0., 0.], v(-12.), true)?.is_none());
        Ok(())
    }
}
