//! Local tangent setback and collision checks on bounded planar, cylindrical and conical faces.
mod extrema;
mod support;
use super::*;
pub use extrema::*;
pub use support::offset::trace::*;
use support::{Profiles, Support, rolling};
mod rule;
pub use rule::*;
mod blend;
pub use blend::*;
use cage::cross;
use select::{distance, dot, norm, normal, sub, unit};
use std::collections::BTreeMap;
request!(FilletScreen{source:Source,body:i32,edges:Vec<i32>,radius_mm:f64,
    /// Inspect seven rolling-ball positions against all faces of this solid. Default false.
    check_clearance:Option<bool>
});
struct Candidate {
    index: i32,
    angle: f64,
    factor: f64,
    strips: [Support; 2],
}
fn vertices(e: &Obj) -> Result<[P3; 2]> {
    ensure!(e.int("GeometryType")? == 5123, "Requires straight edges");
    Ok([
        xyz(&e.obj("StartVertex")?.obj("Point")?)?,
        xyz(&e.obj("StopVertex")?.obj("Point")?)?,
    ])
}
fn factor(u: P3, v: P3) -> Result<(f64, f64)> {
    let angle = norm(cross(u, v)).atan2(dot(u, v));
    ensure!(
        angle > 1e-6 && angle < std::f64::consts::PI - 1e-6,
        "Tangent or folded-back support"
    );
    Ok((angle.to_degrees(), (angle / 2.).tan()))
}
impl Candidate {
    fn report_arc(&self, row: &mut Value) {
        if let [Support::Round(a), Support::Round(b)] = &self.strips
            && let Some(data) = a.arc_report(b)
        {
            row["arc_support"] = data;
        }
    }
}
fn candidate(
    profiles: &mut Profiles,
    e: &Obj,
    key: i32,
    index: i32,
    radii: P2,
    rolling: &mut rolling::Group,
) -> Result<Option<Candidate>> {
    let faces = e.obj("Faces")?;
    ensure!(faces.int("Count")? == 2, "Need two adjacent faces");
    let a = faces.item(1)?;
    let b = faces.item(2)?;
    rolling.sampled.record(index, &a, &b)?;
    if matches!(e.int("GeometryType")?, 5126..=5128) {
        rolling
            .sampled
            .sample(profiles, e, [&a, &b], index, radii)?;
        return Ok(None);
    }
    if matches!(e.int("GeometryType")?, 5124 | 5125)
        && (matches!(a.int("SurfaceType")?, 5895 | 5896)
            || matches!(b.int("SurfaceType")?, 5895 | 5896))
    {
        rolling.insert(profiles, e, [&a, &b], index, radii)?;
        return Ok(None);
    }
    if e.int("GeometryType")? == 5125 {
        return profiles
            .partial_rims(e, key, [&a, &b], index, radii)
            .map(Some);
    }
    if e.int("GeometryType")? == 5124 {
        return profiles.rims(e, key, &a, &b, index).map(Some);
    }
    ensure!(
        e.int("GeometryType")? == 5123,
        "Select straight edges, circular arcs or full rims"
    );
    let pts = vertices(e)?;
    if rolling.straight_transition(profiles, [&a, &b], index, pts)? {
        return Ok(None);
    }
    if matches!(
        (a.int("SurfaceType")?, b.int("SurfaceType")?),
        (5890, 5891) | (5891, 5890)
    ) {
        rolling.generator(profiles, [&a, &b], index, pts, radii, key)?;
        return Ok(None);
    }
    if a.int("SurfaceType")? != 5890 || b.int("SurfaceType")? != 5890 {
        rolling
            .sampled
            .sample(profiles, e, [&a, &b], index, radii)?;
        return Ok(None);
    }
    let strips = [profiles.strip(&a, key, pts)?, profiles.strip(&b, key, pts)?];
    let (angle, factor) = factor(normal(&a)?, normal(&b)?)?;
    Ok(Some(Candidate {
        index,
        angle,
        factor,
        strips,
    }))
}
fn evaluate(
    candidates: &BTreeMap<i32, Candidate>,
    selected: &BTreeMap<i32, i32>,
    r: f64,
    rolling: rolling::Group,
) -> Value {
    let mut states = vec![];
    let mut minimum = f64::INFINITY;
    let mut conflicts = vec![];
    let rates = candidates
        .iter()
        .map(|(&key, c)| (key, [c.factor; 2]))
        .collect();
    let reports = rolling.reports(candidates, None);
    for (&key, c) in candidates {
        let mut limits = vec![];
        let mut bound = f64::INFINITY;
        for side in &c.strips {
            let (row, max) = side.report(key, candidates, selected, &rates, Some(r), &reports);
            bound = bound.min(max);
            limits.push(row);
        }
        let touches = r >= bound - 1e-7;
        if touches {
            conflicts.push(c.index);
        }
        minimum = minimum.min(bound);
        let mut row = json!({"edge":c.index,"normal_angle_deg":c.angle,"setback_mm":c.factor*r,"local_limit_mm":bound,"reaches_boundary":touches,"supports":limits});
        c.report_arc(&mut row);
        states.push(row);
    }
    for row in reports.rows {
        if let Some(bound) = row["local_limit_mm"].as_f64() {
            minimum = minimum.min(bound);
        }
        if row["reaches_boundary"] == true {
            conflicts.push(row["edge"].as_i64().unwrap() as i32);
        }
        states.push(row);
    }
    conflicts.extend(&reports.sampled.collapsed);
    let complete = states.len() == selected.len() && reports.unchecked.is_empty();
    json!({"analyzed":states,"sampled_edges":reports.sampled.rows,"contact_warnings":reports.sampled.warnings,"contact_uncertain":reports.sampled.uncertain,"contact_collapsed":reports.sampled.collapsed,"tangent_edges":reports.smooth,"unchecked_peer_pairs":reports.unchecked,"zero_limit_peer_checks":reports.blocked,"requested_mm":r,"screen_complete":complete,"conflicting_edges":conflicts,
    "group_limit_mm":complete.then_some(minimum),"known_limit_mm":minimum.is_finite().then_some(minimum),
    "scope":"Sampled edges have no whole-edge limit. Inspect contact_warnings, contact_uncertain and contact_collapsed. ! means the inward offset reaches its circular collapse radius. Parameter samples cannot certify between-station contact or peer clearance. Tangent travel on planar supports, straight plane/cylinder junctions, circular arcs and full rims joining planes, cylinders, cones, spheres and ring tori. Rolling contact uses separate setbacks per side. Mixed sweeps report scale relative to requested radii. Tangent transitions have no independent sharp-edge limit. Check unchecked_peer_pairs. Curved end guides follow their first inward branch. Trimmed sections are estimates. Corners, propagation and remote faces require an editor probe."})
}
pub fn fillet_screen(p: FilletScreen) -> Result<Value> {
    check::index(p.body)?;
    check::indices(&p.edges)?;
    ensure!(p.edges.len() <= 128, "Select at most 128 edges");
    positive(p.radius_mm)?;
    p.source.read(|app, _, c| {
        let body = c.obj("SurfaceBodies")?.item(p.body)?;
        ensure!(body.flag("IsSolid")?, "Requires a solid");
        let edges = body.obj("Edges")?;
        let mut profiles = Profiles::new(app, &body)?;
        let mut selected = BTreeMap::new();
        let mut candidates = BTreeMap::new();
        let mut unresolved = vec![];
        let mut rolling = rolling::Group::default();
        for index in &p.edges {
            let e = edges.item(*index)?;
            let key = e.int("TransientKey")?;
            ensure!(
                selected.insert(key, *index).is_none(),
                "Duplicate edge identity"
            );
            match candidate(
                &mut profiles,
                &e,
                key,
                *index,
                [p.radius_mm; 2],
                &mut rolling,
            ) {
                Ok(None) => {}
                Ok(Some(info)) => {
                    candidates.insert(key, info);
                }
                Err(e) => unresolved.push(json!({"edge":index,"reason":format!("{e:#}")})),
            }
        }
        let clearance=if p.check_clearance.unwrap_or(false){
            let ranges=p.edges.iter().map(|&i|(i,Some([p.radius_mm;2]))).collect();
            Some(support::clearance::scan(&profiles,&body,&ranges,&rolling.sampled.rows)?)
        }else{None};
        let mut result = evaluate(&candidates, &selected, p.radius_mm, rolling);
        if let Some(check)=clearance{ result["clearance"]=check; }
        for row in result["sampled_edges"].as_array().into_iter().flatten(){
            unresolved.push(json!({"edge":row["edge"],"reason":"Sampled contacts only. No whole-edge radius limit."}));
        }
        result["unresolved"] = json!(unresolved);
        Ok(result)
    })
}
#[test]
fn strip_limits() -> Result<()> {
    let x = [1., 0., 0.];
    let (_, k) = factor(x, [0.5, 3f64.sqrt() / 2., 0.])?;
    assert!((k - 1. / 3f64.sqrt()).abs() < 1e-9);
    assert!(factor(x, x).is_err());
    Ok(())
}

request!(FilletProbe{
    document_id:String,geometry_version:String,body:i32,edges:Vec<i32>,
    /// Start at the requested radius and, if needed, search between minimum_mm and radius_mm.
    radius_mm:f64,minimum_mm:f64,resolution_mm:f64,
    /// When the set fails, test the individual edges at the requested radius (up to 12).
    isolate:Option<bool>
});

fn search(
    p: &FilletProbe,
    mut attempt: impl FnMut(&[i32], f64) -> Result<Option<String>>,
) -> Result<Value> {
    check::index(p.body)?;
    check::indices(&p.edges)?;
    ensure!(
        !p.geometry_version.is_empty(),
        "Inspect the current geometry first"
    );
    ensure!(
        p.edges.len() <= if p.isolate.unwrap_or(false) { 12 } else { 128 },
        "Select at most 12 edges with isolation or 128 without"
    );
    positive(p.radius_mm)?;
    positive(p.minimum_mm)?;
    ensure!(
        p.minimum_mm <= p.radius_mm && p.resolution_mm >= 1e-5 && p.resolution_mm <= p.radius_mm,
        "Check minimum, requested radius and resolution"
    );
    let mut trials = vec![];
    let mut run = |edges: &[i32], r: f64| -> Result<bool> {
        let error = attempt(edges, r)?;
        trials.push(json!({"radius_mm":r,"edges":edges,"success":error.is_none(),"error":error}));
        Ok(error.is_none())
    };
    let mut failed = vec![];
    let mut hi = None;
    let mut best = None;
    let mut complete = true;
    let accepted = run(&p.edges, p.radius_mm)?;
    if accepted {
        best = Some(p.radius_mm);
    } else {
        hi = Some(p.radius_mm);
        if p.isolate.unwrap_or(false) && p.edges.len() > 1 {
            for &i in &p.edges {
                if !run(&[i], p.radius_mm)? {
                    failed.push(i);
                }
            }
        } else if p.edges.len() == 1 {
            failed.push(p.edges[0]);
        }
        if p.minimum_mm < p.radius_mm && run(&p.edges, p.minimum_mm)? {
            let (mut low, mut high) = (p.minimum_mm, p.radius_mm);
            for _ in 0..16 {
                if high - low <= p.resolution_mm {
                    break;
                }
                let mid = (low + high) * 0.5;
                if run(&p.edges, mid)? {
                    low = mid;
                } else {
                    high = mid;
                }
            }
            best = Some(low);
            hi = Some(high);
            complete = high - low <= p.resolution_mm;
        } else {
            complete = false;
        }
    }
    Ok(
        json!({"committed":false,"requested_succeeded":accepted,"largest_tested_success_mm":best,
        "failed_bound_mm":hi,"resolution_reached":complete,"individually_failed_edges":failed,
        "interaction_suspected":!accepted&&p.edges.len()>1&&p.isolate.unwrap_or(false)&&failed.is_empty(),
        "trials":trials,"geometry_version":p.geometry_version,
        "scope":"Constant radius, no tangent propagation. Bisection assumes local monotonicity. A failed trial may reflect a kernel or automation error. No global maximum is guaranteed."}),
    )
}
// Both native probes share rollback checks. A failed edit is a measurement,
// while any failure to abort or revalidate stops the entire series.
struct Trials<'a> {
    a: &'a Obj,
    d: Obj,
    c: Obj,
    tm: Obj,
    doc: &'a str,
    version: &'a str,
    body: i32,
    counts: [i32; 3],
    dirty: bool,
    started: std::time::Instant,
    identities: Vec<(&'static str, i32, i32)>,
}
impl<'a> Trials<'a> {
    fn new(a: &'a Obj, doc: &'a str, version: &'a str, body: i32) -> Result<Self> {
        let started = std::time::Instant::now();
        ensure!(!version.is_empty(), "Inspect the current geometry first");
        let d = target(a, doc, &[PART])?;
        let c = d.obj("ComponentDefinition")?;
        let tm = a.obj("TransactionManager")?;
        let dirty = d.flag("Dirty")?;
        let counts = Self::counts(&c)?;
        let out = Self {
            a,
            d,
            c,
            tm,
            doc,
            version,
            body,
            counts,
            dirty,
            started,
            identities: vec![],
        };
        out.check()?;
        ensure!(
            out.ctx().body(body)?.flag("IsSolid")?,
            "Requires a solid body"
        );
        Ok(out)
    }
    fn ctx(&self) -> Ctx<'_> {
        Ctx {
            a: self.a,
            d: &self.d,
            c: &self.c,
        }
    }
    fn counts(c: &Obj) -> Result<[i32; 3]> {
        Ok([
            c.obj("Features")?.int("Count")?,
            c.obj("Parameters")?.int("Count")?,
            c.obj("SurfaceBodies")?.int("Count")?,
        ])
    }
    fn track(&mut self, group: &'static str, ids: &[i32]) -> Result<()> {
        if ids.is_empty() {
            return Ok(());
        }
        let list = self.ctx().body(self.body)?.obj(group)?;
        for &id in ids {
            self.identities
                .push((group, id, list.item(id)?.int("TransientKey")?));
        }
        Ok(())
    }
    fn check(&self) -> Result<()> {
        ensure!(
            id(&active(self.a)?)? == self.doc
                && self.d.flag("IsModifiable")?
                && !self.d.flag("RequiresUpdate")?
                && self.d.flag("Dirty")? == self.dirty
                && self.tm.pending_transaction()?.is_none()
                && self.c.text("ModelGeometryVersion")? == self.version
                && Self::counts(&self.c)? == self.counts,
            "Part no longer matches initial state. Stop and inspect the active document"
        );
        let body = self.ctx().body(self.body)?;
        for group in ["Edges", "Vertices"] {
            let mut list = None;
            for &(kind, id, key) in &self.identities {
                if kind != group {
                    continue;
                }
                if list.is_none() {
                    list = Some(body.obj(group)?);
                }
                let o = list.as_ref().context("Missing collection")?.item(id)?;
                ensure!(
                    o.int("TransientKey")? == key,
                    "{kind} identity changed at {id}. Inspect the part"
                );
            }
        }
        Ok(())
    }
    fn run(&self, edit: impl FnOnce() -> Result<()>) -> Result<Result<()>> {
        self.check()?;
        ensure!(
            self.started.elapsed().as_secs() < 35,
            "Probe time budget reached. Use fewer trials"
        );
        let tx = self.tm.make(
            "StartTransaction",
            vec![self.d.as_arg(), "MCP temporary fillet trial".into()],
        )?;
        let result = edit();
        tx.call("Abort", vec![])
            .context("Temporary fillet rollback failed. Inspect the active document immediately")?;
        self.check()
            .context("Could not verify rollback after fillet probe")?;
        Ok(result)
    }
}

pub fn fillet_probe(a: &Obj, p: FilletProbe) -> Result<Value> {
    check::indices(&p.edges)?;
    let mut trials = Trials::new(a, &p.document_id, &p.geometry_version, p.body)?;
    trials.track("Edges", &p.edges)?;
    let x = trials.ctx();
    search(&p, |ids, radius| {
        let mut configured = false;
        let trial = trials.run(|| {
            let fillets = x.features()?.obj("FilletFeatures")?;
            let selected = x.edges(p.body, ids)?;
            let def = fillets.make("CreateFilletDefinition", vec![])?;
            def.make(
                "AddConstantRadiusEdgeSet",
                vec![selected.as_arg(), (radius / 10.).into()],
            )?;
            configured = true;
            let f = fillets.make(
                "Add",
                vec![
                    def.as_arg(),
                    false.into(),
                    super::rounds::native_smooth_argument(true).into(),
                    false.into(),
                    true.into(),
                    false.into(),
                ],
            )?;
            ensure!(
                bool::try_from(&trials.d.call("Update2", vec![false.into()])?)?,
                "Update failed"
            );
            let status = f.int("HealthStatus")?;
            ensure!(status == 11778, "Unexpected fillet health {status}");
            Ok(())
        })?;
        match trial {
            Err(e) if !configured => Err(e.context("Could not configure the native fillet trial")),
            Err(e) => Ok(Some(format!("{e:#}"))),
            Ok(()) => Ok(None),
        }
    })
}
#[test]
fn bracket_and_isolate() -> Result<()> {
    let mut p = FilletProbe {
        document_id: "sample".into(),
        geometry_version: "A".into(),
        body: 1,
        edges: vec![1, 2, 3],
        radius_mm: 12.,
        minimum_mm: 1.,
        resolution_mm: 0.01,
        isolate: Some(true),
    };
    let result = search(&p, |ids, r| {
        Ok((ids.contains(&2) && r >= 5.).then(|| "failed".into()))
    })?;
    assert_eq!(result["individually_failed_edges"], json!([2]));
    assert!((4.99..5.).contains(&result["largest_tested_success_mm"].as_f64().unwrap()));
    assert!(result["failed_bound_mm"].as_f64().unwrap() >= 5.);
    let group = search(&p, |ids, _| Ok((ids.len() > 1).then(|| "failed".into())))?;
    assert_eq!(group["interaction_suspected"], true);
    assert!(group["largest_tested_success_mm"].is_null());
    let ok = search(&p, |_, _| Ok(None))?;
    assert_eq!(ok["trials"].as_array().unwrap().len(), 1);
    assert!(search(&p, |_, _| bail!("rollback failed")).is_err());
    p.edges.push(1);
    assert!(search(&p, |_, _| Ok(None)).is_err());
    Ok(())
}
