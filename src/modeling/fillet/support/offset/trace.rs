//! Track contact along an edge and across a radius ladder. Native tangent-chain
//! membership and geometric continuation at a vertex are deliberately separate.
use super::*;
use crate::modeling::fillet::support::clearance::Scan;
use solve::Contact;
mod branches;
mod envelope;
pub use branches::*;
pub use envelope::*;

request!(FilletTrace {
    source:Source,body:i32,edge:i32,
    /// 1..8 positive, strictly increasing trial radii in mm.
    radii_mm:Vec<f64>,
    /// Include all native tangent neighbors of the root edge. Default false.
    chain:Option<bool>,
    /// 4..128 equal intervals in the native edge parameter. Default 16.
    intervals:Option<usize>,
    /// Width of refined contact brackets in normalized parameter. Default 0.0001.
    fraction_tolerance:Option<f64>,
});

fn tangent_at(e: &Obj, vertex: P3) -> Result<P3> {
    let eval = e.obj("Evaluator")?;
    let [a, b] = eval.out_numbers::<2>("GetParamExtents")?;
    let da = distance(vertex, eval.curve_value(a, false)?);
    let db = distance(vertex, eval.curve_value(b, false)?);
    ensure!(
        da.min(db) < 1e-5 && da.max(db) > 1e-5,
        "Ambiguous or closed edge end"
    );
    let t = unit(eval.curve_value(if da < db { a } else { b }, true)?)?;
    Ok(if da < db { t } else { mul(t, -1.) })
}
fn turn_angle(a: P3, b: P3) -> f64 {
    norm(cross(a, b)).atan2(-dot(a, b)).to_degrees()
}
fn junctions(e: &Obj, profiles: &Profiles, all: &Obj, chain: &BTreeSet<i32>) -> Result<Vec<Value>> {
    let mut endpoints = vec![];
    for name in ["StartVertex", "StopVertex"] {
        let Some(v) = e.optional(name)? else { continue };
        let pos = xyz(&v.obj("Point")?)?;
        let tangent = tangent_at(e, pos).ok();
        let adjacent = v.obj("Edges")?;
        let this = e.int("TransientKey")?;
        let mut joins = vec![];
        ensure!(
            adjacent.int("Count")? <= 128,
            "Vertex has over 128 incident edges"
        );
        for id in select::translate(&adjacent, &profiles.edge_map)? {
            let other = all.item(id)?;
            if this == other.int("TransientKey")? {
                continue;
            }
            let angle = tangent
                .zip(tangent_at(&other, pos).ok())
                .map(|(a, b)| turn_angle(a, b));
            joins.push(
                json!({"edge":id,"kind":select::geo(&other,Selection::Edges)?,
                "native_chain":chain.contains(&id),"turn_deg":angle,
                "tangent":angle.map(|a|a<=1e-4)}),
            );
        }
        endpoints
            .push(json!({"end":name,"point_mm":pos,"inward_tangent":tangent,"neighbors":joins}));
    }
    Ok(endpoints)
}

#[derive(Clone, Copy)]
struct Node {
    t: f64,
    seed: P3,
    contact: Contact,
    remote: Option<(f64, i32)>,
    end: Option<(f64, i32)>,
    intrudes: bool,
    solutions: usize,
}
impl Node {
    fn compact(self) -> Value {
        let q = self.contact;
        json!({"fraction":self.t,"edge_mm":self.seed,"center_mm":q.center,
            "feet_mm":q.feet.map(|s|s.point),"carrier_uv":q.feet.map(|s|s.carrier.map(|v|v.0)),
            "trim_errors_mm":q.trim,"within_trim":q.valid(),"intrusion":self.intrudes,
            "nearest_remote":self.remote,"nearest_end_face":self.end,
            "solutions":self.solutions,"edge_seeded":q.edge_seeded,"residual_mm":q.error})
    }
    fn gap(self) -> Option<f64> {
        self.remote.map(|p| p.0)
    }
    fn state(self) -> (bool, [bool; 2], bool) {
        (
            self.gap().is_some_and(|g| g < -TOL),
            self.contact.trim.map(|v| v >= TOL),
            self.intrudes,
        )
    }
}
fn gap(row: &Value) -> Result<Option<(f64, i32)>> {
    if row.is_null() {
        return Ok(None);
    }
    Ok(Some((
        row["gap_mm"].as_f64().context("Missing contact gap")?,
        row["face"].as_i64().context("Missing face index")? as i32,
    )))
}

// Along an exact linear/circular center path, distance to the union of the
// remote trimmed faces is 1-Lipschitz in arc length. The two endpoint cones
// bound the least possible clearance (and the largest possible penetration).
fn uncertain(a: f64, b: f64, span: f64) -> bool {
    let margin = span + 2. * TOL;
    a.abs() <= TOL || b.abs() <= TOL || a.signum() != b.signum() || (a + b).abs() <= margin
}
#[derive(Clone, Copy)]
enum Travel {
    Linear(f64),
    Rotational(P3, P3, f64),
    Unknown,
}
impl Travel {
    fn estimate(e: &Obj, path: &Edge<'_>, kinds: [i32; 2]) -> Result<Self> {
        match e.int("GeometryType")? {
            5123 if kinds == [5890, 5890] => Ok(Self::Linear(
                path.eval.length_mm(path.range[0], path.range[1])?,
            )),
            5124 | 5125 => {
                let g = e.obj("Geometry")?;
                let origin = xyz(&g.obj("Center")?)?;
                let axis = unit(inspect::vector(&g.obj("Normal")?)?)?;
                if path.sides.iter().all(|s| s.axial(origin, axis)) {
                    let angle = path.eval.length_mm(path.range[0], path.range[1])?
                        / (10. * g.number("Radius")?);
                    ensure!(
                        angle > 0. && angle <= std::f64::consts::TAU + 1e-6,
                        "Unexpected circular edge span"
                    );
                    Ok(Self::Rotational(origin, axis, angle))
                } else {
                    Ok(Self::Unknown)
                }
            }
            _ => Ok(Self::Unknown),
        }
    }
    fn length(self, c: P3) -> Option<f64> {
        match self {
            Self::Unknown => None,
            Self::Linear(length) => Some(length),
            Self::Rotational(o, n, a) => Some(a * norm(cross(sub(c, o), n))),
        }
    }
}

// Two independently seeded projections can reach different sheets of a
// folded spline. Compare the continued offset, not absolute center distance.
fn score(prev: Node, seed: P3, q: Contact) -> f64 {
    let predicted = add(prev.contact.center, sub(seed, prev.seed));
    distance(predicted, q.center)
        + prev
            .contact
            .feet
            .iter()
            .zip(q.feet)
            .map(|(a, b)| distance(sub(a.point, prev.seed), sub(b.point, seed)))
            .sum::<f64>()
}
fn choose(st: Station, path: &Edge<'_>, d: f64, prev: Option<Node>) -> Result<(Contact, usize)> {
    let first = st.solve_with_retry(d, &path.sides, path.deadline, false);
    if !path.sides.iter().any(Side::is_spline) {
        return Ok((first?, 1));
    }
    let anchored = st.anchored(d, &path.sides, path.deadline);
    match (first, anchored) {
        (Ok(a), Ok(b))
            if distance(a.center, b.center) > 5. * TOL
                || a.feet
                    .iter()
                    .zip(b.feet)
                    .any(|(u, v)| distance(u.point, v.point) > 5. * TOL) =>
        {
            let prev = prev.context("Ambiguous B-spline solutions without a previous contact")?;
            let sa = score(prev, st.p, a);
            let sb = score(prev, st.p, b);
            ensure!(
                (sa - sb).abs() > 5. * TOL,
                "Ambiguous B-spline continuation"
            );
            Ok((if sa < sb { a } else { b }, 2))
        }
        (Ok(q), _) | (_, Ok(q)) => Ok((q, 1)),
        (Err(e), Err(b)) => bail!("Both contact projections failed ({e:#}, {b:#})"),
    }
}

// A line between two planar carriers has constant tangent and normals.
// The projected feet and ball center translate by exactly the seed displacement.
// Do not transport trim membership: the translated foot may hit an inner loop.
fn transported(a: Node, b: Node, length: f64) -> Option<(P3, Contact)> {
    let shift = sub(b.seed, a.seed);
    if (norm(shift) - length * (b.t - a.t)).abs() > 1e-8
        || distance(add(a.contact.center, shift), b.contact.center) > 1e-8
        || a.contact.feet.iter().zip(b.contact.feet).any(|(u, v)| {
            u.carrier.is_some()
                || v.carrier.is_some()
                || distance(u.normal, v.normal) > 1e-10
                || distance(add(u.point, shift), v.point) > 1e-8
        })
    {
        return None;
    }
    let half = mul(shift, 0.5);
    let mut c = a.contact;
    c.center = add(c.center, half);
    c.error = a.contact.error.max(b.contact.error);
    for foot in &mut c.feet {
        foot.point = add(foot.point, half)
    }
    // Force callers to recalculate both trim distances.
    c.trim = [f64::INFINITY; 2];
    Some((add(a.seed, half), c))
}
fn planar_trim(q: &Contact, report: &Value) -> Result<P2> {
    let mut trim = [0.; 2];
    for (i, v) in trim.iter_mut().enumerate() {
        // For any point X in the trimmed plane, |X-C|² = |X-foot|² + r².
        // Thus the already queried nearest witness to C also minimizes distance
        // to the translated foot. Compute the small gap in XYZ, not by subtraction.
        let nearest: P3 =
            serde_json::from_value(report["support_witnesses"][i]["point_mm"].clone())?;
        *v = distance(q.feet[i].point, nearest);
        ensure!(v.is_finite(), "Invalid planar trim distance");
    }
    Ok(trim)
}

struct Pass<'a, 'b, 'c> {
    path: &'a Edge<'b>,
    scan: &'a mut Scan<'c>,
    faces: [i32; 2],
    ends: &'a BTreeSet<i32>,
    d: f64,
    travel: Travel,
    tol: f64,
}
impl Pass<'_, '_, '_> {
    fn sample(&mut self, t: f64, prev: Option<Node>) -> Result<Node> {
        let station = self.path.station(t)?;
        let (contact, solutions) = choose(station, self.path, self.d, prev)?;
        self.observe(t, station.p, contact, solutions, false)
    }
    fn midpoint(&mut self, a: Node, b: Node) -> Result<Node> {
        let t = a.t.midpoint(b.t);
        if let Travel::Linear(length) = self.travel
            && let Some((seed, q)) = transported(a, b, length)
        {
            return self.observe(t, seed, q, 1, true);
        }
        self.sample(t, Some(a))
    }
    fn observe(
        &mut self,
        t: f64,
        seed: P3,
        mut contact: Contact,
        solutions: usize,
        planar: bool,
    ) -> Result<Node> {
        let (report, intrudes, complete) =
            self.scan
                .station(contact.center, self.d.abs(), self.faces, self.ends)?;
        ensure!(complete, "Closest point unavailable on one or more faces");
        if planar {
            contact.trim = planar_trim(&contact, &report)?;
        }
        Ok(Node {
            t,
            seed,
            contact,
            remote: gap(&report["nearest_remote"])?,
            end: gap(&report["nearest_end"])?,
            intrudes,
            solutions,
        })
    }
    fn split(&self, a: Node, b: Node) -> bool {
        if a.state() != b.state() {
            return true;
        }
        if let (Some(x), Some(y), Some(length)) =
            (a.gap(), b.gap(), self.travel.length(a.contact.center))
        {
            return uncertain(x, y, length * (b.t - a.t));
        }
        false
    }
    fn transition(&self, a: Node, b: Node) -> Value {
        let mut row = json!({"bracket":[a.t,b.t],"remote_gap_mm":[a.gap(),b.gap()],
            "from_trim":a.contact.valid(),"to_trim":b.contact.valid(),
            "from_intrusion":a.intrudes,"to_intrusion":b.intrudes});
        if a.contact.valid() != b.contact.valid() {
            let (inside, outside) = if a.contact.valid() { (a, b) } else { (b, a) };
            match self.path.crossing(
                [inside.t, outside.t],
                [inside.contact, outside.contact],
                self.d,
            ) {
                Ok(q) => {
                    row["boundary_contact"] = json!({"fraction":q.fraction,"within_bracket":q.within,
                    "boundary_edge":self.path.keys.get(&q.key),"boundary_fraction":q.parameter,
                    "side":q.side+1,"point_mm":q.points[q.side],"residual_mm":q.residual})
                }
                Err(e) => row["boundary_error"] = json!(format!("{e:#}")),
            }
        }
        row
    }
}

impl Pass<'_, '_, '_> {
    fn run(&mut self, n: usize, budget: &mut usize) -> Result<Value> {
        let mut queue = std::collections::VecDeque::new();
        let mut grid = vec![];
        let mut previous = None;
        let mut errors = vec![];
        let mut samples = vec![];
        for i in 0..=n {
            let t = i as f64 / n as f64;
            match self.sample(t, previous) {
                Ok(node) => {
                    if let Some(a) = previous {
                        queue.push_back((a, node));
                    }
                    previous = Some(node);
                    grid.push(node.compact());
                    samples.push(node);
                }
                Err(e) => {
                    grid.push(Value::Null);
                    previous = None;
                    errors.push(json!({"fraction":t,"reason":format!("{e:#}")}));
                }
            }
        }
        let mut unresolved = vec![];
        let mut brackets = vec![];
        let mut clear = 0;
        let mut inside = 0;

        while let Some((a, b)) = queue.pop_front() {
            if !self.split(a, b) {
                if self.travel.length(a.contact.center).is_some() {
                    if a.gap().is_some_and(|g| g < -TOL) {
                        inside += 1
                    } else {
                        clear += 1
                    }
                }
                continue;
            }
            if b.t - a.t <= self.tol || *budget == 0 {
                if a.state() != b.state() {
                    brackets.push(self.transition(a, b));
                }
                // A sign change localizes at least one crossing. Other narrow
                // crossings in the same bracket cannot be excluded.
                unresolved.push([a.t, b.t]);
                continue;
            }
            *budget -= 1;
            let mid = a.t.midpoint(b.t);
            match self.midpoint(a, b) {
                Ok(m) => {
                    queue.push_back((a, m));
                    queue.push_back((m, b));
                    samples.push(m);
                }
                Err(e) => {
                    errors.push(json!({"fraction":mid,"reason":format!("{e:#}")}));
                    unresolved.push([a.t, b.t])
                }
            }
        }
        unresolved.sort_by(|a, b| a[0].total_cmp(&b[0]));
        brackets.sort_by(|a, b| {
            a["bracket"][0]
                .as_f64()
                .partial_cmp(&b["bracket"][0].as_f64())
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let mut closest = None::<(f64, Node)>;
        let mut failures = 0;
        let mut trim = 0;
        let mut alternatives = 0;
        for &m in &samples {
            failures += usize::from(m.intrudes);
            trim += usize::from(!m.contact.valid());
            alternatives += usize::from(m.solutions > 1);
            if let Some(g) = m.gap()
                && closest.is_none_or(|(old, _)| g < old)
            {
                closest = Some((g, m));
            }
        }
        let intrusion = closest.is_some_and(|(g, _)| g < -TOL);
        let supported = !matches!(self.travel, Travel::Unknown);
        let clear_all =
            supported && errors.is_empty() && unresolved.is_empty() && inside == 0 && !intrusion;
        Ok(
            json!({"radius_mm":self.d.abs(),"grid":grid,"errors":errors,"measurements":samples.len(),
            "multiple_solution_stations":alternatives,"out_of_trim":trim,"intrusions":failures,
            "remote_intrusion":intrusion,"closest_remote":closest.map(|(_,m)|m.compact()),
            "transition_brackets":brackets,"unresolved_intervals":unresolved,
            "remote_center_path":match self.travel{Travel::Linear(_)=>"straight",Travel::Rotational(..)=>"circular",Travel::Unknown=>"sampled"},
            "remote_outside_intervals":clear,"remote_inside_intervals":inside,
            "remote_clearance_bounded":clear_all}),
        )
    }
}

struct Run<'a> {
    profiles: &'a Profiles,
    body_edges: Obj,
    scan: Scan<'a>,
    selected: BTreeSet<i32>,
    intervals: usize,
    tolerance: f64,
    budget: usize,
}
impl Run<'_> {
    fn entry(&mut self, index: i32, radii: &[f64]) -> Result<Value> {
        let e = self.body_edges.item(index)?;
        let endpoints = junctions(&e, self.profiles, &self.body_edges, &self.selected)?;
        let faces = e.obj("Faces")?;
        ensure!(faces.int("Count")? == 2, "Select a two-sided edge");
        let first = faces.item(1)?;
        let second = faces.item(2)?;
        let kinds = [first.int("SurfaceType")?, second.int("SurfaceType")?];
        let raw = select::translate(&faces, &self.profiles.face_map)?;
        let ids = [raw[0], raw[1]];
        ensure!(ids[0] != ids[1], "Distinct adjacent faces required");
        let ends = self.scan.ends(&e, ids)?;
        let eval = e.obj("Evaluator")?;
        let range = eval.out_numbers::<2>("GetParamExtents")?;
        let [a, b] = range;
        ensure!(b > a, "Degenerate edge");
        let p = eval.curve_value(a.midpoint(b), false)?;
        let sides = [
            Side::read(&self.profiles.geo, &first, p)?,
            Side::read(&self.profiles.geo, &second, p)?,
        ];
        let path = Edge {
            keys: &self.profiles.edge_map,
            sides,
            eval,
            range,
            deadline: self.profiles.deadline,
        };
        let signs = [0.2, 0.5, 0.8]
            .map(|t| path.station(t).and_then(|s| s.branch(&path.sides)))
            .into_iter()
            .collect::<Result<Vec<_>>>()?;
        let sign = consensus(signs.into_iter()).context("Inconsistent material side")?;
        let limits = path.sides.each_ref().map(|s| s.collapse_radius(sign));
        let travel = Travel::estimate(&e, &path, kinds)?;
        let mut cases = vec![];
        let mut observed = vec![];
        let mut uncertain = false;
        for &r in radii {
            let collapsed = collapse_sides(limits, r);
            if !collapsed.is_empty() {
                cases.push(json!({"radius_mm":r,"collapsed_sides":collapsed}));
                observed.push(r);
                continue;
            }
            let mut pass = Pass {
                path: &path,
                scan: &mut self.scan,
                faces: ids,
                ends: &ends,
                d: sign * r,
                travel,
                tol: self.tolerance,
            };
            let data = pass.run(self.intervals, &mut self.budget)?;
            if data["out_of_trim"] != 0 || data["intrusions"] != 0 {
                observed.push(r)
            }
            uncertain |= data["remote_clearance_bounded"] != true
                || data["errors"].as_array().is_some_and(|e| !e.is_empty());
            cases.push(data);
        }
        Ok(
            json!({"edge":index,"kind":select::geo(&e,Selection::Edges)?,"faces":ids,"end_faces":ends,
            "surfaces":kinds.map(inspect::surface),"endpoints":endpoints,"material_sign":sign,
            "observed_warning_radii_mm":observed,"requires_review":uncertain || !observed.is_empty(),"cases":cases}),
        )
    }
}
pub fn fillet_trace(p: FilletTrace) -> Result<Value> {
    check::index(p.body)?;
    check::index(p.edge)?;
    let n = p.intervals.unwrap_or(16);
    let tol = p.fraction_tolerance.unwrap_or(1e-4);
    ensure!(
        (4..=128).contains(&n) && (1e-6..=0.01).contains(&tol),
        "Use 4..128 intervals and fraction_tolerance 1e-6..0.01"
    );
    ensure!(
        (1..=8).contains(&p.radii_mm.len()) && p.radii_mm.windows(2).all(|w| w[0] < w[1]),
        "Use 1..8 increasing radii"
    );
    for &r in &p.radii_mm {
        positive(r)?
    }
    p.source.read(|app,_,c|{
        let body=c.obj("SurfaceBodies")?.item(p.body)?;
        ensure!(body.flag("IsSolid")?,"Use a solid body");
        let profiles=Profiles::new(app,&body)?;
        let edges=body.obj("Edges")?;
        ensure!(!profiles.edge_map.is_empty(),"Limit to 20000 edges");
        let root=edges.item(p.edge)?;
        let mut selected=BTreeSet::from([p.edge]);
        let connected=root.obj("TangentiallyConnectedEdges").and_then(|coll|select::translate(&coll,&profiles.edge_map));
        let unavailable=connected.as_ref().err().map(|e|format!("{e:#}"));
        match connected {
            Ok(ids)=>selected.extend(ids),
            Err(e) if p.chain.unwrap_or(false)=>return Err(e.context("Native chain unavailable")),
            Err(_)=>{}
        }
        let scan=Scan::new(&profiles,&body)?;
        let requested=if p.chain.unwrap_or(false){selected.iter().copied().collect::<Vec<_>>()}else{vec![p.edge]};
        ensure!(requested.len()<=32 && requested.len()*p.radii_mm.len()*(n+1)<=768,"Limit to 32 propagated edges and 768 initial samples");
        let mut run=Run{profiles:&profiles,body_edges:edges,scan,selected,intervals:n,tolerance:tol,budget:512};
        let mut results=vec![];
        let mut skipped=vec![];
        let mut review=vec![];
        for &index in &requested{
            match run.entry(index,&p.radii_mm) {
                Ok(entry)=>{
                    if entry["requires_review"]==true {review.push(index)}
                    results.push(entry);
                }
                Err(e)=>{
                    review.push(index);
                    skipped.push(json!({"edge":index,"reason":format!("{e:#}")}));
                }
            }
        }
        Ok(json!({"body":p.body,"edge":p.edge,"native_chain":unavailable.is_none().then_some(&run.selected),
            "chain_error":unavailable,"requested":requested,"skipped":skipped,"edges":results,
            "review_edges":review,"intervals":n,"fraction_tolerance":tol,"face_queries":run.scan.query_count(),
            "extra_samples":512-run.budget,"distance_tolerance_mm":TOL,
            "scope":"Normalized edge parameter. At each vertex turn_deg=0 means straight continuation (tangent tolerance 0.0001 deg). Nearest witnesses are [gap_mm,face]. Incident end faces are reported separately. The remote gap bound uses distance cones only on straight plane/plane and coaxial circular center paths. Other paths, support trims and radius changes remain sampled. 512 adaptive samples total. Unresolved intervals can contain additional crossings. Two projection seeds need not find all B-spline branches. No native blend or global radius guarantee."}))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn translated_feet_recheck_trim_and_reject_inconsistent_carriers() -> Result<()> {
        let node = |t: f64| {
            let x = t * 10.;
            let top = surface::Foot {
                point: [x, 1., 0.],
                normal: [0., 0., -1.],
                carrier: None,
            };
            let side = surface::Foot {
                point: [x, 0., 1.],
                normal: [0., -1., 0.],
                carrier: None,
            };
            Node {
                t,
                seed: [x, 0., 0.],
                remote: None,
                end: None,
                intrudes: false,
                solutions: 1,
                contact: Contact {
                    center: [x, 1., 1.],
                    feet: [top, side],
                    error: 0.,
                    trim: [0.; 2],
                    edge_seeded: false,
                },
            }
        };
        let a = node(0.);
        let mut b = node(1.);
        let (seed, mut mid) = transported(a, b, 10.).unwrap();
        assert_eq!(seed, [5., 0., 0.]);
        assert_eq!(mid.center, [5., 1., 1.]);
        assert!(!mid.valid());
        let witnesses =
            json!({"support_witnesses":[{"point_mm":[5.,1.25,0.]},{"point_mm":[5.,0.,1.]}]});
        mid.trim = planar_trim(&mid, &witnesses)?;
        assert_eq!(mid.trim, [0.25, 0.]);
        assert!(planar_trim(&mid, &Value::Null).is_err());
        assert!(transported(a, b, 11.).is_none());
        b.contact.feet[0].normal = [1., 0., 0.];
        assert!(transported(a, b, 10.).is_none());
        Ok(())
    }

    #[test]
    fn tangent_direction_at_a_shared_vertex() {
        let x = [1., 0., 0.];
        assert_eq!(turn_angle(x, [-1., 0., 0.]), 0.);
        assert_eq!(turn_angle(x, [0., 1., 0.]), 90.);
        assert_eq!(turn_angle(x, x), 180.);
    }
    #[test]
    fn distance_cones_find_narrow_remote_intrusions() {
        // A small remote sphere centered strictly between the old grid stations.
        let gap = |t: f64| (t - 0.364).hypot(0.006) - 0.007;
        assert!(POS.iter().all(|&t| gap(t) > 0.));
        let mut queue = vec![(0., 1.)];
        let mut contacts = vec![];
        while let Some((a, b)) = queue.pop() {
            if !uncertain(gap(a), gap(b), b - a) {
                continue;
            }
            if b - a < 1e-5 {
                if gap(a).signum() != gap(b).signum() {
                    contacts.push(a.midpoint(b));
                }
                continue;
            }
            let m = a.midpoint(b);
            queue.extend([(a, m), (m, b)]);
        }
        contacts.sort_by(f64::total_cmp);
        assert_eq!(contacts.len(), 2);
        let half_width = (0.007_f64.powi(2) - 0.006_f64.powi(2)).sqrt();
        assert!((contacts[0] - (0.364 - half_width)).abs() < 1e-5);
        assert!((contacts[1] - (0.364 + half_width)).abs() < 1e-5);
        assert!(uncertain(0.5, 0.5, 1.));
        assert!(!uncertain(0.501, 0.501, 1.));
        assert!(!uncertain(-0.501, -0.501, 1.));
    }
}
