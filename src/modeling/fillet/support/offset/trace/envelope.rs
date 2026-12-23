//! Inspect contact changes along edges and across mixed radius scales.
//! Distances to other faces, footprint consumption and runout are distinct.
use super::*;
use std::collections::{BTreeMap, VecDeque};

const SCOPE: &str = "IPT diagnostic. Stations use normalized native parameters. Carrier events concern \
    untrimmed offsets. Shared-face setback is measured along sampled chords. End runout is \
    the original edge length to the first sampled station clear of the end faces. Only \
    remote clearance on planar straight or coaxial circular paths uses a distance bound. \
    Other paths, branch changes, vertex contact and scale intervals are sampled. \
    Unresolved intervals and unsolved levels cannot establish a safe radius. Up to 40 \
    scales and 4096 midpoint samples. Validate with a native blend trial.";

request!(EnvelopeEdge {
    edge: i32,
    radius_mm: f64
});
request!(FilletEnvelope{
    source:Source,body:i32,
    /// 1..8 distinct edges, each with its own radius at scale 1.
    edges:Vec<EnvelopeEdge>,
    /// 1..12 strictly increasing, positive, dimensionless multipliers.
    scales:Vec<f64>,
    /// Test 1..8 equal subdivisions per scale interval before adaptive refinement.
    /// Includes probes even when both endpoint states match. Default 1, at most 24 initial levels.
    scale_subdivisions:Option<usize>,
    /// 4..64 native-parameter intervals per edge. Default 8.
    intervals:Option<usize>,
    /// Along-edge crossing bracket width in normalized parameter. Default 0.0001.
    fraction_tolerance:Option<f64>,
    /// Refine intervals with a change of state to this scale width. Default 0.001.
    scale_tolerance:Option<f64>,
    /// Optional 1-based vertex IDs to check separately against the rolling balls.
    vertices:Option<Vec<i32>>,
    /// Maximum midpoint deviation before sampling a curved interval again. Default 0.02 mm.
    chord_mm:Option<f64>
});

struct Lane {
    id: i32,
    faces: [i32; 2],
    nodes: Vec<Node>,
    report: Value,
}
type Flags = BTreeSet<String>;
struct Stage {
    scale: f64,
    issues: Flags,
    indeterminate: Flags,
    data: Value,
}

fn interpolate(a: P3, b: P3, t: f64) -> P3 {
    add(a, mul(sub(b, a), t))
}
fn project(a: P3, b: P3, p: P3) -> f64 {
    let v = sub(b, a);
    let d = dot(v, v);
    if d <= 1e-24 {
        0.
    } else {
        (dot(sub(p, a), v) / d).clamp(0., 1.)
    }
}

// At an interior station, project onto the opposite sampled edge and measure
// both contact advances along the same chord across their shared support.
// Only facing, transverse stations compete. End runout has a separate test.
fn competition(a: &Lane, b: &Lane, i: usize, j: usize) -> Option<(f64, Value)> {
    let mut best = None::<(f64, Value)>;
    for p in a.nodes.iter().filter(|p| p.t > EPS && p.t < 1. - EPS) {
        let mut nearest = None;
        for w in b.nodes.windows(2) {
            let (u, v) = (w[0], w[1]);
            let t = project(u.seed, v.seed, p.seed);
            let at = interpolate(u.seed, v.seed, t);
            let l = distance(p.seed, at);
            if nearest.as_ref().is_none_or(|&(d, _, _, _, _)| l < d) {
                nearest = Some((l, at, t, u, v))
            }
        }
        let Some((width, at, t, u, v)) = nearest else {
            continue;
        };
        let fraction = u.t + (v.t - u.t) * t;
        if width <= TOL || fraction <= EPS || fraction >= 1. - EPS {
            continue;
        }
        let dir = mul(sub(at, p.seed), 1. / width);
        let a_foot = p.contact.feet[i].point;
        let b_foot = interpolate(u.contact.feet[j].point, v.contact.feet[j].point, t);
        let da = dot(sub(a_foot, p.seed), dir);
        let db = dot(sub(at, b_foot), dir);
        if da <= TOL || db <= TOL {
            continue;
        }
        let gap = width - da - db;
        if best.as_ref().is_none_or(|row| gap < row.0) {
            let row = json!({"edges":[a.id,b.id],"face":a.faces[i],"fractions":[p.t,fraction],
                "edge_points_mm":[p.seed,at],"contact_points_mm":[a_foot,b_foot],
                "span_mm":width,"projected_setbacks_mm":[da,db],"remaining_mm":gap,
                "transverse_mismatch_mm":norm(cross(sub(a_foot,b_foot),dir)),
                "both_in_trim":p.contact.valid()&&u.contact.valid()&&v.contact.valid(),
                "overlap":gap<=TOL});
            best = Some((gap, row));
        }
    }
    best
}

struct Limits {
    intervals: usize,
    tol: f64,
    chord: f64,
    extra: usize,
    vertices: Vec<(i32, P3)>,
}

fn end_gap(n: Node) -> Option<f64> {
    n.end.map(|q| q.0)
}
fn end_intrusion(n: Node) -> bool {
    end_gap(n).is_some_and(|g| g < -TOL)
}
fn changed(a: Node, b: Node) -> bool {
    a.state() != b.state() || end_intrusion(a) != end_intrusion(b)
}
fn sag(a: Node, m: Node, b: Node) -> f64 {
    let d = |a, b, m| distance(interpolate(a, b, 0.5), m);
    let mut err =
        d(a.contact.center, b.contact.center, m.contact.center).max(d(a.seed, b.seed, m.seed));
    for i in 0..2 {
        err = err.max(d(
            a.contact.feet[i].point,
            b.contact.feet[i].point,
            m.contact.feet[i].point,
        ));
    }
    err
}
fn end_runout(path: &Edge<'_>, nodes: &[Node], reverse: bool) -> Result<Value> {
    let get = |i: usize| {
        if reverse {
            nodes[nodes.len() - 1 - i]
        } else {
            nodes[i]
        }
    };
    let start = get(0);
    if start.end.is_none() {
        return Ok(Value::Null);
    }
    let (a, b) = (path.range[0], path.range[1]);
    let length = |point: Node| -> Result<f64> {
        if point.t == start.t {
            return Ok(0.);
        }
        let q = a + (b - a) * point.t;
        if reverse {
            path.eval.length_mm(q, b)
        } else {
            path.eval.length_mm(a, q)
        }
    };
    if !end_intrusion(start) {
        return Ok(json!({"setback_mm":[0.,0.],"clear_at_end":true,"gap_mm":end_gap(start)}));
    }
    for i in 1..nodes.len() {
        let n = get(i);
        if !end_intrusion(n) {
            let last = get(i - 1);
            return Ok(
                json!({"setback_mm":[length(last)?,length(n)?],"clear_at_end":false,"fraction_bracket":[last.t,n.t],"gaps_mm":[end_gap(last),end_gap(n)],"face":last.end.map(|q|q.1)}),
            );
        }
    }
    Ok(json!({"clear_at_end":false,"no_clear_station":true,"setback_mm":null}))
}

// End spheres often deliberately overhang an end face. Keep them out of
// the remote clearance bound and measure their required cutback separately.
fn run_lane(
    pass: &mut Pass<'_, '_, '_>,
    limits: &mut Limits,
    id: i32,
    flags: &mut Flags,
    unknown: &mut Flags,
) -> Result<(Vec<Node>, Value)> {
    let radius = pass.d.abs();
    let mut samples = vec![];
    let mut queue = VecDeque::new();
    let mut prev = None;
    let exact = !matches!(pass.travel, Travel::Unknown);
    for k in 0..=limits.intervals {
        let q = pass.sample(k as f64 / limits.intervals as f64, prev)?;
        if let Some(a) = prev {
            queue.push_back((a, q));
        }
        prev = Some(q);
        samples.push(q)
    }
    let mut unresolved = vec![];
    let mut transitions = vec![];
    let mut remote_bounded = exact;
    let mut interrupted = false;
    while let Some((a, b)) = queue.pop_front() {
        let needs = changed(a, b) || pass.split(a, b);
        if !needs && exact {
            continue;
        }
        if b.t - a.t <= limits.tol || limits.extra == 0 {
            if changed(a, b) {
                let mut transition = pass.transition(a, b);
                transition["end_gaps_mm"] = json!([end_gap(a), end_gap(b)]);
                transitions.push(transition);
            }
            if let (Some(x), Some(y), Some(length)) =
                (a.gap(), b.gap(), pass.travel.length(a.contact.center))
            {
                remote_bounded &= !uncertain(x, y, length * (b.t - a.t));
            }
            if pass.split(a, b) || limits.extra == 0 {
                unresolved.push([a.t, b.t]);
            }
            if limits.extra == 0 && b.t - a.t > limits.tol {
                interrupted = true;
            }
            continue;
        }
        limits.extra -= 1;
        let m = pass.midpoint(a, b)?;
        samples.push(m);
        let err = sag(a, m, b);
        // A long contact band (e.g. a ball tangent to an entire wall) can
        // consume every later scale's evaluation budget. Keep this explicitly
        // unresolved. Three contacts do not prove tangency throughout.
        if err <= limits.chord
            && !changed(a, m)
            && !changed(m, b)
            && [a, m, b]
                .iter()
                .all(|q| q.gap().is_some_and(|g| g.abs() <= TOL))
        {
            remote_bounded = false;
            unresolved.push([a.t, b.t]);
            continue;
        }
        let risky = |x: Node, y: Node| {
            let span = distance(x.contact.center, y.contact.center) + 4. * err;
            x.gap()
                .zip(y.gap())
                .is_some_and(|(u, v)| uncertain(u, v, span))
        };
        if exact
            || needs
            || changed(a, m)
            || changed(m, b)
            || err > limits.chord
            || risky(a, m)
            || risky(m, b)
        {
            queue.push_back((a, m));
            queue.push_back((m, b));
        }
    }
    samples.sort_by(|a, b| a.t.total_cmp(&b.t));
    let closest = samples
        .iter()
        .copied()
        .filter(|n| n.remote.is_some())
        .min_by(|a, b| a.gap().unwrap().total_cmp(&b.gap().unwrap()));
    let mut vertex_hits = vec![];
    for &(key, point) in &limits.vertices {
        let (gap, t, center) = samples
            .windows(2)
            .map(|segment| {
                let [p, q] = [segment[0], segment[1]];
                let u = project(p.contact.center, q.contact.center, point);
                let c = interpolate(p.contact.center, q.contact.center, u);
                (distance(point, c) - radius, p.t + (q.t - p.t) * u, c)
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .context("No vertex interval")?;
        let linear = matches!(pass.travel, Travel::Linear(_));
        let (clearance, witness) = if linear {
            (gap, center)
        } else {
            let index = samples.partition_point(|v| v.t < t).saturating_sub(1);
            let witness = pass.sample(t, Some(samples[index]))?.contact.center;
            (distance(witness, point) - radius, witness)
        };
        let contact = clearance <= TOL;
        if contact {
            flags.insert(format!("vertex:{id}:{key}"));
        }
        vertex_hits.push(json!({"vertex":key,"point_mm":point,"center_mm":witness,"fraction":t,"gap_mm":clearance,"contact":contact,"linear_center_exact":linear}));
    }
    let mut max_setback = [0f64; 2];
    let mut max_section = [0f64; 2];
    let mut reversals = vec![];
    for (i, value) in max_setback.iter_mut().enumerate() {
        for point in &samples {
            let chord = distance(point.seed, point.contact.feet[i].point);
            if chord > *value {
                *value = chord;
                max_section[i] = point.t;
            }
        }
        for w in samples.windows(2) {
            let forward = sub(w[1].seed, w[0].seed);
            let step = sub(w[1].contact.feet[i].point, w[0].contact.feet[i].point);
            if dot(forward, step) < -1e-10 {
                reversals.push(json!({"side":i+1,"bracket":[w[0].t,w[1].t]}))
            }
        }
    }
    let mut mark = |event: bool, name: &str| {
        if event {
            flags.insert(format!("{name}:{id}"));
        }
    };
    mark(samples.iter().any(|n| !n.contact.valid()), "trim");
    mark(samples.iter().any(|n| n.intrudes), "intrusion");
    mark(closest.is_some_and(|n| n.gap().unwrap() <= TOL), "remote");
    mark(!reversals.is_empty(), "foldback");
    mark(
        samples.iter().all(|&n| end_intrusion(n)),
        "no_end_clearance",
    );
    if interrupted {
        unknown.insert(format!("budget:{id}"));
    }
    let ends = [
        end_runout(pass.path, &samples, false)?,
        end_runout(pass.path, &samples, true)?,
    ];
    remote_bounded &= closest.is_none_or(|n| n.gap().unwrap() > TOL);
    let report = json!({"edge":id,"radius_mm":radius,"measurements":samples.len(),"end_runout":ends,
        "max_setback_chord_mm":max_setback,"max_setback_fraction":max_section,
        "vertex_clearance":vertex_hits,"closest_remote":closest.map(Node::compact),"foldbacks":reversals,
        "remote_outside_bounded":remote_bounded,"adaptive_budget_exhausted":interrupted,
        "unresolved_intervals":unresolved,"transitions":transitions,
        "center_path":match pass.travel{Travel::Linear(_)=>"line",Travel::Rotational(..)=>"circle",Travel::Unknown=>"sampled"}});
    Ok((samples, report))
}

struct Engine<'a> {
    edges: Obj,
    profiles: &'a Profiles,
    scan: Scan<'a>,
    inputs: &'a [EnvelopeEdge],
    limits: Limits,
}
impl Engine<'_> {
    fn lane(&mut self, id: i32, r: f64, flags: &mut Flags, unknown: &mut Flags) -> Result<Lane> {
        let edge = self.edges.item(id)?;
        let faces = edge.obj("Faces")?;
        ensure!(faces.int("Count")? == 2, "Two adjacent faces required");
        let raw = select::translate(&faces, &self.profiles.face_map)?;
        let ids = [raw[0], raw[1]];
        ensure!(ids[0] != ids[1], "Distinct faces required");
        let ends = self.scan.ends(&edge, ids)?;
        let incident = [faces.item(1)?, faces.item(2)?];
        let kinds = [
            incident[0].int("SurfaceType")?,
            incident[1].int("SurfaceType")?,
        ];
        let path = build_path(self.profiles, &edge, &incident)?;
        let sign = material(&path)?;
        let limits = path.sides.each_ref().map(|s| s.collapse_radius(sign));
        let collapsed = collapse_sides(limits, r);
        let mut common = json!({"faces":ids,"surfaces":kinds.map(inspect::surface),"edge":id,"radius_mm":r,"inward_collapse_mm":limits,"material_side":sign});
        let critical = path.sides[0].critical_radii(&path.sides[1], sign);
        common["carrier_events"] = Value::Array(
            critical
                .iter()
                .map(|&(event, threshold)| {
                    let reached = r >= threshold - TOL;
                    if reached {
                        flags.insert(format!("carrier:{id}:{event}"));
                    }
                    json!({"kind":event,"radius_mm":threshold,"reached":reached})
                })
                .collect(),
        );
        if !collapsed.is_empty() {
            common["collapsed_sides"] = json!(collapsed);
            flags.insert(format!("collapse:{id}"));
            return Ok(Lane {
                id,
                faces: ids,
                nodes: vec![],
                report: common,
            });
        }
        let travel = Travel::estimate(&edge, &path, kinds)?;
        let mut pass = Pass {
            path: &path,
            scan: &mut self.scan,
            faces: ids,
            ends: &ends,
            d: sign * r,
            travel,
            tol: self.limits.tol,
        };
        match run_lane(&mut pass, &mut self.limits, id, flags, unknown) {
            Ok((nodes, mut report)) => {
                report["support"] = common;
                Ok(Lane {
                    id,
                    faces: ids,
                    nodes,
                    report,
                })
            }
            Err(e) => {
                common["error"] = json!(format!("{e:#}"));
                unknown.insert(format!("unsolved:{id}"));
                Ok(Lane {
                    id,
                    faces: ids,
                    nodes: vec![],
                    report: common,
                })
            }
        }
    }
    fn sweep(&mut self, k: f64) -> Result<Stage> {
        let mut issues = BTreeSet::new();
        let mut unknown = BTreeSet::new();
        let mut peers = vec![];
        let mut lanes = vec![];
        for input in self.inputs {
            lanes.push(self.lane(input.edge, input.radius_mm * k, &mut issues, &mut unknown)?);
        }
        for (idx, a) in lanes.iter().enumerate() {
            for b in &lanes[idx + 1..] {
                for (i, &face) in a.faces.iter().enumerate() {
                    if let Some(j) = b.faces.iter().position(|&f| f == face) {
                        let pair = [a.id, b.id];
                        let result = [competition(a, b, i, j), competition(b, a, j, i)]
                            .into_iter()
                            .flatten()
                            .min_by(|p, q| p.0.total_cmp(&q.0));
                        if let Some((gap, peer)) = result {
                            if gap <= TOL {
                                issues.insert(format!("peer:{}:{}:{face}", a.id, b.id));
                            }
                            peers.push(peer)
                        } else {
                            peers.push(json!({"edges":pair,"face":face,"unresolved":true}));
                            unknown.insert(format!("peer:{}:{}:{face}", a.id, b.id));
                        }
                    }
                }
            }
        }
        let reports = lanes.into_iter().map(|l| l.report).collect::<Vec<_>>();
        let data =
            json!({"scale":k,"edges":reports,"peers":peers,"warnings":issues,"unresolved":unknown});
        Ok(Stage {
            scale: k,
            issues,
            indeterminate: unknown,
            data,
        })
    }
}
pub(super) fn build_path<'a>(
    profiles: &'a Profiles,
    e: &Obj,
    incident: &'a [Obj; 2],
) -> Result<Edge<'a>> {
    let eval = e.obj("Evaluator")?;
    let range = eval.out_numbers::<2>("GetParamExtents")?;
    ensure!(range[1] > range[0], "Degenerate edge");
    let p = eval.curve_value(range[0].midpoint(range[1]), false)?;
    Ok(Edge {
        keys: &profiles.edge_map,
        sides: [
            Side::read(&profiles.geo, &incident[0], p)?,
            Side::read(&profiles.geo, &incident[1], p)?,
        ],
        range,
        eval,
        deadline: profiles.deadline,
    })
}
pub(super) fn material(path: &Edge<'_>) -> Result<f64> {
    let signs = [0.2, 0.5, 0.8]
        .map(|t| path.station(t).and_then(|s| s.branch(&path.sides)))
        .into_iter()
        .collect::<Result<Vec<_>>>()?;
    consensus(signs.into_iter()).context("Inconsistent material side")
}

// Endpoint-only changes cannot reveal an exit and reentry between two
// matching states. Allow a caller to probe inside each interval before
// refinement. Keep the original samples exactly representable.
fn seed_levels(scales: &[f64], count: usize) -> Result<Vec<f64>> {
    ensure!(
        !scales.is_empty() && (1..=8).contains(&count) && (scales.len() - 1) * count < 24,
        "Use 1..8 scale subdivisions and at most 24 initial levels"
    );
    let mut levels = vec![scales[0]];
    for w in scales.windows(2) {
        for j in 1..count {
            let k = w[0] + (w[1] - w[0]) * (j as f64 / count as f64);
            if k > *levels.last().unwrap() && k < w[1] {
                levels.push(k);
            }
        }
        levels.push(w[1])
    }
    Ok(levels)
}

fn refine_levels(
    scales: &[f64],
    tol: f64,
    mut evaluate: impl FnMut(f64) -> Result<Stage>,
) -> Result<Value> {
    let mut rows = scales
        .iter()
        .copied()
        .map(&mut evaluate)
        .collect::<Result<Vec<_>>>()?;
    let different =
        |a: &Stage, b: &Stage| a.issues != b.issues || a.indeterminate != b.indeterminate;
    let mut queue = VecDeque::new();
    for i in 0..rows.len() - 1 {
        queue.push_back((i, i + 1));
    }
    while let Some((i, j)) = queue.pop_front() {
        let (a, b) = (&rows[i], &rows[j]);
        if !different(a, b) || b.scale - a.scale <= tol || rows.len() >= 40 {
            continue;
        }
        let k = rows.len();
        rows.push(evaluate(a.scale.midpoint(b.scale))?);
        queue.push_back((i, k));
        queue.push_back((k, j));
    }
    rows.sort_by(|a, b| a.scale.total_cmp(&b.scale));
    let mut events = vec![];
    let mut first = BTreeMap::new();
    for w in rows.windows(2) {
        let (a, b) = (&w[0], &w[1]);
        if different(a, b) {
            let enter = b.issues.difference(&a.issues).collect::<Vec<_>>();
            for key in &enter {
                first.entry(*key).or_insert([a.scale, b.scale]);
            }
            events.push(json!({"scales":[a.scale,b.scale],"enter":enter,
                "exit":a.issues.difference(&b.issues).collect::<Vec<_>>(),"unresolved_before":a.indeterminate,
                "unresolved_after":b.indeterminate,"resolution_reached":b.scale-a.scale<=tol,
                "both_solved":a.indeterminate.is_empty()&&b.indeterminate.is_empty()}));
        }
    }
    Ok(
        json!({"initial_overlap_or_warning":!rows[0].issues.is_empty(),"initial_warnings":rows[0].issues,
        "initial_unresolved":rows[0].indeterminate,"observed_entries":first,"transitions":events,
        "evaluations":rows.len(),"levels":rows.iter().map(|s|&s.data).collect::<Vec<_>>()}),
    )
}

pub fn fillet_envelope(p: FilletEnvelope) -> Result<Value> {
    let n = p.intervals.unwrap_or(8);
    let tol = p.fraction_tolerance.unwrap_or(1e-4);
    let delta = p.scale_tolerance.unwrap_or(0.001);
    let chord = p.chord_mm.unwrap_or(0.02);
    check::index(p.body)?;
    ensure!(
        (1..=8).contains(&p.edges.len()) && (1..=12).contains(&p.scales.len()),
        "Use 1..8 edges and 1..12 scales"
    );
    ensure!(
        (4..=64).contains(&n)
            && (1e-6..=0.01).contains(&tol)
            && (1e-6..=1.).contains(&delta)
            && (0.0001..=1.).contains(&chord),
        "Invalid station count or tolerances"
    );
    ensure!(
        p.scales.windows(2).all(|v| v[0] < v[1])
            && p.scales.iter().all(|v| (1e-6..=100.).contains(v)),
        "Use positive scales up to 100 in ascending order"
    );
    let initial = seed_levels(&p.scales, p.scale_subdivisions.unwrap_or(1))?;
    check::indices(&p.edges.iter().map(|e| e.edge).collect::<Vec<_>>())?;
    ensure!(
        p.edges
            .iter()
            .map(|e| e.edge)
            .collect::<BTreeSet<_>>()
            .len()
            == p.edges.len(),
        "Repeated edge"
    );
    for e in &p.edges {
        positive(e.radius_mm)?;
        positive(e.radius_mm * p.scales[0])?;
        positive(e.radius_mm * p.scales.last().unwrap())?;
    }
    let ids = p.vertices.as_deref().unwrap_or(&[]);
    if !ids.is_empty() {
        check::indices(ids)?;
        ensure!(ids.len() <= 32, "Choose up to 32 vertices");
    }
    p.source.read(|app, _, c| {
        let b = c.obj("SurfaceBodies")?.item(p.body)?;
        ensure!(b.flag("IsSolid")?, "Select a solid");
        let mut profiles = Profiles::new(app, &b)?;
        profiles.deadline = Instant::now() + std::time::Duration::from_secs(60);
        let edges = b.obj("Edges")?;
        let v = b.obj("Vertices")?;
        let vertices = ids
            .iter()
            .map(|&i| Ok((i, xyz(&v.item(i)?.obj("Point")?)?)))
            .collect::<Result<Vec<_>>>()?;
        let scan = Scan::new(&profiles, &b)?;
        let mut engine = Engine {
            edges,
            profiles: &profiles,
            scan,
            inputs: &p.edges,
            limits: Limits {
                intervals: n,
                tol,
                chord,
                extra: 4096,
                vertices,
            },
        };
        let mut data = refine_levels(&initial, delta, |k| engine.sweep(k))?;
        data["initial_scales"] = json!(initial);
        data["face_queries"] = json!(engine.scan.query_count());
        data["requested_scales"] = json!(p.scales);
        data["scale_tolerance"] = json!(delta);
        data["fraction_tolerance"] = json!(tol);
        data["extra_measurements"] = json!(4096 - engine.limits.extra);
        data["scope"] = json!(SCOPE);
        Ok(data)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn probe_interior_scale_tangency_between_two_clear_endpoints() -> Result<()> {
        let levels = seed_levels(&[2.2, 2.3], 2)?;
        assert_eq!(levels, [2.2, 2.25, 2.3]);
        assert!(seed_levels(&[1., 2., 3., 4.], 8).is_err());
        assert!(seed_levels(&[1., 2.], 0).is_err());
        let report = refine_levels(&levels, 0.0005, |k| {
            let mut issues = Flags::new();
            if k.hypot(2.25 - k) - k <= TOL {
                issues.insert("vertex:1:1".into());
            }
            Ok(Stage {
                scale: k,
                issues,
                indeterminate: Flags::new(),
                data: Value::Null,
            })
        })?;
        assert_eq!(report["initial_overlap_or_warning"], false);
        assert_eq!(report["transitions"][0]["enter"][0], "vertex:1:1");
        assert_eq!(report["transitions"][1]["exit"][0], "vertex:1:1");
        Ok(())
    }
    #[test]
    fn initial_overlap_exit_reentry_and_error_are_distinct() -> Result<()> {
        let report = refine_levels(&[1., 2., 3., 4.], 0.001, |k| {
            let mut issues = Flags::new();
            let mut indeterminate = Flags::new();
            if !(1.65..=2.6).contains(&k) && k < 3.5 {
                issues.insert("peer:1:2:3".into());
            }
            if k >= 3.5 {
                indeterminate.insert("unsolved:1".into());
            }
            Ok(Stage {
                scale: k,
                issues,
                indeterminate,
                data: Value::Null,
            })
        })?;
        assert_eq!(report["initial_overlap_or_warning"], true);
        let events = report["transitions"].as_array().unwrap();
        assert_eq!(events.len(), 3);
        for (row, t) in events.iter().zip([1.65, 2.6, 3.5]) {
            assert!(
                row["scales"][0].as_f64().unwrap() <= t
                    && row["scales"][1].as_f64().unwrap() >= t
                    && row["resolution_reached"] == true
            );
        }
        assert_eq!(events[2]["both_solved"], false);
        Ok(())
    }
}
