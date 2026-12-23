//! Offline topology, endpoint repair and independent tangency planning for 3D sketches.
//! A node is a shared point ID. Mere coordinate proximity never creates a connection.
use super::*;
use std::collections::{BTreeMap, BTreeSet};

request!(SpatialJoints {
    network:SpatialNetwork,
    /// Search radius for pairs of open endpoints. Default 0.1 mm. Zero selects exact coincidences.
    max_gap_mm:Option<f64>,
    /// Disjoint [keep, remove] pairs of original one-based open endpoints. Coordinates of keep win.
    merge_points:Option<Vec<[usize;2]>>,
    /// Include independent constraints at existing smooth, unbranched joints in the returned network.
    constrain_tangencies:Option<bool>
});

#[derive(Clone, Copy, Serialize, PartialEq, Eq, PartialOrd, Ord)]
#[serde(tag = "kind", content = "index", rename_all = "snake_case")]
enum Segment {
    Line(usize),
    Curve(usize),
    Ellipse(usize),
    ControlSpline(usize),
    #[serde(rename = "fit_spline")]
    Fit(usize),
}
use Segment::*;
#[derive(Clone, Copy)]
struct Edge {
    segment: Segment,
    ends: [usize; 2],
}
struct Graph {
    edges: Vec<Edge>,
    nodes: BTreeMap<usize, Vec<usize>>,
    isolated: Vec<Segment>,
}

impl Graph {
    fn new(net: &SpatialNetwork) -> Self {
        let mut edges = vec![];
        let mut isolated = vec![];
        for (j, &ends) in net.lines.iter().enumerate() {
            edges.push(Edge {
                segment: Line(j + 1),
                ends,
            });
        }
        for (j, curve) in net.curves().iter().enumerate() {
            let segment = Curve(j + 1);
            match *curve {
                SpatialCurveSpec::Arc { start, end, .. } => edges.push(Edge {
                    segment,
                    ends: [start, end],
                }),
                _ => isolated.push(segment),
            }
        }
        for (j, e) in net.ellipses().iter().enumerate() {
            if e.construction {
                continue;
            }
            let segment = Ellipse(j + 1);
            if let Some(a) = e.arc {
                edges.push(Edge {
                    segment,
                    ends: [a.start, a.end],
                });
            } else {
                isolated.push(segment);
            }
        }
        for (j, s) in net.splines().iter().enumerate() {
            if s.construction() {
                continue;
            }
            let segment = ControlSpline(j + 1);
            if s.closed() {
                isolated.push(segment);
            } else {
                let ids = s.points();
                edges.push(Edge {
                    segment,
                    ends: [ids[0], ids[ids.len() - 1]],
                });
            }
        }
        for (j, f) in net.fits().iter().enumerate() {
            if f.construction {
                continue;
            }
            let segment = Fit(j + 1);
            if f.closed {
                isolated.push(segment)
            } else {
                edges.push(Edge {
                    segment,
                    ends: [f.points[0], f.points[f.points.len() - 1]],
                });
            }
        }
        let mut nodes = BTreeMap::<usize, Vec<usize>>::new();
        for (j, e) in edges.iter().enumerate() {
            for p in e.ends {
                nodes.entry(p).or_default().push(j);
            }
        }
        Self {
            edges,
            nodes,
            isolated,
        }
    }
    fn open(&self) -> Vec<usize> {
        self.nodes
            .iter()
            .filter_map(|(&p, e)| (e.len() == 1).then_some(p))
            .collect()
    }
    fn gaps(&self, net: &SpatialNetwork, max: f64) -> Result<Vec<(f64, [usize; 2])>> {
        let mut gaps = vec![];
        let open = self.open();
        for (i, &a) in open.iter().enumerate() {
            for &b in &open[..i] {
                if self.nodes[&a] == self.nodes[&b] {
                    continue;
                }
                let gap = distance(net.point(a)?, net.point(b)?);
                if gap <= max {
                    gaps.push((gap, [b, a]));
                }
            }
        }
        gaps.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        Ok(gaps)
    }
    // Disconnected components can each produce one path only when no vertex branches.
    fn components(&self) -> Vec<Value> {
        let mut seen = HashSet::new();
        let mut result = vec![];
        for seed in self.nodes.keys().copied() {
            if seen.contains(&seed) {
                continue;
            }
            let mut stack = vec![seed];
            let mut open = BTreeSet::new();
            let mut branches = BTreeSet::new();
            let mut group = BTreeSet::new();
            while let Some(p) = stack.pop() {
                if !seen.insert(p) {
                    continue;
                }
                let incident = &self.nodes[&p];
                if incident.len() == 1 {
                    open.insert(p);
                }
                if incident.len() > 2 {
                    branches.insert(p);
                }
                for &j in incident {
                    if group.insert(j) {
                        stack.extend(self.edges[j].ends);
                    }
                }
            }
            let mut path = vec![];
            if branches.is_empty() {
                let mut p = open.first().copied().unwrap_or(seed);
                let mut previous = None;
                while path.len() < group.len() {
                    let Some(&j) = self.nodes[&p].iter().find(|&&k| Some(k) != previous) else {
                        break;
                    };
                    let edge = self.edges[j];
                    let reverse = edge.ends[1] == p;
                    let next = edge.ends[usize::from(!reverse)];
                    path.push(
                        json!({"segment":edge.segment,"from":p,"to":next,"reversed":reverse}),
                    );
                    previous = Some(j);
                    p = next;
                }
            }
            result.push(json!({"open_points":open,"branch_points":branches,
                "closed":branches.is_empty()&&open.is_empty(),"ordered":path,
                "segments":group.iter().map(|&j|self.edges[j].segment).collect::<Vec<_>>()}));
        }
        for s in &self.isolated {
            result.push(
                json!({"open_points":[],"branch_points":[],"closed":true,"segments":[s],
                "ordered":[{"segment":s,"reversed":false}]}),
            );
        }
        result
    }
}

impl Edge {
    // Unit tangent points away from the joint. The curvature vector is unchanged on reversal.
    fn jet(self, net: &SpatialNetwork, p: usize) -> Result<(P3, Option<P3>)> {
        let sign = if self.ends[0] == p { 1. } else { -1. };
        let (t, k) = match self.segment {
            Line(_) => (unit(net.delta(self.ends)?)?, Some([0.; 3])),
            Fit(_) => bail!("A fitted spline tangent requires native evaluation"),
            ControlSpline(i) => (
                unit(net.delta(splines::handle(net.open_controls(i)?, p))?)?,
                None,
            ),
            Curve(i) => {
                let f = net.frame(i)?;
                (
                    f.tangent(net, p)?,
                    Some(mul(sub(f.center, net.point(p)?), 1. / f.radius.powi(2))),
                )
            }
            Ellipse(i) => {
                let f = net.ellipse(i)?;
                let d = f.direction(net, p)?;
                let t = unit(d)?;
                let acc = sub(f.c, net.point(p)?);
                let k = mul(sub(acc, mul(t, dot(acc, t))), 1. / dot(d, d));
                let sweep = f.span(net)?.context("Expected arc")?.sweep;
                (mul(t, sweep.signum()), Some(k))
            }
        };
        Ok((mul(t, sign), k))
    }
}

fn joint_rule(a: Segment, b: Segment) -> SpatialRule {
    match (a.min(b), a.max(b)) {
        (Line(i), Line(j)) => Collinear { lines: [i, j] },
        (Line(line), Curve(curve)) => Tangent { line, curve },
        (Line(line), Ellipse(ellipse)) => TangentEllipse { line, ellipse },
        (Line(line), ControlSpline(spline)) => TangentSpline { line, spline },
        (Curve(i), Curve(j)) => TangentArcs { curves: [i, j] },
        (Curve(curve), Ellipse(ellipse)) => TangentEllipseArc { ellipse, curve },
        (Curve(curve), ControlSpline(spline)) => TangentSplineArc { curve, spline },
        (Ellipse(i), Ellipse(j)) => TangentEllipses { ellipses: [i, j] },
        (Ellipse(ellipse), ControlSpline(spline)) => TangentEllipseSpline { ellipse, spline },
        (ControlSpline(i), ControlSpline(j)) => TangentSplines { splines: [i, j] },
        _ => unreachable!("sorted segment pair"),
    }
}
impl Graph {
    fn joints(
        &self,
        net: &SpatialNetwork,
        mut basis: Basis,
    ) -> Result<(Vec<Value>, Vec<SpatialRule>)> {
        let mut out = vec![];
        let mut proposed = vec![];
        for (&p, edges) in &self.nodes {
            let &[i, j] = edges.as_slice() else { continue };
            let (a, b) = (self.edges[i], self.edges[j]);
            if matches!(a.segment, Fit(_)) || matches!(b.segment, Fit(_)) {
                let known = |edge: Edge| -> Result<_> {
                    if matches!(edge.segment, Fit(_)) {
                        Ok((None, None))
                    } else {
                        let (t, k) = edge.jet(net, p)?;
                        Ok((Some(t), k))
                    }
                };
                let (u, ku) = known(a)?;
                let (v, kv) = known(b)?;
                out.push(json!({"point":p,"point_mm":net.point(p)?,"segments":[a.segment,b.segment],
                    "bend_deg":null,"outgoing":[u,v],"curvature_per_mm":[ku,kv],"curvature_gap_per_mm":null,
                    "continuity":"unknown","g2":null,"constraint_status":"native_fit_tangent_required","suggestion":null}));
                continue;
            }
            let (u, ku) = a.jet(net, p)?;
            let (v, kv) = b.jet(net, p)?;
            let sine = length(cross(u, v));
            let cos = -dot(u, v);
            let angle = sine.atan2(cos).to_degrees();
            let gap = ku.zip(kv).map(|(x, y)| distance(x, y));
            let tangent = cos > 0. && sine <= 1e-8;
            let g2 = ku
                .zip(kv)
                .map(|(x, y)| tangent && distance(x, y) <= 1e-10 + 1e-8 * length(x).max(length(y)));
            let continuity = if sine > 1e-8 {
                "corner"
            } else if cos < 0. {
                "cusp"
            } else if g2 == Some(true) {
                "g2"
            } else {
                "g1"
            };
            let mut rule = None;
            let status = if !tangent {
                "not_smooth"
            } else if a.ends.iter().all(|x| b.ends.contains(x)) {
                "two_shared_ends"
            } else if proposed.len() + net.rules().len() >= 384 {
                "constraint_limit"
            } else {
                let candidate = joint_rule(a.segment, b.segment);
                if basis.insert(net.rows(candidate)?) {
                    proposed.push(candidate);
                    rule = Some(candidate);
                    "independent"
                } else {
                    "dependent"
                }
            };
            out.push(json!({"point":p,"point_mm":net.point(p)?,"segments":[a.segment,b.segment],"bend_deg":angle,
                "outgoing":[u,v],"curvature_per_mm":[ku,kv],"curvature_gap_per_mm":gap,
                "continuity":continuity,"g2":g2,"constraint_status":status,"suggestion":rule}));
        }
        Ok((out, proposed))
    }
}

impl SpatialNetwork {
    fn preserve_point(&self, p: usize) -> Result<()> {
        for e in self.ellipses() {
            ensure!(
                !(e.linked && e.arc.is_some_and(|a| [a.start, a.end].contains(&p))),
                "Cannot move linked point {p}"
            );
        }
        for (i, &r) in self.rules().iter().enumerate() {
            let locked = match r {
                Ground { point } => point == p,
                GroundLine { line } => self.ends(line)?.contains(&p),
                GroundCurve { curve } => self.frame(curve)?.ends.is_some_and(|e| e.contains(&p)),
                GroundEllipse { ellipse } => index(self.ellipses(), ellipse)?
                    .arc
                    .is_some_and(|a| [a.start, a.end].contains(&p)),
                GroundFitHandle { spline, point } => {
                    *index(&index(self.fits(), spline)?.points, point)? == p
                }
                GroundFitSpline { spline } => index(self.fits(), spline)?.points.contains(&p),
                GroundSpline { spline } => index(self.splines(), spline)?.points().contains(&p),
                _ => false,
            };
            ensure!(!locked, "Point {p} is fixed by constraint {}", i + 1);
        }
        Ok(())
    }
    fn measurements(&self) -> Result<Vec<(usize, f64, f64)>> {
        let mut out = vec![];
        for (i, &rule) in self.rules().iter().enumerate() {
            let mut tol = FIT;
            let value = match rule {
                Length { line } => length(self.delta(self.ends(line)?)?),
                Distance { points } => length(self.delta(points)?),
                DistanceX { point } => self.point(point)?[0],
                DistanceY { point } => self.point(point)?[1],
                DistanceZ { point } => self.point(point)?[2],
                Radius { curve } => self.frame(curve)?.radius,
                Angle { lines: [a, b] } => {
                    let u = unit(self.delta(self.ends(a)?)?)?;
                    let v = unit(self.delta(self.ends(b)?)?)?;
                    tol = 1e-9;
                    length(cross(u, v)).atan2(dot(u, v))
                }
                _ => continue,
            };
            out.push((i + 1, value, tol));
        }
        Ok(out)
    }
    fn remap(&mut self, pairs: &[[usize; 2]]) -> Result<Vec<usize>> {
        let mut removed = BTreeMap::new();
        for &[keep, drop] in pairs {
            if self.point(keep)? != self.point(drop)? {
                self.preserve_point(drop)?;
            }
            removed.insert(drop, keep);
        }
        let mut retained = vec![];
        let mut ids = vec![0; self.points_mm.len()];
        for (i, &p) in self.points_mm.iter().enumerate() {
            if !removed.contains_key(&(i + 1)) {
                retained.push(p);
                ids[i] = retained.len();
            }
        }
        for (drop, keep) in removed {
            ids[drop - 1] = ids[keep - 1];
        }
        // All original indices were checked before remapping. Never use the
        // compacted indices to look up another input pair.
        let map = |i: &mut usize| {
            *i = ids[*i - 1];
        };
        self.points_mm = retained;
        for line in &mut self.lines {
            line.iter_mut().for_each(map);
        }
        for c in self.curves.iter_mut().flatten() {
            if let SpatialCurveSpec::Arc { start, end, .. } = c {
                map(start);
                map(end);
            }
        }
        for e in self.ellipses.iter_mut().flatten() {
            if let Some(a) = &mut e.arc {
                map(&mut a.start);
                map(&mut a.end);
            }
        }
        for f in self.fit_splines.iter_mut().flatten() {
            f.points.iter_mut().for_each(map);
        }
        for s in self.control_splines.iter_mut().flatten() {
            s.points_mut().iter_mut().for_each(map);
        }
        for r in self.constraints.iter_mut().flatten() {
            *r = r.remap_points(&ids)?;
        }
        Ok(ids)
    }
    fn repeated_points(&self) -> Vec<[usize; 2]> {
        let mut out = vec![];
        for (i, &p) in self.points_mm.iter().enumerate() {
            for (j, &q) in self.points_mm[..i].iter().enumerate() {
                if distance(p, q) <= FIT {
                    out.push([j + 1, i + 1]);
                }
            }
        }
        out
    }
    pub(super) fn snapshot(&self) -> Value {
        json!({"points_mm":self.points_mm,"lines":self.lines,"curves":self.curves(),"ellipses":self.ellipses(),"control_splines":self.splines(),"fit_splines":self.fits(),"constraints":self.rules()})
    }
}
impl SpatialRule {
    pub(super) fn remap_points(mut self, ids: &[usize]) -> Result<Self> {
        match &mut self {
            Ground { point }
            | DistanceX { point }
            | DistanceY { point }
            | DistanceZ { point }
            | OnCurve { point, .. }
            | OnLine { point, .. }
            | OnEllipse { point, .. }
            | Midpoint { point, .. } => *point = *index(ids, *point)?,
            Distance { points } => {
                for point in points {
                    *point = *index(ids, *point)?;
                }
            }
            _ => {}
        }
        Ok(self)
    }
}

pub(super) struct JointPlan {
    pub network: SpatialNetwork,
    pub point_map: Vec<usize>,
    pub added: Vec<SpatialRule>,
    pub report: Value,
}
impl SpatialJoints {
    pub fn plan(self) -> Result<Value> {
        Ok(self.prepare()?.report)
    }
    pub(super) fn prepare(self) -> Result<JointPlan> {
        let mut net = self.network;
        let max = self.max_gap_mm.unwrap_or(0.1);
        ensure!(
            (0.0..=100000.).contains(&max),
            "Use a gap from 0 to 100000 mm"
        );
        let pairs = self.merge_points.unwrap_or_default();
        ensure!(pairs.len() <= 32, "At most 32 endpoint pairs");
        let (mut basis, _, _) = net.geometry(true)?;
        for (j, &r) in net.rules().iter().enumerate() {
            for row in net
                .rows(r)
                .with_context(|| format!("Input constraint {}", j + 1))?
            {
                basis.insert(vec![row]);
            }
        }
        let before_dof = net.n() - basis.0.len();
        let before = Graph::new(&net);
        let gaps = before.gaps(&net, max)?;
        let mut touched = HashSet::new();
        let mut moved = vec![];
        for &[a, b] in &pairs {
            ensure!(
                touched.insert(a) && touched.insert(b),
                "Use disjoint merge pairs"
            );
            ensure!(
                gaps.iter().any(|(_, p)| *p == [a.min(b), a.max(b)]),
                "Points {a} and {b} must be open ends of distinct segments within max_gap_mm"
            );
            let delta = net.delta([b, a])?;
            moved.push(json!({"keep":a,"remove":b,"delta_mm":delta,"gap_mm":length(delta)}));
        }
        let dimensions = net.measurements()?;
        let mapping = net.remap(&pairs)?;
        if !pairs.is_empty() {
            (basis, _, _) = net
                .geometry(true)
                .context("Invalid geometry after merging endpoints")?;
            for (j, &rule) in net.rules().iter().enumerate() {
                let rows = net
                    .rows(rule)
                    .with_context(|| format!("Merge invalidates constraint {}", j + 1))?;
                ensure!(
                    basis.insert(rows),
                    "Dependent constraint {} after merge",
                    j + 1
                );
            }
            for ((i, a, tol), (_, b, _)) in dimensions.into_iter().zip(net.measurements()?) {
                ensure!((a - b).abs() <= tol, "Merge changes driving dimension {i}");
            }
        }
        let duplicates = net.repeated_points();
        let graph = Graph::new(&net);
        let dof = net.n() - basis.0.len();
        let (joints, proposed) = graph.joints(&net, basis)?;
        let apply = self.constrain_tangencies.unwrap_or(false);
        if apply {
            net.constraints
                .get_or_insert_default()
                .extend_from_slice(&proposed);
        }
        let mut result = json!({"original_open_points":before.open(),"open_points":graph.open(),
            "max_gap_mm":max,"original_gap_count":gaps.len(),
            "original_gaps":gaps.iter().take(128).map(|(gap,ids)|json!({"points":ids,"gap_mm":gap})).collect::<Vec<_>>(),
            "merges":moved,"point_map":mapping,"components":graph.components(),"joints":joints,
            "remaining_coincident_points":duplicates,
            "original_dof":before_dof,"after_merge_dof":dof,
            "suggestions":proposed,"added_constraints":if apply{proposed.len()}else{0},
            "network":Value::Null,"can_create":false});
        if duplicates.is_empty() {
            let solved = net.solve()?;
            let conflict = net.check_linked_ends().err().map(|e| e.to_string());
            result["can_create"] = json!(solved.dependent.is_empty() && conflict.is_none());
            result["link_conflict"] = json!(conflict);
            result["degrees_of_freedom"] = json!(solved.dof);
            result["dependent_constraints"] = json!(solved.dependent);
            result["network"] = net.snapshot();
        }
        Ok(JointPlan {
            network: net,
            point_map: mapping,
            added: if apply { proposed } else { vec![] },
            report: result,
        })
    }
}
