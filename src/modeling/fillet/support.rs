//! Local planar support. Translate a tangent parallel to the selected edge,
//! following straight and curved end legs until the first boundary or topology event.
pub(super) mod clearance;
mod guides;
pub(super) mod offset;
mod rim;
use guides::{Band, Guides};
pub(super) mod rolling;
mod window;
use super::*;
use rim::Rim;
use std::collections::{HashMap, hash_map::Entry};
use std::time::{Duration, Instant};

const EPS: f64 = 1e-7;
const SAG: f64 = 1e-4;
enum Shape {
    Line([P3; 2]),
    Circle(P3, f64),
    Strokes(Vec<P3>),
}
struct Boundary {
    key: i32,
    index: Option<i32>,
    inner: bool,
    shape: Shape,
}
struct Profile {
    normal: P3,
    key: i32,
    index: Option<i32>,
    holes: usize,
    edges: Vec<Boundary>,
}
pub(super) struct Profiles {
    geo: Obj,
    faces: HashMap<i32, Profile>,
    edge_map: HashMap<i32, i32>,
    face_map: HashMap<i32, i32>,
    deadline: Instant,
    remaining: usize,
}
impl Profiles {
    pub fn new(app: &Obj, body: &Obj) -> Result<Self> {
        let lookup = |name| -> Result<HashMap<i32, i32>> {
            let all = body.obj(name)?;
            if all.int("Count")? > 20000 {
                return Ok(HashMap::new());
            }
            select::by_key(&all)
        };
        Ok(Self {
            geo: app.obj("TransientGeometry")?,
            faces: HashMap::new(),
            edge_map: lookup("Edges")?,
            face_map: lookup("Faces")?,
            deadline: Instant::now() + Duration::from_secs(30),
            remaining: 1_000_000,
        })
    }
    pub fn strip(&mut self, f: &Obj, key: i32, ends: [P3; 2]) -> Result<Support> {
        self.profile(f)?.sweep(key, ends).map(Support::Straight)
    }
    fn profile(&mut self, f: &Obj) -> Result<&Profile> {
        ensure!(Instant::now() < self.deadline, "Support scan time limit");
        let face = f.int("TransientKey")?;
        let profile = match self.faces.entry(face) {
            Entry::Occupied(p) => p.into_mut(),
            Entry::Vacant(slot) => {
                ensure!(
                    f.int("SurfaceType")? == 5890,
                    "Requires two planar supports"
                );
                let loops = f.obj("EdgeLoops")?;
                let count = loops.int("Count")?;
                ensure!(
                    (1..=1024).contains(&count),
                    "Too many or missing support loops"
                );
                let mut edges = vec![];
                let mut holes = 0;
                for i in 1..=count {
                    let ring = loops.item(i)?;
                    let inner = !ring.flag("IsOuterEdgeLoop")?;
                    holes += usize::from(inner);
                    let all = ring.obj("Edges")?;
                    let n = all.int("Count")?;
                    ensure!(
                        n > 0 && edges.len() + n as usize <= 4096,
                        "Use supports with 1..4096 boundary edges"
                    );
                    for j in 1..=n {
                        ensure!(Instant::now() < self.deadline, "Support scan time limit");
                        let edge = all.item(j)?;
                        let id = edge.int("TransientKey")?;
                        let shape = match edge.int("GeometryType")? {
                            5123 => Shape::Line(vertices(&edge)?),
                            5124 => {
                                let g = edge.obj("Geometry")?;
                                let radius = g.number("Radius")? * 10.;
                                ensure!(
                                    radius.is_finite() && radius > EPS,
                                    "Degenerate circular boundary"
                                );
                                Shape::Circle(xyz(&g.obj("Center")?)?, radius)
                            }
                            _ => {
                                let eval = edge.obj("Evaluator")?;
                                let [a, b] = eval.out_numbers::<2>("GetParamExtents")?;
                                let points = eval.strokes_mm(a, b, SAG)?;
                                self.remaining = self
                                    .remaining
                                    .checked_sub(points.len())
                                    .context("Support stroke budget exceeded")?;
                                Shape::Strokes(points)
                            }
                        };
                        edges.push(Boundary {
                            key: id,
                            index: self.edge_map.get(&id).copied(),
                            inner,
                            shape,
                        });
                    }
                }
                slot.insert(Profile {
                    normal: normal(f)?,
                    key: face,
                    index: self.face_map.get(&face).copied(),
                    holes,
                    edges,
                })
            }
        };
        Ok(profile)
    }
}

#[derive(Clone, Copy)]
struct Frame {
    a: P3,
    u: P3,
    v: P3,
    len: f64,
}
impl Frame {
    fn point(&self, p: P3) -> P2 {
        let d = sub(p, self.a);
        [dot(d, self.u), dot(d, self.v)]
    }
    fn world(&self, [x, y]: P2) -> P3 {
        std::array::from_fn(|k| self.a[k] + x * self.u[k] + y * self.v[k])
    }
}
#[derive(Clone, Copy)]
struct Wedge {
    frame: Frame,
    slopes: P2,
}
impl Wedge {
    fn span(&self, y: f64) -> P2 {
        [self.slopes[0] * y, self.frame.len + self.slopes[1] * y]
    }
    fn planes(&self, [x, y]: P2) -> [f64; 3] {
        let [left, right] = self.span(y);
        [y, x - left, right - x]
    }
    fn segment(&self, a: P2, b: P2, sag: f64) -> Option<P2> {
        let mut lo = 0_f64;
        let mut hi = 1_f64;
        let pad = [
            sag,
            sag * self.slopes[0].hypot(1.),
            sag * self.slopes[1].hypot(1.),
        ];
        for ((p, q), e) in self.planes(a).into_iter().zip(self.planes(b)).zip(pad) {
            // Endpoints on the clipping plane can round a few ulps
            // outside. Keep that endpoint, not the entire outside span.
            let snap = |d: f64| if (-EPS..=0.).contains(&d) { 0. } else { d };
            let (p, q) = (snap(p + e), snap(q + e));
            if p < 0. && q < 0. {
                return None;
            }
            if p < 0. && q >= 0. {
                lo = lo.max(p / (p - q))
            }
            if q < 0. && p >= 0. {
                hi = hi.min(p / (p - q))
            }
        }
        if lo > hi + 1e-10 {
            return None;
        }
        let t = if a[1] < b[1] { lo } else { hi };
        Some([
            a[0] + t * (b[0] - a[0]),
            (a[1] + t * (b[1] - a[1]) - sag).max(0.),
        ])
    }
    fn circle(&self, [x, y]: P2, r: f64) -> Option<P2> {
        // A constrained minimum is either the low point or an intersection
        // with a leg. Include tangencies and disks spanning the base.
        let mut choices = vec![[x, y - r]];
        let s = x.clamp(0., self.frame.len);
        if (s - x).hypot(y) <= r + EPS {
            return Some([s, 0.]);
        }
        for (a, m) in [0., self.frame.len].into_iter().zip(self.slopes) {
            let scale = m.hypot(1.);
            let offset = (x - a - y * m) / scale;
            if offset.abs() > r + EPS {
                continue;
            }
            let center = y + offset * m / scale;
            let dy = ((r - offset) * (r + offset)).max(0.).sqrt() / scale;
            for h in [center - dy, center + dy] {
                choices.push([a + m * h, h]);
            }
        }
        choices
            .into_iter()
            .filter(|p| self.planes(*p).into_iter().all(|z| z >= -EPS))
            .min_by(|p, q| p[1].total_cmp(&q[1]))
    }
}

struct Event {
    point: P2,
    edge: Option<i32>,
    key: i32,
    inner: bool,
    kind: &'static str,
}
pub(super) struct Strip {
    face: i32,
    index: Option<i32>,
    holes: usize,
    wedge: Wedge,
    guides: Guides,
    event: Event,
    reflex: [bool; 2],
    pub width: f64,
    approx: bool,
}
impl Profile {
    // Count crossings on both rays through an interior point of the selected
    // segment. Material is on the side with an odd number of other crossings,
    // including when the source itself borders a cutout.
    fn direction(&self, frame: Frame, key: i32) -> Result<f64> {
        for part in [0.5, 0.237, 0.783] {
            let x = part * frame.len;
            if let Ok(side) = self.crossings(frame, key, x, 0) {
                return Ok(side);
            }
        }
        bail!("Cannot determine material side")
    }
    fn crossings(&self, frame: Frame, key: i32, x: f64, negative: usize) -> Result<f64> {
        let mut count = [negative, 0];
        let mut uncertain = false;
        for e in &self.edges {
            if e.key == key {
                continue;
            }
            let mut line = |a: P3, b: P3, sag: f64| {
                let [a, b] = [frame.point(a), frame.point(b)];
                let v = [b[0] - a[0], b[1] - a[1]];
                let d = v[0] * v[0] + v[1] * v[1];
                let f = if d > 0. {
                    (((x - a[0]) * v[0] - a[1] * v[1]) / d).clamp(0., 1.)
                } else {
                    0.
                };
                if (a[0] + f * v[0] - x).hypot(a[1] + f * v[1]) <= sag + EPS {
                    uncertain = true
                }
                if (a[0] > x) != (b[0] > x) {
                    let y = a[1] + (x - a[0]) * v[1] / v[0];
                    count[usize::from(y > 0.)] += 1;
                }
            };
            match &e.shape {
                Shape::Line([a, b]) => line(*a, *b, 0.),
                Shape::Strokes(p) => {
                    for w in p.windows(2) {
                        line(w[0], w[1], SAG)
                    }
                }
                Shape::Circle(c, r) => {
                    let [u, v] = frame.point(*c);
                    let d = (x - u).abs();
                    if d < *r {
                        let h = ((r - d) * (r + d)).sqrt();
                        for side in [v - h, v + h] {
                            count[usize::from(side > 0.)] += 1
                        }
                    }
                }
            }
        }
        if !uncertain && count[0] % 2 != count[1] % 2 {
            return Ok(if count[1] % 2 == 1 { 1. } else { -1. });
        }
        bail!("Ambiguous support crossings")
    }
    fn sweep(&self, key: i32, ends: [P3; 2]) -> Result<Strip> {
        let [a, b] = ends;
        let u = unit(sub(b, a))?;
        let mut frame = Frame {
            a,
            u,
            v: unit(cross(self.normal, u))?,
            len: distance(a, b),
        };
        ensure!(frame.len > 2. * EPS, "Degenerate edge");
        let mut legs = [None; 2];
        let mut source = 0;
        let mut approx = false;
        for e in &self.edges {
            if e.key == key {
                source += 1;
                continue;
            }
            let pair = match &e.shape {
                Shape::Line(v) => *v,
                Shape::Circle(..) => continue,
                Shape::Strokes(points) => {
                    approx = true;
                    ensure!(points.len() >= 2, "Insufficient boundary strokes");
                    [points[0], points[points.len() - 1]]
                }
            };
            for (i, &end) in ends.iter().enumerate() {
                for (j, &point) in pair.iter().enumerate() {
                    if distance(point, end) <= EPS {
                        ensure!(
                            legs[i].replace((e, j)).is_none(),
                            "Non-manifold support corner"
                        );
                    }
                }
            }
        }
        ensure!(source == 1, "Missing or repeated source edge");
        let sign = self.direction(frame, key)?;
        frame.v = frame.v.map(|x| x * sign);
        let mut wedge = Wedge {
            frame,
            slopes: [0.; 2],
        };
        let mut guides = Guides::default();
        let mut reflex = [false; 2];
        let mut event = None::<Event>;
        let mut offer = |edge: &Boundary, p: P2, kind: &'static str| {
            if event.as_ref().is_none_or(|old| {
                p[1] < old.point[1] - EPS
                    || ((p[1] - old.point[1]).abs() <= EPS && old.kind == "leg_end")
            }) {
                event = Some(Event {
                    point: p,
                    edge: edge.index,
                    key: edge.key,
                    inner: edge.inner,
                    kind,
                })
            }
        };
        let mut skip = vec![key];
        let mut cap = f64::INFINITY;
        let mut curved = false;
        for (i, leg) in legs.iter().enumerate() {
            let (leg, j) = leg.context("Missing end of the support")?;
            if let Shape::Line(points) = &leg.shape {
                let [x, y] = frame.point(points[1 - j]);
                skip.push(leg.key);
                if y > EPS {
                    let slope = (x - if i == 0 { 0. } else { frame.len }) / y;
                    ensure!(slope.abs() < 1e6, "Nearly collinear end leg");
                    wedge.slopes[i] = slope;
                    cap = cap.min(y);
                    offer(leg, [x, y], "leg_end");
                } else {
                    reflex[i] = true;
                }
            } else if let Some(p) = guides.follow(frame, i, leg, j == 1)? {
                curved = true;
                cap = cap.min(p[1]);
                offer(leg, p, "curve_leg_end");
            } else {
                reflex[i] = true;
            }
        }
        let collapse = if curved {
            guides.build(wedge, cap)?
        } else {
            let closing = wedge.slopes[0] - wedge.slopes[1];
            if closing > 0. && frame.len / closing < cap {
                let y = frame.len / closing;
                Some([wedge.slopes[0] * y, y])
            } else {
                None
            }
        };
        if let Some(p) = collapse {
            // A reflex endpoint supplies only a normal section. The
            // physical edge at the witness belongs to the other leg.
            offer(
                legs[usize::from(reflex[0])].unwrap().0,
                p,
                "leg_convergence",
            );
        }
        for e in &self.edges {
            if skip.contains(&e.key) {
                continue;
            }
            match &e.shape {
                Shape::Line([a, b]) => {
                    if let Some(p) = guides.segment(wedge, frame.point(*a), frame.point(*b), 0.) {
                        offer(e, p, "line")
                    }
                }
                Shape::Circle(c, r) => {
                    if let Some(p) = guides.circle(wedge, frame.point(*c), *r) {
                        offer(e, p, "circle")
                    }
                }
                Shape::Strokes(points) => {
                    for (j, pair) in points.windows(2).enumerate() {
                        if !guides.used(e.key, j)
                            && let Some(p) = guides.segment(
                                wedge,
                                frame.point(pair[0]),
                                frame.point(pair[1]),
                                SAG,
                            )
                        {
                            offer(e, p, "curve_bound")
                        }
                    }
                }
            }
        }
        let event = event.context("No boundary in the support strip")?;
        let width = event.point[1];
        ensure!(
            width.is_finite() && width > EPS,
            "No measurable support clearance"
        );
        guides.truncate(width);
        Ok(Strip {
            guides,
            face: self.key,
            index: self.index,
            holes: self.holes,
            wedge,
            event,
            reflex,
            width,
            approx,
        })
    }
}

// Clip two finite support footprints in model space. On this polygon
// minimize max(depth_a / rate_a, depth_b / rate_b). Each term is affine,
// so examine vertices and edge crossings of the equal-arrival line.
fn clip(points: &[P3], signed: impl Fn(P3) -> f64) -> Vec<P3> {
    let mut out = vec![];
    for (&a, &b) in points.iter().zip(points.iter().cycle().skip(1)) {
        let (x, y) = (signed(a), signed(b));
        if x >= -1e-9 {
            out.push(a)
        }
        if (x < -1e-9) != (y < -1e-9) {
            let t = (x / (x - y)).clamp(0., 1.);
            out.push(std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t))
        }
    }
    out
}
struct Meeting {
    scale: f64,
    point: P3,
    peer: i32,
    parallel: bool,
    rate: f64,
}
struct Capacity {
    limit: f64,
    meeting: Option<Meeting>,
    rate: f64,
}
impl Capacity {
    fn margin(&self, requested: f64) -> f64 {
        let rate = self.rate
            + self
                .meeting
                .as_ref()
                .filter(|m| m.parallel)
                .map_or(0., |m| m.rate);
        (self.limit - requested) * rate
    }
    fn info(&self) -> Value {
        match &self.meeting {
            Some(m) => json!({"edge":m.peer,"point_mm":m.point,"parallel":m.parallel}),
            None => Value::Null,
        }
    }
}
impl Strip {
    fn meeting(&self, other: &Self, rates: [f64; 2], peer: i32) -> Option<Meeting> {
        if self.face != other.face {
            return None;
        }
        let (a, b) = (self.wedge, other.wedge);
        let base = |f: Frame| [f.a, f.world([f.len, 0.])];
        if base(a.frame)
            .iter()
            .any(|&p| base(b.frame).iter().any(|&q| distance(p, q) <= EPS))
        {
            return None;
        }
        let flat_a = [Band::flat(a, self.width)];
        let flat_b = [Band::flat(b, other.width)];
        let first = if self.guides.bands.is_empty() {
            &flat_a[..]
        } else {
            &self.guides.bands
        };
        let second = if other.guides.bands.is_empty() {
            &flat_b[..]
        } else {
            &other.guides.bands
        };
        let mut best = None::<Meeting>;
        for one in first {
            if best.as_ref().is_some_and(|m| one.y >= rates[0] * m.scale) {
                break;
            }
            let quad = one.points();
            let ds = quad.map(|p| b.frame.point(p)[1]);
            let lo = ds.into_iter().fold(f64::INFINITY, f64::min);
            let hi = ds.into_iter().fold(f64::NEG_INFINITY, f64::max);
            let start = second.partition_point(|c| c.end() < lo - EPS);
            for two in &second[start..] {
                if two.y > hi + EPS || best.as_ref().is_some_and(|m| two.y >= rates[1] * m.scale) {
                    break;
                }
                if let Some(m) = Self::cell_contact(quad, *one, *two, rates, peer)
                    && best.as_ref().is_none_or(|old| m.scale < old.scale)
                {
                    best = Some(m);
                }
            }
        }
        best
    }
    fn cell_contact(quad: [P3; 4], one: Band, two: Band, rates: P2, peer: i32) -> Option<Meeting> {
        let (a, b) = (one.w, two.w);
        let mut poly = quad.to_vec();
        for j in 0..3 {
            poly = clip(&poly, |p| b.planes(b.frame.point(p))[j]);
        }
        poly = clip(&poly, |p| two.height - b.frame.point(p)[1]);
        let times = |p: P3| {
            [
                (one.y + a.frame.point(p)[1].max(0.)) / rates[0],
                (two.y + b.frame.point(p)[1].max(0.)) / rates[1],
            ]
        };
        let mut found = None::<Meeting>;
        let mut visit = |point| {
            let [x, y] = times(point);
            let scale = x.max(y);
            if found.as_ref().is_none_or(|m| scale < m.scale) {
                found = Some(Meeting {
                    scale,
                    point,
                    peer,
                    parallel: dot(a.frame.v, b.frame.v) < -1. + 1e-10,
                    rate: rates[1],
                })
            }
        };
        for (&p, &q) in poly.iter().zip(poly.iter().cycle().skip(1)) {
            visit(p);
            let [x, y] = times(p);
            let [u, v] = times(q);
            let (dp, dq) = (x - y, u - v);
            if dp * dq < 0. {
                let t = dp / (dp - dq);
                visit(std::array::from_fn(|i| p[i] + (q[i] - p[i]) * t))
            }
        }
        found
    }
    fn details(&self) -> Value {
        let e = &self.event;
        json!({
            "support_kind":"planar_strip",
            "face":self.index,"face_key":self.face,"inner_loops":self.holes,"width_mm":self.width,
            "inward_direction":self.wedge.frame.v,"normal_section_ends":self.reflex,
            "end_guides":self.guide_info(),"leg_slopes":self.guides.bands.first().map_or(self.wedge.slopes,|b|b.w.slopes),"boundary_kind":e.kind,
            "boundary_edge":e.edge,"boundary_key":e.key,"inner_boundary":e.inner,
            "boundary_point_mm":self.wedge.frame.world(e.point),
            "curve_tolerance_mm":if self.approx{SAG}else{0.}
        })
    }
}

pub(super) enum Support {
    Straight(Strip),
    Round(Rim),
}
impl Support {
    fn face_id(&self) -> i32 {
        match self {
            Self::Straight(s) => s.face,
            Self::Round(r) => r.face_id(),
        }
    }
    fn width(&self) -> f64 {
        match self {
            Self::Straight(s) => s.width,
            Self::Round(r) => r.width,
        }
    }
    fn meeting(&self, other: &Self, rates: [f64; 2], peer: i32) -> Option<Meeting> {
        match (self, other) {
            (Self::Straight(a), Self::Straight(b)) => a.meeting(b, rates, peer),
            (Self::Round(a), Self::Round(b)) => a.meeting(b, rates, peer),
            (Self::Round(a), Self::Straight(b)) => a.with_line(b, rates, peer),
            (Self::Straight(a), Self::Round(b)) => {
                let mut m = b.with_line(a, [rates[1], rates[0]], peer)?;
                m.rate = rates[1];
                Some(m)
            }
        }
    }
    fn capacity(
        &self,
        own: i32,
        all: &BTreeMap<i32, Candidate>,
        rates: &BTreeMap<i32, [f64; 2]>,
        k: usize,
    ) -> Capacity {
        let rate = rates[&own][k];
        let mut cap = Capacity {
            limit: self.width() / rate,
            rate,
            meeting: None,
        };
        for (&key, c) in all {
            if key == own {
                continue;
            }
            for side in &c.strips {
                if let Some(m) = self.meeting(side, [rate, rates[&key][k]], c.index)
                    && m.scale < cap.limit
                {
                    cap.limit = m.scale;
                    cap.meeting = Some(m)
                }
            }
        }
        cap
    }
    pub fn report(
        &self,
        own: i32,
        all: &BTreeMap<i32, Candidate>,
        selected: &BTreeMap<i32, i32>,
        rates: &BTreeMap<i32, [f64; 2]>,
        radius: Option<f64>,
        reports: &rolling::Reports,
    ) -> (Value, f64) {
        let hi = self.capacity(own, all, rates, 1);
        let (mut row, opposite) = match self {
            Self::Straight(s) => (
                s.details(),
                matches!(s.event.kind, "line" | "circle").then_some(s.event.key),
            ),
            Self::Round(r) => (r.details(), r.opposite()),
        };
        let peer = opposite.and_then(|id| selected.get(&id));
        let mixed = &reports.mixed;
        let edge = all[&own].index;
        let face = self.face_id();
        let unknown = peer.is_some_and(|&idx| {
            !mixed.resolved.contains(&idx)
                || reports
                    .unchecked
                    .binary_search(&[edge.min(idx), edge.max(idx)])
                    .is_ok()
        }) && opposite.is_some_and(|id| !all.contains_key(&id));
        let pick = |cap: &Capacity, k: usize| {
            if let Some(m) = mixed.events.get(&(edge, face, k))
                && m.limit <= cap.limit
            {
                (m.limit, m.detail.clone(), m.remaining)
            } else {
                (
                    cap.limit,
                    cap.info(),
                    Some(cap.margin(radius.unwrap_or(1.))),
                )
            }
        };
        let (limit, detail, margin) = pick(&hi, 1);
        row["opposite_selected_edge"] = json!(peer);
        row["opposite_unresolved"] = json!(unknown);
        row["first_peer_contact"] = detail;
        if let Self::Round(rim) = self
            && rim.is_full()
        {
            if let Some(r) = radius {
                row["tangent_ring"] = rim.tangent_ring(hi.rate * r);
            } else {
                row["control_tangent_rings"] = json!(rates[&own].map(|s| rim.tangent_ring(s)));
            }
        }
        if let Self::Straight(strip) = self {
            let section = |y: f64| {
                if y > strip.width + EPS {
                    return Value::Null;
                }
                let [l, r] = strip.span(y);
                json!({"depth_mm":y,"length_mm":(r-l).max(0.),"ends_mm":([l,r].map(|x|strip.wedge.frame.world([x,y])))})
            };
            if let Some(r) = radius {
                row["tangent_section"] = section(hi.rate * r);
            } else {
                row["control_tangent_sections"] = json!(rates[&own].map(section));
            }
        }
        if radius.is_some() {
            row["limit_mm"] = json!(limit);
            row["remaining_mm"] = json!(margin);
        } else {
            let lo = self.capacity(own, all, rates, 0);
            let (lo_limit, lo_detail, lo_margin) = pick(&lo, 0);
            row["clearance_range_mm"] = json!(
                margin
                    .zip(lo_margin)
                    .filter(|_| !unknown)
                    .map(|(x, y)| [x.min(y), x.max(y)])
            );
            row["control_scale_limits"] = json!((!unknown).then_some([limit, lo_limit]));
            row["min_control_peer_contact"] = lo_detail;
        }
        (row, limit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn profile() -> Profile {
        Profile {
            normal: [0., 0., 1.],
            key: 1,
            index: Some(1),
            holes: 0,
            edges: vec![],
        }
    }
    fn polygon(face: &mut Profile, points: &[P3], inner: bool) {
        for (&a, &b) in points.iter().zip(points.iter().cycle().skip(1)) {
            let key = face.edges.len() as i32 + 1;
            face.edges.push(Boundary {
                key,
                index: Some(key),
                inner,
                shape: Shape::Line([a, b]),
            });
        }
        face.holes += usize::from(inner);
    }
    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-7, "{a} != {b}")
    }
    #[test]
    fn trapezoid_holes_under_rotation() -> Result<()> {
        for i in 0..120 {
            let (s, c) = (0.192 * i as f64).sin_cos();
            let (v, u) = (0.784 * i as f64).sin_cos();
            let pos = |x: f64, y: f64| {
                [
                    100. + x * c - y * s * u,
                    32. + x * s + y * c * u,
                    -35. + y * v,
                ]
            };
            let mut p = profile();
            p.normal = [s * v, -c * v, u].map(|x| if i % 2 == 0 { x } else { -x });
            let pts = [pos(0., 0.), pos(20., 0.), pos(28., 12.), pos(4., 12.)];
            polygon(&mut p, &pts, false);
            let y = 3. + i as f64 * 0.05;
            p.edges.push(Boundary {
                key: 5,
                index: Some(5),
                inner: true,
                shape: Shape::Circle(pos(10., y), 1.2),
            });
            for pair in [[pts[0], pts[1]], [pts[1], pts[0]]] {
                let side = p.sweep(1, pair)?;
                near(side.width, y - 1.2);
                assert_eq!(side.event.kind, "circle");
                near(
                    distance(side.wedge.frame.world(side.event.point), pos(10., y - 1.2)),
                    0.,
                );
            }
        }
        Ok(())
    }
    #[test]
    fn concavity_inner_loop_and_obstruction() -> Result<()> {
        let mut f = profile();
        let q = |x, y| [x, y, 0.];
        let pts = [
            q(0., 0.),
            q(25., 0.),
            q(25., 18.),
            q(15., 18.),
            q(15., 8.),
            q(13., 8.),
            q(13., 18.),
            q(0., 18.),
        ];
        polygon(&mut f, &pts, false);
        near(f.sweep(1, [pts[0], pts[1]])?.width, 8.);
        let inner = [q(3., 5.), q(7., 5.), q(7., 8.), q(3., 8.)];
        polygon(&mut f, &inner, true);
        let bottom = f.sweep(1, [pts[0], pts[1]])?;
        near(bottom.width, 5.);
        assert!(bottom.event.inner);
        let lip = f.sweep(9, [inner[1], inner[0]])?;
        near(lip.width, 5.);
        assert_eq!(lip.reflex, [true, true]);
        let hit = bottom.meeting(&lip, [2., 3.], 9).unwrap();
        near(hit.scale, 1.);
        near(hit.point[1], 2.);
        assert!(hit.parallel);
        let upper = f.sweep(11, [inner[2], inner[3]])?;
        assert!(bottom.meeting(&upper, [1., 1.], 11).is_none());
        Ok(())
    }
    #[test]
    fn nonparallel_contacts_on_sloped_legs() -> Result<()> {
        let mut p = profile();
        let pts = [
            [0., 0., 0.],
            [12., 0., 0.],
            [12., 6., 0.],
            [8., 10., 0.],
            [0., 10., 0.],
        ];
        polygon(&mut p, &pts, false);
        let horizontal = p.sweep(1, [pts[0], pts[1]])?;
        near(horizontal.width, 6.);
        let bevel = p.sweep(3, [pts[2], pts[3]])?;
        let right = p.sweep(2, [pts[1], pts[2]])?;
        assert!(horizontal.meeting(&right, [1., 1.], 2).is_none());
        for n in 1..100 {
            let a = n as f64 * 0.05;
            let b = (100 - n) as f64 * 0.03;
            let expected = 6. / (a + b * 2f64.sqrt());
            for hit in [
                horizontal.meeting(&bevel, [a, b], 3),
                bevel.meeting(&horizontal, [b, a], 1),
            ] {
                let hit = hit.unwrap();
                near(hit.scale, expected);
                near(hit.point[0], 12.);
                near(hit.point[1], expected * a);
                assert!(!hit.parallel);
            }
        }
        Ok(())
    }
    fn curved_plate() -> Profile {
        let mut f = profile();
        polygon(
            &mut f,
            &[[0., 0., 0.], [20., 0., 0.], [20., 12., 0.], [0., 12., 0.]],
            false,
        );
        for i in [1, 3] {
            let mut points: Vec<_> = (0..=512)
                .map(|j| {
                    let y = 12. * (j as f64) / 512.;
                    let d = (100. - (y - 6.).powi(2)).sqrt();
                    [if i == 1 { 12. + d } else { 8. - d }, y, 0.]
                })
                .collect();
            if i == 3 {
                points.reverse();
            }
            f.edges[i].shape = Shape::Strokes(points);
        }
        f
    }
    #[test]
    fn curved_legs_control_tangent_length_and_contacts() -> Result<()> {
        let f = curved_plate();
        let a = [0., 0., 0.];
        let b = [20., 0., 0.];
        let other = f.sweep(3, [[0., 12., 0.], [20., 12., 0.]])?;
        for ends in [[a, b], [b, a]] {
            let s = f.sweep(1, ends)?;
            near(s.width, 12.);
            for y in [0., 0.5, 2., 4., 5.9, 6., 8., 12.] {
                let [l, r] = s.span(y);
                let d = (100. - (y - 6.).powi(2)).sqrt();
                assert!((r - l - 4. - 2. * d).abs() < 0.0001);
            }
            assert_eq!(s.outline(6.).len(), 514);
            for rates in [[1., 1.], [1., 2.], [5., 1.]] {
                let m = s.meeting(&other, rates, 3).unwrap();
                near(m.scale, 12. / (rates[0] + rates[1]));
                near(m.point[1], m.scale * rates[0]);
                assert!(m.parallel);
                let z = other.meeting(&s, [rates[1], rates[0]], 1).unwrap();
                near(z.scale, m.scale);
            }
        }
        Ok(())
    }
    #[test]
    fn curved_legs_reach_hole_outside_source_projection() -> Result<()> {
        let mut f = curved_plate();
        f.edges.push(Boundary {
            key: 5,
            index: Some(5),
            inner: true,
            shape: Shape::Circle([21., 6., 0.], 0.5),
        });
        let strip = f.sweep(1, [[0., 0., 0.], [20., 0., 0.]])?;
        near(strip.width, 5.5);
        near(strip.event.point[0], 21.);
        assert!(strip.event.inner);
        near(strip.guides.bands.last().unwrap().end(), 5.5);
        Ok(())
    }
    #[test]
    fn one_arc_guides_both_ends_until_the_crown() -> Result<()> {
        let mut f = profile();
        let ends = [[-4., 0., 0.], [4., 0., 0.]];
        f.edges.push(Boundary {
            key: 1,
            index: Some(1),
            inner: false,
            shape: Shape::Line(ends),
        });
        let mut points = vec![ends[0], [-3., 2., 0.], [0., 3., 0.], [3., 2., 0.], ends[1]];
        for _ in 0..2 {
            f.edges.truncate(1);
            f.edges.push(Boundary {
                key: 2,
                index: Some(2),
                inner: false,
                shape: Shape::Strokes(points.clone()),
            });
            let strip = f.sweep(1, ends)?;
            near(strip.width, 3.);
            let [l, r] = strip.span(2.5);
            near(l, 2.5);
            near(r, 5.5);
            assert!(strip.event.kind == "curve_leg_end" || strip.event.kind == "leg_convergence");
            points.reverse();
        }
        Ok(())
    }
    #[test]
    fn reflex_curve_and_later_reentry() -> Result<()> {
        let mut f = profile();
        let pts = [[0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 10., 0.]];
        polygon(&mut f, &pts, false);
        f.edges[1].shape = Shape::Strokes(vec![
            pts[1],
            [12., -1., 0.],
            [13., 3., 0.],
            [8., 6., 0.],
            pts[2],
        ]);
        let s = f.sweep(1, [pts[0], pts[1]])?;
        assert_eq!(s.reflex, [false, true]);
        assert_eq!(s.event.kind, "curve_bound");
        assert!((s.width - 4.8).abs() < 0.001);
        Ok(())
    }
    #[test]
    fn convergence_reports_physical_trim_in_both_orders() -> Result<()> {
        let mut p = profile();
        let pts = [
            [0., 0., 0.],
            [4., 0., 0.],
            [-2., 6., 0.],
            [-2., -1., 0.],
            [0., -1., 0.],
        ];
        polygon(&mut p, &pts, false);
        for ends in [[pts[0], pts[1]], [pts[1], pts[0]]] {
            let s = p.sweep(1, ends)?;
            near(s.width, 4.);
            assert_eq!(s.event.kind, "leg_convergence");
            assert_eq!(s.event.edge, Some(2));
            near(
                distance(s.wedge.frame.world(s.event.point), [0., 4., 0.]),
                0.,
            );
        }
        Ok(())
    }
    #[test]
    fn near_touch_does_not_include_outside_segment() {
        let wedge = Wedge {
            frame: Frame {
                a: [0.; 3],
                len: 4.,
                u: [1., 0., 0.],
                v: [0., 1., 0.],
            },
            slopes: [0.; 2],
        };
        for [a, b] in [[[-2., -1.], [-1e-14, 4.]], [[-1e-14, 4.], [-2., -1.]]] {
            near(wedge.segment(a, b, 0.).unwrap()[1], 4.);
        }
    }
    #[test]
    fn curves_and_leg_limits() -> Result<()> {
        let mut p = profile();
        let pts = [[0., 0., 0.], [10., 0., 0.], [3., 6., 0.]];
        polygon(&mut p, &pts, false);
        let side = p.sweep(1, [pts[0], pts[1]])?;
        near(side.width, 6.);
        let wedge = Wedge {
            frame: side.wedge.frame,
            slopes: [0.; 2],
        };
        near(wedge.circle([-3., 6.], 5.).unwrap()[1], 2.);
        near(wedge.circle([13., 6.], 3.).unwrap()[1], 6.);
        assert!(wedge.circle([13.1, 6.], 3.).is_none());
        assert!(wedge.segment([12., 4.], [14., 3.], 0.).is_none());
        near(wedge.segment([-5., 0.], [5., 4.], 0.).unwrap()[1], 2.);
        let a = [2.5, 2., 0.];
        let b = [4.5, 2., 0.];
        let c = [3.5, 1., 0.];
        p.edges.push(Boundary {
            key: 4,
            index: Some(4),
            inner: true,
            shape: Shape::Strokes(vec![a, c, b, a]),
        });
        let part = p.sweep(1, [pts[0], pts[1]])?;
        assert_eq!(part.event.kind, "curve_bound");
        near(part.width, 1. - SAG);
        p.edges.remove(1);
        assert!(p.sweep(1, [pts[0], pts[1]]).is_err());
        Ok(())
    }
}
