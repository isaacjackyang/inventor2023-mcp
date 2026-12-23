//! Planar B-reps. Keep each planar face and its inner wires as one face.
//! No triangulation, even for concave outlines and through openings.
use super::infer::Frame;
use super::outline::{Segment, inside};
use super::*;
pub(super) mod hybrid;
mod native;

request!(
    #[derive(Serialize,Clone)]
    PlanarSolid {
        name:String,
        /// Distinct shared vertices in mm. Indices are one-based.
        vertices_mm:Vec<P3>,
        /// Each face lists its outer loop, then any inner loops. Viewed from outside, the outer loop runs counterclockwise and holes clockwise. Omit repeated closing vertices.
        faces:Vec<Vec<Vec<usize>>>
    }
);

fn pairs(r: &[usize]) -> impl Iterator<Item = (usize, usize)> + '_ {
    r.iter().copied().zip(r.iter().copied().cycle().skip(1))
}
fn key(a: usize, b: usize) -> (usize, usize) {
    (a.min(b), a.max(b))
}
fn winding(r: &[usize], v: &[P3]) -> P3 {
    let p = v[r[0] - 1];
    pairs(r).fold([0.; 3], |s, (a, b)| {
        add(s, cross(sub(v[a - 1], p), sub(v[b - 1], p)))
    })
}
fn range(points: impl Iterator<Item = P3>) -> [P3; 2] {
    let mut r = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
    for p in points {
        for (i, x) in p.into_iter().enumerate() {
            r[0][i] = r[0][i].min(x);
            r[1][i] = r[1][i].max(x);
        }
    }
    r
}
const TOL: f64 = 1e-6;
#[derive(Default)]
struct Vertices {
    cells: BTreeMap<[i64; 3], Vec<usize>>,
    list: Vec<P3>,
}
impl Vertices {
    fn index(&mut self, p: P3) -> Result<usize> {
        check::coord(p)?;
        let cell = p.map(|v| (v / TOL).floor() as i64);
        for x in -1..=1 {
            for y in -1..=1 {
                for z in -1..=1 {
                    if let Some(ids) = self.cells.get(&[cell[0] + x, cell[1] + y, cell[2] + z]) {
                        for &i in ids {
                            if distance(self.list[i - 1], p) < TOL {
                                return Ok(i);
                            }
                        }
                    }
                }
            }
        }
        ensure!(self.list.len() < 8192, "Too many planar vertices");
        self.list.push(p);
        let idx = self.list.len();
        self.cells.entry(cell).or_default().push(idx);
        Ok(idx)
    }
}

struct Panel {
    frame: Frame,
    origin: P3,
    ids: HashSet<usize>,
    bounds: [P3; 2],
    segments: Vec<Segment>,
    area: f64,
}
impl Panel {
    fn read(loops: &[Vec<usize>], v: &[P3]) -> Result<Self> {
        ensure!(
            !loops.is_empty() && loops.len() <= 64,
            "Expected an outer loop and up to 63 inner loops"
        );
        let mut ids = HashSet::new();
        for r in loops {
            ensure!(
                (3..=256).contains(&r.len()),
                "Use 3 to 256 vertices per wire"
            );
            for &i in r {
                ensure!(
                    (1..=v.len()).contains(&i) && ids.insert(i),
                    "Bad or repeated vertex index {i}"
                );
            }
        }
        let origin = v[loops[0][0] - 1];
        let frame = Frame::new(winding(&loops[0], v), None)?;
        let mut area = 0.;
        let mut projected = vec![];
        let mut segments = vec![];
        for (i, r) in loops.iter().enumerate() {
            let signed = 0.5 * dot(frame.z, winding(r, v));
            ensure!(
                if i == 0 {
                    signed > TOL * TOL
                } else {
                    signed < -TOL * TOL
                },
                "Loop winding or area invalid"
            );
            area += signed;
            let mut points = vec![];
            for (a, b) in pairs(r) {
                let p = sub(v[a - 1], origin);
                ensure!(dot(p, frame.z).abs() < TOL, "Face is not planar");
                let start = frame.xy(p);
                points.push(start);
                segments.push(Segment {
                    start,
                    end: frame.xy(sub(v[b - 1], origin)),
                    arc: None,
                });
            }
            projected.push(points);
        }
        let arrangement = crate::profile::regions::Plan::new(&projected)?;
        ensure!(
            arrangement.outer == [0]
                && arrangement.rings[1..].iter().all(|r| r.depth == 1)
                && area > 0.,
            "Invalid outer or nested inner wires"
        );
        let extents = range(ids.iter().map(|&i| v[i - 1]));
        Ok(Self {
            frame,
            origin,
            ids,
            bounds: extents,
            segments,
            area,
        })
    }
    fn clear(&self, p: P2) -> bool {
        !inside(&self.segments, p) && self.segments.iter().all(|s| s.distance(p) > TOL)
    }
    // Edges passing through a hole are legal. Incidence is allowed only at
    // shared vertex indices or at an explicitly shared complete edge.
    fn separate(&self, a: usize, b: usize, v: &[P3]) -> bool {
        let (p, q) = (v[a - 1], v[b - 1]);
        if (0..3).any(|i| {
            p[i].min(q[i]) > self.bounds[1][i] + TOL || p[i].max(q[i]) < self.bounds[0][i] - TOL
        }) {
            return true;
        }
        let (p, q) = (sub(p, self.origin), sub(q, self.origin));
        let (d, e) = (dot(p, self.frame.z), dot(q, self.frame.z));
        if d.min(e) > TOL || d.max(e) < -TOL {
            return true;
        }
        let (u, w) = (d.abs() <= TOL, e.abs() <= TOL);
        let (start, end) = (self.frame.xy(p), self.frame.xy(q));
        let shared_a = self.ids.contains(&a);
        let shared_b = self.ids.contains(&b);
        if (u && !shared_a && !self.clear(start)) || (w && !shared_b && !self.clear(end)) {
            return false;
        }
        if u && w {
            let edge = Segment {
                start,
                end,
                arc: None,
            };
            return self.clear([(start[0] + end[0]) / 2., (start[1] + end[1]) / 2.])
                && self
                    .segments
                    .iter()
                    .all(|s| edge.separate(*s, shared_a || shared_b));
        }
        if u || w {
            return true;
        }
        self.clear(self.frame.xy(add(p, mul(sub(q, p), d / (d - e)))))
    }
}

#[derive(Serialize)]
struct Stats {
    faces: usize,
    edges: usize,
    vertices: usize,
    inner_loops: usize,
    genus: usize,
    area_mm2: f64,
    volume_mm3: f64,
    centroid_mm: P3,
    bounds_mm: Value,
}

fn connected(graph: &[Vec<usize>]) -> bool {
    let mut seen = vec![false; graph.len()];
    let mut pending = vec![0];
    while let Some(i) = pending.pop() {
        if !seen[i] {
            seen[i] = true;
            pending.extend_from_slice(&graph[i]);
        }
    }
    seen.iter().all(|&v| v)
}

impl PlanarSolid {
    fn inspect(&self) -> Result<Stats> {
        let v = &self.vertices_mm;
        ensure!(
            (4..=8192).contains(&v.len()) && (4..=1024).contains(&self.faces.len()),
            "Use 4 to 8192 vertices and 4 to 1024 faces"
        );
        ensure!(
            self.faces.iter().flatten().map(Vec::len).sum::<usize>() <= 16384,
            "Planar edge budget exceeded"
        );
        let mut index = Vertices::default();
        for (i, &p) in v.iter().enumerate() {
            ensure!(
                index.index(p)? == i + 1,
                "Coincident vertices must share one index"
            )
        }
        let mut panels = vec![];
        let mut uses = BTreeMap::<(usize, usize), Vec<(usize, bool)>>::new();
        let mut fans = vec![BTreeMap::new(); v.len()];
        let mut area = 0.;
        let mut holes = 0;
        let mut volume = 0.;
        let mut moment = [0.; 3];
        let reference = v[0];
        for (i, face) in self.faces.iter().enumerate() {
            let panel = Panel::read(face, v).with_context(|| format!("Planar face {}", i + 1))?;
            area += panel.area;
            holes += face.len() - 1;
            for r in face {
                let first = sub(v[r[0] - 1], reference);
                for (j, (a, b)) in pairs(r).enumerate() {
                    let edge = uses.entry(key(a, b)).or_default();
                    ensure!(edge.len() < 2, "Non-manifold edge {a}-{b}");
                    edge.push((i, a < b));
                    let prev = r[(j + r.len() - 1) % r.len()];
                    ensure!(
                        fans[a - 1].insert(prev, b).is_none(),
                        "Overlapping vertex fan"
                    );
                    // Signed boundary integral, valid for holes and concave faces.
                    let (p, q) = (sub(v[a - 1], reference), sub(v[b - 1], reference));
                    let dv = dot(first, cross(p, q)) / 6.;
                    volume += dv;
                    moment = add(moment, mul(add(add(first, p), q), dv / 4.));
                }
            }
            panels.push(panel);
        }
        let mut graph = vec![vec![]; panels.len()];
        for (&(a, b), pair) in &uses {
            ensure!(
                pair.len() == 2 && pair[0].1 != pair[1].1,
                "Open or misoriented edge {a}-{b}"
            );
            let (i, j) = (pair[0].0, pair[1].0);
            graph[i].push(j);
            graph[j].push(i);
        }
        ensure!(
            connected(&graph),
            "A planar solid needs a single connected shell"
        );
        for (i, fan) in fans.iter().enumerate() {
            let start = *fan.keys().next().context("Unused vertex")?;
            let mut current = start;
            for j in 0..fan.len() {
                current = *fan.get(&current).context("Open fan")?;
                ensure!(
                    (current == start) == (j + 1 == fan.len()),
                    "Pinched vertex {}",
                    i + 1
                );
            }
        }
        let twice_genus = (2 + uses.len() + holes)
            .checked_sub(v.len() + panels.len())
            .context("Invalid Euler characteristic")?;
        ensure!(twice_genus % 2 == 0, "Invalid shell topology");
        ensure!(
            volume > 1e-9 && volume.is_finite(),
            "Shell must be outward and enclose positive volume"
        );
        for (&(a, b), pair) in &uses {
            for (k, panel) in panels.iter().enumerate() {
                if k != pair[0].0 && k != pair[1].0 {
                    ensure!(
                        panel.separate(a, b, v),
                        "Edge {a}-{b} intersects face {}",
                        k + 1
                    )
                }
            }
        }
        let [min, max] = range(v.iter().copied());
        Ok(Stats {
            faces: panels.len(),
            edges: uses.len(),
            vertices: v.len(),
            inner_loops: holes,
            genus: twice_genus / 2,
            area_mm2: area,
            volume_mm3: volume,
            centroid_mm: add(reference, mul(moment, 1. / volume)),
            bounds_mm: json!({"min":min,"max":max}),
        })
    }
    pub(in crate::modeling) fn validate(&self, s: &mut check::Symbols) -> Result<()> {
        let stats = self.inspect()?;
        s.budget += stats.faces + stats.inner_loops;
        s.add("feature", &self.name)
    }
}
pub fn planar_solid_plan(p: PlanarSolid) -> Result<Value> {
    check::label(&p.name)?;
    Ok(json!(p.inspect()?))
}

impl PlanarSolid {
    fn from_body(b: &Body, name: String) -> Result<Self> {
        ensure!(
            b.walls.is_empty() && b.bands.is_empty(),
            "Planar reconstruction requires all faces to be planar"
        );
        let mut vertices = Vertices::default();
        let mut faces = vec![];
        for f in &b.planes {
            let mut loops = vec![];
            for wire in &f.loops {
                let Boundary3::Polygon(points) = wire else {
                    bail!("Planar reconstruction requires straight edges")
                };
                let ids = points
                    .iter()
                    .map(|&p| vertices.index(p))
                    .collect::<Result<Vec<_>>>()?;
                let w = dot(winding(&ids, &vertices.list), f.n);
                loops.push((w, ids));
            }
            loops.sort_by(|a, b| b.0.abs().total_cmp(&a.0.abs()));
            let mut face = vec![];
            for (i, (signed, mut ids)) in loops.into_iter().enumerate() {
                if (signed > 0.) != (i == 0) {
                    ids.reverse();
                }
                face.push(ids)
            }
            faces.push(face);
        }
        Ok(Self {
            name,
            vertices_mm: vertices.list,
            faces,
        })
    }

    // Compare the directed edge cycles without relying on Inventor enumeration order.
    fn same_shell(&self, other: &Self) -> Result<bool> {
        let mut ids = Vertices::default();
        let mut canonical = |s: &Self| -> Result<Vec<Vec<Vec<usize>>>> {
            let map = s
                .vertices_mm
                .iter()
                .map(|&p| ids.index(p))
                .collect::<Result<Vec<_>>>()?;
            let mut faces = vec![];
            for f in &s.faces {
                let mut wires = vec![];
                for r in f {
                    let mut wire: Vec<_> = r.iter().map(|i| map[*i - 1]).collect();
                    let pos = wire
                        .iter()
                        .enumerate()
                        .min_by_key(|(_, i)| **i)
                        .context("Empty loop")?
                        .0;
                    wire.rotate_left(pos);
                    wires.push(wire);
                }
                wires[1..].sort();
                faces.push(wires);
            }
            faces.sort();
            Ok(faces)
        };
        Ok(canonical(self)? == canonical(other)?)
    }
}
pub(super) fn plan(input: &[(i32, Body)], p: &Reconstruct) -> Result<Value> {
    ensure!(
        p.bores.as_ref().is_none_or(Vec::is_empty),
        "Planar base solids do not expose editable bores"
    );
    let frame = Frame::new(p.axis.unwrap_or([0., 0., 1.]), p.x_direction)?;
    let factors = p.factors.unwrap_or([1.; 3]);
    ensure!(
        factors.iter().all(|x| (1e-5..=1e4).contains(x)),
        "Scale factors must be 0.00001 to 10000"
    );
    let center = p.center_mm.unwrap_or_default();
    check::coord(center)?;
    let mut source_volume = 0.;
    let mut measured = Some(0.);
    let mut volume = 0.;
    let mut area = 0.;
    let mut centroid = [0.; 3];
    let mut metrics = vec![];
    let mut features = vec![];
    let mut points = vec![];
    let mut steps = vec![];
    let mut budget = 0;
    for (j, (id, body)) in input.iter().enumerate() {
        let name = format!("PlanarBody{id:03}");
        let mut solid = PlanarSolid::from_body(body, name.clone())?;
        let before = solid.inspect()?;
        budget += before.faces + before.inner_loops;
        ensure!(budget <= 4096, "Reduce planar body count or complexity");
        if let Some(raw) = body.volume {
            ensure!(
                (before.volume_mm3 - raw).abs() < 0.001 + raw * 1e-5,
                "Planar source volume mismatch"
            )
        }
        measured = measured.zip(body.volume).map(|(a, b)| a + b);
        source_volume += before.volume_mm3;
        for v in &mut solid.vertices_mm {
            if factors != [1.; 3] {
                let delta = sub(*v, center);
                let [x, y] = frame.xy(delta);
                *v = add(
                    center,
                    frame.world(
                        [x * factors[0], y * factors[1]],
                        dot(delta, frame.z) * factors[2],
                    ),
                );
            }
            points.push(*v);
        }
        let after = solid.inspect()?;
        let expected = before.volume_mm3 * factors.iter().product::<f64>();
        ensure!(
            (after.volume_mm3 - expected).abs() < 1e-5 + expected * 1e-7,
            "Planar volume scale mismatch"
        );
        let dc = sub(before.centroid_mm, center);
        let target = add(
            center,
            frame.world(
                [dot(dc, frame.x) * factors[0], dot(dc, frame.y) * factors[1]],
                dot(dc, frame.z) * factors[2],
            ),
        );
        ensure!(
            distance(target, after.centroid_mm) < 0.001,
            "Planar centroid scale mismatch"
        );
        area += after.area_mm2;
        volume += after.volume_mm3;
        centroid = add(centroid, mul(after.centroid_mm, after.volume_mm3));
        features.push(json!({"name":name,"step":j+1,"operation":"planar_solid","source_body":id,"faces":after.faces,"inner_loops":after.inner_loops}));
        metrics.push(json!({"source_body":id,"original":before,"scaled":after}));
        steps.push(json!({"op":"planar_solid","input":solid}));
    }
    let [min, max] = range(points.into_iter());
    let recipe = json!({"steps":steps});
    Job::parse(serde_json::from_value(recipe.clone())?)?.check()?;
    Ok(
        json!({"method":"planar","model":{"frame":frame,"solids":metrics},"features":features,"recipe":recipe,
        "factors":factors,"center_mm":center,"source_volume_mm3":source_volume,"measured_source_volume_mm3":measured,
        "edited_volume_mm3":source_volume,"volume_mm3":volume,"area_mm2":area,"centroid_mm":mul(centroid,1./volume),
        "bounds_mm":{"min":min,"max":max},"elliptical_cuts":false,"body_count":input.len(),
        "scope":"One nonparametric base feature per body, with original planar faces and openings. No hole or sketch history. Volume and area are sums over separate bodies, including overlaps."}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    fn block() -> PlanarSolid {
        PlanarSolid {
            name: "Block".into(),
            vertices_mm: vec![
                [0., 0., 0.],
                [2., 0., 0.],
                [2., 2., 0.],
                [0., 2., 0.],
                [0., 0., 2.],
                [2., 0., 2.],
                [2., 2., 2.],
                [0., 2., 2.],
            ],
            faces: vec![
                vec![vec![4, 3, 2, 1]],
                vec![vec![5, 6, 7, 8]],
                vec![vec![1, 2, 6, 5]],
                vec![vec![2, 3, 7, 6]],
                vec![vec![3, 4, 8, 7]],
                vec![vec![4, 1, 5, 8]],
            ],
        }
    }
    #[test]
    fn planar_face_cycles_and_topology() -> Result<()> {
        let b = block();
        let stats = b.inspect()?;
        ensure!(
            stats.genus == 0
                && stats.edges == 12
                && (stats.volume_mm3 - 8.).abs() < 1e-9
                && distance(stats.centroid_mm, [1.; 3]) < 1e-9,
            "Wrong cube"
        );
        let mut other = b.clone();
        other.faces.rotate_left(2);
        for face in &mut other.faces {
            face[0].rotate_left(2)
        }
        assert!(b.same_shell(&other)?);
        other.faces[0][0].reverse();
        assert!(!b.same_shell(&other)?);
        assert!(other.inspect().is_err());
        for i in 0..8 {
            let mut o = b.clone();
            match i {
                0 => {
                    o.faces.pop();
                }
                1 => o.faces.push(o.faces[0].clone()),
                2 => {
                    o.vertices_mm[0] = o.vertices_mm[1];
                }
                3 => {
                    o.vertices_mm[2][2] = 1.;
                }
                4 => {
                    for f in &mut o.faces {
                        f[0].reverse()
                    }
                }
                5 => {
                    o.vertices_mm.push([1.; 3]);
                }
                6 => {
                    o.faces[1][0][1] = 0;
                }
                _ => {
                    o.vertices_mm
                        .extend(b.vertices_mm.iter().map(|&p| add(p, [10.; 3])));
                    for f in &b.faces {
                        o.faces.push(vec![f[0].iter().map(|id| id + 8).collect()]);
                    }
                }
            }
            assert!(o.inspect().is_err(), "Expected rejection {i}");
        }
        Ok(())
    }

    #[test]
    fn planar_concave_and_crossed_shells() -> Result<()> {
        let mut b = block();
        b.faces.remove(1);
        b.vertices_mm.push([1.; 3]);
        for (a, c) in pairs(&[5, 6, 7, 8]) {
            b.faces.push(vec![vec![a, c, 9]])
        }
        let v = b.inspect()?.volume_mm3;
        assert!((v - 20. / 3.).abs() < 1e-9);
        for p in [[1., 1., -0.1], [1., 1., 0.], [2., 1., 1.], [3., 1., 0.5]] {
            b.vertices_mm[8] = p;
            assert!(b.inspect().is_err(), "Missed contact {p:?}")
        }
        Ok(())
    }

    #[test]
    fn planar_shells_scale_about_one_center() -> Result<()> {
        let make = |shift: f64| -> Result<Body> {
            let b = block();
            let mut planes = vec![];
            for f in b.faces {
                let n = unit(winding(&f[0], &b.vertices_mm))?;
                let pts = f[0]
                    .iter()
                    .map(|i| add(b.vertices_mm[*i - 1], [shift, 0., 0.]))
                    .collect();
                planes.push(Plane {
                    n,
                    loops: vec![Boundary3::Polygon(pts)],
                })
            }
            Ok(Body {
                planes,
                volume: Some(8.),
                ..Default::default()
            })
        };
        let p: Reconstruct = serde_json::from_value(
            json!({"source":{"document_id":"sample"},"body":2,"additional_bodies":[1],
           "x_direction":[0.,1.,0.],"factors":[3.,2.,0.5],"center_mm":[2.,1.,-1.]}),
        )?;
        let parts = vec![(2, make(10.)?), (1, make(0.)?)];
        let output = plan(&parts, &p)?;
        assert_eq!(output["body_count"], 2);
        assert_eq!(output["bounds_mm"]["min"], json!([-2., -2., -0.5]));
        assert_eq!(output["bounds_mm"]["max"], json!([22., 4., 0.5]));
        assert!((output["volume_mm3"].as_f64().unwrap() - 48.).abs() < 1e-8);
        let c: P3 = serde_json::from_value(output["centroid_mm"].clone())?;
        assert!(distance(c, [10., 1., 0.]) < 1e-7);
        Ok(())
    }
}
