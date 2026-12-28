use super::check::{Symbols, coord, index, indices, vector};
use super::select::{distance, dot, norm, sub};
use super::*;
use std::{
    collections::{BTreeMap, BTreeSet},
    f64::consts::TAU,
};
mod control;
mod exchange;
pub use exchange::*;
mod heal;
pub use heal::*;
mod native;
pub use control::*;
pub use native::*;
type Polygon = Vec<usize>;
type Tri = [usize; 3];
type Edge = (usize, usize);
#[derive(Clone, Debug)]
struct Cage {
    v: Vec<P3>,
    f: Vec<Polygon>,
}
#[derive(Deserialize, serde::Serialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Seed {
    Box {
        size_mm: P3,
    },
    Sphere {
        radius_mm: f64,
        segments: usize,
        rings: usize,
    },
    Cylinder {
        radius_mm: f64,
        height_mm: f64,
        segments: usize,
    },
    Torus {
        major_mm: f64,
        minor_mm: f64,
        segments: usize,
        sides: usize,
    },
    Custom {
        vertices_mm: Vec<P3>,
        faces: Vec<Vec<usize>>,
    },
}
#[derive(Deserialize, serde::Serialize, JsonSchema, Clone, Copy, PartialEq, Debug)]
#[serde(rename_all = "snake_case")]
pub enum Axis3 {
    X,
    Y,
    Z,
}
#[derive(Deserialize, serde::Serialize, JsonSchema)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum CageEdit {
    MoveVertices {
        vertices: Vec<i32>,
        delta_mm: P3,
    },
    MoveEdge {
        edge: i32,
        delta_mm: P3,
    },
    MoveFace {
        face: i32,
        delta_mm: P3,
    },
    Extrude {
        face: i32,
        delta_mm: P3,
        inset_fraction: Option<f64>,
    },
    Weld {
        tolerance_mm: f64,
    },
    Bridge {
        first: i32,
        second: i32,
        rotation: Option<usize>,
    },
    Symmetry {
        axis: Axis3,
        positive_to_negative: bool,
        tolerance_mm: f64,
    },
    Subdivide {
        levels: usize,
    },
}
request!(#[derive(serde::Serialize)] Shape{seed:Seed,origin_mm:Option<P3>,edits:Option<Vec<CageEdit>>});
request!(Freeform {
    name: String,
    shape: Shape
});
request!(MeshPlan{shape:Shape,offset:Option<u32>});
request!(MeshSave {
    shape: Shape,
    name: String
});
pub(super) fn add(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] + b[i])
}
pub(super) fn mul(a: P3, k: f64) -> P3 {
    a.map(|v| v * k)
}
pub(super) fn cross(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3])
}
fn pair(a: usize, b: usize) -> Edge {
    (a.min(b), a.max(b))
}
fn edges(p: &[usize]) -> impl Iterator<Item = Edge> + '_ {
    p.iter()
        .copied()
        .zip(p.iter().copied().cycle().skip(1))
        .take(p.len())
}
fn avg(it: impl Iterator<Item = P3>) -> P3 {
    let (v, n) = it.fold(([0.; 3], 0), |(s, n), p| (add(s, p), n + 1));
    mul(v, 1. / f64::from(n))
}
fn count(n: usize) -> Result<()> {
    ensure!((3..=128).contains(&n), "Expected 3-128 sides");
    Ok(())
}
impl Seed {
    fn generate(&self) -> Result<Cage> {
        let mut v = vec![];
        let mut f = vec![];
        match self {
            Seed::Box { size_mm: s } => {
                for &n in s {
                    positive(n)?;
                }
                for z in [-0.5, 0.5] {
                    for (x, y) in [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)] {
                        v.push([s[0] * x, s[1] * y, s[2] * z]);
                    }
                }
                f = vec![vec![3, 2, 1, 0], vec![4, 5, 6, 7]];
                connect(&mut f, 0, 4, 4);
            }
            Seed::Cylinder {
                radius_mm: r,
                height_mm: h,
                segments: n,
            } => {
                positive(*r)?;
                positive(*h)?;
                count(*n)?;
                for z in [-h / 2., h / 2.] {
                    ring(&mut v, *r, z, *n);
                }
                f.push((0..*n).rev().collect());
                f.push((*n..2 * n).collect());
                connect(&mut f, 0, *n, *n);
            }
            Seed::Sphere {
                radius_mm: r,
                segments: n,
                rings: m,
            } => {
                positive(*r)?;
                count(*n)?;
                count(*m)?;
                for j in 1..*m {
                    let (sn, cs) = (TAU * (j as f64 / *m as f64 - 0.5) / 2.).sin_cos();
                    ring(&mut v, r * cs, r * sn, *n);
                    if j > 1 {
                        connect(&mut f, (j - 2) * n, (j - 1) * n, *n);
                    }
                }
                let end = v.len();
                v.extend([[0., 0., -r], [0., 0., *r]]);
                for i in 0..*n {
                    let j = (i + 1) % n;
                    f.push(vec![end, j, i]);
                    f.push(vec![end + 1, end - n + i, end - n + j]);
                }
            }
            Seed::Torus {
                major_mm: r,
                minor_mm: t,
                segments: n,
                sides: m,
            } => {
                positive(*t)?;
                positive(*r)?;
                ensure!(r > t, "Major radius must exceed tube radius");
                count(*n)?;
                count(*m)?;
                for j in 0..*m {
                    let (sn, cs) = (TAU * j as f64 / *m as f64).sin_cos();
                    ring(&mut v, r + t * cs, t * sn, *n);
                    connect(&mut f, j * n, ((j + 1) % m) * n, *n);
                }
            }
            Seed::Custom { vertices_mm, faces } => {
                v = vertices_mm.clone();
                for face in faces {
                    ensure!(
                        face.iter().all(|&i| i > 0 && i <= v.len()),
                        "Custom face indices start at 1"
                    );
                    f.push(face.iter().map(|i| i - 1).collect());
                }
            }
        }
        Ok(Cage { v, f })
    }
}
fn ring(v: &mut Vec<P3>, r: f64, z: f64, n: usize) {
    for i in 0..n {
        let (s, c) = (TAU * i as f64 / n as f64).sin_cos();
        v.push([r * c, r * s, z]);
    }
}
fn connect(f: &mut Vec<Polygon>, a: usize, b: usize, n: usize) {
    for i in 0..n {
        let j = (i + 1) % n;
        f.push(vec![a + i, a + j, b + j, b + i]);
    }
}
impl Cage {
    fn topology(&self) -> BTreeMap<Edge, Vec<usize>> {
        let mut adj: BTreeMap<Edge, Vec<usize>> = BTreeMap::new();
        for (i, face) in self.f.iter().enumerate() {
            for (a, b) in edges(face) {
                adj.entry(pair(a, b)).or_default().push(i);
            }
        }
        adj
    }
    fn basic(&self) -> Result<()> {
        ensure!(
            (4..=8192).contains(&self.v.len()) && (4..=8192).contains(&self.f.len()),
            "Use 4-8192 vertices and faces"
        );
        ensure!(
            self.f.iter().map(|p| p.len()).sum::<usize>() <= 32768,
            "Cage is too dense"
        );
        for &p in &self.v {
            coord(p)?;
        }
        for p in &self.f {
            count(p.len())?;
            ensure!(
                p.iter().all(|&i| i < self.v.len())
                    && p.iter().collect::<BTreeSet<_>>().len() == p.len(),
                "Repeated or missing vertex in polygon"
            );
        }
        Ok(())
    }
    fn closed(&self) -> Result<()> {
        self.basic()?;
        let mut seen = BTreeSet::new();
        let mut used = vec![false; self.v.len()];
        let mut links = vec![Vec::new(); self.v.len()];
        for p in &self.f {
            for (a, b) in edges(p) {
                ensure!(
                    seen.insert((a, b)),
                    "Same directed edge twice: {} to {}",
                    a + 1,
                    b + 1
                );
                links[a].push(b);
                ensure!(distance(self.v[a], self.v[b]) > 1e-7, "Zero-length edge");
            }
        }
        for &(a, b) in &seen {
            ensure!(
                seen.contains(&(b, a)),
                "Open boundary at vertices {} and {}",
                a + 1,
                b + 1
            );
        }
        // Each vertex must have one cyclic fan. Two otherwise closed shells
        // touching at a single vertex also pass the directed-edge check.
        let mut fans = vec![BTreeMap::new(); self.v.len()];
        for face in &self.f {
            let n = face.len();
            for (i, &v) in face.iter().enumerate() {
                fans[v].insert(face[(i + n - 1) % n], face[(i + 1) % n]);
            }
        }
        for (i, fan) in fans.iter().enumerate() {
            let Some(&start) = fan.keys().next() else {
                bail!("Unused vertex {}", i + 1)
            };
            let mut at = start;
            for k in 1..=fan.len() {
                at = *fan.get(&at).context("Broken vertex fan")?;
                ensure!(
                    at != start || k == fan.len(),
                    "Non-manifold vertex {}",
                    i + 1
                );
            }
        }
        let mut stack = vec![0];
        while let Some(i) = stack.pop() {
            if !used[i] {
                used[i] = true;
                stack.extend(&links[i]);
            }
        }
        ensure!(
            used.iter().all(|&v| v),
            "Use one connected shell and remove unused vertices"
        );
        Ok(())
    }
    fn centroid(&self, p: &[usize]) -> P3 {
        avg(p.iter().map(|&i| self.v[i]))
    }
    fn subdivide(&mut self) -> Result<()> {
        self.closed()?;
        let adj = self.topology();
        let nv = self.v.len();
        ensure!(
            nv + self.f.len() + adj.len() <= 8192,
            "Subdivision exceeds 8192 vertices"
        );
        let centers: Vec<_> = self.f.iter().map(|p| self.centroid(p)).collect();
        let mut incident = vec![vec![]; nv];
        let mut mid = vec![vec![]; nv];
        for (i, p) in self.f.iter().enumerate() {
            for &v in p {
                incident[v].push(centers[i]);
            }
        }
        let mut v = vec![[0.; 3]; nv];
        let mut edge_ids = BTreeMap::new();
        for (&(a, b), faces) in &adj {
            ensure!(faces.len() == 2, "Non-manifold edge");
            let center = mul(add(self.v[a], self.v[b]), 0.5);
            mid[a].push(center);
            mid[b].push(center);
            let point =
                avg([self.v[a], self.v[b], centers[faces[0]], centers[faces[1]]].into_iter());
            edge_ids.insert((a, b), v.len());
            v.push(point);
        }
        for i in 0..nv {
            let n = incident[i].len() as f64;
            ensure!(n >= 3., "Invalid vertex valence");
            let f = avg(incident[i].iter().copied());
            let r = avg(mid[i].iter().copied());
            v[i] = mul(add(add(f, mul(r, 2.)), mul(self.v[i], n - 3.)), 1. / n);
        }
        let mut faces = vec![];
        for (i, p) in self.f.iter().enumerate() {
            let c = v.len();
            v.push(centers[i]);
            let n = p.len();
            for (j, &a) in p.iter().enumerate() {
                let prev = p[(j + n - 1) % n];
                let next = p[(j + 1) % n];
                faces.push(vec![
                    a,
                    edge_ids[&pair(a, next)],
                    c,
                    edge_ids[&pair(prev, a)],
                ]);
            }
        }
        self.f = faces;
        self.v = v;
        Ok(())
    }
    fn displace(&mut self, ids: &[usize], d: P3) -> Result<()> {
        vector(d)?;
        for &i in ids {
            let p = self.v.get_mut(i).context("Vertex not found")?;
            *p = add(*p, d);
        }
        Ok(())
    }
    fn face(&self, i: i32) -> Result<Polygon> {
        index(i)?;
        Ok(self
            .f
            .get(i as usize - 1)
            .context("Face not found")?
            .clone())
    }
    fn change(&mut self, e: &CageEdit) -> Result<()> {
        use CageEdit::*;
        match e {
            MoveVertices { vertices, delta_mm } => {
                indices(vertices)?;
                self.displace(
                    &vertices.iter().map(|v| *v as usize - 1).collect::<Vec<_>>(),
                    *delta_mm,
                )?;
            }
            MoveEdge { edge, delta_mm } => {
                index(*edge)?;
                let (a, b) = self
                    .topology()
                    .into_keys()
                    .nth(*edge as usize - 1)
                    .context("Edge not found")?;
                self.displace(&[a, b], *delta_mm)?;
            }
            MoveFace { face, delta_mm } => self.displace(&self.face(*face)?, *delta_mm)?,
            Extrude {
                face,
                delta_mm,
                inset_fraction,
            } => {
                vector(*delta_mm)?;
                let t = inset_fraction.unwrap_or(0.);
                ensure!((0.0..1.).contains(&t), "Inset must be in [0,1)");
                let old = self.face(*face)?;
                let center = self.centroid(&old);
                let mut top = vec![];
                for &i in &old {
                    top.push(self.v.len());
                    self.v
                        .push(add(add(mul(self.v[i], 1. - t), mul(center, t)), *delta_mm));
                }
                for i in 0..old.len() {
                    let j = (i + 1) % old.len();
                    self.f.push(vec![old[i], old[j], top[j], top[i]]);
                }
                self.f[*face as usize - 1] = top;
            }
            Weld { tolerance_mm: t } => {
                ensure!(
                    *t > 0. && *t <= 100. && self.v.len() <= 4096,
                    "Invalid weld tolerance or large cage"
                );
                let mut v: Vec<P3> = vec![];
                let mut ids = vec![];
                for &p in &self.v {
                    let id = v
                        .iter()
                        .position(|&q| distance(p, q) <= *t)
                        .unwrap_or_else(|| {
                            v.push(p);
                            v.len() - 1
                        });
                    ids.push(id);
                }
                for p in &mut self.f {
                    for i in p.iter_mut() {
                        *i = ids[*i];
                    }
                    p.dedup();
                    if p.first() == p.last() {
                        p.pop();
                    }
                }
                self.f.retain(|p| p.len() >= 3);
                self.v = v;
            }
            Bridge {
                first,
                second,
                rotation,
            } => {
                let a = self.face(*first)?;
                let b = self.face(*second)?;
                ensure!(
                    a.len() == b.len() && !a.iter().any(|i| b.contains(i)),
                    "Bridge requires two disjoint faces with equal sides"
                );
                self.f.remove((*first.max(second) - 1) as usize);
                self.f.remove((*first.min(second) - 1) as usize);
                let n = a.len();
                let shift = rotation.unwrap_or(0) % n;
                for i in 0..n {
                    let j = (i + 1) % n;
                    self.f.push(vec![
                        a[i],
                        a[j],
                        b[(n + shift - j) % n],
                        b[(n + shift - i) % n],
                    ]);
                }
            }
            Symmetry {
                axis,
                positive_to_negative,
                tolerance_mm,
            } => {
                ensure!(
                    *tolerance_mm > 0. && *tolerance_mm <= 1e5 && self.v.len() <= 4096,
                    "Invalid symmetry tolerance or large cage"
                );
                let k = *axis as usize;
                let orig = self.v.clone();
                let mut assigned = BTreeSet::new();
                for mut p in orig.iter().copied() {
                    if p[k].abs() < 1e-8 || (p[k] > 0.) != *positive_to_negative {
                        continue;
                    }
                    p[k] *= -1.;
                    let (i, d) = orig
                        .iter()
                        .enumerate()
                        .filter(|(_, q)| q[k] * p[k] > 0.)
                        .map(|(i, &q)| (i, distance(p, q)))
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .context("Missing opposite side")?;
                    ensure!(
                        d <= *tolerance_mm && assigned.insert(i),
                        "No unique symmetry match within tolerance"
                    );
                    self.v[i] = p;
                }
                ensure!(!assigned.is_empty(), "No symmetry pairs");
            }
            Subdivide { levels } => {
                ensure!((1..=5).contains(levels), "Use 1-5 subdivision levels");
                for _ in 0..*levels {
                    self.subdivide()?;
                }
            }
        }
        self.basic()
    }
    fn triangles(&self) -> Vec<Tri> {
        let mut out = vec![];
        for p in &self.f {
            for i in 1..p.len() - 1 {
                out.push([p[0], p[i], p[i + 1]]);
            }
        }
        out
    }
}
struct Mesh {
    cage: Cage,
    triangles: Vec<Tri>,
    volume: f64,
    area: f64,
    min: P3,
    max: P3,
}
impl Shape {
    fn build(&self) -> Result<Mesh> {
        let mut cage = self.seed.generate()?;
        cage.basic()?;
        if let Some(edits) = &self.edits {
            ensure!(edits.len() <= 64, "Use up to 64 edits");
            for (i, edit) in edits.iter().enumerate() {
                cage.change(edit)
                    .with_context(|| format!("Cage edit {}", i + 1))?;
            }
        }
        cage.closed()?;
        let mut volume = 0.;
        let mut area = 0.;
        let mut triangles = cage.triangles();
        ensure!(triangles.len() <= 16384, "Too many triangles");
        for tri in &triangles {
            let [a, b, c] = tri.map(|i| cage.v[i]);
            let n = cross(sub(b, a), sub(c, a));
            ensure!(norm(n) > 1e-9, "Degenerate triangle");
            area += norm(n) / 2.;
            volume += dot(a, n) / 6.;
        }
        ensure!(volume.abs() > 1e-8, "Zero volume");
        if volume < 0. {
            volume = -volume;
            for tri in &mut triangles {
                tri.swap(1, 2);
            }
            for p in &mut cage.f {
                p[1..].reverse();
            }
        }
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        let translation = self.origin_mm.unwrap_or_default();
        coord(translation)?;
        for v in &mut cage.v {
            *v = add(*v, translation);
            coord(*v)?;
            for k in 0..3 {
                min[k] = min[k].min(v[k]);
                max[k] = max[k].max(v[k]);
            }
        }
        Ok(Mesh {
            cage,
            triangles,
            area,
            volume,
            min,
            max,
        })
    }
}
pub(super) fn bounds(t: &[P3; 3], k: usize) -> (f64, f64) {
    t.iter()
        .map(|p| p[k])
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), x| {
            (l.min(x), h.max(x))
        })
}
pub(super) fn contact(a: [P3; 3], b: [P3; 3]) -> bool {
    let edges = |p: [P3; 3]| [sub(p[1], p[0]), sub(p[2], p[1]), sub(p[0], p[2])];
    let ea = edges(a);
    let eb = edges(b);
    let na = cross(ea[0], ea[1]);
    let nb = cross(eb[0], eb[1]);
    let separate = |n: P3| {
        let l = norm(n);
        if l < 1e-12 {
            return false;
        }
        let dir = mul(n, 1. / l);
        let range = |p: [P3; 3]| {
            p.iter()
                .map(|&v| dot(v, dir))
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                    (lo.min(x), hi.max(x))
                })
        };
        let (a0, a1) = range(a);
        let (b0, b1) = range(b);
        a1 < b0 - 1e-8 || b1 < a0 - 1e-8
    };
    if separate(na) || separate(nb) {
        return false;
    }
    for u in ea {
        if separate(cross(na, u)) {
            return false;
        }
        for v in eb {
            if separate(cross(u, v)) {
                return false;
            }
        }
    }
    for v in eb {
        if separate(cross(nb, v)) {
            return false;
        }
    }
    true
}
impl Mesh {
    fn check_intersections(&self) -> Result<()> {
        let mut ranges = self
            .triangles
            .iter()
            .enumerate()
            .map(|(i, t)| {
                let tri = t.map(|j| self.cage.v[j]);
                (i, tri, bounds(&tri, 0), bounds(&tri, 1), bounds(&tri, 2))
            })
            .collect::<Vec<_>>();
        ranges.sort_by(|a, b| a.2.0.total_cmp(&b.2.0));
        let mut checks = 0;
        for (k, &(i, a, (_, h), (u, v), (p, q))) in ranges.iter().enumerate() {
            for &(j, b, (lo, _), (s, t), (x, y)) in &ranges[k + 1..] {
                if lo > h + 1e-8 {
                    break;
                }
                if s > v || t < u || x > q || y < p {
                    continue;
                }
                if self.triangles[i]
                    .iter()
                    .any(|n| self.triangles[j].contains(n))
                {
                    ensure!(
                        !control::adjacent_overlap(
                            self.triangles[i],
                            self.triangles[j],
                            &self.cage.v
                        ),
                        "Adjacent triangles {} and {} fold across a common vertex or edge",
                        i + 1,
                        j + 1
                    );
                    continue;
                }
                checks += 1;
                ensure!(checks <= 2_000_000, "Mesh intersection check too dense");
                ensure!(
                    !contact(a, b),
                    "Nonadjacent triangles {} and {} intersect",
                    i + 1,
                    j + 1
                );
            }
        }
        Ok(())
    }
    fn summary(&self) -> Value {
        json!({"vertices":self.cage.v.len(),"edges":self.cage.topology().len(),"faces":self.cage.f.len(),"triangles":self.triangles.len(),"area_mm2":self.area,"volume_mm3":self.volume,"bounds_mm":{"min":self.min,"max":self.max},"scope":"Oriented closed polygon cage. Includes intersections beyond shared edges and vertices."})
    }
    fn stl(&self) -> Result<Vec<u8>> {
        let mut out = vec![0; 80];
        out[..13].copy_from_slice(b"MCP STL in mm");
        out.extend_from_slice(&(self.triangles.len() as u32).to_le_bytes());
        for t in &self.triangles {
            let [a, b, c] = t.map(|i| self.cage.v[i]);
            let n = select::unit(cross(sub(b, a), sub(c, a)))?;
            let coords = [a, b, c].map(|v| v.map(|x| f64::from(x as f32)));
            ensure!(
                norm(cross(sub(coords[1], coords[0]), sub(coords[2], coords[0]))) > 1e-10,
                "STL precision would collapse a triangle"
            );
            for v in [n, a, b, c] {
                for x in v {
                    out.extend_from_slice(&(x as f32).to_le_bytes());
                }
            }
            out.extend_from_slice(&0u16.to_le_bytes());
        }
        Ok(out)
    }
}
pub(super) fn faceted(shape: &Shape) -> Result<crate::com::Facets> {
    let mesh = shape.build()?;
    mesh.check_intersections()?;
    let mut pts = vec![];
    let mut normals = vec![];
    let mut tris = vec![];
    for t in mesh.triangles {
        let [a, b, c] = t.map(|i| mesh.cage.v[i]);
        let n = select::unit(cross(sub(b, a), sub(c, a)))?;
        let k = pts.len();
        tris.push([k, k + 1, k + 2]);
        pts.extend([a, b, c]);
        normals.extend([n; 3]);
    }
    Ok(crate::com::Facets { pts, normals, tris })
}
pub fn mesh_plan(p: MeshPlan) -> Result<Value> {
    let m = p.shape.build()?;
    m.check_intersections()?;
    let mut out = m.summary();
    let skip = p.offset.unwrap_or(0) as usize;
    let vertices = m
        .cage
        .v
        .iter()
        .enumerate()
        .skip(skip)
        .take(64)
        .map(|(i, v)| json!({"index":i+1,"mm":v}))
        .collect::<Vec<_>>();
    let edges = m
        .cage
        .topology()
        .into_keys()
        .enumerate()
        .skip(skip)
        .take(64)
        .map(|(i, (a, b))| json!({"index":i+1,"vertices":[a+1,b+1]}))
        .collect::<Vec<_>>();
    let faces = m
        .cage
        .f
        .iter()
        .enumerate()
        .skip(skip)
        .take(64)
        .map(|(i, p)| json!({"index":i+1,"vertices":p.iter().map(|v|v+1).collect::<Vec<_>>()}))
        .collect::<Vec<_>>();
    out["page"] = json!({"vertices":vertices,"edges":edges,"faces":faces,"next_offset":(skip+64<m.cage.topology().len().max(m.cage.v.len()).max(m.cage.f.len())).then_some(skip+64)});
    Ok(out)
}
pub fn mesh_save(p: MeshSave) -> Result<Value> {
    use crate::model::{Export, Format};
    let file = Export {
        document_id: String::new(),
        name: p.name,
        format: Format::Stl,
    }
    .filename()?;
    let m = p.shape.build()?;
    m.check_intersections()?;
    let bytes = m.stl()?;
    let path = tempfile::Builder::new()
        .prefix("cage-")
        .tempdir_in(output_dir()?)?
        .keep()
        .join(file);
    std::fs::write(&path, &bytes)?;
    Ok(
        json!({"file":path,"bytes":bytes.len(),"sha256":references::hash(&bytes),"metrics":m.summary()}),
    )
}

impl Freeform {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        let m = self.shape.build()?;
        m.check_intersections()?;
        ensure!(
            m.triangles.len() <= 1024,
            "Use up to 1024 triangles for native COM conversion, or export STL"
        );
        s.budget += m.triangles.len();
        s.add("feature", &self.name)
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let m = self.shape.build()?;
        let body = m.native_body(x)?;
        let before = x.c.obj("SurfaceBodies")?.int("Count")?;
        let bases = x.features()?.obj("NonParametricBaseFeatures")?;
        let feature = if before == 0 {
            bases.make("Add", vec![body.as_arg()])?
        } else {
            // Add can merge an enclosed shell into the existing solid in 2023.
            // Request a separate solid explicitly, then verify the result.
            let def = bases.make("CreateDefinition", vec![])?;
            let entities = x.collection()?;
            entities.call("Add", vec![body.as_arg()])?;
            def.set_ref("BRepEntities", &entities)?;
            def.set("OutputType", 90114)?; // kSolidOutputType
            bases.make("AddByDefinition", vec![def.as_arg()])?
        };
        ensure!(
            x.c.obj("SurfaceBodies")?.int("Count")? == before + 1,
            "Cage did not create a separate body"
        );
        let mut out = feature_report_new(&feature, &self.name, &self.shape)?;
        out["faceted_body"] = m.summary();
        Ok(out)
    }
}
impl Mesh {
    fn native_body(&self, x: &Ctx<'_>) -> Result<Obj> {
        let m = self;
        let def =
            x.a.obj("TransientBRep")?
                .make("CreateSurfaceBodyDefinition", vec![])?;
        let shell = def
            .obj("LumpDefinitions")?
            .make("Add", vec![])?
            .obj("FaceShellDefinitions")?
            .make("Add", vec![])?;
        let faces = shell.obj("FaceDefinitions")?;
        let list = def.obj("VertexDefinitions")?;
        let mut vertices = vec![];
        let mut pts = vec![];
        for &p in &m.cage.v {
            let at = x.p3(p)?;
            vertices.push(list.make("Add", vec![at.as_arg()])?);
            pts.push(at);
        }
        let curves = def.obj("EdgeDefinitions")?;
        let mut used = BTreeMap::<Edge, Obj>::new();
        let tg = x.a.obj("TransientGeometry")?;
        for tri in &m.triangles {
            let plane = tg.make(
                "CreatePlaneByThreePoints",
                tri.iter().map(|&i| pts[i].as_arg()).collect(),
            )?;
            let face = faces.make("Add", vec![plane.as_arg(), false.into()])?;
            let uses = face
                .obj("EdgeLoopDefinitions")?
                .make("Add", vec![])?
                .obj("EdgeUseDefinitions")?;
            for (a, b) in edges(tri) {
                let (i, j) = pair(a, b);
                let edge = match used.entry((i, j)) {
                    std::collections::btree_map::Entry::Occupied(o) => o.into_mut(),
                    std::collections::btree_map::Entry::Vacant(v) => {
                        let line =
                            tg.make("CreateLineSegment", vec![pts[i].as_arg(), pts[j].as_arg()])?;
                        v.insert(curves.make(
                            "Add",
                            vec![vertices[i].as_arg(), vertices[j].as_arg(), line.as_arg()],
                        )?)
                    }
                };
                uses.call("Add", vec![edge.as_arg(), (a != i).into()])?;
            }
        }
        let options =
            x.a.obj("TransientObjects")?
                .make("CreateNameValueMap", vec![])?;
        options.call("Add", vec!["DoStitch".into(), false.into()])?;
        options.call("Add", vec!["MergeFaces".into(), true.into()])?;
        let body = def.transient_body(&options)?;
        ensure!(body.flag("IsSolid")?, "Kernel returned an open shell");
        let volume = body.volume_cm3()? * 1000.;
        ensure!(
            (volume - m.volume).abs() < 0.001 + m.volume * 1e-4,
            "Kernel volume does not match mesh"
        );
        Ok(body)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn build(seed: Seed) -> Result<Mesh> {
        let m = Shape {
            seed,
            origin_mm: None,
            edits: None,
        }
        .build()?;
        m.check_intersections()?;
        Ok(m)
    }
    #[test]
    fn mesh_primitives() -> Result<()> {
        let block = build(Seed::Box {
            size_mm: [2., 3., 4.],
        })?;
        assert!((block.volume - 24.).abs() < 1e-8);
        assert!((block.area - 52.).abs() < 1e-8);
        assert_eq!(block.stl()?.len(), 84 + 12 * 50);
        let sphere = build(Seed::Sphere {
            radius_mm: 5.,
            segments: 32,
            rings: 16,
        })?;
        assert!((sphere.volume - TAU * 250. / 3.).abs() < 10.);
        let cylinder = build(Seed::Cylinder {
            radius_mm: 5.,
            height_mm: 12.,
            segments: 64,
        })?;
        assert!((cylinder.volume - TAU * 150.).abs() < 2.);
        let torus = build(Seed::Torus {
            major_mm: 10.,
            minor_mm: 2.,
            segments: 32,
            sides: 32,
        })?;
        assert!((torus.volume - TAU * TAU * 20.).abs() < 12.);
        Ok(())
    }
    #[test]
    fn bridge_weld() -> Result<()> {
        let mut a = Seed::Box { size_mm: [2.; 3] }.generate()?;
        let other = a.clone();
        a.v.extend(other.v.iter().map(|&p| add(p, [0., 0., 4.])));
        a.f.extend(
            other
                .f
                .iter()
                .map(|p| p.iter().map(|i| i + 8).collect::<Vec<_>>()),
        );
        a.change(&CageEdit::Bridge {
            first: 2,
            second: 7,
            rotation: Some(3),
        })?;
        a.closed()?;
        assert_eq!(a.f.len(), 14);
        a.v.push(a.v[0]);
        a.f[0][3] = 16;
        a.change(&CageEdit::Weld { tolerance_mm: 0.01 })?;
        a.closed()?;
        assert_eq!(a.v.len(), 16);
        Ok(())
    }
    #[test]
    fn contact_screen() {
        let a = [[0., 0., 0.], [2., 0., 0.], [0., 2., 0.]];
        assert!(contact(a, [[0.5, 0.5, -1.], [0.5, 0.5, 1.], [1., 0., 1.]]));
        assert!(contact(a, [[0.5, 0.5, 0.], [0.5, 0.7, 0.], [0.6, 0.6, 0.]]));
        assert!(!contact(a, [[2., 2., 0.], [2., 1., 0.], [1., 2., 0.]]));
    }
    #[test]
    fn subdivision() -> Result<()> {
        let m = Shape {
            seed: Seed::Box { size_mm: [10.; 3] },
            origin_mm: Some([3., 4., 5.]),
            edits: Some(vec![
                CageEdit::Extrude {
                    face: 2,
                    delta_mm: [0., 0., 5.],
                    inset_fraction: Some(0.2),
                },
                CageEdit::Subdivide { levels: 2 },
            ]),
        }
        .build()?;
        m.check_intersections()?;
        assert_eq!(m.cage.f.len(), 160);
        assert_eq!(m.triangles.len(), 320);
        assert!(m.volume > 0.);
        Ok(())
    }
}
