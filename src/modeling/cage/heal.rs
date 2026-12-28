//! Audit polygon soups including disconnected, open and intersecting components.
//! Keep the diagnostic read-only. Materialization uses the existing guarded cage path.
use super::*;
mod boundary;
mod repair;
mod solidify;
pub use repair::*;
type Facet = [P3; 3];
const EPS: f64 = 1e-8;
request!(MeshHeal {
    input:MeshInput,
    /// Optional independent winding-cell reconstruction or STEP sheet sewing. Exclusive with legacy audit options.
    solidify:Option<solidify::Solidify>,
    /// Include nearby disjoint pairs up to this distance (mm).
    near_mm:Option<f64>,
    /// Zero-based offset into the contact list. Each page holds 128 contacts.
    offset:Option<u32>,
    /// Extract the positive-winding material boundary, if it is one valid closed shell.
    repair:Option<bool>
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum MeshInput {
    Triangles {
        triangles_mm: Vec<Facet>,
    },
    File {
        file: FrameImport,
    },
    Part {
        source: Source,
        body: i32,
        chord_mm: Option<f64>,
    },
    Shape {
        shape: Shape,
    },
}

fn normal([a, b, c]: Facet) -> P3 {
    cross(sub(b, a), sub(c, a))
}
fn unit(n: P3) -> P3 {
    mul(n, 1. / norm(n))
}
fn sides([a, b, c]: Facet) -> [(P3, P3); 3] {
    [(a, b), (b, c), (c, a)]
}
fn inside(p: P3, t: Facet, n: P3) -> bool {
    sides(t).into_iter().all(|(a, b)| {
        let e = sub(b, a);
        // An offset half-plane can extend arbitrarily far past a sharp
        // corner. Near-boundary tests belong to the finite edges instead.
        dot(cross(e, sub(p, a)), n) >= 0.
    })
}
fn project(p: P3, a: P3, b: P3) -> P3 {
    let e = sub(b, a);
    add(a, mul(e, (dot(e, sub(p, a)) / dot(e, e)).clamp(0., 1.)))
}
struct Closest {
    d: f64,
    pair: [P3; 2],
    hits: Vec<P3>,
}
impl Closest {
    fn test(&mut self, a: P3, b: P3, flip: bool) {
        let d = distance(a, b);
        if d < self.d {
            self.d = d;
            self.pair = if flip { [b, a] } else { [a, b] }
        }
        if d <= EPS && self.hits.iter().all(|p| distance(*p, a) > EPS) {
            self.hits.push(a)
        }
    }
    fn find(a: Facet, b: Facet) -> Self {
        let mut r = Self {
            d: f64::INFINITY,
            pair: [[0.; 3]; 2],
            hits: vec![],
        };
        for (s, t, flip) in [(a, b, false), (b, a, true)] {
            let n = unit(normal(t));
            for (p, q) in sides(s) {
                let d = dot(sub(p, t[0]), n);
                let foot = sub(p, mul(n, d));
                if inside(foot, t, n) {
                    r.test(p, foot, flip)
                }
                let h = dot(sub(q, t[0]), n);
                if d * h < 0. {
                    let cut = add(p, mul(sub(q, p), d / (d - h)));
                    if inside(cut, t, n) {
                        r.test(cut, cut, flip)
                    }
                }
                for (x, y) in sides(t) {
                    r.test(p, project(p, x, y), flip)
                }
            }
        }
        // Interior stationary point of two finite segments, including skew edges.
        for (p, q) in sides(a) {
            for (x, y) in sides(b) {
                let (e, f, g) = (sub(q, p), sub(y, x), sub(x, p));
                let n = cross(e, f);
                let den = dot(n, n);
                if den <= 0. {
                    continue;
                }
                let u = dot(cross(g, f), n) / den;
                let v = dot(cross(g, e), n) / den;
                if (0.0..=1.).contains(&u) && (0.0..=1.).contains(&v) {
                    r.test(add(p, mul(e, u)), add(x, mul(f, v)), false)
                }
            }
        }
        r
    }
}
fn index_soup(t: &[Facet]) -> Result<(Vec<P3>, Vec<Tri>)> {
    ensure!((1..=16384).contains(&t.len()), "Expected 1-16384 triangles");
    let mut points = vec![];
    let mut map = BTreeMap::new();
    let mut ids = vec![];
    for (i, &tri) in t.iter().enumerate() {
        for p in tri {
            coord(p)?
        }
        let longest = sides(tri)
            .into_iter()
            .map(|(a, b)| distance(a, b))
            .fold(0., f64::max);
        ensure!(
            norm(normal(tri)) > (longest * EPS).max(1e-9),
            "Degenerate triangle {}",
            i + 1
        );
        ids.push(tri.map(|p| {
            let key = p.map(|x| if x == 0. { 0 } else { x.to_bits() });
            *map.entry(key).or_insert_with(|| {
                points.push(p);
                points.len() - 1
            })
        }));
    }
    Ok((points, ids))
}
fn audit(t: Vec<Facet>, near: f64, start: usize, repair: bool) -> Result<Value> {
    inspect_soup(t, near, start, repair, None)
}
fn inspect_soup(
    t: Vec<Facet>,
    near: f64,
    start: usize,
    repair: bool,
    caps: Option<&[usize]>,
) -> Result<Value> {
    let (points, ids) = index_soup(&t)?;
    let mut adj = BTreeMap::new();
    for tri in &ids {
        for (a, b) in edges(tri) {
            let entry = adj.entry(pair(a, b)).or_insert([0_u32; 2]);
            entry[usize::from(a > b)] += 1;
        }
    }
    let bad = adj.values().filter(|v| **v != [1, 1]).count();
    let ranges = t
        .iter()
        .map(|s| [bounds(s, 0), bounds(s, 1), bounds(s, 2)])
        .collect::<Vec<_>>();
    let mut order = (0..t.len()).collect::<Vec<_>>();
    order.sort_by(|&i, &j| ranges[i][0].0.total_cmp(&ranges[j][0].0));
    let mut events = vec![];
    let (mut visits, mut close, mut cuts) = (0, 0, 0);
    let mut split = vec![vec![]; t.len()];
    let gap = near.max(EPS);
    for (k, &i) in order.iter().enumerate() {
        let x = ranges[i];
        for &j in &order[k + 1..] {
            let y = ranges[j];
            if y[0].0 > x[0].1 + gap {
                break;
            }
            if (1..3).any(|d| y[d].0 > x[d].1 + gap || y[d].1 < x[d].0 - gap) {
                continue;
            }
            visits += 1;
            ensure!(
                visits <= 2_000_000,
                "Too many candidate pairs. Reduce proximity or isolate a region"
            );
            let shared = ids[i].iter().filter(|v| ids[j].contains(v)).count();
            if shared > 0 && !control::adjacent_overlap(ids[i], ids[j], &points) {
                continue;
            }
            let r = Closest::find(t[i], t[j]);
            if shared == 0 && r.d > gap {
                continue;
            }
            let is_cut = shared > 0 || r.d <= EPS;
            let category = if is_cut {
                cuts += 1;
                if repair {
                    ensure!(cuts <= 16384, "Too many intersections to repair");
                    split[i].push(j);
                    split[j].push(i);
                }
                match shared {
                    3 => "duplicate",
                    2 => "edge_fold",
                    1 => "vertex_overlap",
                    _ if norm(cross(unit(normal(t[i])), unit(normal(t[j])))) < 1e-10 => "coplanar",
                    _ if r.hits.len() >= 2 => "crossing",
                    _ => "touch",
                }
            } else {
                close += 1;
                "near"
            };
            if cuts + close > start && events.len() < 128 {
                events.push(json!({"facets":[i+1,j+1],"kind":category,"distance_mm":r.d,
                    "closest_mm":r.pair,"contact_points_mm":r.hits}));
            }
        }
    }
    let total = cuts + close;
    ensure!(start <= total, "Offset past last pair");
    let next = (start + events.len() < total).then_some(start + events.len());
    let mut result = json!({"facets":t.len(),"vertices":points.len(),"edge_defects":bad,"intersections":cuts,
        "near_pairs":close,"contacts":events,"offset":start,"next":next,"epsilon_mm":EPS,
        "scope":"Triangle pairs beyond their common simplex, exact coordinate indexing. OBJ polygons use fan triangulation. IPT facets approximate the source and do not certify the native surface."});
    if repair {
        ensure!(
            bad == 0,
            "Repair needs consistently oriented closed input. Found {bad} unmatched or non-manifold edges"
        );
        let (m, review) = boundary::extract(&t, &split, caps)?;
        let metrics = m.summary();
        let shape = exchange::shape(m.cage);
        result["repair"] = json!({"shape":shape,"metrics":metrics,"method":"positive_winding","single_closed_shell":true,
            "triangles_within_native_limit":m.triangles.len()<=1024});
        if let Some(review) = review {
            result["repair"]["winding_review"] = review;
        }
    }
    Ok(result)
}
pub fn mesh_heal(p: MeshHeal) -> Result<Value> {
    if let Some(job) = p.solidify {
        ensure!(
            p.near_mm.is_none() && p.offset.is_none() && p.repair.is_none(),
            "Use solidify separately from the mesh diagnostic"
        );
        return job.make(p.input);
    }
    let near = p.near_mm.unwrap_or(0.);
    ensure!((0.0..=1000.).contains(&near), "Invalid proximity");
    let run = |t| {
        audit(
            t,
            near,
            p.offset.unwrap_or_default() as usize,
            p.repair.unwrap_or(false),
        )
    };
    match p.input {
        MeshInput::Triangles { triangles_mm } => run(triangles_mm),
        MeshInput::File { file } => {
            let (t, h) = file.facets()?;
            let mut v = run(t)?;
            v["file_sha256"] = json!(h);
            Ok(v)
        }
        MeshInput::Shape { shape } => run(exchange::triangles(&shape.build()?.cage)),
        MeshInput::Part {
            source,
            body,
            chord_mm,
        } => source.read(|_, _, c| {
            let chord = chord_mm.unwrap_or(0.05);
            ensure!(
                body >= 1 && (0.0001..=10.).contains(&chord),
                "Invalid body or chord"
            );
            let m = c.obj("SurfaceBodies")?.item(body)?.facets(chord)?;
            let mut v = run(m.tris.iter().map(|t| t.map(|i| m.pts[i])).collect())?;
            v["chord_mm"] = json!(chord);
            Ok(v)
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn sharp_corner_does_not_extend_beyond_its_vertex() {
        let t = [[0., 0., 0.], [10000., 0., 0.], [10000., 0.00001, 0.]];
        let s = [[-5., 0., 0.], [0., -100., 100.], [0., 100., 100.]];
        let d = 500. / 10025f64.sqrt();
        for (a, b) in [(t, s), (s, t)] {
            let r = Closest::find(a, b);
            assert!(r.hits.is_empty() && (r.d - d).abs() < 1e-8);
        }
    }
}
