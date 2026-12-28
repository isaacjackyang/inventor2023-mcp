//! Each XY strip is split at profile crossings. Stacked prisms are for
//! rasterization only, never exported as boundary representations.
use super::*;
use crate::com::Facets;
use cage::{add, cross};
use select::{dot, sub, unit};

request!(PlasticView{
 design:Plastic,
 /// Lips or snap fits only. Zero seats both parts, positive mm separates them for display.
 pair_gap_mm:Option<f64>,
 size:Option<usize>,eye:Option<P3>
});
struct Mesh {
    data: Facets,
    colors: Vec<[u8; 3]>,
    volume: f64,
}
impl Mesh {
    fn new() -> Self {
        Self {
            data: Facets {
                pts: vec![],
                normals: vec![],
                tris: vec![],
            },
            colors: vec![],
            volume: 0.,
        }
    }
    fn quad(&mut self, [a, b, c, d]: [P3; 4], color: [u8; 3]) {
        for [u, v, w] in [[a, b, c], [a, c, d]] {
            let Ok(n) = unit(cross(sub(v, u), sub(w, u))) else {
                continue;
            };
            let i = self.data.pts.len();
            self.data.pts.extend([u, v, w]);
            self.data.normals.extend([n; 3]);
            self.data.tris.push([i, i + 1, i + 2]);
            self.colors.push(color);
        }
    }
    fn prism(&mut self, p: [P2; 4], z: f64, color: [u8; 3]) {
        let lo = p.map(|[x, y]| [x, y, 0.]);
        let hi = p.map(|[x, y]| [x, y, z]);
        self.volume += (p[1][0] - p[0][0]) * (p[2][1] - p[1][1] + p[3][1] - p[0][1]) * 0.5 * z;
        self.quad(hi, color);
        self.quad([lo[3], lo[2], lo[1], lo[0]], color);
        for i in 0..4 {
            let j = (i + 1) % 4;
            self.quad([lo[i], lo[j], hi[j], hi[i]], color);
        }
    }
}
struct Edge {
    a: P2,
    b: P2,
    pad: usize,
}
impl Edge {
    fn y(&self, x: f64) -> f64 {
        self.a[1] + (x - self.a[0]) / (self.b[0] - self.a[0]) * (self.b[1] - self.a[1])
    }
}
// Decompose an exposed, planar shoulder by an even/odd scan through both
// boundaries. The upper tier may have a different number of vertices or
// concavities. The opening is strictly contained by the lower outline.
fn cap(mesh: &mut Mesh, outer: &[P3], inner: &[P3], color: [u8; 3]) -> Result<()> {
    let z = outer[0][2];
    let mut xs = Vec::new();
    let mut edges = Vec::new();
    for ring in [outer, inner] {
        for (p, q) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            xs.push(p[0]);
            if (p[0] - q[0]).abs() < 1e-11 {
                continue;
            }
            let (a, b) = if p[0] < q[0] { (p, q) } else { (q, p) };
            edges.push(Edge {
                a: [a[0], a[1]],
                b: [b[0], b[1]],
                pad: 0,
            });
        }
    }
    xs.sort_by(f64::total_cmp);
    xs.dedup_by(|a, b| (*a - *b).abs() < 1e-11);
    for pair in xs.windows(2) {
        let (l, r) = (pair[0], pair[1]);
        let x = l.midpoint(r);
        let mut cuts = edges
            .iter()
            .filter(|e| e.a[0] < x && x < e.b[0])
            .collect::<Vec<_>>();
        cuts.sort_by(|a, b| a.y(x).total_cmp(&b.y(x)));
        let (pairs, remainder) = cuts.as_chunks::<2>();
        for p in pairs {
            let (a, b) = (p[0], p[1]);
            mesh.quad(
                [
                    [l, a.y(l), z],
                    [r, a.y(r), z],
                    [r, b.y(r), z],
                    [l, b.y(l), z],
                ],
                color,
            );
        }
        ensure!(remainder.is_empty(), "Unpaired shoulder boundary");
    }
    Ok(())
}
fn draw_shell(p: &Plan, mesh: &mut Mesh, color: [u8; 3]) -> Result<f64> {
    let [Outline::Sector { profile: wall }] = p.pads[0].outlines.as_slice() else {
        bail!("Missing wall")
    };
    let [ri, ro] = [wall.inner_radius_mm, wall.outer_radius_mm];
    let mut volume = 0.;
    // Split at every window boundary before tessellation. No chord can
    // bridge an opening, even one narrower than the angular sample spacing.
    let mut strip = |start: f64, end: f64, lo: f64, hi: f64| {
        let n = ((end - start) * 192. / 360.).ceil().max(1.) as usize;
        let delta = (end - start).to_radians() / n as f64;
        let at = |index: usize, r: f64| {
            let (s, c) = (start.to_radians() + index as f64 * delta).sin_cos();
            [r * c, r * s]
        };
        for i in 0..n {
            let corners = [at(i, ri), at(i, ro), at(i + 1, ro), at(i + 1, ri)];
            let a = corners.map(|[x, y]| [x, y, lo]);
            let b = corners.map(|[x, y]| [x, y, hi]);
            mesh.quad(b, color);
            mesh.quad([a[3], a[2], a[1], a[0]], color);
            for k in 0..4 {
                let j = (k + 1) % 4;
                mesh.quad([a[k], a[j], b[j], b[k]], color);
            }
            volume += 0.5 * (hi - lo) * (ro - ri) * (ro + ri) * delta.sin();
        }
    };
    let mut z = 0.;
    for pad in &p.pads[1..] {
        let bottom = pad
            .station
            .as_ref()
            .context("Missing window datum")?
            .base_z
            .mm;
        let top = bottom + pad.depth.mm;
        strip(0., 90., z, bottom);
        let mut edge = 0.;
        for outline in &pad.outlines {
            let Outline::Sector { profile } = outline else {
                bail!("Missing angular cut")
            };
            strip(edge, profile.start_deg, bottom, top);
            edge = profile.end_deg;
        }
        strip(edge, 90., bottom, top);
        z = top;
    }
    strip(0., 90., z, p.size_mm[2]);
    ensure!(
        (volume - p.volume_mm3).abs() < p.volume_mm3 * 2e-4,
        "Cylindrical display volume mismatch"
    );
    mesh.volume += volume;
    Ok(volume)
}
fn draw(p: &Plan, mesh: &mut Mesh, color: [u8; 3]) -> Result<f64> {
    if p.cylindrical() {
        return draw_shell(p, mesh, color);
    }
    if let Some(tiers) = p.rest_rings()? {
        let start = mesh.data.pts.len();
        let base = &tiers[0].0;
        mesh.quad([base[3], base[2], base[1], base[0]], color);
        for (i, (lo, hi)) in tiers.iter().enumerate() {
            for k in 0..lo.len() {
                let j = (k + 1) % lo.len();
                mesh.quad([lo[k], lo[j], hi[j], hi[k]], color);
            }
            cap(
                mesh,
                hi,
                tiers.get(i + 1).map_or(&[], |(ring, _)| ring.as_slice()),
                color,
            )?;
        }
        // Integrate the displayed shell independently, including both shoulders.
        let volume: f64 = mesh.data.pts[start..]
            .as_chunks::<3>()
            .0
            .iter()
            .map(|t| dot(t[0], cross(t[1], t[2])) / 6.)
            .sum();
        let expected = if p.circular_support() {
            let d = std::f64::consts::TAU / 192.;
            let panel = p.size_mm[0] * p.size_mm[1] * p.pads[0].depth.mm;
            panel + (p.volume_mm3 - panel) * d.sin() / d
        } else {
            p.volume_mm3
        };
        ensure!(
            (volume - expected).abs() < 1e-6_f64.max(p.volume_mm3 * 1e-8),
            "Support mesh volume mismatch"
        );
        mesh.volume += volume;
        return Ok(volume);
    }
    let mut edges = vec![];
    let mut xs = vec![];
    for (pad, step) in p.pads.iter().enumerate() {
        for outline in &step.outlines {
            let pts = match outline {
                Outline::Sector { .. } => bail!("Angular profile outside a cylindrical grill"),
                Outline::Rounded { corners } => corners
                    .iter()
                    .flat_map(|q| (0..=48).map(move |j| q.at(j as f64 / 48.)))
                    .collect(),
                Outline::Polygon { points } => {
                    points.iter().map(|[x, y]| [x.mm, y.mm]).collect::<Vec<_>>()
                }
                Outline::Circle {
                    center: [x, y],
                    diameter,
                } => (0..192)
                    .map(|i| {
                        let (s, c) = (i as f64 * std::f64::consts::TAU / 192.).sin_cos();
                        [x.mm + diameter.mm * 0.5 * c, y.mm + diameter.mm * 0.5 * s]
                    })
                    .collect(),
            };
            for (&a, &b) in pts.iter().zip(pts.iter().cycle().skip(1)) {
                xs.push(a[0]);
                if (a[0] - b[0]).abs() > 1e-10 {
                    edges.push(if a[0] < b[0] {
                        Edge { a, b, pad }
                    } else {
                        Edge { a: b, b: a, pad }
                    });
                }
            }
        }
    }
    for (i, e) in edges.iter().enumerate() {
        for f in &edges[..i] {
            let lo = e.a[0].max(f.a[0]);
            let hi = e.b[0].min(f.b[0]);
            if hi <= lo {
                continue;
            }
            let a = e.y(lo) - f.y(lo);
            let b = e.y(hi) - f.y(hi);
            if a * b < 0. {
                xs.push(lo + (hi - lo) * a / (a - b));
            }
        }
    }
    xs.sort_by(f64::total_cmp);
    xs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let before = mesh.volume;
    for pair in xs.windows(2) {
        let (l, r) = (pair[0], pair[1]);
        let mid = 0.5 * (l + r);
        let mut cuts = edges
            .iter()
            .filter(|e| e.a[0] < mid && mid < e.b[0])
            .collect::<Vec<_>>();
        cuts.sort_by(|a, b| a.y(mid).total_cmp(&b.y(mid)));
        let mut inside = vec![false; p.pads.len()];
        for pair in cuts.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            inside[a.pad] = !inside[a.pad];
            if b.y(mid) - a.y(mid) < 1e-9 {
                continue;
            }
            let mut z = 0_f64;
            for (step, active) in p.pads.iter().zip(&inside) {
                if !active {
                    continue;
                }
                if step.cut {
                    ensure!(step.depth.mm >= z, "Preview supports through cuts only");
                    z = 0.;
                } else {
                    z = z.max(step.depth.mm);
                }
            }
            if z > 0. {
                mesh.prism(
                    [[l, a.y(l)], [r, a.y(r)], [r, b.y(r)], [l, b.y(l)]],
                    z,
                    color,
                );
            }
        }
    }
    Ok(mesh.volume - before)
}
impl Plastic {
    fn pair(&self) -> Result<(Plan, Plan, &'static str)> {
        let mut v = serde_json::to_value(self)?;
        let (other, primary, key) = match &self.shape {
            PlasticShape::Lip { side, .. } => (
                if *side == LipSide::Tongue {
                    "socket"
                } else {
                    "tongue"
                },
                *side == LipSide::Tongue,
                "socket_to_tongue",
            ),
            PlasticShape::SnapFit { side, .. } => (
                if *side == SnapSide::Hook {
                    "keeper"
                } else {
                    "hook"
                },
                *side == SnapSide::Hook,
                "keeper_to_hook",
            ),
            _ => bail!("pair_gap_mm only applies to lip or snap_fit"),
        };
        v["shape"]["side"] = json!(other);
        let mate = serde_json::from_value::<Plastic>(v)?.plan()?;
        let own = self.plan()?;
        Ok(if primary {
            (own, mate, key)
        } else {
            (mate, own, key)
        })
    }
}
pub fn plastic_view(v: PlasticView) -> Result<(Value, Vec<u8>)> {
    let mut mesh = Mesh::new();
    let mut parts = vec![];
    let blue = [43, 151, 191];
    let gold = [248, 161, 64];
    let mut append = |plan: &Plan,
                      color: [u8; 3],
                      transform: Option<([P3; 3], P3)>|
     -> Result<()> {
        let offset = mesh.data.pts.len();
        let volume = draw(plan, &mut mesh, color)?;
        if let Some((r, t)) = transform {
            for p in &mut mesh.data.pts[offset..] {
                *p = add(r.map(|row| dot(row, *p)), t);
            }
            for n in &mut mesh.data.normals[offset..] {
                *n = r.map(|row| dot(row, *n));
            }
        }
        parts.push(json!({"solid":plan.pads.last().map(|p|&p.name),"rgb":color,"size_mm":plan.size_mm,"volume_mm3":plan.volume_mm3,"display_volume_mm3":volume,"transform":transform}));
        Ok(())
    };
    if let Some(gap) = v.pair_gap_mm {
        ensure!((0.0..=10000.).contains(&gap), "Invalid display separation");
        let (a, b, key) = v.design.pair()?;
        let info = &a.metrics[key];
        let r = serde_json::from_value::<[P3; 3]>(info["rotation"].clone())?;
        let mut t = serde_json::from_value::<P3>(info["translation_mm"].clone())?;
        t[2] += gap;
        append(&a, blue, None)?;
        append(&b, gold, Some((r, t)))?;
    } else {
        append(&v.design.plan()?, blue, None)?;
    }
    let image = quality::render_mesh(
        RenderBody {
            shape: None,
            source: None,
            body: None,
            chord_mm: None,
            eye: v.eye,
            style: None,
            pull: None,
            min_draft_deg: None,
            size: v.size,
        },
        Some((mesh.data, mesh.colors)),
    )?;
    Ok((
        json!({"parts":parts,"scope":"Offline nominal geometry. Curves use 192 chords per full turn. Optional pair gap translates the second part along Z for display only."}),
        image,
    ))
}
