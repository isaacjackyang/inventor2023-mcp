//! Piecewise affine envelope of the selected, trimmed face.
//! A ray may cross the same B-Rep face more than once. Subtract only
//! those projected pieces where another positive hit wins at that XY.
use super::*;

#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy, PartialEq)]
#[serde(rename_all = "snake_case")]
pub(super) enum Solution {
    Nearest,
    Farthest,
}

type Polygon = Vec<P3>;
fn area(poly: &[P3]) -> f64 {
    linear_integral(poly, |_| 1.)
}
fn clip_to(ring: &[P3], input: &[P3]) -> Polygon {
    let mut p = input.to_vec();
    let mut tmp = vec![];
    let mut a = ring[ring.len() - 1];
    for &b in ring {
        if p.len() < 3 {
            break;
        }
        clip(&p, &mut tmp, |q| side(a, b, q));
        std::mem::swap(&mut p, &mut tmp);
        a = b;
    }
    p
}
fn charge(budget: &mut usize, cost: usize) -> Result<()> {
    *budget = budget.checked_sub(cost).context(
        "Curved termination is too complex. Adjust chord_mm or reduce the number of profiles",
    )?;
    Ok(())
}
struct Candidate {
    footprint: Polygon,
    facet: Facet,
}
impl Candidate {
    fn from(f: &Facet, w: &Window, budget: &mut usize) -> Result<Option<Self>> {
        if f.x.0 >= w.x.1 || f.x.1 <= w.x.0 || f.y.0 >= w.y.1 || f.y.1 <= w.y.0 {
            return Ok(None);
        }
        charge(budget, w.ring.len())?;
        let mut forward = vec![];
        clip(&f.t, &mut forward, |p| p[2]);
        let footprint = clip_to(&w.ring, &forward);
        if area(&footprint) <= 1e-13 {
            return Ok(None);
        }
        let facet = Facet {
            t: f.t,
            area2: f.area2,
            x: range(&footprint, 0),
            y: range(&footprint, 1),
            sign: 1.,
        };
        Ok(Some(Self { footprint, facet }))
    }
}
fn range(pts: &[P3], i: usize) -> (f64, f64) {
    pts.iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| {
            (a.min(p[i]), b.max(p[i]))
        })
}
fn hidden(p: &[P3], other: &Facet, nearest: bool, tie: bool) -> Polygon {
    let mut overlap = clip_to(&other.t, p);
    if area(&overlap) <= 1e-13 {
        return vec![];
    }
    let mut tmp = vec![];
    clip(&overlap, &mut tmp, |q| other.height(q));
    let advantage = |q: P3| (q[2] - other.height(q)) * if nearest { 1. } else { -1. };
    if tmp.iter().all(|&q| advantage(q).abs() <= 1e-10) {
        return if tie { tmp } else { vec![] };
    }
    clip(&tmp, &mut overlap, advantage);
    overlap
}
// Partition P minus an intersecting convex polygon without making
// non-convex rings. Discard zero-length sides left by vertex clips.
fn subtract(mut p: Polygon, mask: &[P3], out: &mut Vec<Polygon>, budget: &mut usize) -> Result<()> {
    let mut a = mask[mask.len() - 1];
    for &b in mask {
        if (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-13 {
            continue;
        }
        charge(budget, p.len() + 1)?;
        let mut rem = vec![];
        clip(&p, &mut rem, |q| side(b, a, q));
        if area(&rem) > 1e-13 {
            out.push(rem)
        }
        let mut inner = vec![];
        clip(&p, &mut inner, |q| side(a, b, q));
        p = inner;
        a = b;
    }
    Ok(())
}

struct Tile {
    w: Window,
    cap: Cap,
    sign: f64,
    slope: f64,
}
#[derive(Default)]
struct Sheet {
    tiles: Vec<Tile>,
    footprint: Sum,
    covered: Sum,
    redundant: Sum,
}
impl Sheet {
    fn add(
        &mut self,
        w: &Window,
        sign: f64,
        facets: &[Facet],
        selection: Solution,
        budget: &mut usize,
    ) -> Result<()> {
        self.footprint.add(sign * area(&w.ring));
        charge(budget, facets.len())?;
        let mut hits = vec![];
        for f in facets {
            if let Some(c) = Candidate::from(f, w, budget)? {
                hits.push(c);
            }
        }
        hits.sort_by(|a, b| a.facet.x.0.total_cmp(&b.facet.x.0));
        let mut start = 0;
        for (i, c) in hits.iter().enumerate() {
            let a = &c.facet;
            while hits[start].facet.x.1 <= a.x.0 {
                start += 1
            }
            let mut parts = vec![c.footprint.clone()];
            for (k, item) in hits[start..].iter().enumerate() {
                let b = &item.facet;
                if b.x.0 >= a.x.1 || parts.is_empty() {
                    break;
                }
                charge(budget, 1)?;
                let j = start + k;
                if i == j || b.x.1 <= a.x.0 || b.y.0 >= a.y.1 || b.y.1 <= a.y.0 {
                    continue;
                }
                let mut kept = vec![];
                for p in parts {
                    charge(budget, p.len() + 1)?;
                    let mask = hidden(&p, b, selection == Solution::Nearest, j < i);
                    if area(&mask) > 1e-13 {
                        self.redundant.add(sign * area(&mask));
                        subtract(p, &mask, &mut kept, budget)?;
                    } else {
                        kept.push(p)
                    }
                }
                parts = kept;
            }
            let [u, v, t] = a.t;
            let n = cross(sub(v, u), sub(t, u));
            let (dx, dy) = (-n[0] / n[2], -n[1] / n[2]);
            let cap = Cap::Plane {
                h: u[2] - dx * u[0] - dy * u[1],
                dx,
                dy,
            };
            // Shared projected triangle edges can leave a few ulps
            // of an occluded layer. Bound the total discarded area by
            // the full-coverage check before allowing a native feature.
            let negligible = (area(&w.ring) * 1e-12).max(1e-10);
            for ring in parts {
                if area(&ring) <= negligible {
                    continue;
                }
                ensure!(
                    ring.iter().all(|&p| (cap.height(p) - p[2]).abs() < 1e-5),
                    "Unstable termination triangle. Move away from the silhouette"
                );
                self.covered.add(sign * area(&ring));
                self.tiles.push(Tile {
                    w: Window {
                        x: range(&ring, 0),
                        y: range(&ring, 1),
                        ring,
                    },
                    cap,
                    sign,
                    slope: 1f64.hypot(dx.hypot(dy)),
                });
            }
        }
        Ok(())
    }
    fn projected(&self, solid: &Surface) -> f64 {
        let mut total = Sum::default();
        for t in &self.tiles {
            total.add(t.sign * t.w.integrate(solid, Some(t.cap)));
        }
        total.value
    }
    // Integrate the solid indicator on the actual end surface. For a
    // drilled ToExtent with no returned reference we need a physical
    // floor at each center, not just a through intersection upstream.
    fn floor_in(&self, solid: &Surface) -> bool {
        let mut land = Sum::default();
        let mut cut = vec![];
        for tile in &self.tiles {
            let w = &tile.w;
            for f in &solid.faces {
                if f.x.0 >= w.x.1 {
                    break;
                }
                if f.x.1 <= w.x.0 || f.y.1 <= w.y.0 || f.y.0 >= w.y.1 {
                    continue;
                }
                let p = clip_to(&w.ring, &f.t);
                clip(&p, &mut cut, |q| q[2] - tile.cap.height(q) - 1e-6);
                land.add(tile.sign * f.sign * area(&cut));
            }
        }
        land.value > self.footprint.value * 1e-6 + 1e-8
    }
    fn complete(&self) -> Result<bool> {
        let area = self.footprint.value;
        let eps = 1e-9 * area + 1e-8;
        ensure!(
            area > eps && (-eps..=area + eps).contains(&self.covered.value),
            "Inconsistent projected curve coverage"
        );
        Ok(area - self.covered.value <= eps)
    }
    fn depth(&self) -> Option<[f64; 2]> {
        self.tiles
            .iter()
            .filter(|t| t.sign > 0.)
            .flat_map(|t| &t.w.ring)
            .map(|p| [p[2], p[2]])
            .reduce(|[a, b], [c, d]| [a.min(c), b.max(d)])
    }
    fn contains(&self, q: P3, chord: f64) -> bool {
        // Check sampled points strictly on this branch, allowing the
        // local projection of a chord error along the tool direction.
        let mut winding = 0.;
        for tile in &self.tiles {
            let w = &tile.w;
            if !(w.x.0 - 1e-6..=w.x.1 + 1e-6).contains(&q[0])
                || !(w.y.0 - 1e-6..=w.y.1 + 1e-6).contains(&q[1])
            {
                continue;
            }
            let mut a = w.ring[w.ring.len() - 1];
            if w.ring.iter().all(|&b| {
                let inside = side(a, b, q) >= -1e-7 * (b[0] - a[0]).hypot(b[1] - a[1]);
                a = b;
                inside
            }) && (tile.cap.height(q) - q[2]).abs() <= tile.slope * chord * 2. + 1e-5
            {
                winding += tile.sign;
            }
        }
        winding > 0.
    }
}
// Reconstruct disjoint trapezoids before measuring depth extrema.
// Signed triangle fans cancel in a volume sum but their diagonals and
// retained islands must not extend the reported range of depths.
fn strips(windows: &[(Window, f64)], budget: &mut usize) -> Result<Vec<Window>> {
    let mut xs = Vec::new();
    let mut edges = vec![];
    let mut expected = Sum::default();
    for (w, sign) in windows {
        expected.add(sign * area(&w.ring));
        let mut p = w.ring[w.ring.len() - 1];
        for &q in &w.ring {
            xs.push(q[0]);
            if p[0] < q[0] {
                edges.push((p, q, *sign))
            } else if p[0] > q[0] {
                edges.push((q, p, -*sign))
            }
            p = q;
        }
    }
    xs.sort_by(f64::total_cmp);
    xs.dedup();
    let mut parts = vec![];
    let mut result = Sum::default();
    for pair in xs.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if b - a < 1e-12 {
            continue;
        }
        charge(budget, edges.len())?;
        let mut lines = vec![];
        for &(u, v, s) in &edges {
            if u[0] > a || v[0] < b {
                continue;
            }
            let y = |x: f64| u[1] + (x - u[0]) / (v[0] - u[0]) * (v[1] - u[1]);
            lines.push((y(a), y(b), s));
        }
        // Pair identical diagonals before sorting the real boundaries
        // by height. This also handles a diagonal across a concavity.
        lines.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
        let mut boundary: Vec<(f64, f64, f64)> = vec![];
        for (l, r, s) in lines {
            if let Some(t) = boundary.last_mut()
                && (t.0 - l).abs() < 1e-10
                && (t.1 - r).abs() < 1e-10
            {
                t.2 += s;
            } else {
                boundary.push((l, r, s))
            }
        }
        boundary.retain(|t| t.2 != 0.);
        boundary.sort_by(|a, b| (a.0 + a.1).total_cmp(&(b.0 + b.1)));
        ensure!(boundary.len().is_multiple_of(2), "Unpaired profile edges");
        for lines in boundary.as_chunks::<2>().0 {
            let (l, r, enter) = lines[0];
            let (u, v, exit) = lines[1];
            ensure!(
                enter == 1. && exit == -1. && u >= l - 1e-9 && v >= r - 1e-9,
                "Inconsistent contour winding"
            );
            let ring = vec![[a, l, 0.], [b, r, 0.], [b, v, 0.], [a, u, 0.]];
            result.add(area(&ring));
            parts.push(Window {
                x: (a, b),
                y: (l.min(r), u.max(v)),
                ring,
            });
        }
    }
    ensure!(
        (result.value - expected.value).abs() < expected.value * 1e-9 + 1e-8,
        "Inconsistent profile area after decomposition"
    );
    Ok(parts)
}
struct Profile {
    outer: Sheet,
    inner: Option<Sheet>,
}
impl Profile {
    fn make(a: &Aperture, facets: &[Facet], s: Solution, budget: &mut usize) -> Result<Self> {
        let mut outer = Sheet::default();
        let inner = match a {
            Aperture::Drill(d) => {
                outer.add(d.outer_bore(), 1., facets, s, budget)?;
                let mut inscribed = Sheet::default();
                inscribed.add(d.inner_bore(), 1., facets, s, budget)?;
                Some(inscribed)
            }
            Aperture::Region(windows) => {
                if windows.iter().any(|(_, sign)| *sign < 0.) {
                    for w in strips(windows, budget)? {
                        outer.add(&w, 1., facets, s, budget)?;
                    }
                } else {
                    for (w, sign) in windows {
                        outer.add(w, *sign, facets, s, budget)?;
                    }
                }
                None
            }
        };
        Ok(Self { outer, inner })
    }
    fn measure(&self, ap: &Aperture, solid: &Surface, mesh: &Facets) -> Contribution {
        let top = self.outer.projected(solid);
        if let (Aperture::Drill(d), Some(inner)) = (ap, &self.inner) {
            let mut through = d.measure(solid, mesh, None);
            through.contained = inner.floor_in(solid);
            through.cut[0] += inner.projected(solid) - d.inner_bore().removed(solid, None);
            through.cut[1] += top - d.outer_bore().removed(solid, None);
            through
        } else {
            Contribution {
                cut: [top; 2],
                ..Default::default()
            }
        }
    }
}
fn facets(mesh: Facets, frame: &Frame) -> Result<Vec<Facet>> {
    ensure!(
        (1..=250000).contains(&mesh.tris.len()),
        "Invalid curved termination mesh"
    );
    let mut facets = vec![];
    for tri in mesh.tris {
        let mut t = tri.map(|i| frame.local(mesh.pts[i]));
        let det = side(t[0], t[1], t[2]);
        if det.abs() < 1e-13 || t.iter().all(|p| p[2] <= 0.) {
            continue;
        }
        if det < 0. {
            t.swap(1, 2)
        }
        facets.push(Facet {
            t,
            area2: det.abs(),
            sign: 1.,
            x: bounds(&t, 0),
            y: bounds(&t, 1),
        });
    }
    Ok(facets)
}
pub(super) struct Envelope {
    selection: Solution,
    profiles: Vec<Profile>,
    frame: Frame,
    pub(super) ambiguous: bool,
    pub(super) allowance: f64,
    chord: f64,
}
impl Envelope {
    pub(super) fn new(selection: Solution, frame: &Frame) -> Self {
        Self {
            selection,
            profiles: vec![],
            frame: *frame,
            ambiguous: false,
            allowance: 0.,
            chord: 0.,
        }
    }
    pub(super) fn check(
        &mut self,
        mesh: Facets,
        windows: &[Aperture],
        chord: f64,
        report: &mut Value,
    ) -> Result<bool> {
        self.chord = chord;
        let fs = facets(mesh, &self.frame)?;
        let mut budget = 32_000_000;
        let mut invalid = vec![];
        let mut info = vec![];
        for (i, w) in windows.iter().enumerate() {
            let p = Profile::make(w, &fs, self.selection, &mut budget)?;
            let surface = &p.outer;
            let depth = surface.depth();
            let complete = surface.complete()?
                && match &p.inner {
                    Some(inner) => inner.complete()?,
                    None => true,
                };
            let floor = match w {
                Aperture::Drill(d) => d.seat.map_or(0., |s| s.depth),
                _ => 0.,
            };
            let valid = complete && depth.is_some_and(|z| z[0] > floor + 1e-6);
            if !valid {
                invalid.push(i + 1);
            }
            let footprint = surface.footprint.value;
            let repeated = surface.redundant.value.max(0.);
            self.ambiguous |= repeated > footprint * 1e-9 + 1e-8;
            // First order chord allowance projected along the cutting
            // direction. A native consistency check, not a CAD error bound.
            let allowance = surface
                .tiles
                .iter()
                .map(|t| area(&t.w.ring) * t.slope * chord * 2.)
                .sum::<f64>();
            self.allowance += allowance;
            info.push(json!({"depth_range_mm":depth,"footprint_mm2":footprint,
                "uncovered_mm2":(footprint-surface.covered.value).max(0.),"within_boundary":complete,
                "ahead_of_start_and_recess":depth.is_some_and(|z|z[0]>floor+1e-6),
                "discarded_overlap_mm2":repeated,"tiles":surface.tiles.len(),"volume_check_allowance_mm3":allowance}));
            self.profiles.push(p);
        }
        report["profiles"] = json!(info);
        report["outside_profiles"] = json!(invalid);
        report["within_boundary"] = json!(invalid.is_empty());
        report["solution"] = json!(self.selection);
        report["multiple_forward_hits"] = json!(self.ambiguous);
        report["facets"] = json!(fs.len());
        report["extension_enabled"] = json!(false);
        report["volume_check_allowance_mm3"] = json!(self.allowance);
        Ok(invalid.is_empty())
    }
    pub(super) fn check_work(&self, faces: usize) -> Result<()> {
        let count = self
            .profiles
            .iter()
            .map(|p| p.outer.tiles.len() + p.inner.as_ref().map_or(0, |s| s.tiles.len()))
            .sum::<usize>();
        ensure!(
            count.saturating_mul(faces) <= 100_000_000,
            "Too many stock/termination triangle pairs. Increase chord_mm"
        );
        Ok(())
    }
    pub(super) fn preview_only(&self) -> bool {
        self.ambiguous && self.selection == Solution::Nearest
    }
    pub(super) fn check_section(&self, depth: impl Fn(P3) -> Option<f64>) -> Result<()> {
        ensure!(
            self.preview_only() && self.profiles.len() == 1,
            "nearest_section requires a single profile with multiple forward crossings"
        );
        let sheet = &self.profiles[0].outer;
        for tile in &sheet.tiles {
            for &p in &tile.w.ring {
                let z = depth(self.frame.world([p[0], p[1]]))
                    .context("Section leaves the termination surface")?;
                ensure!(
                    z > 1e-6 && (p[2] - z).abs() <= tile.slope * self.chord * 2. + 1e-5,
                    "Section differs from the nearest trimmed envelope"
                );
            }
        }
        Ok(())
    }
    pub(super) fn on_section(&self, world: P3) -> bool {
        self.profiles[0]
            .outer
            .contains(self.frame.local(world), self.chord)
    }
    pub(super) fn measure(
        &self,
        i: usize,
        a: &Aperture,
        solid: &Surface,
        mesh: &Facets,
    ) -> Contribution {
        self.profiles[i].measure(a, solid, mesh)
    }
    pub(super) fn check_volumes(&self, rows: &Value, changes: &[Value]) -> Result<()> {
        for ch in changes {
            let r = rows
                .as_array()
                .context("Missing occurrence report")?
                .iter()
                .find(|r| r["path"] == ch["path"])
                .context("Missing curved extent participant")?;
            let [lo, hi]: [f64; 2] = serde_json::from_value(r["intersection_mm3"].clone())?;
            let actual = ch["removed_mm3"]
                .as_f64()
                .context("Missing removed volume")?;
            let tol = self.allowance + 1e-4;
            ensure!(
                (lo - tol..=hi + tol).contains(&actual),
                "Native curved cut volume {actual} mm3 differs from reviewed [{lo},{hi}] mm3 (allowance {tol}). Check solution and chord_mm"
            );
        }
        Ok(())
    }
    pub(super) fn verify(&self, expected: &Obj, feature: &Obj, extent: &Obj) -> Result<Value> {
        let ty = expected.int("SurfaceType")?;
        ensure!(!self.preview_only(), "Ambiguous nearest solution");
        if feature.int("Type")? != 83912192 {
            let mut actual = extent.obj("ToEntity").or_else(|_| extent.obj("ToFace"))?;
            if actual.int("Type")? == 67118592 {
                ensure!(actual.int("Count")? == 1, "Expected one curved end face");
                actual = actual.item(1)?;
            }
            ensure!(
                ty == actual.int("SurfaceType")?
                    && OccPath::native(&actual.obj("ContainingOccurrence")?)?
                        == OccPath::native(&expected.obj("ContainingOccurrence")?)?
                    && (expected.same(&actual)?
                        || expected
                            .obj("NativeObject")?
                            .same(&actual.obj("NativeObject")?)?),
                "Native curved termination reference changed"
            );
            let minimum = extent.flag("MinimumSolution")?;
            ensure!(!self.ambiguous || !minimum, "Unexpected minimum solution");
            return Ok(
                json!({"verification":"native_face_reference","minimum_solution":minimum,"native_extend":extent.flag("ExtendToFace")?}),
            );
        }
        // In IAMs ToEntity/ToFace may both be null on a valid drilled
        // ToExtent. Its actual floor is adjacent to a generated wall.
        let mut witnesses = vec![None; self.profiles.len()];
        let walls = feature.obj("Faces")?;
        for i in 1..=walls.int("Count")? {
            let wall = walls.item(i)?;
            let edges = wall.obj("Edges")?;
            for j in 1..=edges.int("Count")? {
                let faces = edges.item(j)?.obj("Faces")?;
                for k in 1..=faces.int("Count")? {
                    let face = faces.item(k)?;
                    if face.int("SurfaceType")? != ty || face.same(&wall)? {
                        continue;
                    }
                    let p = xyz(&face.obj("PointOnFace")?)?;
                    let q = self.frame.local(p);
                    for (w, profile) in witnesses.iter_mut().zip(&self.profiles) {
                        if profile.outer.contains(q, self.chord) {
                            *w = Some(p);
                        }
                    }
                }
            }
        }
        ensure!(
            witnesses.iter().all(Option::is_some),
            "No verified curved floor for every drill center. The selected face may lie beyond the stock"
        );
        Ok(
            json!({"verification":"adjacent_floor_geometry","native_face_reference_verified":false,"points_mm":witnesses}),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::super::tests::block;
    use super::*;
    fn frame() -> Frame {
        Frame {
            origin: [0.; 3],
            x: [1., 0., 0.],
            y: [0., 1., 0.],
            z: [0., 0., 1.],
        }
    }
    fn panels(data: &[[f64; 4]]) -> Facets {
        let mut mesh = Facets {
            pts: vec![],
            tris: vec![],
            normals: vec![],
        };
        for &[x0, x1, left, right] in data {
            let i = mesh.pts.len();
            mesh.pts.extend([
                [x0, 0., left],
                [x1, 0., right],
                [x1, 2., right],
                [x0, 2., left],
            ]);
            mesh.tris.extend([[i, i + 1, i + 2], [i, i + 2, i + 3]]);
        }
        mesh
    }
    fn aperture() -> Result<Aperture> {
        let plan = Plan::new(&[vec![[0., 0.], [4., 0.], [4., 2.], [0., 2.]]])?;
        Ok(region_windows(&plan, &frame())?.remove(0))
    }
    #[test]
    fn two_crossing_slopes_keep_one_hit_per_ray() -> Result<()> {
        for s in [Solution::Farthest, Solution::Nearest] {
            for order in [false, true] {
                let mut v = [[0., 4., 1., 5.], [0., 4., 5., 1.]];
                if order {
                    v.reverse()
                }
                let mut surface = Envelope::new(s, &frame());
                let windows = [aperture()?];
                let mut report = json!({});
                assert!(surface.check(panels(&v), &windows, 0.01, &mut report)?);
                assert!(surface.ambiguous);
                let part = block([-1., -1., -1.], [5., 3., 10.]);
                let measure =
                    surface.measure(0, &windows[0], &Surface::project(&part, [0.; 3])?, &part);
                let expected = if s == Solution::Farthest { 32. } else { 16. };
                assert!(
                    (measure.cut[0] - expected).abs() < 1e-8,
                    "{:?}",
                    measure.cut
                );
                assert_eq!(surface.preview_only(), s == Solution::Nearest);
            }
        }
        Ok(())
    }
    #[test]
    fn forward_clipping_partial_and_shadowed_faces() -> Result<()> {
        let windows = [aperture()?];
        for (v, complete, expected, missing) in [
            (vec![[0., 4., -2., 2.]], false, 4., 4.),
            (vec![[0., 2., 1., 1.], [1., 3., 2., 2.]], false, 10., 2.),
            (vec![[0., 4., -1., -1.], [0., 4., 3., 3.]], true, 24., 0.),
            (vec![[0., 4., 3., 3.], [0., 4., 3., 3.]], true, 24., 0.),
            (
                vec![[0., 4., 1., 1.], [1., 3., 2., 2.], [1.5, 2.5, 4., 4.]],
                true,
                16.,
                0.,
            ),
            (vec![[0., 4., -5., -1.]], false, 0., 8.),
        ] {
            let mut env = Envelope::new(Solution::Farthest, &frame());
            let mut report = json!({});
            assert_eq!(
                env.check(panels(&v), &windows, 0.01, &mut report)?,
                complete
            );
            let part = block([-1., -1., -1.], [5., 3., 10.]);
            let actual = env.measure(0, &windows[0], &Surface::project(&part, [0.; 3])?, &part);
            assert!(
                (actual.cut[0] - expected).abs() < 1e-8,
                "{:?} {v:?}",
                actual.cut
            );
            assert!(
                (report["profiles"][0]["uncovered_mm2"].as_f64().unwrap() - missing).abs() < 1e-8
            );
        }
        Ok(())
    }
    #[test]
    fn material_gaps_are_not_counted_twice() -> Result<()> {
        let mut e = Envelope::new(Solution::Farthest, &frame());
        let windows = [aperture()?];
        assert!(e.check(panels(&[[0., 4., 1., 5.]]), &windows, 0.01, &mut json!({}))?);
        let part = block([-1., -1., 2.], [5., 3., 4.]);
        let v = e.measure(0, &windows[0], &Surface::project(&part, [0.; 3])?, &part);
        assert!((v.cut[0] - 8.).abs() < 1e-8);
        assert!(e.profiles[0].outer.contains([1., 1., 2.], 0.01));
        assert!(!e.profiles[0].outer.contains([1., 1., 3.], 0.01));
        let rows = json!([{"path":["part"],"intersection_mm3":[8.,8.]}]);
        assert!(
            e.check_volumes(&rows, &[json!({"path":["part"],"removed_mm3":8.})])
                .is_ok()
        );
        assert!(
            e.check_volumes(&rows, &[json!({"path":["part"],"removed_mm3":9.})])
                .is_err()
        );
        Ok(())
    }
}
