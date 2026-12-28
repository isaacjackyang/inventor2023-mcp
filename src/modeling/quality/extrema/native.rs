use super::{
    bezier::Cell,
    interval::{I, V3},
    radial::{self, Boundary, Support},
    search::{Best, Patch as Piece, Sample, Task},
    *,
};
use std::collections::{BTreeMap, BTreeSet, HashMap};
mod fallback;
mod sweep;

request!(ExtremaBounds {
    /// Optional 1-based list of faces for principal-curvature extrema. Defaults to all faces.
    curvature_faces:Option<Vec<i32>>,
    /// Opposed face pairs for separation. Omit for all distinct pairs. [] skips distance.
    wall_pairs:Option<Vec<[i32;2]>>,
    /// Allow pairs [i,i] for nonlocal folds on the same trimmed face. With no wall_pairs, include all diagonals.
    include_same_face:Option<bool>,
    /// Desired width of the distance interval in mm (default 0.02).
    distance_error_mm:Option<f64>,
    /// Desired width of each absolute principal curvature interval, per mm (default 0.002).
    curvature_error_per_mm:Option<f64>,
    /// Include trimmed cylinders and spheres in wall pairs. Also enable curvature and separation on regular ring tori. Uses rational charts independent of native UV.
    analytic_walls: Option<bool>,
    /// Tighten line and circular trim boxes by enclosing their supporting curves.
    tight_trims: Option<bool>,
    /// Check native witnesses and chord-height bounds on unenclosed faces. In a saved IPT, also recover supported exact straight-section cubic sweeps from their native records and audit the first and second derivatives.
    native_fallback: Option<bool>,
    /// Maximum bisections per search (16..20000, default 3000).
    max_cells:Option<usize>,
});

struct Part {
    patches: Vec<Piece>,
    evaluator: Obj,
    boundaries: Boundaries,
    analytic_face: Option<Obj>,
    constant: Option<[I; 2]>,
    ring: Option<Support>,
    witness: P3,
}

fn read(
    face: &Obj,
    id: i32,
    analytic_walls: bool,
    wall_selected: bool,
    tight: bool,
) -> Result<Part> {
    let kind = face.int("SurfaceType")?;
    let eval = face.obj("Evaluator")?;
    let point = xyz(&face.obj("PointOnFace")?)?;
    if matches!(kind, 5891 | 5896) || (kind == 5895 && analytic_walls) {
        let g = face.obj("Geometry")?;
        let r = if kind == 5895 {
            // A reversed meridian arc can encode the tube with a signed
            // minor radius. Its magnitude defines distance to the spine.
            // Support::native validates that distance at PointOnFace,
            // rejects horn/spindle tori, and gets orientation from the
            // native face normal independently of the radius sign.
            g.number("MinorRadius")?.abs()
        } else {
            g.number("Radius")?
        };
        ensure!(r > 0. && r.is_finite(), "Invalid native radius");
        let radius = I::exact(10.) * I::exact(r);
        let k = I::ONE / radius;
        let (patches, analytic_face, boundaries, ring) =
            if analytic_walls && (wall_selected || kind == 5895) {
                let (support, cells, sign) = Support::native(face, kind, point, radius)?;
                let patches = cells
                    .into_iter()
                    .map(|c| Piece::analytic(id, c, sign, support))
                    .collect();
                (
                    patches,
                    Some(face.clone()),
                    Boundaries::read(face, tight).unwrap_or_default(),
                    (kind == 5895 && tight).then_some(support),
                )
            } else {
                (vec![], None, Boundaries::default(), None)
            };
        return Ok(Part {
            patches,
            evaluator: eval,
            boundaries,
            analytic_face,
            ring,
            constant: (kind != 5895).then_some([if kind == 5896 { k } else { I::ZERO }, k]),
            witness: point,
        });
    }
    let rect = eval.obj("ParamRangeRect")?;
    let (lo, hi) = (rect.obj("MinPoint")?, rect.obj("MaxPoint")?);
    let axis = |name: &str| -> Result<I> {
        let r = I {
            lo: lo.number(name)?,
            hi: hi.number(name)?,
        };
        ensure!(r.finite() && r.lo < r.hi, "Empty face parameter domain");
        Ok(r)
    };
    let trim = [axis("X")?, axis("Y")?];
    let cells = match kind {
        5897 => {
            let net = face.obj("Geometry")?.surface_control_net()?;
            Cell::from_net(
                net.order,
                net.dims,
                &net.points_cm,
                &net.weights,
                &net.knots,
                trim,
            )?
        }
        5890 => {
            let [u, v] = trim;
            let mut corners = [[0.; 3]; 4];
            for (i, uv) in [[u.lo, v.lo], [u.lo, v.hi], [u.hi, v.lo], [u.hi, v.hi]]
                .into_iter()
                .enumerate()
            {
                corners[i] = eval.surface_jet(uv)?[0];
            }
            vec![Cell::plane(trim, corners)]
        }
        _ => bail!("No supported control net for surface type {kind}"),
    };
    // Reject net ordering or parameterization discrepancies. The face
    // normal at an interior point fixes the orientation of the carrier.
    let native = eval.probe_surface(mul(point, 0.1))?;
    let cell = cells
        .iter()
        .find(|c| (0..2).all(|i| c.uv[i].between(native.uv[i])))
        .context("Native point is outside the control-net domain")?;
    let jet = cell.jet(Some(native.uv));
    ensure!(
        distance(point, jet.position.map(I::mid)) <= 1e-5,
        "Control net failed the native point check"
    );
    let alignment = dot(
        unit(jet.normal().context("Singular native surface")?.map(I::mid))?,
        unit(native.normal)?,
    );
    ensure!(
        alignment.abs() > 1. - 1e-7,
        "Control net failed the native normal check"
    );
    for a in [0.21, 0.79] {
        let uv = cell.uv.map(|r| r.lo + (r.hi - r.lo) * a);
        ensure!(
            distance(
                eval.surface_jet(uv)?[0],
                cell.jet(Some(uv)).position.map(I::mid)
            ) <= 1e-5,
            "Surface and trim parameterizations differ"
        );
    }
    // Inventor can expose fitted BSplineSurface data for a procedural
    // evaluator. Do not claim bounds for that evaluator if its position
    // or first derivatives disagree, even away from PointOnFace.
    if kind == 5897 {
        ensure!(
            cells.len() <= 256,
            "More than 256 knot rectangles on one face"
        );
        for piece in &cells {
            let uv = piece.center();
            let [p, du, dv] = eval.surface_jet(uv)?;
            let predicted = piece.jet(Some(uv));
            ensure!(
                distance(p, predicted.position.map(I::mid)) <= 1e-7,
                "Control net and evaluator disagree on a knot rectangle"
            );
            for (j, d) in [du, dv].into_iter().enumerate() {
                let derivative = mul(d, piece.uv[j].hi - piece.uv[j].lo);
                ensure!(
                    distance(derivative, predicted.tangent[j].map(I::mid))
                        <= 1e-7 * (1. + dot(derivative, derivative).sqrt()),
                    "Control net and native partial derivatives differ"
                );
            }
        }
    }
    let patches = cells
        .into_iter()
        .map(|c| Piece::new(id, c, alignment.signum()))
        .collect();
    Ok(Part {
        patches,
        evaluator: eval,
        boundaries: Boundaries::read(face, tight).unwrap_or_default(),
        analytic_face: None,
        ring: None,
        constant: (kind == 5890).then_some([I::ZERO; 2]),
        witness: point,
    })
}

// These native boxes enclose entire edge curves, including curved trims.
// One missing edge disables exclusion for the face. Inflating protects
// against native model tolerance and coordinate unit conversion.
#[derive(Default)]
struct Boundaries {
    boxes: Vec<V3>,
    supports: Vec<Option<Boundary>>,
    spline_edges: usize,
}
// Subdivide a rational trim into Bernstein convex hulls. Reuse the
// tensor extractor with a duplicated constant direction. The result
// encloses every point, not just the samples used for validation.
fn spline_boxes(net: crate::com::SplineData) -> Result<Vec<V3>> {
    let order = usize::try_from(net.order)?;
    let n = net.poles_mm.len();
    ensure!(
        (2..=16).contains(&order)
            && (order..=256).contains(&n)
            && net.knots.len() == order + n
            && !net.periodic,
        "Unsupported spline rim"
    );
    let weights = net.weights.unwrap_or_else(|| vec![1.; n]);
    ensure!(weights.len() == n, "Incomplete trim weights");
    let xyz = net
        .poles_mm
        .into_iter()
        .flat_map(|p| [p, p].into_iter().flatten().map(|x| x / 10.))
        .collect::<Vec<_>>();
    let w = weights.into_iter().flat_map(|x| [x, x]).collect::<Vec<_>>();
    let u = I {
        lo: net.knots[order - 1],
        hi: net.knots[n],
    };
    let mut cells = Cell::from_net(
        [order, 2],
        [n, 2],
        &xyz,
        &w,
        &[net.knots, vec![0., 0., 1., 1.]],
        [u, I { lo: 0., hi: 1. }],
    )?;
    while cells.len() <= 16 {
        let mut children = vec![];
        for c in &cells {
            children.extend(c.bisect(0).context("Degenerate trim interval")?);
        }
        ensure!(!children.is_empty(), "Empty trim curve");
        cells = children;
    }
    let mut boxes = vec![];
    for c in cells {
        let hull = c
            .points()
            .reduce(|a, b| std::array::from_fn(|i| a[i].hull(b[i])))
            .context("No spline poles")?;
        ensure!(
            hull.iter().all(|v| v.finite()),
            "Nonfinite trim control hull"
        );
        boxes.push(hull.map(|x| {
            let pad = 1e-4 + 1e-12 * x.abs().hi;
            I::out(x.lo - pad, x.hi + pad)
        }));
    }
    Ok(boxes)
}

impl Boundaries {
    fn read(face: &Obj, tight: bool) -> Result<Self> {
        let edges = face.obj("Edges")?;
        let n = edges.int("Count")?;
        ensure!((1..=128).contains(&n), "No bounded edge list");
        let mut result = Self::default();
        for i in 1..=n {
            let edge = edges.item(i)?;
            if tight
                && edge.int("GeometryType")? == 5128
                && let Ok(pieces) = edge
                    .obj("Geometry")
                    .and_then(|g| g.fixed_spline_data(true))
                    .and_then(spline_boxes)
                && result.boxes.len() + pieces.len() <= 2048
                && let Ok(sample) = edge.obj("Evaluator").and_then(|e| e.edge_samples(32))
                && sample.len() >= 2
                && sample
                    .iter()
                    .all(|p| pieces.iter().any(|b| (0..3).all(|k| b[k].between(p[k]))))
            {
                result.spline_edges += 1;
                result.supports.extend((0..pieces.len()).map(|_| None));
                result.boxes.extend(pieces);
                continue;
            }
            result.boxes.push(radial::range(&edge)?);
            if tight {
                result.supports.push(Boundary::read(&edge).unwrap_or(None));
            }
        }
        Ok(result)
    }
}

// A chart parameter cannot be passed to the native evaluator directly.
// Check the closest point on the trimmed face, then query its oriented
// normal at the same point. Check the inverse using forward evaluation on
// both spheres and tori before trusting the oriented normal.
fn analytic_query(app: &Obj, face: &Obj, eval: &Obj, p: Sample) -> Result<bool> {
    let q = model_point(app, p.point)?;
    let near = xyz(&face.make("GetClosestPointTo", vec![q.as_arg()])?)?;
    let d = distance(near, p.point);
    ensure!(d.is_finite(), "Non-finite native projection");
    if d > 1e-4 {
        return Ok(false);
    }
    ensure!(d <= 1e-6, "Ambiguous projection onto a trimmed edge");
    let kind = face.int("SurfaceType")?;
    let native = if matches!(kind, 5895 | 5896) {
        // A projected edge can have a different curvature, even if its
        // normal passes the angular test. Certify the sample itself.
        if kind == 5895 {
            ensure!(
                radial::same_sample(p.point, near),
                "Ring sample displaced onto a trim boundary"
            );
        }
        radial::revolved_normal(eval, p.point)?
    } else {
        unit(eval.face_normal_at_mm(near)?)?
    };
    let n = unit(p.normal.context("Singular analytic witness")?.map(I::mid))?;
    ensure!(
        dot(n, native) > 1. - 1e-7,
        "Analytic witness does not match the native trim"
    );
    Ok(true)
}

// Only retire the parametric search when a native boundary point is
// within the requested tolerance of a whole-face lower bound. Any missing
// data or loose range box falls back to the regular chart subdivision.
fn rim_minimum(app: &Obj, part: &Part, id: i32, tolerance: f64) -> Result<Option<(I, Value)>> {
    let (Some(support), Some(face)) = (part.ring, &part.analytic_face) else {
        return Ok(None);
    };
    // One boundary loop on the regular ring, with nonzero axial
    // clearance from both parabolic circles, gives a connected patch.
    let sample = face
        .obj("EdgeLoops")
        .and_then(|loops| loops.int("Count"))
        .ok()
        .filter(|&n| n == 1)
        .map(|_| part.witness);
    let world = support.axial_floor(radial::range(face)?, sample);
    let edges = face.obj("Edges")?;
    let n = edges.int("Count")?;
    if !(1..=128).contains(&n) {
        return Ok(None);
    }
    let mut points = Vec::new();
    for i in 1..=n {
        let p = xyz(&edges.item(i)?.obj("PointOnEdge")?)?;
        if let Some(hi) = support.rim_upper(p) {
            points.push((i, p, hi));
        }
    }
    let certify = |lo: f64, method: &str| -> Result<Option<(I, Value)>> {
        for &(i, p, hi) in &points {
            if hi < lo || (hi - lo).next_up() > tolerance {
                continue;
            }
            let near = xyz(&face.make("GetClosestPointTo", vec![model_point(app, p)?.as_arg()])?)?;
            if radial::same_sample(p, near) {
                return Ok(Some((
                    I { lo, hi },
                    json!({"face":id,"point_mm":p,"trim_edge":i,"method":method,"one_sided":true}),
                )));
            }
        }
        Ok(None)
    };
    if let Some(lo) = world
        && let Some(hit) = certify(lo, "ring_axial_extent")?
    {
        return Ok(Some(hit));
    }
    let (axial, radial) = support.trim_floors(app, face, part.witness, sample)?;
    for (floor, method) in [(axial, "ring_trim_extent"), (radial, "ring_radial_extent")] {
        if let Some(lo) = floor
            && let Some(hit) = certify(lo, method)?
        {
            return Ok(Some(hit));
        }
    }
    Ok(None)
}

struct Trim<'a> {
    app: &'a Obj,
    parts: &'a BTreeMap<i32, Part>,
    cache: HashMap<(i32, u64, u64), Option<bool>>,
    errors: usize,
    capped: bool,
}
impl Trim<'_> {
    fn query(&mut self, p: Sample) -> Option<bool> {
        let key = (p.id, p.uv[0].to_bits(), p.uv[1].to_bits());
        if let Some(&valid) = self.cache.get(&key) {
            return valid;
        }
        if self.cache.len() >= 2048 {
            self.capped = true;
            return None;
        }
        let part = &self.parts[&p.id];
        let eval = &part.evaluator;
        let valid = (|| -> Result<bool> {
            if let Some(f) = &part.analytic_face {
                return analytic_query(self.app, f, eval, p);
            }
            // Exclusion depends on the carrier matching the native face
            // outside the trim too. An evaluator failure proves nothing.
            let on_face = eval.param_on_face(p.uv)?;
            ensure!(
                distance(p.point, eval.surface_jet(p.uv)?[0]) <= 1e-5,
                "Native witness mismatch"
            );
            Ok(on_face)
        })()
        .inspect_err(|_| self.errors += 1)
        .ok();
        self.cache.insert(key, valid);
        valid
    }
}

impl super::search::Domain for &mut Trim<'_> {
    fn valid(&mut self, p: Sample) -> bool {
        self.query(p) == Some(true)
    }
    fn excludes(&mut self, p: &Piece) -> bool {
        let b = &self.parts[&p.id].boundaries;
        p.misses_trims(&b.boxes, &b.supports) && self.query(p.center()) == Some(false)
    }
}

// Any locally verified witness bounds the selected global minimum from
// above (maximum from below). An untrusted patch cannot certify the
// opposite endpoint, including when a different patch has converged.
fn incomplete(mut partial: Value, maximum: bool, reason: &str) -> Value {
    let witness = partial["witness"].clone();
    if maximum {
        partial["upper"] = Value::Null;
        if witness.is_null() {
            partial["lower"] = json!(0.);
        }
    } else {
        partial["lower"] = json!(0.);
        if witness.is_null() {
            partial["upper"] = Value::Null;
        }
    }
    partial["width"] = Value::Null;
    partial["converged"] = json!(false);
    partial["reason"] = json!(reason);
    partial["stop"] = json!("unresolved_domain");
    partial
}
fn unavailable(reason: &str) -> Value {
    json!({"converged":false,"lower":null,"upper":null,"reason":reason})
}

// Lower bounds for all opposed chords also apply to the subset contained
// in solid material. To transfer the upper bound we need an actual material
// witness: test the midpoint and the *nearest* boundary in each direction.
fn material_wall(app: &Obj, body: &Obj, separation: &Value) -> Value {
    if separation["witness"].is_null() {
        return separation.clone();
    }
    let check = || -> Result<Value> {
        let point = |side: &str| -> Result<P3> {
            Ok(serde_json::from_value(
                separation["witness"][side]["point_mm"].clone(),
            )?)
        };
        let (p, q) = (point("first")?, point("second")?);
        let midpoint = mul(add(p, q), 0.5);
        let limit = 1e-6_f64.min(distance(p, q) * 1e-4);
        ensure!(
            body.inside_body_cm(mul(midpoint, 0.1))?,
            "The witness midpoint is not strictly inside the solid"
        );
        let start = model_point(app, midpoint)?;
        let tg = app.obj("TransientGeometry")?;
        let mut hits = vec![];
        for end in [p, q] {
            let normal = unit(sub(end, midpoint))?;
            let direction = tg.make("CreateUnitVector", normal.map(|x| x.into()).to_vec())?;
            let hit = xyz(&body.nearest_ray_point(&start, &direction)?)?;
            let error = distance(hit, end);
            ensure!(
                error <= limit,
                "A nearer boundary or mismatched ray hit was found ({error} mm)"
            );
            hits.push(json!({"point_mm":hit,"residual_mm":error}));
        }
        Ok(json!({"midpoint_mm":midpoint,"inside":true,"first_hits":hits,"tolerance_mm":limit}))
    };
    match check() {
        Ok(details) => {
            let mut result = separation.clone();
            result["native_material_check"] = details;
            result
        }
        Err(e) => json!({"converged":false,"lower":separation["lower"],"upper":null,"width":null,
            "reason":format!("No verified material witness: {e:#}")}),
    }
}

impl ExtremaBounds {
    pub(super) fn run(
        &self,
        app: &Obj,
        body: &Obj,
        angle: f64,
        path: Option<&str>,
    ) -> Result<Value> {
        let kc = self.curvature_error_per_mm.unwrap_or(0.002);
        let dc = self.distance_error_mm.unwrap_or(0.02);
        let budget = self.max_cells.unwrap_or(3000);
        ensure!(
            (1e-8..=10.).contains(&kc)
                && (1e-7..=1000.).contains(&dc)
                && (16..=20000).contains(&budget),
            "Invalid enclosure tolerance or work limit"
        );
        let faces = body.obj("Faces")?;
        let n = faces.int("Count")?;
        ensure!(n > 0, "No faces on the selected body");
        let curv = self
            .curvature_faces
            .clone()
            .unwrap_or_else(|| (1..=n).collect());
        let mut selected = BTreeSet::new();
        ensure!(
            curv.len() <= 64
                && curv
                    .iter()
                    .all(|id| (1..=n).contains(id) && selected.insert(*id)),
            "Select up to 64 unique curvature faces"
        );
        let same = self.include_same_face.unwrap_or(false);
        let mut pairs = BTreeSet::new();
        if let Some(list) = &self.wall_pairs {
            ensure!(list.len() <= 512, "Select up to 512 wall pairs");
            for &[a, b] in list {
                ensure!(
                    (a != b || same)
                        && (1..=n).contains(&a)
                        && (1..=n).contains(&b)
                        && pairs.insert([a.min(b), a.max(b)]),
                    "Invalid or repeated face pair"
                );
            }
        } else {
            ensure!(n <= 32, "Specify wall_pairs for more than 32 faces");
            for a in 1..=n {
                for b in a + i32::from(!same)..=n {
                    pairs.insert([a, b]);
                }
            }
        }
        let wall_faces: BTreeSet<i32> = pairs.iter().flatten().copied().collect();
        selected.extend(wall_faces.iter().copied());
        ensure!(
            !selected.is_empty() && selected.len() <= 64,
            "Select between 1 and 64 distinct faces"
        );
        let mut parts = BTreeMap::new();
        let mut issues = vec![];
        let mut controls = 0;
        for id in selected {
            match read(
                &faces.item(id)?,
                id,
                self.analytic_walls.unwrap_or(false),
                wall_faces.contains(&id),
                self.tight_trims.unwrap_or(false),
            ) {
                Ok(part) => {
                    controls += part.patches.iter().map(|c| c.cell.count()).sum::<usize>();
                    ensure!(controls <= 128_000, "Reduce the selected surface set");
                    parts.insert(id, part);
                }
                Err(e) => issues.push(json!({"face":id,"reason":format!("{e:#}")})),
            }
        }
        let mut trim = Trim {
            app,
            parts: &parts,
            cache: HashMap::new(),
            errors: 0,
            capped: false,
        };
        let mut ring_fallbacks = Vec::new();
        let mut covered_ceiling = None;
        let mut extrema = |max: bool| {
            if curv.is_empty() {
                return unavailable("No curvature faces requested");
            }
            let mut seed = Best::default();
            let mut roots = vec![];
            let mut partial = false;
            for id in &curv {
                let Some(f) = parts.get(id) else {
                    partial = true;
                    continue;
                };
                if !max && f.ring.is_some() {
                    match rim_minimum(app, f, *id, kc) {
                        Ok(Some((range, witness))) => {
                            seed.include(range.lo, range.hi, witness);
                            continue;
                        }
                        result => {
                            let reason = result
                                .err()
                                .map(|e| format!("{e:#}"))
                                .unwrap_or_else(|| "No tight one-sided edge witness".into());
                            ring_fallbacks.push(json!({"face":id,"reason":reason}));
                        }
                    }
                }
                if let Some(pair) = f.constant {
                    let k = if max { -pair[1] } else { pair[0] };
                    seed.include(k.lo, k.hi, json!({"face":id,"point_mm":f.witness}));
                } else {
                    roots.extend(f.patches.iter().cloned().map(|p| Task::Curvature(p, max)));
                }
            }
            let result = seed.solve(roots, max, kc, budget, &mut trim);
            if partial {
                if max {
                    covered_ceiling = if curv.iter().all(|id| !parts.contains_key(id)) {
                        Some(0.)
                    } else {
                        result["upper"].as_f64()
                    };
                }
                incomplete(result, max, "Unenclosed curvature face")
            } else {
                result
            }
        };
        let mut high = extrema(true);
        let mut low = extrema(false);
        let cos = angle.to_radians().cos() - 1e-10;
        let mut roots = vec![];
        let mut unsupported = vec![];
        let mut over_limit = false;
        let mut seed = Best::default();
        for &[a, b] in &pairs {
            let usable = |id: &i32| parts.get(id).filter(|f| !f.patches.is_empty());
            if let (Some(x), Some(y)) = (usable(&a), usable(&b)) {
                let count = x.patches.len();
                let added = if a == b {
                    count * (count + 1) / 2
                } else {
                    count * y.patches.len()
                };
                if roots.len() + added > 32768 {
                    over_limit = true;
                    break;
                }
                if a == b {
                    seed.seed_fold(&x.patches, cos, |s| trim.query(s) == Some(true));
                } else if x.ring.is_some() && y.ring.is_some() {
                    seed.seed_ring_pair(&x.patches, &y.patches, cos, |s| {
                        trim.query(s) == Some(true)
                    });
                }
                for (i, p) in x.patches.iter().enumerate() {
                    // Symmetric search: include diagonal cells. A single
                    // knot rectangle can fold back on itself.
                    for q in &y.patches[if a == b { i } else { 0 }..] {
                        roots.push(Task::Wall(p.clone(), q.clone(), cos));
                    }
                }
            } else {
                unsupported.push([a, b]);
            }
        }
        let missing: BTreeSet<_> = curv
            .iter()
            .copied()
            .filter(|id| !parts.contains_key(id))
            .collect();
        let extension_pairs = if over_limit {
            &[][..]
        } else {
            unsupported.as_slice()
        };
        let mut supplement = if self.native_fallback.unwrap_or(false)
            && (!missing.is_empty() || !extension_pairs.is_empty())
        {
            let mut s = fallback::Supplement::read(&faces, &missing, extension_pairs, dc, path)?;
            if !missing.is_empty() {
                s.extrema(&mut low, &mut high, &missing, covered_ceiling, budget);
            }
            Some(s)
        } else {
            None
        };
        let gap = if pairs.is_empty() {
            unavailable("No separation pairs requested")
        } else {
            let result = seed.solve(roots, false, dc, budget, &mut trim);
            if over_limit {
                incomplete(result, false, "Reduce the number of paired knot rectangles")
            } else if !unsupported.is_empty() && supplement.is_none() {
                incomplete(result, false, "Unenclosed wall pairs")
            } else {
                result
            }
        };
        let (gap, wall) = if let Some(s) = &mut supplement
            && !extension_pairs.is_empty()
        {
            s.walls(app, body, extension_pairs, cos, gap)
        } else {
            let wall = material_wall(app, body, &gap);
            (gap, wall)
        };
        if let Some(s) = &mut supplement {
            s.classify(&mut issues, &mut unsupported);
        }
        let regularized_faces: Vec<_> = parts
            .iter()
            .filter_map(|(id, p)| {
                p.patches
                    .iter()
                    .any(|c| c.cell.regularized())
                    .then_some(*id)
            })
            .collect();
        Ok(json!({
            "curvature_faces":curv,"all_faces_requested":curv.len()==n as usize,
            "max_abs_per_mm":high,"min_abs_per_mm":low,
            "wall_pairs":pairs,"same_face_pairs":pairs.iter().filter(|[a,b]|a==b).count(),"all_distinct_pairs_requested":pairs.iter().filter(|[a,b]|a!=b).count()==n as usize*(n-1) as usize/2,
            "minimum_opposed_distance_mm":gap,"minimum_material_wall_mm":wall,
            "opposed_cosine_threshold":cos,
            "unsupported_faces":issues,"unsupported_pairs":unsupported,"ring_fallbacks":ring_fallbacks,
            "native_fallback":supplement.map(|s|s.report),"regularized_faces":regularized_faces,
            "analytic_wall_faces":parts.iter().filter(|(id,_)|wall_faces.contains(*id)).filter_map(|(id,p)|p.analytic_face.as_ref().map(|_|*id)).collect::<Vec<_>>(),
            "trim_exclusions": {"spline_edges":parts.values().map(|p|p.boundaries.spline_edges).sum::<usize>(),"eligible_faces":parts.iter().filter_map(|(id,p)|(!p.boundaries.boxes.is_empty()).then_some(*id)).collect::<Vec<_>>(),
                "tight_edge_count":parts.values().map(|p|p.boundaries.supports.iter().flatten().count()).sum::<usize>(),
                "curvature_max":high["trim_exclusions"],"curvature_min":low["trim_exclusions"],"distance":gap["trim_exclusions"]},
            "native_witness_checks":trim.cache.len(),"native_witness_failures":trim.errors,"witness_limit_reached":trim.capped,
            "scope":"Outward-rounded intervals on reported UV domains or analytic rational charts. analytic_chart_uv is local, not a native parameter. Off-face exclusion requires separation from all padded trim boundaries and a native off-face check. Trim, midpoint containment and first ray hits use native tolerances. Curvature covers regular face interiors, including one-sided span limits. Distance uses the selected face pairs, opposed outward normals and an inward chord at both ends. Material wall additionally requires a solid chord, checked by native first hits from its interior midpoint. A diagonal pair includes nonlocal folds on one face. Unresolved bounds are not point estimates."
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unresolved_patch_cannot_be_pruned_by_a_good_witness() {
        let v =
            json!({"converged":true,"lower":4.99,"upper":5.0,"width":0.01,"witness":{"face":1}});
        let hi = incomplete(v.clone(), true, "missing");
        let lo = incomplete(v, false, "missing");
        assert_eq!(lo["lower"], 0.);
        assert_eq!(lo["upper"], 5.);
        assert!(hi["upper"].is_null());
        assert_eq!(hi["lower"], 4.99);
        assert!(hi["converged"] == false && lo["converged"] == false);
        let empty = incomplete(json!({}), false, "missing");
        assert!(empty["upper"].is_null() && empty["lower"] == 0.);
    }

    #[test]
    fn rational_rim_boxes_cover_the_whole_quarter_arc() -> Result<()> {
        let control = |weight| crate::com::SplineData {
            order: 3,
            poles_mm: vec![[5., 0., 2.], [5., 5., 2.], [0., 5., 2.]],
            knots: vec![0., 0., 0., 1., 1., 1.],
            weights: Some(vec![1., weight, 1.]),
            periodic: false,
            closed: false,
            planar: true,
        };
        let boxes = spline_boxes(control(0.5_f64.sqrt()))?;
        for j in 0..=2048 {
            let a = std::f64::consts::FRAC_PI_2 * j as f64 / 2048.;
            let p = [5. * a.cos(), 5. * a.sin(), 2.];
            assert!(boxes.iter().any(|b| (0..3).all(|k| b[k].between(p[k]))));
        }
        assert!(!boxes.iter().any(|b| b[0].between(5.) && b[1].between(5.)));
        assert!(spline_boxes(control(-1.)).is_err());
        Ok(())
    }
}
