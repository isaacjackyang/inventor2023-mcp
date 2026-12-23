use super::{
    bezier::Cell,
    interval::I,
    search::{Best, Patch as Piece, Sample, Task},
    *,
};
use std::collections::{BTreeMap, BTreeSet, HashMap};

request!(ExtremaBounds {
    /// Optional 1-based list of faces for principal-curvature extrema. Defaults to all faces.
    curvature_faces:Option<Vec<i32>>,
    /// Opposed face pairs for separation. Omit for all distinct pairs. [] skips distance.
    wall_pairs:Option<Vec<[i32;2]>>,
    /// Desired width of the distance interval in mm (default 0.02).
    distance_error_mm:Option<f64>,
    /// Desired width of each absolute principal curvature interval, per mm (default 0.002).
    curvature_error_per_mm:Option<f64>,
    /// Maximum bisections per search (16..20000, default 3000).
    max_cells:Option<usize>,
});

struct Part {
    patches: Vec<Piece>,
    evaluator: Obj,
    constant: Option<[I; 2]>,
    witness: P3,
}

fn read(face: &Obj, id: i32) -> Result<Part> {
    let kind = face.int("SurfaceType")?;
    let eval = face.obj("Evaluator")?;
    let point = xyz(&face.obj("PointOnFace")?)?;
    if matches!(kind, 5891 | 5896) {
        let r = face.obj("Geometry")?.number("Radius")?;
        ensure!(r > 0. && r.is_finite(), "Invalid native radius");
        let k = I::ONE / (I::exact(10.) * I::exact(r));
        return Ok(Part {
            patches: vec![],
            evaluator: eval,
            constant: Some([if kind == 5896 { k } else { I::ZERO }, k]),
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
        constant: (kind == 5890).then_some([I::ZERO; 2]),
        witness: point,
    })
}

struct Trim<'a> {
    parts: &'a BTreeMap<i32, Part>,
    cache: HashMap<(i32, u64, u64), bool>,
    errors: usize,
    capped: bool,
}
impl Trim<'_> {
    fn valid(&mut self, p: Sample) -> bool {
        let key = (p.id, p.uv[0].to_bits(), p.uv[1].to_bits());
        if let Some(&valid) = self.cache.get(&key) {
            return valid;
        }
        if self.cache.len() >= 512 {
            self.capped = true;
            return false;
        }
        let eval = &self.parts[&p.id].evaluator;
        let valid = (|| -> Result<bool> {
            if !eval.param_on_face(p.uv)? {
                return Ok(false);
            }
            ensure!(
                distance(p.point, eval.surface_jet(p.uv)?[0]) <= 1e-5,
                "Native witness mismatch"
            );
            Ok(true)
        })()
        .unwrap_or_else(|_| {
            self.errors += 1;
            false
        });
        self.cache.insert(key, valid);
        valid
    }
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
    pub(super) fn run(&self, app: &Obj, body: &Obj, angle: f64) -> Result<Value> {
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
        let mut pairs = BTreeSet::new();
        if let Some(list) = &self.wall_pairs {
            ensure!(list.len() <= 512, "Select up to 512 wall pairs");
            for &[a, b] in list {
                ensure!(
                    a != b
                        && (1..=n).contains(&a)
                        && (1..=n).contains(&b)
                        && pairs.insert([a.min(b), a.max(b)]),
                    "Invalid or repeated face pair"
                );
            }
        } else {
            ensure!(n <= 32, "Specify wall_pairs for more than 32 faces");
            for a in 1..=n {
                for b in a + 1..=n {
                    pairs.insert([a, b]);
                }
            }
        }
        selected.extend(pairs.iter().flatten().copied());
        ensure!(
            !selected.is_empty() && selected.len() <= 64,
            "Select between 1 and 64 distinct faces"
        );
        let mut parts = BTreeMap::new();
        let mut issues = vec![];
        let mut controls = 0;
        for id in selected {
            match read(&faces.item(id)?, id) {
                Ok(part) => {
                    controls += part.patches.iter().map(|c| c.cell.count()).sum::<usize>();
                    ensure!(controls <= 128_000, "Reduce the selected surface set");
                    parts.insert(id, part);
                }
                Err(e) => issues.push(json!({"face":id,"reason":format!("{e:#}")})),
            }
        }
        let mut trim = Trim {
            parts: &parts,
            cache: HashMap::new(),
            errors: 0,
            capped: false,
        };
        let mut extrema = |max: bool| {
            if curv.is_empty() {
                return unavailable("No curvature faces requested");
            }
            let mut seed = Best::default();
            let mut roots = vec![];
            for id in &curv {
                let Some(f) = parts.get(id) else {
                    return unavailable("Unenclosed curvature face");
                };
                if let Some(pair) = f.constant {
                    let k = if max { -pair[1] } else { pair[0] };
                    seed.include(k.lo, k.hi, json!({"face":id,"point_mm":f.witness}));
                } else {
                    roots.extend(f.patches.iter().cloned().map(|p| Task::Curvature(p, max)));
                }
            }
            seed.solve(roots, max, kc, budget, |s| trim.valid(s))
        };
        let high = extrema(true);
        let low = extrema(false);
        let cos = angle.to_radians().cos() - 1e-10;
        let mut roots = vec![];
        let mut unsupported = vec![];
        let mut over_limit = false;
        for &[a, b] in &pairs {
            let usable = |id: &i32| parts.get(id).filter(|f| !f.patches.is_empty());
            if let (Some(x), Some(y)) = (usable(&a), usable(&b)) {
                if roots.len() + x.patches.len() * y.patches.len() > 32768 {
                    over_limit = true;
                    break;
                }
                for p in &x.patches {
                    for q in &y.patches {
                        roots.push(Task::Wall(p.clone(), q.clone(), cos));
                    }
                }
            } else {
                unsupported.push([a, b]);
            }
        }
        let gap = if pairs.is_empty() {
            unavailable("No separation pairs requested")
        } else if over_limit {
            unavailable("Reduce the number of paired knot rectangles")
        } else if !unsupported.is_empty() {
            unavailable("Unenclosed wall pairs")
        } else {
            Best::default().solve(roots, false, dc, budget, |s| trim.valid(s))
        };
        let wall = material_wall(app, body, &gap);
        Ok(json!({
            "curvature_faces":curv,"all_faces_requested":curv.len()==n as usize,
            "max_abs_per_mm":high,"min_abs_per_mm":low,
            "wall_pairs":pairs,"all_distinct_pairs_requested":pairs.len()==n as usize*(n-1) as usize/2,
            "minimum_opposed_distance_mm":gap,"minimum_material_wall_mm":wall,
            "opposed_cosine_threshold":cos,
            "unsupported_faces":issues,"unsupported_pairs":unsupported,
            "native_witness_checks":trim.cache.len(),"native_witness_failures":trim.errors,"witness_limit_reached":trim.capped,
            "scope":"Outward-rounded intervals on the reported native UV ranges and control nets. Trim, midpoint containment and first ray hits use native tolerances. Curvature covers regular face interiors, including one-sided span limits. Distance uses distinct faces, opposed outward normals and an inward chord at both ends. Material wall additionally requires a solid chord, checked by native first hits from its interior midpoint. Excludes same-face folds. Unresolved bounds are not point estimates."
        }))
    }
}
