//! Native witnesses on procedural or otherwise unenclosed trimmed faces.
//! None of these point checks can certify a global curvature ceiling.
use super::super::bezier::Jet;
use super::*;

mod facets;
use facets::Mesh;

#[derive(Clone, Copy)]
struct Witness {
    face: i32,
    uv: P2,
    p: P3,
    position: V3,
    normal: V3,
    curvature: Option<[I; 2]>,
}

fn curvature(eval: &Obj, uv: P2, step: P2, jet: [P3; 3]) -> Result<[I; 2]> {
    let [p, u, v] = jet;
    let native = eval.probe_surface(mul(p, 0.1))?;
    ensure!(
        distance(mul(native.point_cm, 10.), p) <= 1e-7
            && eval.param_on_face(native.uv)?
            && (0..2).all(|i| (uv[i] - native.uv[i]).abs() <= step[i] * 0.01),
        "Curvature probe changed the trim or branch"
    );
    let mut k = native.k_cm.map(|x| x.abs());
    k.sort_by(f64::total_cmp);
    // Independent consistency veto using symmetric differences of first
    // partials. These estimates are NOT used to certify any unsampled point.
    let difference = |axis: usize| -> Result<[P3; 2]> {
        let mut a = uv;
        let mut b = uv;
        a[axis] -= step[axis];
        b[axis] += step[axis];
        ensure!(
            a[axis] < b[axis] && eval.param_on_face(a)? && eval.param_on_face(b)?,
            "No two-sided interior stencil"
        );
        let (da, db) = (eval.surface_jet(a)?, eval.surface_jet(b)?);
        Ok([1, 2].map(|i| mul(sub(db[i], da[i]), 1. / (b[axis] - a[axis]))))
    };
    let [uu, uv1] = difference(0)?;
    let [uv2, vv] = difference(1)?;
    let reference = Jet {
        position: p.map(I::exact),
        tangent: [u, v].map(|d| d.map(I::exact)),
        second: [uu, mul(add(uv1, uv2), 0.5), vv].map(|d| d.map(I::exact)),
    }
    .curvature();
    let mut result = [I::ZERO; 2];
    for i in 0..2 {
        let r = reference[i];
        let observed = I::exact(k[i]) / I::exact(10.);
        let tolerance = 1e-6 * (1. + observed.hi);
        ensure!(
            r.finite() && observed.finite() && (r - observed).abs().hi <= tolerance,
            "Native curvature consistency check failed"
        );
        result[i] = observed.hull(r);
    }
    Ok(result)
}

impl Witness {
    fn read(eval: &Obj, face: i32, uv: P2, step: Option<P2>) -> Result<Self> {
        ensure!(eval.param_on_face(uv)?, "Off-trim witness");
        let jet = eval.surface_jet(uv)?;
        let [p, u, v] = jet;
        let normal = unit(eval.face_normal_at_uv(uv)?)?;
        ensure!(
            dot(unit(cross(u, v))?, normal).abs() > 1. - 1e-7 && p.iter().all(|x| x.is_finite()),
            "Singular native witness"
        );
        let position = p.map(|v| {
            let e = 1e-7 + 1e-12 * v.abs();
            I::out(v - e, v + e)
        });
        let normal = normal.map(|v| I::out(v - 1e-9, v + 1e-9));
        Ok(Self {
            face,
            uv,
            p,
            position,
            normal,
            curvature: step.and_then(|h| curvature(eval, uv, h, jet).ok()),
        })
    }
    fn report(self) -> Value {
        json!({"face":self.face,"uv":self.uv,"point_mm":self.p,"method":"native_trimmed_evaluator"})
    }
    fn chord(self, other: Self, cos: f64) -> Option<I> {
        let d = interval::sub(other.position, self.position);
        if interval::dot(self.normal, other.normal).hi > -cos
            || interval::dot(self.normal, d).hi >= 0.
            || interval::dot(other.normal, d).lo <= 0.
        {
            return None;
        }
        let r = interval::len2(d).sqrt();
        (r.finite() && r.lo > 0.).then_some(r)
    }
}

fn sample(face: &Obj, id: i32, curv: bool) -> Result<Vec<Witness>> {
    let eval = face.obj("Evaluator")?;
    let rect = eval.obj("ParamRangeRect")?;
    let (lo, hi) = (rect.obj("MinPoint")?, rect.obj("MaxPoint")?);
    let origin = [lo.number("X")?, lo.number("Y")?];
    let size = [hi.number("X")? - origin[0], hi.number("Y")? - origin[1]];
    ensure!(
        size.iter().all(|x| x.is_finite() && *x > 0.),
        "Empty parameter range"
    );
    let step = curv.then(|| size.map(|x| 1e-5 * x));
    let mut points = vec![];
    if let Ok(point) = face.obj("PointOnFace").and_then(|o| xyz(&o))
        && let Ok(native) = eval.probe_surface(mul(point, 0.1))
        && let Ok(w) = Witness::read(&eval, id, native.uv, step)
        && distance(w.p, point) <= 1e-7
    {
        points.push(w);
    }
    let stations = [0.01, 0.25, 0.5, 0.75, 0.99];
    for s in stations {
        for t in stations {
            let uv = std::array::from_fn(|i| origin[i] + size[i] * [s, t][i]);
            if let Ok(w) = Witness::read(&eval, id, uv, step) {
                points.push(w);
            }
        }
    }
    Ok(points)
}

struct Evidence {
    range: Option<V3>,
    mesh: Option<Mesh>,
    points: Vec<Witness>,
}

pub(super) struct Supplement {
    faces: BTreeMap<i32, Evidence>,
    recovery: Option<sweep::Recovery>,
    pub report: Value,
}

fn width(result: &mut Value) {
    if let (Some(a), Some(b), Some(t)) = (
        result["lower"].as_f64(),
        result["upper"].as_f64(),
        result["tolerance"].as_f64(),
    ) {
        if b < a {
            result["lower"] = json!(0.);
            result["stop"] = json!("inconsistent_enclosures");
            result["converged"] = json!(false);
            result["width"] = Value::Null;
            return;
        }
        let w = (b - a).next_up();
        result["width"] = json!(w);
        result["converged"] = json!(w <= t);
        if w <= t {
            result["stop"] = json!("native_tolerance");
            result["reason"] = Value::Null;
        } else {
            result["stop"] = json!("native_interval");
            result["reason"] = json!("Native enclosure wider than requested");
        }
    }
}

impl Supplement {
    // Preserve the reason the fitted carrier was rejected. A recovered
    // exact chart participates in the full-domain analysis. Witnesses
    // alone can never remove a face from the unsupported list.
    pub fn classify(&mut self, issues: &mut Vec<Value>, pairs: &mut Vec<[i32; 2]>) {
        if let Some(s) = &self.recovery {
            let mut rejected = vec![];
            issues.retain(|item| {
                if item["face"]
                    .as_i64()
                    .is_some_and(|id| s.recovered(id as i32))
                {
                    rejected.push(item.clone());
                    false
                } else {
                    true
                }
            });
            self.report["rejected_carriers"] = json!(rejected);
            pairs.retain(|ids| !s.covers_pair(*ids));
        }
    }
    pub fn read(
        faces: &Obj,
        missing: &BTreeSet<i32>,
        pairs: &[[i32; 2]],
        dc: f64,
        path: Option<&str>,
    ) -> Result<Self> {
        let wall_faces: BTreeSet<_> = pairs.iter().flatten().copied().collect();
        let mut evidence = BTreeMap::new();
        let mut remaining = 32768;
        let chord = (dc * 0.125).clamp(0.001, 0.05);
        let mut summary = vec![];
        for &id in missing.union(&wall_faces) {
            let face = faces.item(id)?;
            let points = sample(&face, id, missing.contains(&id)).unwrap_or_default();
            let range = radial::range(&face).ok().filter(|bbox| {
                points
                    .iter()
                    .all(|w| (0..3).all(|k| bbox[k].between(w.p[k])))
            });
            let mesh = if wall_faces.contains(&id) {
                Mesh::read(&face, chord, &mut remaining, &points).ok()
            } else {
                None
            };
            summary.push(
                json!({"face":id,"witnesses":points.len(),"native_range":range.is_some(),
                "curvature_cross_checks":points.iter().filter(|w|w.curvature.is_some()).count(),
                "chord_mesh":mesh.is_some()}),
            );
            evidence.insert(
                id,
                Evidence {
                    range,
                    mesh,
                    points,
                },
            );
        }
        let recovery = path.and_then(|file| {
            sweep::Recovery::read(file, faces, &evidence.keys().copied().collect()).ok()
        });
        Ok(Self {
            faces: evidence,
            report: json!({"faces":summary,"chord_height_mm":chord,"sweep":recovery.as_ref().map(|s|&s.report),
            "scope":"Conditional on native trimmed-face evaluation, RangeBox coverage and CalculateFacets maximum chord height on each face. Full triangle projections subtract both chord heights. Curvature probes bound only the witnessed side, never an unsampled maximum from above."}),
            recovery,
        })
    }
    pub fn extrema(
        &mut self,
        low: &mut Value,
        high: &mut Value,
        missing: &BTreeSet<i32>,
        prior: Option<f64>,
        budget: usize,
    ) {
        for face in self.faces.values() {
            for w in &face.points {
                let Some([a, b]) = w.curvature else { continue };
                if b.lo > high["lower"].as_f64().unwrap_or(0.) {
                    high["lower"] = json!(b.lo);
                    high["witness"] = w.report();
                    high["witness"]["abs_per_mm"] = json!([b.lo, b.hi]);
                }
                if a.hi < low["upper"].as_f64().unwrap_or(f64::INFINITY) {
                    low["upper"] = json!(a.hi);
                    low["witness"] = w.report();
                    low["witness"]["abs_per_mm"] = json!([a.lo, a.hi]);
                }
            }
        }
        width(low);
        if let (Some(s), Some(previous)) = (&mut self.recovery, prior) {
            if let Some(limit) = s.peak(missing, previous, high, budget) {
                high["upper"] = json!(limit);
                width(high);
            }
            self.report["sweep"] = s.report.clone();
        }
    }

    pub fn walls(
        &mut self,
        app: &Obj,
        body: &Obj,
        pairs: &[[i32; 2]],
        cos: f64,
        partial: Value,
    ) -> (Value, Value) {
        // A null floor after an exhausted, empty exact search contributes
        // no candidates. Any unresolved exact subdomain contributes zero.
        let mut floor = partial["lower"].as_f64().unwrap_or_else(|| {
            if partial["stop"] == "exhausted" && partial["witness"].is_null() {
                f64::INFINITY
            } else {
                0.
            }
        });
        let mut gap = incomplete(
            partial,
            false,
            "Native enclosure wider than requested or missing a witness",
        );
        let mut candidates = vec![];
        let mut remaining = 2_000_000;
        let mut strip_budget = 4_000_000;
        let mut report = vec![];
        for &[a, b] in pairs {
            let (x, y) = (&self.faces[&a], &self.faces[&b]);
            let bbox = match (x.range, y.range) {
                (Some(p), Some(q)) => interval::len2(interval::sub(p, q)).sqrt().lo,
                _ => 0.,
            };
            let mesh = match (&x.mesh, &y.mesh) {
                (Some(p), Some(q)) if a != b => p.floor(q, &mut remaining),
                _ => None,
            };
            let sweep = self
                .recovery
                .as_ref()
                .and_then(|s| s.floor(a, b, cos, &mut strip_budget));
            let mut lower = bbox.max(mesh.unwrap_or(0.)).max(sweep.unwrap_or(0.));
            let mut upper = f64::INFINITY;
            let mut local = vec![];
            for &p in &x.points {
                for &q in &y.points {
                    if let Some(d) = p.chord(q, cos)
                        && d.hi < upper
                    {
                        upper = d.hi;
                        local.push((upper, p, q));
                    }
                }
            }
            // A contradictory bound is discarded even if the source API
            // reported a successful call.
            let conflict = lower > upper;
            if conflict {
                lower = 0.;
            }
            floor = floor.min(lower);
            candidates.extend(local.into_iter().rev().take(8));
            report.push(json!({"faces":[a,b],"range_lower_mm":bbox,"facet_lower_mm":mesh,
                "sweep_lower_mm":sweep.filter(|n|n.is_finite()),"sweep_excluded":sweep==Some(f64::INFINITY) && !conflict,
                "lower_mm":lower,"upper_mm":upper.is_finite().then_some(upper),"conflict":conflict}));
        }
        self.report["pairs"] = json!(report);
        gap["lower"] = json!(floor);
        width(&mut gap);
        let mut wall = material_wall(app, body, &gap);
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        // A nearer opposed chord can cross a void. Preserve a separately
        // validated material witness, even when it is not the gap witness.
        for (upper, p, q) in candidates.into_iter().take(32) {
            if upper >= wall["upper"].as_f64().unwrap_or(f64::INFINITY) {
                break;
            }
            let mut candidate = gap.clone();
            candidate["upper"] = json!(upper);
            candidate["witness"] = json!({"first":p.report(),"second":q.report()});
            width(&mut candidate);
            if upper < gap["upper"].as_f64().unwrap_or(f64::INFINITY) {
                gap = candidate.clone();
            }
            let checked = material_wall(app, body, &candidate);
            if checked["native_material_check"]["inside"] == true {
                wall = checked;
                break;
            }
        }
        (gap, wall)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn native_chords_require_both_normals_to_face_inward_along_the_segment() {
        let make = |x, nx| {
            let p = [x, 0., 0.];
            Witness {
                face: 1,
                uv: [0.5, 0.5],
                p,
                position: p.map(I::exact),
                normal: [nx, 0., 0.].map(I::exact),
                curvature: None,
            }
        };
        assert!(make(0., -1.).chord(make(2., 1.), 0.98).unwrap().between(2.));
        assert!(make(0., 1.).chord(make(2., -1.), 0.98).is_none());
        assert!(make(0., -1.).chord(make(0., 1.), 0.98).is_none());
        assert!(make(0., -1.).chord(make(2., -1.), 0.98).is_none());
    }

    #[test]
    fn broader_material_witness_must_recheck_the_requested_width() {
        let mut v = json!({"lower":1.29,"upper":1.30,"tolerance":0.02});
        width(&mut v);
        assert_eq!(v["converged"], true);
        v["upper"] = json!(1.60);
        width(&mut v);
        assert_eq!(v["converged"], false);
        assert_eq!(v["stop"], "native_interval");
        v["upper"] = json!(1.25);
        width(&mut v);
        assert_eq!(v["converged"], false);
        assert_eq!(v["lower"], 0.);
    }
}
