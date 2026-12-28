//! Interval jets for the native straight profile / cubic transport sweep.
//! Inputs are original, unapproximated ASM spine and frame-guide splines,
//! never the fitted BSplineSurface or an interpolation of evaluator samples.
use super::super::bezier::Jet;
use super::*;
use std::ops::{Add, Mul, Sub};
mod records;

type Coeff = [I; 4];
#[derive(Clone)]
struct Cubic {
    origin: f64,
    data: [Coeff; 3],
}

impl Cubic {
    // De Boor in the polynomial ring R[t-origin], separately on each
    // active knot interval. Positive weight-free cubic splines only.
    fn extract(knots: &[f64], poles: &[P3], domain: I) -> Result<Self> {
        let origin = domain.mid();
        let k = (3..poles.len())
            .find(|&i| knots[i] <= domain.lo && domain.hi <= knots[i + 1])
            .context("Sweep crosses a knot")?;
        let data = std::array::from_fn(|axis| {
            let mut p: [[I; 4]; 4] = std::array::from_fn(|i| {
                [I::exact(poles[k + i - 3][axis]), I::ZERO, I::ZERO, I::ZERO]
            });
            for d in 1..=3 {
                for j in (d..4).rev() {
                    let a = I::exact(knots[k + j - 3]);
                    let h = I::exact(knots[k + j + 1 - d]) - a;
                    let alpha = (I::exact(origin) - a) / h;
                    let delta: Coeff = std::array::from_fn(|q| p[j][q] - p[j - 1][q]);
                    p[j] = std::array::from_fn(|q| {
                        p[j - 1][q]
                            + alpha * delta[q]
                            + if q > 0 { delta[q - 1] / h } else { I::ZERO }
                    });
                }
            }
            p[3]
        });
        Ok(Self { origin, data })
    }
    fn at(&self, t: I, derivative: bool) -> Frame {
        let s = t - I::exact(self.origin);
        self.data.map(|[a, b, c, d]| {
            let first = (I::exact(3.) * d * s + I::exact(2.) * c) * s + b;
            let second = I::exact(6.) * d * s + I::exact(2.) * c;
            if derivative {
                D(first, second, I::exact(6.) * d)
            } else {
                D(((d * s + c) * s + b) * s + a, first, second)
            }
        })
    }
}

#[derive(Clone, Copy)]
struct D(I, I, I);
impl Add for D {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        D(self.0 + b.0, self.1 + b.1, self.2 + b.2)
    }
}
impl Sub for D {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        D(self.0 - b.0, self.1 - b.1, self.2 - b.2)
    }
}
impl Mul for D {
    type Output = Self;
    fn mul(self, b: Self) -> Self {
        let d = self.1 * b.0 + self.0 * b.1;
        let dd = self.2 * b.0 + I::exact(2.) * self.1 * b.1 + self.0 * b.2;
        D(self.0 * b.0, d, dd)
    }
}
type Frame = [D; 3];
fn vector_product(a: Frame, b: Frame) -> Frame {
    std::array::from_fn(|i| a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3])
}
fn normalized(v: Frame) -> Option<Frame> {
    let length = interval::len2(v.map(|q| q.0));
    if length.lo <= 0. || !length.finite() {
        return None;
    }
    let dot = |f: fn(D) -> I, g: fn(D) -> I| interval::dot(v.map(f), v.map(g));
    let r = I::ONE / length.sqrt();
    let q = dot(|a| a.0, |a| a.1) / length;
    let dd = (interval::len2(v.map(|a| a.1)) + dot(|a| a.0, |a| a.2)) / length;
    let inv = D(r, -q * r, (I::exact(3.) * q.sq() - dd) * r);
    Some(v.map(|a| a * inv))
}

#[derive(Clone)]
struct Span {
    t: I,
    spine: Cubic,
    guide: Cubic,
}

#[derive(Clone, Copy)]
struct Profile {
    start: P2,
    dir: P2,
    u: I,
}
impl Span {
    // Frame of an MTRAIL EDGE1 transport. Let T = C'/|C'| for the
    // spine C and Q be the stored guide vector. X = unit(Q x T) and
    // Y = T x X. Differentiate C + (a+bu) X + (c+du) Y twice with
    // interval arithmetic. A vanishing cross product refuses this chart.
    fn jet(&self, line: Profile, u: I, t: I) -> Option<Jet> {
        let path = self.spine.at(t, false);
        let tangent = self.spine.at(t, true);
        let x = normalized(vector_product(self.guide.at(t, false), tangent))?;
        let y = vector_product(normalized(tangent)?, x);
        let [a, b] = line.dir.map(I::exact);
        let r: Frame =
            std::array::from_fn(|i| D(a, I::ZERO, I::ZERO) * x[i] + D(b, I::ZERO, I::ZERO) * y[i]);
        let [s, w] = line.start.map(I::exact);
        let p: Frame = std::array::from_fn(|i| {
            path[i] + D(s + a * u, I::ZERO, I::ZERO) * x[i] + D(w + b * u, I::ZERO, I::ZERO) * y[i]
        });
        let mm = |v: Frame, f: fn(D) -> I| v.map(|q| I::exact(10.) * f(q));
        Some(Jet {
            position: mm(p, |q| q.0),
            tangent: [mm(r, |q| q.0), mm(p, |q| q.1)],
            second: [[I::ZERO; 3], mm(r, |q| q.1), mm(p, |q| q.2)],
        })
    }
}

struct Shape {
    spans: Vec<Span>,
    profiles: Vec<(Profile, Carrier)>,
}

struct Carrier {
    knots: [Vec<f64>; 2],
    points: Vec<f64>,
}
#[derive(Clone, Copy)]
struct Region {
    face: i32,
    span: usize,
    uv: [I; 2],
    ceiling: f64,
}

impl Shape {
    fn bound(&self, p: Profile, r: &Region) -> f64 {
        let [u, v] = r.uv;
        self.spans[r.span]
            .jet(p, u, v)
            .map_or(f64::INFINITY, |j| j.curvature()[1].hi)
    }
    fn split(&self, p: Profile, r: Region) -> Option<[Region; 2]> {
        let cut = |i: usize| {
            let range = r.uv[i];
            let middle = range.mid();
            if !(range.lo < middle && middle < range.hi) {
                return None;
            }
            let mut children = [r; 2];
            children[0].uv[i].hi = middle;
            children[1].uv[i].lo = middle;
            for row in &mut children {
                row.ceiling = self.bound(p, row);
            }
            Some(children)
        };
        let a = cut(0);
        let b = cut(1);
        let worst = |c: [Region; 2]| c[0].ceiling.max(c[1].ceiling);
        match (a, b) {
            (Some(u), Some(t)) if worst(u) < worst(t) => Some(u),
            (_, Some(t)) => Some(t),
            (other, None) => other,
        }
    }
    fn peak(
        &self,
        profiles: &BTreeMap<i32, Profile>,
        lower: f64,
        kc: f64,
        budget: usize,
        mut observe: impl FnMut(i32, P2, f64) -> Option<f64>,
    ) -> (f64, usize) {
        let mut queue = vec![];
        let mut best = lower;
        for (&face, &p) in profiles {
            for (span, s) in self.spans.iter().enumerate() {
                let mut r = Region {
                    face,
                    span,
                    uv: [p.u, s.t],
                    ceiling: f64::INFINITY,
                };
                r.ceiling = self.bound(p, &r);
                queue.push(r);
            }
        }
        let mut n = 0;
        loop {
            let (i, &r) = queue
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.ceiling.total_cmp(&b.1.ceiling))
                .unwrap();
            let p = profiles[&r.face];
            if (r.ceiling - best).next_up() <= kc || n == budget {
                return (r.ceiling, n);
            }
            let pt = r.uv.map(I::mid);
            if let Some(j) = self.spans[r.span].jet(p, I::exact(pt[0]), I::exact(pt[1])) {
                let k = j.curvature()[1].lo;
                if k > best
                    && let Some(x) = observe(r.face, pt, k)
                {
                    best = best.max(x);
                }
            }
            let Some([a, b]) = self.split(p, r) else {
                return (r.ceiling, n);
            };
            queue[i] = a;
            queue.push(b);
            n += 1;
        }
    }
}
struct Strip {
    position: V3,
    normal: V3,
}
pub(super) struct Recovery {
    shape: Shape,
    profiles: BTreeMap<i32, Profile>,
    evals: BTreeMap<i32, Obj>,
    strips: BTreeMap<i32, Vec<Strip>>,
    pub report: Value,
}

fn native_check(eval: &Obj, span: &Span, line: Profile, uv: P2) -> Result<f64> {
    ensure!(eval.param_on_face(uv)?, "No interior sweep witness");
    let j = span
        .jet(line, I::exact(uv[0]), I::exact(uv[1]))
        .context("Singular sweep")?;
    let [p, u, v] = eval.surface_jet(uv)?;
    ensure!(
        distance(p, j.position.map(I::mid)) <= 1e-7,
        "Sweep position mismatch"
    );
    for (x, y) in [u, v].into_iter().zip(j.tangent) {
        ensure!(
            distance(x, y.map(I::mid)) <= 1e-7 * (1. + dot(x, x).sqrt()),
            "Sweep tangent mismatch"
        );
    }
    let normal = unit(eval.face_normal_at_uv(uv)?)?;
    let same = dot(normal, unit(cross(u, v))?);
    ensure!(same.abs() > 1. - 1e-7, "Invalid sweep normal");
    // Some 2023 evaluators truncate GetSecondDerivatives. Use an
    // independent centered change of the two first derivatives to veto
    // mismatches, never to build the enclosure.
    for (i, d) in [line.u, span.t].into_iter().enumerate() {
        let h = (d.hi - d.lo) * 1e-5;
        let mut a = uv;
        let mut b = uv;
        a[i] -= h;
        b[i] += h;
        let (left, right) = (eval.surface_jet(a)?, eval.surface_jet(b)?);
        for k in 0..2 {
            let q = mul(sub(right[k + 1], left[k + 1]), 1. / (b[i] - a[i]));
            ensure!(
                distance(q, j.second[i + k].map(I::mid)) <= 1e-6 * (1. + dot(q, q).sqrt()),
                "Sweep second partial mismatch"
            );
        }
    }
    let native = eval.probe_surface(mul(p, 0.1))?;
    let mut pair = native.k_cm.map(|v| v.abs() * 0.1);
    pair.sort_by(f64::total_cmp);
    ensure!(
        distance(mul(native.point_cm, 10.), p) <= 1e-7
            && pair
                .into_iter()
                .zip(j.curvature())
                .all(|(k, s)| s.finite() && (k - s.mid()).abs() <= 1e-7 * (1. + k)),
        "Sweep principal curvature mismatch"
    );
    Ok(same.signum())
}

impl Recovery {
    pub fn recovered(&self, id: i32) -> bool {
        self.profiles.contains_key(&id)
    }
    pub fn covers_pair(&self, ids: [i32; 2]) -> bool {
        ids.iter().all(|id| self.strips.contains_key(id))
    }
    pub fn read(path: &str, faces: &Obj, selected: &BTreeSet<i32>) -> Result<Self> {
        let shape = records::read(path)?;
        let mut profiles = BTreeMap::new();
        let mut evals = BTreeMap::new();
        let mut strips = BTreeMap::new();
        let mut checks = 0;
        for &id in selected {
            let f = faces.item(id)?;
            let eval = f.obj("Evaluator")?;
            let kind = f.int("SurfaceType")?;
            if kind == 5890 {
                let p = xyz(&f.obj("PointOnFace")?)?;
                let n = unit(eval.face_normal_at_mm(p)?)?;
                strips.insert(
                    id,
                    vec![Strip {
                        position: radial::range(&f)?,
                        normal: n.map(|x| I::out(x - 1e-9, x + 1e-9)),
                    }],
                );
                continue;
            }
            if kind != 5897 {
                continue;
            }
            let net = f.obj("Geometry")?.surface_control_net()?;
            // Equal poles alone are insufficient. A different knot
            // sequence, degree or weight can describe a different face.
            if net.order != [4, 4] || net.weights.iter().any(|w| *w != 1.) {
                continue;
            }
            let mut candidates = shape
                .profiles
                .iter()
                .filter(|(_, p)| p.knots == net.knots && p.points == net.points_cm);
            let Some(&(line, _)) = candidates.next() else {
                continue;
            };
            ensure!(candidates.next().is_none(), "Ambiguous sweep association");
            let rect = eval.obj("ParamRangeRect")?;
            let (lo, hi) = (rect.obj("MinPoint")?, rect.obj("MaxPoint")?);
            ensure!(
                line.u.lo == lo.number("X")?
                    && line.u.hi == hi.number("X")?
                    && shape.spans[0].t.lo == lo.number("Y")?
                    && shape.spans.last().unwrap().t.hi == hi.number("Y")?,
                "Trim domain mismatch"
            );
            let mut orientation = None;
            let mut ranges = vec![];
            for s in &shape.spans {
                for (a, b) in [(0.17, 0.19), (0.75, 0.53), (0.41, 0.81)] {
                    let uv = [
                        line.u.lo + (line.u.hi - line.u.lo) * a,
                        s.t.lo + (s.t.hi - s.t.lo) * b,
                    ];
                    let sign = native_check(&eval, s, line, uv)?;
                    ensure!(
                        orientation.is_none_or(|n| n == sign),
                        "Changing sweep orientation"
                    );
                    orientation = Some(sign);
                    checks += 1;
                }
                let sign = I::exact(orientation.unwrap());
                // Whole generators over contiguous t intervals. These
                // strips enclose all points AND all normals, including
                // along the boundary and between native mesh vertices.
                let mut lo = s.t.lo;
                for k in 1..=64 {
                    let hi = if k == 64 {
                        s.t.hi
                    } else {
                        s.t.lo + (s.t.hi - s.t.lo) * (f64::from(k) / 64.)
                    };
                    ensure!(lo < hi, "Unresolved parameter strip");
                    let j = s
                        .jet(line, line.u, I { lo, hi })
                        .context("Unbounded frame")?;
                    let n = j.normal().context("Singular sweep strip")?;
                    ranges.push(Strip {
                        position: j.position,
                        normal: n.map(|x| x * sign),
                    });
                    lo = hi;
                }
            }
            strips.insert(id, ranges);
            profiles.insert(id, line);
            evals.insert(id, eval);
        }
        ensure!(!profiles.is_empty(), "No matching sweep faces");
        let report = json!({"faces":profiles.keys().collect::<Vec<_>>(),"knot_spans":shape.spans.len(),
            "native_second_order_checks":checks,"source":"ASM sweep_sur with exact_int_cur spine and frame guide",
            "normal_strips_per_span":64});
        Ok(Self {
            shape,
            profiles,
            evals,
            strips,
            report,
        })
    }

    pub fn peak(
        &mut self,
        selected: &BTreeSet<i32>,
        prior: f64,
        high: &mut Value,
        budget: usize,
    ) -> Option<f64> {
        let mut profiles = BTreeMap::new();
        for id in selected {
            profiles.insert(*id, *self.profiles.get(id)?);
        }
        let mut best = high["lower"].as_f64()?;
        let kc = high["tolerance"].as_f64()?;
        let (upper, steps) = self.shape.peak(&profiles, best, kc, budget, |id, uv, k| {
            let eval = &self.evals[&id];
            if !eval.param_on_face(uv).ok()? {
                return None;
            }
            let p = eval.surface_jet(uv).ok()?[0];
            let native = eval.probe_surface(mul(p, 0.1)).ok()?;
            let check = native.k_cm[0].abs().max(native.k_cm[1].abs()) * 0.1;
            if !check.is_finite()
                || distance(mul(native.point_cm, 10.), p) > 1e-7
                || (check - k).abs() > 1e-7 * (1. + k)
            {
                return None;
            }
            let observed = k.min(check.next_down());
            if observed > best {
                best = observed;
                high["lower"] = json!(best);
                high["witness"] =
                    json!({"face":id,"point_mm":p,"uv":uv,"method":"native_sweep_span"});
            }
            Some(best)
        });
        self.report["curvature_bisections"] = json!(steps);
        let limit = upper.max(prior);
        (limit.is_finite() && limit >= best).then_some(limit)
    }

    pub fn floor(&self, a: i32, b: i32, cos: f64, work: &mut usize) -> Option<f64> {
        let left = self.strips.get(&a)?;
        let right = self.strips.get(&b)?;
        if left.len().checked_mul(right.len())? > *work {
            return None;
        }
        let mut floor = f64::INFINITY;
        for x in left {
            for y in right {
                *work -= 1;
                if interval::dot(x.normal, y.normal).lo > -cos {
                    continue;
                }
                let d = interval::sub(y.position, x.position);
                if interval::dot(x.normal, d).lo >= 0. || interval::dot(y.normal, d).hi <= 0. {
                    continue;
                }
                floor = floor.min(interval::len2(d).sqrt().lo);
                if floor == 0. {
                    return Some(0.);
                }
            }
        }
        Some(floor)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interval_transport_includes_the_parabolic_peak() {
        // C = (3 t^2, 0, 3 t) cm. Q = +Y keeps the ruling parallel to Y.
        let domain = I { lo: 0., hi: 1. };
        let curve = |poles: &[P3]| {
            Cubic::extract(&[0., 0., 0., 0., 1., 1., 1., 1.], poles, domain).unwrap()
        };
        let s = Span {
            t: domain,
            spine: curve(&[[0., 0., 0.], [0., 0., 1.], [1., 0., 2.], [3., 0., 3.]]),
            guide: curve(&[[0., 1., 0.]; 4]),
        };
        let p = Profile {
            start: [0., 0.],
            dir: [0., 1.],
            u: domain,
        };
        for j in 0..=32 {
            let t = f64::from(j) / 32.;
            let jet = s.jet(p, I::exact(0.25), I::exact(t)).unwrap();
            assert!(jet.position[0].between(30. * t * t) && jet.position[1].between(2.5));
            assert!(jet.curvature()[1].between(1. / (15. * (1. + 4. * t * t).powf(1.5))));
        }
        let model = Shape {
            spans: vec![s],
            profiles: vec![],
        };
        let mut witness = 0.;
        let (hi, n) = model.peak(&BTreeMap::from([(1, p)]), 0., 0.001, 512, |_, _, k| {
            witness = k;
            Some(k)
        });
        assert!(n < 512 && witness <= 1. / 15. && hi >= 1. / 15. && hi - witness <= 0.001);
    }
    #[test]
    fn tangent_parallel_to_frame_guide_stays_unbounded() {
        let x = [D(I::ONE, I::ZERO, I::ZERO); 3];
        assert!(normalized(vector_product(x, x)).is_none());
    }
}
