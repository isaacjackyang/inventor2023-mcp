//! Planar Green integrals on rational knot spans. The polyline is only
//! used for topology screening, never for area, length or the model.
use super::*;
request!(NurbsSection{
    /// Each loop is a list of head-to-tail curves. Outer first, then disjoint holes. Winding is optional.
    loops:Vec<Vec<Nurbs>>,height_mm:f64
});
type Metrics = [f64; 4];
fn sum(a: Metrics, b: Metrics) -> Metrics {
    std::array::from_fn(|j| a[j] + b[j])
}
fn simpson(h: f64, a: Metrics, b: Metrics, c: Metrics) -> Metrics {
    std::array::from_fn(|j| h * (a[j] + 4. * b[j] + c[j]) / 6.)
}
struct Span<'a> {
    curve: &'a Curve<2>,
    index: usize,
    scale: f64,
    budget: &'a mut usize,
}
impl Span<'_> {
    fn value(&self, t: f64) -> Metrics {
        let ([x, y, _], [dx, dy, _]) = self.curve.span_sample(self.index, t);
        [
            0.5 * (x * dy - y * dx),
            0.5 * x * x * dy,
            -0.5 * y * y * dx,
            dx.hypot(dy),
        ]
    }
    fn integrate(&mut self, a: f64, b: f64, [l, m, r]: [Metrics; 3], depth: u8) -> Result<Metrics> {
        ensure!(
            *self.budget > 0 && depth < 38,
            "Section integration failed to converge"
        );
        *self.budget -= 1;
        let h = b - a;
        let u = self.value(a + 0.25 * h);
        let v = self.value(a + 0.75 * h);
        let coarse = simpson(h, l, m, r);
        let fine = sum(simpson(h / 2., l, u, m), simpson(h / 2., m, v, r));
        let s = self.scale;
        let units = [s * s, s * s * s, s * s * s, s];
        if depth >= 3
            && (0..4).all(|j| (coarse[j] - fine[j]).abs() <= 1e-10 * (fine[j].abs() + h * units[j]))
        {
            return Ok(std::array::from_fn(|j| {
                fine[j] + (fine[j] - coarse[j]) / 15.
            }));
        }
        let mid = a + h * 0.5;
        Ok(sum(
            self.integrate(a, mid, [l, u, m], depth + 1)?,
            self.integrate(mid, b, [m, v, r], depth + 1)?,
        ))
    }
}
fn point_gap(a: P2, b: P2, p: P2) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1]];
    let v = [p[0] - a[0], p[1] - a[1]];
    let s = d[0] * d[0] + d[1] * d[1];
    let t = if s > 0. {
        ((d[0] * v[0] + d[1] * v[1]) / s).clamp(0., 1.)
    } else {
        0.
    };
    (v[0] - t * d[0]).hypot(v[1] - t * d[1])
}
// Each extracted span is a rational Bezier with positive weights.
// Bound deviation by its control hull, subdividing in homogeneous space.
fn flatten(mut q: Vec<P3>, points: &mut Vec<P2>, eps: f64, depth: u8) -> Result<()> {
    ensure!(
        depth < 40 && points.len() < 4096,
        "Excessive subdivision or near-singular section"
    );
    let xy = |p: P3| [p[0] / p[2], p[1] / p[2]];
    let n = q.len();
    let (a, b) = (xy(q[0]), xy(q[n - 1]));
    if q.iter().all(|&p| point_gap(a, b, xy(p)) <= eps) {
        points.push(a);
        return Ok(());
    }
    let mut left = vec![q[0]];
    let mut right = vec![q[n - 1]];
    for count in (1..n).rev() {
        for j in 0..count {
            q[j] = std::array::from_fn(|k| 0.5 * (q[j][k] + q[j + 1][k]));
        }
        left.push(q[0]);
        right.push(q[count - 1]);
    }
    right.reverse();
    flatten(left, points, eps, depth + 1)?;
    flatten(right, points, eps, depth + 1)
}
fn edges(p: &[P2]) -> impl Iterator<Item = (P2, P2)> + '_ {
    p.iter().copied().zip(p.iter().copied().cycle().skip(1))
}
fn contains(p: &[P2], [x, y]: P2) -> bool {
    edges(p)
        .filter(|&(a, b)| {
            (a[1] > y) != (b[1] > y) && a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) > x
        })
        .count()
        % 2
        == 1
}
fn conflict(a: P2, b: P2, c: P2, d: P2, e: f64) -> bool {
    if (0..2).any(|k| a[k].max(b[k]) + e < c[k].min(d[k]) || c[k].max(d[k]) + e < a[k].min(b[k])) {
        return false;
    }
    let side = |a: P2, b: P2, p: P2| (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
    (side(a, b, c) * side(a, b, d) < 0. && side(c, d, a) * side(c, d, b) < 0.)
        || point_gap(a, b, c)
            .min(point_gap(a, b, d))
            .min(point_gap(c, d, a))
            .min(point_gap(c, d, b))
            <= e
}
fn screen(paths: &[Vec<P2>], eps: f64) -> Result<()> {
    for (i, p) in paths.iter().enumerate() {
        ensure!(p.len() >= 3, "Degenerate loop");
        for (j, (a, b)) in edges(p).enumerate() {
            for (k, (c, d)) in edges(p).enumerate().skip(j + 2) {
                if j == 0 && k == p.len() - 1 {
                    continue;
                }
                ensure!(
                    !conflict(a, b, c, d, 2. * eps),
                    "Loop {} crosses itself or is too close to resolve",
                    i + 1
                );
            }
        }
        for (j, q) in paths[..i].iter().enumerate() {
            ensure!(
                contains(q, p[0]) == (j == 0) && !contains(p, q[0]),
                "Holes must be inside the outer boundary and non-nested"
            );
            ensure!(
                !edges(p).any(|(a, b)| edges(q).any(|(c, d)| conflict(a, b, c, d, 2. * eps))),
                "Section boundaries intersect or nearly touch"
            );
        }
    }
    Ok(())
}
pub fn nurbs_section(p: NurbsSection) -> Result<Value> {
    positive(p.height_mm)?;
    ensure!(
        (1..=32).contains(&p.loops.len())
            && p.loops.iter().all(|v| !v.is_empty())
            && p.loops.iter().map(Vec::len).sum::<usize>() <= 256,
        "Supply 1-32 nonempty loops and at most 256 input curves"
    );
    let mut paths = vec![];
    let mut entities = vec![];
    let mut totals = [0.; 4];
    let mut loops = vec![];
    let mut budget = 500000;
    let origin = *p.loops[0][0]
        .poles_mm
        .first()
        .context("Missing outer poles")?;
    let scale = p
        .loops
        .iter()
        .flatten()
        .flat_map(|s| &s.poles_mm)
        .map(|q| (q[0] - origin[0]).hypot(q[1] - origin[1]))
        .fold(0., f64::max);
    let eps = (scale * 1e-5).max(1e-7);
    let mut vertices = 0;
    for (i, ring) in p.loops.iter().enumerate() {
        let start = entities.len();
        let mut poly = vec![];
        let mut metrics = [0.; 4];
        let mut previous = ring.last().context("Empty ring")?.expand()?.endpoints()?[1];
        for input in ring {
            let curve = input.expand()?;
            let [a, b] = curve.endpoints()?;
            ensure!(
                distance(previous, a) <= 1e-8,
                "Loop {} is open or out of order",
                i + 1
            );
            previous = b;
            let mut local = curve.clone();
            for q in &mut local.poles {
                q[0] -= origin[0];
                q[1] -= origin[1];
            }
            for index in curve.order - 1..curve.poles.len() {
                let (u, v) = (curve.knots[index], curve.knots[index + 1]);
                if u == v {
                    continue;
                }
                ensure!(entities.len() < 256, "Over 256 knot spans");
                let mut span = Span {
                    curve: &local,
                    index,
                    scale,
                    budget: &mut budget,
                };
                let initial = [0., 0.5, 1.].map(|x| span.value(x));
                metrics = sum(metrics, span.integrate(0., 1., initial, 0)?);
                let part = curve.clamp_interval(u, v)?;
                let poles = part
                    .poles
                    .iter()
                    .zip(&part.weights)
                    .map(|([x, y], w)| [x * w, y * w, *w])
                    .collect();
                flatten(poles, &mut poly, eps, 0)?;
                let mut entity = part.definition()["planar"].take();
                entity["kind"] = json!("nurbs");
                entities.push(entity);
            }
        }
        vertices += poly.len();
        ensure!(
            vertices <= 4096,
            "Section exceeds topology screening budget"
        );
        paths.push(poly);
        let [area, mx, my, length] = metrics;
        ensure!(
            metrics.iter().all(|x| x.is_finite()) && area.abs() > eps * eps,
            "Degenerate section"
        );
        loops.push(json!({"hole":i!=0,"first_entity":start+1,"span_count":entities.len()-start,"signed_area_mm2":area,
            "perimeter_mm":length,"centroid_mm":[origin[0]+mx/area,origin[1]+my/area]}));
        let sign = if i == 0 {
            area.signum()
        } else {
            -area.signum()
        };
        totals = sum(totals, [area * sign, mx * sign, my * sign, length]);
    }
    screen(&paths, eps)?;
    let [area, mx, my, perimeter] = totals;
    ensure!(area > eps * eps, "Invalid net area");
    let h = p.height_mm;
    let cx = origin[0] + mx / area;
    let cy = origin[1] + my / area;
    let job = json!({"steps":[{"op":"sketch","input":{"name":"SectionProfile","plane":"XY","entities":entities}},
        {"op":"extrude","input":{"name":"SectionBody","sketch":"SectionProfile","operation":"new_body","direction":"positive","distance_mm":h}}]});
    Job::parse(serde_json::from_value(job.clone())?)?.check()?;
    Ok(
        json!({"loops":loops,"area_mm2":area,"centroid_mm":[cx,cy],"perimeter_mm":perimeter,"volume_mm3":area*h,
        "solid_centroid_mm":[cx,cy,h/2.],"surface_area_mm2":2.*area+perimeter*h,"span_count":entities.len(),
        "topology_screen":{"chord_tolerance_mm":eps,"vertices":vertices,"certified":false},
        "recipe":job}),
    )
}
