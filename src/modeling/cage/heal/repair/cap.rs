//! Test an ordered rim in its own plane. Preserve all 3D rim coordinates,
//! including collinear vertices, so no new T-junctions are introduced.
use super::*;

// During inference the local indices and winding can change as sheets
// are paired. Use the same geometric start and direction for ear clipping
// before the search and for the reviewed cap of the selected region.
pub(super) fn inferred(
    id: usize,
    shell: usize,
    ring: &[usize],
    points: &[P3],
    limits: &Limits,
) -> (Value, Result<Vec<Tri>>) {
    let mut ordered = ring.to_vec();
    let start = (0..ordered.len())
        .min_by(|&a, &b| points[ordered[a]].partial_cmp(&points[ordered[b]]).unwrap())
        .unwrap();
    ordered.rotate_left(start);
    let reversed = ordered.len() >= 3 && points[ordered[1]] > points[ordered[ordered.len() - 1]];
    if reversed {
        ordered[1..].reverse();
    }
    let strict = Limits {
        planarity_mm: limits.planarity_mm.min(EPS),
        ..*limits
    };
    let (info, mut caps) = inspect(id, shell, &ordered, points, &strict);
    if reversed && let Ok(tris) = &mut caps {
        for t in tris {
            t.swap(1, 2);
        }
    }
    (info, caps)
}

pub(super) fn inspect(
    id: usize,
    shell: usize,
    ring: &[usize],
    points: &[P3],
    limits: &Limits,
) -> (Value, Result<Vec<Tri>>) {
    let p = ring.iter().map(|&i| points[i]).collect::<Vec<_>>();
    let mut min = p[0];
    let mut max = p[0];
    for q in &p {
        for k in 0..3 {
            min[k] = min[k].min(q[k]);
            max[k] = max[k].max(q[k]);
        }
    }
    let center = avg(p.iter().copied());
    let mut axis = [0.; 3];
    let mut perimeter = 0.;
    for (&a, &b) in p.iter().zip(p.iter().cycle().skip(1)) {
        perimeter += distance(a, b);
        axis = add(axis, cross(sub(a, center), sub(b, center)));
    }
    let mut deviation = None;
    let caps = (|| -> Result<Vec<Tri>> {
        ensure!(
            norm(axis) > (EPS * perimeter).max(1e-9),
            "Ambiguous or vanishing rim plane"
        );
        let n = unit(axis);
        let mut error: f64 = 0.;
        let flat = p
            .iter()
            .map(|&q| {
                let d = sub(q, center);
                let h = dot(d, n);
                error = error.max(h.abs());
                sub(d, mul(n, h))
            })
            .collect::<Vec<_>>();
        deviation = Some(error);
        ensure!(
            perimeter <= limits.max_perimeter_mm,
            "Perimeter exceeds max_perimeter_mm"
        );
        ensure!(
            error <= limits.planarity_mm,
            "Non-planar boundary exceeds planarity_mm"
        );
        ensure!(
            (3..=256).contains(&ring.len()),
            "Expected 3-256 rim vertices"
        );
        let patch = triangulate(&flat, n)?;
        Ok(patch.into_iter().map(|t| t.map(|i| ring[i])).collect())
    })();
    (
        json!({"id":id,"component":shell+1,"perimeter_mm":perimeter,"points_mm":p,
        "bounds_mm":{"min":min,"max":max},"plane_deviation_mm":deviation,
        "eligible":caps.is_ok(),"reason":caps.as_ref().err().map(|e|e.to_string()),
        "warning":"Filling removes this opening. Verify design intent."}),
        caps,
    )
}

fn triangulate(p: &[P3], n: P3) -> Result<Vec<Tri>> {
    let turn = |a, b, c| dot(normal([p[a], p[b], p[c]]), n);
    let mut ring = (0..p.len()).collect::<Vec<_>>();
    for (a, b) in edges(&ring) {
        ensure!(distance(p[a], p[b]) > 1e-7, "Collapsed projected edge");
        for &i in &ring {
            if i != a && i != b {
                ensure!(
                    distance(p[i], project(p[i], p[a], p[b])) > EPS,
                    "Touching, folded or repeated rim vertex"
                );
            }
        }
        for (c, d) in edges(&ring) {
            if c > a && b != c && a != d {
                ensure!(
                    turn(a, b, c) * turn(a, b, d) >= 0. || turn(c, d, a) * turn(c, d, b) >= 0.,
                    "Self-intersecting projected rim"
                );
            }
        }
    }
    let mut tris = Vec::with_capacity(p.len() - 2);
    // Ear clipping with a closed point-in-triangle test. A vertex on a
    // candidate diagonal blocks that ear even if the triangle interior is free.
    while ring.len() >= 3 {
        let len = ring.len();
        let mut ear = None;
        for i in 0..len {
            let [a, b, c] = [ring[(i + len - 1) % len], ring[i], ring[(i + 1) % len]];
            let t = [a, b, c];
            if turn(a, b, c) <= 0. || degenerate(t.map(|j| p[j])) {
                continue;
            }
            if ring.iter().any(|&v| {
                !t.contains(&v)
                    && edges(&t).all(|(s, e)| turn(s, e, v) >= -EPS * distance(p[s], p[e]))
            }) {
                continue;
            }
            ear = Some((i, t));
            break;
        }
        let (i, t) = ear.context("No safe ear for this rim")?;
        tris.push(t);
        ring.remove(i);
    }
    Ok(tris)
}
