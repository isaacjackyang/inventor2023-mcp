//! Diameter changes on hybrid parts. Check each proposed cut in source
//! coordinates, before the common invertible transformation.
use super::*;
fn distance_to_segment(p: P3, a: P3, b: P3) -> f64 {
    let d = sub(b, a);
    let t = (dot(sub(p, a), d) / dot(d, d)).clamp(0., 1.);
    distance(p, add(a, mul(d, t)))
}
fn axis_gap(a: Wall, b: Wall) -> f64 {
    let (u, v, d) = (sub(a.b, a.a), sub(b.b, b.a), sub(b.a, a.a));
    let n = cross(u, v);
    let det = dot(n, n);
    let mut nearest = distance_to_segment(a.a, b.a, b.b)
        .min(distance_to_segment(a.b, b.a, b.b))
        .min(distance_to_segment(b.a, a.a, a.b))
        .min(distance_to_segment(b.b, a.a, a.b));
    if det > 0. {
        let t = dot(cross(d, v), n) / det;
        let s = dot(cross(d, u), n) / det;
        if (0. ..=1.).contains(&t) && (0. ..=1.).contains(&s) {
            nearest = nearest.min(distance(add(a.a, mul(u, t)), add(b.a, mul(v, s))));
        }
    }
    nearest
}
fn panel_limit(panel: &Panel, w: Wall) -> Result<f64> {
    // Clip the face to the two end planes of the bore. In projection normal to
    // the drill the closest boundary point is on an original edge, or on one
    // of the two new clipping lines. Interior minima require an axis crossing.
    let f = Frame::new(sub(w.b, w.a), None)?;
    let h = distance(w.a, w.b);
    let n = panel.frame.z;
    let origin = panel.origin;
    let local = |p| panel.frame.xy(sub(p, origin));
    let mut limit = f64::INFINITY;
    let nz = dot(n, f.z);
    if nz.abs() > 1e-12 {
        let t = dot(n, sub(origin, w.a)) / nz;
        if t > EPS && t < h - EPS && !panel.clear(local(add(w.a, mul(f.z, t)))) {
            return Ok(0.);
        }
    }
    for e in &panel.segments {
        let lift = |p| sub(add(origin, panel.frame.world(p, 0.)), w.a);
        let (a, b) = (lift(e.start), lift(e.end));
        let (lo, hi) = (dot(a, f.z), dot(b, f.z));
        if lo.min(hi) > h + EPS || lo.max(hi) < -EPS {
            continue;
        }
        let clip = |p, z: f64| {
            if (hi - lo).abs() < 1e-12 {
                p
            } else {
                add(p, mul(sub(b, a), (z.clamp(0., h) - z) / (hi - lo)))
            }
        };
        let x = f.xy(clip(a, lo));
        let y = f.xy(clip(b, hi));
        let d = if infer::gap(x, y) < 1e-10 {
            infer::gap(x, [0.; 2])
        } else {
            infer::seg_dist([0.; 2], x, y)
        };
        limit = limit.min(d);
    }
    let v = sub(n, mul(f.z, nz));
    if dot(v, v) > 1e-20 {
        for c in [w.a, w.b] {
            let d = mul(v, dot(n, sub(origin, c)) / dot(v, v));
            if !panel.clear(local(add(c, d))) {
                limit = limit.min(select::norm(d));
            }
        }
    }
    Ok(limit)
}
pub(super) fn radii(core: &Core, solid: &PlanarSolid, p: &Reconstruct) -> Result<Vec<f64>> {
    let mut sizes = core.drills.iter().map(|w| w.r).collect::<Vec<_>>();
    let edits = p.bores.as_deref().unwrap_or_default();
    if edits.is_empty() && core.slopes.is_empty() {
        return Ok(sizes);
    }
    let mut seen = HashSet::new();
    for change in edits {
        let i = (0..sizes.len())
            .find(|i| change.feature == format!("HybridBore{:03}", i + 1))
            .context("Unknown hybrid bore")?;
        ensure!(seen.insert(i), "Repeated hybrid bore edit");
        ensure!(
            (sizes[i] * 2. - change.expected_diameter_mm).abs() < EPS,
            "Stale hybrid diameter"
        );
        positive(change.diameter_mm)?;
        sizes[i] = change.diameter_mm / 2.;
    }
    let panels = solid
        .faces
        .iter()
        .map(|f| Panel::read(f, &solid.vertices_mm))
        .collect::<Result<Vec<_>>>()?;
    for (i, &w) in core.drills.iter().enumerate() {
        let slope = core.slopes.get(&i).copied();
        if !seen.contains(&i) && slope.is_none() {
            continue;
        }
        let r = sizes[i];
        let extent = |id, w| -> Result<Wall> {
            if let Some(s) = core.slopes.get(&id) {
                s.tool(w, sizes[id])
            } else {
                Ok(w)
            }
        };
        let tool = extent(i, w)?;
        for &t in &core.tapers {
            ensure!(
                !close(w.a, t.a) && !close(w.b, t.a),
                "Cannot independently change the neck of a countersink"
            );
            if r > w.r {
                ensure!(
                    axis_gap(w, t) > r + t.end_r + EPS,
                    "Bore too close to a countersink"
                );
            }
        }
        for (j, &other) in core.drills.iter().enumerate() {
            if i == j {
                continue;
            }
            let adjacent = [w.a, w.b]
                .iter()
                .any(|&x| close(x, other.a) || close(x, other.b));
            if adjacent {
                ensure!(
                    (r - sizes[j]).abs() > EPS
                        && (w.r - other.r).signum() == (r - sizes[j]).signum(),
                    "Edit collapses or reverses a bore shoulder"
                );
            } else if r > w.r || slope.is_some() {
                ensure!(
                    axis_gap(tool, extent(j, other)?) > r + sizes[j] + EPS,
                    "Bore clearance to another drill is insufficient"
                );
            }
        }
        if r <= w.r && slope.is_none() {
            continue;
        }
        for (j, panel) in panels.iter().enumerate() {
            if let Some(s) = slope
                && s.opening(j, panel, w, r)?
            {
                continue;
            }
            ensure!(
                panel_limit(panel, tool)? > r + EPS,
                "Bore expansion crosses a core face or boundary"
            );
        }
        for patch in &core.patches {
            // Each restored minor circular segment lies in the disk on its
            // chord as diameter. Enclose its extrusion in a capsule.
            let a = patch.rim;
            let c = mul(add(a.p, a.q), 0.5);
            let box_axis = Wall {
                a: c,
                b: add(c, sub(patch.end, a.c)),
                ..w
            };
            ensure!(
                axis_gap(tool, box_axis) > r + distance(a.p, a.q) / 2. + EPS,
                "Cannot prove bore clearance to a curved flank"
            );
        }
    }
    Ok(sizes)
}
