//! Check the requested local change, then compare geometry across independent
//! document opens without relying on transient keys or collection order.
use super::*;
mod arcs;
mod regions;
mod splits;
use regions::Patch;
use select::{distance, dot, sub, unit};

const EPS: f64 = gap::chain::JOIN;
type Quantized = [i64; 3];
type EdgeStamp = (i32, Vec<Quantized>);

fn quantize(v: f64) -> i64 {
    (v * 10_000.).round() as i64
}

#[derive(Clone, PartialOrd, Ord, PartialEq, Eq, serde::Serialize)]
struct FaceStamp {
    surface: i32,
    area: i64,
    bounds: [Quantized; 2],
    loops: i32,
    edges: Vec<EdgeStamp>,
}

fn digest(mut faces: Vec<FaceStamp>) -> Result<String> {
    for face in &mut faces {
        face.edges.sort_unstable();
    }
    faces.sort_unstable();
    Ok(references::hash(&serde_json::to_vec(&faces)?))
}

fn circle(e: &Obj) -> Result<(P3, P3, f64)> {
    let g = e.obj("Geometry")?;
    let c = xyz(&g.obj("Center")?)?;
    let n = unit(inspect::vector(&g.obj("Normal")?)?)?;
    let r = g.number("Radius")? * 10.;
    check::coord(c)?;
    ensure!(r.is_finite() && r > 0., "Invalid circular edge");
    Ok((c, n, r))
}

// Use a finer grid than the face digest for the seam audit. Include
// multiplicity, ignore native enumeration order and traversal direction.
pub(super) fn unpaired<'a>(edges: impl Iterator<Item = &'a Obj>) -> Result<String> {
    boundary_digest(edges, &[], &[])
}
pub(super) fn split_boundary(
    edges: &[Obj],
    pieces: &[[P3; 2]],
    arcs: &[[P3; 3]],
) -> Result<String> {
    boundary_digest(edges.iter(), pieces, arcs)
}
fn boundary_digest<'a>(
    edges: impl Iterator<Item = &'a Obj>,
    pieces: &[[P3; 2]],
    arcs: &[[P3; 3]],
) -> Result<String> {
    let fine = |v: f64| (v * 1_000_000.).round() as i64;
    let mut stamps = edges
        .map(|e| edge_stamp(e, fine))
        .collect::<Result<Vec<_>>>()?;
    for &piece in pieces {
        stamps.push(splits::line_stamp(piece, fine)?);
    }
    for &arc in arcs {
        stamps.push(sample_stamp(5125, arcs::samples(arc)?, fine));
    }
    stamps.sort_unstable();
    Ok(references::hash(&serde_json::to_vec(&stamps)?))
}
fn edge_stamp(e: &Obj, quantize: fn(f64) -> i64) -> Result<EdgeStamp> {
    let kind = e.int("GeometryType")?;
    if kind == 5124 {
        // A full circle can acquire a different seam or reverse its axis.
        let (c, n, r) = circle(e)?;
        let axis = n.map(quantize);
        return Ok((
            kind,
            vec![
                c.map(quantize),
                axis.min(axis.map(|v| -v)),
                [quantize(r), 0, 0],
            ],
        ));
    }
    let steps = if matches!(kind, 5122 | 5123) { 2 } else { 8 };
    let samples = e.obj("Evaluator")?.edge_samples(steps)?;
    Ok(sample_stamp(kind, samples, quantize))
}
fn sample_stamp(
    kind: i32,
    samples: impl IntoIterator<Item = P3>,
    quantize: fn(f64) -> i64,
) -> EdgeStamp {
    let mut row: Vec<_> = samples.into_iter().map(|p| p.map(quantize)).collect();
    if row.iter().rev().lt(row.iter()) {
        row.reverse();
    }
    (kind, row)
}

// Match every straight segment exactly once, allowing different loop starts,
// traversal directions and native edge order. Vertex membership alone misses
// permutations that connect the same corners by different segments.
fn same_segments(points: &[P3], segments: &[[P3; 2]]) -> bool {
    if points.len() < 3 || segments.len() != points.len() {
        return false;
    }
    let mut used = vec![false; points.len()];
    for &[a, b] in segments {
        let mut matches = points.iter().enumerate().filter(|&(i, &p)| {
            let q = points[(i + 1) % points.len()];
            (distance(a, p) <= EPS && distance(b, q) <= EPS)
                || (distance(b, p) <= EPS && distance(a, q) <= EPS)
        });
        let Some((i, _)) = matches.next() else {
            return false;
        };
        if used[i] || matches.next().is_some() {
            return false;
        }
        used[i] = true;
    }
    true
}

// Read each physical loop once. The Inventor loop and edge orders need not
// match their order on the original sheet, including after a save and reopen.
enum Boundary {
    Circle {
        center: P3,
        axis: P3,
        radius: f64,
    },
    Polygon(Vec<[P3; 2]>),
    Arcs {
        owner: Obj,
        vertex: P3,
        count: usize,
    },
}

impl Boundary {
    fn read(owner: &Obj) -> Result<Option<Self>> {
        let edges = owner.obj("Edges")?;
        let count = edges.int("Count")?;
        if count == 1 {
            let edge = edges.item(1)?;
            if edge.int("GeometryType")? != 5124 {
                return Ok(None);
            }
            let (center, axis, radius) = circle(&edge)?;
            let eval = edge.obj("Evaluator")?;
            let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
            let full = std::f64::consts::TAU * radius;
            let length = eval.length_mm(lo, hi)?;
            if !length.is_finite() || (length - full).abs() > EPS + full * 1e-9 {
                return Ok(None);
            }
            return Ok(Some(Self::Circle {
                center,
                axis,
                radius,
            }));
        }
        if !(2..=256).contains(&count) {
            return Ok(None);
        }
        let mut segments = Vec::new();
        for i in 1..=count {
            let e = edges.item(i)?;
            let end = |k| xyz(&e.obj(k)?.obj("Point")?);
            match e.int("GeometryType")? {
                5122 | 5123 => segments.push([end("StartVertex")?, end("StopVertex")?]),
                5125 => {
                    // The first arc vertex excludes unrelated holes cheaply.
                    // Check the full, oriented trim only on plausible candidates.
                    return Ok(Some(Self::Arcs {
                        owner: owner.clone(),
                        vertex: end("StartVertex")?,
                        count: count as usize,
                    }));
                }
                _ => return Ok(None),
            }
        }
        Ok(Some(Self::Polygon(segments)))
    }

    fn matches(&self, rim: &Value) -> Result<bool> {
        match (self, rim["kind"].as_str()) {
            (
                Self::Circle {
                    center,
                    axis,
                    radius,
                },
                Some("circle"),
            ) => {
                let normal = unit(serde_json::from_value(rim["normal"].clone())?)?;
                let expected = serde_json::from_value(rim["center_mm"].clone())?;
                Ok(distance(*center, expected) <= EPS
                    && dot(normal, *axis).abs() >= 1. - 1e-9
                    && dot(sub(*center, expected), normal).abs()
                        + radius * select::norm(cage::cross(normal, *axis))
                        <= EPS
                    && (radius - rim["radius_mm"].as_f64().context("Missing rim radius")?).abs()
                        <= EPS)
            }
            (Self::Polygon(segments), Some("polygon")) => {
                let points: Vec<P3> = serde_json::from_value(rim["points_mm"].clone())?;
                Ok(same_segments(&points, segments))
            }
            (
                Self::Arcs {
                    owner,
                    vertex,
                    count,
                },
                Some("arc_chain"),
            ) => {
                let points: Vec<P3> = serde_json::from_value(rim["points_mm"].clone())?;
                Ok(points.len() == *count
                    && points.iter().any(|p| distance(*vertex, *p) <= EPS)
                    && rim::curved::matches(owner, rim)?)
            }
            _ => Ok(false),
        }
    }
}

fn cap_matches(f: &Obj, stamp: &FaceStamp, area: f64, patch: &Patch<'_>) -> Result<bool> {
    if !matches!(stamp.surface, 5890 | 5897)
        || stamp.loops as usize != patch.rims.len()
        || stamp.edges.len() != patch.edges
        || !close(area, patch.area)
    {
        return Ok(false);
    }
    let mut actual = Vec::new();
    let loops = f.obj("EdgeLoops")?;
    for i in 1..=stamp.loops {
        let ring = loops.item(i)?;
        let Some(boundary) = Boundary::read(&ring)? else {
            return Ok(false);
        };
        actual.push((ring.flag("IsOuterEdgeLoop")?, boundary));
    }
    if !patch.matches(&actual)? {
        return Ok(false);
    }
    let rim = patch.rims[0];
    let normal = unit(serde_json::from_value(rim["normal"].clone())?)?;
    let origin: P3 = if rim["kind"] == "circle" {
        serde_json::from_value(rim["center_mm"].clone())?
    } else {
        serde_json::from_value(rim["points_mm"][0].clone())?
    };
    let on_plane = |p| dot(normal, sub(p, origin)).abs() <= EPS;
    let probe = xyz(&f.obj("PointOnFace")?)?;
    if !on_plane(probe) || dot(middle::face_normal(f, probe)?, normal).abs() < 1. - 1e-9 {
        return Ok(false);
    }
    if stamp.surface == 5897 {
        // Positive rational weights keep the patch within the convex hull
        // of its Cartesian poles, including between the sampled boundaries.
        let net = f.obj("Geometry")?.surface_control_net()?;
        ensure!(
            net.weights.iter().all(|&w| w.is_finite() && w > 0.)
                && net
                    .points_cm
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .all(|p| on_plane(p.map(|v| v * 10.))),
            "Patch control net leaves the rim plane"
        );
    }
    Ok(true)
}

fn face_stamp(f: &Obj, [lo, hi]: [P3; 2], cuts: &mut splits::Cuts) -> Result<(f64, FaceStamp)> {
    let area = f.obj("Evaluator")?.number("Area")? * 100.;
    ensure!(area.is_finite() && area > 0., "Invalid repaired face area");
    let edges = f.obj("Edges")?;
    let stamp = FaceStamp {
        surface: f.int("SurfaceType")?,
        area: quantize(area),
        bounds: [lo.map(quantize), hi.map(quantize)],
        loops: f.obj("EdgeLoops")?.int("Count")?,
        edges: cuts.stamps(&edges)?,
    };
    Ok((area, stamp))
}

// A valid closed solid of the requested volume could still have lost
// original faces in the stitch. Match the whole source sheet as well.
pub(super) fn original_sheet(b: &Obj) -> Result<String> {
    original_sheets(std::slice::from_ref(b))
}

// Compare the multiset of faces across all bases with the surviving faces
// of the final body. Sheet boundaries and collection order need not survive.
pub(super) fn original_sheets(bodies: &[Obj]) -> Result<String> {
    split_source(bodies, &json!([]))
}

pub(super) fn split_source(bodies: &[Obj], cuts: &Value) -> Result<String> {
    let by_base = splits::by_base(cuts, bodies.len())?;
    let mut faces = Vec::new();
    for (body, planned) in bodies.iter().zip(by_base) {
        let mut changes = splits::Cuts::read(body, planned)?;
        let list = body.obj("Faces")?;
        let count = list.int("Count")?;
        ensure!(count > 0, "Empty source sheet");
        for i in 1..=count {
            let face = list.item(i)?;
            faces.push(face_stamp(&face, select::selection_bounds(&face)?, &mut changes)?.1);
        }
        changes.finish()?;
    }
    digest(faces)
}

// Knit can absorb the patch into an adjacent face. Its input must still
// be the exact reviewed patch, including every hole and its topological role.
pub(super) fn merged_patch(body: &Obj, plan: &Value, i: usize) -> Result<()> {
    let patches = Patch::stitched(plan)?;
    let patch = patches.get(i).context("Missing reviewed patch")?;
    let f = single(body, "Faces")?;
    let (area, stamp) = face_stamp(
        &f,
        select::selection_bounds(&f)?,
        &mut splits::Cuts::default(),
    )?;
    ensure!(
        cap_matches(&f, &stamp, area, patch)?,
        "Merged patch differs from reviewed loops"
    );
    Ok(())
}

pub(super) fn geometry(x: &Ctx<'_>, b: &Obj, before: &Value) -> Result<(String, Option<String>)> {
    let selected = &before["selection"];
    let mut removed = Vec::new();
    let kind = before["repair"]["kind"].as_str();
    let caps = match kind {
        Some("cap") => vec![Patch::single(selected)?],
        Some("cap_openings") => selected["openings"]
            .as_array()
            .context("Missing opening list")?
            .iter()
            .map(Patch::single)
            .collect::<Result<_>>()?,
        Some("cap_regions") => Patch::regions(selected)?,
        Some("stitch_sheets") => Patch::stitched(selected)?,
        Some("heal_faces") => {
            let rows = selected["faces"]
                .as_array()
                .context("Missing selected faces")?;
            ensure!(!rows.is_empty(), "Missing healing probes");
            for row in rows {
                let p = serde_json::from_value(row["point_mm"].clone())?;
                check::coord(p)?;
                removed.push((p, x.p3(p)?));
            }
            Vec::new()
        }
        _ => bail!("Missing repair type"),
    };
    let list = b.obj("Faces")?;
    let mut faces = Vec::new();
    let mut seen = vec![false; caps.len()];
    let mut remaining = Vec::new();
    for i in 1..=list.int("Count")? {
        let f = list.item(i)?;
        let [lo, hi] = select::selection_bounds(&f)?;
        for k in 0..3 {
            ensure!(
                lo[k].is_finite() && hi[k].is_finite() && lo[k] <= hi[k],
                "Invalid face bounds"
            );
        }
        for (p, native) in &removed {
            if (0..3).all(|k| p[k] >= lo[k] - EPS && p[k] <= hi[k] + EPS) {
                let hit = xyz(&f.make("GetClosestPointTo", vec![native.as_arg()])?)?;
                ensure!(
                    distance(*p, hit) > EPS,
                    "A selected face probe remains on the healed body"
                );
            }
        }
        let (area, stamp) = face_stamp(&f, [lo, hi], &mut splits::Cuts::default())?;
        let mut matched = false;
        for (patch, used) in caps.iter().zip(&mut seen) {
            if cap_matches(&f, &stamp, area, patch)? {
                ensure!(!matched && !*used, "Ambiguous cap or duplicate rim");
                matched = true;
                *used = true;
            }
        }
        if !caps.is_empty() && !matched {
            remaining.push(stamp.clone());
        }
        faces.push(stamp);
    }
    ensure!(
        seen.iter().all(|v| *v),
        "Expected a distinct planar face matching each reviewed patch, its loops and net area"
    );
    let all = digest(faces)?;
    let surviving = if !caps.is_empty() {
        Some(digest(remaining)?)
    } else if kind == Some("stitch_sheets") {
        // Pure stitch: every face must be accounted for by a source base.
        Some(all.clone())
    } else {
        None
    };
    Ok((all, surviving))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn match_the_segment_pairs_not_just_vertices() {
        let [a, b, c, d] = [[0., 0., 2.], [4., 0., 2.], [4., 4., 2.], [0., 4., 2.]];
        let rim = [a, b, c, d];
        assert!(same_segments(&rim, &[[b, a], [c, d], [a, d], [b, c]]));
        assert!(!same_segments(&rim, &[[a, c], [c, b], [b, d], [d, a]]));
        assert!(!same_segments(&rim, &[[b, a], [c, d], [a, d], [d, a]]));
    }

    #[test]
    fn digest_ignores_order_and_small_roundoff() -> Result<()> {
        let stamp = |area| FaceStamp {
            surface: 5890,
            area: quantize(area),
            bounds: [[0; 3], [10000; 3]],
            loops: 1,
            edges: vec![(5123, vec![[0; 3]]), (5123, vec![[10000; 3]])],
        };
        let original = digest(vec![stamp(1.), stamp(2.)])?;
        let mut a = stamp(1. + 1e-9);
        a.edges.reverse();
        assert_eq!(original, digest(vec![stamp(2.), a])?);
        assert_ne!(original, digest(vec![stamp(1.001), stamp(2.)])?);
        Ok(())
    }

    #[test]
    fn stitched_digest_preserves_multiplicity_across_sheet_boundaries() -> Result<()> {
        let face = |z| FaceStamp {
            surface: 5890,
            area: 10000,
            bounds: [[0, 0, z], [10000, 10000, z]],
            loops: 1,
            edges: vec![(5124, vec![[5000, 5000, z]])],
        };
        let sheets = [vec![face(0), face(1)], vec![face(0)]];
        let expected = digest(sheets.into_iter().flatten().collect())?;
        assert_eq!(expected, digest(vec![face(1), face(0), face(0)])?);
        assert_ne!(expected, digest(vec![face(1), face(0)])?);
        assert_ne!(expected, digest(vec![face(1), face(1), face(0)])?);
        Ok(())
    }
}
