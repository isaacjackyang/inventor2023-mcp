//! Planar free rims, ordered for BoundaryPatchLoops.Add(ObjectCollection).
use super::*;
use cage::{add, cross, mul};
use select::{distance, dot, norm, sub, unit};
use std::{
    collections::HashMap,
    f64::consts::{PI, TAU},
};

const EPS: f64 = gap::chain::JOIN; // mm

pub(super) mod curved;
mod separate;

pub(super) use separate::regions;

// Native transient vertex keys are local to a topology state. Use them for
// connectivity only, never expose them as persistent IDs. Walk free edges in
// collection order so a change in numeric key allocation does not renumber rims.
type PathEdges = Vec<(usize, usize)>;

fn cycles(ends: &[[i32; 2]]) -> Result<Vec<PathEdges>> {
    let mut incident = HashMap::<i32, Vec<_>>::new();
    for (i, &[a, b]) in ends.iter().enumerate() {
        ensure!(a != b, "Collapsed rim edge");
        incident.entry(a).or_default().push((i, 0));
        incident.entry(b).or_default().push((i, 1));
    }
    ensure!(
        incident.values().all(|v| v.len() == 2),
        "Open or branching rim"
    );
    let mut paths = Vec::new();
    for &[start, _] in ends {
        if !incident.contains_key(&start) {
            continue;
        }
        let mut at = start;
        let mut path = Vec::new();
        while let Some(pair) = incident.remove(&at) {
            let (i, side) = if path.last().is_some_and(|&(i, _)| i == pair[0].0) {
                pair[1]
            } else {
                pair[0]
            };
            path.push((i, side));
            at = ends[i][1 - side];
        }
        ensure!(
            at == start && (2..=256).contains(&path.len()),
            "Expected 2..256 connected edges per opening"
        );
        paths.push(path);
    }
    Ok(paths)
}

fn limit(perimeter: f64, max: f64) -> Result<()> {
    ensure!(
        max.is_finite() && perimeter > 0. && perimeter <= max,
        "Opening exceeds max_perimeter_mm"
    );
    Ok(())
}

fn circle(center: P3, radius: f64, normal: P3, length: f64, max: f64) -> Result<Value> {
    check::coord(center)?;
    let normal = unit(normal)?;
    let perimeter = TAU * radius;
    ensure!(
        radius > EPS && (perimeter - length).abs() <= EPS + perimeter * 1e-9,
        "Expected a full nondegenerate circle"
    );
    limit(perimeter, max)?;
    Ok(
        json!({"kind":"circle", "edge_count":1, "perimeter_mm":perimeter,
        "area_mm2":PI * radius * radius, "center_mm":center, "radius_mm":radius, "normal":normal}),
    )
}

fn polygon(points: &[P3], max: f64) -> Result<Value> {
    let n = points.len();
    ensure!((3..=256).contains(&n), "Invalid rim vertex count");
    let mut area = [0.; 3];
    let mut perimeter = 0.;
    for (i, &a) in points.iter().enumerate() {
        check::coord(a)?;
        let b = points[(i + 1) % n];
        let length = distance(a, b);
        ensure!(length > EPS, "Collapsed rim segment");
        perimeter += length;
        area = add(area, cross(sub(a, points[0]), sub(b, points[0])));
    }
    limit(perimeter, max)?;
    ensure!(norm(area) > EPS * perimeter, "Degenerate rim area");
    let normal = unit(area)?;
    let mut projected = Vec::with_capacity(n);
    for &point in points {
        let offset = sub(point, points[0]);
        let depth = dot(offset, normal);
        ensure!(depth.abs() <= EPS, "Rim is not planar");
        projected.push(sub(offset, mul(normal, depth)));
    }

    // Separating axes in the rim plane. The longitudinal check also permits
    // disjoint collinear segments, while rejecting overlap and point contact.
    let separated = |a, b, p, q| {
        let d = sub(b, a);
        let along = [dot(d, sub(p, a)), dot(d, sub(q, a))];
        let side = cross(normal, d);
        let across = [dot(side, sub(p, a)), dot(side, sub(q, a))];
        let tol = EPS * norm(d);
        along.iter().all(|&t| t < -tol)
            || along.iter().all(|&t| t > dot(d, d) + tol)
            || across.iter().all(|&t| t < -tol)
            || across.iter().all(|&t| t > tol)
    };
    for (i, &a) in projected.iter().enumerate() {
        let b = projected[(i + 1) % n];
        let c = projected[(i + 2) % n];
        let (u, v) = (sub(a, b), sub(c, b));
        ensure!(norm(u) > EPS, "Rim segment collapses in projection");
        ensure!(
            dot(u, v) <= 0. || dot(normal, cross(u, v)).abs() > EPS * norm(u).max(norm(v)),
            "Rim doubles back"
        );
        for j in i + 2..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let (p, q) = (projected[j], projected[(j + 1) % n]);
            ensure!(
                separated(a, b, p, q) || separated(p, q, a, b),
                "Rim edges intersect or touch"
            );
        }
    }
    Ok(
        json!({"kind":"polygon", "edge_count":n, "perimeter_mm":perimeter,
        "area_mm2":norm(area) / 2., "points_mm":points, "normal":normal}),
    )
}

pub(super) struct Opening {
    pub report: Value,
    pub edges: Vec<Obj>,
}

pub(super) fn openings(body: &Obj, max: f64) -> Result<Vec<Opening>> {
    let all = loops(body, max)?;
    separate::check(&all)?;
    Ok(all)
}

// Reading the free edges does not choose whether to fill or preserve a loop.
// The caller must require independent rims or classify all regions first.
pub(super) fn loops(body: &Obj, max: f64) -> Result<Vec<Opening>> {
    ensure!(
        !body.flag("IsSolid")? && !single(body, "FaceShells")?.flag("IsClosed")?,
        "Use one connected open sheet"
    );
    let all = body.obj("Edges")?;
    let count = all.int("Count")?;
    ensure!((1..=20000).contains(&count), "Invalid sheet edge count");
    let mut edges = Vec::new();
    let mut ends = Vec::new();
    let mut vertices = HashMap::new();
    let mut openings = Vec::new();
    for i in 1..=count {
        let edge = all.item(i)?;
        match edge.obj("EdgeUses")?.int("Count")? {
            2 => continue,
            1 => ensure!(edge.obj("Faces")?.int("Count")? == 1, "Ambiguous rim edge"),
            _ => bail!("Non-manifold sheet edge"),
        }
        ensure!(
            edges.len() + openings.len() < 2048,
            "Use at most 2048 free edges"
        );
        let kind = edge.int("GeometryType")?;
        if kind == 5124 {
            let g = edge.obj("Geometry")?;
            let eval = edge.obj("Evaluator")?;
            let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
            let report = circle(
                xyz(&g.obj("Center")?)?,
                g.number("Radius")? * 10.,
                inspect::vector(&g.obj("Normal")?)?,
                eval.length_mm(lo, hi)?,
                max,
            )?;
            openings.push(Opening {
                report,
                edges: vec![edge],
            });
            continue;
        }
        ensure!(
            matches!(kind, 5123 | 5125),
            "Expected planar lines, circular arcs or full circles"
        );
        let mut ids = [0; 2];
        for (id, name) in ids.iter_mut().zip(["StartVertex", "StopVertex"]) {
            let vertex = edge.obj(name)?;
            *id = vertex.int("TransientKey")?;
            let point = xyz(&vertex.obj("Point")?)?;
            if let Some(other) = vertices.insert(*id, point) {
                ensure!(distance(other, point) <= EPS, "Inconsistent rim vertex");
            }
        }
        ends.push(ids);
        edges.push((kind, edge));
    }
    let paths = cycles(&ends)?;
    ensure!(
        (1..=32).contains(&(paths.len() + openings.len())),
        "Expected 1 to 32 openings"
    );
    for path in paths {
        let ordered = path
            .iter()
            .map(|&(i, side)| (edges[i].1.clone(), side == 0))
            .collect::<Vec<_>>();
        let report = if path.iter().any(|&(i, _)| edges[i].0 == 5125) {
            curved::outline(&ordered, max)?
        } else {
            let points = path
                .iter()
                .map(|&(i, side)| vertices[&ends[i][side]])
                .collect::<Vec<_>>();
            polygon(&points, max)?
        };
        openings.push(Opening {
            report,
            edges: ordered.into_iter().map(|(edge, _)| edge).collect(),
        });
    }
    Ok(openings)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_or_more_disjoint_cycles() -> Result<()> {
        let ends = [[1, 2], [4, 3], [3, 2], [4, 1]];
        assert_eq!(cycles(&ends)?, [[(0, 0), (2, 1), (1, 1), (3, 0)]]);
        let two = cycles(&[[1, 2], [4, 5], [2, 3], [5, 4], [3, 1]])?;
        assert_eq!(two[0], [(0, 0), (2, 0), (4, 0)]);
        assert_eq!(two[1], [(1, 0), (3, 0)]);
        assert!(cycles(&[[1, 2], [2, 3], [3, 4]]).is_err());
        assert!(cycles(&[[1, 2], [2, 3], [3, 1], [1, 4], [4, 5], [5, 1]]).is_err());
        assert!(cycles(&[[1, 1]]).is_err());
        Ok(())
    }

    #[test]
    fn planar_and_circular_dimensions() -> Result<()> {
        let mut p = [[7., 1., 2.], [7., 4., 2.], [7., 4., 6.], [7., 1., 6.]];
        let r = polygon(&p, 14.)?;
        assert_eq!(r["area_mm2"], 12.);
        assert_eq!(r["perimeter_mm"], 14.);
        assert_eq!(r["normal"], json!([1., 0., 0.]));
        assert!(polygon(&p, 13.99).is_err());
        p[2][0] += 0.001;
        assert!(polygon(&p, 15.).is_err());
        let disc = |r, length, max| circle([0.; 3], r, [0., 0., 1.], length, max);
        assert_eq!(disc(2., TAU * 2., 13.)?["area_mm2"], PI * 4.);
        assert!(disc(2., TAU, 13.).is_err());
        assert!(disc(2., TAU * 2., 12.).is_err());
        assert!(disc(0., 0., 1.).is_err());
        Ok(())
    }

    #[test]
    fn concave_is_allowed_but_crossings_touches_and_reversals_fail() {
        let test = |p: &[P2]| {
            polygon(
                &p.iter().map(|&[x, y]| [x, y, 0.]).collect::<Vec<_>>(),
                100.,
            )
        };
        assert!(test(&[[0., 0.], [4., 0.], [4., 4.], [2., 1.], [0., 4.]]).is_ok());
        assert!(test(&[[0., 0.], [4., 4.], [0., 3.], [4., 0.], [5., 3.]]).is_err());
        assert!(test(&[[0., 0.], [4., 0.], [4., 4.], [2., 0.], [0., 4.]]).is_err());
        assert!(test(&[[0., 0.], [4., 0.], [2., 0.], [4., 4.], [0., 4.]]).is_err());
        assert!(test(&[[0., 0.], [4., 0.], [2., 0.]]).is_err());
    }
}
