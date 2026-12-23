//! Simple closed XY profiles for drafted supports and mixed vent openings.
use super::*;

const MIN: f64 = 0.01 - 1e-10;
fn delta(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}
fn det(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn prod(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn norm(a: P2) -> f64 {
    a[0].hypot(a[1])
}
fn edges(poly: &[P2]) -> impl Iterator<Item = (P2, P2)> + '_ {
    poly.iter()
        .copied()
        .zip(poly.iter().copied().cycle().skip(1))
}
fn area(poly: &[P2]) -> f64 {
    edges(poly)
        .map(|(a, b)| det(delta(a, poly[0]), delta(b, poly[0])))
        .sum::<f64>()
        * 0.5
}
fn point_edge(p: P2, a: P2, b: P2) -> f64 {
    let e = delta(b, a);
    let q = delta(p, a);
    if prod(e, e) == 0. {
        return norm(q);
    }
    let t = (prod(q, e) / prod(e, e)).clamp(0., 1.);
    norm([q[0] - t * e[0], q[1] - t * e[1]])
}
fn distance(p: P2, ring: &[P2]) -> f64 {
    edges(ring)
        .map(|(a, b)| point_edge(p, a, b))
        .fold(f64::INFINITY, f64::min)
}
fn inside(p: P2, ring: &[P2]) -> bool {
    edges(ring)
        .filter(|&(a, b)| {
            (a[1] > p[1]) != (b[1] > p[1])
                && a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]) > p[0]
        })
        .count()
        % 2
        == 1
}
fn cross_proper(a: P2, b: P2, c: P2, d: P2) -> bool {
    let e = delta(b, a);
    let f = delta(d, c);
    det(e, delta(c, a)) * det(e, delta(d, a)) < 0. && det(f, delta(a, c)) * det(f, delta(b, c)) < 0.
}
fn between(a: &[P2], b: &[P2]) -> f64 {
    if edges(a).any(|(p, q)| edges(b).any(|(r, s)| cross_proper(p, q, r, s))) {
        return 0.;
    }
    a.iter()
        .map(|&p| distance(p, b))
        .chain(b.iter().map(|&p| distance(p, a)))
        .fold(f64::INFINITY, f64::min)
}
fn validate(poly: &[P2]) -> Result<()> {
    ensure!(
        (3..=64).contains(&poly.len()),
        "Provide 3..64 polygon vertices, omitting the repeated closing point"
    );
    ensure!(
        poly.iter().flatten().all(|v| (0.01..=10000.).contains(v)),
        "Profile coordinates must be in 0.01..10000 mm"
    );
    ensure!(
        area(poly) > 0.,
        "Use counterclockwise order and nonzero area"
    );
    for (i, (a, b)) in edges(poly).enumerate() {
        let e = delta(b, a);
        let f = delta(poly[(i + 2) % poly.len()], b);
        ensure!(
            norm(e) >= MIN && det(e, f).abs() > 1e-8 * norm(e) * norm(f),
            "Short, repeated or collinear edge {}",
            i + 1
        );
        for (j, (u, v)) in edges(poly).enumerate() {
            if j == i || (j + 1) % poly.len() == i {
                continue;
            }
            ensure!(
                point_edge(a, u, v) >= MIN && !cross_proper(a, b, u, v),
                "Profile crosses or approaches itself at vertex {}",
                i + 1
            );
        }
    }
    Ok(())
}
fn outline(p: &mut Plan, key: &str, poly: &[P2]) -> Outline {
    Outline::Polygon {
        points: poly
            .iter()
            .enumerate()
            .map(|(i, &v)| p.pair(&format!("{key}V{}", i + 1), v))
            .collect(),
    }
}

// Translate each supporting line inward by d, retaining its sharp intersections.
// Vertex displacement is linear in d as long as no edge is lost.
pub(super) fn shift(poly: &[P2], d: f64) -> Result<Vec<P2>> {
    if d == 0. {
        return Ok(poly.to_vec());
    }
    let unit = |v: P2| [v[0] / norm(v), v[1] / norm(v)];
    let n = poly.len();
    let mut moved = Vec::with_capacity(n);
    for (i, &pt) in poly.iter().enumerate() {
        let e = unit(delta(pt, poly[(i + n - 1) % n]));
        let f = unit(delta(poly[(i + 1) % n], pt));
        let den = 1. + prod(e, f);
        ensure!(den > 1e-12, "Draft has unresolved cusp at vertex {}", i + 1);
        let k = d / den;
        moved.push([pt[0] - k * (e[1] + f[1]), pt[1] + k * (e[0] + f[0])]);
    }
    ensure!(
        moved.iter().flatten().all(|v| v.is_finite()),
        "Invalid offset"
    );
    for ((a, b), (u, v)) in edges(poly).zip(edges(&moved)) {
        let e = delta(b, a);
        ensure!(
            prod(e, delta(v, u)) >= MIN * norm(e),
            "Draft collapses or reverses an edge"
        );
    }
    // Relative to a moving vertex, a nonincident edge sweeps a trapezoid
    // between parallel segments. Test the entire strip, including its ends.
    for (i, (&a, &u)) in poly.iter().zip(&moved).enumerate() {
        for (j, ((b, c), (v, w))) in edges(poly).zip(edges(&moved)).enumerate() {
            if i == j || i == (j + 1) % n {
                continue;
            }
            let strip = [delta(b, a), delta(c, a), delta(w, u), delta(v, u)];
            ensure!(
                distance([0.; 2], &strip) >= MIN && !inside([0.; 2], &strip),
                "Draft causes a non-adjacent edge contact or narrow section at vertex {}",
                i + 1
            );
        }
    }
    Ok(moved)
}
fn tier(poly: &[P2], rise: f64, angle: Option<f64>) -> Result<(Vec<P2>, f64)> {
    validate(poly)?;
    let deg = angle.unwrap_or_default();
    check::taper(deg)?;
    let top = shift(poly, rise * deg.to_radians().tan())?;
    let mid = poly
        .iter()
        .zip(&top)
        .map(|(a, b)| [a[0].midpoint(b[0]), a[1].midpoint(b[1])])
        .collect::<Vec<_>>();
    // Simpson integrates the quadratic cross section exactly.
    let vol = rise * (area(poly) + 4. * area(&mid) + area(&top)) / 6.;
    ensure!(vol > 0. && area(&top) > 0., "Invalid drafted section");
    Ok((top, vol))
}
pub(super) fn support(shape: &PlasticShape, p: &mut Plan) -> Result<()> {
    let PlasticShape::PolygonRest {
        panel,
        foot_mm,
        seat_mm,
        foot_rise_mm,
        seat_rise_mm,
        foot_draft_deg,
        seat_draft_deg,
    } = shape
    else {
        unreachable!()
    };
    let [w, h, t] = p.panel(panel, true);
    let f = p.param("FootRise", *foot_rise_mm);
    let s = p.param("SeatRise", *seat_rise_mm);
    let (ledge, vf) = tier(foot_mm, f.mm, *foot_draft_deg).context("Foot")?;
    let (upper, vs) = tier(seat_mm, s.mm, *seat_draft_deg).context("Seat")?;
    let clearance = between(&ledge, seat_mm);
    ensure!(
        clearance >= MIN && inside(seat_mm[0], &ledge),
        "Seat must lie inside the drafted shoulder with 0.01 mm clearance"
    );
    let mut gap = [f64::INFINITY; 2];
    for &[x, y] in foot_mm.iter().chain(&ledge).chain(seat_mm).chain(&upper) {
        gap[0] = gap[0].min(x).min(w.mm - x);
        gap[1] = gap[1].min(y).min(h.mm - y);
    }
    ensure!(
        gap.iter().all(|&d| d >= MIN),
        "Drafted profile leaves less than 0.01 mm panel margin"
    );
    let shoulder = t.plus(&f);
    let top = shoulder.plus(&s);
    let lower = outline(p, "Foot", foot_mm);
    let higher = outline(p, "Seat", seat_mm);
    p.rest_tier("Foot", &t, &f, lower, *foot_draft_deg);
    p.rest_tier("Seat", &shoulder, &s, higher, *seat_draft_deg);
    p.size_mm[2] = top.mm;
    p.volume_mm3 += vf + vs;
    p.metrics = json!({"seat_z_mm":top.mm,"seat_area_mm2":area(&upper),"panel_margins_mm":gap,"minimum_ledge_mm":clearance,
        "foot_top_vertices_mm":ledge,"seat_top_vertices_mm":upper,"shoulder_z_mm":shoulder.mm,"tier_volumes_mm3":[vf,vs]});
    Ok(())
}

fn clearance(a: &Vent, b: &Vent) -> f64 {
    match (a, b) {
        (Vent::Polygon { points_mm: p }, Vent::Polygon { points_mm: q }) => {
            if inside(p[0], q) || inside(q[0], p) {
                0.
            } else {
                between(p, q)
            }
        }
        (
            Vent::Circle {
                center_mm: c,
                diameter_mm: d,
            },
            Vent::Polygon { points_mm: p },
        )
        | (
            Vent::Polygon { points_mm: p },
            Vent::Circle {
                center_mm: c,
                diameter_mm: d,
            },
        ) => {
            if inside(*c, p) {
                0.
            } else {
                distance(*c, p) - 0.5 * d
            }
        }
        (
            Vent::Circle {
                center_mm: c,
                diameter_mm: d,
            },
            Vent::Circle {
                center_mm: e,
                diameter_mm: f,
            },
        ) => norm(delta(*c, *e)) - 0.5 * (d + f),
    }
}
pub(super) fn grill(shape: &PlasticShape, p: &mut Plan) -> Result<()> {
    use std::f64::consts::PI;
    let PlasticShape::ProfileGrill {
        panel,
        corner_radius_mm,
        openings,
    } = shape
    else {
        unreachable!()
    };
    ensure!((1..=64).contains(&openings.len()), "Specify 1..64 openings");
    let [w, h, t] = p.panel(panel, true);
    let r = corner_radius_mm.unwrap_or(0.);
    if corner_radius_mm.is_some() {
        ensure!(
            r >= 0.01 && w.mm.min(h.mm) - 2. * r >= MIN,
            "Rounded grille needs 0.01 mm of straight wall"
        );
        let radius = p.param("FrameRadius", r);
        p.pads[0].outlines[0] = Outline::round_frame(&w, &h, &D::zero(), &radius);
    }
    let base = w.mm * h.mm - (4. - PI) * r * r;
    // A rounded rectangle is convex. Enforcing the inset for each vertex
    // encloses every segment, including the edges of concave windows.
    let border = |[x, y]: P2| {
        let dx = (x - w.mm / 2.).abs() - w.mm / 2. + r;
        let dy = (y - h.mm / 2.).abs() - h.mm / 2. + r;
        r - dx.max(0.).hypot(dy.max(0.)) - dx.max(dy).min(0.)
    };
    let mut holes = vec![];
    let mut areas = vec![];
    let mut edge_gap = f64::INFINITY;
    let mut web = f64::INFINITY;
    let mut count = 0;
    for (i, v) in openings.iter().enumerate() {
        let tag = format!("Window{}", i + 1);
        match v {
            Vent::Polygon { points_mm: pts } => {
                validate(pts).with_context(|| tag.clone())?;
                count += pts.len();
                for &xy in pts {
                    edge_gap = edge_gap.min(border(xy));
                }
                areas.push(area(pts));
                holes.push(outline(p, &tag, pts));
            }
            Vent::Circle {
                center_mm,
                diameter_mm,
            } => {
                ensure!(*diameter_mm >= 0.01, "Positive hole diameter required");
                let rad = *diameter_mm * 0.5;
                count += 1;
                edge_gap = edge_gap.min(border(*center_mm) - rad);
                areas.push(PI * rad * rad);
                holes.push(Outline::Circle {
                    center: p.pair(&format!("{tag}Center"), *center_mm),
                    diameter: p.param(&format!("{tag}Diameter"), *diameter_mm),
                });
            }
        }
        ensure!(count <= 512, "Use at most 512 sketch entities for openings");
        ensure!(
            edge_gap >= MIN,
            "{tag} leaves less than 0.01 mm to the frame"
        );
        for (j, other) in openings[..i].iter().enumerate() {
            web = web.min(clearance(v, other));
            ensure!(
                web >= MIN,
                "{tag} overlaps or approaches Window{} within 0.01 mm",
                j + 1
            );
        }
    }
    p.pad("Windows", &t.times(2), true, holes);
    let open = areas.iter().sum::<f64>();
    p.volume_mm3 = (base - open) * t.mm;
    p.metrics = json!({"opening_areas_mm2":areas,"open_area_mm2":open,"open_fraction":open/base,
        "gross_area_mm2":base,"minimum_border_mm":edge_gap,"minimum_web_mm":web.is_finite().then_some(web)});
    Ok(())
}
