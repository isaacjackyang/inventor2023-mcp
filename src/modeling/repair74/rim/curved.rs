//! Trimmed planar arcs. Use the evaluator's span and midpoint to distinguish a
//! major arc from the complementary arc with the same end vertices.
use super::*;

#[derive(Clone, Copy)]
pub(in crate::modeling::repair74) struct Arc {
    pub(in crate::modeling::repair74) c: P3,
    pub(in crate::modeling::repair74) r: f64,
    // Unit axis in the direction of travel; sweep is positive about this axis.
    pub(in crate::modeling::repair74) n: P3,
    pub(in crate::modeling::repair74) sweep: f64,
}
#[derive(Clone, Copy)]
pub(in crate::modeling::repair74) struct Leg {
    pub(in crate::modeling::repair74) a: P3,
    pub(in crate::modeling::repair74) b: P3,
    pub(in crate::modeling::repair74) mid: P3,
    pub(in crate::modeling::repair74) arc: Option<Arc>,
}

impl Leg {
    pub(in crate::modeling::repair74) fn read(edge: &Obj, forward: bool) -> Result<Self> {
        let vertex = |name| xyz(&edge.obj(name)?.obj("Point")?);
        let (mut a, mut b) = (vertex("StartVertex")?, vertex("StopVertex")?);
        if !forward {
            std::mem::swap(&mut a, &mut b);
        }
        let kind = edge.int("GeometryType")?;
        if matches!(kind, 5122 | 5123) {
            return Ok(Self {
                a,
                b,
                mid: mul(add(a, b), 0.5),
                arc: None,
            });
        }
        ensure!(
            kind == 5125,
            "Expected a circular arc or a straight segment"
        );
        let g = edge.obj("Geometry")?;
        let c = xyz(&g.obj("Center")?)?;
        let r = g.number("Radius")? * 10.;
        let axis = unit(inspect::vector(&g.obj("Normal")?)?)?;
        let ev = edge.obj("Evaluator")?;
        let [lo, hi] = ev.out_numbers::<2>("GetParamExtents")?;
        let mid = ev.curve_value((lo + hi) * 0.5, false)?;
        let sweep = ev.length_mm(lo, hi)? / r;
        // For any span in (0, 2pi), the chord points along the tangent at
        // the midpoint, independently of the edge's parameter orientation.
        let along = dot(cross(axis, sub(mid, c)), sub(b, a));
        let n = if along < 0. { mul(axis, -1.) } else { axis };
        let leg = Self {
            a,
            b,
            mid,
            arc: Some(Arc { c, r, n, sweep }),
        };
        leg.validate()?;
        Ok(leg)
    }

    pub(in crate::modeling::repair74) fn validate(self) -> Result<()> {
        for p in [self.a, self.mid, self.b] {
            check::coord(p)?;
        }
        ensure!(distance(self.a, self.b) > EPS, "Collapsed rim chord");
        if let Some(Arc { c, r, n, sweep }) = self.arc {
            check::coord(c)?;
            ensure!(
                r.is_finite() && r > EPS && sweep > 0. && sweep < TAU,
                "Invalid trimmed circle"
            );
            let u = sub(self.a, c);
            ensure!(
                dot(u, n).abs() <= EPS && (norm(u) - r).abs() <= EPS,
                "Arc start is off its circle"
            );
            let v = cross(n, u);
            for (t, p) in [(0.5 * sweep, self.mid), (sweep, self.b)] {
                let expected = add(c, add(mul(u, t.cos()), mul(v, t.sin())));
                ensure!(
                    distance(expected, p) <= EPS,
                    "Native arc extent does not match its trim"
                );
            }
        }
        Ok(())
    }

    fn tangent(self, p: P3) -> Result<P3> {
        unit(match self.arc {
            None => sub(self.b, self.a),
            Some(arc) => cross(arc.n, sub(p, arc.c)),
        })
    }

    // Test a point on the plane against the *finite* curve, including
    // endpoint contacts and contact within the native join tolerance.
    fn contains(self, p: P3) -> bool {
        if distance(p, self.a) <= EPS || distance(p, self.b) <= EPS {
            return true;
        }
        if let Some(Arc { c, r, n, sweep }) = self.arc {
            let (u, v) = (sub(self.a, c), sub(p, c));
            let t = dot(cross(u, v), n).atan2(dot(u, v)).rem_euclid(TAU);
            (norm(v) - r).abs() <= EPS && t <= sweep
        } else {
            let v = sub(self.b, self.a);
            let t = dot(sub(p, self.a), v) / dot(v, v);
            (0.0..=1.).contains(&t) && distance(p, add(self.a, mul(v, t))) <= EPS
        }
    }

    fn record(self, n: P3) -> Value {
        let (a, b, m) = (self.a, self.b, self.mid);
        if let Some(arc) = self.arc {
            json!({"kind":"arc","start_mm":a,"end_mm":b,"mid_mm":m,"center_mm":arc.c,
                "radius_mm":arc.r,"sweep_rad":arc.sweep.copysign(dot(n,arc.n))})
        } else {
            json!({"kind":"line","start_mm":a,"end_mm":b,"mid_mm":m})
        }
    }
}

// A closest pair lies at a finite end, at an intersection, or on a
// common normal of the two supports. Test each case, excluding only the
// intended adjacent vertices. Coincident trims are checked by their ends
// and midpoints, so splitting a circle into two arcs is valid.
fn conflict(a: Leg, b: Leg, n: P3, joins: &[P3]) -> bool {
    let hit = |p| !joins.iter().any(|&j| distance(p, j) <= EPS) && a.contains(p) && b.contains(p);
    if [a.a, a.b, a.mid, b.a, b.b, b.mid].into_iter().any(hit) {
        return true;
    }
    let roots = |base: P3, axis: P3, r: f64, off: f64| {
        if off > r + EPS {
            return false;
        }
        let half = ((r - off) * (r + off)).max(0.).sqrt();
        hit(add(base, mul(axis, half))) || hit(sub(base, mul(axis, half)))
    };
    match (a.arc, b.arc) {
        (None, None) => {
            let (u, v) = (sub(a.b, a.a), sub(b.b, b.a));
            let det = dot(n, cross(u, v));
            if det == 0. {
                return false;
            }
            let t = dot(n, cross(sub(b.a, a.a), v)) / det;
            (0.0..=1.).contains(&t) && hit(add(a.a, mul(u, t)))
        }
        (Some(arc), None) | (None, Some(arc)) => {
            let line = if a.arc.is_none() { a } else { b };
            let dir = mul(sub(line.b, line.a), 1. / distance(line.a, line.b));
            let foot = add(line.a, mul(dir, dot(dir, sub(arc.c, line.a))));
            roots(foot, dir, arc.r, distance(arc.c, foot))
        }
        (Some(p), Some(q)) => {
            let d = distance(p.c, q.c);
            if d <= EPS {
                // Concentric arcs overlap only if one of the endpoint tests
                // above succeeds. Avoid unstable near-coincident supports.
                return d > 1e-10 && (p.r - q.r).abs() <= d + EPS;
            }
            let u = mul(sub(q.c, p.c), 1. / d);
            if hit(add(p.c, mul(u, p.r))) || hit(sub(p.c, mul(u, p.r))) {
                return true;
            }
            if d > p.r + q.r || d < (p.r - q.r).abs() {
                return false;
            }
            let offset = (d + (p.r - q.r) * (p.r + q.r) / d) * 0.5;
            roots(add(p.c, mul(u, offset)), cross(n, u), p.r, offset.abs())
        }
    }
}

fn report(legs: &[Leg], max: f64) -> Result<Value> {
    let count = legs.len();
    ensure!((2..=256).contains(&count), "Use 2..256 rim segments");
    let axis = legs
        .iter()
        .find_map(|s| s.arc)
        .context("Expected at least one arc")?
        .n;
    let origin = legs[0].a;
    let depth = |p| dot(sub(p, origin), axis).abs();
    let (mut twice, mut perimeter) = (0., 0.);
    for (i, &leg) in legs.iter().enumerate() {
        leg.validate()?;
        let next = legs[(i + 1) % count];
        ensure!(distance(leg.b, next.a) <= EPS, "Disconnected rim");
        ensure!(
            dot(leg.tangent(leg.b)?, next.tangent(next.a)?) > -1. + 1e-10,
            "Rim doubles back"
        );
        ensure!(
            [leg.a, leg.b, leg.mid].into_iter().all(|p| depth(p) <= EPS),
            "Rim is not planar"
        );
        // Polygon integral plus the signed circular segment, including
        // negative contributions from re-entrant arcs.
        twice += dot(axis, cross(sub(leg.a, origin), sub(leg.b, origin)));
        if let Some(arc) = leg.arc {
            ensure!(
                depth(arc.c) + arc.r * norm(cross(axis, arc.n)) <= EPS,
                "Arc leaves the opening plane"
            );
            perimeter += arc.r * arc.sweep;
            twice += arc.r * arc.r * (arc.sweep - arc.sweep.sin()) * dot(axis, arc.n);
        } else {
            perimeter += distance(leg.a, leg.b);
        }
    }
    limit(perimeter, max)?;
    ensure!(
        twice.is_finite() && twice.abs() > EPS * perimeter,
        "Degenerate opening area"
    );
    // Check intersections in the opening plane. Opposite tolerance-size
    // departures along the normal must not hide a crossing.
    let project = |p| sub(p, mul(axis, dot(sub(p, origin), axis)));
    let mut plane = legs.to_vec();
    for leg in &mut plane {
        leg.a = project(leg.a);
        leg.b = project(leg.b);
        leg.mid = project(leg.mid);
        ensure!(distance(leg.a, leg.b) > EPS, "Rim collapses in projection");
        if let Some(arc) = &mut leg.arc {
            arc.c = project(arc.c);
            arc.n = mul(axis, dot(axis, arc.n).signum());
        }
    }
    for (i, &leg) in plane.iter().enumerate() {
        for (j, &other) in plane.iter().enumerate().skip(i + 1) {
            let ends = [leg.a, leg.b];
            let joins = if count == 2 {
                &ends[..]
            } else if j == i + 1 {
                &ends[1..]
            } else if i == 0 && j == count - 1 {
                &ends[..1]
            } else {
                &[]
            };
            ensure!(
                !conflict(leg, other, axis, joins),
                "Rim edges intersect or touch"
            );
        }
    }
    let normal = mul(axis, twice.signum());
    let points: Vec<_> = legs.iter().map(|s| s.a).collect();
    let segments: Vec<_> = legs.iter().map(|s| s.record(normal)).collect();
    Ok(
        json!({"kind":"arc_chain","edge_count":count,"area_mm2":twice.abs()*0.5,
        "perimeter_mm":perimeter,"normal":normal,"points_mm":points,"segments":segments}),
    )
}

pub(super) fn outline(edges: &[(Obj, bool)], max: f64) -> Result<Value> {
    ensure!((2..=256).contains(&edges.len()), "Use 2..256 rim segments");
    let legs = edges
        .iter()
        .map(|(e, f)| Leg::read(e, *f))
        .collect::<Result<Vec<_>>>()?;
    report(&legs, max)
}

#[derive(Deserialize)]
struct Mark {
    kind: String,
    start_mm: P3,
    end_mm: P3,
    mid_mm: P3,
    center_mm: Option<P3>,
    radius_mm: Option<f64>,
    sweep_rad: Option<f64>,
}

impl Mark {
    fn same(&self, s: Leg) -> bool {
        let ends = |a, b| distance(self.start_mm, a) <= EPS && distance(self.end_mm, b) <= EPS;
        if !(ends(s.a, s.b) || ends(s.b, s.a)) || distance(self.mid_mm, s.mid) > EPS {
            return false;
        }
        match s.arc {
            None => self.kind == "line",
            Some(arc) => {
                self.kind == "arc"
                    && self.center_mm.is_some_and(|c| distance(c, arc.c) <= EPS)
                    && self.radius_mm.is_some_and(|r| (r - arc.r).abs() <= EPS)
                    && self
                        .sweep_rad
                        .is_some_and(|v| (v.abs() - arc.sweep).abs() * arc.r <= EPS)
            }
        }
    }
}

pub(in crate::modeling::repair74) fn matches(face: &Obj, rim: &Value) -> Result<bool> {
    let marks: Vec<Mark> = serde_json::from_value(rim["segments"].clone())?;
    let list = face.obj("Edges")?;
    if marks.len() < 2 || list.int("Count")? as usize != marks.len() {
        return Ok(false);
    }
    let mut seen = vec![false; marks.len()];
    for i in 1..=marks.len() {
        let edge = list.item(i as i32)?;
        if !matches!(edge.int("GeometryType")?, 5122 | 5123 | 5125) {
            return Ok(false);
        }
        let leg = Leg::read(&edge, true)?;
        let mut ids = marks.iter().enumerate().filter(|(_, m)| m.same(leg));
        let Some((id, _)) = ids.next() else {
            return Ok(false);
        };
        if seen[id] || ids.next().is_some() {
            return Ok(false);
        }
        seen[id] = true;
    }
    Ok(true)
}
#[cfg(test)]
mod tests {
    use super::*;
    const Z: P3 = [0., 0., 1.];
    fn p(x: f64, y: f64) -> P3 {
        [x, y, 3.]
    }
    fn line(a: P3, b: P3) -> Leg {
        Leg {
            a,
            b,
            mid: mul(add(a, b), 0.5),
            arc: None,
        }
    }
    fn arc(c: P3, r: f64, start: f64, sweep: f64) -> Leg {
        let at = |t: f64| add(c, [r * t.cos(), r * t.sin(), 0.]);
        Leg {
            a: at(start),
            b: at(start + sweep),
            mid: at(start + sweep * 0.5),
            arc: Some(Arc {
                c,
                r,
                n: mul(Z, sweep.signum()),
                sweep: sweep.abs(),
            }),
        }
    }
    #[test]
    fn stadium_and_reversed_travel() -> Result<()> {
        let mut path = [
            line(p(0., -2.), p(7., -2.)),
            arc(p(7., 0.), 2., -PI / 2., PI),
            line(p(7., 2.), p(0., 2.)),
            arc(p(0., 0.), 2., PI / 2., PI),
        ];
        let row = report(&path, 27.)?;
        assert!((row["area_mm2"].as_f64().unwrap() - (28. + 4. * PI)).abs() < 1e-10);
        assert!((row["perimeter_mm"].as_f64().unwrap() - (14. + 4. * PI)).abs() < 1e-10);
        assert!(report(&path, 26.).is_err());
        let marks: Vec<Mark> = serde_json::from_value(row["segments"].clone())?;
        path.reverse();
        for (leg, mark) in path.iter_mut().zip(marks.iter().rev()) {
            std::mem::swap(&mut leg.a, &mut leg.b);
            if let Some(arc) = &mut leg.arc {
                arc.n = mul(arc.n, -1.);
            }
            assert!(mark.same(*leg));
        }
        let reversed = report(&path, 27.)?;
        assert_eq!(reversed["normal"], json!([0., 0., -1.]));
        assert!((reversed["area_mm2"].as_f64().unwrap() - (28. + 4. * PI)).abs() < 1e-10);
        path[1].a[2] += 1.;
        assert!(report(&path, 27.).is_err());
        Ok(())
    }

    #[test]
    fn major_arc_and_complement() -> Result<()> {
        let c = p(0., 0.);
        let major = arc(c, 2., 0., 1.5 * PI);
        let short = arc(c, 2., 1.5 * PI, 0.5 * PI);
        let segment = report(&[major, line(major.b, major.a)], 13.)?;
        assert!((segment["area_mm2"].as_f64().unwrap() - (3. * PI + 2.)).abs() < 1e-10);
        let circle = report(&[major, short], 13.)?;
        assert!((circle["area_mm2"].as_f64().unwrap() - 4. * PI).abs() < 1e-10);
        let marks: Vec<Mark> = serde_json::from_value(circle["segments"].clone())?;
        assert!(!marks[0].same(short));
        let mut wrong = major;
        wrong.mid = short.mid;
        assert!(wrong.validate().is_err());
        assert!(report(&[major, arc(c, 2., 1.5 * PI, -1.5 * PI)], 30.).is_err());
        Ok(())
    }

    #[test]
    fn concave_arc_subtracts_material() -> Result<()> {
        let path = [
            line(p(0., 0.), p(8., 0.)),
            line(p(8., 0.), p(8., 5.)),
            line(p(8., 5.), p(6., 5.)),
            arc(p(4., 5.), 2., 0., -PI),
            line(p(2., 5.), p(0., 5.)),
            line(p(0., 5.), p(0., 0.)),
        ];
        let row = report(&path, 30.)?;
        assert!((row["area_mm2"].as_f64().unwrap() - (40. - 2. * PI)).abs() < 1e-10);
        assert_eq!(row["segments"][3]["sweep_rad"], -PI);
        Ok(())
    }

    #[test]
    fn reject_crossing_and_grazing_trims() {
        let top = arc(p(0., 0.), 2., 0., PI);
        for y in [1., 2., 2. + EPS * 0.5] {
            assert!(conflict(top, line(p(-5., y), p(3., y)), Z, &[]));
        }
        assert!(!conflict(top, line(p(-5., -1.), p(3., -1.)), Z, &[]));
        assert!(conflict(top, arc(p(1., 0.), 2., 0., PI), Z, &[]));
        assert!(conflict(top, arc(p(1., 0.), 1., 0., PI), Z, &[]));
        assert!(!conflict(top, arc(p(1., 0.), 2., 0., -PI), Z, &[]));
        let x = line(p(-4., 0.), p(4., 0.));
        assert!(conflict(x, line(p(-3., 0.), p(6., 0.)), Z, &[]));
        assert!(conflict(x, line(p(-2., -1.), p(-2., 3.)), Z, &[]));
    }
}
