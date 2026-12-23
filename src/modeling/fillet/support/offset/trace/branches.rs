//! Simultaneous offset tangencies seeded throughout a B-spline face.
//! For each UV on the first carrier, C = S(UV) + d N(UV). A root must
//! satisfy both the normal-section plane and the second carrier offset.
//! Recheck each converged pair against both trims before offering a branch.
use super::*;
use surface::Foot;

const SCOPE: &str = "In-trim normal-section tangencies. Candidate IDs are local to a station. Tracks the \
    closest center translated by edge point displacement. Stops on ambiguous or reversed \
    orientation or excessive center or contact movement. Additional roots, collisions or \
    changes between samples may be missed. Does not create a fillet.";

request!(BranchStation {
    /// Native edge parameter normalized to 0..1.
    fraction: f64,
    radius_mm: f64
});
request!(FilletBranches{
    source:Source,body:i32,edge:i32,
    /// Ordered trace, changing either edge station, radius, or both.
    stations:Vec<BranchStation>,
    /// Optional first center in part coordinates. Required when multiple candidates exist.
    near_mm:Option<P3>,
    /// Maximum center deviation from the seed or translated preceding center.
    /// The same limit applies to movement of both translated contact points.
    max_jump_mm:f64,
    /// Square grid of UV seeds per station, 3..13. Default 7.
    grid:Option<usize>,
    /// One-based incident face ID to seed. Defaults to the first usable B-spline.
    spline_face:Option<i32>
});

#[derive(Clone, Copy)]
struct Domain {
    lo: P2,
    span: P2,
}
impl Domain {
    fn read(raw: &Obj) -> Result<Self> {
        let rect = raw.obj("ParamRangeRect")?;
        let read = |s: &str| -> Result<P2> {
            let p = rect.obj(s)?;
            Ok([p.number("X")?, p.number("Y")?])
        };
        let lo = read("MinPoint")?;
        let hi = read("MaxPoint")?;
        let span = std::array::from_fn(|i| hi[i] - lo[i]);
        ensure!(
            span.iter().all(|v| v.is_finite() && *v > 0.),
            "Degenerate B-spline domain"
        );
        Ok(Self { lo, span })
    }
    fn at(self, uv: P2) -> P2 {
        std::array::from_fn(|i| self.lo[i] + uv[i] * self.span[i])
    }
    fn normalized(self, uv: P2) -> P2 {
        std::array::from_fn(|i| (uv[i] - self.lo[i]) / self.span[i])
    }
}

// Bounded, damped Newton steps. Never evaluate outside the advertised domain.
fn root(seed: P2, mut f: impl FnMut(P2) -> Result<P2>) -> Result<P2> {
    ensure!(seed.iter().all(|v| v.is_finite()), "Invalid UV seed");
    let mut x = seed.map(|x| x.clamp(0., 1.));
    let square = |[u, v]: P2| u * u + v * v;
    let mut r = f(x)?;
    for _ in 0..20 {
        let old = square(r);
        if old < 1e-16 {
            return Ok(x);
        }
        let mut j = [[0.; 2]; 2];
        for axis in 0..2 {
            let h = if x[axis] < 0.5 { 1e-6 } else { -1e-6 };
            let mut y = x;
            y[axis] += h;
            let q = f(y)?;
            j[axis] = [(q[0] - r[0]) / h, (q[1] - r[1]) / h]
        }
        let [[a, b], [c, d]] = j;
        let det = a * d - c * b;
        ensure!(
            det.abs() > 1e-12 * a.hypot(b) * c.hypot(d),
            "Singular contact"
        );
        let step = [(c * r[1] - d * r[0]) / det, (b * r[0] - a * r[1]) / det];
        let mut t = 1f64.min(0.35 / step[0].abs().max(step[1].abs()));
        let mut moved = false;
        for _ in 0..8 {
            let y = [
                (x[0] + step[0] * t).clamp(0., 1.),
                (x[1] + step[1] * t).clamp(0., 1.),
            ];
            if x != y
                && let Ok(next) = f(y)
                && square(next) < old
            {
                r = next;
                x = y;
                moved = true;
                break;
            }
            t *= 0.5;
        }
        ensure!(moved, "Contact outside parameter range");
    }
    bail!("No stationary solution from this seed")
}

struct Search<'a, 'b> {
    path: &'a Edge<'b>,
    side: usize,
    raw: &'a Obj,
    domain: Domain,
    orientation: f64,
}
impl<'a, 'b> Search<'a, 'b> {
    fn new(path: &'a Edge<'b>, side: usize) -> Result<Self> {
        let spline = &path.sides[side];
        let raw = spline
            .raw_spline()
            .context("B-spline carrier unavailable")?;
        let domain = Domain::read(raw)?;
        let st = path.station(0.5)?;
        let data = raw.probe_surface(mul(st.p, 0.1))?;
        let [p, u, v] = raw.surface_jet(data.uv)?;
        let align = dot(unit(cross(u, v))?, st.normals[side]);
        ensure!(
            distance(p, st.p) < 1e-5 && align.abs() > 1. - 1e-5,
            "Cannot orient spline carrier"
        );
        Ok(Self {
            path,
            side,
            raw,
            domain,
            orientation: align.signum(),
        })
    }
    fn evaluate(&self, q: P2, d: f64) -> Result<(P3, [Foot; 2], P2)> {
        ensure!(
            Instant::now() < self.path.deadline,
            "B-spline search deadline reached"
        );
        let uv = self.domain.at(q);
        let [point, u, v] = self.raw.surface_jet(uv)?;
        let normal = mul(unit(cross(u, v))?, self.orientation);
        let center = add(point, mul(normal, d));
        let first = Foot {
            point,
            normal,
            carrier: Some((uv, 0.)),
        };
        let other = self.path.sides[1 - self.side].project(center)?;
        let feet = if self.side == 0 {
            [first, other]
        } else {
            [other, first]
        };
        Ok((center, feet, uv))
    }
    fn candidate(&self, st: Station, d: f64, seed: P2) -> Result<Contact> {
        let uv = root(seed, |x| {
            let (c, feet, _) = self.evaluate(x, d)?;
            let f = feet[1 - self.side];
            Ok([dot(st.t, sub(c, st.p)), dot(f.normal, sub(c, f.point)) - d])
        })?;
        let (center, feet, _) = self.evaluate(uv, d)?;
        let mut error = dot(st.t, sub(center, st.p)).abs();
        for f in feet {
            error = error.max(norm(sub(sub(center, f.point), mul(f.normal, d))));
        }
        ensure!(error < TOL, "Large tangency residual");
        let mut trim = [0.; 2];
        for (i, foot) in feet.iter().enumerate() {
            let face = &self.path.sides[i];
            trim[i] = face.error(foot.point)?;
            ensure!(
                trim[i] < TOL && dot(face.on_edge(foot.point)?, foot.normal) > 1. - 1e-5,
                "Trim or orientation mismatch"
            );
        }
        Ok(Contact {
            center,
            feet,
            error,
            trim,
            edge_seeded: false,
        })
    }
    fn candidates(
        &self,
        st: Station,
        d: f64,
        grid: usize,
        last: Option<Contact>,
    ) -> Result<(Vec<Contact>, usize, usize)> {
        let mut seeds = Vec::new();
        if let Some(q) = last
            && let Some((uv, _)) = q.feet[self.side].carrier
        {
            seeds.push(self.domain.normalized(uv));
        }
        if let Ok(initial) = st.solve(d, &self.path.sides, self.path.deadline)
            && let Some((uv, _)) = initial.feet[self.side].carrier
        {
            seeds.push(self.domain.normalized(uv));
        }
        for i in 0..grid {
            for j in 0..grid {
                seeds.push([
                    (i as f64 + 0.5) / grid as f64,
                    (j as f64 + 0.5) / grid as f64,
                ])
            }
        }
        let mut failed = 0;
        let mut found = vec![];
        for &seed in &seeds {
            if let Ok(q) = self.candidate(st, d, seed) {
                if found.iter().all(|prev: &Contact| distinct(*prev, q)) {
                    ensure!(found.len() < 64, "More than 64 distinct roots");
                    found.push(q)
                }
            } else {
                failed += 1
            }
            ensure!(
                Instant::now() < self.path.deadline,
                "B-spline search deadline reached"
            );
        }
        found.sort_by(|a, b| distance(a.center, st.p).total_cmp(&distance(b.center, st.p)));
        Ok((found, seeds.len(), failed))
    }
}
fn distinct(a: Contact, b: Contact) -> bool {
    distance(a.center, b.center) > 5. * TOL
        || a.feet
            .iter()
            .zip(b.feet)
            .any(|(p, q)| distance(p.point, q.point) > 5. * TOL)
}
fn select_root(scores: &[f64], seeded: bool, limit: f64) -> Result<usize> {
    ensure!(!scores.is_empty(), "No in-trim solution at this station");
    ensure!(
        seeded || scores.len() == 1,
        "Multiple contacts require an explicit near_mm center"
    );
    let mut order = (0..scores.len()).collect::<Vec<_>>();
    order.sort_by(|&i, &j| scores[i].total_cmp(&scores[j]));
    let best = order[0];
    ensure!(
        !seeded || scores[best] <= limit,
        "Best center exceeds max_jump_mm"
    );
    ensure!(
        order.len() < 2 || scores[order[1]] - scores[best] > 5. * TOL,
        "Indistinguishable continuation scores"
    );
    Ok(best)
}
pub fn fillet_branches(p: FilletBranches) -> Result<Value> {
    check::index(p.body)?;
    check::index(p.edge)?;
    let grid = p.grid.unwrap_or(7);
    ensure!(
        (3..=13).contains(&grid)
            && (1..=24).contains(&p.stations.len())
            && grid * grid * p.stations.len() <= 640,
        "Use 1..24 stations, grid 3..13, up to 640 initial seeds in total"
    );
    positive(p.max_jump_mm)?;
    if let Some(q) = p.near_mm {
        check::coord(q)?;
    }
    for s in &p.stations {
        positive(s.radius_mm)?;
        ensure!(
            (0.0..=1.).contains(&s.fraction),
            "Use native fractions 0..1"
        );
    }
    p.source.read(|app, _, c| {
        let b = c.obj("SurfaceBodies")?.item(p.body)?;
        ensure!(b.flag("IsSolid")?, "Select a solid");
        let mut profiles = Profiles::new(app, &b)?;
        profiles.deadline = Instant::now() + std::time::Duration::from_secs(60);
        let edge = b.obj("Edges")?.item(p.edge)?;
        let faces = edge.obj("Faces")?;
        ensure!(faces.int("Count")? == 2, "Two adjacent faces required");
        let ids = select::translate(&faces, &profiles.face_map)?;
        let incident = [faces.item(1)?, faces.item(2)?];
        let path = envelope::build_path(&profiles, &edge, &incident)?;
        let sign = envelope::material(&path)?;
        let i = (0..2)
            .find(|&i| path.sides[i].is_spline() && p.spline_face.is_none_or(|f| f == ids[i]))
            .context("Choose a B-spline support incident to the selected edge")?;
        let search = Search::new(&path, i)?;
        let mut track = None::<(P3, Contact, f64)>;
        let mut results = vec![];
        let mut stopped = None;
        for s in &p.stations {
            let st = path.station(s.fraction)?;
            let d = sign * s.radius_mm;
            let (found, seeds, failed) = search.candidates(st, d, grid, track.map(|t| t.1))?;
            let expected = track
                .map(|(q, r, _)| add(r.center, sub(st.p, q)))
                .or(p.near_mm);
            let scores = found
                .iter()
                .map(|q| expected.map_or(0., |at| distance(at, q.center)))
                .collect::<Vec<_>>();
            let senses = found
                .iter()
                .map(|q| dot(q.feet[0].normal, cross(q.feet[1].normal, st.t)))
                .collect::<Vec<_>>();
            let shifts = found
                .iter()
                .map(|q| {
                    track.map(|(point, last, _)| {
                        [0, 1].map(|k| {
                            distance(q.feet[k].point, add(last.feet[k].point, sub(st.p, point)))
                        })
                    })
                })
                .collect::<Vec<_>>();
            let selected = select_root(&scores, expected.is_some(), p.max_jump_mm).and_then(|k| {
                ensure!(
                    senses[k].abs() > 1e-7,
                    "Singular normal-section orientation"
                );
                if let Some((_, _, old)) = track {
                    ensure!(old * senses[k] > 0., "Branch orientation changed");
                }
                if let Some(delta) = shifts[k] {
                    ensure!(
                        delta.iter().all(|&d| d <= p.max_jump_mm),
                        "Contact point exceeds max_jump_mm"
                    );
                }
                Ok(k)
            });
            if let Ok(k) = selected {
                track = Some((st.p, found[k], senses[k]));
            } else {
                stopped = selected.as_ref().err().map(|e| format!("{e:#}"));
            }
            let roots = found
                .iter()
                .enumerate()
                .map(|(j, q)| {
                    json!({"id":j+1,"center_mm":q.center,"feet_mm":q.feet.map(|f|f.point),
                    "support_uv":q.feet.map(|f|f.carrier.map(|a|a.0)),"residual_mm":q.error,
                    "trim_mm":q.trim,"center_delta_mm":expected.map(|_|scores[j]),
                    "contact_delta_mm":shifts[j],"orientation":senses[j]})
                })
                .collect::<Vec<_>>();
            results.push(
                json!({"fraction":s.fraction,"radius_mm":s.radius_mm,"point_mm":st.p,
                "seed_count":seeds,"rejected_seeds":failed,"predicted_center_mm":expected,
                "selected":selected.ok().map(|k|k+1),"roots":roots}),
            );
            if stopped.is_some() {
                break;
            }
        }
        Ok(
            json!({"edge":p.edge,"faces":ids,"spline_face":ids[i],"material_sign":sign,"grid":grid,
            "stations":results,"complete":stopped.is_none(),"stopped":stopped,
            "scope":SCOPE}),
        )
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn three_independent_uv_roots_and_normal_section() -> Result<()> {
        let values = [0.15, 0.5, 0.85];
        for (i, s) in [0.1, 0.47, 0.9].into_iter().enumerate() {
            let q = root([s, 0.3], |[u, v]| {
                Ok([(u - 0.15) * (u - 0.5) * (u - 0.85), u + v - 1.])
            })?;
            assert!((q[0] - values[i]).abs() < 1e-6 && (q[0] + q[1] - 1.).abs() < 1e-8);
        }
        assert!(root([0.5, 0.5], |x| Ok([x[0] - 2., x[1]])).is_err());
        Ok(())
    }
    #[test]
    fn reject_ambiguous_start_lost_and_tied_contacts() {
        assert!(select_root(&[0., 0.], false, 1.).is_err());
        assert!(select_root(&[2., 3.], true, 1.).is_err());
        assert!(select_root(&[0.1, 0.1000001], true, 1.).is_err());
        assert_eq!(select_root(&[0.2, 0.05], true, 1.).unwrap(), 1);
    }
}
