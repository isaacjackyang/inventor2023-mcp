//! Through-hole across exterior and interior steps. A generator parallel
//! to the drill joins the interrupted rims on each side of the shaft.
//! Verify the surviving arcs, sectors and two to four generators per step.
use super::*;

struct Land {
    centers: [P3; 2],
    radius: f64,
    inward: bool,
    edges: Vec<Edge>,
}

struct Fragment {
    center: P3,
    radius: f64,
    inward: bool,
    edges: Vec<Edge>,
}

impl Fragment {
    // A partial opening can isolate a small sector of the inner wall
    // next to a shoulder. No axial seam remains on this sector. Check
    // its entire far-side arc, as well as the shared rim and complete
    // intersection traces checked later.
    fn island(&self, axis: P3, drill: Drill) -> Result<bool> {
        let [Edge::Arc { mid, sweep, .. }] = self.edges[..] else {
            return Ok(false);
        };
        let d = Located::new(drill, self.center, axis)?;
        let e = d.offset.abs();
        let r = drill.radius;
        let z = d.station.abs();
        if !self.inward || d.sin.abs() > 1e-10 || z >= r || e + r <= self.radius + EPS || e < EPS {
            return Ok(false);
        }
        let y = e + ((r - z) * (r + z)).sqrt();
        Ok(y + EPS < self.radius
            && (sweep - 2. * (y / self.radius).acos()).abs() < 1e-6
            && close(
                mid,
                add(self.center, mul(d.tangent, self.radius.copysign(d.offset))),
            ))
    }

    fn joins(&self, land: &Land, island: bool) -> bool {
        self.inward == land.inward
            && (self.radius - land.radius).abs() < EPS
            && land.centers.iter().any(|&p| close(p, self.center))
            && (island
                || self.edges.iter().any(|&e| {
                    let Edge::Line(a, b) = e else {
                        return false;
                    };
                    land.edges.iter().any(|&other| {
                        matches!(other, Edge::Line(c, d) if
                        (close(a, c) && close(b, d)) || (close(a, d) && close(b, c)))
                    })
                }))
    }
}

#[derive(Default)]
pub(in crate::modeling::reconstruction) struct Rims {
    lands: Vec<Land>,
    fragments: Vec<Fragment>,
}

impl Rims {
    // Between two interrupted shoulders a cylindrical land can consist
    // of disconnected sectors. Join only fragments of the same support
    // with the very same pair of end stations before checking coverage.
    pub(in crate::modeling::reconstruction) fn wall(
        &mut self,
        base: P3,
        axis: P3,
        radius: f64,
        inward: bool,
        edges: Vec<Edge>,
    ) -> Result<()> {
        let axis = unit(axis)?;
        let mut centers = Vec::new();
        for &e in &edges {
            if let Edge::Arc {
                center, axis: z, r, ..
            } = e
            {
                ensure!(
                    parallel(axis, z)
                        && (r - radius).abs() < EPS
                        && select::norm(cross(sub(center, base), axis)) < EPS,
                    "Mismatched drilled support"
                );
                if !centers.iter().any(|&c| close(c, center)) {
                    centers.push(center);
                }
            }
        }
        // A parametric seam through the hole can leave a small sector
        // reaching just one station. Require its identical seam on the
        // adjacent face; a shared radius alone is never sufficient.
        if let [center] = centers[..] {
            self.fragments.push(Fragment {
                center,
                radius,
                inward,
                edges,
            });
            return Ok(());
        }
        let [a, b] = centers[..] else {
            bail!("Expected two stations on a drilled support")
        };
        if let Some(land) = self.lands.iter_mut().find(|l| {
            let [x, y] = l.centers;
            l.inward == inward
                && (l.radius - radius).abs() < EPS
                && ((close(a, x) && close(b, y)) || (close(a, y) && close(b, x)))
        }) {
            land.edges.extend(edges);
        } else {
            self.lands.push(Land {
                centers: [a, b],
                radius,
                inward,
                edges,
            });
        }
        Ok(())
    }
    pub(in crate::modeling::reconstruction) fn finish(
        self,
        body: &mut Body,
        drills: &[Drill],
        axis: P3,
    ) -> Result<(usize, usize)> {
        let mut lands = self.lands;
        for fragment in self.fragments {
            let island =
                fragment.island(axis, *drills.first().context("Missing cross drilling")?)?;
            let mut matches = lands.iter_mut().filter(|l| fragment.joins(l, island));
            let adjacent = matches.next().context("Unpaired land sector")?;
            ensure!(matches.next().is_none(), "Ambiguous land sector");
            adjacent.edges.extend(fragment.edges);
        }
        let mut broken = Vec::new();
        for land in lands {
            let mut edges = land.edges;
            for center in land.centers {
                let mut pieces = vec![];
                let mut angle = 0.;
                edges.retain(|&e| {
                    if let Edge::Arc {
                        center: c, sweep, ..
                    } = e
                        && close(c, center)
                    {
                        pieces.push(e);
                        angle += sweep;
                        false
                    } else {
                        true
                    }
                });
                if (angle - TAU).abs() < 1e-6 {
                    edges.extend(pieces);
                    continue;
                }
                ensure!(angle > 0. && angle < TAU - 1e-6, "Invalid interrupted rim");
                let Edge::Arc { start, r, .. } = pieces[0] else {
                    unreachable!()
                };
                edges.push(Edge::Arc {
                    center,
                    axis,
                    r,
                    start,
                    end: start,
                    mid: sub(mul(center, 2.), start),
                    sweep: TAU,
                });
                broken.push((center, r, pieces, land.inward));
            }
            body.wall(land.centers[0], axis, land.radius, 0., land.inward, edges)?;
        }
        let count = broken.len() / 2;
        let mut generators = 0;
        while let Some((base, r, first, inward)) = broken.pop() {
            let other = broken
                .iter()
                .position(|(q, _, _, _)| close(*q, base))
                .context("Incomplete interrupted shoulder")?;
            let (_, s, second, inner) = broken.swap_remove(other);
            ensure!(
                inward == inner
                    && (r - s).abs() > EPS
                    && !broken.iter().any(|(q, _, _, _)| close(*q, base)),
                "Ambiguous interrupted shoulder"
            );
            let drill = *drills.first().context("Missing cross drilling")?;
            generators += Self::restore(body, axis, drill, base, [r, s], [&first, &second])?;
        }
        Ok((count, generators))
    }
    fn restore(
        body: &mut Body,
        axis: P3,
        drill: Drill,
        base: P3,
        [r, s]: P2,
        arcs_in: [&[Edge]; 2],
    ) -> Result<usize> {
        let d = Located::new(drill, base, axis)?;
        let t = mul(d.tangent, d.offset.signum());
        let run = cross(t, axis);
        let gap = d.station.abs();
        let half = ((d.drill.radius - gap) * (d.drill.radius + gap)).sqrt();
        let e = d.offset.abs();
        ensure!(
            d.sin.abs() < 1e-10 && half > EPS,
            "Invalid transverse shoulder opening"
        );
        let generators = generator_count([r, s], e, half)?;
        let ends = [e - half, e + half];
        let check_arcs = |edges: &[Edge], radius: f64| -> Result<()> {
            let mut intervals = vec![];
            let mut push = |a: f64, b: f64| {
                let x = a.rem_euclid(TAU);
                let y = x + (b - a);
                intervals.push((x, y.min(TAU)));
                if y > TAU + 1e-12 {
                    intervals.push((0., y - TAU));
                }
            };
            let [lo, hi] = ends.map(|y| (y / radius).min(1.).asin());
            push(lo, hi);
            push(PI - hi, PI - lo);
            for &e in edges {
                let Edge::Arc {
                    center,
                    r,
                    axis: z,
                    sweep,
                    mid,
                    start,
                    end,
                } = e
                else {
                    bail!("Expected circular shoulder rim")
                };
                ensure!(
                    close(center, base)
                        && parallel(z, axis)
                        && (r - radius).abs() < EPS
                        && sweep > 0.
                        && sweep < TAU,
                    "Invalid shoulder rim"
                );
                let v = sub(mid, base);
                let theta = dot(v, t).atan2(dot(v, run));
                let [a, b] = [theta - sweep / 2., theta + sweep / 2.];
                let pt = |u: f64| {
                    add(
                        base,
                        add(mul(t, radius * u.sin()), mul(run, radius * u.cos())),
                    )
                };
                ensure!(
                    close(pt(theta), mid)
                        && ((close(pt(a), start) && close(pt(b), end))
                            || (close(pt(b), start) && close(pt(a), end))),
                    "Invalid arc endpoints"
                );
                push(a, b);
            }
            coverage(&mut intervals)
        };
        check_arcs(arcs_in[0], r)?;
        check_arcs(arcs_in[1], s)?;
        let mut lines = vec![];
        let small = r.min(s);
        let large = r.max(s);
        for y in ends {
            let point = |rad: f64, side: f64| {
                add(
                    base,
                    add(mul(t, y), mul(run, side * ((rad - y) * (rad + y)).sqrt())),
                )
            };
            if y < small {
                for side in [-1., 1.] {
                    lines.push([small, large].map(|rad| point(rad, side)));
                }
            } else if y < large {
                // The strip fully covers one rim on its far side. The
                // other rim then closes with a single continuous chord.
                lines.push([-1., 1.].map(|side| point(large, side)));
            }
        }
        let mut expected = if generators == 2 {
            vec![2]
        } else {
            vec![2, generators - 2]
        };
        let mut arcs = [vec![], vec![]];
        let mut normals = vec![];
        let mut intact = vec![];
        for face in body.planes.drain(..) {
            if let [Boundary3::Mixed(section)] = &face.loops[..]
                && section
                    .iter()
                    .any(|e| matches!(*e,Edge::Arc{center,..} if close(center,base)))
            {
                let count = section
                    .iter()
                    .filter(|e| matches!(e, Edge::Line(..)))
                    .count();
                let i = expected
                    .iter()
                    .position(|&n| n == count)
                    .context("Unexpected shoulder sector")?;
                expected.swap_remove(i);
                normals.push(face.n);
                for &edge in section {
                    match edge {
                        Edge::Arc { r: radius, .. } => {
                            arcs[usize::from((radius - r).abs() > EPS)].push(edge)
                        }
                        Edge::Line(a, b) => {
                            let i = lines
                                .iter()
                                .position(|&[x, y]| {
                                    (close(x, a) && close(y, b)) || (close(x, b) && close(y, a))
                                })
                                .context("Shoulder generator mismatch")?;
                            lines.swap_remove(i);
                        }
                    }
                }
            } else {
                intact.push(face);
            }
        }
        ensure!(
            lines.is_empty()
                && expected.is_empty()
                && normals.iter().all(|&n| close(n, normals[0])),
            "Missing or reversed shoulder sector"
        );
        check_arcs(&arcs[0], r)?;
        check_arcs(&arcs[1], s)?;
        intact.push(Plane {
            n: normals[0],
            loops: vec![Boundary3::Circle(base, r), Boundary3::Circle(base, s)],
        });
        body.planes = intact;
        Ok(generators)
    }
}

// Reflect in the XZ plane first, so the lower end of the drill
// chord always intersects both circles. The upper end may intersect
// two, one or neither. Exclude any tangent or collapsed sector.
fn generator_count(radii: P2, e: f64, half: f64) -> Result<usize> {
    let mut n = 2;
    for r in radii {
        ensure!(
            (e - half).abs() + EPS < r && (e + half - r).abs() > EPS,
            "Tangent or incomplete shoulder opening"
        );
        n += usize::from(e + half < r);
    }
    Ok(n)
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Shoulder {
    pub station: f64,
    pub radii: P2,
    pub inward: bool,
    generators: usize,
}
impl Located {
    pub(super) fn resolve(
        &self,
        path: &[P2],
        radius: f64,
        allow_partial: bool,
        allow_step: bool,
    ) -> Result<(P2, Vec<Shoulder>)> {
        let error = match self.section(path, radius, allow_partial) {
            Ok(pair) => return Ok((pair, vec![])),
            Err(e) => e,
        };
        if !allow_step || self.sin.abs() > 1e-10 {
            return Err(error);
        }
        let (lo, hi) = (self.station - radius, self.station + radius);
        let mut planes = vec![];
        let mut lands = [vec![], vec![]];
        for (&[a, x], &[b, y]) in path.iter().zip(path.iter().cycle().skip(1)) {
            let (min, max) = (a.min(b), a.max(b));
            if min > hi + EPS || max < lo - EPS {
                continue;
            }
            if (a - b).abs() < EPS {
                ensure!(
                    x.min(y) > EPS && a > lo + EPS && a < hi - EPS && (x - y).abs() > EPS,
                    "Tangent, axial end or degenerate shoulder"
                );
                planes.push((a, [x, y]));
            } else {
                ensure!((x - y).abs() < EPS, "No taper in a stepped opening");
                lands[usize::from(a > b)].push((min, max, x));
            }
        }
        let [core, sides] = &mut lands;
        let mut steps = vec![];
        // A turned profile traverses the lumen upwards and the exterior
        // downwards. Pair each axial jump with exactly one adjacent land
        // on either side, without guessing from its absolute radius.
        for (inward, rows) in [(true, &mut *core), (false, &mut *sides)] {
            rows.sort_by(|a, b| a.0.total_cmp(&b.0));
            ensure!(
                !rows.is_empty()
                    && rows[0].0 < lo - EPS
                    && rows.last().is_some_and(|x| x.1 > hi + EPS),
                "Incomplete drilled lands"
            );
            for w in rows.windows(2) {
                let [(_, end, left), (start, _, right)] = [w[0], w[1]];
                ensure!(
                    (end - start).abs() < EPS && (left - right).abs() > EPS,
                    "Misaligned drilled lands"
                );
                let expected = if inward { [left, right] } else { [right, left] };
                let k = planes
                    .iter()
                    .position(|(z, r)| {
                        (*z - end).abs() < EPS
                            && (r[0] - expected[0]).abs() < EPS
                            && (r[1] - expected[1]).abs() < EPS
                    })
                    .context("Missing matching shoulder")?;
                let (station, _) = planes.swap_remove(k);
                let radii = [left, right];
                let dz = (station - self.station).abs();
                let half = ((radius - dz) * (radius + dz)).sqrt();
                steps.push(Shoulder {
                    station,
                    radii,
                    inward,
                    generators: generator_count(radii, self.offset.abs(), half)?,
                });
            }
        }
        steps.sort_by(|a, b| a.station.total_cmp(&b.station));
        ensure!(
            planes.is_empty()
                && !steps.is_empty()
                && steps.windows(2).all(|w| w[0].station + EPS < w[1].station),
            "Ambiguous, simultaneous or unexpected shoulder"
        );
        let e = self.offset.abs();
        let middle = core
            .iter()
            .find(|&&(a, b, _)| a <= self.station && b >= self.station)
            .context("No central lumen")?
            .2;
        let bore = self.lumen(middle, radius, allow_partial)?;
        if core.len() > 1 {
            ensure!(
                allow_partial && bore > EPS,
                "Stepped lumens require turned mode and a through or partial opening"
            );
            for &(a, b, r) in core.iter() {
                // The nearest section has the widest chord. Its lower
                // endpoint must stay on the cylinder throughout the
                // land, leaving one connected family on the near side.
                let dz = (self.station.clamp(a, b) - self.station).abs();
                let span = ((radius - dz) * (radius + dz)).sqrt();
                ensure!(
                    r > e + EPS && r + e > span + EPS && (r - e - span).abs() > EPS,
                    "Inner land tangent, severed or drill axis outside lumen"
                );
            }
        }
        let largest = core.iter().map(|p| p.2).fold(0.0_f64, f64::max);
        let mut max_r = 0.0_f64;
        for &(_, _, r) in sides.iter() {
            ensure!(
                r > largest + EPS && r > e + radius + EPS,
                "Step breakout or invalid land"
            );
            max_r = max_r.max(r);
        }
        Ok(([bore, max_r], steps))
    }
}

impl Shoulder {
    pub fn description(&self) -> Value {
        if self.inward {
            json!({"station_mm":self.station,"inner_radii_mm":self.radii,"generator_count":self.generators})
        } else {
            json!({"station_mm":self.station,"outer_radii_mm":self.radii})
        }
    }
    pub fn partial(lands: &[Self], inner: f64, e: f64, r: f64) -> bool {
        (inner > 0. && inner < e + r) || lands.iter().any(|p| p.inward && p.generators < 4)
    }
    pub fn single(lands: &[Self]) -> Option<Value> {
        let mut outer = lands.iter().filter(|p| !p.inward);
        let first = outer.next()?;
        outer.next().is_none().then(|| first.description())
    }
    // Integrate sections at z=z0+h*sin(t). Each section removes the
    // area between two Y chords. Subtract the clipped ring on the plane
    // exactly once; it is not part of either cylinder's lateral area.
    fn integrate(lands: &[Self], cut: &Cut, z0: f64, sx: f64, sz: f64, n: usize) -> [f64; 4] {
        let inner = cut.pair[0];
        let (w, h) = (cut.width, cut.height);
        let strip = |radius: f64, span: f64| {
            let [u, v] = [cut.offset - span, cut.offset + span].map(|y| y.clamp(-radius, radius));
            let x = ((radius - u) * (radius + u)).sqrt();
            let y = ((radius - v) * (radius + v)).sqrt();
            let angle = (v / radius).asin() - (u / radius).asin();
            let area = v * y - u * x + radius * radius * angle;
            let moment = 2. / 3. * (x * x * x - y * y * y);
            [area, moment, 2. * radius * angle, 2. * (x + y)]
        };
        let mut total = [0.; 4];
        let mut lo = -PI / 2.;
        let mut radius = lands
            .iter()
            .find(|p| !p.inward)
            .map_or(cut.pair[1], |p| p.radii[0] * sx);
        let mut lumen = lands
            .iter()
            .find(|p| p.inward)
            .map_or(inner, |p| p.radii[0] * sx);
        for i_land in 0..=lands.len() {
            let mut next = radius;
            let mut inner_next = lumen;
            let hi = if let Some(land) = lands.get(i_land) {
                let split = (((land.station - z0) * sz) / h).asin();
                if land.inward {
                    inner_next = land.radii[1] * sx;
                } else {
                    next = land.radii[1] * sx;
                }
                let span = w * split.cos();
                // Clipped shoulder area is removed for either face orientation.
                let [r, s] = land.radii;
                total[1] -= (strip(r * sx, span)[0] - strip(s * sx, span)[0]).abs();
                split
            } else {
                PI / 2.
            };
            // Where a chord reaches the edge of a lumen, a square
            // root appears or disappears in its surface contribution.
            // Split there, then parameterize each interval by sin² to
            // smooth both ends. Compute Z moments on the actual land.
            let mut knots = vec![lo];
            let distance = (lumen - cut.offset.abs()).abs();
            if lumen > 0. && distance < w {
                let turn = (distance / w).acos();
                knots.extend([-turn, turn].into_iter().filter(|&t| lo < t && t < hi));
            }
            knots.push(hi);
            let dt = PI / (2. * n as f64);
            for endpoints in knots.windows(2) {
                let span = endpoints[1] - endpoints[0];
                // Both endpoint Jacobians vanish.
                for i in 1..n {
                    let u = dt * i as f64;
                    let (s, c) = (endpoints[0] + span * u.sin().powi(2)).sin_cos();
                    let k = if i % 2 == 0 { 2. } else { 4. } * dt / 3. * span * (2. * u).sin();
                    let dz = h * c * k;
                    let [area, moment, surface, edge] = strip(radius, w * c);
                    let [void, y0, bore, gap] = if lumen > 0. {
                        strip(lumen, w * c)
                    } else {
                        [0.; 4]
                    };
                    let dv = (area - void) * dz;
                    total[0] += dv;
                    total[1] += (edge - gap) * (w * s).hypot(h * c) * k - (surface + bore) * dz;
                    total[2] += (moment - y0) * dz;
                    total[3] += h * s * dv;
                }
            }
            lo = hi;
            radius = next;
            lumen = inner_next;
        }
        [total[0], total[1], total[2] / total[0], total[3] / total[0]]
    }
}

pub(super) fn metrics(
    d: &Located,
    cut: &Cut,
    land: &[Shoulder],
    sx: f64,
    sz: f64,
) -> Result<[f64; 4]> {
    if land.is_empty() {
        let [v, area, y] = cut.measures()?;
        return Ok([v, area, y, 0.]);
    }
    let mut prev = Shoulder::integrate(land, cut, d.station, sx, sz, 32);
    for n in [64, 128, 256, 512, 1024, 2048, 4096] {
        let next = Shoulder::integrate(land, cut, d.station, sx, sz, n);
        if next[0] > 0. && (0..4).all(|i| (prev[i] - next[i]).abs() < 1e-8 + next[i].abs() * 1e-10)
        {
            return Ok(next);
        }
        prev = next;
    }
    bail!("Stepped bore integration did not converge")
}
#[cfg(test)]
mod tests {
    use super::*;

    const PROFILE: [P2; 6] = [
        [0., 0.],
        [60., 0.],
        [60., 12.],
        [30., 12.],
        [30., 16.],
        [0., 16.],
    ];
    fn drill(station: f64, offset: f64) -> Result<Located> {
        Located::new(
            Drill {
                center: [0., offset, station],
                direction: [1., 0., 0.],
                radius: 3.,
            },
            [0.; 3],
            [0., 0., 1.],
        )
    }
    #[test]
    fn two_half_cylinders_and_clipped_annulus() -> Result<()> {
        let d = drill(30., 0.)?;
        let (pair, step) = d.resolve(&PROFILE, 3., true, true)?;
        let [v, area, y, z] = metrics(&d, &d.cut(pair, 3., 1., 1.), &step, 1., 1.)?;
        let [v1, a1, _] = d.cut([0., 16.], 3., 1., 1.).measures()?;
        let [v2, a2, _] = d.cut([0., 12.], 3., 1., 1.).measures()?;
        assert!((v - (v1 + v2) / 2.).abs() < 1e-7);
        let sector = |r: f64| 2. * (r * r * (3. / r).asin() + 3. * (r * r - 9.).sqrt());
        assert!((area - (a1 + a2) / 2. + sector(16.) - sector(12.)).abs() < 1e-7);
        assert!(y.abs() < 1e-7 && z < 0.);
        let [scaled, _, _, shift] = metrics(&d, &d.cut(pair, 3., 2., 3.), &step, 2., 3.)?;
        assert!((scaled - v * 12.).abs() < 1e-6 && (shift - z * 3.).abs() < 1e-7);
        Ok(())
    }
    #[test]
    fn two_external_steps_match_separate_cuts_with_middle_land_subtracted() -> Result<()> {
        let d = drill(30., 1.25)?;
        let shape = [
            [0., 6.],
            [60., 6.],
            [60., 18.],
            [31., 18.],
            [31., 12.],
            [29., 12.],
            [29., 16.],
            [0., 16.],
        ];
        let (pair, lands) = d.resolve(&shape, 3., true, true)?;
        assert_eq!(pair, [6., 18.]);
        assert_eq!(lands.len(), 2);
        assert_eq!(lands[0].radii, [16., 12.]);
        assert_eq!(lands[1].radii, [12., 18.]);
        assert!(Shoulder::single(&lands).is_none());
        assert!(d.resolve(&shape, 1., true, true).is_err());
        let mut bad = shape;
        bad[4][1] = 12.5;
        assert!(d.resolve(&bad, 3., true, true).is_err());
        let cut = d.cut(pair, 3., 0.8, 1.2);
        let [v, a, y, z] = metrics(&d, &cut, &lands, 0.8, 1.2)?;
        let [v1, a1, y1, z1] = metrics(&d, &cut, &lands[..1], 0.8, 1.2)?;
        let [v2, a2, y2, z2] = metrics(&d, &cut, &lands[1..], 0.8, 1.2)?;
        let [vm, am, ym] = d.cut([6., 12.], 3., 0.8, 1.2).measures()?;
        assert!((v - v1 - v2 + vm).abs() < 1e-7);
        assert!((a - a1 - a2 + am).abs() < 1e-7);
        assert!((v * y - v1 * y1 - v2 * y2 + vm * ym).abs() < 1e-7);
        assert!((v * z - v1 * z1 - v2 * z2).abs() < 1e-7);
        Ok(())
    }
    #[test]
    fn partial_lumen_across_steps_preserves_overlap_and_moments() -> Result<()> {
        let mut sleeve = PROFILE;
        sleeve[0][1] = 6.;
        sleeve[1][1] = 6.;
        let mut groove = sleeve.to_vec();
        groove.splice(5..5, [[28., 16.], [28., 18.]]);
        groove[7][1] = 18.;
        for offset in [6.25, -6.25] {
            let d = drill(29.5, offset)?;
            assert!(d.resolve(&groove, 3., false, true).is_err());
            let (pair, lands) = d.resolve(&groove, 3., true, true)?;
            assert_eq!(pair, [6., 18.]);
            assert_eq!(lands.len(), 2);
            for (sx, sz) in [(1., 1.), (0.8, 1.2)] {
                let annular = d.cut(pair, 3., sx, sz);
                let solid = d.cut([0., pair[1]], 3., sx, sz);
                let [v, a, y, z] = metrics(&d, &annular, &lands, sx, sz)?;
                let [w, b, p, q] = metrics(&d, &solid, &lands, sx, sz)?;
                let [v0, a0, y0] = annular.measures()?;
                let [w0, b0, p0] = solid.measures()?;
                assert!(w > v && b > a && y * offset > 0.);
                assert!((w - v - w0 + v0).abs() < 1e-7);
                assert!((b - a - b0 + a0).abs() < 1e-7);
                assert!((w * p - v * y - w0 * p0 + v0 * y0).abs() < 1e-7);
                assert!((w * q - v * z).abs() < 1e-7);
            }
        }
        for tangent in [3., 9.] {
            assert!(
                drill(29.5, tangent)?
                    .resolve(&sleeve, 3., true, true)
                    .is_err()
            );
        }
        Ok(())
    }
    #[test]
    fn inner_step_changes_only_full_chords_away_from_a_partial_bore() -> Result<()> {
        let path = [
            [0., 8.],
            [27.75, 8.],
            [27.75, 6.],
            [32.25, 6.],
            [32.25, 8.],
            [60., 8.],
            [60., 16.],
            [0., 16.],
        ];
        let d = drill(30., 3.5)?;
        let (pair, steps) = d.resolve(&path, 3., true, true)?;
        assert_eq!(pair, [6., 16.]);
        assert!(steps.len() == 2 && steps.iter().all(|p| p.inward));
        assert!(Shoulder::single(&steps).is_none());
        assert!(d.resolve(&path, 3., false, true).is_err());
        let (_, clipped) = d.resolve(&path, 3.5, true, true)?;
        assert!(clipped.iter().all(|p| p.generators == 3));
        assert!(d.resolve(&path, 2.5_f64.hypot(2.25), true, true).is_err());
        let c = d.cut(pair, 3., 1., 1.);
        let [v, _, _, z] = metrics(&d, &c, &steps, 1., 1.)?;
        assert!(v > 0. && v < c.measures()?[0] && z.abs() < 1e-9);
        Ok(())
    }

    #[test]
    fn multiple_clipped_lands_recover_each_side_and_resize() -> Result<()> {
        let path = [
            [0., 5.6],
            [28.5, 5.6],
            [28.5, 6.5],
            [31.5, 6.5],
            [31.5, 8.],
            [60., 8.],
            [60., 16.],
            [0., 16.],
        ];
        for e in [4.25, -4.25] {
            let d = drill(30., e)?;
            for (r, n, expected) in [
                (3., [2, 3], 614.4242964924671),
                (2.5, [3, 4], 422.3477561951364),
            ] {
                let (pair, steps) = d.resolve(&path, r, true, true)?;
                assert_eq!([steps[0].generators, steps[1].generators], n);
                let [v, _, y, z] = metrics(&d, &d.cut(pair, r, 1., 1.), &steps, 1., 1.)?;
                // Independent Y slices in verify_shoulder88::reference.
                assert!((v - expected).abs() < 1e-6 && y * e > 0. && z < 0.);
                let [scaled, _, sy, sz] = metrics(&d, &d.cut(pair, r, 0.8, 1.2), &steps, 0.8, 1.2)?;
                assert!((scaled - v * 0.8 * 0.8 * 1.2).abs() < 1e-6);
                assert!((sy - 0.8 * y).abs() < 1e-6 && (sz - 1.2 * z).abs() < 1e-6);
            }
            for bad in [2.25, 1.5, 1.5_f64.hypot(1.35), 1.5_f64.hypot(2.25), 10.75] {
                assert!(d.resolve(&path, bad, true, true).is_err());
            }
            assert!(d.resolve(&path, 3., false, true).is_err());
            assert!(drill(30., 5.6)?.resolve(&path, 3., true, true).is_err());
        }
        Ok(())
    }
    #[test]
    fn reject_tangency_and_end_breakout() -> Result<()> {
        let d = drill(28., 1.)?;
        assert!(d.resolve(&PROFILE, 1., true, true)?.1.is_empty());
        assert!(d.resolve(&PROFILE, 2., true, true).is_err());
        assert_eq!(d.resolve(&PROFILE, 3., true, true)?.1.len(), 1);
        assert!(d.resolve(&PROFILE, 3., true, false).is_err());
        assert!(d.resolve(&PROFILE, 11., true, true).is_err());
        assert!(drill(2., 0.)?.resolve(&PROFILE, 3., true, true).is_err());
        let mut steps = PROFILE.to_vec();
        steps.splice(5..5, [[27., 16.], [27., 15.]]);
        steps[7][1] = 15.;
        assert_eq!(d.resolve(&steps, 3., true, true)?.1.len(), 2);
        Ok(())
    }
}
