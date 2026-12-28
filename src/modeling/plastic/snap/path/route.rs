//! Bounded keeper travel, monotone by default. The arm can move up or down at any sampled offset.
//! Each graph edge has a continuous bound. Always replay the actual output
//! keyframes through the same checker used for a manually prescribed path.
use super::*;
mod detour;

request!(AutoRoute {
    /// Largest permitted downward deflection, 0..60% of arm length, including both endpoints.
    max_deflection_mm:f64,
    /// Optional [minimum,maximum] offset in 0..100000 mm. Enables reverse travel within these limits. Both endpoints must be included.
    offset_limits_mm:Option<[f64;2]>,
    /// Uniform subdivisions over the limits, or between endpoint offsets if omitted. 1..160. Default 120.
    offset_steps:Option<usize>,
    /// Uniform subdivisions from zero to max_deflection_mm, 1..1536. Default 1200.
    /// The exact endpoint deflections are also included.
    deflection_steps:Option<usize>,
    /// If search fails, attempt to prove a fixed-offset barrier for every allowed deflection.
    /// A failed proof leaves the result unresolved. Default false.
    check_barrier:Option<bool>,
    /// Signed keeper Y travel [low,high] in mm, including both endpoint lifts. Enables a third independent axis. Omit for zero lift.
    lift_limits_mm:Option<[f64;2]>,
    /// Uniform subdivisions of lift_limits_mm, 1..128. Default 16. Lift routing defaults to 48 offset and 200 deflection steps and allows up to 500000 grid nodes.
    lift_steps:Option<usize>
});

// The hook profile depends on depression alone. Reuse it at all keeper offsets.
// Block maxima let us skip long sections at the fixed end of the arm.
const BLOCK: usize = 16;
struct Row {
    tooth: [P2; 6],
    profile: Vec<P2>,
    maxima: Vec<f64>,
    error: f64,
    p: f64,
}

impl Row {
    fn new(pair: &Pair, deflection_mm: f64) -> Result<Self> {
        let Bent {
            tooth,
            profile,
            chord_error,
            p,
            ..
        } = pair.bend(
            &SnapPosition {
                lift_mm: None,
                offset_mm: 0.,
                deflection_mm,
            },
            true,
        )?;
        let maxima = profile
            .chunks(BLOCK)
            .map(|pts| pts.iter().map(|pt| pt[0]).fold(f64::NEG_INFINITY, f64::max))
            .collect();
        Ok(Self {
            tooth,
            profile,
            maxima,
            error: chord_error,
            p,
        })
    }

    fn clearance(&self, bars: &[Rect; 2], cap: f64) -> f64 {
        // The profile begins and ends at x=0. Keep one point beyond each
        // cutoff crossing. All omitted edges AND the artificial closing
        // edge are then strictly left of both rectangles by more than
        // cap + chord and numerical error. Containment parity is unchanged.
        let left = bars[0].lo[0] - cap - self.error - 2e-7;
        let profile = if left > 0. {
            let Some(start) = self.maxima.iter().position(|&x| x >= left) else {
                return cap;
            };
            let end = self
                .maxima
                .iter()
                .rposition(|&x| x >= left)
                .unwrap_or(start);
            &self.profile
                [(start * BLOCK).saturating_sub(1)..((end + 1) * BLOCK + 1).min(self.profile.len())]
        } else {
            &self.profile
        };
        Pair::separation(bars, profile, self.error).min(cap)
    }
}

struct Grid {
    offsets: Vec<f64>,
    lifts: Vec<f64>,
    reverse_x: bool,
    bends: Vec<f64>,
    rows: Vec<Row>,
    motion: Vec<f64>,
    cap: f64,
    start: usize,
    finish: usize,
}

fn divisions(a: f64, b: f64, n: usize) -> Vec<f64> {
    let mut points = vec![a];
    for i in 1..n {
        let x = (a + (b - a) * (i as f64 / n as f64)).clamp(a.min(b), a.max(b));
        points.push(x);
    }
    points.push(b);
    points.dedup();
    points
}

impl Grid {
    fn new(
        pair: &Pair,
        endpoints: &[SnapPosition],
        limit: f64,
        nx: usize,
        ny: usize,
    ) -> Result<Self> {
        let (a, b) = (endpoints[0], endpoints[1]);
        let offsets = divisions(a.offset_mm, b.offset_mm, nx);
        let mut bends = divisions(0., limit, ny);
        bends.extend([a.deflection_mm, b.deflection_mm]);
        bends.sort_by(f64::total_cmp);
        bends.dedup();
        let index = |v| {
            bends
                .iter()
                .position(|&y| y == v)
                .context("Missing endpoint depression")
        };
        let (start, finish) = (index(a.deflection_mm)?, index(b.deflection_mm)?);
        let rows = bends
            .iter()
            .map(|&y| Row::new(pair, y))
            .collect::<Result<Vec<_>>>()?;
        let motion: Vec<_> = rows
            .windows(2)
            .map(|r| pair.motion(r[0].p, r[1].p))
            .collect();
        // Do not subtract the vertical motion penalty from the lateral
        // clearance. This cap is large enough even for the widest step.
        let cap = pair.gap + motion.iter().copied().fold(0., f64::max);
        Ok(Self {
            offsets,
            lifts: vec![0.],
            reverse_x: true,
            bends,
            rows,
            motion,
            cap,
            start,
            finish,
        })
    }

    // Every continuous keeper stroke crosses each intermediate offset,
    // even if it reverses direction. At one such offset require a rigid
    // tooth segment strictly inside a bar at BOTH ends of every bend
    // interval. Erode the bar by the distance any tooth point can move
    // from the nearer endpoint in p. The witness may be a different
    // material point (or a different bar) on the other half interval.
    fn barrier(&self, pair: &Pair, endpoints: &[SnapPosition]) -> Option<Value> {
        let guard = 1e-6;
        let hits = |row: &Row, bars: &[Rect; 2], motion: f64| {
            let inset = motion + guard;
            bars.iter().any(|bar| {
                let lo = bar.lo.map(|v| v + inset);
                let hi = bar.hi.map(|v| v - inset);
                if lo[0] >= hi[0] || lo[1] >= hi[1] {
                    return false;
                }
                row.tooth.windows(2).any(|edge| {
                    let (mut l, mut h) = (0_f64, 1_f64);
                    for k in 0..2 {
                        let x = edge[0][k];
                        let d = edge[1][k] - x;
                        if d == 0. {
                            if !(lo[k] < x && x < hi[k]) {
                                return false;
                            }
                        } else {
                            let a = (lo[k] - x) / d;
                            let b = (hi[k] - x) / d;
                            l = l.max(a.min(b));
                            h = h.min(a.max(b));
                        }
                    }
                    l < h
                })
            })
        };
        // A blocked column in an optional excursion is avoidable.
        let (a, b) = (endpoints[0].offset_mm, endpoints[1].offset_mm);
        for &x in &self.offsets {
            if x <= a.min(b) || x >= a.max(b) {
                continue;
            }
            // A barrier is sufficient only if the *common* core at all
            // permitted lifts is penetrated by every allowed depression.
            let mut bars = pair.bars(x, x);
            for bar in &mut bars {
                bar.lo[1] += self.lifts.last()?;
                bar.hi[1] += self.lifts.first()?;
            }
            if !self.motion.is_empty()
                && self.motion.iter().enumerate().all(|(i, &m)| {
                    hits(&self.rows[i], &bars, m) && hits(&self.rows[i + 1], &bars, m)
                })
            {
                return Some(json!({"offset_mm":x,"intervals":self.motion.len(),
                    "deflection_range_mm":[0.,self.bends.last()?],
                    "max_motion_bound_mm":self.motion.iter().copied().fold(0.,f64::max),
                    "additional_inset_mm":guard,
                    "proof":"A rigid tooth edge enters an eroded keeper bar at both endpoints of each bend interval. Erosion covers movement to the nearest endpoint in sine of tip angle."}));
            }
        }
        None
    }

    fn search(&self, pair: &Pair, target: f64, report: &mut Value) -> Option<Vec<SnapPosition>> {
        let n = self.rows.len();
        let mut scores = vec![f64::NEG_INFINITY; n];
        scores[self.start] = pair.gap;
        let mut origins = Vec::with_capacity(self.offsets.len());
        report["deflection_levels"] = json!(n);
        report["offset_levels"] = json!(self.offsets.len());
        for (i, &x) in self.offsets.iter().enumerate() {
            report["offsets_examined"] = json!(i + 1);
            if i > 0 {
                // A fixed bend sweeps exactly the pair of rectangles between
                // consecutive offsets. No node-only clearance test is used.
                let swept = pair.bars(self.offsets[i - 1], x);
                for (row, score) in self.rows.iter().zip(&mut scores) {
                    if *score > target {
                        *score = score.min(row.clearance(&swept, pair.gap));
                    }
                }
                if !scores.iter().any(|&s| s > target) {
                    report["stopped_at_offset_mm"] = json!(x);
                    return None;
                }
            }
            let bars = pair.bars(x, x);
            let gaps: Vec<_> = self
                .rows
                .iter()
                .map(|r| r.clearance(&bars, self.cap))
                .collect();
            let vertical: Vec<_> = gaps
                .windows(2)
                .zip(&self.motion)
                .map(|(g, &m)| (g[0].min(g[1]) - m).min(pair.gap))
                .collect();
            // Every path enters this column at a single bend level. Any
            // reversals within the column can only reduce the bottleneck.
            // The two sweeps propagate the best minimum from below and above.
            let mut origin: Vec<usize> = (0..n).collect();
            let mut relax = |from: usize, to: usize| {
                let candidate = scores[from].min(vertical[from.min(to)]);
                if candidate > target && candidate > scores[to] {
                    scores[to] = candidate;
                    origin[to] = origin[from];
                }
            };
            for j in 1..n {
                relax(j - 1, j);
            }
            for j in (1..n).rev() {
                relax(j, j - 1);
            }
            origins.push(origin);
        }
        if scores[self.finish] <= target {
            return None;
        }
        report["grid_lower_bound_mm"] = json!(scores[self.finish]);
        // Backtrack and coalesce adjacent collinear motions. The independent
        // final check recomputes its bound for this shorter keyframe list.
        let mut path = Vec::new();
        let mut y = self.finish;
        for i in (0..self.offsets.len()).rev() {
            let incoming = origins[i][y];
            let at = |j: usize| SnapPosition {
                lift_mm: None,
                offset_mm: self.offsets[i],
                deflection_mm: self.bends[j],
            };
            if path.is_empty() || incoming != y || i == 0 {
                path.push(at(y));
            }
            if incoming != y {
                path.push(at(incoming));
            }
            y = incoming;
        }
        path.reverse();
        Some(path)
    }
}

fn found(mut check: Value, mut routing: Value, path: &[SnapPosition]) -> Value {
    routing["status"] = json!("found");
    routing["waypoints"] = json!(path);
    routing["peak_deflection_mm"] =
        json!(path.iter().map(|pt| pt.deflection_mm).fold(0., f64::max));
    check["routing"] = routing;
    check
}

fn unresolved(mut routing: Value, reason: &str, target: f64) -> Value {
    routing["status"] = json!("unresolved");
    routing["reason"] = json!(reason);
    routing["waypoints"] = json!([]);
    json!({
        "status":"unresolved", "lower_bound_mm":null, "clearance_mm":target,
        "first_unresolved":{"reason": reason}, "interference_sample":null,
        "routing":routing, "positions":0,
        "scope":"No verified route returned. Grid or replay failure does not prove that continuous travel is impossible. Rigid centered keeper and displacement-controlled arm. No force, stress, friction or self-contact analysis."
    })
}

pub(super) fn plan(
    pair: &Pair,
    endpoints: &[SnapPosition],
    target: f64,
    depth: usize,
    options: AutoRoute,
) -> Result<Value> {
    let limit = options.max_deflection_mm;
    let with_lift = options.lift_limits_mm.is_some();
    let nx = options
        .offset_steps
        .unwrap_or(if with_lift { 48 } else { 120 });
    let ny = options
        .deflection_steps
        .unwrap_or(if with_lift { 200 } else { 1200 });
    ensure!(
        endpoints.len() == 2,
        "auto_route requires exactly two endpoints"
    );
    ensure!(
        (1..=160).contains(&nx) && (1..=1536).contains(&ny),
        "Expected offset_steps in 1..160 and deflection_steps in 1..1536"
    );
    ensure!(
        endpoints.iter().all(|pt| pt.deflection_mm <= limit),
        "Endpoint deflection exceeds max_deflection_mm"
    );
    pair.state(&SnapPosition {
        lift_mm: None,
        offset_mm: 0.,
        deflection_mm: limit,
    })
    .context("Invalid auto_route.max_deflection_mm")?;
    let mut routing = json!({
        "method":"direct", "max_deflection_mm":limit, "offset_steps":nx, "deflection_steps":ny,
        "endpoints":endpoints,
        "scope":"Try the straight segment first. Otherwise search monotone keeper offsets with reversible depression on a finite grid. Every returned segment is continuously screened. No global optimality or contact-force claim."
    });
    if let Some([lo, hi]) = options.offset_limits_mm {
        ensure!(
            0. <= lo
                && lo < hi
                && hi <= 100000.
                && endpoints.iter().all(|p| (lo..=hi).contains(&p.offset_mm)),
            "Expected increasing offset_limits_mm in 0..100000 covering both endpoints"
        );
        routing["offset_limits_mm"] = json!([lo, hi]);
        routing["scope"] = json!(
            "Straight segment first, then a bounded reversible grid. Every returned segment is continuously screened. No global optimality or contact-force claim."
        );
    }
    let nz = options.lift_steps.unwrap_or(16);
    if let Some([lo, hi]) = options.lift_limits_mm {
        ensure!(
            lo >= -100000.
                && lo < hi
                && hi <= 100000.
                && endpoints.iter().all(|pt| (lo..=hi).contains(&pt.lift()))
                && (1..=128).contains(&nz),
            "Expected increasing lift limits within +/-100000 mm containing both endpoints, and lift_steps in 1..128"
        );
        routing["lift_limits_mm"] = json!([lo, hi]);
        routing["lift_steps"] = json!(nz);
        routing["scope"] = json!(
            "Search keeper offset and lift and arm bending independently. X travel is monotone unless offset_limits_mm is provided. Replay bounds the complete piecewise-linear path. A failed search does not imply a physical obstruction."
        );
    } else {
        ensure!(
            options.lift_steps.is_none() && endpoints.iter().all(|pt| pt.lift() == 0.),
            "Supply lift_limits_mm with nonzero endpoint lifts or lift_steps"
        );
    }
    // An unavoidable endpoint collision must not be hidden behind an
    // inconclusive grid search, even if clearance exceeds the lateral cap.
    for (i, &pt) in endpoints.iter().enumerate() {
        if pair.frame(pt)?.bent.row["status"] == "interference" {
            let mut check = screen(pair, endpoints, target, depth)?;
            routing["status"] = json!("blocked_endpoint");
            routing["endpoint"] = json!(i + 1);
            routing["waypoints"] = json!([]);
            check["routing"] = routing;
            return Ok(check);
        }
    }
    if target >= pair.gap {
        return Ok(unresolved(routing, "lateral_bound", target));
    }
    let mut direct = screen(pair, endpoints, target, depth)?;
    if direct["status"] == "positive_model_bound" {
        return Ok(found(direct, routing, endpoints));
    }
    if !with_lift
        && ((options.offset_limits_mm.is_none()
            && endpoints[0].offset_mm == endpoints[1].offset_mm)
            || limit == 0.)
    {
        // One coordinate is fixed by the request. Every continuous path
        // must pass through any sampled collision on the other axis.
        if direct["status"] == "interference" {
            routing["status"] = json!("blocked_fixed_axis");
            routing["waypoints"] = json!([]);
            direct["routing"] = routing;
            return Ok(direct);
        }
        routing["direct_check"] = direct;
        return Ok(unresolved(routing, "fixed_axis", target));
    }
    routing["direct_check"] = direct;
    let mut grid = Grid::new(pair, endpoints, limit, nx, ny)?;
    if let Some([lo, hi]) = options.offset_limits_mm {
        routing["method"] = json!("reversible_grid");
        grid.offsets = divisions(lo, hi, nx);
        grid.offsets.extend(endpoints.iter().map(|p| p.offset_mm));
        grid.offsets.sort_by(f64::total_cmp);
        grid.offsets.dedup();
    }
    if let Some([lo, hi]) = options.lift_limits_mm {
        grid.lifts = divisions(lo, hi, nz);
        grid.lifts.extend(endpoints.iter().map(|p| p.lift()));
        grid.lifts.sort_by(f64::total_cmp);
        grid.lifts.dedup();
        grid.reverse_x = options.offset_limits_mm.is_some();
        ensure!(
            grid.lifts.len() * grid.bends.len() * grid.offsets.len() <= 500000,
            "Lift search exceeds the 500000 node limit"
        );
        routing["method"] = json!("offset_lift_bend_grid");
    }
    let path = if options.offset_limits_mm.is_some() || with_lift {
        grid.detour(pair, endpoints, target, &mut routing)
    } else {
        routing["method"] = json!("monotone_grid");
        grid.search(pair, target, &mut routing)
    };
    let Some(path) = path else {
        if options.check_barrier == Some(true)
            && let Some(proof) = grid.barrier(pair, endpoints)
        {
            routing["status"] = json!("blocked_travel");
            routing["waypoints"] = json!([]);
            routing["barrier"] = proof;
            return Ok(
                json!({"status":"interference","routing":routing,"clearance_mm":target,
                "positions":0,"lower_bound_mm":null,"scope":"A fixed-offset barrier blocks the full permitted depression and keeper lift ranges in the prescribed arm model."}),
            );
        }
        return Ok(unresolved(routing, "no_verified_grid_path", target));
    };
    if !(2..=2048).contains(&path.len()) {
        return Ok(unresolved(routing, "waypoint_budget", target));
    }
    let check = screen(pair, &path, target, depth)?;
    if check["status"] != "positive_model_bound" {
        routing["candidate_check"] = check;
        return Ok(unresolved(routing, "route_recheck", target));
    }
    Ok(found(check, routing, &path))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn latch(gap: f64) -> Pair {
        Pair {
            arm: 3.,
            width: 8.,
            length: 26.,
            flat: 2.,
            ramp: 7.,
            tooth: 2.5,
            engagement: 1.5,
            depth: 4.,
            gap,
        }
    }

    fn at(offset_mm: f64, deflection_mm: f64) -> SnapPosition {
        SnapPosition {
            lift_mm: None,
            offset_mm,
            deflection_mm,
        }
    }

    #[test]
    fn lift_routing_certifies_the_whole_path_and_avoids_false_barriers() {
        let pair = latch(0.6);
        let endpoints = [at(15., 0.), at(0., 0.)];
        let options = |max| AutoRoute {
            max_deflection_mm: 0.,
            offset_steps: Some(12),
            deflection_steps: Some(1),
            lift_limits_mm: Some([0., max]),
            lift_steps: Some(6),
            offset_limits_mm: None,
            check_barrier: Some(true),
        };
        let result = plan(&pair, &endpoints, 0.05, 12, options(1.8)).unwrap();
        assert_eq!(result["routing"]["status"], "found");
        let mut waypoints: Vec<SnapPosition> =
            serde_json::from_value(result["routing"]["waypoints"].clone()).unwrap();
        assert!(waypoints.iter().any(|pt| pt.lift() > 1.5));
        waypoints.reverse();
        assert_eq!(
            screen(&pair, &waypoints, 0.05, 12).unwrap()["status"],
            "positive_model_bound"
        );
        let unresolved = plan(&pair, &endpoints, 0.05, 12, options(1.)).unwrap();
        assert_eq!(unresolved["status"], "unresolved");
        assert!(unresolved["routing"]["barrier"].is_null());
    }

    #[test]
    fn snap_route_profile_culling_preserves_bar_clearance() {
        let pair = latch(0.4);
        for y in [0., 0.09, 1.47, 1.5, 2.63, 4.21, 13.] {
            let row = Row::new(&pair, y).unwrap();
            for x in [0., 0.39, 2.5, 4.8, 8.61, 13.8, 19., 100000.] {
                for bars in [pair.bars(x, x), pair.bars(x, x + 0.125)] {
                    let full = Pair::separation(&bars, &row.profile, row.error);
                    for cap in [0.4, 0.405, 2., 4.3, 32.] {
                        let fast = row.clearance(&bars, cap);
                        assert!((fast - full.min(cap)).abs() < 1e-10, "{x} {y} {cap}");
                    }
                }
            }
        }
    }

    #[test]
    fn snap_route_uses_swept_edges_and_replays_in_both_directions() {
        let pair = latch(0.5);
        let endpoints = [at(15., 0.), at(0., 0.)];
        let opts = |offset_steps| AutoRoute {
            lift_limits_mm: None,
            lift_steps: None,
            max_deflection_mm: 3.,
            offset_steps: Some(offset_steps),
            deflection_steps: Some(300),
            offset_limits_mm: None,
            check_barrier: None,
        };
        // Both endpoint columns contain free nodes. A single translational
        // edge cannot cross the tooth at any fixed depression.
        let coarse = plan(&pair, &endpoints, 0.035, 12, opts(1)).unwrap();
        assert_eq!(coarse["routing"]["reason"], "no_verified_grid_path");
        assert_eq!(coarse["routing"]["waypoints"], json!([]));
        assert!(coarse["lower_bound_mm"].is_null());
        let result = plan(&pair, &endpoints, 0.035, 12, opts(60)).unwrap();
        assert_eq!(result["status"], "positive_model_bound");
        assert_eq!(result["routing"]["direct_check"]["status"], "interference");
        let score = result["routing"]["grid_lower_bound_mm"].as_f64().unwrap();
        // Independent swept-bar geometry and widest-path reference for
        // a 0.25 mm by 0.01 mm grid.
        assert!((score - 0.04110610586381159).abs() < 1e-10);
        let mut points: Vec<SnapPosition> =
            serde_json::from_value(result["routing"]["waypoints"].clone()).unwrap();
        assert_eq!(
            json!([points[0], points[points.len() - 1]]),
            json!(endpoints)
        );
        assert!(
            points
                .windows(2)
                .all(|ab| ab[0].offset_mm >= ab[1].offset_mm)
        );
        for _ in 0..2 {
            let check = screen(&pair, &points, 0.035, 12).unwrap();
            assert_eq!(check["status"], "positive_model_bound");
            assert!(check["lower_bound_mm"].as_f64().unwrap() > 0.035);
            points.reverse();
        }
    }

    #[test]
    fn reversible_route_keeps_endpoints_and_only_certifies_unavoidable_barriers() -> Result<()> {
        let pair = latch(0.3);
        let a = at(0., 0.);
        let opts = |limits| AutoRoute {
            lift_limits_mm: None,
            lift_steps: None,
            max_deflection_mm: 3.,
            offset_steps: Some(30),
            deflection_steps: Some(300),
            check_barrier: Some(true),
            offset_limits_mm: Some(limits),
        };
        let mut grid = Grid::new(&pair, &[a, at(15., 0.)], 3., 30, 300)?;
        grid.offsets = divisions(0., 15., 30);
        assert!(grid.barrier(&pair, &[a, at(15., 0.)]).is_some());
        assert!(grid.barrier(&pair, &[a, at(0., 1.)]).is_none());
        assert!(grid.barrier(&pair, &[at(15., 0.), at(12., 1.)]).is_none());
        for invalid_limits in [[0., 0.], [0., 4.], [-1., 15.], [2., 1.], [0., 100001.]] {
            assert!(plan(&pair, &[a, at(15., 0.)], 0., 12, opts(invalid_limits)).is_err());
        }
        let b = at(14.123, 0.5);
        let pts = [at(15., 0.), b];
        let mut free = Grid::new(&pair, &pts, 1., 5, 8)?;
        free.offsets = vec![0., 14.123, 15.];
        let mut report = json!({});
        let path = free.detour(&pair, &pts, 0., &mut report).unwrap();
        assert_eq!(json!([path.first(), path.last()]), json!(pts));
        assert_eq!(
            screen(&pair, &path, 0., 12)?["status"],
            "positive_model_bound"
        );
        Ok(())
    }

    #[test]
    fn snap_route_distinguishes_forced_collision_from_search_limits() {
        let pair = latch(0.3);
        let options = |max_deflection_mm| AutoRoute {
            lift_limits_mm: None,
            lift_steps: None,
            max_deflection_mm,
            offset_steps: Some(8),
            deflection_steps: Some(12),
            offset_limits_mm: None,
            check_barrier: None,
        };
        let path = [at(15., 0.), at(0., 0.)];
        let fixed = plan(&pair, &path, 0., 12, options(0.)).unwrap();
        assert_eq!(fixed["routing"]["status"], "blocked_fixed_axis");
        assert_eq!(fixed["status"], "interference");
        let lateral = plan(&pair, &path, pair.gap, 12, options(3.)).unwrap();
        assert_eq!(lateral["routing"]["reason"], "lateral_bound");
        let blocked = plan(&pair, &[path[0], at(4.75, 0.)], pair.gap, 12, options(3.)).unwrap();
        assert_eq!(blocked["routing"]["status"], "blocked_endpoint");
        assert_eq!(blocked["routing"]["endpoint"], 2);
        let direct = plan(&pair, &[path[0], at(14., 1.)], 0., 12, options(3.)).unwrap();
        assert_eq!(direct["routing"]["method"], "direct");
        assert_eq!(direct["routing"]["status"], "found");
        assert!(plan(&pair, &path, 0., 12, options(16.)).is_err());
        assert!(plan(&pair, &[path[0], at(14., 1.)], 0., 12, options(0.5)).is_err());
        assert!(plan(&pair, &[path[0]; 3], 0., 12, options(3.)).is_err());
    }
}
