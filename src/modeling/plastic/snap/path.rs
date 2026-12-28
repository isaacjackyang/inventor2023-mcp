//! Clearance screening and optional automatic routing for a piecewise-linear insertion path.
//! No force or material model. All dimensions are in the hook frame.
use super::*;
mod route;
use route::AutoRoute;

request!(SnapPath {
    /// Either member of a matched snap_fit pair.
    design:Plastic,
    /// Ordered keyframes, 2..2048. Use exactly two endpoints with auto_route.
    positions:Vec<SnapPosition>,
    /// Optional clearance to exceed strictly, in mm. Default 0.
    clearance_mm:Option<f64>,
    /// Maximum midpoint bisections per branch, 0..16. Default 12. Up to 8192 samples per path check.
    max_depth:Option<usize>,
    /// Search from the first position to the second with reversible bending. Offset is monotone unless offset_limits_mm is provided.
    /// On success, routing.waypoints can be replayed as positions without auto_route.
    auto_route:Option<AutoRoute>
});

#[derive(Clone, Copy)]
struct Rect {
    lo: P2,
    hi: P2,
}

impl Rect {
    // Minimum squared distance between a solid rectangle and a closed polygon.
    // Slab clipping catches crossings, including when neither endpoint is in the box.
    // For separated segments the closest pair includes an endpoint on at least one side.
    fn distance(&self, poly: &[P2]) -> f64 {
        let [x, y] = self.lo;
        let [u, v] = self.hi;
        let mut inside = false;
        let mut best = f64::INFINITY;
        for (&a, &b) in poly.iter().zip(poly.iter().cycle().skip(1)) {
            let [dx, dy] = [b[0] - a[0], b[1] - a[1]];
            // One corner is enough for the containment case if boundaries are disjoint.
            if (a[1] > y) != (b[1] > y) && a[0] + dx * ((y - a[1]) / dy) > x {
                inside = !inside;
            }
            let gx = (x - a[0].max(b[0])).max(a[0].min(b[0]) - u).max(0.);
            let gy = (y - a[1].max(b[1])).max(a[1].min(b[1]) - v).max(0.);
            if gx * gx + gy * gy >= best {
                continue;
            }
            if gx == 0. && gy == 0. {
                let mut start = 0_f64;
                let mut end = 1_f64;
                for (i, delta) in [dx, dy].into_iter().enumerate() {
                    if delta == 0. {
                        continue;
                    }
                    let s = (self.lo[i] - a[i]) / delta;
                    let t = (self.hi[i] - a[i]) / delta;
                    start = start.max(s.min(t));
                    end = end.min(s.max(t));
                }
                if start <= end {
                    return 0.;
                }
            }
            for [px, py] in [a, b] {
                best = best.min((px - px.clamp(x, u)).powi(2) + (py - py.clamp(y, v)).powi(2));
            }
            let len2 = dx * dx + dy * dy;
            if len2 > 0. {
                for [px, py] in [[x, y], [x, v], [u, y], [u, v]] {
                    let t = (((px - a[0]) * dx + (py - a[1]) * dy) / len2).clamp(0., 1.);
                    best = best.min((a[0] + dx * t - px).powi(2) + (a[1] + dy * t - py).powi(2));
                }
            }
        }
        if inside { 0. } else { best.sqrt() }
    }
}

struct Frame {
    pos: SnapPosition,
    bent: Bent,
}
impl Pair {
    fn frame(&self, pos: SnapPosition) -> Result<Frame> {
        Ok(Frame {
            bent: self.bend(&pos, true)?,
            pos,
        })
    }
    fn bars(&self, a: f64, b: f64) -> [Rect; 2] {
        let r = 2. * self.arm + self.length - self.gap;
        let x = r + a.min(b) - self.depth;
        let u = r + a.max(b);
        // Swept keeper bars cover all intermediate translations, even if the
        // arm and keeper move at the same time.
        [
            Rect {
                lo: [x, 0.],
                hi: [u, 2. * self.arm - self.engagement - self.gap],
            },
            Rect {
                lo: [x, 3. * self.arm + self.tooth - self.engagement],
                hi: [u, 5. * self.arm],
            },
        ]
    }
    // Enclose both projected keeper bars over a simultaneous translation
    // in X and Y. This enclosure is exact for individual axis moves.
    fn swept_bars(&self, a: SnapPosition, b: SnapPosition) -> [Rect; 2] {
        let mut bars = self.bars(a.offset_mm, b.offset_mm);
        for bar in &mut bars {
            bar.lo[1] += a.lift().min(b.lift());
            bar.hi[1] += a.lift().max(b.lift());
        }
        bars
    }
    fn separation(bars: &[Rect; 2], profile: &[P2], chord_error: f64) -> f64 {
        bars.iter()
            .map(|rect| rect.distance(profile))
            .fold(f64::INFINITY, f64::min)
            - chord_error
            - 1e-7
    }
    fn motion(&self, a: f64, b: f64) -> f64 {
        // For p = sin(theta_tip), c = sqrt(1-p²), A = integral(1/c(t)),
        // B = integral(s(t)/c(t)) up to t, s(t)=p*t*(2-t).
        // A>=1, A'<=p/c³, B'<=1/c³, B/A<=p. Differentiate L*(t,-B)/A
        // and add the rotation speed of any point up to radius R from its center.
        // p varies monotonically with depression, so the nearer endpoint is
        // at most |delta p|/2 away in p. The width clearance stays fixed.
        let p = a.max(b);
        let c = (1. - p * p).sqrt();
        let h = self.arm * 0.5;
        let radius = (self.flat + self.ramp)
            .hypot(h)
            .max(self.flat.hypot(h + self.tooth));
        let speed = self.length * p.hypot(1. + p * p) / c.powi(3) + radius / c;
        speed * (a - b).abs() * 0.5
    }
    fn bound(&self, a: &Frame, b: &Frame) -> f64 {
        let bars = self.swept_bars(a.pos, b.pos);
        let separation = |f: &Frame| Self::separation(&bars, &f.bent.profile, f.bent.chord_error);
        let d = separation(a);
        if a.bent.p == b.bent.p {
            return d.min(self.gap);
        }
        (d.min(separation(b)) - self.motion(a.bent.p, b.bent.p)).min(self.gap)
    }
}

struct Search<'a> {
    pair: &'a Pair,
    target: f64,
    depth: usize,
    samples: usize,
    leaves: usize,
    best: f64,
    limiting: Option<Value>,
    unresolved: Option<Value>,
    hit: Option<Value>,
}

impl Search<'_> {
    fn interference(&mut self, frame: &Frame, segment: usize, t: f64) -> bool {
        if frame.bent.row["status"] == "interference" {
            self.hit = Some(json!({"segment":segment,"fraction":t,"sample":frame.bent.row}));
            true
        } else {
            false
        }
    }

    fn visit(
        &mut self,
        seg: usize,
        range: [f64; 2],
        a: &Frame,
        b: &Frame,
        depth: usize,
    ) -> Result<()> {
        if self.hit.is_some() {
            return Ok(());
        }
        let d = self.pair.bound(a, b);
        if d > self.target {
            self.leaves += 1;
            if d < self.best {
                self.best = d;
                self.limiting = Some(json!({"segment":seg,"fraction_range":range}));
            }
            return Ok(());
        }
        if depth == self.depth || self.samples >= 8192 || self.target >= self.pair.gap {
            if self.unresolved.is_none() {
                let reason = if self.target >= self.pair.gap {
                    "lateral_bound"
                } else if depth == self.depth {
                    "depth_limit"
                } else {
                    "sample_limit"
                };
                self.unresolved =
                    Some(json!({"segment":seg,"fraction_range":range,"reason":reason}));
            }
            return Ok(());
        }
        let t = range[0].midpoint(range[1]);
        let m = self.pair.frame(SnapPosition {
            offset_mm: a.pos.offset_mm.midpoint(b.pos.offset_mm),
            deflection_mm: a.pos.deflection_mm.midpoint(b.pos.deflection_mm),
            lift_mm: (a.pos.lift_mm.is_some() || b.pos.lift_mm.is_some())
                .then(|| a.pos.lift().midpoint(b.pos.lift())),
        })?;
        self.samples += 1;
        if self.interference(&m, seg, t) {
            return Ok(());
        }
        self.visit(seg, [range[0], t], a, &m, depth + 1)?;
        self.visit(seg, [t, range[1]], &m, b, depth + 1)
    }
}

pub fn snap_fit_path(req: SnapPath) -> Result<Value> {
    let n = req.positions.len();
    let target = req.clearance_mm.unwrap_or(0.);
    let depth = req.max_depth.unwrap_or(12);
    ensure!((2..=2048).contains(&n), "Provide 2..2048 ordered positions");
    ensure!(
        (0.0..=100000.).contains(&target) && depth <= 16,
        "Expected clearance in 0..100000 mm and max_depth in 0..16"
    );
    let pair = Pair::from_design(req.design)?;
    // Check every input before stopping on a hit, including the curvature
    // condition. Curvature increases with p, so endpoints bound each segment.
    for (i, pos) in req.positions.iter().enumerate() {
        pair.state(pos)
            .with_context(|| format!("Position {}", i + 1))?;
    }
    if let Some(options) = req.auto_route {
        return route::plan(&pair, &req.positions, target, depth, options);
    }
    screen(&pair, &req.positions, target, depth)
}

fn screen(pair: &Pair, positions: &[SnapPosition], target: f64, depth: usize) -> Result<Value> {
    let n = positions.len();
    let mut search = Search {
        pair,
        target,
        depth,
        samples: n,
        leaves: 0,
        best: f64::INFINITY,
        limiting: None,
        unresolved: None,
        hit: None,
    };
    let mut a = pair.frame(positions[0])?;
    let mut evaluated = 1;
    if !search.interference(&a, 1, 0.) {
        for (i, pos) in positions.iter().enumerate().skip(1) {
            let b = pair.frame(*pos)?;
            evaluated += 1;
            if search.interference(&b, i, 1.) {
                break;
            }
            search.visit(i, [0., 1.], &a, &b, 0)?;
            if search.hit.is_some() {
                break;
            }
            a = b;
        }
    }
    let status = if search.hit.is_some() {
        "interference"
    } else if search.unresolved.is_some() {
        "unresolved"
    } else {
        "positive_model_bound"
    };
    let clear = status == "positive_model_bound";
    Ok(
        json!({"status":status,"clearance_mm":target,"lower_bound_mm":clear.then_some(search.best),
        "limiting_interval":if clear {search.limiting}else{None},"first_unresolved":search.unresolved,
        "interference_sample":search.hit,"positions":n,"evaluated_positions":evaluated,
        "midpoint_samples":search.samples-n,"bounded_intervals":search.leaves,
        "scope":"Only the supplied linear segments, indexed from 1. Keeper translated in XY and centered across the width, inextensible cantilever and rigid tooth. Estimated bar distances include chord and motion allowances and are capped by lateral gap. Unresolved does not imply a collision. No self-contact, forces, friction, stress, tolerances or material failure."}),
    )
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn box_crossings_containment_and_clearances() {
        let r = Rect {
            lo: [0., 0.],
            hi: [2., 2.],
        };
        for polygon in [
            [[-1., -1.], [3., -1.], [3., 3.], [-1., 3.]],
            [[1., 1.], [1.2, 1.], [1.2, 1.2], [1., 1.2]],
            [[-1., 1.], [3., 1.], [3., 1.2], [-1., 1.2]],
            [[-1., -1.], [0., 0.], [0., -2.], [-1., -2.]],
            [[-1., 0.], [3., 0.], [3., -1.], [-1., -1.]],
        ] {
            assert_eq!(r.distance(&polygon), 0.);
        }
        let poly = [[1., 4.], [4., 1.], [5., 2.], [2., 5.]];
        assert!((r.distance(&poly) - 0.5_f64.sqrt()).abs() < 1e-12);
        assert_eq!(
            r.distance(&[[5., 6.], [6., 6.], [6., 7.], [5., 7.], [5., 7.]]),
            5.
        );
        assert_eq!(r.distance(&[[3., 1.], [4., 1.], [4., 2.], [3., 2.]]), 1.);
    }

    #[test]
    fn disjoint_concave_notch_and_vertical_tangency() {
        let poly = [
            [0., 0.],
            [6., 0.],
            [6., 6.],
            [4., 6.],
            [4., 1.],
            [2., 1.],
            [2., 6.],
            [0., 6.],
        ];
        let r = Rect {
            lo: [2.5, 2.],
            hi: [3.5, 3.],
        };
        assert_eq!(r.distance(&poly), 0.5);
        assert_eq!(
            Rect {
                lo: [2., 2.],
                hi: [3.5, 3.]
            }
            .distance(&poly),
            0.
        );
    }
}
