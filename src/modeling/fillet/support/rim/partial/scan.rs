use super::*;
pub(super) struct Scan {
    c: Circle,
    wall: bool,
    data: ArcData,
    first: Option<(f64, Stop)>,
    approx: bool,
}
impl Scan {
    pub(super) fn new(c: Circle, w: Window, wall: bool, travel: P2) -> Self {
        let first = if wall {
            c.apex()
        } else if c.expands {
            None
        } else {
            Some((
                c.radius,
                Stop {
                    key: None,
                    index: None,
                    inner: None,
                    point: c.center,
                    kind: "axis",
                },
            ))
        };
        Self {
            c,
            wall,
            data: ArcData {
                window: w,
                travel,
                blocked: Default::default(),
            },
            first,
            approx: false,
        }
    }
    pub(super) fn finish(self, face: i32, index: Option<i32>, holes: Option<usize>) -> Result<Rim> {
        let (width, stop) = self
            .first
            .context("No measurable boundary within the arc sector")?;
        ensure!(
            width.is_finite() && width >= 0.,
            "Invalid arc support depth"
        );
        Ok(Rim {
            circle: self.c,
            face,
            index,
            holes,
            wall: self.wall,
            convex: false,
            width,
            stop,
            approx: self.approx,
            arc: Some(Box::new(self.data)),
        })
    }
    fn offer(&mut self, depth: f64, point: P3, stop: Stop) {
        if self.first.is_none_or(|(width, _)| depth < width) {
            self.first = Some((depth.max(0.), Stop { point, ..stop }));
        }
    }
    fn block(&mut self, range: P2, depth: f64) {
        if range[1] - range[0] <= ANG {
            return;
        }
        for (i, &travel) in self.data.travel.iter().enumerate() {
            if depth <= travel + EPS && (i == 0 || travel != self.data.travel[0]) {
                self.data.blocked[i].push(range);
            }
        }
    }
    pub(super) fn coaxial(&mut self, depth: f64, other: Option<Window>, stop: Stop) {
        if depth <= EPS {
            return;
        }
        let w = self.data.window;
        let (start, len) = match other {
            None => (0., TAU),
            Some(q) => (
                w.angle(if dot(w.normal, q.normal) > 0. {
                    q.start
                } else {
                    q.ray(q.span)
                }),
                q.span,
            ),
        };
        for lo in [start, start - TAU] {
            let a = lo.max(0.);
            let b = (lo + len).min(w.span);
            if b - a <= ANG {
                continue;
            }
            let (o, r) = self.c.section(depth);
            self.offer(
                depth,
                add(o, mul(w.ray((a + b) * 0.5), r)),
                Stop {
                    kind: if other.is_none() { "circle" } else { "arc" },
                    ..stop
                },
            );
            self.block([a, b], depth);
        }
    }
    pub(super) fn boundary(&mut self, e: &Boundary) -> Result<()> {
        let stop = Stop {
            key: Some(e.key),
            index: e.index,
            inner: Some(e.inner),
            point: self.c.center,
            kind: "line",
        };
        match &e.shape {
            Shape::Line(pts) => self.segment(*pts, 0., stop),
            Shape::Strokes(pts) => {
                ensure!(pts.len() > 1, "Missing planar strokes");
                for p in pts.windows(2) {
                    self.segment([p[0], p[1]], SAG, stop)
                }
            }
            Shape::Circle(o, r) => self.circle(
                *o,
                *r,
                Stop {
                    kind: "circle",
                    ..stop
                },
            ),
        }
        Ok(())
    }
    fn radial(&self, p: P3) -> P3 {
        let v = sub(p, self.c.center);
        sub(v, mul(self.c.axial, dot(v, self.c.axial)))
    }
    fn depth(&self, p: P3) -> f64 {
        if self.wall {
            dot(sub(p, self.c.center), self.c.axial) / self.c.tilt.cos()
        } else {
            self.c.sign() * (distance(p, self.c.center) - self.c.radius)
        }
    }
    // Each piece is monotone in angle and travel. Split at every sector
    // ray and requested offset first so that projecting it never bridges
    // disjoint angular spans or takes the long way round across zero.
    fn piece(&mut self, p: [P3; 3], sag: f64, stop: Stop) {
        let w = self.data.window;
        let [a, m, b] = p;
        let theta = w.angle(sub(m, self.c.center));
        if theta <= ANG || theta >= w.span - ANG {
            return;
        }
        let err = if self.wall {
            sag / self.c.tilt.cos()
        } else {
            sag
        };
        let mid = self.depth(m);
        if mid <= 0. {
            return;
        }
        let (da, db) = (self.depth(a), self.depth(b));
        let (d, q) = if da < db { (da, a) } else { (db, b) };
        self.offer((d - err).max(0.), q, stop);
        if mid > self.data.travel[1] + err + EPS {
            return;
        }
        let unwrap = |p| theta + (w.angle(sub(p, self.c.center)) - theta + PI).rem_euclid(TAU) - PI;
        let (x, y) = (unwrap(a), unwrap(b));
        let r = norm(self.radial(a)).min(norm(self.radial(b)));
        let pad = if sag == 0. {
            0.
        } else if r <= sag {
            PI
        } else {
            (sag / r).asin()
        };
        self.block(
            [(x.min(y) - pad).max(0.), (x.max(y) + pad).min(w.span)],
            mid - err,
        );
    }
    fn offsets(&self, sag: f64) -> [f64; 3] {
        [0., self.data.travel[0] + sag, self.data.travel[1] + sag]
    }
    pub(super) fn segment(&mut self, [a, b]: [P3; 2], sag: f64, mut stop: Stop) {
        if sag > 0. {
            self.approx = true;
            stop.kind = "curve_bound";
        }
        let w = self.data.window;
        let x = self.radial(a);
        let u = sub(self.radial(b), x);
        let d = sub(b, a);
        let mut cuts = vec![0., 1.];
        let mut split = |t: f64| {
            if t > 0. && t < 1. {
                cuts.push(t)
            }
        };
        for v in [w.start, w.ray(w.span)] {
            let n = cross(w.normal, v);
            let den = dot(n, u);
            if den.abs() > 1e-14 {
                split(-dot(n, x) / den)
            }
        }
        let n = dot(u, u);
        if n > 1e-24 {
            let center = -dot(x, u) / n;
            split(center);
            if !self.wall {
                let near = norm(add(x, mul(u, center)));
                for travel in self.offsets(sag) {
                    let r = self.c.radius + self.c.sign() * travel;
                    if r >= near {
                        let h = (((r - near) * (r + near)) / n).sqrt();
                        split(center - h);
                        split(center + h);
                    }
                }
            }
        }
        if self.wall {
            let delta = dot(d, self.c.axial);
            if delta.abs() > 1e-14 {
                for travel in self.offsets(sag / self.c.tilt.cos()) {
                    split(
                        (travel * self.c.tilt.cos() - dot(sub(a, self.c.center), self.c.axial))
                            / delta,
                    )
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        for v in cuts.windows(2) {
            if v[1] - v[0] > 1e-12 {
                self.piece(
                    [v[0], v[0].midpoint(v[1]), v[1]].map(|t| add(a, mul(d, t))),
                    sag,
                    stop,
                );
            }
        }
    }
    fn circle(&mut self, o: P3, r: f64, stop: Stop) {
        let w = self.data.window;
        let d = distance(self.c.center, o);
        if d < EPS {
            let depth = self.c.sign() * (r - self.c.radius);
            if depth > EPS {
                self.offer(depth, add(o, mul(w.ray(w.span / 2.), r)), stop);
                self.block([0., w.span], depth);
            }
            return;
        }
        let x = mul(sub(o, self.c.center), 1. / d);
        let y = cross(w.normal, x);
        let mut cuts = vec![0., PI / 2., PI, PI * 1.5, TAU];
        // Azimuth extrema and radial travel crossings.
        let mut roots = |value: f64| {
            if value.abs() <= 1. {
                let a = value.acos();
                cuts.extend([a, TAU - a]);
            }
        };
        roots(-r / d);
        for travel in self.offsets(0.) {
            let rr = self.c.radius + self.c.sign() * travel;
            if rr >= 0. {
                roots((rr * rr - d * d - r * r) / (2. * d * r));
            }
        }
        for v in [w.start, w.ray(w.span)] {
            let phi = dot(v, y).atan2(dot(v, x));
            let s = d * phi.sin() / r;
            if s.abs() <= 1. {
                for theta in [s.asin(), PI - s.asin()] {
                    cuts.push((phi + theta).rem_euclid(TAU));
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        for v in cuts.windows(2) {
            if v[1] - v[0] > 1e-12 {
                self.piece(
                    [v[0], v[0].midpoint(v[1]), v[1]]
                        .map(|t| add(o, mul(add(mul(x, t.cos()), mul(y, t.sin())), r))),
                    0.,
                    stop,
                );
            }
        }
    }
}
