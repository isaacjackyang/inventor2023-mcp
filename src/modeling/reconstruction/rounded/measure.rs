use super::*;
pub(super) struct Stats {
    pub volume: f64,
    pub area: f64,
    pub side_area: f64,
    pub centroid: P3,
    pub bounds: Value,
    pub removed: f64,
}
#[derive(Clone, Copy)]
struct Section {
    area: f64,
    arc: f64,
    width: f64,
    xmoment: f64,
}
// Integrate a disk sliced by x=d. For a centered slot, only the two
// opposite caps survive. For a flat, remove one cap.
fn disk(r: f64, cut: Cut) -> Section {
    let area = PI * r * r;
    let arc = TAU * r;
    if matches!(cut, Cut::None) {
        return Section {
            area,
            arc,
            width: 0.,
            xmoment: 0.,
        };
    }
    let d = cut.span();
    let y = ((r - d) * (r + d)).max(0.).sqrt();
    let t = y.atan2(d);
    let cap = r * r * t - d * y;
    if matches!(cut, Cut::Flat { .. }) {
        Section {
            area: area - cap,
            arc: arc - 2. * r * t,
            width: 2. * y,
            xmoment: -2. * y.powi(3) / 3.,
        }
    } else {
        Section {
            area: 2. * cap,
            arc: 4. * r * t,
            width: 4. * y,
            xmoment: 0.,
        }
    }
}
fn eval(s: Segment, t: f64) -> (P2, P2) {
    if let Some(a) = s.arc {
        let u = a.start_rad + t * a.sweep_rad;
        let dr = a.disk.radius * a.sweep_rad;
        (a.point(u), [-dr * u.sin(), dr * u.cos()])
    } else {
        let d = [s.end[0] - s.start[0], s.end[1] - s.start[1]];
        ([s.start[0] + t * d[0], s.start[1] + t * d[1]], d)
    }
}
fn at(s: Segment, i: usize, q: f64) -> f64 {
    let (mut lo, mut hi) = (0., 1.);
    for _ in 0..60 {
        let mid = (lo + hi) * 0.5;
        if (eval(s, mid).0[i] < q) == (s.start[i] < s.end[i]) {
            lo = mid
        } else {
            hi = mid
        }
    }
    (lo + hi) * 0.5
}
#[derive(Clone, Copy)]
struct Piece {
    edge: Segment,
    lo: f64,
    hi: f64,
    cut: Cut,
    sx: f64,
    sz: f64,
}
impl Piece {
    fn integrals(self) -> Result<[f64; 6]> {
        // A half-cosine parameter keeps tangent contact integrable at
        // either endpoint. Refine independently on each side of a trim.
        let mut prev = [f64::INFINITY; 6];
        for n in [16, 32, 64, 128, 256, 512, 1024, 2048, 4096] {
            let mut sum = [0.; 6];
            for i in 1..n {
                let u = i as f64 * PI / n as f64;
                let t = self.lo + (self.hi - self.lo) * (1. - u.cos()) / 2.;
                let ([z, r], [dz, dr]) = eval(self.edge, t);
                let d = disk(r, self.cut);
                let ds = (dz * self.sz).hypot(dr * self.sx);
                let weight =
                    (if i % 2 == 0 { 2. } else { 4. }) * u.sin() * (self.hi - self.lo) * PI
                        / (6. * n as f64);
                let dv = -dz * d.area;
                let values = [
                    dv,
                    dv * z,
                    -dz * d.xmoment,
                    (d.arc * ds - dz * self.sz * d.width) * self.sx,
                    -dz * (PI * r * r - d.area),
                    -dz * self.sz * d.width * self.sx,
                ];
                for k in 0..6 {
                    sum[k] += weight * values[k]
                }
            }
            if (0..6).all(|k| (prev[k] - sum[k]).abs() < 1e-9 + sum[k].abs() * 1e-10) {
                return Ok(sum);
            }
            prev = sum
        }
        bail!("Rounded profile integral did not converge")
    }
    fn support(self, dir: P3) -> f64 {
        let [u, v, w] = dir;
        let n = u.hypot(v);
        let d = self.cut.span();
        let value = |t| {
            let [z, r] = eval(self.edge, t).0;
            let radial = match self.cut {
                Cut::Flat { .. } if u * r > n * d => {
                    u * d + v.abs() * ((r - d) * (r + d)).max(0.).sqrt()
                }
                Cut::Slot { .. } if u.abs() * r < n * d => {
                    u.abs() * d + v.abs() * ((r - d) * (r + d)).max(0.).sqrt()
                }
                _ => r * n,
            };
            w * self.sz * z + self.sx * radial
        };
        // The section is monotone on each piece. Bracket the projected
        // extrema, including those on the clipping line.
        let mut peak = value(self.lo).max(value(self.hi));
        for i in 0..8 {
            let mut a = self.lo + (self.hi - self.lo) * i as f64 / 8.;
            let mut b = a + (self.hi - self.lo) / 8.;
            for _ in 0..56 {
                let x = a + (b - a) / 3.;
                let y = b - (b - a) / 3.;
                if value(x) < value(y) { a = x } else { b = y }
            }
            peak = peak.max(value((a + b) / 2.))
        }
        peak
    }
}
pub(super) fn compute(profile: &Profile, cut: Cut, origin: P3, sx: f64, sz: f64) -> Result<Stats> {
    let z = profile.frame.z;
    let x = cut.normal(profile.frame.x);
    let y = cross(z, x);
    let mut total = [0.; 6];
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    let mut floor_area = None;
    let mut intact = false;
    for &edge in &profile.path {
        let [a, ra] = edge.start;
        let [b, rb] = edge.end;
        let mut ts = vec![0., 1.];
        if let Cut::Slot { floor_mm, .. } = cut {
            if (a - floor_mm).abs() < EPS && ra > EPS {
                bail!("Slot floor coincides with a profile corner")
            }
            if (a - floor_mm) * (b - floor_mm) < 0. {
                let t = at(edge, 0, floor_mm);
                let r = eval(edge, t).0[1];
                if r > EPS {
                    ensure!(
                        b < a && r > cut.span() + EPS && floor_area.is_none(),
                        "Slot floor must be in solid stock"
                    );
                    floor_area = Some(PI * r * r - disk(r, cut).area);
                }
                ts.push(t)
            }
        }
        if (ra - cut.span()) * (rb - cut.span()) < 0. {
            ts.push(at(edge, 1, cut.span()))
        }
        ts.sort_by(f64::total_cmp);
        for interval in ts.windows(2) {
            let (lo, hi) = (interval[0], interval[1]);
            if hi - lo < 1e-12 {
                continue;
            }
            let [height, r] = eval(edge, (lo + hi) / 2.).0;
            let active = if cut.active(height) { cut } else { Cut::None };
            if b > a + EPS && r > EPS {
                match active {
                    Cut::Flat { offset_mm, .. } => ensure!(
                        ra.max(rb) < offset_mm - EPS,
                        "Flat intersects an internal wall"
                    ),
                    Cut::Slot { .. } => bail!("Slot intersects an internal wall"),
                    _ => (),
                }
            }
            if b < a - EPS && matches!(active, Cut::Slot { .. }) {
                ensure!(
                    eval(edge, lo).0[1].min(eval(edge, hi).0[1]) > cut.span() + EPS,
                    "Slot removes entire outer wall"
                )
            }
            let piece = Piece {
                edge,
                lo,
                hi,
                cut: active,
                sx,
                sz,
            };
            let vals = piece.integrals()?;
            for k in 0..6 {
                total[k] += vals[k]
            }
            if b >= a {
                continue;
            }
            intact |= matches!(active, Cut::None);
            for k in 0..3 {
                let dir = [x[k], y[k], z[k]];
                max[k] = max[k].max(origin[k] + piece.support(dir));
                min[k] = min[k].min(origin[k] - piece.support(mul(dir, -1.)));
            }
        }
    }
    let [volume, mz, mx, mut area, removed, side_area] = total;
    if matches!(cut, Cut::Slot { .. }) {
        ensure!(intact, "No remaining stock under slot");
        area += floor_area.context("Missing slot floor")? * sx * sx;
    }
    ensure!(
        volume > EPS && area > EPS && (matches!(cut, Cut::None) || removed > EPS),
        "Empty machining operation or solid"
    );
    let centroid = add(
        origin,
        add(mul(z, sz * mz / volume), mul(x, sx * mx / volume)),
    );
    Ok(Stats {
        side_area,
        volume: volume * sx * sx * sz,
        centroid,
        area,
        bounds: json!({"min":min,"max":max}),
        removed: removed * sx * sx * sz,
    })
}
