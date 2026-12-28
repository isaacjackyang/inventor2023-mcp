//! Similarity mapping, in pixel-center coordinates (right/down positive).
//! Only the current image is interpolated; the reference masks stay fixed.
use super::*;
#[derive(Deserialize, serde::Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(crate) struct Similarity {
    /// Matched reference/current pixel centers [x,y,u,v]. Supply 3..32 non-collinear pairs for manual calibration. Omit for automatic matching.
    pub(in crate::modeling::visual) pairs: Option<Vec<[f64; 4]>>,
    /// Maximum pair residual in pixels, default 0.75 (explicit pairs only).
    residual_px: Option<f64>,
    /// Stable region [left,top,width,height] in reference coordinates (automatic only).
    anchor: Option<[u32; 4]>,
    /// Auto search ceiling for displacement at frame center (1..64 px per axis, default 24).
    max_shift_px: Option<u32>,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Map {
    a: f64,
    b: f64,
    tx: f64,
    ty: f64,
}
impl Map {
    pub(super) fn at(self, x: f64, y: f64) -> [f64; 2] {
        [
            self.a * x - self.b * y + self.tx,
            self.b * x + self.a * y + self.ty,
        ]
    }
    pub(super) fn inverse(self) -> Self {
        let s = self.a * self.a + self.b * self.b;
        Self {
            a: self.a / s,
            b: -self.b / s,
            tx: -(self.a * self.tx + self.b * self.ty) / s,
            ty: (self.b * self.tx - self.a * self.ty) / s,
        }
    }
    fn scale(self) -> f64 {
        self.a.hypot(self.b)
    }
    fn angle(self) -> f64 {
        self.b.atan2(self.a).to_degrees()
    }
    fn centered(a: f64, b: f64, c: [f64; 2], d: [f64; 2]) -> Self {
        Self {
            a,
            b,
            tx: d[0] - a * c[0] + b * c[1],
            ty: d[1] - b * c[0] - a * c[1],
        }
    }
    fn level(self, k: f64) -> Self {
        // Rebase between grids whose spacing and half-pixel origins differ.
        let o = (k - 1.) * 0.5;
        Self {
            tx: (self.tx + o * (self.a - self.b - 1.)) / k,
            ty: (self.ty + o * (self.a + self.b - 1.)) / k,
            ..self
        }
    }
    pub(super) fn point(self, k: usize, w: usize, h: usize) -> Option<[f64; 2]> {
        let [x, y] = self.at((k % w) as f64, (k / w) as f64);
        let (u, v) = ((w - 1) as f64, (h - 1) as f64);
        if x < -1e-8 || y < -1e-8 || x > u + 1e-8 || y > v + 1e-8 {
            return None;
        }
        Some([x.clamp(0., u), y.clamp(0., v)])
    }
    pub(super) fn pixel(self, k: usize, img: &View) -> Option<[u8; 3]> {
        let [x, y] = self.point(k, img.w, img.h)?;
        let (l, t) = (x as usize, y as usize);
        let (r, b) = ((l + 1).min(img.w - 1), (t + 1).min(img.h - 1));
        let (fx, fy) = (x - l as f64, y - t as f64);
        Some(std::array::from_fn(|i| {
            let line = |j: usize| {
                (1. - fx) * img.rgb[j * img.w + l][i] as f64 + fx * img.rgb[j * img.w + r][i] as f64
            };
            ((1. - fy) * line(t) + fy * line(b)).round() as u8
        }))
    }
}
fn center(w: usize, h: usize) -> [f64; 2] {
    [(w - 1) as f64 * 0.5, (h - 1) as f64 * 0.5]
}
impl Similarity {
    fn fit(&self, pairs: &[[f64; 4]], w: usize, h: usize) -> Result<(Map, Value)> {
        ensure!(
            self.anchor.is_none() && self.max_shift_px.is_none(),
            "Manual pairs cannot use automatic search options"
        );
        let n = pairs.len() as f64;
        let limit = self.residual_px.unwrap_or(0.75);
        ensure!(
            (3..=32).contains(&pairs.len()) && (0.0..=4.).contains(&limit),
            "Provide 3..32 pairs and residual_px in 0..4"
        );
        let mut avg = [0.; 4];
        for p in pairs {
            for i in 0..4 {
                ensure!(
                    (0.0..=([w, h][i % 2] - 1) as f64).contains(&p[i]),
                    "Landmark outside image"
                );
                avg[i] += p[i] / n;
            }
        }
        let [mut xx, mut xy, mut yy, mut dot, mut cross] = [0.; 5];
        for p in pairs {
            let [x, y, u, v] = std::array::from_fn(|i| p[i] - avg[i]);
            xx += x * x;
            xy += x * y;
            yy += y * y;
            dot += x * u + y * v;
            cross += x * v - y * u;
        }
        let s = xx + yy;
        ensure!(
            s >= n * 4. && xx * yy - xy * xy > 1e-5 * s * s,
            "Landmarks need non-collinear spatial spread"
        );
        let map = Map::centered(dot / s, cross / s, [avg[0], avg[1]], [avg[2], avg[3]]);
        ensure!(
            (0.25..=4.).contains(&map.scale()),
            "Manual scale must be 0.25..4"
        );
        let errors = pairs
            .iter()
            .map(|&[x, y, u, v]| {
                let [i, j] = map.at(x, y);
                (i - u).hypot(j - v)
            })
            .collect::<Vec<_>>();
        let peak = errors.iter().copied().fold(0., f64::max);
        ensure!(
            peak <= limit + 1e-8,
            "Inconsistent landmark pairs, maximum residual {peak} px"
        );
        Ok((
            map,
            json!({"mode":"landmarks","pair_residuals_px":errors,"peak_residual_px":peak}),
        ))
    }
    pub(super) fn validate(&self, w: usize, h: usize) -> Result<()> {
        if let Some(p) = &self.pairs {
            self.fit(p, w, h)?;
        } else {
            ensure!(
                self.residual_px.is_none()
                    && (1..=64).contains(&self.max_shift_px.unwrap_or(24))
                    && w.min(h) >= 32,
                "Automatic matching requires at least 32x32 pixels, max_shift_px in 1..64 and no residual_px"
            );
            if let Some(anchor) = self.anchor {
                super::rect(anchor, w, h)?;
            }
        }
        Ok(())
    }
    pub(super) fn estimate(&self, a: &View, b: &View, marks: &[Mark]) -> Result<(Map, Value)> {
        let (map, mut out) = if let Some(p) = &self.pairs {
            self.fit(p, a.w, a.h)?
        } else {
            self.auto(a, b, marks)?
        };
        let c = center(a.w, a.h);
        let [x, y] = map.at(c[0], c[1]);
        out["matrix"] = json!([[map.a, -map.b, map.tx], [map.b, map.a, map.ty]]);
        out["scale"] = json!(map.scale());
        out["clockwise_deg"] = json!(map.angle());
        out["center_shift_px"] = json!([x - c[0], y - c[1]]);
        out["direction"] = json!(
            "Current pixel center = matrix times [reference x,y,1]. Top-left center (0,0), right and down positive. Bilinear RGB, rounded to nearest. Resampling can obscure small details."
        );
        Ok((map, out))
    }
}

struct Level {
    w: usize,
    h: usize,
    pixels: Vec<f32>,
    valid: Vec<bool>,
}
impl Level {
    fn new(img: &View) -> Self {
        let mut level = Self {
            w: img.w,
            h: img.h,
            pixels: img
                .rgb
                .iter()
                .map(|&[r, g, b]| 0.299 * r as f32 + 0.587 * g as f32 + 0.114 * b as f32)
                .collect(),
            valid: Vec::new(),
        };
        level.suppress_outlines(img);
        level
    }

    // Preselection can draw a saturated stroke across the actual boundary
    // and tint its interior. Align the two shoulders' transition at the
    // stroke centre, not at the stronger (usually outer) contrast peak.
    // Work only in the registration pyramid: all reported RGB changes
    // still use the original image, including the highlight itself.
    fn suppress_outlines(&mut self, img: &View) {
        let chroma = |p: [u8; 3]| p[0].max(p[1]).max(p[2]) - p[0].min(p[1]).min(p[2]);
        let saturation: Vec<_> = img.rgb.iter().copied().map(chroma).collect();
        if !saturation.iter().any(|&s| s >= 180) {
            return;
        }
        let coverage = |pixel: [u8; 3], base: [u8; 3], ink: [u8; 3]| -> Option<f32> {
            let v = std::array::from_fn::<_, 3, _>(|i| f32::from(ink[i]) - f32::from(base[i]));
            let d = std::array::from_fn::<_, 3, _>(|i| f32::from(pixel[i]) - f32::from(base[i]));
            let alpha = v.iter().zip(d).map(|(v, d)| v * d).sum::<f32>()
                / v.iter().map(|v| v * v).sum::<f32>();
            ((0.0..=1.05).contains(&alpha) && (0..3).all(|i| (v[i] * alpha - d[i]).abs() <= 12.))
                .then_some(alpha.min(1.))
        };
        let original = self.pixels.clone();
        for (width, height, step, row) in [(img.w, img.h, 1, img.w), (img.h, img.w, img.w, 1)] {
            for y in 0..height {
                let at = |x: usize| y * row + x * step;
                let mut x = 0;
                while x < width {
                    if saturation[at(x)] <= 56 {
                        x += 1;
                        continue;
                    }
                    let start = x;
                    let mut peak = x;
                    while x < width && saturation[at(x)] > 56 {
                        if saturation[at(x)] > saturation[at(peak)] {
                            peak = x;
                        }
                        x += 1;
                    }
                    if start == 0
                        || x == width
                        || !(2..=6).contains(&(x - start))
                        || saturation[at(peak)] < 180
                    {
                        continue;
                    }
                    let (left, right) = (at(start - 1), at(x));
                    let (a, b) = (original[left], original[right]);
                    if (a - b).abs() < 16. {
                        continue;
                    }
                    let ink = img.rgb[at(peak)];
                    let Some(first) = coverage(img.rgb[at(start)], img.rgb[left], ink) else {
                        continue;
                    };
                    let Some(last) = coverage(img.rgb[at(x - 1)], img.rgb[right], ink) else {
                        continue;
                    };
                    if (start + 1..x - 1).any(|k| {
                        img.rgb[at(k)]
                            .iter()
                            .zip(ink)
                            .any(|(&v, c)| v.abs_diff(c) > 12)
                    }) {
                        continue;
                    }
                    let center = ((start + x - 1) as f32 + last - first) * 0.5;
                    for k in start..x {
                        let t = (k as f32 + 0.5 - center).clamp(0., 1.);
                        self.pixels[at(k)] = a + (b - a) * t;
                    }
                }
            }
        }
    }
    fn down(&self) -> Self {
        let (w, h) = (self.w / 2, self.h / 2);
        let mut pixels = Vec::with_capacity(w * h);
        let mut valid = Vec::new();
        for y in 0..h {
            for x in 0..w {
                let k = 2 * (x + y * self.w);
                let ix = [k, k + 1, k + self.w, k + self.w + 1];
                pixels.push(ix.iter().map(|&i| self.pixels[i]).sum::<f32>() * 0.25);
                if !self.valid.is_empty() {
                    valid.push(ix.iter().all(|&i| self.valid[i]));
                }
            }
        }
        Self {
            w,
            h,
            pixels,
            valid,
        }
    }
    fn read(&self, x: f64, y: f64) -> Option<f64> {
        if x < 0. || y < 0. || x >= (self.w - 1) as f64 || y >= (self.h - 1) as f64 {
            return None;
        }
        let (l, t) = (x as usize, y as usize);
        let (fx, fy) = (x - l as f64, y - t as f64);
        let line = |k: usize| self.pixels[k] as f64 * (1. - fx) + self.pixels[k + 1] as f64 * fx;
        let i = t * self.w + l;
        Some(line(i) * (1. - fy) + line(i + self.w) * fy)
    }
    fn edges(&self, cap: usize) -> Vec<[f64; 3]> {
        let mut points = Vec::new();
        for y in 1..self.h - 1 {
            for x in 1..self.w - 1 {
                let i = y * self.w + x;
                if self.valid[i]
                    && [i - 1, i + 1, i - self.w, i + self.w]
                        .iter()
                        .all(|&j| self.valid[j])
                    && (self.pixels[i - 1] - self.pixels[i + 1]).abs()
                        + (self.pixels[i - self.w] - self.pixels[i + self.w]).abs()
                        >= 16.
                {
                    points.push(i as u32)
                }
            }
        }
        let n = cap.min(points.len());
        (0..n)
            .map(|j| {
                let k = points[((j * 2 + 1) * points.len()) / (n * 2)] as usize;
                [
                    (k % self.w) as f64,
                    (k / self.w) as f64,
                    self.pixels[k] as f64,
                ]
            })
            .collect()
    }
}
fn score(m: Map, img: &Level, points: &[[f64; 3]]) -> f64 {
    points
        .iter()
        .map(|&[x, y, v]| {
            let [u, t] = m.at(x, y);
            img.read(u, t).map_or(90., |q| (v - q).abs().min(90.))
        })
        .sum::<f64>()
        / points.len() as f64
}

// Four-parameter robust Gauss-Newton step with coordinates scaled by the image span.
fn step(m: Map, img: &Level, points: &[[f64; 3]]) -> Option<[f64; 4]> {
    let mut g = [[0.; 5]; 4];
    let span = img.w.max(img.h) as f64;
    for &[x, y, v] in points {
        let [u, t] = m.at(x, y);
        if u < 1. || t < 1. || u >= (img.w - 2) as f64 || t >= (img.h - 2) as f64 {
            continue;
        }
        let e = v - img.read(u, t)?;
        let dx = (img.read(u + 1., t)? - img.read(u - 1., t)?) * 0.5;
        let dy = (img.read(u, t + 1.)? - img.read(u, t - 1.)?) * 0.5;
        let weight = 1. / (1. + (e / 36.).powi(2));
        let j = [
            (x * dx + y * dy) / span,
            (x * dy - y * dx) / span,
            dx,
            dy,
            e,
        ];
        for (i, row) in g.iter_mut().enumerate() {
            for (p, q) in row.iter_mut().zip(j) {
                *p += weight * j[i] * q
            }
        }
    }
    let peak = (0..4).map(|k| g[k][k]).fold(0., f64::max);
    for i in 0..4 {
        let k = (i..4).max_by(|&a, &b| g[a][i].abs().total_cmp(&g[b][i].abs()))?;
        g.swap(k, i);
        let pivot = g[i][i];
        if pivot.abs() <= peak * 1e-5 {
            return None;
        }
        for x in &mut g[i] {
            *x /= pivot
        }
        let base = g[i];
        for (k, row) in g.iter_mut().enumerate() {
            if i == k {
                continue;
            }
            let f = row[i];
            for (x, v) in row.iter_mut().zip(base) {
                *x -= f * v
            }
        }
    }
    Some([g[0][4] / span, g[1][4] / span, g[2][4], g[3][4]])
}
fn refine(mut m: Map, img: &Level, points: &[[f64; 3]]) -> (f64, Map) {
    let mut current = score(m, img, points);
    for _ in 0..16 {
        let Some([a, b, tx, ty]) = step(m, img, points) else {
            break;
        };
        let mut improved = false;
        for rate in [1., 0.5, 0.25, 0.125] {
            let candidate = Map {
                a: m.a + rate * a,
                b: m.b + rate * b,
                tx: m.tx + rate * tx,
                ty: m.ty + rate * ty,
            };
            let loss = score(candidate, img, points);
            if loss + 1e-6 < current {
                m = candidate;
                current = loss;
                improved = true;
                break;
            }
        }
        if !improved {
            break;
        }
    }
    (current, m)
}
fn discrepancy(a: Map, b: Map, img: &Level) -> f64 {
    let [x, y] = center(img.w, img.h);
    let [u, v] = a.at(x, y);
    let [s, t] = b.at(x, y);
    (u - s).hypot(v - t) + x.hypot(y) * (a.a - b.a).hypot(a.b - b.b)
}
impl Similarity {
    fn auto(&self, a: &View, b: &View, marks: &[Mark]) -> Result<(Map, Value)> {
        let [l, t, w, h] = self
            .anchor
            .map(|r| super::rect(r, a.w, a.h))
            .transpose()?
            .unwrap_or([0, 0, a.w, a.h]);
        let bound = self.max_shift_px.unwrap_or(24) as f64;
        let mut first = Level::new(a);
        first.valid = marks
            .iter()
            .enumerate()
            .map(|(k, v)| {
                *v == Mark::Same
                    && (l..l + w).contains(&(k % a.w))
                    && (t..t + h).contains(&(k / a.w))
            })
            .collect();
        let mut levels = vec![(first, Level::new(b))];
        loop {
            let (p, q) = levels.last().unwrap();
            if p.w.max(p.h) <= 88 || p.w.min(p.h) < 54 || w.min(h) >> (levels.len() - 1) < 48 {
                break;
            }
            levels.push((p.down(), q.down()));
        }
        let (p, q) = levels.last().unwrap();
        let factor = (1usize << (levels.len() - 1)) as f64;
        let spacing = (bound / factor / 10.).max(1.);
        let search = (bound / factor / spacing).ceil() as i32;
        ensure!(
            search <= 10 && p.w.max(p.h) <= 192,
            "Use a larger anchor, smaller shift or landmark pairs"
        );
        let coarse = p.edges(256);
        ensure!(coarse.len() >= 24, "Insufficient unmasked anchor detail");
        let c = center(p.w, p.h);
        let mut trials = Vec::new();
        for i in -5..=5 {
            let (sin, cos) = (3. * i as f64).to_radians().sin_cos();
            for j in -5..=5 {
                let s = 1. + j as f64 * 0.04;
                for y in -search..=search {
                    for x in -search..=search {
                        let map = Map::centered(
                            cos * s,
                            sin * s,
                            c,
                            [c[0] + x as f64 * spacing, c[1] + y as f64 * spacing],
                        );
                        trials.push((score(map, q, &coarse), map));
                    }
                }
            }
        }
        trials.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut picks = Vec::new();
        for (_, m) in trials {
            if picks.iter().all(|&other| discrepancy(other, m, q) > 2.5) {
                picks.push(m);
                if picks.len() == 8 {
                    break;
                }
            }
        }
        for (level, (base, current)) in levels.iter().rev().enumerate() {
            let points = base.edges(3072);
            ensure!(
                points.len() >= 24,
                "Not enough visible edges in the reference patch"
            );
            let mut scores = picks
                .into_iter()
                .map(|m| refine(if level == 0 { m } else { m.level(0.5) }, current, &points))
                .collect::<Vec<_>>();
            scores.sort_by(|a, b| a.0.total_cmp(&b.0));
            picks = Vec::new();
            for (_, m) in scores {
                if picks
                    .iter()
                    .all(|&other| discrepancy(other, m, current) > 0.25)
                {
                    picks.push(m);
                }
            }
        }
        let (base, img) = &levels[0];
        let pts = base.edges(3072);
        let first = picks[0];
        let forward = score(first, img, &pts);
        // A scaled copy is already filtered once. In that case, evaluating the
        // original at current pixel centers avoids estimating edge positions
        // from a twice-interpolated signal. Keep the same unmasked anchor.
        let inv = first.inverse();
        let mut back = Vec::new();
        for &[x, y, _] in &pts {
            let [u, v] = first.at(x, y).map(f64::round);
            if u < 0. || v < 0. || u >= img.w as f64 || v >= img.h as f64 {
                continue;
            }
            let [x, y] = inv.at(u, v);
            if x < 4. || y < 4. || x >= (base.w - 4) as f64 || y >= (base.h - 4) as f64 {
                continue;
            }
            let k = (y as usize - 3) * base.w + (x as usize - 3);
            if (0..8).all(|i| {
                base.valid[k + i * base.w..k + i * base.w + 8]
                    .iter()
                    .all(|&b| b)
            }) {
                back.push([u, v, img.pixels[v as usize * img.w + u as usize] as f64]);
            }
        }
        let mut best = first;
        if back.len() >= 24 && back.len() * 2 >= pts.len() {
            let (reverse, fit) = refine(inv, base, &back);
            let candidate = fit.inverse();
            if reverse < forward
                && discrepancy(first, candidate, img) < 1.
                && score(candidate, img, &pts) <= forward + 6.
            {
                best = candidate;
            }
        }
        let loss = score(best, img, &pts);
        let c = center(a.w, a.h);
        let [x, y] = best.at(c[0], c[1]);
        let shift = (x - c[0]).abs().max((y - c[1]).abs());
        ensure!(
            shift <= bound + 1e-7
                && best.angle().abs() <= 15.
                && (0.8..=1.2).contains(&best.scale()),
            "Transform beyond automatic search limits, use landmark pairs"
        );
        let support = pts
            .iter()
            .filter(|&&[u, v, col]| {
                let [x, y] = best.at(u, v);
                img.read(x, y).is_some_and(|z| (col - z).abs() <= 48.)
            })
            .count();
        ensure!(
            support * 10 >= 6 * pts.len() && loss < 42. && step(best, img, &pts).is_some(),
            "Low alignment support or degenerate anchor"
        );
        let alternate = picks
            .iter()
            .skip(1)
            .find(|&&m| discrepancy(first, m, img) > 1.5)
            .map(|&m| score(m, img, &pts) - forward);
        ensure!(
            alternate.is_none_or(|gap| gap >= 0.5),
            "Ambiguous image registration, specify landmark pairs"
        );
        Ok((
            best,
            json!({"mode":"auto_similarity","reference_patch":[l,t,w,h],"levels":levels.len(),"matched_samples":support,"samples":pts.len(),"mean_capped_luma_error":loss,"runner_up_gap":alternate,"max_shift_px":bound}),
        ))
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn landmark_fit_and_inverse() -> Result<()> {
        let fit: Similarity = serde_json::from_value(
            json!({"pairs":[[2.,3.,19.,5.],[12.,3.,19.,20.],[2.,11.,7.,5.],[12.,11.,7.,20.]],"residual_px":0.}),
        )?;
        let (m, _) = fit.fit(fit.pairs.as_ref().unwrap(), 32, 32)?;
        assert!((m.angle() - 90.).abs() < 1e-9 && (m.scale() - 1.5).abs() < 1e-9);
        for x in [0., 2.75, 14.] {
            let [u, v] = m.at(x, 7.25);
            let [a, b] = m.inverse().at(u, v);
            assert!((x - a).hypot(7.25 - b) < 1e-10);
            let [u2, v2] = m.level(2.).at((x - 0.5) / 2., (7.25 - 0.5) / 2.);
            assert!((u - 2. * u2 - 0.5).hypot(v - 2. * v2 - 0.5) < 1e-10);
        }
        Ok(())
    }
    #[test]
    fn bilinear_sampling_and_clipping() {
        let v = View {
            w: 2,
            h: 2,
            source: Value::Null,
            raw: vec![],
            rgb: vec![[0, 4, 0], [40, 4, 100], [80, 4, 0], [120, 4, 100]],
        };
        let m = Map {
            a: 1.,
            b: 0.,
            tx: 0.25,
            ty: 0.5,
        };
        assert_eq!(m.pixel(0, &v), Some([50, 4, 25]));
        assert_eq!(m.pixel(1, &v), None);
        assert_eq!(m.pixel(2, &v), None);
        assert_eq!(m.inverse().pixel(0, &v), None);
    }
    #[test]
    fn landmark_rejections() {
        for args in [
            json!({"pairs":[[1,2,3,4],[5,6,7,8]]}),
            json!({"pairs":[[1,2,3,4],[5,6,7,8],[8,9,10,11]]}),
            json!({"pairs":[[1,1,20,1],[20,1,1,1],[1,20,20,20]]}),
            json!({"pairs":[[1,1,1,1],[20,1,20,1],[1,20,1,21]],"residual_px":0.1}),
            json!({"pairs":[[1,1,1,1],[20,1,20,1],[1,20,1,90]]}),
            json!({"pairs":[[1,1,1,1],[20,1,20,1],[1,20,1,20]],"max_shift_px":8}),
            json!({"residual_px":1.}),
            json!({"max_shift_px":65}),
        ] {
            let fit: Similarity = serde_json::from_value(args).unwrap();
            assert!(fit.validate(64, 64).is_err());
        }
    }
}
