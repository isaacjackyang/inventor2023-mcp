//! Integer translations preserve pixels. Similarity mode uses bilinear sampling.
//! Both modes inspect unmatched pixels independently of masks.
mod similarity;
use super::*;

#[derive(Deserialize, serde::Serialize, JsonSchema)]
#[serde(untagged, deny_unknown_fields)]
pub(super) enum Alignment {
    Integer(Integer),
    Similarity { similarity: similarity::Similarity },
}
#[derive(Deserialize, serde::Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(super) struct Integer {
    /// Search every integer translation within +/- this many pixels per axis (1..64).
    max_shift_px: u32,
    /// Stable reference patch [left,top,width,height]. Must have a full search margin. Default: whole safe interior.
    anchor: Option<[u32; 4]>,
}
#[derive(Deserialize, serde::Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(super) struct Watch {
    /// User-assigned feature label, e.g. MountHole1. Not an Inventor topology ID.
    name: String,
    /// Reference pixels [left,top,width,height].
    rect: [u32; 4],
    /// Optional local pass limit in percent, independent of the overall limit.
    allowed_percent: Option<f64>,
}

fn rect([x, y, dx, dy]: [u32; 4], w: usize, h: usize) -> Result<[usize; 4]> {
    let [x, y, dx, dy] = [x, y, dx, dy].map(|v| v as usize);
    ensure!(
        dx > 0 && dy > 0 && x + dx <= w && y + dy <= h,
        "Invalid reference rectangle"
    );
    Ok([x, y, dx, dy])
}
impl Integer {
    fn patch(&self, w: usize, h: usize) -> Result<[usize; 4]> {
        let r = self.max_shift_px as usize;
        ensure!(
            (1..=64).contains(&r) && w > 2 * r && h > 2 * r,
            "Search radius must be 1..64 and smaller than both half-dimensions"
        );
        let Some(area) = self.anchor else {
            return Ok([r, r, w - 2 * r, h - 2 * r]);
        };
        let [x, y, dx, dy] = rect(area, w, h)?;
        ensure!(
            x >= r && y >= r && x + dx + r <= w && y + dy + r <= h,
            "Anchor is too close to the frame for this search radius"
        );
        Ok([x, y, dx, dy])
    }
}
pub(super) fn validate(w: usize, h: usize, opt: &VisualOptions, marks: &[Mark]) -> Result<()> {
    if let Some(config) = &opt.alignment {
        match config {
            Alignment::Integer(cfg) => {
                cfg.patch(w, h)?;
            }
            Alignment::Similarity { similarity } => similarity.validate(w, h)?,
        }
    }
    if let Some(watches) = &opt.watch {
        ensure!(
            (1..=32).contains(&watches.len()),
            "Provide 1..32 labeled rectangles"
        );
        let mut total = 0;
        let mut labels = HashSet::new();
        for v in watches {
            check::label(&v.name)?;
            ensure!(
                labels.insert(v.name.to_lowercase()),
                "Duplicate watch label {}",
                v.name
            );
            ensure!(
                v.allowed_percent.is_none_or(|a| (0.0..=100.).contains(&a)),
                "Invalid watch limit"
            );
            let [x, y, dx, dy] = rect(v.rect, w, h)?;
            total += dx * dy;
            ensure!(total <= 16_777_216, "Watch area budget exceeded");
            ensure!(
                (y..y + dy).any(|r| marks[r * w + x..r * w + x + dx].contains(&Mark::Same)),
                "Watch {} is fully masked",
                v.name
            );
        }
    }
    Ok(())
}
fn delta(a: [u8; 3], b: [u8; 3]) -> u8 {
    a[0].abs_diff(b[0])
        .max(a[1].abs_diff(b[1]))
        .max(a[2].abs_diff(b[2]))
}
fn background(a: &View, b: &View, opt: Option<&VisualOptions>) -> Option<[u8; 3]> {
    if let Some(rgb) = opt.and_then(|o| o.background_rgb) {
        return Some(rgb);
    }
    let rgb = a.rgb[0];
    [0, a.w - 1, (a.h - 1) * a.w, a.w * a.h - 1]
        .iter()
        .all(|&k| a.rgb[k] == rgb && b.rgb[k] == rgb)
        .then_some(rgb)
}
pub(super) struct Registration {
    shift: [isize; 2],
    mapping: Option<similarity::Map>,
    pub(super) score: Value,
    pub(super) background: Option<[u8; 3]>,
}
impl Registration {
    pub(super) fn current_point(&self, [x, y]: P2) -> P2 {
        match self.mapping {
            Some(map) => map.at(x, y),
            None => [x + self.shift[0] as f64, y + self.shift[1] as f64],
        }
    }
    pub(super) fn find(
        a: &View,
        b: &View,
        marks: &[Mark],
        opt: Option<&VisualOptions>,
    ) -> Result<Self> {
        let background = background(a, b, opt);
        let Some(cfg) = opt.and_then(|v| v.alignment.as_ref()) else {
            return Ok(Self {
                shift: [0, 0],
                mapping: None,
                score: Value::Null,
                background,
            });
        };
        let cfg = match cfg {
            Alignment::Integer(t) => t,
            Alignment::Similarity { similarity } => {
                let (map, score) = similarity.estimate(a, b, marks)?;
                return Ok(Self {
                    shift: [0; 2],
                    mapping: Some(map),
                    score,
                    background,
                });
            }
        };
        let [x, y, dx, dy] = cfg.patch(a.w, a.h)?;
        let mut samples = Vec::new();
        for row in y..y + dy {
            for k in row * a.w + x..row * a.w + x + dx {
                if marks[k] == Mark::Same
                    && [k - 1, k + 1, k - a.w, k + a.w]
                        .iter()
                        .any(|&j| marks[j] == Mark::Same && delta(a.rgb[j], a.rgb[k]) >= 12)
                {
                    samples.push(k as u32);
                }
            }
        }
        ensure!(
            samples.len() >= 16,
            "Too few stable edges to register. Choose a larger or more detailed reference patch"
        );
        let count = samples.len().min(1024);
        // Equal ranks for reproducible sampling. Every candidate uses these same reference points.
        let points = (0..count)
            .map(|i| samples[((2 * i + 1) * samples.len()) / (2 * count)] as usize)
            .collect::<Vec<_>>();
        let r = cfg.max_shift_px as isize;
        let mut best = u64::MAX;
        let mut second = best;
        let mut shift = [0, 0];
        let mut support = 0;
        for j in -r..=r {
            for i in -r..=r {
                let offset = j * (a.w as isize) + i;
                let mut loss = 0;
                let mut matches = 0;
                for &k in &points {
                    let error = delta(a.rgb[k], b.rgb[k.wrapping_add_signed(offset)]);
                    loss += u64::from(error.min(64));
                    matches += usize::from(error <= 8);
                    if loss >= second {
                        break;
                    }
                }
                if loss < best {
                    second = best;
                    best = loss;
                    shift = [i, j];
                    support = matches;
                } else {
                    second = second.min(loss);
                }
            }
        }
        ensure!(
            2 * (second - best) >= count as u64,
            "Ambiguous translation. Select an asymmetric stable anchor or reduce the search radius"
        );
        ensure!(
            10 * support >= 7 * count,
            "Low alignment support ({support}/{count}). Check for rotation, zoom or a changed anchor"
        );
        let score = json!({"shift_px":shift,"reference_patch":[x,y,dx,dy],"samples":count,"matched_samples":support,
           "max_shift_px":r,"mean_capped_error":best as f64/count as f64,"runner_up_gap":(second-best) as f64/count as f64,
           "direction":"current point = reference point + shift_px, right and down positive"});
        Ok(Self {
            shift,
            mapping: None,
            score,
            background,
        })
    }
    pub(super) fn pixel(&self, k: usize, img: &View) -> Option<[u8; 3]> {
        if let Some(m) = self.mapping {
            return m.pixel(k, img);
        }
        let (w, h) = (img.w, img.h);
        let [dx, dy] = self.shift;
        let x = (k % w).wrapping_add_signed(dx);
        let y = (k / w).wrapping_add_signed(dy);
        if x < w && y < h {
            Some(img.rgb[y * w + x])
        } else {
            None
        }
    }
    fn border(&self, image: &View, sign: isize, tolerance: u8) -> Value {
        let [dx, dy] = self.shift.map(|v| v * sign);
        let map = self.mapping.map(|m| if sign < 0 { m.inverse() } else { m });
        let mut outside = 0;
        let mut non_background = 0;
        let mut first = None;
        let (w, h) = (image.w, image.h);
        for (i, c) in image.rgb.iter().enumerate() {
            let x = i % w;
            let y = i / w;
            if map.map_or_else(
                || x.wrapping_add_signed(dx) >= w || y.wrapping_add_signed(dy) >= h,
                |m| m.point(i, w, h).is_none(),
            ) {
                outside += 1;
                if self.background.is_some_and(|bg| delta(*c, bg) > tolerance) {
                    non_background += 1;
                    first.get_or_insert([x, y]);
                }
            }
        }
        json!({"pixels":outside,"non_background":self.background.map(|_|non_background),"first_non_background":first,
               "verified":outside==0||(self.background.is_some()&&non_background==0)})
    }
    pub(super) fn annotate(
        &self,
        a: &View,
        b: &View,
        marks: &[Mark],
        opt: Option<&VisualOptions>,
        report: &mut Value,
    ) -> Result<()> {
        let tolerance = opt.and_then(|v| v.channel_tolerance).unwrap_or(0);
        let mut pass = report["pass"] == true;
        if !self.score.is_null() {
            let mut info = self.score.clone();
            let left = self.border(a, 1, tolerance);
            let right = self.border(b, -1, tolerance);
            let ok = left["verified"] == true && right["verified"] == true;
            pass &= ok;
            info["reference_border"] = left;
            info["current_border"] = right;
            info["borders_verified"] = json!(ok);
            info["background_rgb"] = json!(self.background);
            report["alignment"] = info;
            report["legend"] = json!(
                "Red: changed. Blue: masked. Amber: outside current frame. Gray: within tolerance. A cropped or unverifiable border fails the check."
            );
        }
        if let Some(watch) = opt.and_then(|v| v.watch.as_ref()) {
            let mut results = Vec::new();
            for v in watch {
                let [x, y, dx, dy] = rect(v.rect, a.w, a.h)?;
                let mut n = 0usize;
                let mut changes = 0usize;
                let mut clipped = 0usize;
                let mut counts = [0usize; 4];
                let mut bounds = [a.w, a.h, 0, 0];
                for row in y..y + dy {
                    for col in x..x + dx {
                        let k = row * a.w + col;
                        match marks[k] {
                            Mark::Ignore => continue,
                            Mark::Outside => {
                                clipped += 1;
                                continue;
                            }
                            Mark::Same => {
                                n += 1;
                                continue;
                            }
                            Mark::Changed => {}
                        }
                        n += 1;
                        changes += 1;
                        bounds[0] = bounds[0].min(col);
                        bounds[1] = bounds[1].min(row);
                        bounds[2] = bounds[2].max(col);
                        bounds[3] = bounds[3].max(row);
                        let rgb = self.pixel(k, b).context("Missing aligned point")?;
                        let class = match self.background {
                            Some(bg)
                                if delta(a.rgb[k], bg) <= tolerance
                                    && delta(rgb, bg) > tolerance =>
                            {
                                0
                            }
                            Some(bg)
                                if delta(a.rgb[k], bg) > tolerance
                                    && delta(rgb, bg) <= tolerance =>
                            {
                                1
                            }
                            Some(_) => 2,
                            None => 3,
                        };
                        counts[class] += 1;
                    }
                }
                let percent = (n > 0).then(|| changes as f64 * 100. / n as f64);
                let ok = clipped == 0
                    && percent
                        .is_some_and(|pct| v.allowed_percent.is_none_or(|limit| pct <= limit));
                pass &= ok;
                let [l, t, r, bottom] = bounds;
                results.push(json!({"name":v.name,"rect":v.rect,"changed_pixels":changes,"compared_pixels":n,"outside_pixels":clipped,
                    "changed_rect":(changes>0).then(||[l,t,r-l+1,bottom-t+1]),"changed_percent":percent,
                    "allowed_percent":v.allowed_percent,"pass":ok,"background_to_foreground":counts[0],"foreground_to_background":counts[1],
                    "other_color_changes":counts[2],"unclassified":counts[3]}));
            }
            report["watch"] = json!(results);
            report["background_rgb"] = json!(self.background);
            report["watch_scope"] = json!(
                "User-labeled reference rectangles. Pixel transitions only. Overlapping rectangles are evaluated independently."
            );
        }
        report["pass"] = json!(pass);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture(dx: isize, dy: isize) -> View {
        let mut v = View {
            w: 72,
            h: 56,
            rgb: vec![[255; 3]; 72 * 56],
            source: Value::Null,
            raw: vec![],
        };
        for y in 17..34 {
            for x in 21..45 {
                if x < 30 || y < 21 || ((x - 33) * (x - 33) + (y - 25) * (y - 25) < 17) {
                    let (i, j) = ((x + dx) as usize, (y + dy) as usize);
                    v.rgb[j * v.w + i] = [25, 120, 40];
                }
            }
        }
        v
    }
    fn options() -> VisualOptions {
        serde_json::from_value(json!({"alignment":{"max_shift_px":8},"watch":[{"name":"Pocket","rect":[28,20,10,12],"allowed_percent":0.}],"allowed_percent":1})).unwrap()
    }
    #[test]
    fn shift_watch_and_borders() -> Result<()> {
        let a = fixture(0, 0);
        let mut b = fixture(-8, 5);
        let opt = options();
        let check = |v: &View| difference(&a, v, Some(&opt)).map(|r| r.0);
        let r = check(&b)?;
        assert_eq!(r["alignment"]["shift_px"], json!([-8, 5]));
        assert_eq!(r["changed_pixels"], 0);
        assert_eq!(r["pass"], true);
        b.rgb[30 * 72 + 25] = [255; 3];
        let r = check(&b)?;
        assert_eq!(r["changed_pixels"], 1);
        assert_eq!(r["watch"][0]["foreground_to_background"], 1);
        assert_eq!(r["watch"][0]["changed_rect"], json!([33, 25, 1, 1]));
        assert_eq!(r["pass"], false);
        b.rgb[30 * 72 + 25] = [25, 120, 40];
        b.rgb[2 * 72 + 4] = [1; 3];
        let r = check(&b)?;
        assert_eq!(r["alignment"]["current_border"]["non_background"], 1);
        assert_eq!(r["pass"], false);
        Ok(())
    }
    #[test]
    fn reject_uncertain_registration_and_invalid_watches() {
        let a = fixture(0, 0);
        let mut b = fixture(0, 0);
        b.rgb.fill([255; 3]);
        assert!(difference(&b, &b, Some(&options())).is_err());
        for (i, p) in b.rgb.iter_mut().enumerate() {
            if (i / 3) % 2 == 0 {
                *p = [0; 3];
            }
        }
        assert!(difference(&b, &b, Some(&options())).is_err());
        let label = json!({"name":"Seat","rect":[1,1,5,5]});
        for bad in [
            json!({"alignment":{"max_shift_px":0}}),
            json!({"alignment":{"max_shift_px":65}}),
            json!({"alignment":{"max_shift_px":5,"anchor":[0,0,4,4]}}),
            json!({"watch":[label,label]}),
            json!({"watch":[label],"ignore":[[1,1,8,8]]}),
            json!({"watch":[{"name":"Seat","rect":[1,1,90,5]}]}),
        ] {
            let opt = serde_json::from_value(bad).unwrap();
            assert!(difference(&a, &a, Some(&opt)).is_err());
        }
    }
}
