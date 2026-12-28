//! CAD pixel comparison, optionally registered by integer shift or a subpixel similarity transform.
mod registration;
mod trace;
use super::*;
use automation::save_new;
use references::hash;
use registration::{Alignment, Registration, Watch};
use std::{
    fs::File,
    io::{Cursor, Read},
    path::Path,
};
pub use trace::{VisualTrace, visual_trace};

#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum VisualSource {
    Png {
        path: String,
        sha256: Option<String>,
    },
    Body {
        view: Box<RenderBody>,
    },
    Assembly {
        view: Box<AssemblyView>,
    },
    Plastic {
        view: Box<PlasticView>,
    },
    Viewport {
        document_id: String,
    },
}
request!(VisualBaseline {
    source: VisualSource
});
request!(VisualCompare{
    before:VisualSource,
    after:VisualSource,
    options:Option<VisualOptions>
});
#[derive(Deserialize, serde::Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct VisualOptions {
    /// Count a pixel when any visible RGB channel differs by more than this value. Default 0.
    channel_tolerance: Option<u8>,
    /// Pass if changed pixels do not exceed this percentage of evaluated pixels. Default 0.
    allowed_percent: Option<f64>,
    /// Rectangles [left,top,width,height] from the top left in pixels. Up to 32.
    ignore: Option<Vec<[u32; 4]>>,
    /// Use max_shift_px for pixel-preserving integer translation or similarity for subpixel translation, rotation and scale. Automatic similarity searches +/-15 degrees, 0.8..1.2 scale. Manual mode uses 3..32 landmark pairs.
    #[serde(skip_serializing_if = "Option::is_none")]
    alignment: Option<Alignment>,
    /// Uniform RGB background for checking borders and labeling pixel changes. Defaults to the common color of all eight corners if identical.
    #[serde(skip_serializing_if = "Option::is_none")]
    background_rgb: Option<[u8; 3]>,
    /// Up to 32 named reference regions. Clipped watches fail. Local percent limits can be stricter than the global limit.
    #[serde(skip_serializing_if = "Option::is_none")]
    watch: Option<Vec<Watch>>,
}
const CAP: u64 = 24 * 1024 * 1024;
pub(super) struct View {
    raw: Vec<u8>,
    rgb: Vec<[u8; 3]>,
    w: usize,
    h: usize,
    source: Value,
}
impl View {
    fn file(path: &str, expected: Option<&str>) -> Result<Self> {
        let file = File::open(local(path, &["png"])?)?;
        ensure!(file.metadata()?.is_file(), "Expected a PNG file");
        let mut data = Vec::new();
        file.take(CAP + 1).read_to_end(&mut data)?;
        if let Some(sha) = expected {
            ensure!(hash(&data) == sha, "PNG fingerprint mismatch");
        }
        Self::decode(data, json!({"kind":"png","path":path}))
    }
    fn load(src: VisualSource) -> Result<Self> {
        match src {
            VisualSource::Png { path, sha256 } => Self::file(&path, sha256.as_deref()),
            VisualSource::Body { view } => Self::decode(render(*view)?, json!({"kind":"body"})),
            VisualSource::Plastic { view } => {
                let (meta, bytes) = plastic_view(*view)?;
                Self::decode(bytes, json!({"kind":"plastic","parts":meta["parts"]}))
            }
            VisualSource::Assembly { view } => {
                let (legend, bytes) = render_assembly(*view)?;
                Self::decode(bytes, json!({"kind":"assembly","legend":legend}))
            }
            VisualSource::Viewport { document_id } => {
                let target = Target {
                    document_id: document_id.clone(),
                };
                Self::decode(
                    crate::output::capture(&connect()?, target)?,
                    json!({"kind":"viewport","document_id":document_id}),
                )
            }
        }
    }
    fn decode(raw: Vec<u8>, source: Value) -> Result<Self> {
        ensure!(raw.len() <= CAP as usize, "PNG exceeds 24 MiB");
        let mut d = png::Decoder::new(Cursor::new(&raw));
        d.set_ignore_text_chunk(true);
        d.set_ignore_iccp_chunk(true);
        d.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
        let mut r = d.read_info()?;
        let info = r.info();
        let (w, h) = (info.width as usize, info.height as usize);
        ensure!(
            info.animation_control.is_none(),
            "Animated PNG is not supported"
        );
        ensure!(
            w <= 8192 && h <= 8192 && w * h <= 4_194_304,
            "PNG dimensions exceed limit"
        );
        let mut pixels = vec![0; r.output_buffer_size().context("Invalid PNG dimensions")?];
        let out = r.next_frame(&mut pixels)?;
        r.finish()?;
        ensure!(
            out.bit_depth == png::BitDepth::Eight,
            "Unsupported bit depth"
        );
        let mut rgb = Vec::with_capacity(w * h);
        for p in pixels[..out.buffer_size()].chunks_exact(out.color_type.samples()) {
            let (channels, a) = match p {
                [g] => ([*g; 3], 255),
                [g, a] => ([*g; 3], *a),
                [r, g, b] => ([*r, *g, *b], 255),
                [r, g, b, a] => ([*r, *g, *b], *a),
                _ => bail!("Unsupported pixel format"),
            };
            rgb.push(channels.map(|v| 255 - (((255 - v) as u16 * a as u16 + 127) / 255) as u8));
        }
        ensure!(rgb.len() == w * h, "Unexpected pixel count");
        Ok(Self {
            raw,
            rgb,
            w,
            h,
            source,
        })
    }
    fn store(&self, dir: &Path, name: &str) -> Result<Value> {
        let path = dir.join(name);
        save_new(&path, &self.raw)?;
        Ok(
            json!({"path":path,"sha256":hash(&self.raw),"width":self.w,"height":self.h,"source":self.source}),
        )
    }
}
fn folder() -> Result<tempfile::TempDir> {
    Ok(tempfile::Builder::new()
        .prefix("visual-")
        .tempdir_in(output_dir()?)?)
}
pub fn baseline(p: VisualBaseline) -> Result<(Value, Vec<u8>)> {
    let view = View::load(p.source)?;
    let dir = folder()?;
    let result = view.store(dir.path(), "baseline.png")?;
    let _ = dir.keep();
    Ok((result, view.raw))
}

#[derive(Clone, Copy, Default, PartialEq, Debug)]
enum Mark {
    #[default]
    Same,
    Changed,
    Ignore,
    Outside,
}

fn regions(mark: &mut [Mark], w: usize) -> (usize, Vec<Value>) {
    let mut count = 0;
    let mut largest = Vec::with_capacity(13);
    let mut pending = Vec::new();
    let len = mark.len();
    for start in 0..mark.len() {
        if mark[start] != Mark::Changed {
            continue;
        }
        mark[start] = Mark::Same;
        pending.push(start);
        count += 1;
        let (mut left, mut top, mut right, mut bottom) =
            (start % w, start / w, start % w, start / w);
        let mut n = 0;
        while let Some(i) = pending.pop() {
            let x = i % w;
            let y = i / w;
            left = left.min(x);
            top = top.min(y);
            right = right.max(x);
            bottom = bottom.max(y);
            n += 1usize;
            let mut visit = |k: usize| {
                if mark[k] == Mark::Changed {
                    mark[k] = Mark::Same;
                    pending.push(k);
                }
            };
            if x > 0 {
                visit(i - 1);
            }
            if x + 1 < w {
                visit(i + 1);
            }
            if i >= w {
                visit(i - w);
            }
            if i + w < len {
                visit(i + w);
            }
        }
        let pos = largest.partition_point(|&(area, _)| area >= n);
        if pos < 12 {
            largest.insert(pos, (n, [left, top, right - left + 1, bottom - top + 1]));
            largest.truncate(12);
        }
    }
    (
        count,
        largest
            .into_iter()
            .map(|(n, rect)| json!({"pixels":n,"rect":rect}))
            .collect(),
    )
}
fn mask(w: usize, h: usize, opt: Option<&VisualOptions>) -> Result<Vec<Mark>> {
    let budget = opt.and_then(|v| v.allowed_percent).unwrap_or(0.);
    ensure!(
        (0.0..=100.).contains(&budget),
        "allowed_percent outside 0..100"
    );
    let ignore = opt.and_then(|v| v.ignore.as_deref()).unwrap_or_default();
    ensure!(ignore.len() <= 32, "At most 32 masks");
    let mut mark = vec![Mark::Same; w * h];
    for rect in ignore {
        let [x, y, dx, dy] = rect.map(|v| v as usize);
        ensure!(
            dx > 0 && dy > 0 && x + dx <= w && y + dy <= h,
            "Invalid mask {rect:?} for {w}x{h}"
        );
        for r in y..y + dy {
            mark[r * w + x..r * w + x + dx].fill(Mark::Ignore);
        }
    }
    ensure!(mark.contains(&Mark::Same), "Masks exclude the whole image");
    if let Some(v) = opt {
        registration::validate(w, h, v, &mark)?;
    }
    Ok(mark)
}
fn difference(a: &View, b: &View, opt: Option<&VisualOptions>) -> Result<(Value, Vec<u8>)> {
    difference_with(a, b, opt, |_, _, _| Ok(()))
}
fn difference_with(
    a: &View,
    b: &View,
    opt: Option<&VisualOptions>,
    trace: impl FnOnce(&Registration, &[Mark], &mut Value) -> Result<()>,
) -> Result<(Value, Vec<u8>)> {
    let (w, h) = (a.w, a.h);
    ensure!(
        (w, h) == (b.w, b.h),
        "View sizes differ: {w}x{h} vs {}x{}. Use identical dimensions",
        b.w,
        b.h
    );
    let mut mark = mask(w, h, opt)?;
    let tolerance = opt.and_then(|v| v.channel_tolerance).unwrap_or(0);
    let budget = opt.and_then(|v| v.allowed_percent).unwrap_or(0.);
    let ignore = opt.and_then(|v| v.ignore.as_deref()).unwrap_or_default();
    let mut overlay = Vec::with_capacity(3 * w * h);
    let mut compared = 0usize;
    let mut changed = 0usize;
    let mut max_delta = 0;
    let mut sum = 0u64;
    let registration = Registration::find(a, b, &mark, opt)?;
    let mut outside = 0;
    for (k, (before, m)) in a.rgb.iter().zip(&mut mark).enumerate() {
        if *m == Mark::Ignore {
            overlay.extend([38, 88, 143]);
            continue;
        }
        let Some(after) = registration.pixel(k, b) else {
            *m = Mark::Outside;
            outside += 1;
            overlay.extend([246, 160, 29]);
            continue;
        };
        compared += 1;
        let mut delta = 0;
        for i in 0..3 {
            let d = before[i].abs_diff(after[i]);
            delta = delta.max(d);
            sum += d as u64;
        }
        max_delta = max_delta.max(delta);
        if delta > tolerance {
            changed += 1;
            *m = Mark::Changed;
            overlay.extend([255, 40, 70]);
        } else {
            let gray = after.iter().map(|v| *v as u16).sum::<u16>() / 4;
            overlay.extend([gray as u8; 3]);
        }
    }

    ensure!(compared > 0, "No unmasked pixels in overlap");
    let percent = 100. * changed as f64 / compared as f64;
    let mut report = json!({"width":w,"height":h,"pass":percent<=budget,"compared_pixels":compared,
        "ignored_pixels":w*h-compared-outside,"changed_pixels":changed,"changed_percent":percent,
        "allowed_percent":budget,"channel_tolerance":tolerance,"ignore":ignore,
        "max_channel_delta":max_delta,"mean_absolute_channel_delta":sum as f64/(3*compared) as f64,
        "rect_format":"left,top,width,height px from upper left",
        "legend":"Red: changed. Blue: ignored. Grayscale: within tolerance. Pixel comparison only, not a dimensional check."});
    if opt.is_some_and(|v| v.alignment.is_some()) {
        report["outside_pixels"] = json!(outside);
    }
    registration.annotate(a, b, &mark, opt, &mut report)?;
    trace(&registration, &mark, &mut report)?;
    let (count, largest) = regions(&mut mark, w);
    report["region_count"] = json!(count);
    report["largest_regions"] = json!(largest);
    let mut bytes = Vec::new();
    {
        let mut enc = png::Encoder::new(&mut bytes, w as u32, h as u32);
        enc.set_color(png::ColorType::Rgb);
        enc.set_depth(png::BitDepth::Eight);
        let mut writer = enc.write_header()?;
        writer.write_image_data(&overlay)?;
        writer.finish()?;
    }
    Ok((report, bytes))
}

fn report(
    a: View,
    b: View,
    options: Option<&VisualOptions>,
    dir: &Path,
) -> Result<(Value, Vec<u8>)> {
    let result = difference(&a, &b, options)?;
    store_report(&a, &b, result, dir)
}
fn store_report(
    a: &View,
    b: &View,
    (mut out, bytes): (Value, Vec<u8>),
    dir: &Path,
) -> Result<(Value, Vec<u8>)> {
    let overlay = dir.join("difference.png");
    save_new(&overlay, &bytes)?;
    out["overlay"] = json!({"path":overlay,"sha256":hash(&bytes)});
    out["before"] = a.store(dir, "reference.png")?;
    out["after"] = b.store(dir, "current.png")?;
    let path = dir.join("report.json");
    out["report_path"] = json!(path);
    save_new(&path, &serde_json::to_vec_pretty(&out)?)?;
    Ok((out, bytes))
}
pub fn visual_compare(p: VisualCompare) -> Result<(Value, Vec<u8>)> {
    let a = View::load(p.before)?;
    let b = View::load(p.after)?;
    let dir = folder()?;
    let out = report(a, b, p.options.as_ref(), dir.path())?;
    let _ = dir.keep();
    Ok(out)
}

#[derive(Deserialize, serde::Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PreviewCheck {
    path: String,
    sha256: String,
    options: Option<VisualOptions>,
}
impl PreviewCheck {
    pub(super) fn prepare(&self) -> Result<View> {
        let view = View::file(&self.path, Some(&self.sha256))?;
        ensure!(
            (view.w, view.h) == (1280, 960),
            "Recipe preview needs a 1280x960 baseline"
        );
        mask(view.w, view.h, self.options.as_ref())?;
        Ok(view)
    }
    pub(super) fn review(&self, view: View, after: Vec<u8>, dir: &Path) -> Result<Value> {
        let b = View::decode(after, json!({"kind":"recipe_preview"}))?;
        Ok(report(view, b, self.options.as_ref(), dir)?.0)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn encode(w: u32, h: u32, pixels: &[u8]) -> Result<Vec<u8>> {
        let mut bytes = Vec::new();
        {
            let mut enc = png::Encoder::new(&mut bytes, w, h);
            enc.set_color(png::ColorType::Rgba);
            enc.set_depth(png::BitDepth::Eight);
            let mut writer = enc.write_header()?;
            writer.write_image_data(pixels)?;
            writer.finish()?;
        }
        Ok(bytes)
    }
    #[test]
    fn alpha_masks_and_regions() -> Result<()> {
        let mut pixels = vec![255; 60];
        let a = View::decode(encode(5, 3, &pixels)?, Value::Null)?;
        for i in [0, 1, 5, 9, 10, 12, 14] {
            pixels[4 * i] = 20;
        }
        pixels[4 * 10 + 3] = 0;
        pixels[4 * 3] = 250;
        pixels[4 * 7 + 3] = 128;
        let b = View::decode(encode(5, 3, &pixels)?, Value::Null)?;
        assert_eq!(b.rgb[10], [255; 3]);
        let mut options = VisualOptions {
            alignment: None,
            watch: None,
            background_rgb: None,
            channel_tolerance: Some(5),
            allowed_percent: Some(50.),
            ignore: Some(vec![[1, 2, 2, 1], [2, 2, 2, 1]]),
        };
        let (r, png) = difference(&a, &b, Some(&options))?;
        assert_eq!(r["ignored_pixels"], 3);
        assert_eq!(r["changed_pixels"], 5);
        assert_eq!(r["pass"], true);
        assert_eq!(r["region_count"], 2);
        assert_eq!(
            r["largest_regions"],
            json!([{"pixels":3,"rect":[0,0,2,2]},{"pixels":2,"rect":[4,1,1,2]}])
        );
        let diff = View::decode(png, Value::Null)?;
        assert_eq!(diff.rgb[12], [38, 88, 143]);
        assert_eq!(diff.rgb[14], [255, 40, 70]);
        options.ignore = Some(vec![[0, 0, 5, 3]]);
        assert!(difference(&a, &b, Some(&options)).is_err());
        options.ignore = Some(vec![[0, 1, 5, 3]]);
        assert!(difference(&a, &b, Some(&options)).is_err());
        assert!(View::decode(encode(8193, 1, &vec![0; 8193 * 4])?, Value::Null).is_err());
        assert!(View::decode(vec![0; 80], Value::Null).is_err());
        Ok(())
    }
    #[test]
    fn preview_contract() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let path = dir.path().join("test.png");
        let bytes = encode(1280, 960, &vec![0; 1280 * 960 * 4])?;
        save_new(&path, &bytes)?;
        let mut check = PreviewCheck {
            path: path.to_str().unwrap().into(),
            sha256: hash(&bytes),
            options: None,
        };
        let view = check.prepare()?;
        let r = check.review(view, bytes, dir.path())?;
        assert_eq!(r["pass"], true);
        check.options = Some(VisualOptions {
            alignment: None,
            watch: None,
            background_rgb: None,
            channel_tolerance: None,
            allowed_percent: Some(-1.),
            ignore: None,
        });
        assert!(check.prepare().is_err());
        check.options = None;
        check.sha256.clear();
        assert!(check.prepare().is_err());
        Ok(())
    }
    #[test]
    fn components_do_not_wrap() {
        let mut flags = (0..125)
            .map(|i| {
                if i % 2 == 0 {
                    Mark::Changed
                } else {
                    Mark::Same
                }
            })
            .collect::<Vec<_>>();
        let (total, top) = regions(&mut flags, 5);
        assert_eq!(total, 63);
        assert_eq!(top.len(), 12);
        assert_eq!(top[0]["rect"], json!([0, 0, 1, 1]));
        let (total, _) = regions(
            &mut [Mark::Same, Mark::Changed, Mark::Changed, Mark::Same],
            2,
        );
        assert_eq!(total, 2);
    }
}
