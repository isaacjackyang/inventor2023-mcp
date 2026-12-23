//! Orthographic drawing layout. All rectangles are in sheet mm from the lower left.
use super::*;
use anyhow::{Context, bail};
use serde::Serialize;
type P = [f64; 2];
#[derive(Deserialize, Serialize, JsonSchema, Clone, Copy, Debug)]
#[serde(deny_unknown_fields)]
pub struct Rect {
    pub(super) min: P,
    pub(super) max: P,
}
impl Rect {
    pub(super) fn new(at: P, size: P) -> Self {
        Self {
            min: at,
            max: [at[0] + size[0], at[1] + size[1]],
        }
    }
    pub(super) fn size(self) -> P {
        [self.max[0] - self.min[0], self.max[1] - self.min[1]]
    }
    pub(super) fn pad(self, n: f64) -> Self {
        Self {
            min: self.min.map(|x| x - n),
            max: self.max.map(|x| x + n),
        }
    }
    pub(super) fn valid(self) -> bool {
        self.size().iter().all(|x| *x > 0. && *x <= 1e6)
    }
    pub(super) fn overlaps(self, b: Self) -> bool {
        (0..2).all(|i| self.min[i] < b.max[i] - 1e-6 && b.min[i] < self.max[i] - 1e-6)
    }
    pub(super) fn inside(self, b: Self) -> bool {
        (0..2).all(|i| self.min[i] >= b.min[i] - 1e-6 && self.max[i] <= b.max[i] + 1e-6)
    }
    pub(super) fn native(b: &Obj) -> Result<Self> {
        Ok(Self {
            min: xy(&b.obj("MinPoint")?)?,
            max: xy(&b.obj("MaxPoint")?)?,
        })
    }
    pub(super) fn view(v: &Obj) -> Result<Self> {
        let center = xy(&v.obj("Center")?)?;
        let size = [v.number("Width")? * 10., v.number("Height")? * 10.];
        Ok(Self::new(
            [center[0] - size[0] / 2., center[1] - size[1] / 2.],
            size,
        ))
    }
}
#[derive(Deserialize, JsonSchema, Copy, Clone)]
#[serde(rename_all = "snake_case")]
pub enum FrontPlane {
    Xy,
    Xz,
}
request!(LayoutSettings{
 /// Defaults to XY. Match the model template's front orientation.
 front_plane:Option<FrontPlane>,iso:Option<bool>,gap_mm:Option<f64>,margin_mm:Option<f64>,
 bottom_band_mm:Option<f64>,keep_out:Option<Vec<Rect>>,scales:Option<Vec<f64>>
});
request!(SheetPlan{
 /// Supply exactly one of sheet_mm or template_path (IDW or Inventor DWG).
 sheet_mm:Option<P>,template_path:Option<String>,sheet_index:Option<i32>,
 /// Supply either model_mm (XYZ extents) or model_path (IPT/IAM).
 model_mm:Option<[f64;3]>,model_path:Option<String>,first_angle:bool,settings:Option<LayoutSettings>
});
request!(PlaceViews{document_id:String,sheet:String,model_id:String,settings:Option<LayoutSettings>,preview:bool});
#[derive(Serialize, Debug)]
struct Placement {
    view: &'static str,
    center_mm: P,
    bounds_mm: Rect,
}
#[derive(Serialize, Debug)]
struct Plan {
    sheet_mm: P,
    model_mm: [f64; 3],
    scale: f64,
    first_angle: bool,
    work_mm: Rect,
    exclusions_mm: Vec<Rect>,
    views: Vec<Placement>,
}
fn extents(c: &Obj) -> Result<[f64; 3]> {
    let bounds = |o: &Obj| o.obj("PreciseRangeBox").or_else(|_| o.obj("RangeBox"));
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut include = |b: Obj| -> Result<()> {
        let a = xyz(&b.obj("MinPoint")?)?;
        let z = xyz(&b.obj("MaxPoint")?)?;
        for i in 0..3 {
            lo[i] = lo[i].min(a[i]);
            hi[i] = hi[i].max(z[i]);
        }
        Ok(())
    };
    if let Ok(b) = bounds(c) {
        include(b)?;
    } else {
        // Apprentice may only implement range boxes on individual part bodies.
        let bodies = c.obj("SurfaceBodies")?;
        let count = bodies.int("Count")?;
        ensure!(
            (1..=10000).contains(&count),
            "Use a model with 1-10000 bodies"
        );
        for i in 1..=count {
            include(bounds(&bodies.item(i)?)?)?;
        }
    }
    Ok(std::array::from_fn(|i| hi[i] - lo[i]))
}
fn paper(s: &Obj) -> Result<P> {
    Ok([s.number("Width")? * 10., s.number("Height")? * 10.])
}
fn plan(
    paper: P,
    model: [f64; 3],
    first: bool,
    opt: Option<LayoutSettings>,
    mut blocks: Vec<Rect>,
) -> Result<Plan> {
    let settings = opt.unwrap_or(LayoutSettings {
        front_plane: None,
        iso: None,
        gap_mm: None,
        margin_mm: None,
        bottom_band_mm: None,
        keep_out: None,
        scales: None,
    });
    ensure!(
        paper.iter().all(|n| (10.0..=10000.).contains(n))
            && model.iter().all(|n| *n > 0. && *n <= 1e6),
        "Invalid sheet or model dimensions"
    );
    let margin = settings.margin_mm.unwrap_or(12.);
    let gap = settings.gap_mm.unwrap_or(18.);
    let band = settings.bottom_band_mm.unwrap_or(40.);
    ensure!(
        margin >= 0. && band >= 0. && gap >= 1.,
        "Invalid margin, band or view gap"
    );
    let mut work = Rect::new([0.; 2], paper).pad(-margin);
    work.min[1] += band;
    ensure!(work.valid(), "No printable area after margins");
    blocks.extend(settings.keep_out.unwrap_or_default());
    ensure!(
        blocks.len() <= 400 && blocks.iter().all(|r| r.valid()),
        "Use at most 400 valid exclusions"
    );
    let mut scales = settings.scales.unwrap_or_else(|| {
        vec![
            5., 2., 1., 0.5, 0.4, 0.25, 0.2, 0.1, 0.05, 0.04, 0.02, 0.01, 0.005, 0.002, 0.001,
        ]
    });
    ensure!(
        (1..=40).contains(&scales.len()) && scales.iter().all(|s| (0.001..=100.).contains(s)),
        "Supply 1-40 valid scales"
    );
    scales.sort_by(|a, b| b.total_cmp(a));
    let [x, y, z] = model;
    let (w, h, depth) = match settings.front_plane.unwrap_or(FrontPlane::Xy) {
        FrontPlane::Xy => (x, y, z),
        FrontPlane::Xz => (x, z, y),
    };
    let iso = settings.iso.unwrap_or(true);
    let diag = if iso { x.hypot(y).hypot(z) } else { 0. };
    let [width, height] = work.size();
    for scale in scales {
        let main = w * scale;
        let upper = h * scale;
        let side = depth.max(diag) * scale;
        let group = [main + gap + side, upper + gap + side];
        if group[0] > width + 1e-6 || group[1] > height + 1e-6 {
            continue;
        }
        let Some(origin) = free_space(work, group, &blocks, gap / 2.) else {
            continue;
        };
        let fx = if first {
            origin[0] + side + gap + main / 2.
        } else {
            origin[0] + main / 2.
        };
        let fy = if first {
            origin[1] + side + gap + upper / 2.
        } else {
            origin[1] + upper / 2.
        };
        let sx = if first {
            origin[0] + side / 2.
        } else {
            origin[0] + main + gap + side / 2.
        };
        let sy = if first {
            origin[1] + side / 2.
        } else {
            origin[1] + upper + gap + side / 2.
        };
        let mut views = vec![];
        let mut put = |view, center_mm: P, size: P| {
            let bounds_mm = Rect::new(
                std::array::from_fn(|i| center_mm[i] - size[i] * scale / 2.),
                size.map(|n| n * scale),
            );
            views.push(Placement {
                view,
                center_mm,
                bounds_mm,
            });
        };
        put("front", [fx, fy], [w, h]);
        put("top", [fx, sy], [w, depth]);
        put("right", [sx, fy], [depth, h]);
        if iso {
            put("iso", [sx, sy], [diag, diag]);
        }
        return Ok(Plan {
            sheet_mm: paper,
            model_mm: model,
            first_angle: first,
            scale,
            work_mm: work,
            exclusions_mm: blocks,
            views,
        });
    }
    bail!("No requested scale fits the available drawing area")
}
// Sweep group origins over the X positions where the active obstacle set changes.
// For each one, merge forbidden Y intervals and choose a free position near center.
fn free_space(work: Rect, group: P, blocks: &[Rect], pad: f64) -> Option<P> {
    let high: P = std::array::from_fn(|i| work.max[i] - group[i]);
    let mid: P = std::array::from_fn(|i| (work.min[i] + high[i]) * 0.5);
    let mut best = f64::INFINITY;
    let mut chosen = None;
    let mut xs = vec![mid[0], work.min[0], high[0]];
    for b in blocks {
        xs.extend([b.max[0] + pad, b.min[0] - pad - group[0]]);
    }
    xs.sort_by(f64::total_cmp);
    xs.dedup();
    for x in xs {
        if x < work.min[0] - 1e-6 || x > high[0] + 1e-6 {
            continue;
        }
        let mut banned = vec![];
        for b in blocks {
            let b = b.pad(pad);
            if x < b.max[0] - 1e-6 && b.min[0] < x + group[0] - 1e-6 {
                banned.push([b.min[1] - group[1], b.max[1]]);
            }
        }
        banned.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut low = work.min[1];
        for [start, end] in banned.into_iter().chain([[high[1], high[1]]]) {
            if low > high[1] + 1e-6 {
                break;
            }
            if start >= low - 1e-6 {
                let y = mid[1].max(low).min(start.min(high[1]));
                let dist = (x - mid[0]).hypot(y - mid[1]);
                if dist < best {
                    best = dist;
                    chosen = Some([x, y]);
                }
            }
            low = low.max(end);
        }
    }
    chosen
}
fn read<T>(path: &str, types: &[&str], f: impl FnOnce(&Obj) -> Result<T>) -> Result<T> {
    let app = Obj::apprentice()?;
    let file = local(path, types)?;
    let d = app.make("Open", vec![file.as_str().into()])?;
    let result = f(&d);
    d.call("Close", vec![])?;
    result
}
pub fn sheet_plan(p: SheetPlan) -> Result<Value> {
    let size = match (p.sheet_mm, p.template_path) {
        (Some(d), None) if p.sheet_index.is_none() => d,
        (None, Some(path)) => {
            let i = p.sheet_index.unwrap_or(1);
            ensure!(i > 0, "Sheet index starts at 1");
            read(&path, &["idw", "dwg"], |d| {
                paper(
                    &d.interface(crate::com::Dispatch::ApprenticeDrawing)?
                        .obj("Sheets")?
                        .item(i)?,
                )
            })?
        }
        _ => bail!("Specify sheet_mm or template_path and optional sheet_index"),
    };
    let model = match (p.model_mm, p.model_path) {
        (Some(d), None) => d,
        (None, Some(path)) => read(&path, &["ipt", "iam"], |d| {
            extents(&d.obj("ComponentDefinition")?)
        })?,
        _ => bail!("Specify model_mm or model_path"),
    };
    let mut result = json!(plan(size, model, p.first_angle, p.settings, vec![])?);
    result["scope"] = json!(
        "Offline planning uses sheet size, reserved bottom band and supplied exclusions. Template title block, notes and projection style require the editor."
    );
    Ok(result)
}
fn exclusions(s: &Obj) -> Result<Vec<Rect>> {
    let mut result = vec![];
    if let Some(block) = s.optional("TitleBlock")? {
        result.push(Rect::native(&block.obj("RangeBox")?)?);
    }
    let views = s.obj("DrawingViews")?;
    for i in 1..=views.int("Count")? {
        result.push(Rect::view(&views.item(i)?)?);
    }
    for list in [
        s.obj("PartsLists")?,
        s.obj("DrawingNotes")?.obj("GeneralNotes")?,
    ] {
        for i in 1..=list.int("Count")? {
            result.push(Rect::native(&list.item(i)?.obj("RangeBox")?)?);
        }
    }
    let dims = s.obj("DrawingDimensions")?;
    for i in 1..=dims.int("Count")? {
        result.push(Rect::native(&dims.item(i)?.obj("Text")?.obj("RangeBox")?)?);
    }
    Ok(result)
}
pub fn place_views(a: &Obj, p: PlaceViews) -> Result<Value> {
    let (d, s) = sheet(a, &p.document_id, &p.sheet)?;
    let model = find(a, &p.model_id)?;
    ensure!(
        matches!(kind(&model)?, PART | ASSEMBLY) && !model.text("FullFileName")?.is_empty(),
        "Open a saved model first"
    );
    ensure!(!model.flag("RequiresUpdate")?, "Rebuild the model first");
    let dims = extents(&model.obj("ComponentDefinition")?)?;
    let first = d
        .obj("StylesManager")?
        .obj("ActiveStandardStyle")?
        .flag("FirstAngleProjection")?;
    let plan = plan(paper(&s)?, dims, first, p.settings, exclusions(&s)?)?;
    if p.preview {
        return Ok(json!({"plan":plan,"committed":false}));
    }
    transaction(a, &d, "MCP drawing layout", || {
        let views = s.obj("DrawingViews")?;
        let mut created: Vec<Obj> = vec![];
        for item in &plan.views {
            let pt = pos(a, &s, item.center_mm[0], item.center_mm[1])?;
            let v = match item.view {
                "front" | "iso" => views.make(
                    "AddBaseView",
                    vec![
                        model.as_arg(),
                        pt.as_arg(),
                        plan.scale.into(),
                        (if item.view == "front" { 10764 } else { 10759 }).into(),
                        (if item.view == "front" { 32258 } else { 32259 }).into(),
                    ],
                )?,
                _ => views.make(
                    "AddProjectedView",
                    vec![
                        created.first().context("Missing parent")?.as_arg(),
                        pt.as_arg(),
                        32260.into(),
                    ],
                )?,
            };
            created.push(v);
        }
        s.call("Update", vec![])?;
        // Update can return while a shaded/isometric view is still rendering.
        // Wait for these particular views, with one bounded deadline per sheet.
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        let mut boxes = plan.exclusions_mm.clone();
        let mut rows = vec![];
        for v in created {
            while !v.flag("IsUpdateComplete")? && std::time::Instant::now() < deadline {
                std::thread::sleep(std::time::Duration::from_millis(40));
            }
            ensure!(
                v.flag("IsUpdateComplete")?,
                "Drawing still updating; retry with a smaller model"
            );
            let rect = Rect::view(&v)?;
            ensure!(
                rect.valid()
                    && rect.inside(plan.work_mm)
                    && !boxes.iter().any(|b| b.overlaps(rect)),
                "Projected view collided or left the work area. Verify model front plane and scale"
            );
            boxes.push(rect);
            rows.push(json!({"name":v.text("Name")?,"bounds_mm":rect,"scale":v.number("Scale")?}));
        }
        Ok(json!({"plan":plan,"actual":rows}))
    })
}
#[test]
fn clearance() {
    let work = Rect::new([0., 0.], [100., 60.]);
    let block = Rect::new([40., 0.], [20., 60.]);
    let at = free_space(work, [35., 50.], &[block], 5.).unwrap();
    assert!(!Rect::new(at, [35., 50.]).overlaps(block.pad(5.)));
    assert!(free_space(work, [36., 50.], &[block], 5.).is_none());
}
