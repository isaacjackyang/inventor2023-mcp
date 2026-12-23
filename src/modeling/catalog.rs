use super::*;
use calamine::{Data, DataType, Reader, open_workbook_auto};
use std::path::PathBuf;
choices!(Table { Thread, Clearance });
#[derive(serde::Serialize, Deserialize, JsonSchema, Copy, Clone, Debug, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum Fit {
    Close,
    Normal,
    Loose,
}

#[derive(serde::Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Clearance {
    pub standard: String,
    pub fastener: String,
    pub size: String,
    pub fit: Fit,
}
request!(Catalog{
    table:Table,
    /// Omit sheet to list Inventor design data tabs.
    sheet:Option<String>,
    /// Case-insensitive substring of the displayed row.
    search:Option<String>,offset:Option<u32>
});
fn directory() -> PathBuf {
    std::env::var_os("INVENTOR_MCP_XLS")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            let mut root = PathBuf::from(
                std::env::var_os("PUBLIC").unwrap_or_else(|| r"C:\Users\Public".into()),
            );
            root.push(r"Documents\Autodesk\Inventor 2023\Design Data\XLS\en-US");
            root
        })
}
fn cell(row: &[Data], i: usize) -> String {
    row.get(i)
        .map(|v| v.to_string().trim().to_owned())
        .unwrap_or_default()
}
fn number(row: &[Data], i: usize) -> Option<f64> {
    row.get(i)?.as_f64().filter(|v| v.is_finite())
}
fn data(t: Table) -> Result<calamine::Sheets<std::io::BufReader<std::fs::File>>> {
    let file = directory().join(if t == Table::Thread {
        "thread.xls"
    } else {
        "clearance.xls"
    });
    let path = local(file.to_str().context("Design data path")?, &["xls"])
        .context("Check INVENTOR_MCP_XLS design data directory")?;
    Ok(open_workbook_auto(path)?)
}
fn scale(header: &str) -> Result<f64> {
    match header.split_whitespace().next() {
        Some("M") => Ok(1.),
        Some("I") => Ok(25.4),
        _ => bail!("Unknown workbook units"),
    }
}
pub fn catalog(p: Catalog) -> Result<Value> {
    let mut book = data(p.table)?;
    let sheets = book.sheet_names();
    let Some(name) = p.sheet else {
        return Ok(json!({"sheets":sheets}));
    };
    ensure!(sheets.contains(&name), "Use exact sheet name");
    let r = book.worksheet_range(&name)?;
    let mut rows = r.rows();
    let header = rows.next().context("Empty sheet")?;
    let marker = cell(header, 0);
    let unit = scale(&marker)?;
    let tapered = marker.split_whitespace().any(|s| s == "T");
    let standard = if p.table == Table::Thread {
        cell(header, 1)
    } else {
        name.clone()
    };
    let query = p.search.unwrap_or_default().to_lowercase();
    let mut result = vec![];
    let start = p.offset.unwrap_or(0) as usize;
    let mut total = 0;
    for (i, row) in rows.skip(2).enumerate() {
        if cell(row, 0).is_empty() && cell(row, 2).is_empty() {
            continue;
        }
        let col_count = if p.table == Table::Thread { 23 } else { 8 };
        if !query.is_empty()
            && !(0..col_count).any(|j| cell(row, j).to_lowercase().contains(&query))
        {
            continue;
        }
        total += 1;
        if total <= start || result.len() >= 40 {
            continue;
        }
        let mm = |j| number(row, j).map(|x| x * unit);
        let mut item = if p.table == Table::Clearance {
            let countersunk = number(row, 7) == Some(2.);
            json!({"fastener":cell(row,0),"size":cell(row,1),"close_mm":mm(2),"normal_mm":mm(3),"loose_mm":mm(4),"head_diameter_mm":mm(5),"head_type":number(row,7),"depth_mm":if countersunk{None}else{mm(6)},"angle_deg":if countersunk{number(row,6)}else{None}})
        } else if tapered {
            json!({"designation":cell(row,0),"custom":cell(row,1),"pipe_diameter_mm":mm(2),"tpi":number(row,3),"pitch_mm":mm(4),"tap_drill_mm":mm(18),"taper_deg":number(row,19),"depth_mm":mm(20),"runout_mm":mm(21),"internal_supported":!marker.split_whitespace().any(|s|s=="X"),"hand_tight_length_mm":mm(6),"hand_tight_diameter_mm":mm(7),"wrench_length_mm":mm(10),"wrench_diameter_mm":mm(11),"thread_height_mm":mm(16)})
        } else {
            let pitch = if marker.split_whitespace().any(|s| s == "Q") {
                number(row, 4).filter(|v| *v > 0.).map(|v| 25.4 / v)
            } else {
                mm(4)
            };
            json!({"size":cell(row,0),"designation":cell(row,2),"custom":cell(row,3),"pitch_mm":pitch,"external_class":cell(row,5),"internal_class":cell(row,13),"outside_max_mm":mm(6),"outside_min_mm":mm(7),"inside_min_mm":mm(14),"inside_max_mm":mm(15),"internal_pitch_min_mm":mm(16),"internal_pitch_max_mm":mm(17),"internal_major_min_mm":mm(18),"internal_major_max_mm":mm(19),"tap_drill_mm":mm(20),"depth_mm":mm(21)})
        };
        item["row"] = json!(i + 4 + r.start().map_or(0, |v| v.0 as usize));
        result.push(item);
    }
    let next = start + result.len();
    Ok(
        json!({"sheet":name,"standard":standard,"source_format":marker,"tapered":tapered,"total":total,"items":result,"next_offset":(next<total).then_some(next)}),
    )
}
#[derive(serde::Serialize)]
pub(super) struct ThreadRow {
    pub row: usize,
    pub metric: bool,
    pub pitch_mm: f64,
    pub minor_min_mm: f64,
    pub pitch_min_mm: f64,
    pub major_min_mm: f64,
    pub major_max_mm: Option<f64>,
    pub tap_drill_mm: Option<f64>,
}

pub(super) fn internal_thread(sheet: &str, designation: &str, class: &str) -> Result<ThreadRow> {
    for s in [sheet, designation, class] {
        ensure!(
            !s.trim().is_empty() && s.len() <= 255,
            "Provide exact thread sheet, designation and class"
        );
    }
    let mut book = data(Table::Thread)?;
    let range = book.worksheet_range(sheet)?;
    let marker = cell(range.rows().next().context("Empty thread sheet")?, 0);
    let unit = scale(&marker)?;
    let tags = marker.split_whitespace().collect::<Vec<_>>();
    ensure!(
        !tags.contains(&"T") && !tags.contains(&"X") && (tags.contains(&"P") ^ tags.contains(&"Q")),
        "Expected a straight internal thread sheet"
    );
    let mut matching = range
        .rows()
        .enumerate()
        .skip(3)
        .filter(|(_, r)| cell(r, 2) == designation && cell(r, 13) == class);
    let (index,row)=matching.next().context("Internal thread not found. Check inventor_fastener_catalog for designation and internal_class.")?;
    ensure!(
        matching.next().is_none(),
        "Ambiguous thread designation and internal class"
    );
    let dim = |i| number(row, i).filter(|v| *v > 0.).map(|v| v * unit);
    let pitch_mm = if tags.contains(&"Q") {
        number(row, 4).filter(|v| *v > 0.).map(|v| 25.4 / v)
    } else {
        dim(4)
    }
    .context("Missing pitch")?;
    positive(pitch_mm)?;
    let minor = dim(14).context("Missing internal minor diameter")?;
    let pitch = dim(16).context("Missing internal pitch diameter")?;
    let major = dim(18).context("Missing internal major diameter")?;
    let max = dim(19);
    ensure!(
        minor < pitch && pitch < major && max.is_none_or(|x| x >= major),
        "Inconsistent internal diameters"
    );
    positive(max.unwrap_or(major))?;
    Ok(ThreadRow {
        row: index + 1 + range.start().map_or(0, |v| v.0 as usize),
        metric: unit == 1.,
        pitch_mm,
        minor_min_mm: minor,
        pitch_min_mm: pitch,
        major_min_mm: major,
        major_max_mm: max,
        tap_drill_mm: dim(20),
    })
}

impl Clearance {
    pub(super) fn diameter(&self) -> Result<f64> {
        let mut book = data(Table::Clearance)?;
        let r = book.worksheet_range(&self.standard)?;
        let unit = scale(&cell(r.rows().next().context("Empty clearance sheet")?, 0))?;
        let mut rows = r
            .rows()
            .skip(3)
            .filter(|r| cell(r, 0) == self.fastener && cell(r, 1) == self.size);
        let row = rows
            .next()
            .context("Clearance not found. Check inventor_fastener_catalog.")?;
        ensure!(rows.next().is_none(), "Ambiguous clearance");
        let v = number(
            row,
            match self.fit {
                Fit::Close => 2,
                Fit::Normal => 3,
                Fit::Loose => 4,
            },
        )
        .context("No fit diameter")?
            * unit;
        positive(v)?;
        Ok(v)
    }
    pub(super) fn fit_code(&self) -> i32 {
        match self.fit {
            Fit::Close => 84072097,
            Fit::Loose => 84072098,
            Fit::Normal => 84072099,
        }
    }
    pub(super) fn info(&self, h: &Obj) -> Result<Obj> {
        let fit = self.fit_code();
        h.make(
            "CreateClearanceInfo",
            vec![
                self.standard.as_str().into(),
                self.fastener.as_str().into(),
                self.size.as_str().into(),
                fit.into(),
            ],
        )
    }
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Placement {
    Concentric {
        body: i32,
        edge: i32,
    },
    Linear {
        body: i32,
        edges: [i32; 2],
        distances_mm: [f64; 2],
        bias_mm: P3,
    },
}
impl Ctx<'_> {
    pub(super) fn placement(&self, h: &Obj, p: &Hole) -> Result<Obj> {
        if let Some(method) = &p.placement {
            let support = if let Some(f) = &p.face {
                self.body(f.body)?.obj("Faces")?.item(f.face)?
            } else {
                self.plane(p.plane.as_deref().context("Missing plane")?)?
            };
            return match method {
                Placement::Concentric { body, edge } => h.make(
                    "CreateConcentricPlacementDefinition",
                    vec![
                        support.as_arg(),
                        self.body(*body)?.obj("Edges")?.item(*edge)?.as_arg(),
                    ],
                ),
                Placement::Linear {
                    body,
                    edges,
                    distances_mm: d,
                    bias_mm,
                } => {
                    let e = self.body(*body)?.obj("Edges")?;
                    h.make(
                        "CreateLinearPlacementDefinition",
                        vec![
                            support.as_arg(),
                            e.item(edges[0])?.as_arg(),
                            (d[0] / 10.).into(),
                            e.item(edges[1])?.as_arg(),
                            (d[1] / 10.).into(),
                            self.p3(*bias_mm)?.as_arg(),
                        ],
                    )
                }
            };
        }
        let s = self.start_sketch(&p.plane, &p.face)?;
        let pts = self.collection()?;
        for &xy in p.centers_mm.iter().flatten() {
            let center = s
                .obj("SketchPoints")?
                .make("Add", vec![self.p2(xy)?.as_arg(), true.into()])?;
            pts.call("Add", vec![center.as_arg()])?;
        }
        h.make("CreateSketchPlacementDefinition", vec![pts.as_arg()])
    }
}

#[derive(serde::Serialize)]
pub(super) struct TaperRow {
    pub row: usize,
    pub metric: bool,
    pub pitch_mm: f64,
    pub pipe_diameter_mm: f64,
    pub tap_drill_mm: f64,
    pub taper_deg: f64,
    pub useful_mm: f64,
    pub runout_mm: f64,
    pub hand_tight_length_mm: f64,
    pub hand_tight_diameter_mm: f64,
    pub wrench_length_mm: f64,
    pub wrench_diameter_mm: f64,
    pub thread_height_mm: f64,
}
impl TaperRow {
    // This is a spacing check, not the modeled cylindrical hole diameter.
    pub fn envelope(&self) -> f64 {
        self.pipe_diameter_mm
            .max(self.hand_tight_diameter_mm + self.thread_height_mm)
            .max(self.wrench_diameter_mm + self.thread_height_mm)
            .max(self.tap_drill_mm)
    }
}
pub(super) fn tapered_thread(sheet: &str, designation: &str) -> Result<TaperRow> {
    for s in [sheet, designation] {
        ensure!(
            !s.trim().is_empty() && s.len() <= 255,
            "Provide an exact tapered thread sheet and designation"
        );
    }
    let mut book = data(Table::Thread)?;
    let range = book.worksheet_range(sheet)?;
    let marker = cell(range.rows().next().context("Empty taper sheet")?, 0);
    let unit = scale(&marker)?;
    let tags = marker.split_whitespace().collect::<Vec<_>>();
    ensure!(
        tags.contains(&"T") && !tags.contains(&"X"),
        "Expected a tapered sheet supporting internal threads"
    );
    let mut matches = range
        .rows()
        .enumerate()
        .skip(3)
        .filter(|(_, r)| cell(r, 0) == designation);
    let (i, r) = matches
        .next()
        .context("Missing tapered thread designation. Use the designation from fastener_catalog")?;
    ensure!(
        matches.next().is_none(),
        "Ambiguous tapered thread designation"
    );
    let dim = |column| -> Result<f64> {
        let v = number(r, column)
            .with_context(|| format!("Missing tapered thread data in column {}", column + 1))?
            * unit;
        positive(v)?;
        Ok(v)
    };
    let taper_deg = number(r, 19).context("Missing taper angle")?;
    ensure!(taper_deg > 0. && taper_deg < 180., "Invalid taper angle");
    let result = TaperRow {
        row: i + 1 + range.start().map_or(0, |p| p.0 as usize),
        metric: unit == 1.,
        pitch_mm: dim(4)?,
        pipe_diameter_mm: dim(2)?,
        tap_drill_mm: dim(18)?,
        taper_deg,
        useful_mm: dim(20)?,
        runout_mm: dim(21)?,
        hand_tight_length_mm: dim(6)?,
        hand_tight_diameter_mm: dim(7)?,
        wrench_length_mm: dim(10)?,
        wrench_diameter_mm: dim(11)?,
        thread_height_mm: dim(16)?,
    };
    positive(result.envelope())?;
    Ok(result)
}

// Separate thread features use a selected wall instead of drilling a new hole.
// Class columns are independent. In particular, an external-only row must
// never inherit the internal class or drill diameter from the preceding row.
#[derive(serde::Serialize, Debug)]
pub(super) struct WallThread {
    pub row: usize,
    pub metric: bool,
    pub pitch_mm: f64,
    pub taper_deg: Option<f64>,
    pub model_ranges_mm: Vec<[f64; 2]>,
    pub reference_diameters_mm: Vec<f64>,
    pub gauge_pitch_mm: Option<f64>,
    pub gauge_distance_mm: Option<f64>,
    pub thread_height_mm: Option<f64>,
}
pub(super) fn wall_thread(
    sheet: &str,
    designation: &str,
    class: Option<&str>,
    internal: bool,
    tapered: bool,
) -> Result<WallThread> {
    for s in [Some(sheet), Some(designation), class]
        .into_iter()
        .flatten()
    {
        ensure!(
            !s.trim().is_empty() && s.len() <= 255,
            "Invalid thread catalog key"
        );
    }
    ensure!(
        tapered == class.is_none(),
        "Supply class only for straight threads"
    );
    let mut book = data(Table::Thread)?;
    let range = book.worksheet_range(sheet)?;
    let marker = cell(range.rows().next().context("Empty thread sheet")?, 0);
    let unit = scale(&marker)?;
    let tags = marker.split_whitespace().collect::<Vec<_>>();
    ensure!(
        tags.contains(&"T") == tapered && !tags.contains(&if internal { "X" } else { "N" }),
        "Sheet does not support this thread type or side"
    );
    let mut rows = range.rows().enumerate().skip(3).filter(|(_, r)| {
        if let Some(class) = class {
            cell(r, 2) == designation && cell(r, if internal { 13 } else { 5 }) == class
        } else {
            cell(r, 0) == designation
        }
    });
    let (i, row) = rows.next().context(
        "No matching designation and class for this side. Check inventor_fastener_catalog",
    )?;
    ensure!(rows.next().is_none(), "Ambiguous thread catalog entry");
    let dim = |j| number(row, j).filter(|v| *v > 0.).map(|v| v * unit);
    let pitch_mm = if !tapered && tags.contains(&"Q") {
        number(row, 4).filter(|v| *v > 0.).map(|v| 25.4 / v)
    } else {
        dim(4)
    }
    .context("Missing pitch")?;
    positive(pitch_mm)?;
    let mut size = WallThread {
        row: i + 1 + range.start().map_or(0, |p| p.0 as usize),
        metric: unit == 1.,
        pitch_mm,
        taper_deg: None,
        model_ranges_mm: vec![],
        reference_diameters_mm: vec![],
        gauge_pitch_mm: None,
        gauge_distance_mm: None,
        thread_height_mm: None,
    };
    if tapered {
        let taper = number(row, 19).context("Missing taper")?;
        ensure!(taper > 0. && taper < 180., "Invalid cone angle");
        size.taper_deg = Some(taper);
        size.gauge_pitch_mm = Some(dim(7).context("Missing engagement diameter")?);
        size.gauge_distance_mm = Some(dim(6).context("Missing engagement length")?);
        size.thread_height_mm = Some(dim(16).context("Missing thread height")?);
        size.reference_diameters_mm.extend(dim(2));
    } else {
        ensure!(
            tags.contains(&"Q") ^ tags.contains(&"P"),
            "Unknown pitch units"
        );
        for (lo, hi) in if internal {
            [(14, 15), (16, 17), (18, 19)]
        } else {
            [(7, 6), (9, 8), (11, 10)]
        } {
            if let Some(a) = dim(lo) {
                let b = dim(hi).unwrap_or(a);
                if b >= a {
                    size.model_ranges_mm.push([a, b]);
                }
            }
        }
        ensure!(!size.model_ranges_mm.is_empty(), "Missing model diameters");
        if internal {
            size.reference_diameters_mm.extend(dim(20));
        } else {
            // As-designed shafts are commonly modeled at basic diameter.
            // Use the basic major diameter on the same designation, including
            // when the requested external class occupies a continuation row.
            let basic = range
                .rows()
                .skip(3)
                .filter(|r| cell(r, 2) == designation)
                .find_map(|r| number(r, 18).filter(|v| *v > 0.).map(|v| v * unit));
            size.reference_diameters_mm.extend(basic);
            if let Some(d) = dim(0)
                && size
                    .model_ranges_mm
                    .first()
                    .is_some_and(|r| (d - r[1]).abs() <= pitch_mm * 0.2)
                && !size.reference_diameters_mm.contains(&d)
            {
                size.reference_diameters_mm.push(d);
            }
        }
    }
    Ok(size)
}
