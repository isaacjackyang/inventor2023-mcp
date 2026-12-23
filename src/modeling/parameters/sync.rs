//! Three-way reconciliation of an exported table, its baseline and current expressions.
use super::super::automation::{save_new, snapshot, verified};
use super::*;
use calamine::{Reader, Xlsx};
use references::hash;
use serde::{Deserialize, Serialize};
use std::{
    fs,
    io::{Cursor, Read},
    path::Path,
};
mod group;
pub use group::*;
mod watch;
pub use watch::*;

#[derive(Clone, Copy, Serialize, Deserialize, JsonSchema, Debug)]
#[serde(rename_all = "snake_case")]
pub enum Winner {
    Model,
    Workbook,
}
request!(
    #[derive(Clone, Serialize)]
    Resolution {
        name: String,
        keep: Winner
    }
);
request!(SnapshotSource {
    path: String,
    sha256: String
});
request!(SyncReview{
    document_id:String,path:String,variant:String,
    /// Recommended. Use the baseline_sha256 from design_export or the last sync.
    baseline_sha256:Option<String>,
    /// Optional verified parameter snapshot. Offline mode reads and produces copies only.
    snapshot:Option<SnapshotSource>,
    /// Explicit winners for current conflicts. Stale or unnecessary choices are rejected.
    resolutions:Option<Vec<Resolution>>
});
request!(SyncApply{
    review:SyncReview,fingerprint:String,
    /// Optional continuous bidirectional editing of a new managed workbook and the active document.
    watch:Option<WatchOptions>
});

#[derive(Debug, Clone, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct Cell {
    name: String,
    expression: String,
    units: String,
}
#[derive(Debug, Clone, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct Model {
    document_id: String,
    parameters: Vec<Cell>,
}

pub(super) fn baseline(doc: &str, rows: &[Row]) -> String {
    let data = rows
        .iter()
        .map(|r| (&r.name, (&r.expr, &r.units)))
        .collect::<BTreeMap<_, _>>();
    hash(json!([doc, data]).to_string().as_bytes())
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Table {
    headers: Vec<String>,
    data: Vec<Vec<String>>,
    column: usize,
}
pub(super) fn bytes(reader: impl Read) -> Result<Vec<u8>> {
    let mut data = vec![];
    reader.take(8_388_609).read_to_end(&mut data)?;
    ensure!(data.len() <= 8_388_608, "Workbook exceeds 8 MiB");
    Ok(data)
}
impl Table {
    pub(super) fn from_rows(rows: &[Row]) -> Self {
        Self {
            headers: ["Parameter", "Expected", "Units", "Variant A"]
                .map(String::from)
                .to_vec(),
            data: rows
                .iter()
                .map(|r| {
                    vec![
                        r.name.clone(),
                        r.expr.clone(),
                        r.units.clone(),
                        r.proposed.clone(),
                    ]
                })
                .collect(),
            column: 3,
        }
    }
    pub(super) fn write(&self) -> Result<Vec<u8>> {
        use rust_xlsxwriter::{Format, Workbook};
        let mut book = Workbook::new();
        let sheet = book.add_worksheet();
        sheet.set_name("Parameters")?;
        let style = Format::new()
            .set_bold()
            .set_font_color(0xffffff)
            .set_background_color(0x145469);
        for (i, h) in self.headers.iter().enumerate() {
            sheet.write_string_with_format(0, i as u16, h, &style)?;
            sheet.set_column_width(
                i as u16,
                match i {
                    0 => 30.,
                    2 => 14.,
                    _ => 38.,
                },
            )?;
        }
        sheet.set_freeze_panes(1, 1)?;
        for (i, row) in self.data.iter().enumerate() {
            for (j, cell) in row.iter().enumerate() {
                sheet.write_string((i + 1) as u32, j as u16, cell)?;
            }
        }
        sheet.autofilter(
            0,
            0,
            self.data.len() as u32,
            (self.headers.len() - 1) as u16,
        )?;
        Ok(book.save_to_buffer()?)
    }
    pub(super) fn parse(data: &[u8], variant: &str, strict: bool) -> Result<Self> {
        ensure!(data.len() <= 8_388_608, "Workbook exceeds 8 MiB");
        let mut book = Xlsx::new(Cursor::new(data))?;
        if strict {
            ensure!(
                book.sheet_names() == ["Parameters"],
                "Sync requires a single Parameters worksheet"
            );
        }
        let grid = book.worksheet_range("Parameters")?;
        let formulas = book.worksheet_formula("Parameters")?;
        ensure!(
            !formulas.rows().flatten().any(|v| !v.is_empty()),
            "Use plain expression strings instead of Excel formulas"
        );
        ensure!(
            (2..=257).contains(&grid.height()) && (4..=128).contains(&grid.width()),
            "Use 1-256 rows, 1-125 variants"
        );
        if strict {
            ensure!(grid.start() == Some((0, 0)), "Parameters must start at A1");
            for cell in grid.rows().flatten() {
                ensure!(
                    matches!(
                        cell,
                        calamine::Data::String(_)
                            | calamine::Data::Int(_)
                            | calamine::Data::Float(_)
                            | calamine::Data::Empty
                    ),
                    "Unsupported design cell type"
                );
            }
        }
        let mut table = grid
            .rows()
            .map(|row| row.iter().map(ToString::to_string).collect::<Vec<_>>());
        let headers = table.next().context("Missing header")?;
        ensure!(
            headers[..3] == ["Parameter", "Expected", "Units"],
            "Expected Parameter, Expected and Units"
        );
        label(variant)?;
        let hits: Vec<_> = headers
            .iter()
            .enumerate()
            .skip(3)
            .filter(|(_, h)| h.as_str() == variant)
            .collect();
        ensure!(hits.len() == 1, "Select one unique variant column");
        let column = hits[0].0;
        if strict {
            let mut seen = HashSet::new();
            for h in &headers {
                label(h)?;
                ensure!(seen.insert(h.to_lowercase()), "Duplicate column {h}");
            }
        }
        let data = table.collect::<Vec<_>>();
        let mut names = HashSet::new();
        for r in &data {
            label(&r[0])?;
            ensure!(
                names.insert(r[0].to_lowercase()),
                "Duplicate parameter {}",
                r[0]
            );
            expression(&r[column])?;
            if strict {
                expression(&r[1])?;
                ensure!(r[2].len() <= 256, "Invalid units");
                for cell in &r[3..] {
                    if !cell.is_empty() {
                        expression(cell)?;
                    }
                }
            }
        }
        Ok(Self {
            headers,
            data,
            column,
        })
    }
    pub(super) fn rows(&self) -> Vec<Row> {
        self.data
            .iter()
            .map(|r| Row {
                name: r[0].clone(),
                expr: r[1].clone(),
                units: r[2].clone(),
                proposed: r[self.column].clone(),
            })
            .collect()
    }
    fn names(&self) -> Vec<String> {
        self.data.iter().map(|r| r[0].clone()).collect()
    }
    fn rebase(&self, current: &Model) -> Result<(Vec<u8>, String)> {
        let mut output = self.clone();
        let values = current.index()?;
        for r in &mut output.data {
            let v = values
                .get(r[0].as_str())
                .context("Parameter missing after rebuild")?;
            ensure!(v.units == r[2], "Units changed during rebuild");
            r[1] = v.expression.clone();
            r[self.column] = v.expression.clone();
        }
        let data = output.write()?;
        ensure!(
            output == Self::parse(&data, &self.headers[self.column], true)?,
            "Workbook verification failed"
        );
        Ok((data, baseline(&current.document_id, &output.rows())))
    }
}
impl Model {
    fn index(&self) -> Result<BTreeMap<&str, &Cell>> {
        ensure!(
            (1..=256).contains(&self.parameters.len()),
            "Use 1-256 parameters"
        );
        let mut map = BTreeMap::new();
        for c in &self.parameters {
            label(&c.name)?;
            expression(&c.expression)?;
            ensure!(
                map.insert(c.name.as_str(), c).is_none(),
                "Duplicate model parameter {}",
                c.name
            );
        }
        Ok(map)
    }
    fn read(d: &Obj, table: &Table) -> Result<Self> {
        Ok(serde_json::from_value(snapshot(d, &table.names())?)?)
    }
}

struct Plan {
    model: Model,
    merged: Model,
    changes: Vec<Assignment>,
    report: Value,
    ready: bool,
    changed: bool,
}
fn reconcile(req: &SyncReview, table: &Table, original: &[u8], model: Model) -> Result<Plan> {
    ensure!(
        model.document_id == req.document_id,
        "Wrong document or model state"
    );
    label(&model.document_id)?;
    let rows = table.rows();
    let base = baseline(&req.document_id, &rows);
    if let Some(h) = &req.baseline_sha256 {
        ensure!(
            h == &base,
            "Expected column, units, parameter set or document changed"
        );
    }
    let current = model.index()?;
    ensure!(
        rows.len() == current.len(),
        "Parameter set differs from the model snapshot"
    );
    let mut resolutions = BTreeMap::new();
    for r in req.resolutions.iter().flatten() {
        ensure!(
            resolutions.insert(r.name.clone(), r.keep).is_none(),
            "Duplicate conflict choice {}",
            r.name
        );
    }
    let mut changes = vec![];
    let mut conflicts = vec![];
    let mut details = vec![];
    let mut parameters = vec![];
    let mut book_updates = vec![];
    let mut new_baseline = false;
    for row in &rows {
        let name = &row.name;
        let p = current
            .get(name.as_str())
            .with_context(|| format!("Missing parameter {name}"))?;
        ensure!(p.units == row.units, "Unit mismatch for {name}");
        let (old, book, live) = (&row.expr, &row.proposed, &p.expression);
        let (decision, selected) = if book == live {
            (
                if live == old {
                    "unchanged"
                } else {
                    "both_agree"
                },
                Some(live),
            )
        } else if book == old {
            ("model_to_workbook", Some(live))
        } else if live == old {
            ("workbook_to_model", Some(book))
        } else {
            match resolutions.remove(name) {
                Some(Winner::Model) => ("keep_model", Some(live)),
                Some(Winner::Workbook) => ("keep_workbook", Some(book)),
                None => {
                    conflicts.push(name.clone());
                    ("conflict", None)
                }
            }
        };
        if decision != "unchanged" {
            details.push(json!({"name":name,"units":p.units,"baseline":old,"model":live,"workbook":book,"decision":decision,"selected":selected}));
        }
        // An unresolved row has no proposed direction. Keep it out of both
        // update lists and block the whole merge until explicitly resolved.
        let Some(expr) = selected else {
            continue;
        };
        if expr != live {
            changes.push(Assignment {
                name: name.clone(),
                expected: live.clone(),
                expression: expr.clone(),
                min_mm: None,
                max_mm: None,
            });
        }
        if expr != book {
            book_updates.push(name.clone());
        }
        new_baseline |= expr != old;
        parameters.push(Cell {
            name: name.clone(),
            units: p.units.clone(),
            expression: expr.clone(),
        });
    }
    ensure!(
        resolutions.is_empty(),
        "Choice does not match a current conflict: {:?}",
        resolutions.keys().next()
    );
    let merged = Model {
        document_id: req.document_id.clone(),
        parameters,
    };
    let graph = if conflicts.is_empty() {
        analyze(Graph {
            parameters: merged
                .parameters
                .iter()
                .map(|c| Formula {
                    name: c.name.clone(),
                    expression: c.expression.clone(),
                })
                .collect(),
        })?
    } else {
        Value::Null
    };
    let ready = conflicts.is_empty() && graph["acyclic"] == true;
    let source_hash = hash(original);
    let mode = if req.snapshot.is_some() {
        "snapshot"
    } else {
        "live"
    };
    let fingerprint = hash(
        json!([
            "design-sync-v1",
            mode,
            req.path,
            req.variant,
            req.snapshot.as_ref().map(|s| (&s.path, &s.sha256)),
            req.baseline_sha256,
            base,
            source_hash,
            model,
            details
        ])
        .to_string()
        .as_bytes(),
    );
    let changed = !changes.is_empty() || !book_updates.is_empty() || new_baseline;
    let report = json!({"mode":mode,"document_id":req.document_id,"variant":req.variant,"sha256":source_hash,"baseline_sha256":base,
        "baseline_verified":req.baseline_sha256.is_some(),"fingerprint":fingerprint,"can_sync":ready,"changed":changed,"details":details,
        "conflicts":conflicts,"model_updates":changes.iter().map(|c|&c.name).collect::<Vec<_>>(),
        "workbook_updates":book_updates,"analysis":graph,"count":rows.len(),"variants":table.headers[3..]});
    Ok(Plan {
        model,
        merged,
        report,
        changes,
        ready,
        changed,
    })
}

struct Live {
    app: Obj,
    doc: Obj,
}
impl Live {
    fn open(req: &SyncReview) -> Result<Self> {
        let app = crate::cad::connect()?;
        let doc = target(&app, &req.document_id, &[PART, ASSEMBLY])?;
        let value = Self { app, doc };
        value.check(&req.document_id)?;
        Ok(value)
    }
    fn check(&self, doc: &str) -> Result<()> {
        ensure!(
            id(&active(&self.app)?)? == doc
                && id(&self.doc)? == doc
                && self.doc.same(&active(&self.app)?)?,
            "Active document changed"
        );
        ensure!(!self.doc.flag("RequiresUpdate")?, "Update the model first");
        ensure!(
            self.app
                .obj("TransactionManager")?
                .pending_transaction()?
                .is_none(),
            "Finish current Inventor command first"
        );
        Ok(())
    }
}
struct Prepared {
    table: Table,
    plan: Plan,
    live: Option<Live>,
}
impl Prepared {
    fn from_bytes(req: &SyncReview, data: &[u8]) -> Result<Self> {
        let table = Table::parse(data, &req.variant, true)?;
        let (model, live) = if let Some(source) = &req.snapshot {
            let data = verified(&source.path, &source.sha256)?;
            (serde_json::from_slice(&data)?, None)
        } else {
            let live = Live::open(req)?;
            let model = Model::read(&live.doc, &table)?;
            (model, Some(live))
        };
        let plan = reconcile(req, &table, data, model)?;
        Ok(Self { table, plan, live })
    }
    fn save_pair(&self, dir: &Path, actual: &Model) -> Result<Value> {
        let (data, baseline_sha256) = self.table.rebase(actual)?;
        let path = dir.join("Parameters.xlsx");
        let snapshot_path = dir.join("parameters.json");
        let snap = serde_json::to_vec_pretty(&json!(actual))?;
        save_new(&snapshot_path, &snap)?;
        save_new(&path, &data)?;
        Ok(
            json!({"path":path,"variant":self.table.headers[self.table.column],"baseline_sha256":baseline_sha256,
            "sha256":hash(&data),"snapshot":{"path":snapshot_path,"sha256":hash(&snap)}}),
        )
    }
    fn commit(&self, root: &Path, data: &[u8]) -> Result<Value> {
        let plan = &self.plan;
        ensure!(plan.ready, "Resolve all conflicts and cycles first");
        save_new(&root.join("source.xlsx"), data)?;
        let backup = serde_json::to_vec_pretty(&json!(plan.model))?;
        save_new(&root.join("before.json"), &backup)?;
        let mut model_written = false;
        let pair = if let Some(live) = &self.live {
            live.check(&plan.model.document_id)?;
            let unchanged = || -> Result<()> {
                ensure!(
                    Model::read(&live.doc, &self.table)? == plan.model,
                    "Model changed after review"
                );
                Ok(())
            };
            if plan.changes.is_empty() {
                unchanged()?;
                self.save_pair(root, &plan.model)?
            } else {
                let result =
                    transaction(&live.app, &live.doc, "MCP synchronize design table", || {
                        unchanged()?;
                        set_batch(&live.doc, &plan.changes)?;
                        let actual = Model::read(&live.doc, &self.table)?;
                        ensure!(
                            actual.document_id == plan.model.document_id,
                            "Document identity changed during rebuild"
                        );
                        for (before, after) in plan.model.parameters.iter().zip(&actual.parameters)
                        {
                            if !plan.changes.iter().any(|c| c.name == before.name) {
                                ensure!(
                                    before == after,
                                    "Unexpected expression change for {}",
                                    before.name
                                );
                            }
                        }
                        self.save_pair(root, &actual)
                    })?;
                model_written = true;
                result["result"].clone()
            }
        } else {
            self.save_pair(root, &plan.merged)?
        };
        Ok(
            json!({"output":pair,"model_written":model_written,"review":plan.report,
            "backup":{"path":root.join("before.json"),"sha256":hash(&backup),"workbook":root.join("source.xlsx")}}),
        )
    }
}
pub fn design_compare(p: SyncReview) -> Result<Value> {
    let data = bytes(fs::File::open(local(&p.path, &["xlsx"])?)?)?;
    Ok(Prepared::from_bytes(&p, &data)?.plan.report)
}
pub fn design_sync(
    p: SyncApply,
    watcher: &DesignWatcher,
    gate: crate::worker::Gate,
) -> Result<Value> {
    use std::os::windows::fs::OpenOptionsExt;
    if let Some(w) = &p.watch {
        ensure!(
            p.review.snapshot.is_none(),
            "Continuous synchronization requires a live document"
        );
        w.validate()?;
        watcher.available()?;
    }
    let file = fs::OpenOptions::new()
        .read(true)
        .share_mode(1)
        .open(local(&p.review.path, &["xlsx"])?)
        .context("Close the source workbook before synchronization")?;
    let data = bytes(&file)?;
    let job = Prepared::from_bytes(&p.review, &data)?;
    ensure!(
        job.plan.report["fingerprint"] == p.fingerprint,
        "Stale review. Inspect inventor_design_compare again"
    );
    ensure!(job.plan.ready, "Resolve all conflicts and cycles first");
    let dir = tempfile::Builder::new()
        .prefix("design-sync-")
        .tempdir_in(output_dir()?)?
        .keep();
    let mut result = job.commit(&dir, &data).with_context(|| {
        format!(
            "Inspect document and recovery files at {} before retrying",
            dir.display()
        )
    })?;
    if let Some(options) = p.watch {
        let baseline = result["output"]["baseline_sha256"]
            .as_str()
            .context("Missing baseline")?
            .to_owned();
        let req = SyncReview {
            path: dir
                .join("Parameters.xlsx")
                .to_str()
                .context("Non-Unicode output")?
                .to_owned(),
            variant: p.review.variant,
            document_id: p.review.document_id,
            baseline_sha256: Some(baseline),
            snapshot: None,
            resolutions: None,
        };
        result["watch"] = match watcher.start(req, options, gate) {
            Ok(started) => started,
            Err(e) => {
                json!({"running":false,"error":format!("{e:#}"),"initial_sync_completed":true})
            }
        };
    }
    Ok(result)
}
