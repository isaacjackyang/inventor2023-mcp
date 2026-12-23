//! Each type of watch gets its own slot in the MCP process. Each tick owns one STA and the shared server gate.
use super::*;
use std::{
    fs::{File, OpenOptions},
    io::{Seek, Write},
    os::windows::{
        fs::{MetadataExt, OpenOptionsExt},
        io::AsRawHandle,
    },
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};
use windows::Win32::{
    Foundation::HANDLE,
    Storage::FileSystem::{
        BY_HANDLE_FILE_INFORMATION, FILE_ATTRIBUTE_REPARSE_POINT, FILE_FLAG_OPEN_REPARSE_POINT,
        GetFileInformationByHandle,
    },
};

pub(in crate::modeling) fn watch_idle(x: &Ctx<'_>) -> Result<bool> {
    if x.a
        .obj("TransactionManager")?
        .pending_transaction()?
        .is_some()
        || !x.d.flag("IsModifiable")?
        || x.d.flag("RequiresUpdate")?
        || x.a.obj("CommandManager")?.text("ActiveCommand")? != x.d.text("DefaultCommand")?
    {
        return Ok(false);
    }
    if let Some(edit) = x.a.optional("ActiveEditObject")? {
        return Ok(edit.same(x.d)? || edit.same(x.c)?);
    }
    Ok(true)
}

request!(WatchOptions {
    /// Polling interval (2-300 seconds). Each poll may perform the requested updates.
    interval_seconds: u64,
    /// Stop after this many seconds, up to 24 hours, or on MCP shutdown.
    duration_seconds: u64
});
impl WatchOptions {
    pub(in crate::modeling) fn validate(&self) -> Result<()> {
        ensure!(
            (2..=300).contains(&self.interval_seconds)
                && (self.interval_seconds + 1..=86400).contains(&self.duration_seconds),
            "Choose a 2-300 second interval and a longer duration up to 86400 seconds"
        );
        Ok(())
    }
}
request!(StopDesignWatch { watch_id: String });
struct Worker {
    id: String,
    stop: Arc<AtomicBool>,
    state: Arc<Mutex<Value>>,
    thread: JoinHandle<()>,
}
impl Worker {
    fn signal(&self) {
        self.stop.store(true, Ordering::Release);
        self.thread.thread().unpark();
    }
}
#[derive(Clone, Default)]
pub struct DesignWatcher(Arc<Mutex<Option<Worker>>>);
impl DesignWatcher {
    pub(super) fn available(&self) -> Result<()> {
        let slot = self
            .0
            .lock()
            .map_err(|_| anyhow::anyhow!("Watch lock failed"))?;
        ensure!(
            slot.as_ref().is_none_or(|w| w.thread.is_finished()),
            "A design watch is already running"
        );
        Ok(())
    }
    pub fn status(&self) -> Result<Value> {
        let slot = self
            .0
            .lock()
            .map_err(|_| anyhow::anyhow!("Watch lock failed"))?;
        let Some(w) = slot.as_ref() else {
            return Ok(json!({"running":false,"phase":"idle"}));
        };
        let mut v = w
            .state
            .lock()
            .map_err(|_| anyhow::anyhow!("Watch report failed"))?
            .clone();
        v["running"] = json!(!w.thread.is_finished());
        v["stop_requested"] = json!(w.stop.load(Ordering::Acquire));
        Ok(v)
    }
    pub fn stop(&self, p: StopDesignWatch) -> Result<Value> {
        {
            let slot = self
                .0
                .lock()
                .map_err(|_| anyhow::anyhow!("Watch lock failed"))?;
            let w = slot.as_ref().context("No design watch")?;
            ensure!(w.id == p.watch_id, "Watch identifier changed");
            w.signal();
        }
        self.status()
    }
    pub fn request_stop(&self) {
        if let Ok(slot) = self.0.lock()
            && let Some(w) = slot.as_ref()
        {
            w.signal();
        }
    }
    pub fn shutdown(&self) {
        if let Ok(mut slot) = self.0.lock()
            && let Some(w) = slot.take()
        {
            w.signal();
            let _ = w.thread.join();
        }
    }
    pub(super) fn start(
        &self,
        mut req: SyncReview,
        opt: WatchOptions,
        gate: crate::worker::Gate,
    ) -> Result<Value> {
        opt.validate()?;
        ensure!(
            req.snapshot.is_none() && req.resolutions.is_none() && req.baseline_sha256.is_some(),
            "Expected a managed live table"
        );
        let canonical = fs::canonicalize(&req.path)?;
        let id = hash(req.path.as_bytes());
        let initial = json!({"watch_id":id,"path":req.path,"variant":req.variant,"document_id":req.document_id,
            "interval_seconds":opt.interval_seconds,"duration_seconds":opt.duration_seconds,
            "baseline_sha256":req.baseline_sha256,"running":true,"phase":"waiting","polls":0,"revisions":0});
        self.start_loop(
            id,
            initial,
            opt,
            gate,
            "inventor-design-watch",
            move |flag, _| cycle(&mut req, &canonical, flag),
        )
    }
    pub(in crate::modeling) fn start_loop(
        &self,
        id: String,
        initial: Value,
        opt: WatchOptions,
        gate: crate::worker::Gate,
        name: &str,
        mut task: impl FnMut(&AtomicBool, u64) -> Result<WatchTick> + Send + 'static,
    ) -> Result<Value> {
        opt.validate()?;
        let mut slot = self
            .0
            .lock()
            .map_err(|_| anyhow::anyhow!("Watch lock failed"))?;
        ensure!(
            slot.as_ref().is_none_or(|w| w.thread.is_finished()),
            "Watch already running"
        );
        let state = Arc::new(Mutex::new(initial.clone()));
        let stop = Arc::new(AtomicBool::new(false));
        let flag = stop.clone();
        let report = state.clone();
        let handle = thread::Builder::new().name(name.into()).spawn(move || {
            let start = Instant::now();
            let duration = Duration::from_secs(opt.duration_seconds);
            let delay = Duration::from_secs(opt.interval_seconds);
            let mut polls = 0;
            let mut revisions = 0;
            let set = |phase: &str, event: Option<Value>, n: u64, r: u64| {
                if let Ok(mut state) = report.lock() {
                    state["phase"] = json!(phase);
                    state["polls"] = json!(n);
                    state["revisions"] = json!(r);
                    if let Some(v) = event {
                        if let Some(h) = v.pointer("/output/baseline_sha256") {
                            state["baseline_sha256"] = h.clone();
                        }
                        state["last_event"] = v;
                    }
                }
            };
            loop {
                if flag.load(Ordering::Acquire) {
                    set("stopped", None, polls, revisions);
                    break;
                }
                if start.elapsed() >= duration {
                    set("expired", None, polls, revisions);
                    break;
                }
                thread::park_timeout(delay.min(duration.saturating_sub(start.elapsed())));
                if flag.load(Ordering::Acquire) || start.elapsed() >= duration {
                    continue;
                }
                polls += 1;
                let Some(_busy) = gate.try_enter() else {
                    set("server_busy", None, polls, revisions);
                    continue;
                };
                set("checking", None, polls, revisions);
                let result = crate::com::Apartment::enter().and_then(|_sta| task(&flag, polls));
                match result {
                    Ok(WatchTick::Idle(phase)) => set(phase, None, polls, revisions),
                    Ok(WatchTick::Conflict(v)) => {
                        set("needs_review", Some(v), polls, revisions);
                        break;
                    }
                    Ok(WatchTick::Written(v)) => {
                        revisions += 1;
                        set("synchronized", Some(v), polls, revisions);
                    }
                    Err(e) => {
                        set(
                            "failed",
                            Some(json!({"error":format!("{e:#}")})),
                            polls,
                            revisions,
                        );
                        break;
                    }
                }
            }
        })?;
        *slot = Some(Worker {
            id,
            stop,
            state,
            thread: handle,
        });
        Ok(initial)
    }
}

pub(in crate::modeling) enum WatchTick {
    Idle(&'static str),
    Conflict(Value),
    Written(Value),
}

fn exclusive(path: &str, expected: &Path) -> Result<Option<File>> {
    ensure!(
        fs::canonicalize(path)? == expected,
        "Managed workbook path changed"
    );
    let file = match OpenOptions::new()
        .read(true)
        .write(true)
        .share_mode(0)
        .custom_flags(FILE_FLAG_OPEN_REPARSE_POINT.0)
        .open(path)
    {
        Err(e) if matches!(e.raw_os_error(), Some(32 | 33)) => return Ok(None),
        other => other?,
    };
    let meta = file.metadata()?;
    ensure!(
        meta.is_file() && meta.file_attributes() & FILE_ATTRIBUTE_REPARSE_POINT.0 == 0,
        "Expected a regular workbook"
    );
    let mut info = BY_HANDLE_FILE_INFORMATION::default();
    // The borrowed file remains open for the entire metadata query.
    unsafe {
        GetFileInformationByHandle(HANDLE(file.as_raw_handle()), &mut info)?;
    }
    ensure!(
        info.nNumberOfLinks == 1,
        "Refusing to modify a hard-linked workbook"
    );
    Ok(Some(file))
}
fn replace(file: &mut File, data: &[u8]) -> Result<()> {
    file.rewind()?;
    file.write_all(data)?;
    file.set_len(data.len() as u64)?;
    file.sync_all()?;
    file.rewind()?;
    ensure!(
        bytes(file)? == data,
        "Managed workbook write verification failed"
    );
    Ok(())
}
fn cycle(req: &mut SyncReview, canonical: &Path, cancel: &AtomicBool) -> Result<WatchTick> {
    let Some(mut file) = exclusive(&req.path, canonical)? else {
        return Ok(WatchTick::Idle("workbook_busy"));
    };
    let data = bytes(&file)?;
    let job = Prepared::from_bytes(req, &data)?;
    if !job.plan.ready {
        return Ok(WatchTick::Conflict(job.plan.report));
    }
    if !job.plan.changed {
        return Ok(WatchTick::Idle("up_to_date"));
    }
    if cancel.load(Ordering::Acquire) {
        return Ok(WatchTick::Idle("stopping"));
    }
    let root = Path::new(&req.path)
        .parent()
        .context("Missing managed directory")?;
    let dir = tempfile::Builder::new()
        .prefix("revision-")
        .tempdir_in(root)?
        .keep();
    let result = job
        .commit(&dir, &data)
        .with_context(|| format!("Review state and recovery files in {}", dir.display()))?;
    let write = || -> Result<Vec<u8>> {
        let updated = bytes(File::open(dir.join("Parameters.xlsx"))?)?;
        ensure!(
            result["output"]["sha256"] == hash(&updated),
            "Staged workbook changed"
        );
        Ok(updated)
    };
    let updated = write()
        .with_context(|| format!("Model may be updated. Reconcile with {}", dir.display()))?;
    if let Err(e) = replace(&mut file, &updated) {
        let recovery = replace(&mut file, &data);
        bail!(
            "Reconciliation needed. Model may have changed. Managed copy update failed: {e:#}. Original file restoration: {recovery:?}. Both versions at {}",
            dir.display()
        );
    }
    req.baseline_sha256 = Some(
        result["output"]["baseline_sha256"]
            .as_str()
            .context("No new baseline")?
            .into(),
    );
    Ok(WatchTick::Written(result))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn request(dir: &Path) -> Result<SyncReview> {
        let path = dir.join("Parameters.xlsx");
        let table = Table::from_rows(&[Row {
            name: "Height".into(),
            expr: "10 mm".into(),
            units: "mm".into(),
            proposed: "10 mm".into(),
        }]);
        fs::write(&path, table.write()?)?;
        Ok(SyncReview {
            document_id: "part".into(),
            path: path.to_str().unwrap().into(),
            variant: "Variant A".into(),
            baseline_sha256: Some(baseline("part", &table.rows())),
            snapshot: None,
            resolutions: None,
        })
    }
    fn source(req: &mut SyncReview, dir: &Path, value: &str) -> Result<()> {
        let path = dir.join("model.json");
        let data = serde_json::to_vec(
            &json!({"document_id":"part","parameters":[{"name":"Height","expression":value,"units":"mm"}]}),
        )?;
        fs::write(&path, &data)?;
        req.snapshot = Some(SnapshotSource {
            path: path.to_str().unwrap().into(),
            sha256: hash(&data),
        });
        Ok(())
    }
    #[test]
    fn poll_lifecycle() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let mut req = request(dir.path())?;
        source(&mut req, dir.path(), "10 mm")?;
        let key = fs::canonicalize(&req.path)?;
        let stop = AtomicBool::new(false);
        assert!(matches!(
            cycle(&mut req, &key, &stop)?,
            WatchTick::Idle("up_to_date")
        ));
        source(&mut req, dir.path(), "18 mm")?;
        let lock = OpenOptions::new().read(true).share_mode(1).open(&key)?;
        assert!(matches!(
            cycle(&mut req, &key, &stop)?,
            WatchTick::Idle("workbook_busy")
        ));
        drop(lock);
        let WatchTick::Written(update) = cycle(&mut req, &key, &stop)? else {
            bail!("Missing revision")
        };
        assert_eq!(update["model_written"], false);
        local(update["backup"]["path"].as_str().unwrap(), &["json"])?;
        local(update["output"]["path"].as_str().unwrap(), &["xlsx"])?;
        let saved_snapshot = &update["output"]["snapshot"];
        verified(
            saved_snapshot["path"].as_str().unwrap(),
            saved_snapshot["sha256"].as_str().unwrap(),
        )?;
        assert_eq!(update["output"]["sha256"], hash(&fs::read(&key)?));
        assert!(matches!(
            cycle(&mut req, &key, &stop)?,
            WatchTick::Idle("up_to_date")
        ));
        let mut table = Table::parse(&fs::read(&key)?, &req.variant, true)?;
        assert_eq!(table.data[0][1], "18 mm");
        table.data[0][3] = "25 mm".into();
        fs::write(&key, table.write()?)?;
        source(&mut req, dir.path(), "21 mm")?;
        let edited = fs::read(&key)?;
        let WatchTick::Conflict(diff) = cycle(&mut req, &key, &stop)? else {
            bail!("Expected conflict")
        };
        assert_eq!(diff["conflicts"], json!(["Height"]));
        assert_eq!(edited, fs::read(&key)?);
        source(&mut req, dir.path(), "18 mm")?;
        stop.store(true, Ordering::Release);
        assert!(matches!(
            cycle(&mut req, &key, &stop)?,
            WatchTick::Idle("stopping")
        ));
        stop.store(false, Ordering::Release);
        let WatchTick::Written(revision) = cycle(&mut req, &key, &stop)? else {
            bail!("Expected model edit")
        };
        let saved: Model = serde_json::from_slice(&fs::read(
            revision["output"]["snapshot"]["path"].as_str().unwrap(),
        )?)?;
        assert_eq!(saved.parameters[0].expression, "25 mm");
        assert_eq!(
            fs::read(revision["backup"]["workbook"].as_str().unwrap())?,
            edited
        );
        fs::hard_link(&key, dir.path().join("linked.xlsx"))?;
        assert!(exclusive(&req.path, &key).is_err());
        Ok(())
    }
    #[test]
    fn stop_only_matching_worker() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let req = request(dir.path())?;
        let opt = WatchOptions {
            interval_seconds: 20,
            duration_seconds: 100,
        };
        let watcher = DesignWatcher::default();
        assert_eq!(watcher.status()?["phase"], "idle");
        let gate = crate::worker::Gate::default();
        let _busy = gate.try_enter().unwrap();
        let state = watcher.start(req, opt, gate)?;
        assert!(watcher.available().is_err());
        assert!(
            watcher
                .stop(StopDesignWatch {
                    watch_id: "different".into()
                })
                .is_err()
        );
        let id = state["watch_id"].as_str().unwrap().to_owned();
        let out = watcher.stop(StopDesignWatch { watch_id: id })?;
        assert_eq!(out["stop_requested"], true);
        watcher.shutdown();
        assert_eq!(watcher.status()?["running"], false);
        Ok(())
    }
}
