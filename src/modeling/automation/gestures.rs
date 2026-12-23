//! Record the effects of navigation in one Inventor viewport. No desktop
//! hooks, input simulation, command names or operating-system events.
use super::*;
use crate::worker::Gate;
use serde::Serialize;
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicU8, Ordering},
    },
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

mod camera;
use camera::{Pose, View};

request!(GestureStart {
    /// Exact active IPT or IAM from inspect. Use an orthographic view.
    document_id: String,
    /// Current ModelGeometryVersion, e.g. from part_tree or assembly_feature_tree.
    geometry_version: String,
    /// Between 100 and 2500 ms. Default 350. Only changed cameras are retained.
    interval_ms: Option<u64>,
    /// Automatic finish after 2 to 900 seconds. Default 120.
    duration_seconds: Option<u64>
});
request!(GestureStop {
    /// The recording_id returned by gesture_start.
    recording_id: String
});
request!(GestureReplay {
    /// Original document from gesture_start.
    document_id: String,
    geometry_version: String,
    /// Absolute local path of the completed camera.json.
    path: String,
    /// Expected SHA-256 returned by gesture_status.
    sha256: String,
    /// Inspect and validate the file only, without accessing Inventor.
    #[serde(default)]
    validate_only: bool
});

const LIMIT: usize = 256;
const FORMAT: &str = "inventor-camera-v1";

#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
enum Gesture {
    Start,
    Pan,
    Zoom,
    Orbit,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Frame {
    at_ms: u64,
    gesture: Gesture,
    camera: Pose,
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Trace {
    format: String,
    document_id: String,
    geometry_version: String,
    viewport_px: [i32; 2],
    frames: Vec<Frame>,
    frame_count: usize,
    complete: bool,
}

impl Trace {
    fn check(&self, document_id: &str, version: &str) -> Result<()> {
        ensure!(
            self.format == FORMAT
                && self.complete
                && self.frame_count == self.frames.len()
                && (2..=LIMIT).contains(&self.frames.len()),
            "Incomplete camera recording"
        );
        ensure!(
            !self.document_id.is_empty() && self.document_id == document_id,
            "Wrong gesture document"
        );
        ensure!(
            !version.is_empty() && self.geometry_version == version,
            "Stale gesture geometry"
        );
        ensure!(
            self.viewport_px
                .into_iter()
                .all(|side| (1..=131072).contains(&side)),
            "Invalid viewport dimensions"
        );
        let first = &self.frames[0];
        first.camera.check()?;
        ensure!(
            first.at_ms == 0 && first.gesture == Gesture::Start,
            "Missing starting camera"
        );
        for pair in self.frames.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            b.camera.check()?;
            ensure!(
                b.at_ms > a.at_ms && b.at_ms <= 3_600_000,
                "Invalid frame time"
            );
            ensure!(
                a.camera.change(&b.camera) == Some(b.gesture),
                "Invalid camera transition"
            );
        }
        Ok(())
    }
    fn summary(&self) -> Value {
        let count = |op| self.frames.iter().filter(|f| f.gesture == op).count();
        json!({
            "document_id":self.document_id, "geometry_version":self.geometry_version,
            "frame_count":self.frame_count, "first":self.frames[0].camera,
            "last":self.frames[self.frames.len()-1].camera,
            "gestures":{"pan":count(Gesture::Pan),"zoom":count(Gesture::Zoom),"orbit":count(Gesture::Orbit)},
            "orthographic":true,"viewport_px":self.viewport_px
        })
    }
    fn read(p: &GestureReplay) -> Result<Self> {
        let trace: Self = serde_json::from_slice(&verified(&p.path, &p.sha256)?)?;
        trace.check(&p.document_id, &p.geometry_version)?;
        Ok(trace)
    }
    fn publish(mut self) -> Result<Value> {
        ensure!(self.frames.len() > 1, "No viewport movement recorded");
        self.frame_count = self.frames.len();
        self.complete = true;
        self.check(&self.document_id, &self.geometry_version)?;
        let bytes = serde_json::to_vec_pretty(&self)?;
        let folder = tempfile::Builder::new()
            .prefix("gestures-")
            .tempdir_in(output_dir()?)?;
        let path = folder.path().join("camera.json");
        save_new(&path, &bytes)?;
        let _ = folder.keep();
        let mut result = self.summary();
        result["path"] = json!(path);
        result["sha256"] = json!(hash(&bytes));
        Ok(result)
    }
}

const RUN: u8 = 0;
const STOP: u8 = 1;
const CANCEL: u8 = 2;

struct Worker {
    id: String,
    signal: Arc<AtomicU8>,
    report: Arc<Mutex<Value>>,
    thread: JoinHandle<()>,
}
impl Worker {
    fn cancel(&self) {
        self.signal.store(CANCEL, Ordering::Release);
        self.thread.thread().unpark();
    }
}

#[derive(Clone, Default)]
pub struct GestureRecorder(Arc<Mutex<Option<Worker>>>);

impl GestureRecorder {
    fn slot(&self) -> Result<std::sync::MutexGuard<'_, Option<Worker>>> {
        self.0
            .lock()
            .map_err(|_| anyhow::anyhow!("Camera recorder unavailable"))
    }
    fn idle(&self) -> Result<()> {
        ensure!(
            self.slot()?.as_ref().is_none_or(|w| w.thread.is_finished()),
            "A gesture recording is already running"
        );
        Ok(())
    }
    pub fn start(&self, a: &Obj, p: GestureStart, gate: Gate) -> Result<Value> {
        let interval = p.interval_ms.unwrap_or(350);
        let seconds = p.duration_seconds.unwrap_or(120);
        ensure!(
            (100..=2500).contains(&interval)
                && (2..=900).contains(&seconds)
                && interval < 1000 * seconds,
            "Invalid gesture interval or duration"
        );
        self.idle()?;
        let view = View::open(a, &p.document_id, &p.geometry_version)?;
        let camera = view.read(a)?;
        let trace = Trace {
            format: FORMAT.into(),
            document_id: p.document_id,
            geometry_version: p.geometry_version,
            viewport_px: view.size(),
            frames: vec![Frame {
                at_ms: 0,
                gesture: Gesture::Start,
                camera,
            }],
            complete: false,
            frame_count: 0,
        };
        let id = hash(
            format!(
                "{}-{:?}-{}",
                trace.document_id,
                std::time::SystemTime::now(),
                std::process::id()
            )
            .as_bytes(),
        );
        let initial = json!({"recording_id":id, "running":true, "phase":"recording","polls":0,
              "document_id":trace.document_id,"geometry_version":trace.geometry_version,
              "interval_ms":interval,"duration_seconds":seconds, "frame_count":1,
              "last":camera,"frame_limit":LIMIT,"orthographic":true,"viewport_px":view.size()});
        let report = Arc::new(Mutex::new(initial.clone()));
        let signal = Arc::new(AtomicU8::new(RUN));
        let mgr = Capture {
            gate,
            view,
            trace,
            signal: signal.clone(),
            report: report.clone(),
            delay: Duration::from_millis(interval),
            duration: Duration::from_secs(seconds),
        };
        let mut slot = self.slot()?;
        ensure!(
            slot.as_ref().is_none_or(|w| w.thread.is_finished()),
            "A gesture recording is already running"
        );
        let completion = report.clone();
        let worker = thread::Builder::new()
            .name("inventor-camera".into())
            .spawn(move || {
                let done = mgr.run();
                if let Ok(mut state) = completion.lock() {
                    match done {
                        Ok(Some(Value::Object(values))) => {
                            state["phase"] = json!("complete");
                            if let Some(entry) = state.as_object_mut() {
                                entry.extend(values);
                            }
                        }
                        Ok(_) => state["phase"] = json!("cancelled"),
                        Err(e) => {
                            state["phase"] = json!("failed");
                            state["error"] = json!(format!("{e:#}"));
                        }
                    }
                }
            })?;
        *slot = Some(Worker {
            id,
            signal,
            report,
            thread: worker,
        });
        Ok(initial)
    }
    pub fn status(&self) -> Result<Value> {
        let slot = self.slot()?;
        let Some(w) = slot.as_ref() else {
            return Ok(json!({"running":false,"phase":"idle"}));
        };
        let finished = w.thread.is_finished();
        let mut report = w
            .report
            .lock()
            .map_err(|_| anyhow::anyhow!("Camera report unavailable"))?
            .clone();
        if finished && report["phase"] == "recording" {
            report["phase"] = json!("failed");
            report["error"] = json!("Recording thread terminated unexpectedly");
        }
        report["running"] = json!(!finished);
        report["stop_requested"] = json!(w.signal.load(Ordering::Acquire) != RUN);
        Ok(report)
    }
    pub fn stop(&self, p: GestureStop) -> Result<Value> {
        {
            let slot = self.slot()?;
            let w = slot.as_ref().context("No gesture recording")?;
            ensure!(
                w.id == p.recording_id,
                "Gesture recording identifier changed"
            );
            let _ = w
                .signal
                .compare_exchange(RUN, STOP, Ordering::AcqRel, Ordering::Acquire);
            w.thread.thread().unpark();
        }
        self.status()
    }
    pub fn request_stop(&self) {
        if let Ok(slot) = self.0.lock()
            && let Some(w) = slot.as_ref()
        {
            w.cancel();
        }
    }
    pub fn shutdown(&self) {
        if let Ok(mut slot) = self.0.lock()
            && let Some(w) = slot.take()
        {
            w.cancel();
            let _ = w.thread.join();
        }
    }
    pub fn validate(&self, p: GestureReplay) -> Result<Value> {
        ensure!(p.validate_only, "Expected validate_only");
        let mut result = Trace::read(&p)?.summary();
        result["validate_only"] = json!(true);
        result["replayed"] = json!(false);
        Ok(result)
    }
    pub fn replay(&self, a: &Obj, p: GestureReplay) -> Result<Value> {
        ensure!(!p.validate_only, "Use validation without a document");
        self.idle()?;
        let trace = Trace::read(&p)?;
        let view = View::open(a, &p.document_id, &p.geometry_version)?;
        let previous = view.read(a)?;
        ensure!(
            view.matches_size(trace.viewport_px),
            "Reproduce the recording's viewport aspect ratio"
        );
        let run = (|| -> Result<Pose> {
            let mut last = previous;
            for (i, frame) in trace.frames.iter().enumerate() {
                last = view
                    .apply(a, frame.camera)
                    .with_context(|| format!("Camera frame {}", i + 1))?;
            }
            Ok(last)
        })();
        let last = match run {
            Ok(last) => last,
            Err(error) => match view.apply(a, previous) {
                Ok(_) => return Err(error.context("Replay failed. Prior camera restored")),
                Err(reason) => {
                    return Err(error.context(format!(
                        "Replay failed. Prior camera could not be restored: {reason:#}"
                    )));
                }
            },
        };
        let mut result = trace.summary();
        result["validate_only"] = json!(false);
        result["replayed"] = json!(true);
        result["verified_frames"] = json!(trace.frames.len());
        result["observed"] = json!(last);
        result["dirty"] = json!(view.dirty);
        Ok(result)
    }
}

struct Capture {
    gate: Gate,
    view: View,
    trace: Trace,
    signal: Arc<AtomicU8>,
    report: Arc<Mutex<Value>>,
    delay: Duration,
    duration: Duration,
}
impl Capture {
    fn run(mut self) -> Result<Option<Value>> {
        let start = Instant::now();
        let mut polls = 0u64;
        let mut closing = None;
        loop {
            let signal = self.signal.load(Ordering::Acquire);
            if signal == CANCEL {
                return Ok(None);
            }
            if signal == STOP || start.elapsed() >= self.duration {
                let since = closing.get_or_insert_with(Instant::now);
                ensure!(
                    since.elapsed() < Duration::from_secs(30),
                    "Could not sample final viewport"
                );
            }
            if closing.is_none() {
                thread::park_timeout(
                    self.delay
                        .min(self.duration.saturating_sub(start.elapsed())),
                );
            }
            if self.signal.load(Ordering::Acquire) == CANCEL {
                return Ok(None);
            }
            let Some(_permit) = self.gate.try_enter() else {
                if closing.is_some() {
                    thread::park_timeout(Duration::from_millis(100));
                }
                continue;
            };
            let current = {
                let _sta = crate::com::Apartment::enter()?;
                let a = connect()?;
                self.view.read(&a)?
            };
            polls += 1;
            let previous = self.trace.frames.last().context("Missing initial camera")?;
            if let Some(gesture) = previous.camera.change(&current) {
                ensure!(
                    self.trace.frames.len() < LIMIT,
                    "Camera frame limit reached. Record a shorter gesture"
                );
                self.trace.frames.push(Frame {
                    at_ms: (start.elapsed().as_millis() as u64).max(previous.at_ms + 1),
                    gesture,
                    camera: current,
                });
            }
            if let Ok(mut report) = self.report.lock() {
                report["polls"] = json!(polls);
                report["frame_count"] = json!(self.trace.frames.len());
                report["last"] = json!(current);
                report["gesture"] = json!(self.trace.frames.last().map(|f| f.gesture));
            }
            if closing.is_some() {
                if self.signal.load(Ordering::Acquire) == CANCEL {
                    return Ok(None);
                }
                return self.trace.publish().map(Some);
            }
        }
    }
}

#[cfg(test)]
mod tests;
