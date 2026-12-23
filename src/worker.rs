//! Serialize STA requests and watcher ticks. The permit belongs to the actual
//! worker, so a disconnected client cannot interrupt transaction cleanup.
use anyhow::{Result, anyhow, ensure};
use std::{sync::Arc, time::Duration};
use tokio::sync::{OwnedSemaphorePermit, Semaphore, oneshot};

#[derive(Clone)]
pub(crate) struct Gate(Arc<Semaphore>);

impl Default for Gate {
    fn default() -> Self {
        Self(Arc::new(Semaphore::new(1)))
    }
}

impl Gate {
    pub(crate) fn try_enter(&self) -> Option<OwnedSemaphorePermit> {
        self.0.clone().try_acquire_owned().ok()
    }

    pub(crate) async fn drain(&self) {
        // Queued acquisition is reserved for shutdown. Normal requests and
        // watcher ticks always try once and never queue behind a mutation.
        if let Ok(_idle) = self.0.acquire().await {
            self.0.close();
        }
    }

    pub(crate) async fn run<T: Send + 'static>(
        &self,
        timeout: Duration,
        work: impl FnOnce() -> Result<T> + Send + 'static,
    ) -> Result<T> {
        let permit = self
            .try_enter()
            .ok_or_else(|| anyhow!("Inventor busy. No operation queued."))?;
        let (tx, rx) = oneshot::channel();
        std::thread::Builder::new()
            .name("inventor-sta".into())
            .spawn(move || {
                let result = work();
                drop(permit);
                if let Err(late) = tx.send(result) {
                    eprintln!(
                        "Inventor worker finished after response channel closed (success={})",
                        late.is_ok()
                    );
                }
            })?;
        tokio::time::timeout(timeout, rx).await
            .map_err(|_| anyhow!("Timeout. Inventor may still be working or showing a dialog. Inspect before retrying."))?
            .map_err(|_| anyhow!("COM worker failed. Inspect the active document."))?
    }
}

pub(crate) fn timeout(value: Option<&str>) -> Result<Duration> {
    let seconds = value.unwrap_or("50").parse::<u64>()?;
    ensure!(
        (1..=3600).contains(&seconds),
        "INVENTOR_MCP_TIMEOUT_SECONDS must be 1 to 3600"
    );
    Ok(Duration::from_secs(seconds))
}

pub(crate) fn motion_timeout(explicit: bool, default: Duration) -> Duration {
    if explicit {
        default
    } else {
        Duration::from_secs(600)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc;

    #[test]
    fn group_timeout_respects_explicit_config() {
        assert_eq!(
            motion_timeout(false, Duration::from_secs(50)).as_secs(),
            600
        );
        for seconds in [1, 50, 900] {
            assert_eq!(
                motion_timeout(true, Duration::from_secs(seconds)).as_secs(),
                seconds
            );
        }
    }
    #[test]
    fn response_timeout_settings() {
        assert_eq!(timeout(None).unwrap().as_secs(), 50);
        for v in ["1", "300", "3600"] {
            assert_eq!(timeout(Some(v)).unwrap().as_secs().to_string(), v);
        }
        for v in ["0", "3601", "-1", "1.2", ""] {
            assert!(timeout(Some(v)).is_err());
        }
    }

    #[tokio::test(flavor = "current_thread")]
    async fn timeout_does_not_abandon_a_worker_on_eof() {
        let gate = Gate::default();
        let (release, wait) = mpsc::channel();
        let (rolled_back, observed) = mpsc::channel();
        let result = gate
            .run(Duration::from_millis(5), move || {
                wait.recv_timeout(Duration::from_secs(10))?;
                rolled_back.send(())?;
                Ok(())
            })
            .await;
        assert!(result.unwrap_err().to_string().contains("Timeout"));
        let busy = gate.run(Duration::from_secs(1), || Ok(())).await;
        assert!(
            busy.unwrap_err()
                .to_string()
                .contains("No operation queued")
        );
        let done = gate.clone();
        let shutdown = tokio::spawn(async move { done.drain().await });
        tokio::task::yield_now().await;
        assert!(!shutdown.is_finished());
        release.send(()).unwrap();
        shutdown.await.unwrap();
        assert!(observed.try_recv().is_ok());
        assert!(gate.try_enter().is_none());
    }

    #[tokio::test(flavor = "current_thread")]
    async fn disconnected_request_and_watcher_share_exclusion() {
        let gate = Gate::default();
        let (tx, rx) = oneshot::channel();
        let (release, wait) = mpsc::channel();
        let task_gate = gate.clone();
        let task = tokio::spawn(async move {
            task_gate
                .run(Duration::from_secs(30), move || {
                    tx.send(()).unwrap();
                    wait.recv_timeout(Duration::from_secs(10))?;
                    Ok(())
                })
                .await
        });
        rx.await.unwrap();
        task.abort();
        assert!(task.await.unwrap_err().is_cancelled());
        assert!(gate.try_enter().is_none());
        release.send(()).unwrap();
        gate.drain().await;
        assert!(gate.try_enter().is_none());
    }
}
