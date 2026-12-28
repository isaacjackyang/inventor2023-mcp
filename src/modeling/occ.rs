//! Isolated, bounded execution of embedded geometry workers.
use super::*;
use std::io::Write;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

const PYTHON: &str = r"C:\Program Files\FreeCAD 1.1\bin\python.exe";

pub(super) fn run(dir: &std::path::Path, script: &str) -> Result<Value> {
    let mut command = Command::new(PYTHON);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        command.creation_flags(0x08000000);
    }
    let mut child = command
        .args(["-I", "-S", "-B", "-X", "utf8", "-"])
        .current_dir(dir)
        .env_clear()
        .env(
            "SystemRoot",
            std::env::var_os("SystemRoot").context("Missing Windows root")?,
        )
        .env("TEMP", dir)
        .env("TMP", dir)
        .env("PATH", r"C:\Program Files\FreeCAD 1.1\bin")
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .context("This operation requires the local FreeCAD 1.1 Python installation")?;
    let mut wait = || -> Result<()> {
        child
            .stdin
            .take()
            .context("No worker input")?
            .write_all(script.as_bytes())?;
        let start = Instant::now();
        loop {
            if let Some(status) = child.try_wait()? {
                ensure!(
                    status.success(),
                    "OpenCascade worker failed. Verify the PythonOCC installation in FreeCAD 1.1"
                );
                return Ok(());
            }
            ensure!(
                start.elapsed() < Duration::from_secs(240),
                "OpenCascade operation exceeded 240 seconds"
            );
            std::thread::sleep(Duration::from_millis(30));
        }
    };
    if let Err(e) = wait() {
        let _ = child.kill();
        let _ = child.wait();
        return Err(e);
    }
    let report = dir.join("report.json");
    let meta = std::fs::symlink_metadata(&report)?;
    ensure!(
        meta.is_file() && meta.len() <= 1024 * 1024,
        "Invalid recognition report"
    );
    let value: Value = serde_json::from_slice(&std::fs::read(&report)?)?;
    if let Some(error) = value["error"].as_str() {
        bail!("OpenCascade: {error}");
    }
    Ok(value)
}
