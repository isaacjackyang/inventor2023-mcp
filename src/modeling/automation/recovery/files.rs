//! Snapshot files are create-only. The recovery coordinator supplies a separately
//! authorized target, current digest and trusted snapshot digest for each restore.
use crate::modeling::references;
use anyhow::{Context, Result, ensure};
use sha2::{Digest, Sha256};
use std::{
    fs::{self, File, OpenOptions},
    io::{self, Read, Seek},
    os::windows::fs::OpenOptionsExt,
    path::{Path, PathBuf},
};
use windows::Win32::Storage::FileSystem::{
    DELETE, FILE_ATTRIBUTE_REPARSE_POINT, FILE_FLAG_BACKUP_SEMANTICS, FILE_FLAG_OPEN_REPARSE_POINT,
    FILE_GENERIC_READ, FILE_GENERIC_WRITE, FILE_LIST_DIRECTORY, FILE_READ_ATTRIBUTES,
    FILE_SHARE_DELETE, FILE_SHARE_READ, FILE_SHARE_WRITE,
};

mod native;

fn leaf(name: &str) -> Result<()> {
    ensure!(
        !name.is_empty()
            && name.encode_utf16().count() <= 255
            && name.trim() == name
            && !name.ends_with('.')
            && !name
                .chars()
                .any(|c| c.is_control() || "<>:\"/\\|?*".contains(c)),
        "Expected one unambiguous local filename"
    );
    let stem = name
        .split('.')
        .next()
        .unwrap_or_default()
        .trim_end()
        .to_ascii_uppercase();
    ensure!(
        !matches!(
            stem.as_str(),
            "CON" | "PRN" | "AUX" | "NUL" | "CONIN$" | "CONOUT$"
        ) && !["COM", "LPT"]
            .iter()
            .any(|p| stem
                .strip_prefix(p)
                .is_some_and(|s| s.chars().count() == 1 && s.chars().all(char::is_numeric))),
        "Reserved device name"
    );
    Ok(())
}

fn validate(path: &Path) -> Result<()> {
    let s = path.to_str().context("Invalid Unicode in path")?;
    let raw = s.as_bytes();
    ensure!(
        raw.len() >= 3
            && raw[0].is_ascii_alphabetic()
            && raw[1] == b':'
            && matches!(raw[2], b'/' | b'\\'),
        "Expected an absolute drive path"
    );
    if !s[3..].is_empty() {
        for part in s[3..].split(['\\', '/']) {
            leaf(part)?;
        }
    }
    native::local_drive(raw[0])
}

// Walk from the volume root outwards. Keep each direct directory handle
// open without delete sharing until the file operation finishes.
fn pin(path: &Path) -> Result<Vec<File>> {
    validate(path)?;
    let mut chain = path.ancestors().collect::<Vec<_>>();
    chain.reverse();
    chain
        .into_iter()
        .map(|item| {
            let folder = OpenOptions::new()
                .access_mode(FILE_LIST_DIRECTORY.0 | FILE_READ_ATTRIBUTES.0)
                .share_mode(FILE_SHARE_READ.0 | FILE_SHARE_WRITE.0)
                .custom_flags(FILE_FLAG_BACKUP_SEMANTICS.0 | FILE_FLAG_OPEN_REPARSE_POINT.0)
                .open(item)
                .with_context(|| format!("Cannot pin directory {}", item.display()))?;
            let info = native::info(&folder)?;
            ensure!(
                folder.metadata()?.is_dir()
                    && info.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT.0 == 0,
                "Refusing redirected or non-directory parent {}",
                item.display()
            );
            native::name(&folder, item)?;
            Ok(folder)
        })
        .collect()
}

pub(super) fn dir(path: &Path) -> Result<PathBuf> {
    let chain = pin(path)?;
    native::name(chain.last().context("Missing directory")?, path)
}

pub(super) fn child(parent: &Path, name: &str) -> Result<PathBuf> {
    leaf(name)?;
    Ok(dir(parent)?.join(name))
}

pub(super) fn create_dir(path: &Path) -> Result<()> {
    validate(path)?;
    let _parents = pin(path.parent().context("Missing snapshot parent")?)?;
    fs::create_dir(path)?;
    dir(path)?;
    Ok(())
}

fn extension(path: &Path) -> Result<&str> {
    path.extension()
        .and_then(|s| s.to_str())
        .context("Expected a file extension")
}

enum Access {
    // A visible Inventor document may have a writable handle open.
    Inspect,
    Exclusive,
    Replace,
}

struct Locked {
    file: File,
    canonical: PathBuf,
    _parents: Vec<File>,
}

impl Locked {
    fn open(path: &Path, access: Access) -> Result<Self> {
        validate(path)?;
        let parents = pin(path.parent().context("Missing file parent")?)?;
        let share = match access {
            Access::Inspect => FILE_SHARE_READ.0 | FILE_SHARE_WRITE.0 | FILE_SHARE_DELETE.0,
            Access::Exclusive => 0,
            Access::Replace => FILE_SHARE_DELETE.0,
        };
        let file = OpenOptions::new()
            .read(true)
            .write(!matches!(access, Access::Inspect))
            .share_mode(share)
            .custom_flags(FILE_FLAG_OPEN_REPARSE_POINT.0)
            .open(path)
            .with_context(|| {
                format!(
                    "Cannot access {}. Check for locks or unsaved edits",
                    path.display()
                )
            })?;
        native::regular(&file)?;
        let canonical = native::name(&file, path)?;
        Ok(Self {
            file,
            canonical,
            _parents: parents,
        })
    }

    fn hash(&mut self) -> Result<String> {
        let before = self.file.metadata()?;
        let sha = file_hash(&mut self.file)?;
        let after = self.file.metadata()?;
        ensure!(
            before.len() == after.len() && before.modified()? == after.modified()?,
            "File changed while hashing"
        );
        native::same(&self.file, &self.canonical)?;
        Ok(sha)
    }
}

pub(super) fn file(path: &Path, ext: &str) -> Result<PathBuf> {
    ensure!(
        extension(path)?.eq_ignore_ascii_case(ext),
        "Expected a .{ext} file"
    );
    Ok(Locked::open(path, Access::Inspect)?.canonical)
}

pub(super) fn digest(bytes: &[u8]) -> String {
    references::hash(bytes)
}

fn file_hash(file: &mut File) -> Result<String> {
    file.rewind()?;
    let mut h = Sha256::new();
    let mut buf = [0u8; 16384];
    loop {
        let n = file.read(&mut buf)?;
        if n == 0 {
            return Ok(references::hex_hash(h.finalize().into()));
        }
        h.update(&buf[..n]);
    }
}

pub(super) fn hash(path: &Path) -> Result<String> {
    Locked::open(path, Access::Inspect)?.hash()
}

pub(super) fn exclusive(path: &Path) -> Result<String> {
    Locked::open(path, Access::Exclusive)?.hash()
}

pub(super) fn read(path: &Path, max: usize) -> Result<Vec<u8>> {
    let mut source = Locked::open(path, Access::Inspect)?;
    let mut data = Vec::new();
    ensure!(
        source.file.metadata()?.len() <= max as u64,
        "File exceeds {max} bytes"
    );
    (&source.file)
        .take((max as u64).saturating_add(1))
        .read_to_end(&mut data)?;
    ensure!(
        data.len() <= max && digest(&data) == source.hash()?,
        "File changed while reading"
    );
    Ok(data)
}

fn publish(path: &Path, old: Option<&str>, input: impl Read, expected: &str) -> Result<String> {
    validate(path)?;
    let parent = path.parent().context("Missing destination parent")?;
    let _parents = pin(parent)?;
    let (file, mut temporary) = tempfile::Builder::new()
        .prefix("mcp-snapshot-")
        .make_in(parent, |name| {
            OpenOptions::new()
                .access_mode(FILE_GENERIC_READ.0 | FILE_GENERIC_WRITE.0 | DELETE.0)
                .write(true)
                .create_new(true)
                .custom_flags(FILE_FLAG_OPEN_REPARSE_POINT.0)
                .share_mode(0)
                .open(name)
        })?
        .into_parts();
    // NamedTempFile drops its path before its handle. The exclusive Windows
    // handle must close first, including when unwinding a failed publication.
    let mut stage = file;
    let checked = match stage_and_rename(&mut stage, path, old, input, expected) {
        Ok(checked) => checked,
        Err(error) => {
            drop(stage);
            if let Err(cleanup) = temporary.close() {
                return Err(error.context(format!("Failed to remove staging file: {cleanup}")));
            }
            return Err(error);
        }
    };
    temporary.disable_cleanup(true);
    // Replacements must record the committed write before post-write
    // verification can fail. A fresh snapshot has no prior state.
    if old.is_none() {
        native::same(&stage, path)?;
    }
    Ok(checked)
}

fn stage_and_rename(
    stage: &mut File,
    path: &Path,
    old: Option<&str>,
    mut input: impl Read,
    expected: &str,
) -> Result<String> {
    io::copy(&mut input, stage)?;
    stage.sync_all()?;
    let checked = file_hash(stage)?;
    ensure!(checked == expected, "Snapshot source digest changed");
    native::regular(stage)?;
    // Lock the old file only after the potentially long staging copy. The
    // lock denies readers/writers and survives the same-folder rename.
    let current = if let Some(sha) = old {
        let mut actual = Locked::open(path, Access::Replace)?;
        native::compatible(&actual.file, stage)?;
        ensure!(
            actual.hash()? == sha,
            "Target changed since review: {}",
            path.display()
        );
        Some(actual)
    } else {
        None
    };
    native::rename(stage, path, current.is_some())?;
    Ok(checked)
}

pub(super) fn create(path: &Path, bytes: &[u8]) -> Result<String> {
    publish(path, None, bytes, &digest(bytes))
}

pub(super) fn copy(src: &Path, dst: &Path, expected_src: &str) -> Result<String> {
    let source = Locked::open(src, Access::Inspect)?;
    publish(dst, None, &source.file, expected_src)
}

pub(super) fn restore(
    path: &Path,
    expected_old: &str,
    src: &Path,
    expected_src: &str,
) -> Result<String> {
    let ext = extension(path)?;
    ensure!(
        ["ipt", "xlsx"].iter().any(|s| ext.eq_ignore_ascii_case(s))
            && extension(src)?.eq_ignore_ascii_case(ext),
        "Only a matching IPT or XLSX snapshot may replace the original"
    );
    let source = Locked::open(src, Access::Inspect)?;
    publish(path, Some(expected_old), &source.file, expected_src)
}

#[cfg(test)]
mod tests;
