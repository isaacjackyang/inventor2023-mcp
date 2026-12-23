//! Handle checks and one same-directory publication. Never downgrade a failed
//! atomic rename to deleting, truncating or rewriting the destination in place.
use super::*;
use std::{
    ffi::c_void,
    mem::{offset_of, size_of_val},
    os::windows::io::AsRawHandle,
};
use windows::{
    Win32::{
        Foundation::HANDLE,
        Storage::FileSystem::{
            BY_HANDLE_FILE_INFORMATION, FILE_ATTRIBUTE_ARCHIVE, FILE_ATTRIBUTE_NORMAL,
            FILE_NAME_NORMALIZED, FILE_RENAME_INFO, FILE_RENAME_INFO_0, FileRenameInfoEx,
            FileStreamInfo, GetDriveTypeW, GetFileInformationByHandle,
            GetFileInformationByHandleEx, GetFinalPathNameByHandleW, SetFileInformationByHandle,
            SetFileTime,
        },
    },
    core::PCWSTR,
};

fn handle(file: &File) -> HANDLE {
    HANDLE(file.as_raw_handle())
}

pub(super) fn local_drive(letter: u8) -> Result<()> {
    let root = [letter as u16, b':' as u16, b'\\' as u16, 0];
    // Terminated UTF-16 root. Only local removable, fixed and RAM disks.
    ensure!(
        matches!(unsafe { GetDriveTypeW(PCWSTR(root.as_ptr())) }, 2 | 3 | 6),
        "Use a local drive, not a network mapping"
    );
    Ok(())
}

pub(super) fn info(file: &File) -> Result<BY_HANDLE_FILE_INFORMATION> {
    let mut out = BY_HANDLE_FILE_INFORMATION::default();
    // Both the borrowed file and the result storage live through the call.
    unsafe { GetFileInformationByHandle(handle(file), &mut out)? };
    Ok(out)
}

pub(super) fn name(file: &File, expected: &Path) -> Result<PathBuf> {
    let mut buf = vec![0u16; 32768];
    // The binding uses the size of the supplied mutable slice.
    let n =
        unsafe { GetFinalPathNameByHandleW(handle(file), &mut buf, FILE_NAME_NORMALIZED) } as usize;
    ensure!(
        n > 0 && n < buf.len(),
        "Cannot verify the final local file path"
    );
    let actual = String::from_utf16(&buf[..n])?;
    let path = actual.strip_prefix(r"\\?\").unwrap_or(&actual);
    let input = expected
        .to_str()
        .context("Invalid local path")?
        .replace('/', r"\");
    ensure!(
        path.eq_ignore_ascii_case(&input),
        "Refusing a redirected path or short-name alias: {}",
        expected.display()
    );
    Ok(PathBuf::from(path))
}

pub(super) fn regular(file: &File) -> Result<()> {
    let meta = info(file)?;
    ensure!(
        file.metadata()?.is_file()
            && meta.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT.0 == 0
            && meta.nNumberOfLinks == 1,
        "Expected one regular file without redirects or hard links"
    );
    // A binary snapshot only represents the unnamed stream. Reject ADS,
    // including a list that does not fit in the bounded query buffer.
    let mut streams = [0u64; 64];
    unsafe {
        GetFileInformationByHandleEx(
            handle(file),
            FileStreamInfo,
            streams.as_mut_ptr().cast(),
            size_of_val(&streams) as u32,
        )
    }
    .context("Cannot rule out extra file streams")?;
    // FILE_STREAM_INFO starts with NextEntryOffset and StreamNameLength.
    // The unnamed stream is the first entry and the only one permitted.
    ensure!(
        streams[0] as u32 == 0,
        "Files with alternate data streams cannot be snapshotted"
    );
    Ok(())
}

pub(super) fn same(file: &File, path: &Path) -> Result<()> {
    let again = OpenOptions::new()
        .access_mode(0)
        .custom_flags(FILE_FLAG_OPEN_REPARSE_POINT.0)
        .open(path)?;
    let id = |f: &File| -> Result<_> {
        let i = info(f)?;
        ensure!(
            i.nNumberOfLinks == 1 && i.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT.0 == 0,
            "Target became a link"
        );
        Ok((i.dwVolumeSerialNumber, i.nFileIndexHigh, i.nFileIndexLow))
    };
    ensure!(
        id(file)? == id(&again)?,
        "File replaced while in use: {}",
        path.display()
    );
    Ok(())
}

#[link(name = "advapi32")]
unsafe extern "system" {
    #[link_name = "GetKernelObjectSecurity"]
    fn kernel_object_security(
        handle: *mut c_void,
        fields: u32,
        descriptor: *mut c_void,
        size: u32,
        needed: *mut u32,
    ) -> i32;
}

fn security(file: &File) -> Result<Vec<u8>> {
    // OWNER | GROUP | DACL | LABEL. Require a byte-identical descriptor on
    // the staged sibling, otherwise renaming would change access policy.
    let mut buf = vec![0u8; 65536];
    let mut used = 0u32;
    // The handle remains open. The API writes a self-relative descriptor
    // into the supplied buffer, reports the length and retains no pointers.
    let ok = unsafe {
        kernel_object_security(
            file.as_raw_handle(),
            1 | 2 | 4 | 16,
            buf.as_mut_ptr().cast(),
            buf.len() as u32,
            &mut used,
        )
    };
    if ok == 0 {
        return Err(io::Error::last_os_error()).context("Cannot verify file access policy");
    }
    ensure!(
        used > 0 && used as usize <= buf.len(),
        "Invalid security descriptor size"
    );
    buf.truncate(used as usize);
    Ok(buf)
}

pub(super) fn compatible(current: &File, stage: &File) -> Result<()> {
    let old = info(current)?;
    let mask = !(FILE_ATTRIBUTE_ARCHIVE.0 | FILE_ATTRIBUTE_NORMAL.0);
    ensure!(
        old.dwFileAttributes & mask == info(stage)?.dwFileAttributes & mask
            && security(current)? == security(stage)?,
        "Refusing a replacement that would change file attributes or access permissions"
    );
    // Preserve creation time on the sibling. Only its data timestamp advances.
    unsafe { SetFileTime(handle(stage), Some(&old.ftCreationTime), None, None)? };
    stage.sync_all()?;
    Ok(())
}

pub(super) fn rename(stage: &File, path: &Path, replace: bool) -> Result<()> {
    // FileRenameInfoEx resolves a relative name against the process working
    // directory. Always provide the complete validated drive path.
    let utf16 = path
        .to_str()
        .context("Invalid destination path")?
        .replace('/', r"\")
        .encode_utf16()
        .collect::<Vec<_>>();
    ensure!(utf16.len() < 32768, "Destination path too long");
    let bytes = size_of_val(&utf16[..]);
    let start = offset_of!(FILE_RENAME_INFO, FileName);
    let mut buffer = vec![0u64; (start + bytes + 2).div_ceil(8)];
    let flags = if replace { 1 | 2 } else { 0 }; // REPLACE_IF_EXISTS | POSIX_SEMANTICS
    // u64 storage aligns the header on Windows x64. The trailing inline
    // filename starts before the struct's tail padding. Its length is in
    // bytes, excluding the optional terminator.
    unsafe {
        let ptr = buffer.as_mut_ptr().cast::<u8>();
        ptr.cast::<FILE_RENAME_INFO>().write(FILE_RENAME_INFO {
            Anonymous: FILE_RENAME_INFO_0 { Flags: flags },
            FileNameLength: bytes as u32,
            ..Default::default()
        });
        std::ptr::copy_nonoverlapping(utf16.as_ptr(), ptr.add(start).cast::<u16>(), utf16.len());
        SetFileInformationByHandle(
            handle(stage),
            FileRenameInfoEx,
            ptr.cast(),
            size_of_val(&buffer[..]) as u32,
        )
    }
    .with_context(|| {
        format!(
            "Cannot publish {} atomically. Check sharing and filesystem support",
            path.display()
        )
    })
}
