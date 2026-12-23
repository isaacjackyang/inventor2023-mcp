use super::*;

#[test]
fn refuse_path_escapes_and_device_aliases() -> Result<()> {
    let t = tempfile::tempdir()?;
    for bad in [
        r"..\x.ipt",
        "x:stream",
        r"C:\tmp",
        "x/y",
        "NUL.ipt",
        "LPT².txt",
        "CON .ipt",
        " .",
        "a.",
        "a ",
        ".",
        "..",
        "",
        "file*",
    ] {
        assert!(child(t.path(), bad).is_err(), "{bad}");
    }
    for bad in [
        r"\\server\foo\x.ipt",
        r"\\?\C:\work\x.ipt",
        r"C:x.ipt",
        r"C:\a\..\b",
        r"C:\a\.\b",
        r"C:\dir\A.ipt:data",
        r"relative.ipt",
    ] {
        assert!(validate(Path::new(bad)).is_err(), "{bad}");
    }
    Ok(())
}

#[test]
fn immutable_copy_and_guarded_restore() -> Result<()> {
    let t = tempfile::tempdir()?;
    let root = dir(t.path())?;
    let snapshots = child(&root, "snapshots")?;
    create_dir(&snapshots)?;
    assert!(create_dir(&snapshots).is_err());
    let manifest = child(&snapshots, "manifest.json")?;
    let receipt = create(&manifest, b"{}")?;
    assert!(create(&manifest, b"overwrite").is_err());
    assert_eq!(read(&manifest, 2)?, b"{}");
    assert!(read(&manifest, 1).is_err());
    assert_eq!(hash(&manifest)?, receipt);
    for ext in ["ipt", "xlsx"] {
        let doc = child(&root, &format!("零件一.{ext}"))?;
        let snapshot = child(&snapshots, &format!("before.{ext}"))?;
        let old = create(&doc, b"unchanged")?;
        let new = digest(b"edited");
        assert!(file(&doc, "json").is_err());
        assert_eq!(file(&doc, ext)?, doc);
        assert!(copy(&doc, &snapshot, &new).is_err());
        assert!(!snapshot.exists());
        let open = OpenOptions::new().read(true).write(true).open(&doc)?;
        assert_eq!(copy(&doc, &snapshot, &old)?, old);
        assert!(copy(&doc, &snapshot, &old).is_err());
        assert!(exclusive(&doc).is_err());
        drop(open);
        fs::write(&doc, b"edited")?;
        assert_eq!(exclusive(&doc)?, new);
        assert!(restore(&doc, &old, &snapshot, &old).is_err());
        assert!(restore(&doc, &new, &snapshot, &new).is_err());
        assert!(restore(&manifest, &receipt, &snapshot, &old).is_err());
        let reader = File::open(&doc)?;
        assert!(restore(&doc, &new, &snapshot, &old).is_err());
        drop(reader);
        assert_eq!(read(&doc, 1024)?, b"edited");
        assert_eq!(restore(&doc, &new, &snapshot, &old)?, old);
        assert_eq!(read(&doc, 1024)?, b"unchanged");
        assert_eq!(hash(&snapshot)?, old);
    }
    assert_eq!(fs::read_dir(&root)?.count(), 3);
    assert_eq!(fs::read_dir(&snapshots)?.count(), 3);
    Ok(())
}

#[test]
fn refuse_links_and_unrepresented_streams() -> Result<()> {
    let t = tempfile::tempdir()?;
    let doc = t.path().join("a.ipt");
    let alt = t.path().join("alternate.ipt");
    let snapshot = t.path().join("before.ipt");
    let old = create(&doc, b"active")?;
    let before = create(&snapshot, b"baseline")?;
    fs::hard_link(&doc, &alt)?;
    assert!(hash(&doc).is_err());
    assert!(restore(&alt, &old, &snapshot, &before).is_err());
    fs::remove_file(&alt)?;
    if std::os::windows::fs::symlink_file(&doc, &alt).is_ok() {
        assert!(file(&alt, "ipt").is_err());
        assert!(restore(&alt, &old, &snapshot, &before).is_err());
    }
    let data = doc.with_file_name("a.ipt:private");
    fs::write(&data, b"side data")?;
    assert!(hash(&doc).is_err());
    assert!(restore(&doc, &old, &snapshot, &before).is_err());
    assert_eq!(fs::read(&doc)?, b"active");
    assert_eq!(fs::read(&data)?, b"side data");
    Ok(())
}
