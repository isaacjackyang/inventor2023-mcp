//! Native TS0200 data embedded in Inventor's RSe assembly modeller streams.
//! Edit only an in-memory copy. Every redundant representation must agree.
//! Preserve all unrecognised fields, byte counts and the compound directory.
use super::*;
use flate2::{Compression, read::ZlibDecoder, write::ZlibEncoder};
use std::io::{Cursor, Read, Write};

const PREFIX: &[u8] = b"t_spl_subtrans_object\x08";
const MAGIC: &[u8] = b"TS0200\n";
type Row = [f64; 4];
pub(super) struct Grid {
    pub rows: Vec<Row>,
    pub locations: usize,
    pub faces: usize,
    pub edges: usize,
    pub fingerprint: String,
}

fn numbers(line: &str) -> Result<Row> {
    let mut n = line.split_ascii_whitespace();
    ensure!(n.next() == Some("0g"), "Unknown T-spline position format");
    let mut values = [0.; 4];
    for v in &mut values {
        *v = n
            .next()
            .context("Incomplete T-spline coordinate")?
            .parse::<f64>()?;
    }
    ensure!(
        n.next().is_none()
            && values.iter().all(|x| x.is_finite() && x.abs() < 1e7)
            && (1e-6..=1e6).contains(&values[3]),
        "Invalid T-spline coordinate or weight"
    );
    Ok(values)
}

fn records(data: &[u8]) -> Result<Vec<std::ops::Range<usize>>> {
    let mut out = vec![];
    for (i, _) in data
        .windows(MAGIC.len())
        .enumerate()
        .filter(|(_, s)| *s == MAGIC)
    {
        ensure!(
            i >= PREFIX.len() + 3
                && data[i - 3 - PREFIX.len()..i - 3] == *PREFIX
                && data[i - 1] == b'#',
            "Unrecognized T-spline container"
        );
        let n = u16::from_le_bytes([data[i - 3], data[i - 2]]) as usize;
        ensure!(
            n > 64
                && i + n <= data.len()
                && (out
                    .last()
                    .is_none_or(|r: &std::ops::Range<usize>| r.end <= i - 3)),
            "Invalid T-spline block length"
        );
        out.push(i..i + n);
    }
    Ok(out)
}

fn parse(ts: &str) -> Result<Grid> {
    let count = |p: &str| ts.lines().filter(|x| x.starts_with(p)).count();
    let rows = ts
        .lines()
        .filter(|s| s.starts_with("0g "))
        .map(numbers)
        .collect::<Result<Vec<_>>>()?;
    let faces = count("f ");
    let edges = count("e ");
    ensure!(
        (4..=4096).contains(&rows.len())
            && rows.len() == count("v ")
            && faces > 0
            && edges > 0
            && count("l ") == edges * 2
            && ts.lines().any(|s| s == "degree 3")
            && ts.lines().any(|s| s == "units 1 meters")
            && ts.lines().any(|s| s.starts_with("behavior-version 10."))
            && ts.is_ascii()
            && !ts.contains('\0'),
        "Expected one complete Inventor 2023 cubic TS0200 control mesh"
    );
    Ok(Grid {
        rows,
        locations: 0,
        faces,
        edges,
        fingerprint: references::hash(ts.as_bytes()),
    })
}

fn replace(ts: &str, updates: &BTreeMap<usize, Row>) -> Result<String> {
    let mut out = String::new();
    let mut idx = 0;
    for s in ts.split_inclusive('\n') {
        if s.starts_with("0g ") {
            idx += 1;
            if let Some(&[x, y, z, w]) = updates.get(&idx) {
                out.push_str(&format!("0g {x} {y} {z} {w}\n"));
                continue;
            }
        }
        out.push_str(s);
    }
    ensure!(
        updates.keys().all(|&i| i >= 1 && i <= idx),
        "Unknown cage point"
    );
    // Preserve the tolerance numerically and recover spare decimal places
    // when an edited coordinate needs a longer representation.
    if out.len() > ts.len() {
        let mut compact = String::new();
        for s in out.lines() {
            if let Some(t) = s.strip_prefix("tol ") {
                let x = t.trim().parse::<f64>()?;
                ensure!(x.is_finite() && x > 0., "Invalid T-spline tolerance");
                compact.push_str(&format!("tol {x:e}"));
            } else if s.starts_with("0g ") {
                let [x, y, z, w] = numbers(s)?;
                compact.push_str(&format!("0g {x} {y} {z} {w}"));
            } else {
                compact.push_str(s.trim_end());
            }
            compact.push('\n');
        }
        out = compact;
    }
    ensure!(
        out.len() <= ts.len() && out.ends_with('\n'),
        "The edited T-spline does not fit the original record. Reduce coordinate precision"
    );
    out.pop();
    out.extend(std::iter::repeat_n(' ', ts.len() - 1 - out.len()));
    out.push('\n');
    Ok(out)
}

// No extraction to disk and no user-specified stream names. A single
// coherent cage is required, including the feature and display copies.
pub(super) fn process(bytes: &mut [u8], updates: &BTreeMap<usize, Row>) -> Result<Grid> {
    ensure!(bytes.len() <= 128 * 1024 * 1024, "IPT exceeds 128 MiB");
    let mut db = cfb::CompoundFile::open(Cursor::new(bytes))?;
    let paths: Vec<_> = db
        .walk_storage("/RSeStorage")?
        .filter(|e| {
            e.is_stream() && e.name().starts_with('B') && e.name().len() == 27 && e.len() > 18
        })
        .map(|e| e.path().to_owned())
        .collect();
    ensure!(
        !paths.is_empty() && paths.len() <= 512,
        "Expected Inventor RSe data streams"
    );
    let mut expected: Option<String> = None;
    let mut copies = 0;
    let mut total = 0;
    for path in paths {
        let mut raw = Vec::new();
        db.open_stream(&path)?.read_to_end(&mut raw)?;
        let mut body = Vec::new();
        ZlibDecoder::new(&raw[18..])
            .take(64 * 1024 * 1024)
            .read_to_end(&mut body)?;
        total += body.len();
        ensure!(
            body.len() < 64 * 1024 * 1024 && total <= 256 * 1024 * 1024,
            "IPT decompression budget exceeded"
        );
        let ranges = records(&body)?;
        if ranges.is_empty() {
            continue;
        }
        for r in ranges {
            let text = std::str::from_utf8(&body[r.clone()])?;
            if let Some(first) = &expected {
                ensure!(
                    first == text,
                    "Multiple different cages in this IPT. Isolate one Freeform feature first"
                );
            } else {
                parse(text)?;
                expected = Some(text.to_owned());
            }
            copies += 1;
            if !updates.is_empty() {
                let next = replace(text, updates)?;
                body[r].copy_from_slice(next.as_bytes());
            }
        }
        if !updates.is_empty() {
            let mut compress = ZlibEncoder::new(Vec::new(), Compression::best());
            compress.write_all(&body)?;
            let compressed = compress.finish()?;
            ensure!(
                compressed.len() <= raw.len() - 18,
                "Insufficient stream space in native container"
            );
            raw[18..].fill(0);
            raw[18..18 + compressed.len()].copy_from_slice(&compressed);
            let mut stream = db.open_stream(&path)?;
            stream.write_all(&raw)?;
            stream.flush()?;
        }
    }
    if !updates.is_empty() {
        db.flush()?;
    }
    let mut grid = parse(&expected.context("No native TS0200 payload found")?)?;
    ensure!(
        (1..=128).contains(&copies),
        "Too many repeated cage records"
    );
    grid.locations = copies;
    Ok(grid)
}

#[cfg(test)]
mod tests {
    use super::*;
    const TS: &str = "TS0200\n\ndegree 3\nunits 1 meters\nf 0 0\ne 0 1\ne 2 1\nv 0 NORTH\nv 1 NORTH\nv 2 NORTH\nv 3 NORTH\nl 0\nl 1\nl 2\nl 3\n0g 0 0 0 1\n0g 0 1 0 1\n0g 1 1 0 1\n0g 1 0 0 1\n\ntol 1.00000000000000008e-05\nbehavior-version 10.0.0\n\n";
    fn file(records: &[&str]) -> Vec<u8> {
        let mut compound = cfb::CompoundFile::create(Cursor::new(vec![])).unwrap();
        compound.create_storage("/RSeStorage").unwrap();
        let mut data = Vec::new();
        for &s in records {
            data.extend(PREFIX);
            data.extend((s.len() as u16).to_le_bytes());
            data.push(b'#');
            data.extend(s.as_bytes());
        }
        let mut encoder = ZlibEncoder::new(vec![0; 18], Compression::best());
        encoder.write_all(&data).unwrap();
        let mut segment = encoder.finish().unwrap();
        segment.resize(8192, 0);
        compound
            .create_stream("/RSeStorage/Babcdefghijklmnopqrstuvwxyz")
            .unwrap()
            .write_all(&segment)
            .unwrap();
        compound.into_inner().into_inner()
    }
    #[test]
    fn native_grid_edits_preserve_all_matching_records_and_reject_conflicts() -> Result<()> {
        let mut bytes = file(&[TS, TS]);
        let empty = BTreeMap::new();
        let before = process(&mut bytes, &empty)?;
        assert_eq!(before.locations, 2);
        let change = BTreeMap::from([(2, [0., 1.25, 0., 1.5])]);
        process(&mut bytes, &change)?;
        let after = process(&mut bytes, &empty)?;
        assert_eq!(after.rows[1], change[&2]);
        assert_eq!(after.rows[2..], before.rows[2..]);
        assert_eq!(after.locations, 2);
        assert!(
            process(
                &mut file(&[TS, &TS.replace("0g 0 0 0 1", "0g 0 0 0 2")]),
                &empty
            )
            .is_err()
        );
        assert!(process(&mut file(&[TS]), &BTreeMap::from([(0, [0.; 4])])).is_err());
        assert!(parse(&TS.replace("0g 0 0 0 1", "0g 0 0 0 0")).is_err());
        assert!(records(b"TS0200\n").is_err());
        Ok(())
    }
}
