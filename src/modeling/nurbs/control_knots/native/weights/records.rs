//! Inventor 2023 RSe v8 native control-point B-splines.
//! Only ever touch a private in-memory compound file. Require a single
//! matching design record and a single display record, by the complete
//! clamped basis, in addition to the independent COM reference-key audit.
use crate::com::SplineData;
use anyhow::{Context, Result, ensure};
use flate2::{Compression, read::ZlibDecoder, write::ZlibEncoder};
use std::io::{Cursor, Read, Write};
use std::ops::Range;

const LIMIT: usize = 64 << 20;
const PRESENT: u32 = 1 << 31;
const SIGNATURE: &[u8] = b"\x19\0\0\0RSe Meta Stream Version 8\x08\0";
const BODY: &[u8] = &[
    0x9e, 0xc2, 0x2b, 0xa4, 0xd4, 0x11, 0xe8, 1, 0x60, 0, 0x2d, 0xb3, 0xee, 0x29, 0xfb, 0xb0, 4, 1,
];

fn u32_at(b: &[u8], i: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(i..i + 4)?.try_into().ok()?))
}
fn f64_at(b: &[u8], i: usize) -> Option<f64> {
    Some(f64::from_le_bytes(b.get(i..i + 8)?.try_into().ok()?))
}
fn bounded(mut stream: impl Read) -> Result<Vec<u8>> {
    let mut b = Vec::new();
    stream
        .by_ref()
        .take((LIMIT + 1) as u64)
        .read_to_end(&mut b)?;
    ensure!(b.len() <= LIMIT, "RSe segment exceeds 64 MiB");
    Ok(b)
}
fn decode(raw: &[u8], at: usize) -> Result<Vec<u8>> {
    let z = raw.get(at..).context("Truncated RSe segment")?;
    let mut d = ZlibDecoder::new(z);
    let b = bounded(&mut d)?;
    ensure!(
        d.total_in() as usize == z.len(),
        "Unexpected RSe payload suffix"
    );
    Ok(b)
}
fn encode(header: &[u8], body: &[u8]) -> Result<Vec<u8>> {
    let mut z = ZlibEncoder::new(header.to_vec(), Compression::best());
    z.write_all(body)?;
    z.finish().map_err(Into::into)
}
fn header(m: &[u8], name: &str) -> Option<usize> {
    let packed = name
        .encode_utf16()
        .flat_map(u16::to_le_bytes)
        .collect::<Vec<_>>();
    if u32_at(m, 47)? as usize != name.len() || m.get(51..51 + packed.len())? != packed {
        return None;
    }
    // GUID, revision, descriptor, two length-prefixed timestamps, zlib flag.
    let mut i = 51 + packed.len() + 28;
    for _ in 0..2 {
        let n = u32_at(m, i)? as usize;
        if !(1..=64).contains(&n) {
            return None;
        }
        i += 4 + n;
    }
    (*m.get(i)? == 1).then_some(i + 1)
}
fn range(b: &[u8], q: usize, s: &SplineData, spatial: bool) -> Option<Range<usize>> {
    let n = s.poles_mm.len();
    let k = s.knots.len();
    if u32_at(b, q - 8)? != 0
        || u32_at(b, q - 4)? != s.order as u32 - 1
        || f64_at(b, q)? != 1e-9
        || u32_at(b, q + 8)? as usize != k
        || u32_at(b, q + 12)? as usize != k
        || u32_at(b, q + 16)? != 8
    {
        return None;
    }
    let mut i = q + 20;
    for &u in &s.knots {
        if f64_at(b, i)? != u {
            return None;
        }
        i += 8;
    }
    let start = i;
    let count = u32_at(b, i)? as usize;
    if (count != 0 && count != n) || u32_at(b, i + 4)? as usize != count || u32_at(b, i + 8)? != 8 {
        return None;
    }
    i += 12;
    for j in 0..n {
        let w = if count == 0 {
            1.
        } else {
            f64_at(b, i + j * 8)?
        };
        if w != s.weights.as_ref().map_or(1., |v| v[j]) {
            return None;
        }
    }
    i += count * 8;
    let end = i;
    if u32_at(b, i)? as usize != n || (u32_at(b, i + 4)? as usize) < n || u32_at(b, i + 8)? != 8 {
        return None;
    }
    i += 12;
    for p in &s.poles_mm {
        for &x in &p[..if spatial { 3 } else { 2 }] {
            if (f64_at(b, i)? * 10. - x).abs().partial_cmp(&1e-10)?.is_gt() {
                return None;
            }
            i += 8;
        }
    }
    (f64_at(b, i)? == 1e-12).then_some(start..end)
}
fn array(weights: &[f64]) -> Vec<u8> {
    let w = if weights.iter().all(|&x| x == 1.) {
        &[][..]
    } else {
        weights
    };
    let n = w.len() as u32;
    let mut out = Vec::with_capacity(12 + 8 * w.len());
    for v in [n, n, 8] {
        out.extend(v.to_le_bytes());
    }
    for x in w {
        out.extend(x.to_le_bytes());
    }
    out
}

fn patch(
    meta: &mut [u8],
    b: &mut Vec<u8>,
    s: &SplineData,
    spatial: bool,
    graphics: bool,
    update: Option<&[f64]>,
) -> Result<usize> {
    let count = u32_at(meta, 14).context("Missing RSe record count")? as usize;
    ensure!(
        (1..=250000).contains(&count)
            && meta.len() >= 18 + 4 * count
            && u32_at(meta, 0) == Some(count as u32 + 1),
        "Invalid RSe record directory"
    );
    let mut cursor = 0;
    let mut found = None;
    for i in (18..18 + 4 * count).step_by(4) {
        let tag = u32_at(meta, i).context("Missing RSe record")?;
        if tag & PRESENT == 0 {
            continue;
        }
        let len = (tag & !PRESENT) as usize;
        let start = cursor + 4;
        let end = start + len;
        ensure!(
            u32_at(b, end) == Some(len as u32) && b.get(end + 4) == Some(&0),
            "Inconsistent RSe record size"
        );
        cursor = end + 5;
        let first = if graphics {
            38
        } else if spatial {
            82
        } else {
            134
        };
        let r = &b[start..end];
        let Some(main) = range(r, first, s, spatial) else {
            continue;
        };
        ensure!(
            found.is_none(),
            "More than one record matches the requested basis"
        );
        let mut locations = vec![main];
        // The design record can also contain a matching second curve, or
        // an older seed with a different pole count. Never alter that seed.
        if !graphics {
            let stride = if spatial { 24 } else { 16 };
            let delta = if spatial { 61 } else { 87 };
            let q = locations[0].end + 12 + s.poles_mm.len() * stride + delta;
            if let Some(next) = range(r, q, s, spatial) {
                locations.push(next)
            }
            ensure!(
                spatial || locations.len() == 2,
                "Missing secondary planar record"
            );
        }
        found = Some((i, start, end, locations));
    }
    ensure!(
        b.len() == cursor + if graphics { 18 } else { 14 } && u32_at(b, cursor) == Some(u32::MAX),
        "Invalid RSe record terminator"
    );
    let (i, start, end, places) =
        found.context("No unique stored native control basis in the requested segment")?;
    let copies = places.len();
    if let Some(w) = update {
        let payload = array(w);
        let orig = b.len();
        for p in places.into_iter().rev() {
            b.splice(start + p.start..start + p.end, payload.iter().copied());
        }
        let last = end + b.len() - orig;
        let new = (last - start) as u32;
        meta[i..i + 4].copy_from_slice(&(new | PRESENT).to_le_bytes());
        b[last..last + 4].copy_from_slice(&new.to_le_bytes());
    }
    Ok(copies)
}

pub(super) fn process(
    raw: &mut Vec<u8>,
    s: &SplineData,
    spatial: bool,
    update: Option<&[f64]>,
) -> Result<usize> {
    let n = s.poles_mm.len();
    ensure!(
        (4..=256).contains(&n)
            && matches!(s.order, 3 | 4)
            && s.knots.len() == n + s.order as usize
            && !s.periodic
            && !s.closed
            && s.weights.as_ref().is_none_or(|v| v.len() == n)
            && update.is_none_or(|w| w.len() == n),
        "Expected an open quadratic or cubic spline"
    );
    let mut db = cfb::CompoundFile::open(Cursor::new(raw))?;
    let names = db
        .walk_storage("/RSeStorage")?
        .filter(|e| {
            e.is_stream()
                && e.name().starts_with('M')
                && e.name().len() == 27
                && e.name().bytes().all(|c| c.is_ascii_alphanumeric())
        })
        .map(|e| e.name().to_owned())
        .take(257)
        .collect::<Vec<_>>();
    ensure!(names.len() <= 256, "Too many RSe segments");
    let mut processed = [false, false];
    let mut copies = 0;
    for name in names {
        let mk = format!("/RSeStorage/{name}");
        let mut stream = db.open_stream(&mk)?;
        let mut head = [0u8; 256];
        if stream.read_exact(&mut head).is_err() || !head.starts_with(SIGNATURE) || head[41] != 27 {
            continue;
        }
        let (graphics, offset) = if let Some(off) = header(&head, "PmDCSegment") {
            (false, off)
        } else if let Some(off) = header(&head, "PmGraphicsSegment") {
            (true, off)
        } else {
            continue;
        };
        drop(stream);
        ensure!(
            !processed[graphics as usize],
            "Multiple native models or display segments"
        );
        processed[graphics as usize] = true;
        let bk = format!("/RSeStorage/B{}", &name[1..]);
        let data = bounded(db.open_stream(&bk)?)?;
        let metadata = bounded(db.open_stream(&mk)?)?;
        ensure!(data.starts_with(BODY), "Unexpected native RSe format");
        let mut b = decode(&data, BODY.len())?;
        let mut m = decode(&metadata, offset)?;
        copies += patch(&mut m, &mut b, s, spatial, graphics, update).with_context(|| {
            format!(
                "Reading {} segment",
                if graphics { "display" } else { "design" }
            )
        })?;
        if update.is_some() {
            for (path, payload) in [
                (mk, encode(&metadata[..offset], &m)?),
                (bk, encode(&data[..BODY.len()], &b)?),
            ] {
                let mut out = db.open_stream(path)?;
                out.write_all(&payload)?;
                out.set_len(payload.len() as u64)?;
                out.flush()?;
            }
        }
    }
    ensure!(
        processed == [true, true],
        "Missing Inventor 2023 design or display segment"
    );
    if update.is_some() {
        db.flush()?;
    }
    Ok(copies)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> SplineData {
        SplineData {
            order: 4,
            poles_mm: vec![[0., 0., 1.], [10., 20., 3.], [22., 7., 4.], [28., 8., 9.]],
            knots: vec![1., 1., 1., 1., 2., 2., 2., 2.],
            weights: None,
            closed: false,
            periodic: false,
            planar: true,
        }
    }
    fn record(s: &SplineData, spatial: bool, display: bool) -> (Vec<u8>, Vec<u8>) {
        let mut c = vec![
            0;
            if display {
                34
            } else if spatial {
                78
            } else {
                130
            }
        ];
        for i in 0..if display { 1 } else { 2 } {
            if i == 1 {
                c.extend(vec![0; if spatial { 49 } else { 75 }]);
            }
            c.extend(3u32.to_le_bytes());
            c.extend(1e-9f64.to_le_bytes());
            for n in [8u32, 8, 8] {
                c.extend(n.to_le_bytes());
            }
            for x in &s.knots {
                c.extend(x.to_le_bytes());
            }
            c.extend(array(&[1.; 4]));
            for n in [4u32, 4, 8] {
                c.extend(n.to_le_bytes());
            }
            for p in &s.poles_mm {
                for x in &p[..if spatial { 3 } else { 2 }] {
                    c.extend((x / 10.).to_le_bytes());
                }
            }
            c.extend(1e-12f64.to_le_bytes());
        }
        let size = c.len() as u32;
        let mut b = vec![0; 4];
        b.extend(c);
        b.extend(size.to_le_bytes());
        b.push(0);
        b.extend(u32::MAX.to_le_bytes());
        b.extend(vec![0; if display { 14 } else { 10 }]);
        let mut m = vec![0; 18];
        m[0] = 2;
        m[14] = 1;
        m.extend((size | PRESENT).to_le_bytes());
        (m, b)
    }
    #[test]
    fn exact_native_weight_roundtrip() -> Result<()> {
        for spatial in [false, true] {
            for display in [false, true] {
                let mut s = sample();
                let (mut m, mut b) = record(&s, spatial, display);
                let original = (m.clone(), b.clone());
                let w = [1., 1.75, 0.8, 1.];
                let n = if display { 1 } else { 2 };
                assert_eq!(patch(&mut m, &mut b, &s, spatial, display, Some(&w))?, n);
                assert_eq!(b.len(), original.1.len() + n * 32);
                assert!(patch(&mut m, &mut b, &s, spatial, display, None).is_err());
                s.weights = Some(w.to_vec());
                assert_eq!(patch(&mut m, &mut b, &s, spatial, display, None)?, n);
                assert_eq!(
                    patch(&mut m, &mut b, &s, spatial, display, Some(&[1.; 4]))?,
                    n
                );
                assert_eq!((m, b), original);
            }
        }
        Ok(())
    }
    #[test]
    fn malformed_or_ambiguous_fails() {
        let mut s = sample();
        let (mut m, mut b) = record(&s, false, true);
        s.poles_mm[1][0] += 0.01;
        assert!(patch(&mut m, &mut b, &s, false, true, None).is_err());
        let s = sample();
        m[18] ^= 1;
        assert!(patch(&mut m, &mut b, &s, false, true, None).is_err());
        m[18] ^= 1;
        let duplicate = b[..b.len() - 18].to_vec();
        b.splice(0..0, duplicate);
        m[0] = 3;
        m[14] = 2;
        m.extend_from_within(18..22);
        assert!(patch(&mut m, &mut b, &s, false, true, None).is_err());
    }
    #[test]
    fn reject_unreviewable_weight_vectors() {
        let s = sample();
        for w in [
            vec![1.; 4],
            vec![2.; 4],
            vec![1.; 3],
            vec![0., 1., 1., 1.],
            vec![1., 1., f64::NAN, 1.],
        ] {
            assert!(super::super::target_weights(&s, &w).is_err());
        }
    }
}
