//! Read only the straight-section, nonrational cubic transport records
//! used by ASM in saved IPTs. Assumptions are checked against both the
//! fitted carrier identity and an independent native differential audit.
use super::*;
use flate2::read::ZlibDecoder;
use std::{
    fs::File,
    io::{Cursor, Read},
};

struct Record<'a>(&'a [u8]);
impl Record<'_> {
    fn eat(&mut self, tag: &[u8]) -> Result<()> {
        self.0 = self
            .0
            .strip_prefix(tag)
            .context("Unexpected sweep record tag")?;
        Ok(())
    }
    fn raw<const N: usize>(&mut self) -> Result<[u8; N]> {
        let (field, rest) = self
            .0
            .split_first_chunk::<N>()
            .context("Incomplete sweep")?;
        self.0 = rest;
        Ok(*field)
    }
    fn i(&mut self) -> Result<i32> {
        self.eat(&[4])?;
        Ok(i32::from_le_bytes(self.raw()?))
    }
    fn number(&mut self) -> Result<f64> {
        let n = f64::from_le_bytes(self.raw()?);
        ensure!(n.is_finite() && n.abs() <= 1e8, "Invalid sweep coordinate");
        Ok(n)
    }
    fn real(&mut self) -> Result<f64> {
        self.eat(&[6])?;
        self.number()
    }
    fn vector(&mut self, tag: u8) -> Result<P3> {
        self.eat(&[tag])?;
        Ok([self.number()?, self.number()?, self.number()?])
    }
    fn range(&mut self) -> Result<I> {
        self.eat(&[10])?;
        let lo = self.real()?;
        self.eat(&[10])?;
        let hi = self.real()?;
        ensure!(lo < hi, "Empty sweep domain");
        Ok(I { lo, hi })
    }
    fn knots(&mut self, n: i32) -> Result<Vec<f64>> {
        ensure!((2..=33).contains(&n), "Unsupported sweep curve size");
        let mut out = vec![];
        for j in 0..n {
            let t = self.real()?;
            let m = self.i()?;
            let end = j == 0 || j == n - 1;
            ensure!(
                out.last().is_none_or(|&v| v < t)
                    && if end { m == 3 } else { (1..=3).contains(&m) },
                "Invalid knot interval"
            );
            out.extend(std::iter::repeat_n(t, m as usize + usize::from(end)));
        }
        Ok(out)
    }
    fn curve(&mut self, first: bool, id: i32) -> Result<Option<Curve>> {
        self.eat(b"\x0d\x08intcurve\x0b\x0f")?;
        if !first {
            self.eat(b"\x0d\x03ref")?;
            ensure!(self.i()? == id, "Mismatched curve reference");
            self.eat(&[16, 11, 11])?;
            return Ok(None);
        }
        self.eat(b"\x0d\x0dexact_int_cur")?;
        ensure!(self.i()? == 22800, "Unsupported ASM curve");
        self.eat(b"\x15\0\0\0\0\x0d\x04nubs")?;
        ensure!(self.i()? == 3, "Noncubic sweep path");
        self.eat(&[21, 0, 0, 0, 0])?;
        let n = self.i()?;
        let knots = self.knots(n)?;
        let mut poles = vec![];
        for _ in 0..knots.len() - 4 {
            poles.push([self.real()?, self.real()?, self.real()?]);
        }
        ensure!(self.real()? == 0., "Inexact path");
        self.eat(b"\x0d\x0cnull_surface\x0d\x0cnull_surface\x0d\x06nullbs\x0d\x06nullbs\x0b\x0b")?;
        for _ in 0..4 {
            let count = self.i()?;
            ensure!((0..=64).contains(&count), "Invalid spline breaks");
            for _ in 0..count {
                self.real()?;
            }
        }
        self.eat(&[10])?;
        ensure!(self.real()? == 1., "Scaled sweep");
        self.eat(&[10])?;
        ensure!(self.real()? == 0., "Offset sweep");
        self.eat(&[21, 0, 0, 0, 0, 21, 0, 0, 0, 0, 16, 11, 11])?;
        Ok(Some(Curve { knots, poles }))
    }
    fn fitted(&mut self, u: I, t: I) -> Result<Carrier> {
        self.eat(b"\x0b\x15\0\0\0\0\x0d\x04nubs")?;
        ensure!(
            self.i()? == 3 && self.i()? == 3,
            "Unexpected surface degrees"
        );
        for _ in 0..4 {
            self.eat(&[21, 0, 0, 0, 0])?;
        }
        let (nu, nv) = (self.i()?, self.i()?);
        let (ku, kv) = (self.knots(nu)?, self.knots(nv)?);
        ensure!(
            ku[0] == u.lo && ku.last() == Some(&u.hi) && kv[0] == t.lo && kv.last() == Some(&t.hi),
            "Sweep fit has different domain"
        );
        let (a, b) = (ku.len() - 4, kv.len() - 4);
        let mut data = vec![0.; 3 * a * b];
        for j in 0..b {
            for i in 0..a {
                for k in 0..3 {
                    data[3 * (i * b + j) + k] = self.real()?;
                }
            }
        }
        ensure!(self.real()? >= 0., "Invalid fitting tolerance");
        for _ in 0..6 {
            ensure!(self.i()? == 0, "Additional sweep modifiers");
        }
        self.eat(&[11, 16])?;
        Ok(Carrier {
            knots: [ku, kv],
            points: data,
        })
    }
}
struct Curve {
    knots: Vec<f64>,
    poles: Vec<P3>,
}

fn parse(bytes: &[u8]) -> Result<Shape> {
    let header = b"ASM BinaryFile";
    let mut files = bytes
        .windows(header.len())
        .enumerate()
        .filter(|(_, s)| *s == header);
    let (offset, _) = files.next().context("Missing ASM header")?;
    ensure!(files.next().is_none(), "Multiple ASM payloads");
    let surface=b"\x11\x0e\x06spline\x0d\x07surface\x0c\xff\xff\xff\xff\x04\xff\xff\xff\xff\x0c\xff\xff\xff\xff\x0b";
    let tag = b"\x0f\x0d\x09sweep_sur";
    let mut profiles = vec![];
    let mut spans = vec![];
    for (i, _) in bytes
        .windows(tag.len())
        .enumerate()
        .filter(|(_, s)| *s == tag)
    {
        ensure!(
            i > offset && bytes[..i].ends_with(surface),
            "Unlinked sweep record"
        );
        ensure!(profiles.len() < 32, "Too many linked sweep faces");
        let first = profiles.is_empty();
        let mut r = Record(&bytes[i + tag.len()..]);
        ensure!(r.i()? == 22800, "Unsupported ASM sweep");
        let flag = r.raw::<1>()?;
        ensure!(
            [10, 11].contains(&flag[0]) && r.i()? == -1,
            "Unsupported sweep mode"
        );
        r.eat(b"\x0d\x08straight")?;
        let start = r.vector(19)?;
        let dir = r.vector(20)?;
        let u = r.range()?;
        ensure!(
            u == r.range()?
                && u.lo == 0.
                && start[2] == 0.
                && dir[2] == 0.
                && (dot(dir, dir) - 1.).abs() < 1e-12,
            "Nonplanar section"
        );
        r.eat(&[10])?;
        ensure!(r.vector(19)? == start, "Shifted section");
        r.vector(20)?;
        ensure!(
            r.vector(19)? == [0.; 3]
                && r.vector(20)? == [0., -1., 0.]
                && r.vector(20)? == [1., 0., 0.]
                && r.vector(20)? == [0., 0., 1.]
                && r.i()? == 1,
            "Unsupported initial frame"
        );
        r.eat(&flag)?;
        let path = r.curve(first, 1)?;
        let t = r.range()?;
        ensure!(r.real()? == 0., "Twisted sweep");
        r.eat(b"\x0b\x07\x0dMTRAIL(EDGE1)")?;
        ensure!(r.i()? == 1, "Multiple guides");
        r.eat(b"\x07\x04EDGE")?;
        let frame = r.curve(first, 2)?;
        ensure!(
            r.real()? == t.lo && r.real()? == t.hi,
            "Mismatched frame domain"
        );
        let data = r.fitted(u, t)?;
        if let (Some(p), Some(q)) = (path, frame) {
            let mut breaks = vec![];
            for curve in [&p, &q] {
                ensure!(
                    curve.knots[0] == t.lo && curve.knots.last() == Some(&t.hi),
                    "Mismatched curve limits"
                );
                breaks.extend(curve.knots.iter().copied());
            }
            ensure!(
                p.poles[0] == [0.; 3] && q.poles[0] == [0., 1., 0.],
                "Unsupported frame origin"
            );
            breaks.sort_by(f64::total_cmp);
            breaks.dedup();
            for w in breaks.windows(2) {
                let t = I { lo: w[0], hi: w[1] };
                spans.push(Span {
                    t,
                    spine: Cubic::extract(&p.knots, &p.poles, t)?,
                    guide: Cubic::extract(&q.knots, &q.poles, t)?,
                });
            }
        }
        ensure!(
            spans.first().is_some_and(|s| s.t.lo == t.lo)
                && spans.last().is_some_and(|s| s.t.hi == t.hi),
            "Inconsistent sweep family"
        );
        profiles.push((
            Profile {
                start: [start[0], start[1]],
                dir: [dir[0], dir[1]],
                u,
            },
            data,
        ));
    }
    ensure!(
        !profiles.is_empty() && spans.len() <= 32,
        "Missing or oversized sweep family"
    );
    Ok(Shape { profiles, spans })
}

pub(super) fn read(path: &str) -> Result<Shape> {
    const MAX: u64 = 64 * 1024 * 1024;
    let mut raw = vec![];
    File::open(path)?.take(MAX + 1).read_to_end(&mut raw)?;
    ensure!((raw.len() as u64) <= MAX, "Large IPT");
    let mut db = cfb::CompoundFile::open(Cursor::new(raw))?;
    let streams: Vec<_> = db
        .walk_storage("/RSeStorage")?
        .filter(|e| {
            e.is_stream() && e.name().starts_with('B') && e.name().len() == 27 && e.len() > 18
        })
        .take(257)
        .map(|e| e.path().to_owned())
        .collect();
    ensure!(streams.len() <= 256, "Excessive segment count");
    let mut result = None;
    let mut left = MAX;
    for path in streams {
        let mut input = db.open_stream(path)?;
        input.read_exact(&mut [0; 18])?;
        let mut data = vec![];
        ZlibDecoder::new(input)
            .take(left + 1)
            .read_to_end(&mut data)?;
        ensure!(data.len() as u64 <= left, "Inflated IPT limit");
        left -= data.len() as u64;
        if data.windows(9).any(|s| s == b"sweep_sur") {
            ensure!(result.is_none(), "Ambiguous sweep streams");
            result = Some(parse(&data)?);
        }
    }
    result.context("No procedural sweep")
}

#[test]
fn malformed_native_sweep_cannot_create_a_chart() {
    assert!(parse(b"ASM BinaryFile\x0f\x0d\x09sweep_sur").is_err());
    assert!(parse(b"\x0f\x0d\x09sweep_sur\x04\x10\x59\x00\x00\x0a").is_err());
    assert!(Record(&[]).knots(i32::MAX).is_err());
}
