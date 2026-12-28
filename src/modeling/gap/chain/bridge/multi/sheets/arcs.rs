//! Exact cyclic subdivision of circular trims on a shared angular frame.
//! The caller must first express every source in the same orthonormal (U,V)
//! basis, including reversing signed sweeps as needed. No tessellation.
//!
//! Vertex IDs are preclustered native graph labels. A full circle (None)
//! has no preferred seam. Its parameter origin never creates a new vertex.
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

const LIMIT: usize = 512;
type Checked<T> = Result<T, &'static str>;

#[derive(Clone, Copy, Debug)]
pub struct Trim {
    pub source: i32,
    pub owner: usize,
    pub center_mm: [f64; 3],
    pub radius_mm: f64,
    pub start_rad: f64,
    /// Native traversal, in (-2π,2π) for partial arcs or exactly ±2π for circles.
    pub sweep_rad: f64,
    pub vertices: Option<[i32; 2]>,
}

/// Recover the support from the original source. Piece numbering is one-based.
/// Parts follow native traversal. For subdivided full circles choose the first
/// actual cut in source/endpoint order, independent of the arbitrary seam.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Piece {
    pub vertices: Option<[i32; 2]>,
    pub start_rad: f64,
    pub sweep_rad: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Key {
    pub source: i32,
    pub part: usize,
}

#[derive(Default, Debug, PartialEq)]
pub struct Split {
    pub per_source: BTreeMap<i32, Vec<Piece>>,
    pub pairs: Vec<[Key; 2]>,
    pub unpaired: Vec<Key>,
}

fn wrap(angle: f64) -> f64 {
    let a = angle.rem_euclid(TAU);
    if a == TAU || a == 0. { 0. } else { a }
}

// Chord on the unit circle, avoiding loss of precision near a full turn.
fn chord(angle: f64) -> f64 {
    let a = angle.abs();
    2. * (a.min(TAU - a) / 2.).sin()
}

impl Trim {
    fn check(&self, tol: f64) -> Checked<()> {
        if self.source <= 0 || !(1..=64).contains(&self.owner) {
            return Err("Invalid source or owner");
        }
        let r = self.radius_mm;
        if !(r.is_finite()
            && r > tol
            && self.start_rad.is_finite()
            && self.sweep_rad.is_finite()
            && self.center_mm.iter().all(|x| x.is_finite()))
        {
            return Err("Non-finite or collapsed circular support");
        }
        // Reject lengths or angular magnitudes for which floating-point
        // resolution approaches the caller's spatial tolerance.
        let scale = self
            .center_mm
            .iter()
            .fold(r, |s, x| s.max(x.abs()))
            .max(r * (self.start_rad.abs() + 2. * TAU));
        if scale * 64. * f64::EPSILON >= tol {
            return Err("Insufficient precision for circular trim");
        }
        let span = self.sweep_rad.abs();
        match self.vertices {
            None if span == TAU => Ok(()),
            Some([a, b]) if a >= 0 && b >= 0 && a != b && span < TAU && r * chord(span) > tol => {
                Ok(())
            }
            _ => Err("Invalid circular trim endpoints or sweep"),
        }
    }

    // For parallel aligned frames this bounds the spatial discrepancy at
    // every equal angle. Center displacement includes out-of-plane offset.
    fn gap(&self, b: &Self) -> f64 {
        let [x, y, z] = self.center_mm;
        let [i, j, k] = b.center_mm;
        (x - i).hypot(y - j).hypot(z - k) + (self.radius_mm - b.radius_mm).abs()
    }
}

#[derive(Clone, Copy)]
struct Mark {
    vertex: i32,
    angle: f64,
}

struct Ring {
    marks: Vec<Mark>,
    index: BTreeMap<i32, usize>,
    // Slot i is the occupied open interval from mark i to i+1 going CCW,
    // including the final wrap. In particular the two slots for just two
    // vertices have the same unordered ends but complementary interiors.
    slots: Vec<Vec<(Key, usize)>>,
    pivot: usize,
}

impl Ring {
    fn new(group: &[Trim], tol: f64) -> Checked<Self> {
        let mut max_gap = 0_f64;
        let mut rmin = f64::INFINITY;
        let mut rmax = 0_f64;
        let mut ends: Vec<Mark> = vec![];
        for (i, a) in group.iter().enumerate() {
            rmin = rmin.min(a.radius_mm);
            rmax = rmax.max(a.radius_mm);
            for b in &group[..i] {
                max_gap = max_gap.max(a.gap(b));
            }
            if let Some([start, end]) = a.vertices {
                ends.push(Mark {
                    vertex: start,
                    angle: wrap(a.start_rad),
                });
                ends.push(Mark {
                    vertex: end,
                    angle: wrap(a.start_rad + a.sweep_rad),
                });
            }
        }
        if max_gap > tol {
            return Err("Circular support tolerance chain");
        }
        let mut seen = BTreeSet::new();
        let mut marks = Vec::new();
        for (i, a) in ends.iter().enumerate() {
            for b in &ends[..i] {
                let delta = chord(a.angle - b.angle);
                if a.vertex == b.vertex {
                    // The maximum angular mismatch between linearly mapped
                    // trims occurs at a bound. Include support error in the
                    // same budget and check every pair, not a single anchor.
                    if max_gap + rmax * delta > tol {
                        return Err("Inconsistent circular vertex or tolerance chain");
                    }
                } else if rmin * delta <= tol {
                    return Err("Ambiguous circular vertices");
                }
            }
            if seen.insert(a.vertex) {
                marks.push(*a);
            }
        }
        let first = marks.first().copied();
        marks.sort_by(|a, b| a.angle.total_cmp(&b.angle));
        let index: BTreeMap<_, _> = marks
            .iter()
            .enumerate()
            .map(|(i, m)| (m.vertex, i))
            .collect();
        let pivot = first.map_or(0, |p| index[&p.vertex]);
        let slots = vec![vec![]; marks.len().max(1)];
        Ok(Self {
            marks,
            index,
            slots,
            pivot,
        })
    }

    fn put(&mut self, arc: Trim, tol: f64, room: usize) -> Checked<Vec<Piece>> {
        let n = self.marks.len();
        let ccw = arc.sweep_rad > 0.;
        let (mut i, count, start) = if let Some([v, w]) = arc.vertices {
            let i = self.index[&v];
            let j = self.index[&w];
            (
                i,
                if ccw {
                    (j + n - i) % n
                } else {
                    (i + n - j) % n
                },
                arc.start_rad,
            )
        } else if n == 0 {
            // An intact, vertex-free ring is one interval. It does not
            // acquire a seam from another full circle's parameter origin.
            self.slots[0].push((
                Key {
                    source: arc.source,
                    part: 1,
                },
                arc.owner,
            ));
            return Ok(vec![Piece {
                vertices: None,
                start_rad: arc.start_rad,
                sweep_rad: arc.sweep_rad,
            }]);
        } else {
            (self.pivot, n, self.marks[self.pivot].angle)
        };
        if count == 0 || count > room {
            return Err("Invalid circular subdivision size");
        }
        let sign = arc.sweep_rad.signum();
        let mut offset = 0.;
        let mut pieces = vec![];
        for part in 1..=count {
            let j = if ccw { (i + 1) % n } else { (i + n - 1) % n };
            // Retain the exact source span and native endpoint angles.
            // Intermediate cuts use only actual opposing trim vertices.
            let next = if part == count {
                arc.sweep_rad.abs()
            } else {
                wrap(sign * (self.marks[j].angle - wrap(start)))
            };
            let span = next - offset;
            if !(span > 0. && next <= arc.sweep_rad.abs() && arc.radius_mm * chord(span) > tol) {
                return Err("Circular cut would collapse or exceed the source");
            }
            pieces.push(Piece {
                vertices: Some([self.marks[i].vertex, self.marks[j].vertex]),
                start_rad: start + sign * offset,
                sweep_rad: sign * span,
            });
            let slot = if ccw { i } else { j };
            self.slots[slot].push((
                Key {
                    source: arc.source,
                    part,
                },
                arc.owner,
            ));
            offset = next;
            i = j;
        }
        Ok(pieces)
    }

    fn match_slots(self, out: &mut Split) -> Checked<()> {
        for slot in self.slots {
            match slot.as_slice() {
                [] => {}
                [(a, _)] => out.unpaired.push(*a),
                [(a, u), (b, v)] if u != v => out.pairs.push([*a, *b]),
                [_, _] => return Err("Cannot join a sheet to itself"),
                _ => return Err("A seam must involve exactly two edges"),
            }
        }
        Ok(())
    }
}

/// Partition circular input only. Pass parallel supports using one aligned
/// angular basis. The caller checks the combined line/arc graph size, native
/// support planes, owner connectivity and fan topology before sewing.
pub fn split(arcs: &[Trim], tolerance_mm: f64) -> Checked<Split> {
    if !tolerance_mm.is_finite() || tolerance_mm <= 0. || arcs.len() > LIMIT {
        return Err("Invalid tolerance or too many circular edges");
    }
    let mut remaining = BTreeMap::new();
    for &a in arcs {
        a.check(tolerance_mm)?;
        if remaining.insert(a.source, a).is_some() {
            return Err("Repeated circular source");
        }
    }
    let mut out = Split::default();
    let mut room = LIMIT;
    while let Some((_, seed)) = remaining.pop_first() {
        // Discover the entire connected component before testing that all
        // supports in it are within tolerance pairwise.
        let mut group = vec![seed];
        let mut at = 0;
        while at < group.len() {
            let current = group[at];
            remaining.retain(|_, a| {
                if current.gap(a) > tolerance_mm {
                    true
                } else {
                    group.push(*a);
                    false
                }
            });
            at += 1;
        }
        group.sort_by_key(|a| a.source);
        let mut ring = Ring::new(&group, tolerance_mm)?;
        for arc in group {
            if room == 0 {
                return Err("Too many resulting circular pieces");
            }
            let pieces = ring.put(arc, tolerance_mm, room)?;
            room -= pieces.len();
            out.per_source.insert(arc.source, pieces);
        }
        ring.match_slots(&mut out)?;
    }
    out.pairs.sort_unstable();
    out.unpaired.sort_unstable();
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    const EPS: f64 = 1e-5;
    fn key(source: i32, part: usize) -> Key {
        Key { source, part }
    }
    fn arc(source: i32, owner: usize, start: i32, sweep: i32) -> Trim {
        let vertices = if sweep.abs() == 360 {
            None
        } else {
            Some([start.rem_euclid(360), (start + sweep).rem_euclid(360)])
        };
        Trim {
            source,
            owner,
            center_mm: [1.5, -2., -7.5],
            radius_mm: 10.,
            start_rad: f64::from(start).to_radians(),
            sweep_rad: f64::from(sweep).to_radians(),
            vertices,
        }
    }
    fn check(degrees: f64, actual: f64) {
        assert!(
            (degrees - actual.to_degrees()).abs() < 1e-10,
            "{degrees} vs {}",
            actual.to_degrees()
        );
    }
    fn ordered(arcs: &[Trim]) -> Split {
        let result = split(arcs, EPS).unwrap();
        let mut reversed = arcs.to_vec();
        reversed.reverse();
        assert_eq!(result, split(&reversed, EPS).unwrap());
        result
    }

    #[test]
    fn complete_circles_do_not_introduce_vertices() {
        let a = arc(1, 1, 29, 360);
        let b = arc(2, 2, -112, -360);
        let s = ordered(&[a, b]);
        assert_eq!(s.pairs, [[key(1, 1), key(2, 1)]]);
        assert!(s.unpaired.is_empty());
        for t in [a, b] {
            assert_eq!(
                s.per_source[&t.source],
                [Piece {
                    vertices: None,
                    start_rad: t.start_rad,
                    sweep_rad: t.sweep_rad
                }]
            );
        }
        assert_eq!(ordered(&[a]).unpaired, [key(1, 1)]);
    }

    #[test]
    fn covered_and_remaining_arcs_wrap_across_parameter_origin() {
        let s = ordered(&[arc(1, 1, 12, 360), arc(2, 2, 60, -100)]);
        let p = &s.per_source[&1];
        assert_eq!(p.len(), 2);
        assert_eq!(p[0].vertices, Some([60, 320]));
        assert_eq!(p[1].vertices, Some([320, 60]));
        check(260., p[0].sweep_rad);
        check(100., p[1].sweep_rad);
        assert_eq!(s.pairs, [[key(1, 2), key(2, 1)]]);
        assert_eq!(s.unpaired, [key(1, 1)]);
        // A different seam position on the same full circle changes no cuts.
        assert_eq!(s, ordered(&[arc(1, 1, 210, 360), arc(2, 2, 60, -100)]));
    }

    #[test]
    fn complementary_arcs_with_identical_vertex_ids_do_not_pair() {
        let a = arc(1, 1, 0, 180);
        let c = ordered(&[a, arc(2, 2, 0, -180)]);
        assert!(c.pairs.is_empty());
        assert_eq!(c.unpaired, [key(1, 1), key(2, 1)]);
        assert_eq!(
            ordered(&[a, arc(2, 2, 180, -180)]).pairs,
            [[key(1, 1), key(2, 1)]]
        );
        let d = ordered(&[arc(1, 1, 350, 30), arc(2, 2, 350, -330)]);
        assert!(d.pairs.is_empty());
    }

    #[test]
    fn wrap_with_staggered_residuals() {
        let s = ordered(&[arc(9, 1, 300, 130), arc(3, 2, 150, -130)]);
        assert_eq!(s.pairs, [[key(3, 2), key(9, 2)]]);
        assert_eq!(s.unpaired, [key(3, 1), key(9, 1)]);
        check(80., s.per_source[&9][0].sweep_rad);
        check(-80., s.per_source[&3][0].sweep_rad);
        check(50., s.per_source[&9][1].sweep_rad);
        check(-50., s.per_source[&3][1].sweep_rad);
    }

    #[test]
    fn two_major_arcs_can_have_two_disconnected_overlaps() {
        let s = ordered(&[arc(1, 1, 0, 270), arc(2, 2, 180, 270)]);
        assert_eq!(s.pairs, [[key(1, 1), key(2, 3)], [key(1, 3), key(2, 1)]]);
        assert_eq!(s.unpaired, [key(1, 2), key(2, 2)]);
        for p in s.per_source.values().flatten() {
            check(90., p.sweep_rad);
        }
    }

    #[test]
    fn alternating_owner_cuts_sew_entire_circumference() {
        let s = ordered(&[
            arc(1, 1, 0, 200),
            arc(2, 1, 200, 160),
            arc(3, 2, 70, -110),
            arc(4, 2, 320, -250),
        ]);
        assert_eq!(s.pairs.len(), 4);
        assert!(s.unpaired.is_empty());
        assert_eq!(s.per_source[&1][0].vertices, Some([0, 70]));
        assert_eq!(s.per_source[&3][0].vertices, Some([70, 0]));
        assert_eq!(s.per_source[&3][1].vertices, Some([0, 320]));
        let t = ordered(&[
            arc(1, 1, 35, -360),
            arc(2, 2, 120, 120),
            arc(3, 2, 240, 120),
            arc(4, 2, 0, 120),
        ]);
        assert_eq!(t.pairs.len(), 3);
        assert!(t.unpaired.is_empty());
        for p in &t.per_source[&1] {
            check(-120., p.sweep_rad);
        }
    }

    #[test]
    fn separate_supports_never_exchange_cut_positions() {
        let a = arc(1, 1, 200, 360);
        let mut b = arc(2, 2, 300, 80);
        let mut c = arc(3, 3, 140, 160);
        b.center_mm[2] += 1.1 * EPS;
        c.radius_mm += 1.1 * EPS;
        let s = ordered(&[a, b, c]);
        assert!(s.pairs.is_empty());
        assert_eq!(s.unpaired.len(), 3);
        assert_eq!(s.per_source[&1][0].vertices, None);
        b.center_mm[2] -= 0.9 * EPS;
        b.radius_mm += 0.4 * EPS;
        assert_eq!(ordered(&[a, b]).pairs.len(), 1);
    }

    #[test]
    fn same_owner_and_triple_coverage_are_rejected() {
        let a = arc(1, 1, 0, 360);
        assert!(split(&[a, arc(2, 1, 220, -80)], EPS).is_err());
        assert_eq!(
            split(&[a, arc(2, 2, 180, 300), arc(3, 3, 30, -45)], EPS).unwrap_err(),
            "A seam must involve exactly two edges"
        );
        assert_eq!(
            split(&[a, arc(2, 2, 11, -360), arc(3, 3, 88, 360)], EPS).unwrap_err(),
            "A seam must involve exactly two edges"
        );
    }

    #[test]
    fn pairwise_support_and_vertex_budgets_reject_drift() {
        let a = arc(1, 1, 0, 120);
        let mut b = arc(2, 2, 120, 120);
        let mut c = arc(3, 3, 240, 120);
        b.center_mm[0] += 0.7 * EPS;
        c.center_mm[0] -= 0.7 * EPS;
        assert_eq!(
            split(&[a, b, c], EPS).unwrap_err(),
            "Circular support tolerance chain"
        );
        b = arc(2, 2, 120, 120);
        c = arc(3, 3, 120, -50);
        b.start_rad += 0.7 * EPS / b.radius_mm;
        c.start_rad -= 0.7 * EPS / c.radius_mm;
        assert_eq!(
            split(&[a, b, c], EPS).unwrap_err(),
            "Inconsistent circular vertex or tolerance chain"
        );
        b.center_mm[2] += 0.6 * EPS;
        assert!(split(&[a, b], EPS).is_err());
        b.center_mm[2] -= 0.5 * EPS;
        let s = ordered(&[a, b]);
        assert_eq!(s.per_source[&2][0].start_rad, b.start_rad);
        assert_eq!(s.per_source[&2][0].sweep_rad, b.sweep_rad);
    }

    #[test]
    fn invalid_and_collapsed_trims_are_refused() {
        let a = arc(1, 1, 0, 180);
        for sweep_rad in [
            0.,
            f64::INFINITY,
            f64::NAN,
            TAU + 0.01,
            EPS / 20.,
            TAU - EPS / 20.,
            -TAU,
        ] {
            assert!(split(&[Trim { sweep_rad, ..a }], EPS).is_err());
        }
        for b in [
            Trim {
                vertices: None,
                ..a
            },
            Trim {
                vertices: Some([7, 7]),
                ..a
            },
            Trim { owner: 0, ..a },
            Trim { source: -3, ..a },
            Trim {
                start_rad: 1e20,
                ..a
            },
            Trim {
                center_mm: [0., f64::NAN, 1.],
                ..a
            },
            Trim {
                radius_mm: EPS,
                ..a
            },
        ] {
            assert!(split(&[b], EPS).is_err());
        }
        assert!(split(&[a, a], EPS).is_err());
        for tol in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(split(&[a], tol).is_err());
        }
        let b = Trim {
            vertices: Some([1, 180]),
            ..arc(2, 2, 0, -180)
        };
        assert_eq!(
            split(&[a, b], EPS).unwrap_err(),
            "Ambiguous circular vertices"
        );
        // A valid input inventory that would expand to 514 pieces.
        let mut many = vec![arc(1, 1, 0, 360)];
        let tick = TAU / 257.;
        for k in 0..257 {
            many.push(Trim {
                source: k + 2,
                start_rad: f64::from(k) * tick,
                sweep_rad: tick,
                vertices: Some([k, (k + 1) % 257]),
                ..arc(2, 2, 0, 1)
            });
        }
        assert!(split(&many, EPS).is_err());
    }

    // Independent oracle on eight equal bins. Cover each traversed interval
    // directly, including negative sweeps, then compare bitwise AND and XOR.
    fn bits(start: f64, sweep: f64) -> u8 {
        let a = (start * 4. / PI).round() as i32;
        let n = (sweep * 4. / PI).round() as i32;
        assert!((1..=8).contains(&n.abs()));
        let mut mask = 0;
        for k in 0..n.abs() {
            let sector = if n > 0 { a + k } else { a - k - 1 };
            mask |= 1 << sector.rem_euclid(8);
        }
        mask
    }
    #[test]
    fn all_signed_octant_pairs_agree_with_discrete_coverage() {
        let trims = (0..8)
            .flat_map(|v| {
                (-8..=8)
                    .filter(|&n| n != 0)
                    .map(move |n| arc(1, 1, v * 45, n * 45))
            })
            .collect::<Vec<_>>();
        for a in &trims {
            for other in &trims {
                let b = Trim {
                    source: 2,
                    owner: 2,
                    ..*other
                };
                let s = split(&[*a, b], EPS).unwrap();
                let left = bits(a.start_rad, a.sweep_rad);
                let right = bits(b.start_rad, b.sweep_rad);
                let mask = |k: Key| {
                    let p = s.per_source[&k.source][k.part - 1];
                    bits(p.start_rad, p.sweep_rad)
                };
                let mut matched = 0;
                let mut free = 0;
                for &[u, v] in &s.pairs {
                    assert_eq!(mask(u), mask(v));
                    assert_eq!(matched & mask(u), 0);
                    matched |= mask(u);
                }
                for &id in &s.unpaired {
                    assert_eq!(free & mask(id), 0);
                    free |= mask(id);
                }
                assert_eq!(matched, left & right);
                assert_eq!(free, left ^ right);
                for trim in [*a, b] {
                    let trace = &s.per_source[&trim.source];
                    let total = trace.iter().map(|p| p.sweep_rad).sum::<f64>();
                    assert!((trim.sweep_rad - total).abs() < 1e-12);
                    assert!(
                        trace
                            .iter()
                            .all(|p| p.sweep_rad.signum() == trim.sweep_rad.signum())
                    );
                    for pair in trace.windows(2) {
                        assert_eq!(pair[0].vertices.unwrap()[1], pair[1].vertices.unwrap()[0]);
                        assert!(
                            (pair[0].start_rad + pair[0].sweep_rad - pair[1].start_rad).abs()
                                < 1e-12
                        );
                    }
                }
            }
        }
    }
}
