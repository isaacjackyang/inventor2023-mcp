//! Lower separation of two trimmed faces using Inventor's CalculateFacets
//! maximum chord-height contract. No vertex sampling for exclusion. Every
//! triangle pair contributes a separating projection (or zero), and BOTH
//! tessellation errors are subtracted. Range boxes remain independently
//! usable when a mesh or the complete traversal is unavailable.
use super::*;

struct Plate {
    p: Triangle,
    edges: Triangle,
    extent: V3,
}

impl Plate {
    fn new(p: Triangle) -> Self {
        let edges = std::array::from_fn(|i| sub(p[(i + 1) % 3], p[i]));
        let extent = std::array::from_fn(|i| {
            let (lo, hi) = bounds(&p, i);
            I::out(lo, hi)
        });
        Self { p, edges, extent }
    }

    fn projection(&self, axis: V3) -> I {
        self.p
            .iter()
            .map(|p| interval::dot(p.map(|x| I::out(x, x)), axis))
            .reduce(I::hull)
            .unwrap_or(I::ANY)
    }

    fn floor(&self, other: &Self, mut d: f64, limit: f64) -> f64 {
        // Directions merely propose axes. Only the outward-normalized
        // intervals and projections certify a separating plane.
        let mut propose = |axis: P3| {
            if let Some(v) = interval::normal(axis.map(I::exact)) {
                d = d.max((self.projection(v) - other.projection(v)).abs().lo);
            }
            d >= limit
        };
        for p in [self, other] {
            if propose(cross(p.edges[0], p.edges[1])) {
                return d;
            }
        }
        // A closest pair of skew edges, a vertex and an edge, or two
        // vertices need not have a triangle normal as their separator.
        for u in self.edges {
            for v in other.edges {
                if propose(cross(u, v)) {
                    return d;
                }
            }
        }
        for (a, b) in [(self, other), (other, self)] {
            for (i, e) in a.edges.iter().enumerate() {
                for q in b.p {
                    let delta = sub(q, a.p[i]);
                    if propose(delta) || propose(cross(*e, cross(delta, *e))) {
                        return d;
                    }
                }
            }
        }
        d
    }
}

pub(super) struct Mesh {
    plates: Vec<Plate>,
    error: I,
}

impl Mesh {
    pub fn read(face: &Obj, chord: f64, remaining: &mut usize, points: &[Witness]) -> Result<Self> {
        ensure!(*remaining > 0, "Facet budget exhausted");
        let raw = face.facets(chord)?;
        let n = raw.tris.len();
        ensure!(
            (1..=(*remaining).min(8192)).contains(&n),
            "Unusable face mesh"
        );
        *remaining -= n;
        let plates: Vec<_> = (0..n).map(|i| Plate::new(tri(&raw, i))).collect();
        ensure!(
            plates.iter().all(|p| p.extent.iter().all(|v| v.finite())),
            "Nonfinite face mesh"
        );
        // Include conversion rounding on the actual cm tolerance passed
        // to Inventor. Vertices are also padded for cm -> mm in projection.
        let error = I::exact(chord / 10.) * I::exact(10.);
        // Reject a contradictory tessellation. This check is a veto,
        // never evidence that samples alone cover a surface.
        ensure!(
            points.iter().all(|p| plates
                .iter()
                .any(|t| dist_sq(p.p, t.p) <= (error.hi + 1e-6).powi(2))),
            "Native chord-height check failed"
        );
        Ok(Self { plates, error })
    }

    pub fn floor(&self, other: &Self, work: &mut usize) -> Option<f64> {
        let n = self.plates.len().checked_mul(other.plates.len())?;
        if n > *work {
            return None;
        }
        let pad = self.error + other.error;
        let mut smallest = f64::INFINITY;
        for a in &self.plates {
            for b in &other.plates {
                *work -= 1;
                let d = interval::len2(interval::sub(a.extent, b.extent)).sqrt().lo;
                if d < smallest {
                    smallest = smallest.min(a.floor(b, d, smallest));
                }
                if smallest <= pad.hi {
                    return Some(0.);
                }
            }
        }
        smallest
            .is_finite()
            .then(|| (I::exact(smallest) - pad).lo.max(0.))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn complete_facets_subtract_both_chord_heights() {
        // Parallel tilted triangles have overlapping world boxes.
        let plate = |z: f64| Plate::new([[0., 0., z], [9., 0., 9. + z], [0., 9., z]]);
        let a = Mesh {
            plates: vec![plate(0.)],
            error: I::exact(0.002),
        };
        let b = Mesh {
            plates: vec![plate(4.), plate(2.)],
            error: I::exact(0.003),
        };
        assert_eq!(a.floor(&b, &mut 1), None);
        let d = a.floor(&b, &mut 2).unwrap();
        let expected = 2f64.sqrt() - 0.005;
        assert!(d <= expected && d > expected - 1e-11);
        assert_eq!(a.floor(&a, &mut 1), Some(0.));
    }
}
