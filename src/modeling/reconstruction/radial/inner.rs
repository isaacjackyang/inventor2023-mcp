//! Coverage of the inner intersection on each individual axial land.
//! Work in the unscaled source, before an elliptical diameter edit.
use super::*;

type Arcs = Vec<(f64, f64)>;

pub(super) struct Band {
    pub joined: bool,
    pub arcs: [Arcs; 2],
}

impl Band {
    // Add the complement of the expected intervals. This lets the
    // normal full-turn check detect missing, repeated or extra trims
    // on each land, even when the two sides join on a different one.
    fn outside(mut expected: Arcs) -> Arcs {
        expected.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut result = vec![];
        let mut start = 0.;
        for (a, b) in expected {
            if a > start {
                result.push((start, a));
            }
            start = b;
        }
        if start < TAU {
            result.push((start, TAU));
        }
        result
    }

    fn interval(radius: f64, e: f64, r: f64, lo: f64, hi: f64) -> Self {
        let half = |z: f64| ((r - z) * (r + z)).max(0.).sqrt();
        if e + half(0_f64.clamp(lo, hi)) < radius {
            // Two independent signs of X, each mapped to a drill
            // azimuth. The cosine of that angle is z/r.
            let a = (hi / r).acos();
            let b = (lo / r).acos();
            let mask = Self::outside(vec![(a, b), (TAU - b, TAU - a)]);
            return Self {
                joined: false,
                arcs: [mask.clone(), mask],
            };
        }

        // On a partially open cylinder atan2(x,z) traverses one turn.
        // For x>0 the near side y=e-half runs from +r to -r in Z.
        // The far side y=e+half exists only outside the two turning
        // heights +/-turn. Mirror all surviving pieces for x<0.
        let angle = |z: f64, sign: f64| {
            let y = e + sign * half(z);
            ((radius - y) * (radius + y)).max(0.).sqrt().atan2(z)
        };
        let turn = half(radius - e);
        let mut spans = vec![(angle(hi, -1.), angle(lo, -1.))];
        if hi > turn {
            spans.push((if lo > turn { angle(lo, 1.) } else { 0. }, angle(hi, 1.)));
        }
        if lo < -turn {
            spans.push((angle(lo, 1.), if hi < -turn { angle(hi, 1.) } else { PI }));
        }
        for i in 0..spans.len() {
            let (a, b) = spans[i];
            spans.push((TAU - b, TAU - a));
        }
        Self {
            joined: true,
            arcs: [Self::outside(spans), vec![]],
        }
    }

    pub fn for_drill(d: &Located, inner: f64, lands: &[shoulder::Shoulder]) -> Vec<Self> {
        let e = d.offset.abs();
        let r = d.drill.radius;
        let mut bands = vec![];
        let mut lo = -r;
        let mut radius = inner;
        for step in lands.iter().filter(|s| s.inward) {
            let hi = step.station - d.station;
            bands.push(Self::interval(step.radii[0], e, r, lo, hi));
            radius = step.radii[1];
            lo = hi;
        }
        if bands.is_empty() {
            // The original complete chart also applies to oblique
            // bores and to constant lumens missed by the bore entirely.
            bands.push(Self {
                joined: inner > 0. && inner < e + r,
                arcs: Default::default(),
            });
        } else {
            bands.push(Self::interval(radius, e, r, lo, r));
        }
        bands
    }

    pub fn check(&mut self) -> Result<()> {
        coverage(&mut self.arcs[0])?;
        if !self.joined {
            coverage(&mut self.arcs[1])?;
        }
        Ok(())
    }
}
