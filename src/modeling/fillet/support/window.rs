use super::*;
use cage::{add, mul};
use std::f64::consts::TAU;
pub(super) const ANG: f64 = 1e-9;
#[derive(Clone, Copy)]
pub(super) struct Window {
    pub(super) start: P3,
    pub(super) normal: P3,
    pub(super) span: f64,
}
impl Window {
    pub(super) fn read(e: &Obj, center: P3, radius: f64) -> Result<Self> {
        let eval = e.obj("Evaluator")?;
        let [lo, hi] = eval.out_numbers::<2>("GetParamExtents")?;
        let span = eval.length_mm(lo, hi)? / radius;
        ensure!(
            span > ANG && span <= TAU + ANG && (span < TAU - ANG || e.int("GeometryType")? == 5124),
            "Expected a nondegenerate trimmed circular edge"
        );
        let start = unit(sub(eval.curve_value(lo, false)?, center))?;
        let normal = unit(cross(start, eval.curve_value(lo, true)?))?;
        let w = Self {
            start,
            normal,
            span: span.min(TAU),
        };
        for (t, theta) in [(lo, 0.), (hi, span)] {
            ensure!(
                distance(
                    add(center, mul(w.ray(theta), radius)),
                    eval.curve_value(t, false)?
                ) < 1e-5,
                "Arc parameterization does not match its endpoints"
            );
        }
        Ok(w)
    }
    pub(super) fn ray(self, t: f64) -> P3 {
        let (s, c) = t.sin_cos();
        add(mul(self.start, c), mul(cross(self.normal, self.start), s))
    }
    pub(super) fn angle(self, d: P3) -> f64 {
        dot(d, cross(self.normal, self.start))
            .atan2(dot(d, self.start))
            .rem_euclid(TAU)
    }
    pub(super) fn contains(self, d: P3) -> bool {
        let t = self.angle(d);
        t <= self.span + ANG || t >= TAU - ANG
    }
    pub(super) fn common(self, b: Self) -> Option<P3> {
        let start = self.angle(if dot(self.normal, b.normal) > 0. {
            b.start
        } else {
            b.ray(b.span)
        });
        [start, start - TAU].into_iter().find_map(|x| {
            let lo = x.max(0.);
            let hi = (x + b.span).min(self.span);
            (hi - lo > ANG).then(|| self.ray((lo + hi) * 0.5))
        })
    }
}

pub(super) fn free(span: f64, mut blocked: Vec<P2>) -> Vec<P2> {
    blocked.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let mut start = 0.;
    let mut parts = vec![];
    for [a, b] in blocked {
        if a > start + ANG {
            parts.push([start, a]);
        }
        start = start.max(b);
    }
    if span > start + ANG {
        parts.push([start, span]);
    }
    parts
}
