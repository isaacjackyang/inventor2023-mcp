//! Two sweeps on the same sphere need not share a rotation axis.
//! Work on the unit sphere. Every boundary is a small circle (constant
//! latitude) or a great circle through the axis (an endpoint meridian).
use super::*;
const TOL: f64 = 1e-10;
#[derive(Clone, Copy)]
struct Cut {
    normal: P3,
    h: f64,
}
impl Cut {
    fn intersect(self, b: Self) -> Option<[P3; 2]> {
        let v = cross(self.normal, b.normal);
        let len = norm(v);
        if len < TOL {
            return None;
        }
        let dir = mul(v, 1. / len);
        let foot = mul(
            add(
                mul(cross(b.normal, dir), self.h),
                mul(cross(dir, self.normal), b.h),
            ),
            1. / len,
        );
        let d = 1. - dot(foot, foot);
        if d < -TOL {
            return None;
        }
        let step = mul(dir, d.max(0.).sqrt());
        Some([add(foot, step), sub(foot, step)])
    }
}
#[derive(Clone, Copy)]
struct Patch {
    w: Window,
    heights: P2,
}
impl Patch {
    fn contains(self, p: P3) -> bool {
        let h = dot(self.w.normal, p);
        (self.heights[0] - TOL..=self.heights[1] + TOL).contains(&h)
            && (norm(cross(p, self.w.normal)) < TOL || self.w.contains(p))
    }
    fn cuts(self) -> Vec<Cut> {
        let mut cuts = self
            .heights
            .map(|h| Cut {
                normal: self.w.normal,
                h,
            })
            .to_vec();
        if self.w.span < TAU - ANG {
            for t in [0., self.w.span] {
                cuts.push(Cut {
                    normal: cross(self.w.normal, self.w.ray(t)),
                    h: 0.,
                });
            }
        }
        cuts
    }
    fn hit(self, b: Self) -> Option<P3> {
        for (first, second) in [(self, b), (b, self)] {
            for h in first.heights {
                for t in [0., first.w.span * 0.5, first.w.span] {
                    let p = add(
                        mul(first.w.normal, h),
                        mul(first.w.ray(t), (1. - h * h).max(0.).sqrt()),
                    );
                    if second.contains(p) {
                        return Some(p);
                    }
                }
            }
        }
        let others = b.cuts();
        for a in self.cuts() {
            for &q in &others {
                if let Some(points) = a.intersect(q)
                    && let Some(p) = points
                        .into_iter()
                        .find(|&p| self.contains(p) && b.contains(p))
                {
                    return Some(p);
                }
            }
        }
        None
    }
}

struct Sweep<'a> {
    edge: &'a Check,
    side: usize,
    origin: P3,
    radius: f64,
    height: f64,
}
impl<'a> Sweep<'a> {
    fn new(edge: &'a Check, side: usize) -> Self {
        let face = edge.pair.sides[side];
        let height = face.normal[1] / face.curvature;
        let origin = sub(edge.frame.o, mul(edge.frame.w.normal, height));
        Self {
            edge,
            side,
            origin,
            radius: 1. / face.curvature.abs(),
            height,
        }
    }
    fn patch(&self, mm: f64) -> Option<Patch> {
        let delta = self.edge.pair.solve(mm)?.contacts[self.side][1];
        let heights = [
            self.height.min(self.height + delta),
            self.height.max(self.height + delta),
        ]
        .map(|z| (z / self.radius).clamp(-1., 1.));
        Some(Patch {
            w: self.edge.frame.w,
            heights,
        })
    }
    fn point(&self, p: P3) -> P3 {
        add(self.origin, mul(p, self.radius))
    }
    fn travel(&self, p: P3) -> f64 {
        self.edge.pair.sides[self.side].travel(self.edge.frame.local(p))
    }
}
impl Check {
    pub(super) fn spherical_contact(
        &self,
        i: usize,
        other: &Check,
        j: usize,
        k: usize,
    ) -> Result<Option<(f64, Value)>> {
        let a = Sweep::new(self, i);
        let b = Sweep::new(other, j);
        ensure!(
            distance(a.origin, b.origin) < 1e-5 && (a.radius - b.radius).abs() < 1e-5,
            "Inconsistent sphere"
        );
        let (ra, rb) = (self.radii[k], other.radii[k]);
        let mut hi = (self.limit.unwrap_or(1e10) / ra).min(other.limit.unwrap_or(1e10) / rb);
        if hi <= 0. {
            return Ok(None);
        }
        let hit = |t: f64| -> Result<Option<P3>> {
            let u = a.patch(ra * t).context("Invalid spherical sweep")?;
            let v = b.patch(rb * t).context("Invalid spherical sweep")?;
            Ok(u.hit(v))
        };
        // The adjacent-corner case needs a vertex solution, not a pair
        // of independently advancing fronts. Keep it explicit in results.
        ensure!(hit(0.)?.is_none(), "Shared spherical corner");
        hi *= 1. - 1e-11;
        let Some(mut p) = hit(hi)? else {
            return Ok(None);
        };
        let mut lo = 0f64;
        for _ in 0..56 {
            let mid = lo.midpoint(hi);
            if let Some(q) = hit(mid)? {
                hi = mid;
                p = q;
            } else {
                lo = mid;
            }
        }
        let point = a.point(p);
        Ok(Some((
            hi,
            json!({"edge":other.index,"face":self.indices[i],"point_mm":point,"scale":hi,
            "radii_mm":[ra*hi,rb*hi],"travel_mm":[a.travel(point),b.travel(point)],"kind":"spherical_sweeps"}),
        )))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cap(axis: P3, start: P3, h: f64) -> Patch {
        Patch {
            w: Window {
                normal: axis,
                start,
                span: TAU,
            },
            heights: [h, 0.96],
        }
    }
    #[test]
    fn oblique_spherical_fronts() {
        let x = [1., 0., 0.];
        let z = [0., 0., 1.];
        let h = 0.5f64.sqrt();
        let a = cap(z, x, h);
        assert!(a.hit(cap(x, z, h + 0.001)).is_none());
        let touch = a.hit(cap(x, z, h)).unwrap();
        assert!(distance(touch, [h, 0., h]) < 1e-7);
        assert!(a.hit(cap(x, z, h - 0.01)).is_some());
    }
    #[test]
    fn clipped_away_at_both_ends() {
        let mut a = cap([0., 0., 1.], [-1., 0., 0.], 0.4);
        a.w.span = 1.;
        let b = cap([1., 0., 0.], [0., 1., 0.], 0.4);
        assert!(a.hit(b).is_none());
        a.w.span = PI;
        assert!(a.hit(b).is_some());
    }
}
