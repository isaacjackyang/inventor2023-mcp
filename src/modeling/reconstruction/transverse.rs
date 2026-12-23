//! Perpendicular drilling from the sides of rectangular stock. All measurements
//! are in the part frame until recipe emission.
use super::infer::{Band, Model, Profile};
use super::*;

pub(super) struct Opening {
    pub center: P3,
    pub normal: P3,
    pub radius: f64,
    pub blind_end: bool,
}
#[derive(Clone, Copy, Serialize)]
pub(super) struct CrossHole {
    pub entry: P3,
    pub end: P3,
    pub axis: usize,
    pub radius: f64,
    pub through: bool,
}
impl CrossHole {
    pub fn depth(&self) -> f64 {
        (self.entry[self.axis] - self.end[self.axis]).abs()
    }
    pub fn volume(&self) -> f64 {
        PI * self.radius * self.radius * self.depth()
    }
    // Closest distance between two axis-aligned centre segments.
    // Treat the tips as rounded when checking clearance, conservatively.
    fn clear(&self, b: Self) -> bool {
        let delta: P3 = std::array::from_fn(|i| {
            let lo = self.entry[i].min(self.end[i]).max(b.entry[i].min(b.end[i]));
            let hi = self.entry[i].max(self.end[i]).min(b.entry[i].max(b.end[i]));
            (lo - hi).max(0.)
        });
        select::norm(delta) > self.radius + b.radius + EPS
    }
    fn axial(b: Band) -> Self {
        let [x, y] = b.disk.center;
        Self {
            entry: [x, y, b.lo],
            end: [x, y, b.hi],
            radius: b.disk.radius,
            axis: 2,
            through: false,
        }
    }
}

impl Model {
    pub(super) fn transverse(&mut self, mut openings: Vec<Opening>, walls: &[Wall]) -> Result<()> {
        let frame = self.frame;
        let mut local = |p| [dot(p, frame.x), dot(p, frame.y), dot(p, frame.z)];
        for wall in walls {
            ensure!(
                wall.inward
                    && wall.r == wall.end_r
                    && (wall.sweep - TAU).abs() < 1e-6
                    && select::norm(wall.moment) < 1e-6,
                "Invalid cross bore"
            );
            let mut take = |p, q| -> Result<bool> {
                let n = unit(sub(p, q))?;
                let i = openings
                    .iter()
                    .position(|o| {
                        close(o.center, p)
                            && (o.radius - wall.r).abs() < EPS
                            && dot(n, o.normal) * (if o.blind_end { -1. } else { 1. }) > 1. - 1e-7
                    })
                    .context("Missing cross bore rim")?;
                Ok(openings.swap_remove(i).blind_end)
            };
            let (a, b) = (wall.a, wall.b);
            let (bottom, top) = (take(a, b)?, take(b, a)?);
            ensure!(!bottom || !top, "Enclosed cross bore");
            let [entry, end] = if bottom { [b, a] } else { [a, b] }.map(&mut local);
            let axis = if (entry[0] - end[0]).abs() > EPS {
                0
            } else {
                1
            };
            ensure!(
                (0..3).all(|i| i == axis || (entry[i] - end[i]).abs() < EPS),
                "Cross bore must follow local X or Y"
            );
            self.cross_holes.push(CrossHole {
                entry,
                end,
                axis,
                radius: wall.r,
                through: !bottom && !top,
            })
        }
        ensure!(openings.is_empty(), "Unmatched side openings");
        self.check_transverse()
    }
    pub(super) fn check_transverse(&self) -> Result<()> {
        if self.cross_holes.is_empty() {
            return Ok(());
        }
        let Profile::Polygon(p) = &self.stock.section else {
            bail!("Cross holes require rectangular stock")
        };
        ensure!(
            p.len() == 4 && self.pockets.is_empty(),
            "Cross holes require plain rectangular stock"
        );
        let mut low = [f64::INFINITY, f64::INFINITY, self.stock.bottom];
        let mut high = [f64::NEG_INFINITY, f64::NEG_INFINITY, self.stock.top];
        for q in p {
            for j in 0..2 {
                low[j] = low[j].min(q[j]);
                high[j] = high[j].max(q[j]);
            }
        }
        ensure!(
            p.iter().all(
                |q| (0..2).all(|i| (q[i] - low[i]).abs() < EPS || (q[i] - high[i]).abs() < EPS)
            ),
            "Align cross hole stock with local axes"
        );
        for (n, h) in self.cross_holes.iter().enumerate() {
            let i = h.axis;
            let (a, b) = if h.entry[i] < h.end[i] {
                (low[i], high[i])
            } else {
                (high[i], low[i])
            };
            ensure!(
                (a - h.entry[i]).abs() < EPS
                    && h.depth() > EPS
                    && (if h.through {
                        (b - h.end[i]).abs() < EPS
                    } else {
                        h.depth() < (b - a).abs() - EPS
                    }),
                "Invalid cross bore depth"
            );
            ensure!(
                (0..3).all(|k| k == i
                    || (h.entry[k] > low[k] + h.radius + EPS
                        && h.entry[k] < high[k] - h.radius - EPS)),
                "Cross bore breaks out of stock"
            );
            ensure!(
                self.cross_holes[..n].iter().all(|&q| h.clear(q))
                    && self
                        .holes
                        .iter()
                        .flat_map(|b| b.bands())
                        .all(|b| h.clear(CrossHole::axial(b))),
                "Cross bores intersect or have insufficient clearance"
            );
        }
        Ok(())
    }
}
