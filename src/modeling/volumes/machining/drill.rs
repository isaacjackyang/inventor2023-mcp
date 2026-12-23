//! Bound a drill by regular polygons at every height. On each of the
//! trapezoids of a countersink its cutting depth is an affine function.
use super::*;
#[derive(Clone, Copy)]
pub(super) struct Seat {
    pub width: f64,
    pub depth: f64,
    tapered: bool,
}
impl Seat {
    pub fn new(r: &Recess, bore: f64, limit: Option<f64>) -> Result<Self> {
        let (width, depth) = r.dimensions(Some(bore), limit)?;
        let depth = depth.context("Missing shoulder depth")?;
        ensure!(
            (1e-6..=1e5).contains(&depth) && width - bore > 1e-5,
            "Recess too thin or deep to measure"
        );
        Ok(Self {
            width,
            depth,
            tapered: matches!(r, Recess::Countersink { .. }),
        })
    }
}
#[derive(Clone, Copy)]
pub(super) enum Cap {
    Flat(f64),
    Plane {
        h: f64,
        dx: f64,
        dy: f64,
    },
    Slope {
        a: P3,
        b: P3,
        scale: f64,
        offset: f64,
    },
}
impl Cap {
    pub fn height(self, p: P3) -> f64 {
        match self {
            Self::Flat(h) => h,
            Self::Plane { h, dx, dy } => h + dx * p[0] + dy * p[1],
            Self::Slope {
                a,
                b,
                scale,
                offset,
            } => offset + side(a, b, p) * scale,
        }
    }
}
/// A closed envelope from the start of the cone to the tip plus the
/// requested axial allowance. Flat holes use a zero-height cone.
#[derive(Clone, Copy, Debug)]
pub(super) struct Bottom {
    pub base: f64,
    pub rise: f64,
    pub floor: Option<f64>,
}
impl Bottom {
    pub fn new(
        d: f64,
        depth: Option<f64>,
        angle: Option<f64>,
        floor: Option<f64>,
    ) -> Result<Option<Self>> {
        if angle.is_none() && floor.is_none() {
            return Ok(None);
        }
        let base = depth.context("A drill point or minimum floor requires a blind depth_mm")?;
        if let Some(v) = floor {
            positive(v)?;
        }
        let rise = if let Some(a) = angle {
            ensure!(
                a > 0. && a < 180.,
                "Use an included drill angle between 0 and 180 degrees"
            );
            let h = d / (2. * (a.to_radians() / 2.).tan());
            ensure!(
                (1e-6..=1e5).contains(&h),
                "Drill point too short or long to resolve"
            );
            h
        } else {
            0.
        };
        Ok(Some(Self { base, rise, floor }))
    }
    pub fn end(self) -> f64 {
        self.base + self.rise
    }
    // No shell triangles may enter or touch the protected solid. Test the
    // unprojected mesh too, since a vertical cavity wall has zero XY area.
    fn contained(self, core: &Window, center: P3, mesh: &Facets, surface: &Surface) -> bool {
        const EPS: f64 = 1e-8;
        let allowance = self.floor.unwrap_or(0.);
        let top = self.end() + allowance;
        let mut poly = Vec::new();
        let mut tmp = Vec::new();
        for ids in &mesh.tris {
            let t = ids.map(|i| mesh.pts[i]);
            if t.iter().all(|q| q[2] < self.base - EPS)
                || t.iter().all(|q| q[2] > top + EPS)
                || t.iter().all(|q| q[0] < core.x.0 - EPS)
                || t.iter().all(|q| q[0] > core.x.1 + EPS)
                || t.iter().all(|q| q[1] < core.y.0 - EPS)
                || t.iter().all(|q| q[1] > core.y.1 + EPS)
            {
                continue;
            }
            clip(&t, &mut tmp, |p| p[2] - self.base + EPS);
            clip(&tmp, &mut poly, |p| top - p[2] + EPS);
            let mut a = core.ring[core.ring.len() - 1];
            for &b in &core.ring {
                if poly.is_empty() {
                    break;
                }
                let tol = (a[0] - b[0]).hypot(a[1] - b[1]) * EPS;
                clip(&poly, &mut tmp, |p| side(a, b, p) + tol);
                std::mem::swap(&mut poly, &mut tmp);
                if self.rise > 0. && !poly.is_empty() {
                    let scale = self.rise / side(a, b, center);
                    clip(&poly, &mut tmp, |p| {
                        self.base + allowance - p[2] + (side(a, b, p) + tol) * scale + EPS
                    });
                    std::mem::swap(&mut poly, &mut tmp);
                }
                a = b;
            }
            if !poly.is_empty() {
                return false;
            }
        }
        // With no crossing, the entire connected envelope has the same
        // membership as its center. Use a half-open vertical winding test.
        inside(surface, center, (self.base + top) * 0.5)
    }
}
pub(super) fn inside(surface: &Surface, center: P3, z: f64) -> bool {
    let mut winding = 0.;
    for f in &surface.faces {
        if f.x.0 > center[0] {
            break;
        }
        if f.x.1 < center[0] || f.y.0 > center[1] || f.y.1 < center[1] {
            continue;
        }
        if (0..3).all(|i| {
            let (a, b) = (f.t[i], f.t[(i + 1) % 3]);
            // Evaluate the same determinant on a shared edge in either orientation.
            let (u, v, s) = if a[1] < b[1] || (a[1] == b[1] && a[0] < b[0]) {
                (a, b, 1.)
            } else {
                (b, a, -1.)
            };
            let det = side(u, v, center);
            if s > 0. { det >= 0. } else { det < 0. }
        }) && f.height(center) > z
        {
            winding += f.sign;
        }
    }
    winding == 1.
}

enum Shoulder {
    Flat(Window, f64),
    Tapered(Vec<(Window, Cap)>, f64),
}
// The material outside the cylindrical pilot has a piecewise linear
// axial cap. Each span is an annulus with one trapezoid per polygon edge.
// A flat annulus closes a shoulder when the taper ends above pilot size.
struct Annulus(Vec<(Window, Cap)>);
impl Annulus {
    fn new(center: P2, pilot: f64, scale: f64, parts: &[taper_cut::Segment]) -> Result<Self> {
        let mut out = Self(Vec::new());
        let mut last = pilot;
        let mut depth = 0.;
        for part in parts {
            let [a, b] = part.diameters_mm;
            let [start, end] = part.stations_mm;
            out.add(center, [a * scale, b * scale], start, end)?;
            last = b;
            depth = end;
        }
        if last > pilot + 1e-8 {
            out.add(center, [last * scale, pilot * scale], depth, depth)?;
        }
        Ok(out)
    }
    fn add(&mut self, center: P2, [large, small]: [f64; 2], start: f64, end: f64) -> Result<()> {
        let rim = Window::circle(center, large / 2.)?;
        let core = Window::circle(center, small / 2.)?;
        for i in 0..rim.ring.len() {
            let j = (i + 1) % rim.ring.len();
            let (a, b, c, d) = (rim.ring[i], rim.ring[j], core.ring[j], core.ring[i]);
            let window = Window::new(vec![a, b, c, d])?;
            let cap = Cap::Slope {
                a,
                b,
                offset: start,
                scale: (end - start) / side(a, b, c),
            };
            self.0.push((window, cap));
        }
        Ok(())
    }
    fn volume(&self, part: &Surface) -> f64 {
        let mut sum = Sum::default();
        for (w, cap) in &self.0 {
            sum.add(w.integrate(part, Some(*cap)));
        }
        sum.value
    }
}
struct Pipe {
    outside: Annulus,
    without_sink: Option<Annulus>,
}
impl Pipe {
    fn new(
        shape: &taper_cut::Shape,
        center: P2,
        pilot: f64,
        scale: f64,
        seat: Option<Seat>,
    ) -> Result<Self> {
        Ok(Self {
            outside: Annulus::new(center, pilot, scale, &shape.entry)?,
            without_sink: if seat.is_some() {
                Some(Annulus::new(
                    center,
                    pilot,
                    scale,
                    shape.unseated.as_slice(),
                )?)
            } else {
                None
            },
        })
    }
}
struct Cutter {
    pipe: Option<Pipe>,
    core: Window,
    seat: Option<Shoulder>,
    tip: Vec<(Window, Cap)>,
}
impl Cutter {
    fn new(
        center: P2,
        bore: f64,
        seat: Option<Seat>,
        bottom: Option<Bottom>,
        scale: f64,
        shape: Option<&taper_cut::Shape>,
    ) -> Result<Self> {
        let core = Window::circle(center, bore * scale / 2.)?;
        let pipe = shape
            .map(|v| Pipe::new(v, center, bore, scale, seat))
            .transpose()?;
        let seat = if let Some(s) = seat.filter(|_| pipe.is_none()) {
            let rim = Window::circle(center, s.width * scale / 2.)?;
            if s.tapered {
                let mut facets = Vec::with_capacity(rim.ring.len());
                for i in 0..rim.ring.len() {
                    let j = (i + 1) % rim.ring.len();
                    let (a, b, c, d) = (rim.ring[i], rim.ring[j], core.ring[j], core.ring[i]);
                    let w = Window::new(vec![a, b, c, d])?;
                    let cap = Cap::Slope {
                        a,
                        b,
                        offset: 0.,
                        scale: s.depth / side(a, b, c),
                    };
                    facets.push((w, cap));
                }
                Some(Shoulder::Tapered(facets, s.depth))
            } else {
                Some(Shoulder::Flat(rim, s.depth))
            }
        } else {
            None
        };
        let mut tip = vec![];
        if let Some(end) = bottom.filter(|v| v.rise > 0.) {
            let c = [center[0], center[1], 0.];
            for (i, &a) in core.ring.iter().enumerate() {
                let b = core.ring[(i + 1) % core.ring.len()];
                tip.push((
                    Window::new(vec![a, b, c])?,
                    Cap::Slope {
                        a,
                        b,
                        offset: 0.,
                        scale: end.rise / side(a, b, c),
                    },
                ));
            }
        }
        Ok(Self {
            core,
            seat,
            tip,
            pipe,
        })
    }
    // Each cap triangle shares an edge of the bore and the same apex.
    fn tip(&self, surface: &Surface, base: f64) -> f64 {
        let mut sum = Sum::default();
        for (w, cap) in &self.tip {
            sum.add(w.layer(surface, base, Some(*cap)));
        }
        sum.value
    }

    // Return total volume, volume at the mouth, and the core at the mouth.
    fn measure(&self, surface: &Surface, depth: Option<Cap>) -> (f64, f64, f64) {
        let core = self.core.integrate(surface, depth);
        if let Some(pipe) = &self.pipe {
            let outside = pipe.outside.volume(surface);
            let before = pipe.without_sink.as_ref().map_or(0., |a| a.volume(surface));
            return (core + outside, outside, before);
        }
        let (mouth, stem) = match &self.seat {
            Some(Shoulder::Flat(rim, h)) => (
                rim.removed(surface, Some(*h)),
                self.core.removed(surface, Some(*h)),
            ),
            Some(Shoulder::Tapered(pieces, h)) => {
                let mut sum = Sum::default();
                for (w, cap) in pieces {
                    sum.add(w.integrate(surface, Some(*cap)));
                }
                let stem = self.core.removed(surface, Some(*h));
                (sum.value + stem, stem)
            }
            None => (0., 0.),
        };
        (core + (mouth - stem), mouth, stem)
    }
}
pub(super) struct Drill {
    inner: Cutter,
    outer: Cutter,
    pub seat: Option<Seat>,
    pub bottom: Option<Bottom>,
    thread: Option<engagement::Envelope>,
    center: P3,
}
impl Drill {
    pub fn new(
        center: P2,
        bore: f64,
        seat: Option<Seat>,
        bottom: Option<Bottom>,
        major: Option<f64>,
        shape: Option<&taper_cut::Shape>,
    ) -> Result<Self> {
        Ok(Self {
            thread: major
                .map(|d| engagement::Envelope::new(center, d, seat))
                .transpose()?,
            inner: Cutter::new(center, bore, seat, bottom, 1., shape)?,
            center: [center[0], center[1], 0.],
            bottom,
            outer: Cutter::new(
                center,
                bore,
                seat,
                bottom,
                1. / (std::f64::consts::PI / 128.).cos(),
                shape,
            )?,
            seat,
        })
    }
    pub(super) fn inner_bore(&self) -> &Window {
        &self.inner.core
    }
    pub(super) fn outer_bore(&self) -> &Window {
        &self.outer.core
    }
    pub fn measure(&self, surface: &Surface, mesh: &Facets, depth: Option<Cap>) -> Contribution {
        let (lo, mouth_lo, core_lo) = self.inner.measure(surface, depth);
        let (hi, mouth_hi, core_hi) = self.outer.measure(surface, depth);
        // The annulus alone is not nested. Subtract the opposite bound.
        let extra = if self.seat.is_some() {
            [(mouth_lo - core_hi).max(0.), (mouth_hi - core_lo).max(0.)]
        } else {
            [0.; 2]
        };
        let mut tip = [0.; 2];
        let mut contained = false;
        if let Some(end) = self.bottom {
            tip = [
                self.inner.tip(surface, end.base),
                self.outer.tip(surface, end.base),
            ];
            contained = end.contained(&self.outer.core, self.center, mesh, surface);
        }
        Contribution {
            cut: [lo + tip[0], hi + tip[1]],
            stock: self
                .thread
                .as_ref()
                .map_or(0., |e| e.available(surface, mesh, depth)),
            extra,
            tip,
            contained,
        }
    }
}
