//! Continuous stock at the full major-diameter envelope. We do not count
//! a gap, a second solid or material below the first interrupted section.
use super::*;

pub(super) struct Envelope {
    pub start: f64,
    pub center: P3,
    pub ring: Window,
}
impl Envelope {
    pub fn new(center: P2, diameter: f64, seat: Option<drill::Seat>) -> Result<Self> {
        let ring = Window::circle(
            center,
            diameter / (2. * (std::f64::consts::PI / 128.).cos()),
        )?;
        Ok(Self {
            ring,
            center: [center[0], center[1], 0.],
            start: seat.map_or(0., |s| s.depth),
        })
    }

    pub fn available(&self, surface: &Surface, mesh: &Facets, cap: Option<Cap>) -> f64 {
        const EPS: f64 = 1e-8;
        let mut end = cap.map_or(f64::INFINITY, |c| {
            self.ring
                .ring
                .iter()
                .map(|&p| c.height(p))
                .fold(f64::INFINITY, f64::min)
        });
        let mut poly = vec![];
        let mut tmp = vec![];
        let core = &self.ring;
        for tri in &mesh.tris {
            let t = tri.map(|i| mesh.pts[i]);
            if t.iter().all(|p| p[2] <= self.start + EPS)
                || t.iter().all(|p| p[2] >= end)
                || t.iter().all(|p| p[0] < core.x.0 - EPS)
                || t.iter().all(|p| p[0] > core.x.1 + EPS)
                || t.iter().all(|p| p[1] < core.y.0 - EPS)
                || t.iter().all(|p| p[1] > core.y.1 + EPS)
            {
                continue;
            }
            // Keep vertical and edge-on triangles too. A pocket that misses
            // the center ray can still breach the major-diameter cylinder.
            clip(&t, &mut poly, |p| p[2] - self.start - EPS);
            let mut a = core.ring[core.ring.len() - 1];
            for &b in &core.ring {
                if poly.is_empty() {
                    break;
                }
                let tol = (a[0] - b[0]).hypot(a[1] - b[1]) * EPS;
                clip(&poly, &mut tmp, |p| side(a, b, p) + tol);
                std::mem::swap(&mut tmp, &mut poly);
                a = b;
            }
            for p in &poly {
                end = end.min(p[2]);
            }
            if end <= self.start + 2. * EPS {
                return 0.;
            }
        }
        // No surface intersects this open interval. One winding query
        // resolves membership of the entire connected volume.
        if end.is_finite()
            && end > self.start + 2. * EPS
            && drill::inside(surface, self.center, 0.5 * (self.start + end))
        {
            end - self.start
        } else {
            0.
        }
    }
}

#[derive(Default, Clone, Copy, Serialize)]
pub(super) struct Stock {
    pub body: Option<i32>,
    pub continuous_mm: f64,
}
impl Stock {
    pub fn include(&mut self, body: i32, available: f64) {
        if available > self.continuous_mm {
            self.body = Some(body);
            self.continuous_mm = available;
        }
    }
}

pub(super) fn report(bore: &bore::Bore, start: f64, available: &[f64]) -> Option<(bool, Value)> {
    if let Some(row) = &bore.taper {
        let short = available
            .iter()
            .enumerate()
            .filter_map(|(i, &v)| (v + 1e-6 < row.useful_mm).then_some(i + 1))
            .collect::<Vec<_>>();
        return Some((
            true,
            json!({"start_mm":start,"envelope_diameter_mm":bore.spacing_diameter_mm,
            "continuous_mm":available,"useful_mm":row.useful_mm,"runout_mm":row.runout_mm,
            "available_pitches":available.iter().map(|v|v/row.pitch_mm).collect::<Vec<_>>(),
            "shorter_than_useful_profiles":short,
            "scope":"Informational comparison with worksheet useful length. Continuous stock uses a fixed clearance envelope from the cutting plane or the pilot countersink bottom. It does not predict native thread length or fastener engagement."}),
        ));
    }
    let pitch = bore.thread.as_ref()?.pitch_mm;
    let requested = bore.thread_depth_mm;
    let misses = available
        .iter()
        .enumerate()
        .filter_map(|(i, &v)| requested.filter(|&d| d >= v - 1e-6).map(|_| i + 1))
        .collect::<Vec<_>>();
    Some((
        misses.is_empty(),
        json!({
            "start_mm":start,"envelope_diameter_mm":bore.spacing_diameter_mm,"requested_depth_mm":requested,
            "continuous_mm":available,"available_pitches":available.iter().map(|v|v/pitch).collect::<Vec<_>>(),
            "unconfirmed_profiles":misses,"partial_depth_ok":requested.map(|_|misses.is_empty()),
            "scope":"From the cutting plane or recess bottom, continuous full major-diameter stock in one selected solid per profile, limited by the shortest end depth. Circumscribed 128-gon on tessellated geometry. Full taps are informational. No thread runout, fastener insertion or strength calculation."
        }),
    ))
}

#[cfg(test)]
mod tests {
    use super::super::super::tests::block;
    use super::*;
    fn measure(mesh: &Facets, start: f64, cap: Option<Cap>) -> Result<f64> {
        let mut e = Envelope::new([0., 0.], 6., None)?;
        e.start = start;
        let s = Surface::project(mesh, [0.; 3])?;
        Ok(e.available(&s, mesh, cap))
    }
    #[test]
    fn full_cross_section_and_caps() -> Result<()> {
        let m = block([-5., -5., 0.], [5., 5., 10.]);
        for (start, cap, want) in [
            (0., None, 10.),
            (1., None, 9.),
            (11., None, 0.),
            (2., Some(Cap::Flat(6.)), 4.),
            (0., Some(Cap::Flat(13.)), 10.),
        ] {
            assert!((measure(&m, start, cap)? - want).abs() < 1e-8);
        }
        let below = block([-5., -5., 1.], [5., 5., 10.]);
        assert_eq!(measure(&below, 0., None)?, 0.);
        let near_edge = block([-5., -5., 0.], [2.99, 5., 10.]);
        assert_eq!(measure(&near_edge, 0., None)?, 0.);
        let k = 0.5;
        let want = 8. - 3. * k / (std::f64::consts::PI / 128.).cos();
        let cap = Some(Cap::Plane {
            h: 8.,
            dx: k,
            dy: 0.,
        });
        assert!((measure(&m, 0., cap)? - want).abs() < 1e-8);
        let mut tilted = m;
        for p in &mut tilted.pts {
            if p[2] > 0. {
                p[2] = 8. + k * p[0];
            }
        }
        assert!((measure(&tilted, 0., None)? - want).abs() < 1e-6);
        Ok(())
    }
    #[test]
    fn interrupted_and_stacked_stock() -> Result<()> {
        let mut m = block([-5., -5., 0.], [5., 5., 10.]);
        // The axis never enters this void. The thread envelope does.
        let void = block([2.8, -0.1, 4.], [3.5, 0.1, 5.]);
        m.pts.extend(void.pts);
        m.tris
            .extend(void.tris.into_iter().map(|[a, b, c]| [a + 8, c + 8, b + 8]));
        assert!((measure(&m, 0., None)? - 4.).abs() < 1e-8);
        assert_eq!(measure(&m, 4.5, None)?, 0.);
        assert!((measure(&m, 5., None)? - 5.).abs() < 1e-8);
        let mut best = Stock::default();
        best.include(1, measure(&block([-5., -5., 0.], [5., 5., 3.]), 0., None)?);
        best.include(2, measure(&block([-5., -5., 3.], [5., 5., 11.]), 0., None)?);
        assert_eq!(best.body, Some(1));
        assert_eq!(best.continuous_mm, 3.);
        Ok(())
    }
}
