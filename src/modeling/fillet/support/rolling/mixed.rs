//! Match non-linear rolling contacts with a planar strip, a circular rim
//! or a second rolling front. Search on the original radius scale. A
//! truncated Taylor estimate gives the wrong limit even on a cylinder.
use super::*;
use rim::partial::contact::Foot;

pub(super) struct Collision {
    pub(super) point: P3,
    pub(super) parallel: bool,
    pub(super) gap: Option<f64>,
}
pub(super) struct Event {
    pub(super) scale: f64,
    radii: P2,
    travel: P2,
    collision: Collision,
    pub(super) remaining: Option<f64>,
}
impl Event {
    pub(super) fn info(&self, peer: i32, face: Option<i32>, reverse: bool) -> Value {
        let order = |mut a: P2| {
            if reverse {
                a.swap(0, 1);
            }
            a
        };
        json!({"edge":peer,"face":face,"kind":"mixed_sweeps","parallel":self.collision.parallel,
        "point_mm":self.collision.point,"scale":self.scale,"radii_mm":order(self.radii),
        "travel_mm":order(self.travel),"available_mm":self.collision.gap,"remaining_mm":self.remaining})
    }
}
pub(in crate::modeling::fillet::support) struct Reverse {
    pub limit: f64,
    pub detail: Value,
    pub remaining: Option<f64>,
}
#[derive(Default)]
pub(in crate::modeling::fillet::support) struct Mixed {
    // Linear edge index, face key, control extremum.
    pub events: BTreeMap<(i32, i32, usize), Reverse>,
    pub resolved: std::collections::BTreeSet<i32>,
}
#[derive(Clone, Copy)]
enum Contact<'a> {
    Along {
        length: f64,
        ray: P3,
    },
    Planar {
        a: Foot<'a>,
        b: Foot<'a>,
        normal: P3,
    },
}
impl Check {
    pub(super) fn footprint(&self, i: usize) -> Foot<'static> {
        let f = self.frame;
        Foot::Round(
            f.o,
            f.r,
            self.pair.sides[i].tangent[0].signum(),
            (f.w.span < TAU - ANG).then_some(f.w),
        )
    }
    fn joint<'a>(&self, i: usize, b: &'a Support) -> Result<Option<Contact<'a>>> {
        let a = self.frame;
        let planar = self.kinds[i] == 5890;
        if let Support::Round(r) = b {
            let (o, radius, z, dr, dz) = r.section_axis();
            let delta = sub(o, a.o);
            if norm(cross(delta, a.w.normal)) < 1e-6 && norm(cross(z, a.w.normal)) < EPS {
                let ray = match r.window() {
                    Some(w) => {
                        let Some(ray) = a.w.common(w) else {
                            return Ok(None);
                        };
                        ray
                    }
                    None => a.w.ray(a.w.span / 2.),
                };
                let u = self.pair.sides[i].tangent;
                let v = [dr, dz * dot(z, a.w.normal), 0.];
                let offset = [radius - a.r, dot(delta, a.w.normal), 0.];
                let length = dot(offset, u);
                ensure!(
                    distance(mul(u, length), offset) < 1e-5,
                    "Mismatched meridian"
                );
                if length <= EPS || dot(u, v) > 0. {
                    return Ok(None);
                }
                ensure!(norm(add(u, v)) < 1e-6, "Misaligned circular fronts");
                return Ok(Some(Contact::Along { length, ray }));
            }
        }
        ensure!(planar, "Mixed wall axes do not coincide");
        Ok(Some(Contact::Planar {
            a: self.footprint(i),
            b: Foot::from_support(b),
            normal: a.w.normal,
        }))
    }
    fn search(
        &self,
        i: usize,
        contact: &Contact<'_>,
        radii: P2,
        hi: f64,
        travel: impl Fn(f64) -> Option<P2>,
    ) -> Result<Option<Event>> {
        let pair = self.pair;
        Self::search_contact(radii, hi, travel, |depths| match *contact {
            Contact::Along { length, ray } => {
                if depths[0] + depths[1] < length {
                    return None;
                }
                Some(Collision {
                    point: self.frame.world(pair.sides[i].point(depths[0]), ray),
                    parallel: true,
                    gap: Some(length),
                })
            }
            Contact::Planar { a, b, normal } => {
                a.overlap(b, depths, normal)
                    .map(|(point, parallel)| Collision {
                        point,
                        parallel,
                        gap: None,
                    })
            }
        })
    }
    pub(super) fn search_contact(
        radii: P2,
        mut hi: f64,
        travel: impl Fn(f64) -> Option<P2>,
        collision: impl Fn(P2) -> Option<Collision>,
    ) -> Result<Option<Event>> {
        if hi <= 0. {
            return Ok(None);
        }
        ensure!(hi.is_finite(), "No finite contact bound");
        // An offset can cease to exist exactly at the curvature limit.
        if travel(hi).is_none() {
            hi *= 1. - 1e-12;
        }
        let hit = |s: f64| -> Result<Option<Collision>> {
            let depths = travel(s).context("Offset outside rolling branch")?;
            Ok(collision(depths))
        };
        ensure!(
            hit(0.)?.is_none(),
            "Existing corner requires a vertex check"
        );
        let Some(mut collision) = hit(hi)? else {
            return Ok(None);
        };
        let mut lo = 0f64;
        for _ in 0..60 {
            let m = lo.midpoint(hi);
            if let Some(c) = hit(m)? {
                hi = m;
                collision = c;
            } else {
                lo = m;
            }
        }
        let depths = travel(hi).context("Missing mixed contact section")?;
        let remaining = collision
            .gap
            .zip(travel(1.))
            .map(|(length, t)| length - t[0] - t[1]);
        Ok(Some(Event {
            scale: hi,
            travel: depths,
            radii: radii.map(|r| r * hi),
            collision,
            remaining,
        }))
    }
    pub(super) fn planar_compete(
        &self,
        i: usize,
        other: &Check,
        j: usize,
        k: usize,
    ) -> Result<Option<(f64, Value)>> {
        let contact = Contact::Planar {
            a: self.footprint(i),
            b: other.footprint(j),
            normal: self.frame.w.normal,
        };
        let radii = [self.radii[k], other.radii[k]];
        let hi = (self.limit.unwrap_or(f64::INFINITY) / radii[0])
            .min(other.limit.unwrap_or(f64::INFINITY) / radii[1]);
        let event = self.search(i, &contact, radii, hi, |s| {
            Some([
                self.pair.solve(s * radii[0])?.travels[i],
                other.pair.solve(s * radii[1])?.travels[j],
            ])
        })?;
        Ok(event.map(|e| (e.scale, e.info(other.index, self.indices[i], false))))
    }
    pub(super) fn mixed(
        &self,
        i: usize,
        linear: &Candidate,
        side: &Support,
        widths: P2,
    ) -> Result<[Option<Event>; 2]> {
        let Some(contact) = self.joint(i, side)? else {
            return Ok([None, None]);
        };
        let available = linear
            .strips
            .iter()
            .map(Support::width)
            .fold(f64::INFINITY, f64::min);
        let one = |k: usize| {
            self.search(
                i,
                &contact,
                [self.radii[k], widths[k] / linear.factor],
                (available / widths[k]).min(self.limit.unwrap_or(f64::INFINITY) / self.radii[k]),
                |s| {
                    self.pair
                        .solve(s * self.radii[k])
                        .map(|q| [q.travels[i], widths[k] * s])
                },
            )
        };
        Ok([one(0)?, one(1)?])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const Z: P3 = [0., 0., 1.];
    fn dome() -> Check {
        let pair = Pair::new(
            [
                Meridian {
                    normal: [0., 1., 0.],
                    tangent: [-1., 0., 0.],
                    curvature: 0.,
                },
                Meridian {
                    normal: [1., 0., 0.],
                    tangent: [0., -1., 0.],
                    curvature: 0.05,
                },
            ],
            20.,
        )
        .unwrap();
        Check {
            index: 1,
            frame: FrameOfArc {
                w: Window {
                    normal: Z,
                    start: [1., 0., 0.],
                    span: TAU,
                },
                o: [0.; 3],
                r: 20.,
            },
            radii: [0.5, 1.],
            angle: 90.,
            faces: [10, 11],
            indices: [Some(1), Some(2)],
            kinds: [5890, 5896],
            pair,
            trims: std::array::from_fn(|_| Trim::fixture()),
            limit: Some(3.),
        }
    }
    fn find(c: &Check, b: Foot, hi: f64) -> Result<Option<Event>> {
        let joint = Contact::Planar {
            a: c.footprint(0),
            b,
            normal: Z,
        };
        c.search(0, &joint, [1., 1.], hi, |r| {
            Some([c.pair.solve(r)?.travels[0], r])
        })
    }
    #[test]
    fn eccentric_bore_and_trimmed_arcs() -> Result<()> {
        let mut c = dome();
        let bore = Foot::Round([10., 0., 0.], 6., 1., None);
        let e = find(&c, bore, 3.)?.unwrap();
        assert!((e.scale - (1440f64.sqrt() - 36.)).abs() < 1e-7);
        assert!((e.collision.point[0] - 16. - e.scale).abs() < 1e-7);
        assert!(e.remaining.is_none());
        assert!(find(&c, bore, 1.)?.is_none());
        assert!(find(&c, Foot::Round([14., 0., 0.], 6., 1., None), 2.).is_err());
        c.frame.w.start = [0., 1., 0.];
        c.frame.w.span = PI;
        assert!(find(&c, bore, 3.)?.is_none());
        Ok(())
    }

    #[test]
    fn tapered_strip_against_rolling_arc() -> Result<()> {
        let mut c = dome();
        c.pair.sides[0].tangent = [1., 0., 0.];
        c.pair = Pair::new(
            [
                c.pair.sides[0],
                Meridian {
                    normal: [-1., 0., 0.],
                    tangent: [0., -1., 0.],
                    curvature: -0.05,
                },
            ],
            20.,
        )?;
        let mut p = Profile {
            normal: Z,
            key: 10,
            index: Some(1),
            holes: 0,
            edges: vec![],
        };
        let vertices = [[24., -4., 0.], [24., 4., 0.], [16., 6., 0.], [16., -6., 0.]];
        for j in 0..4 {
            p.edges.push(Boundary {
                key: j as i32 + 1,
                index: None,
                inner: false,
                shape: Shape::Line([vertices[j], vertices[(j + 1) % 4]]),
            });
        }
        let strip = p.sweep(1, [vertices[0], vertices[1]])?;
        let e = find(&c, Foot::Line(&strip), 3.)?.unwrap();
        assert!(((400. + 40. * e.scale).sqrt() + e.scale - 24.).abs() < 1e-6);
        assert!((e.collision.point[0] + e.scale - 24.).abs() < 1e-6);
        Ok(())
    }
    #[test]
    fn two_rolling_fronts_on_plane() -> Result<()> {
        let a = dome();
        let mut b = dome();
        b.frame.o = [10., 0., 0.];
        b.frame.r = 6.;
        b.index = 2;
        b.pair = Pair::new(
            [
                Meridian {
                    tangent: [1., 0., 0.],
                    ..b.pair.sides[0]
                },
                Meridian {
                    normal: [-1., 0., 0.],
                    tangent: [0., -1., 0.],
                    curvature: -0.05,
                },
            ],
            6.,
        )?;
        b.radii = [0.25, 0.75];
        for k in 0..2 {
            let (s, e) = a.compete(0, &b, 0, k)?.unwrap();
            let (t, _) = b.compete(0, &a, 0, k)?.unwrap();
            assert!((s - t).abs() < 1e-7);
            let x = (400. - 40. * s * a.radii[k]).sqrt();
            assert!((x - (400. + 40. * s * b.radii[k]).sqrt() + 4.).abs() < 1e-6);
            assert!((x - e["point_mm"][0].as_f64().unwrap()).abs() < 1e-6);
        }
        Ok(())
    }
}
