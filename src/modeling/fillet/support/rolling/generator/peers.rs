use super::*;
use mixed::{Collision, Event};
use rim::partial::contact::Foot;
use std::collections::BTreeSet;

#[derive(Clone, Copy)]
enum Peer<'a> {
    Line(&'a Generator),
    Circle(&'a Check, usize),
    Simple(&'a Support, P2),
}
impl Chart {
    fn window(self) -> Window {
        Window {
            start: self.radial,
            normal: cross(self.radial, self.wall),
            span: TAU,
        }
    }
    fn along(self, b: Self, [u, v]: P2) -> Option<Collision> {
        let f = self.frame;
        let x = f.point(b.frame.a)[0];
        let y = f.point(b.frame.world([b.frame.len, 0.]))[0];
        let (lo, hi) = (x.min(y).max(0.), x.max(y).min(f.len));
        if hi <= lo + EPS || dot(self.window().normal, b.window().normal) > 0. {
            return None;
        }
        let gap = self.section.radius.abs() * self.window().angle(b.radial);
        (u + v >= gap).then(|| Collision {
            parallel: true,
            gap: Some(gap),
            point: self.world(lo.midpoint(hi), u, 1),
        })
    }
    // The rim sweeps axially over a constant angular interval. On a
    // developed cylinder this is a rectangle crossing the generator strip.
    fn across(self, o: P3, dir: P3, w: Option<Window>, [u, v]: P2) -> Option<Collision> {
        let f = self.frame;
        let x = f.point(o)[0];
        let y = x + dot(f.u, dir) * v;
        let lo = x.min(y).max(0.);
        let hi = x.max(y).min(f.len);
        if lo > hi + EPS {
            return None;
        }
        let t = match w {
            Some(w) if !w.contains(self.radial) => {
                let start = if dot(w.normal, self.window().normal) > 0. {
                    w.start
                } else {
                    w.ray(w.span)
                };
                self.window().angle(start) * self.section.radius.abs()
            }
            _ => 0.,
        };
        (u + EPS >= t).then(|| Collision {
            parallel: false,
            gap: None,
            point: self.world(lo.midpoint(hi), t, 1),
        })
    }
}
impl Generator {
    fn encounter(
        &self,
        i: usize,
        peer: Peer<'_>,
        k: usize,
        other_radius: f64,
        bound: f64,
    ) -> Result<Option<Event>> {
        let c = self.chart;
        let r = self.radii[k];
        let hi = (self.limit.unwrap_or(f64::INFINITY) / r).min(bound / other_radius);
        let travel = |s: f64| -> Option<P2> {
            let b = match peer {
                Peer::Line(b) => b.chart.depths(s * other_radius)?[i],
                Peer::Circle(b, j) => b.pair.solve(s * other_radius)?.travels[j],
                Peer::Simple(_, rates) => rates[k] * s,
            };
            Some([c.depths(s * r)?[i], b])
        };
        if i == 0 {
            let other = match peer {
                Peer::Line(b) => Foot::Rect(b.chart.frame),
                Peer::Circle(b, j) => b.footprint(j),
                Peer::Simple(side, _) => Foot::from_support(side),
            };
            Check::search_contact([r, other_radius], hi, travel, |depths| {
                Foot::Rect(c.frame)
                    .overlap(other, depths, c.n)
                    .map(|(point, parallel)| Collision {
                        point,
                        parallel,
                        gap: None,
                    })
            })
        } else {
            let collision = |d| match peer {
                Peer::Line(b) => c.along(b.chart, d),
                Peer::Circle(b, j) => c.across(
                    b.frame.o,
                    mul(b.frame.w.normal, b.pair.sides[j].tangent[1]),
                    Some(b.frame.w),
                    d,
                ),
                Peer::Simple(Support::Round(rim), _) => {
                    let (o, _, z, _, dz) = rim.section_axis();
                    c.across(o, mul(z, dz), rim.window(), d)
                }
                _ => None,
            };
            ensure!(
                !matches!(peer, Peer::Simple(Support::Straight(_), _)),
                "Expected cylindrical support"
            );
            Check::search_contact([r, other_radius], hi, travel, collision)
        }
    }
}
impl Group {
    pub(in crate::modeling::fillet::support::rolling) fn generator_reports(
        &self,
        linear: &BTreeMap<i32, Candidate>,
        widths: Option<&BTreeMap<i32, P2>>,
        mixed: &mut Mixed,
        unchecked: &mut BTreeSet<[i32; 2]>,
        blocked: &mut usize,
        rows: &mut Vec<Value>,
    ) {
        for a in &self.generators {
            mixed.resolved.insert(a.index);
            for (i, &face) in a.faces.iter().enumerate() {
                let mut compare = |index: i32, peer: Peer<'_>, radii: P2, bound: f64| {
                    if a.limit == Some(0.) || bound == 0. {
                        *blocked += 1;
                        return;
                    }
                    for (k, &r) in radii.iter().enumerate() {
                        let event = match a.encounter(i, peer, k, r, bound) {
                            Ok(Some(e)) => e,
                            Ok(None) => continue,
                            Err(_) => {
                                unchecked.insert([a.index.min(index), a.index.max(index)]);
                                continue;
                            }
                        };
                        for (own, other, rev) in [(a.index, index, false), (index, a.index, true)] {
                            let limit =
                                if rev && widths.is_none() && matches!(peer, Peer::Simple(..)) {
                                    event.scale * r
                                } else {
                                    event.scale
                                };
                            let id = (own, face, k);
                            if mixed.events.get(&id).is_none_or(|v| limit < v.limit) {
                                mixed.events.insert(
                                    id,
                                    Reverse {
                                        limit,
                                        detail: event.info(other, a.indices[i], rev),
                                        remaining: event.remaining,
                                    },
                                );
                            }
                        }
                    }
                };
                for b in &self.generators {
                    if a.index < b.index && b.faces[i] == face {
                        compare(
                            b.index,
                            Peer::Line(b),
                            b.radii,
                            b.limit.unwrap_or(f64::INFINITY),
                        )
                    }
                }
                for b in &self.checks {
                    if let Some(j) = b.faces.iter().position(|&f| f == face) {
                        compare(
                            b.index,
                            Peer::Circle(b, j),
                            b.radii,
                            b.limit.unwrap_or(f64::INFINITY),
                        )
                    }
                }
                for (key, b) in linear {
                    if let Some(side) = b.strips.iter().find(|s| s.face_id() == face) {
                        let rates = widths.map_or([a.radii[0] * b.factor; 2], |w| w[key]);
                        let bound = b
                            .strips
                            .iter()
                            .map(Support::width)
                            .fold(f64::INFINITY, f64::min)
                            / b.factor;
                        compare(
                            b.index,
                            Peer::Simple(side, rates),
                            rates.map(|v| v / b.factor),
                            bound,
                        )
                    }
                }
            }
        }
        for a in &self.generators {
            let mut row = a.row.clone();
            let mut limits = a.radii.map(|r| a.limit.unwrap_or(f64::INFINITY) / r);
            for (k, field) in ["min_control_peer_contact", "first_peer_contact"]
                .into_iter()
                .enumerate()
            {
                row[field] = Value::Null;
                for face in a.faces {
                    if let Some(e) = mixed.events.get(&(a.index, face, k))
                        && e.limit <= limits[k]
                    {
                        limits[k] = e.limit;
                        row[field] = e.detail.clone();
                    }
                }
            }
            row["local_limit_mm"] = json!(a.radii[1] * limits[1]);
            row["control_scale_limits"] = json!([limits[1], limits[0]]);
            row["reaches_boundary"] = json!(
                limits[1] <= 1. + EPS
                    || row["generator_support"]["cases"]
                        .as_array()
                        .is_some_and(|v| v.iter().any(|c| c["status"] != "inside_trims"))
            );
            rows.push(row)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn corner(x: P3, y: P3) -> Generator {
        let n = mul(y, -1.);
        let chart = Chart {
            frame: Frame {
                a: mul(x, 20.),
                u: [0., 0., 1.],
                v: mul(x, -1.),
                len: 30.,
            },
            n,
            radial: x,
            wall: y,
            sign: -1.,
            section: Section::new(n, x, 20.).unwrap(),
        };
        Generator {
            index: 1,
            faces: [1, 2],
            indices: [Some(1), Some(2)],
            chart,
            radii: [2., 9.],
            limit: chart.limit([20., 10. * PI]),
            row: json!({"edge":1}),
        }
    }
    #[test]
    fn quarter_cylinder_peer_precedes_fold() {
        let (x, y) = ([1., 0., 0.], [0., 1., 0.]);
        let a = corner(x, y);
        let mut b = corner(y, x);
        b.index = 2;
        b.faces[0] = 3;
        b.row["edge"] = json!(2);
        assert!((a.limit.unwrap() - 10.).abs() < 1e-8);
        let mut g = Group::default();
        g.generators.extend([a, b]);
        let report = g.reports(&BTreeMap::new(), Some(&BTreeMap::new()));
        assert!(report.unchecked.is_empty());
        for row in report.rows {
            let expected = 20. / (1. + 2f64.sqrt());
            assert_eq!(row["reaches_boundary"], true);
            assert!((row["local_limit_mm"].as_f64().unwrap() - expected).abs() < 1e-8);
            assert!(
                (row["control_scale_limits"][1].as_f64().unwrap() - expected / 2.).abs() < 1e-8
            );
            assert!(
                (row["first_peer_contact"]["travel_mm"][0].as_f64().unwrap() - 5. * PI).abs()
                    < 1e-8
            )
        }
    }
    #[test]
    fn transverse_and_disjoint_windows() {
        let (x, y) = ([1., 0., 0.], [0., 1., 0.]);
        let a = corner(x, y).chart;
        let mut b = corner(y, x).chart;
        b.frame.a[2] = 33.;
        assert!(a.along(b, [19., 19.]).is_none());
        let w = Window {
            start: y,
            normal: a.frame.u,
            span: PI / 4.,
        };
        assert!(
            a.across([0., 0., -1.], a.frame.u, Some(w), [10., 2.])
                .is_none()
        );
        assert!(
            a.across([0., 0., -1.], a.frame.u, Some(w), [32., 2.])
                .is_some()
        );
    }
}
