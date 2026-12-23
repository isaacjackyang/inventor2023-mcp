//! Oriented frames at the original arc-length stations. The tangent comes
//! from the full leg at the sampler's parameter, never a chord between holes.
use super::*;

fn delta(a: P2, b: P2) -> P2 {
    [b[0] - a[0], b[1] - a[1]]
}

fn arc_point([cx, cy]: P2, [x, y]: P2, radians: f64) -> P2 {
    let (s, c) = radians.sin_cos();
    // Match Piece::at's operation order when carrying a join to the next leg.
    [cx + x * c - y * s, cy + y * c + x * s]
}

fn edges([a, b, c, d]: Polygon) -> [P2; 3] {
    [delta(a, b), delta(b, c), delta(c, d)]
}

// For 0 < t < 1, set u = t/(1-t). A stationary point requires a
// common positive root of both components of e0 + 2 e1 u + e2 u².
// Isolate roots on the larger component, testing both coordinates at
// each candidate. This also catches reversals between sampled stations.
fn regular(poly: Polygon) -> Result<()> {
    let e = edges(poly);
    let scale = |i: usize| e.iter().map(|v| v[i].abs()).fold(0., f64::max);
    let i = usize::from(scale(1) > scale(0));
    let [c, b, a] = e.map(|v| v[i]);
    let discr = b * b - a * c;
    if discr < -16. * f64::EPSILON * scale(i).powi(2) {
        return Ok(());
    }
    let q = -b - discr.max(0.).sqrt().copysign(b);
    for (n, d) in [(q, a), (c, q)] {
        if n == 0. || d == 0. || n.signum() != d.signum() {
            continue;
        }
        let (s, t) = (d / (n + d), n / (n + d));
        let weights = [s * s, 2. * s * t, t * t];
        let speed: P2 = std::array::from_fn(|axis| (0..3).map(|k| weights[k] * e[k][axis]).sum());
        let bound: f64 = (0..3).map(|k| weights[k] * e[k][0].hypot(e[k][1])).sum();
        ensure!(
            speed[0].hypot(speed[1]) > bound * 1e-12,
            "Undefined tangent at an interior stationary point of a cubic"
        );
    }
    Ok(())
}

impl Geometry {
    fn tangent(self, t: f64) -> Result<P2> {
        let [x, y] = match self {
            Self::Line(a, b) => delta(a, b),
            Self::Arc { r, radians, .. } => {
                let [u, v] = arc_point([0.; 2], r, radians * t);
                [-v * radians.signum(), u * radians.signum()]
            }
            Self::Cubic(curve) => {
                let [u, v, w] = edges(curve.poles);
                // Repeated endpoint controls can have a unique one-sided
                // tangent even though the first derivative there is zero.
                if t == 0. || t == 1. {
                    let ordered = if t == 0. { [u, v, w] } else { [w, v, u] };
                    ordered
                        .into_iter()
                        .find(|e| *e != [0.; 2])
                        .unwrap_or_default()
                } else if curve.rational() {
                    curve.direction(t)
                } else {
                    lerp(lerp(u, v, t), lerp(v, w, t), t)
                }
            }
        };
        let length = x.hypot(y);
        ensure!(length.is_finite() && length > 0., "Undefined path tangent");
        Ok([x / length, y / length])
    }

    // Compare lengths, not just positions. A looping cubic may pass close
    // to a join again at a different station.
    fn at_ends(self, t: f64) -> [bool; 2] {
        let length = match self {
            Self::Line(a, b) => distance(a, b),
            Self::Arc { r, radians, .. } => r[0].hypot(r[1]) * radians.abs(),
            Self::Cubic(curve) => return curve.split(t).map(|p| p.bounds()[1] <= EPS),
        };
        [t * length <= EPS, (1. - t) * length <= EPS]
    }
}

fn geometry(route: &Route) -> Result<Vec<Geometry>> {
    let mut start = route.start_mm;
    let mut legs = Vec::with_capacity(route.segments.len());
    for leg in &route.segments {
        let (g, end) = match *leg {
            Leg::Line { end_mm } => (Geometry::Line(start, end_mm), end_mm),
            Leg::Arc {
                center_mm: center,
                sweep_deg,
            } => {
                let radians = sweep_deg.to_radians();
                let r = delta(center, start);
                (
                    Geometry::Arc { center, r, radians },
                    arc_point(center, r, radians),
                )
            }
            Leg::Cubic { .. } | Leg::RationalCubic { .. } => {
                let curve = Cubic::from_leg(start, leg)?;
                if curve.rational() {
                    curve.regular()?;
                } else {
                    regular(curve.poles)?;
                }
                (Geometry::Cubic(curve), curve.poles[3])
            }
        };
        legs.push(g);
        start = end;
    }
    Ok(legs)
}

impl Route {
    pub(in crate::modeling::volumes::machining) fn frames(
        &self,
        sample: &Sample,
        origin: P3,
        x: P3,
        y: P3,
    ) -> Result<Value> {
        ensure!(
            (dot(x, x) - 1.).abs() <= 1e-8
                && (dot(y, y) - 1.).abs() <= 1e-8
                && dot(x, y).abs() <= 1e-8,
            "Path frame axes must be orthonormal"
        );
        let normal = unit(cross(x, y))?;
        let legs = geometry(self)?;
        let mut frames = Vec::with_capacity(sample.points_mm.len());
        let first = legs[0].tangent(0.)?;
        for (i, &p) in sample.points_mm.iter().enumerate() {
            let station = i + 1;
            let j = sample.segments[i] - 1;
            let t = sample.parameters[i];
            if let Geometry::Cubic(curve) = legs[j]
                && curve.rational()
            {
                // Near a heavily weighted endpoint a leaf parameter can
                // lose precision when converted back to the full span.
                ensure!(
                    distance(curve.split(t)[0].poles[3], p) <= EPS,
                    "Insufficient parameter precision at rational cubic station {station}"
                );
            }
            let [start, end] = legs[j].at_ends(t);
            for join in [start.then_some(j), end.then_some(j + 1)]
                .into_iter()
                .flatten()
            {
                if join > 0 && join < legs.len() {
                    ensure!(
                        distance(legs[join - 1].tangent(1.)?, legs[join].tangent(0.)?) <= 1e-8,
                        "Ambiguous tangent at a non-smooth join at station {station}"
                    );
                }
            }
            let [u, v] = legs[j].tangent(t)?;
            let [a, b] = delta(sample.points_mm[0], p);
            let center = add(origin, add(mul(x, a), mul(y, b)));
            check::coord(center)?;
            let tangent = unit(add(mul(x, u), mul(y, v)))?;
            let side = unit(cross(normal, tangent))?;
            let rotation = (first[0] * v - first[1] * u).atan2(first[0] * u + first[1] * v);
            let row = |k: usize| [tangent[k], side[k], normal[k], center[k]];
            let matrix = [row(0), row(1), row(2), [0., 0., 0., 1.]];
            frames.push(json!({
                "station":station, "distance_mm":sample.stations_mm[i], "center_mm":center,
                "tangent":tangent, "side":side, "normal":normal,
                "angle_deg":v.atan2(u).to_degrees(), "rotation_deg":rotation.to_degrees(),
                "matrix":matrix
            }));
        }
        Ok(Value::Array(frames))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frames(path: &Route) -> Result<Value> {
        path.frames(&path.sample()?, [0.; 3], [1., 0., 0.], [0., 1., 0.])
    }

    fn close(actual: &Value, expected: f64) {
        assert!(
            (actual.as_f64().unwrap() - expected).abs() < 1e-8,
            "{actual} vs {expected}"
        );
    }

    #[test]
    fn offset_anchor_and_world_axes_are_pose_columns() {
        let path = Route {
            start_mm: [3., 5.],
            segments: vec![Leg::Line { end_mm: [3., 13.] }],
            locations: Locations::Equal { count: 2 },
        };
        let f = path
            .frames(
                &path.sample().unwrap(),
                [20., 10., 8.],
                [0., 1., 0.],
                [0., 0., 1.],
            )
            .unwrap();
        assert_eq!(f[0]["center_mm"], json!([20., 10., 8.]));
        assert_eq!(f[1]["station"], 2);
        close(&f[1]["distance_mm"], 8.);
        close(&f[1]["angle_deg"], 90.);
        close(&f[1]["rotation_deg"], 0.);
        assert_eq!(
            f[1]["matrix"],
            json!([
                [0., 0., 1., 20.],
                [0., -1., 0., 10.],
                [1., 0., 0., 16.],
                [0., 0., 0., 1.]
            ])
        );
    }

    #[test]
    fn signed_arc_rotation_is_relative_to_the_seed_tangent() {
        for sweep_deg in [-90., 90.] {
            let path = Route {
                start_mm: [10., 0.],
                segments: vec![Leg::Arc {
                    center_mm: [0., 0.],
                    sweep_deg,
                }],
                locations: Locations::Equal { count: 3 },
            };
            let f = frames(&path).unwrap();
            close(&f[0]["angle_deg"], sweep_deg);
            close(&f[1]["rotation_deg"], sweep_deg / 2.);
            close(&f[2]["rotation_deg"], sweep_deg);
            close(&f[2]["tangent"][0], -1.);
            close(&f[2]["side"][1], -1.);
        }
    }

    #[test]
    fn use_the_sampled_parameter_for_a_parabolic_cubic() {
        // P(t) = (3t, 3t²), so the slope is 2t.
        let path = Route {
            start_mm: [0., 0.],
            segments: vec![Leg::Cubic {
                control1_mm: [1., 0.],
                control2_mm: [2., 1.],
                end_mm: [3., 3.],
            }],
            locations: Locations::Equal { count: 3 },
        };
        let sample = path.sample().unwrap();
        let t = sample.parameters[1];
        assert!(t > 0.55);
        let f = path
            .frames(&sample, [0.; 3], [1., 0., 0.], [0., 1., 0.])
            .unwrap();
        close(&f[1]["angle_deg"], (2. * t).atan().to_degrees());
    }

    #[test]
    fn endpoint_limits_are_valid_but_interior_reversals_are_not() {
        let mut path = Route {
            start_mm: [0., 0.],
            segments: vec![
                Leg::Cubic {
                    control1_mm: [0., 0.],
                    control2_mm: [0., 0.],
                    end_mm: [8., 0.],
                },
                Leg::Cubic {
                    control1_mm: [16., 0.],
                    control2_mm: [16., 0.],
                    end_mm: [16., 0.],
                },
            ],
            locations: Locations::Equal { count: 3 },
        };
        let f = frames(&path).unwrap();
        for i in 0..3 {
            close(&f[i]["tangent"][0], 1.);
        }
        // x'(t) changes sign at 1/2. Endpoints are distinct.
        path.segments = vec![Leg::Cubic {
            control1_mm: [6., 0.],
            control2_mm: [4., 0.],
            end_mm: [2., 0.],
        }];
        path.locations = Locations::Equal { count: 2 };
        assert!(
            frames(&path)
                .unwrap_err()
                .to_string()
                .contains("stationary")
        );
    }

    #[test]
    fn require_a_unique_direction_at_sampled_joins_only() {
        let mut path = Route {
            start_mm: [0., 0.],
            segments: vec![
                Leg::Line { end_mm: [5., 0.] },
                Leg::Line { end_mm: [5., 5.] },
            ],
            locations: Locations::Equal { count: 3 },
        };
        assert!(frames(&path).unwrap_err().to_string().contains("station 2"));
        path.locations = Locations::Equal { count: 2 };
        close(&frames(&path).unwrap()[1]["angle_deg"], 90.);
        path.segments[1] = Leg::Arc {
            center_mm: [5., 5.],
            sweep_deg: 90.,
        };
        path.locations = Locations::Stations {
            stations_mm: vec![5.],
        };
        close(&frames(&path).unwrap()[1]["angle_deg"], 0.);
    }
}
