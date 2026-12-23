//! Arc-length stations for a planar sketch-driven feature pattern.
//! Arc lengths are analytic. For Beziers the chord/control polygon
//! bracket is split with a shared error budget across the entire path.
use super::*;
mod frames;
mod rational;
use rational::Cubic;
const EPS: f64 = 1e-6;
const MAX_LEAVES: usize = 131072;
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Route {
    pub start_mm: P2,
    pub segments: Vec<Leg>,
    pub locations: Locations,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Leg {
    Line {
        end_mm: P2,
    },
    /// Signed sweep, counterclockwise positive as viewed from local +Z.
    Arc {
        center_mm: P2,
        sweep_deg: f64,
    },
    Cubic {
        control1_mm: P2,
        control2_mm: P2,
        end_mm: P2,
    },
    /// Cartesian Bézier controls. Positive weights in traversal order:
    /// implicit start, control1, control2 and end (each 1e-9 through 1e9).
    RationalCubic {
        control1_mm: P2,
        control2_mm: P2,
        end_mm: P2,
        weights: [f64; 4],
    },
}
#[derive(Clone, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Locations {
    /// Additional distances from the anchor, excluding zero.
    Stations { stations_mm: Vec<f64> },
    /// Include the seed and the path endpoint.
    Equal { count: usize },
    /// Count includes the seed. Unused tail length is allowed.
    Pitch { count: usize, spacing_mm: f64 },
}
#[derive(Serialize, Debug)]
pub(super) struct Sample {
    pub length_mm: f64,
    pub length_bounds_mm: [f64; 2],
    pub stations_mm: Vec<f64>,
    pub points_mm: Vec<P2>,
    pub segments: Vec<usize>,
    pub parameters: Vec<f64>,
}
fn distance(a: P2, b: P2) -> f64 {
    (b[0] - a[0]).hypot(b[1] - a[1])
}
fn lerp(a: P2, b: P2, t: f64) -> P2 {
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t)
}
type Polygon = [P2; 4];
#[derive(Clone, Copy)]
enum Geometry {
    Line(P2, P2),
    Arc { center: P2, r: P2, radians: f64 },
    Cubic(Cubic),
}
struct Piece {
    leg: usize,
    span: [f64; 2],
    len: [f64; 2],
    geometry: Geometry,
}
impl Piece {
    fn length(&self) -> f64 {
        (self.len[0] + self.len[1]) / 2.
    }
    fn at(&self, s: f64) -> Result<(P2, f64)> {
        let mut t = (s / self.length()).clamp(0., 1.);
        let p = match self.geometry {
            Geometry::Line(a, b) => lerp(a, b, t),
            Geometry::Arc { center, r, radians } => {
                let (sin, cos) = (radians * t).sin_cos();
                [
                    center[0] + r[0] * cos - r[1] * sin,
                    center[1] + r[1] * cos + r[0] * sin,
                ]
            }
            Geometry::Cubic(curve) => {
                // A collinear cubic can have arbitrarily nonuniform speed.
                // Bisect length even on a geometrically straight leaf.
                if t > 0. && t < 1. {
                    let (mut a, mut b) = (0., 1.);
                    for _ in 0..54 {
                        t = (a + b) * 0.5;
                        let [lo, hi] = curve.split(t)[0].bounds();
                        if (lo + hi) / 2. < s { a = t } else { b = t }
                    }
                }
                let prefix = curve.split(t)[0];
                let [lo, hi] = prefix.bounds();
                ensure!(
                    s >= lo - EPS && s <= hi + EPS,
                    "Insufficient precision to locate cubic station"
                );
                prefix.poles[3]
            }
        };
        Ok((p, self.span[0] + t * (self.span[1] - self.span[0])))
    }
}
fn refine(
    parts: &mut Vec<Piece>,
    leg: usize,
    span: [f64; 2],
    p: Cubic,
    budget: f64,
    depth: u8,
) -> Result<()> {
    let len = p.bounds();
    ensure!(
        parts.len() < MAX_LEAVES && depth <= 30,
        "Curve subdivision budget exceeded"
    );
    if len[1] - len[0] <= budget {
        if len[1] > 0. {
            parts.push(Piece {
                leg,
                span,
                len,
                geometry: Geometry::Cubic(p),
            })
        }
    } else {
        let [a, b] = p.split(0.5);
        let mid = (span[0] + span[1]) * 0.5;
        refine(parts, leg, [span[0], mid], a, budget / 2., depth + 1)?;
        refine(parts, leg, [mid, span[1]], b, budget / 2., depth + 1)?;
    }
    Ok(())
}
impl Locations {
    pub(super) fn distances(&self, length_mm: f64) -> Result<Vec<f64>> {
        let mut stations_mm = vec![0.];
        match self {
            Locations::Stations {
                stations_mm: values,
            } => {
                ensure!(
                    (1..=63).contains(&values.len()),
                    "Use 1-63 additional stations"
                );
                stations_mm.extend(values);
            }
            Locations::Equal { count } | Locations::Pitch { count, .. } => {
                ensure!((2..=64).contains(count), "Use 2-64 stations including seed");
                let step = if let Locations::Pitch { spacing_mm, .. } = *self {
                    positive(spacing_mm)?;
                    spacing_mm
                } else {
                    length_mm / (*count - 1) as f64
                };
                stations_mm.extend((1..*count).map(|i| step * i as f64));
            }
        }
        let mut last = -1.;
        for s in &mut stations_mm {
            ensure!(*s <= length_mm + EPS, "Station exceeds path length");
            *s = s.min(length_mm);
            ensure!(
                *s > last + EPS,
                "Use strictly increasing positive stations after the anchor"
            );
            last = *s;
        }
        Ok(stations_mm)
    }
}
impl Route {
    pub(super) fn sample(&self) -> Result<Sample> {
        check::coord(self.start_mm)?;
        ensure!(
            (1..=128).contains(&self.segments.len()),
            "Use 1-128 path segments"
        );
        let mut parts = Vec::new();
        let mut a = self.start_mm;
        let cubics = self
            .segments
            .iter()
            .filter(|s| matches!(s, Leg::Cubic { .. } | Leg::RationalCubic { .. }))
            .count();
        for (i, seg) in self.segments.iter().enumerate() {
            let leg = i + 1;
            let span = [0., 1.];
            match *seg {
                Leg::Line { end_mm: b } => {
                    check::coord(b)?;
                    let h = distance(a, b);
                    ensure!(h > EPS, "Degenerate line");
                    parts.push(Piece {
                        leg,
                        span,
                        len: [h, h],
                        geometry: Geometry::Line(a, b),
                    });
                    a = b;
                }
                Leg::Arc {
                    center_mm: center,
                    sweep_deg,
                } => {
                    check::coord(center)?;
                    let radius = distance(a, center);
                    let radians = sweep_deg.to_radians();
                    let h = radius * radians.abs();
                    ensure!(
                        radius > EPS && h > EPS && sweep_deg.abs() <= 360.,
                        "Invalid arc radius or sweep"
                    );
                    let r = [a[0] - center[0], a[1] - center[1]];
                    let part = Piece {
                        leg,
                        span,
                        len: [h, h],
                        geometry: Geometry::Arc { center, r, radians },
                    };
                    a = part.at(h)?.0;
                    check::coord(a)?;
                    parts.push(part);
                }
                Leg::Cubic { .. } | Leg::RationalCubic { .. } => {
                    let curve = Cubic::from_leg(a, seg)?;
                    refine(&mut parts, leg, span, curve, EPS / cubics as f64, 0)?;
                    a = curve.poles[3];
                }
            }
        }
        let mut sum = [Sum::default(), Sum::default()];
        for p in &parts {
            sum[0].add(p.len[0]);
            sum[1].add(p.len[1]);
        }
        let length_bounds_mm = sum.map(|v| v.value);
        let length_mm = length_bounds_mm.iter().sum::<f64>() * 0.5;
        ensure!(
            length_mm.is_finite()
                && length_mm > EPS
                && length_bounds_mm[1] - length_bounds_mm[0] <= EPS * 1.01,
            "Unresolved length"
        );
        let stations_mm = self.locations.distances(length_mm)?;
        let mut points_mm = vec![];
        let mut segments = vec![];
        let mut parameters = vec![];
        let mut start = Sum::default();
        let mut idx = 0;
        for s in &stations_mm {
            while idx + 1 < parts.len() && *s > start.value + parts[idx].length() {
                start.add(parts[idx].length());
                idx += 1;
            }
            let (p, t) = parts[idx].at(*s - start.value)?;
            check::coord(p)?;
            ensure!(
                points_mm.iter().all(|&q| distance(q, p) > 1e-4),
                "Coincident path stations"
            );
            points_mm.push(p);
            segments.push(parts[idx].leg);
            parameters.push(t);
        }
        Ok(Sample {
            length_mm,
            length_bounds_mm,
            stations_mm,
            points_mm,
            segments,
            parameters,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn signed_turns_after_a_line() {
        let path = Route {
            start_mm: [0., 0.],
            segments: vec![
                Leg::Line { end_mm: [5., 0.] },
                Leg::Arc {
                    center_mm: [5., 5.],
                    sweep_deg: 90.,
                },
                Leg::Arc {
                    center_mm: [15., 5.],
                    sweep_deg: -90.,
                },
            ],
            locations: Locations::Stations {
                stations_mm: vec![
                    5.,
                    5. + 2.5 * std::f64::consts::PI,
                    5. + 5. * std::f64::consts::PI,
                ],
            },
        };
        let r = path.sample().unwrap();
        assert_eq!(r.segments, [1, 1, 2, 3]);
        for (a, b) in r
            .points_mm
            .into_iter()
            .zip([[0., 0.], [5., 0.], [10., 5.], [15., 10.]])
        {
            assert!(distance(a, b) < 1e-8);
        }
    }
    #[test]
    fn stations_follow_arc_length_even_when_speed_is_nonuniform() {
        let mut path = Route {
            start_mm: [0., 0.],
            segments: vec![Leg::Cubic {
                control1_mm: [0., 0.],
                control2_mm: [0., 0.],
                end_mm: [64., 0.],
            }],
            locations: Locations::Pitch {
                count: 4,
                spacing_mm: 8.,
            },
        };
        let r = path.sample().unwrap();
        assert!((r.parameters[1] - 0.5).abs() < 1e-10);
        assert!(distance(r.points_mm[3], [24., 0.]) < EPS);
        path.segments = vec![
            Leg::Cubic {
                control1_mm: [0., 10.],
                control2_mm: [10., 10.],
                end_mm: [10., 0.],
            },
            Leg::Cubic {
                control1_mm: [10., -10.],
                control2_mm: [20., -10.],
                end_mm: [20., 0.],
            },
        ];
        path.locations = Locations::Equal { count: 5 };
        let r = path.sample().unwrap();
        assert!(r.length_bounds_mm[0] <= 40. && r.length_bounds_mm[1] >= 40.);
        assert!(r.length_bounds_mm[1] - r.length_bounds_mm[0] < EPS);
        assert!(distance(r.points_mm[3], [15., -7.5]) < EPS);
    }
    #[test]
    fn reject_duplicate_positions_and_invalid_extent() {
        let mut path = Route {
            start_mm: [10., 0.],
            segments: vec![Leg::Arc {
                center_mm: [0., 0.],
                sweep_deg: 360.,
            }],
            locations: Locations::Equal { count: 12 },
        };
        assert!(path.sample().is_err());
        for loc in [
            Locations::Pitch {
                count: 2,
                spacing_mm: 63.,
            },
            Locations::Pitch {
                count: 2,
                spacing_mm: f64::NAN,
            },
            Locations::Equal { count: 65 },
            Locations::Stations {
                stations_mm: vec![5., 5.],
            },
        ] {
            path.locations = loc;
            assert!(path.sample().is_err());
        }
    }
}
