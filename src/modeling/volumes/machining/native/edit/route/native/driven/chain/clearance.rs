//! Prove centerline separation before touching a constrained IAM sketch.
//! The actual solid sweep and participant checks remain Inventor's job.
use super::*;

fn delta(a: P2, b: P2) -> P2 {
    [b[0] - a[0], b[1] - a[1]]
}

fn length([x, y]: P2) -> f64 {
    x.hypot(y)
}

#[derive(Clone, Copy)]
struct Chord {
    ends: [P2; 2],
    angle: f64,
}

impl Chord {
    fn vector(self) -> P2 {
        delta(self.ends[0], self.ends[1])
    }

    // A minor circular arc lies inside the chord's closed sagitta tube.
    // The signed sagitta also locates its exact half-arc point. Splitting
    // halves the angle and reduces the sagitta to under 30% for minor arcs.
    fn bulge(self) -> f64 {
        (0.25 * self.angle).tan() * 0.5
    }

    fn sag(self) -> f64 {
        self.bulge().abs() * length(self.vector())
    }

    fn halves(self) -> [Self; 2] {
        let [a, b] = self.ends;
        let [x, y] = self.vector();
        let k = self.bulge();
        let mid = [a[0] + 0.5 * x + y * k, a[1] + 0.5 * y - x * k];
        [[a, mid], [mid, b]].map(|ends| Self {
            ends,
            angle: self.angle * 0.5,
        })
    }

    fn on_axis(self, other: Self, axis: P2, gap: f64) -> bool {
        let norm = length(axis);
        if norm == 0. {
            return false;
        }
        let project = |p| {
            let [x, y] = delta(self.ends[0], p);
            axis[0] * x + axis[1] * y
        };
        let extent = project(self.ends[1]);
        let [a, b] = other.ends.map(project);
        a.min(b) - extent.max(0.) > gap * norm || extent.min(0.) - a.max(b) > gap * norm
    }

    fn clear(self, other: Self, margin: f64, budget: &mut usize, depth: u8) -> bool {
        let (a, b) = (self.sag(), other.sag());
        let gap = a + b + margin;
        // For two finite segments their closest pair is either an endpoint
        // pair or an endpoint and a perpendicular projection. A single
        // separating projection certifies the *entire* two tubes.
        for [x, y] in [self.vector(), other.vector()] {
            if self.on_axis(other, [-y, x], gap) {
                return true;
            }
        }
        for p in self.ends {
            for q in other.ends {
                if self.on_axis(other, delta(p, q), gap) {
                    return true;
                }
            }
        }
        if a.max(b) <= EPS * 0.001 || depth == 0 || *budget == 0 {
            return false;
        }
        *budget -= 1;
        let (larger, smaller) = if a >= b { (self, other) } else { (other, self) };
        larger
            .halves()
            .into_iter()
            .all(|part| part.clear(smaller, margin, budget, depth - 1))
    }
}

#[derive(Clone, Copy)]
pub(super) struct Span {
    bounds: [P2; 2],
    chord: Chord,
    padding: f64,
}

impl Span {
    pub(super) fn new(ends: [P2; 2], center: Option<P2>) -> Result<Self> {
        let scale = ends
            .into_iter()
            .chain(center)
            .flatten()
            .map(f64::abs)
            .fold(1., f64::max);
        let mut padding = 256. * f64::EPSILON * scale;
        let angle = if let Some(c) = center {
            let [u, v] = ends.map(|p| delta(c, p));
            let mismatch = (length(u) - length(v)).abs();
            let cross = u[0] * v[1] - u[1] * v[0];
            let dot = u[0] * v[0] + u[1] * v[1];
            let angle = cross.atan2(dot);
            // All driven bends have already been checked to be minor and
            // both ends lie on the same reviewed circle. Reject when even
            // the orientation could change through rounding in this frame.
            ensure!(
                mismatch < EPS && cross.abs() > padding * (length(u) + length(v)),
                "Uncertain sweep arc in sketch space"
            );
            padding += 2. * mismatch;
            angle
        } else {
            0.
        };
        Ok(Self {
            bounds: turn::bounds(ends, center),
            chord: Chord { ends, angle },
            padding,
        })
    }

    pub(super) fn separated(&self, other: Self, budget: &mut usize) -> bool {
        let margin = EPS + self.padding + other.padding;
        let [lo, hi] = self.bounds;
        let [a, b] = other.bounds;
        (0..2).any(|k| hi[k] + margin < a[k] || b[k] + margin < lo[k])
            || self.chord.clear(other.chord, margin, budget, 64)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Independent XY construction. Heading is clockwise from the Y axis.
    fn pair([entry, first, second, tail]: [f64; 4]) -> Result<Vec<Leg>> {
        let mut rows = Vec::new();
        let mut a = [0., 0., 0.];
        let mut angle = 0_f64;
        for (i, length) in [entry, 6., tail].into_iter().enumerate() {
            let (s, c) = angle.sin_cos();
            let b = [a[0] + length * s, a[1] + length * c, 0.];
            rows.push(
                json!({"source":{"sketch":"Channel","curve":"line","index":i+1},
                "from_mm":a,"to_mm":b,"length_mm":length}),
            );
            if i == 2 {
                break;
            }
            let sweep = [first, second][i].to_radians();
            let r = 2. * sweep.signum();
            let point = |fraction: f64| {
                let (sn, cs) = (angle + sweep * fraction).sin_cos();
                [b[0] + r * (c - cs), b[1] + r * (sn - s), 0.]
            };
            a = point(1.);
            rows.push(
                json!({"source":{"sketch":"Channel","curve":"arc","index":i+1},
                "from_mm":b,"to_mm":a,"arc_mid_mm":point(0.5),"length_mm":r*sweep}),
            );
            angle += sweep;
        }
        Ok(serde_json::from_value(Value::Array(rows))?)
    }

    #[test]
    fn two_non_right_turns_carry_the_middle_segment_and_return_to_the_source() -> Result<()> {
        for sign in [1., -1.] {
            let start = [6., 60., 105. * sign, 6.];
            let goal = if sign > 0. {
                [8., 55., 150., 8.]
            } else {
                [7., 120., -140., 9.]
            };
            let mut legs = pair(start)?;
            for dims in [goal, start] {
                let [entry, first, second, tail] = dims;
                let sizes: Vec<SegmentSize> = serde_json::from_value(json!([
                    {"segment":4,"angle_deg":second.abs()},
                    {"segment":1,"length_mm":entry},
                    {"segment":5,"length_mm":tail},
                    {"segment":2,"angle_deg":first},
                ]))?;
                route::preview(&mut legs, &sizes)?;
                assert!(curves::matches(&legs, &pair(dims)?));
                let xy = |p: P3| [p[0], p[1]];
                let mut points = vec![xy(legs[0].from_mm)];
                points.extend(legs.iter().map(|l| xy(l.to_mm)));
                let centers = BTreeMap::from([
                    (1, xy(Arc::read(&legs[1])?.center)),
                    (3, xy(Arc::read(&legs[3])?.center)),
                ]);
                simple(&points, &centers)?;
                if dims == goal {
                    // The original axis-aligned box check refused both of these plans.
                    let [lo, hi] = turn::bounds([points[2], points[3]], None);
                    let [a, b] = turn::bounds([points[4], points[5]], None);
                    assert!((0..2).all(|i| lo[i].max(a[i]) < hi[i].min(b[i])));
                }
            }
        }
        Ok(())
    }

    fn line(a: P2, b: P2) -> Span {
        Span::new([a, b], None).unwrap()
    }

    fn arc(offset: P2, radius: f64, start: f64, end: f64) -> Span {
        let points = [start, end].map(|deg| {
            let (s, c) = deg.to_radians().sin_cos();
            [offset[0] + c * radius, offset[1] + s * radius]
        });
        Span::new(points, Some(offset)).unwrap()
    }

    #[test]
    fn chord_tube_separates_curves_with_intersecting_chords_but_not_touches() {
        for (a, b) in [(-70., 70.), (70., -70.)] {
            let bend = arc([0., 0.], 4., a, b);
            let mut budget = 128;
            assert!(bend.separated(line([0., 0.], [3.9, 0.]), &mut budget));
            assert!(budget < 128);
            assert!(!bend.separated(line([0., 0.], [3.9, 0.]), &mut 0));
            for x in [4., 4. + EPS * 0.5, 4. - EPS * 0.5, 3.8] {
                assert!(!bend.separated(line([x, -1.5], [x, 1.5]), &mut 128));
            }
            assert!(bend.separated(arc([0., 0.], 3.5, 40., -110.), &mut 512));
            assert!(!bend.separated(arc([0., 0.], 4., 40., -110.), &mut 512));
            assert!(!bend.separated(arc([8., 0.], 4., 105., 245.), &mut 512));
            assert!(!bend.separated(arc([7., 0.], 4., 105., 245.), &mut 512));
        }
    }

    #[test]
    fn arbitrary_intersections_are_never_accepted_at_subdivision_boundaries_or_between_them() {
        for scale in [0.01, 1., 1000.] {
            for degrees in [17., 48.5, 89., 110., 179.99] {
                let center = [8., 4.];
                let bend = arc(center, scale, -36., degrees - 36.);
                for i in 0..=37 {
                    let t = (-36. + degrees * f64::from(i) / 37.).to_radians();
                    let (s, c) = t.sin_cos();
                    let p = [8. + scale * c, 4. + scale * s];
                    let q = |k: f64| [p[0] - k * s, p[1] + k * c];
                    assert!(!bend.separated(line(q(-scale), q(scale)), &mut 256));
                    assert!(!bend.separated(line(center, p), &mut 256));
                }
            }
        }
    }

    #[test]
    fn reject_uncertain_arcs_or_straight_lines_inside_the_clearance() {
        for b in [[0., 3.], [2., 0.], [-2., 0.], [0., 0.]] {
            assert!(Span::new([[2., 0.], b], Some([0., 0.])).is_err());
        }
        let ab = line([0., 0.], [5., 5.]);
        for k in [0., 0.5 * EPS, EPS] {
            assert!(!ab.separated(line([4., 4. + k], [1., 1. + k]), &mut 0));
        }
        assert!(ab.separated(line([4., 4. + 2. * EPS], [1., 1. + 2. * EPS]), &mut 0));
        assert!(!ab.separated(line([1., 4.], [4., 1.]), &mut 0));
    }
}
