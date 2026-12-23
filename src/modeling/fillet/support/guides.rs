//! Follow each endpoint along the incident trim, up to its first turn
//! in the inward direction. Splitting at both sets of knots makes every
//! intermediate strip convex, even when the swept footprint is concave.
use super::*;

#[derive(Clone, Copy)]
pub(super) struct Band {
    pub w: Wedge,
    pub x: f64,
    pub y: f64,
    pub height: f64,
}
impl Band {
    pub(super) fn flat(w: Wedge, height: f64) -> Self {
        Self {
            w,
            x: 0.,
            y: 0.,
            height,
        }
    }
    fn global(self, [x, y]: P2) -> P2 {
        [self.x + x, self.y + y]
    }
    fn local(self, [x, y]: P2) -> P2 {
        [x - self.x, y - self.y]
    }
    pub(super) fn end(self) -> f64 {
        self.y + self.height
    }
    pub(super) fn points(self) -> [P3; 4] {
        let f = self.w.frame;
        let h = self.height;
        let [l, r] = self.w.span(h);
        [f.a, f.world([f.len, 0.]), f.world([r, h]), f.world([l, h])]
    }
    fn contact(self, a: P2, b: P2, sag: f64) -> Option<P2> {
        let point = self.w.segment(self.local(a), self.local(b), sag)?;
        (point[1] <= self.height + EPS).then(|| self.global(point))
    }
}
#[derive(Default)]
pub(super) struct Guides {
    paths: [Vec<P2>; 2],
    ids: [Option<i32>; 2],
    // Source edge key and interval of stroke segments belonging to a guide.
    used: Vec<(i32, std::ops::Range<usize>)>,
    pub bands: Vec<Band>,
}
impl Guides {
    pub(super) fn follow(
        &mut self,
        frame: Frame,
        i: usize,
        leg: &Boundary,
        reverse: bool,
    ) -> Result<Option<P2>> {
        let Shape::Strokes(points) = &leg.shape else {
            bail!("Not a curved leg")
        };
        let last = points.len() - 1;
        let at = |j| frame.point(points[if reverse { last - j } else { j }]);
        let path = &mut self.paths[i];
        self.ids[i] = leg.index;
        path.push([if i == 0 { 0. } else { frame.len }, 0.]);
        for j in 1..=last {
            let q = at(j);
            let p = path.last().unwrap();
            if q[1] <= p[1] + 1e-10 {
                break;
            }
            path.push(q);
        }
        let n = path.len() - 1;
        // A reflex trim initially goes outside the swept half-plane. Keep
        // its return path as a possible obstruction, but skip the vertex.
        let mut skip = n;
        if n == 0 {
            skip = 1;
            while skip < last && at(skip)[1] <= SAG {
                skip += 1;
            }
            if at(skip)[1] > SAG && skip > 1 {
                skip -= 1;
            }
        }
        self.used
            .push((leg.key, if reverse { last - skip..last } else { 0..skip }));
        Ok((n > 0).then(|| path[n]))
    }
    pub(super) fn used(&self, key: i32, j: usize) -> bool {
        self.used
            .iter()
            .any(|(k, range)| *k == key && range.contains(&j))
    }
    // Return a witness if the two fronts contract to a single point.
    pub(super) fn build(&mut self, w: Wedge, cap: f64) -> Result<Option<P2>> {
        let f = w.frame;
        let position = |i: usize, y: f64| {
            let path = &self.paths[i];
            if path.len() < 2 {
                return w.span(y)[i];
            }
            let j = path.partition_point(|p| p[1] < y).clamp(1, path.len() - 1);
            let (a, b) = (path[j - 1], path[j]);
            a[0] + (b[0] - a[0]) * ((y - a[1]) / (b[1] - a[1])).clamp(0., 1.)
        };
        let mut ys = vec![cap];
        for path in &self.paths {
            ys.extend(path.iter().skip(1).map(|p| p[1]).take_while(|&y| y < cap));
        }
        ys.sort_by(f64::total_cmp);
        ys.dedup();
        let mut y = 0.;
        let mut left = 0.;
        let mut right = f.len;
        for top in ys {
            let mut height = top - y;
            if height <= 1e-12 {
                continue;
            }
            let (l, r) = (position(0, top), position(1, top));
            let slopes = [(l - left) / height, (r - right) / height];
            ensure!(slopes.iter().all(|m| m.is_finite()), "Invalid support leg");
            let len = right - left;
            let w = Wedge {
                frame: Frame {
                    a: f.world([left, y]),
                    len,
                    ..f
                },
                slopes,
            };
            if r < l {
                height *= len / (len + l - r);
            }
            self.bands.push(Band {
                w,
                x: left,
                y,
                height,
            });
            if r <= l {
                return Ok(Some([left + slopes[0] * height, y + height]));
            }
            (left, right, y) = (l, r, top);
        }
        Ok(None)
    }
    fn range(&self, lo: f64, hi: f64) -> &[Band] {
        let i = self.bands.partition_point(|b| b.end() < lo - EPS);
        let j = self.bands.partition_point(|b| b.y <= hi + EPS);
        &self.bands[i..j]
    }
    pub(super) fn segment(&self, w: Wedge, a: P2, b: P2, sag: f64) -> Option<P2> {
        if self.bands.is_empty() {
            return w.segment(a, b, sag);
        }
        self.range(a[1].min(b[1]) - sag, a[1].max(b[1]) + sag)
            .iter()
            .find_map(|band| band.contact(a, b, sag))
    }
    pub(super) fn circle(&self, w: Wedge, c: P2, r: f64) -> Option<P2> {
        if self.bands.is_empty() {
            return w.circle(c, r);
        }
        self.range(c[1] - r, c[1] + r).iter().find_map(|b| {
            let p = b.w.circle(b.local(c), r)?;
            (p[1] <= b.height + EPS).then(|| b.global(p))
        })
    }
    pub(super) fn truncate(&mut self, h: f64) {
        self.bands.truncate(self.bands.partition_point(|b| b.y < h));
        if let Some(last) = self.bands.last_mut() {
            last.height = h - last.y;
        }
    }
}
impl Strip {
    pub(super) fn span(&self, y: f64) -> P2 {
        let bands = &self.guides.bands;
        if bands.is_empty() {
            return self.wedge.span(y);
        }
        let i = bands.partition_point(|b| b.end() < y).min(bands.len() - 1);
        let b = bands[i];
        b.w.span(y - b.y).map(|v| v + b.x)
    }
    pub(super) fn outline(&self, h: f64) -> Vec<P3> {
        let mut poly = vec![];
        let f = self.wedge.frame;
        let [l, r] = self.span(h);
        poly.extend([f.a, f.world([f.len, 0.])]);
        let bands = &self.guides.bands;
        let n = bands.partition_point(|b| b.y < h);
        for b in bands[..n].iter().skip(1) {
            poly.push(b.w.frame.world([b.w.frame.len, 0.]));
        }
        poly.extend([f.world([r, h]), f.world([l, h])]);
        for b in bands[..n].iter().skip(1).rev() {
            poly.push(b.w.frame.a);
        }
        poly
    }
    pub(super) fn guide_info(&self) -> Value {
        let g = &self.guides;
        let mut out = json!({"curved_leg_edges":g.ids,"curved_leg_segments":g.paths.each_ref().map(|p|p.len().saturating_sub(1)),
        "span_at_limit_mm":self.span(self.width)});
        if !g.used.is_empty() {
            out["curve_endpoint_policy"] = json!(
                "Follow the first increasing branch. Reflex ends use normal sections. Stroke-based events are approximate."
            );
        }
        out
    }
}
