//! Tensor-product Bernstein hulls. A knot rectangle is extracted by the
//! blossom, including sub-rectangles clipped to the native UV bounding box.
//! No conversion by sampling, interpolation or fitting is used here.
use super::interval::{I, V3, cross, dot, len2, normal};
use super::{Result, ensure};
type H = [I; 4];
type Domain = [I; 2];

#[derive(Clone)]
pub(super) struct Cell {
    dim: [usize; 2],
    pub uv: Domain,
    p: Vec<H>,
    ruled: [bool; 2],
    triangle: bool,
}

#[derive(Clone, Copy)]
pub(super) struct Jet {
    pub position: V3,
    pub tangent: [V3; 2],
    pub(super) second: [V3; 3],
}

fn blend(a: H, b: H, t: I) -> H {
    if t == I::ZERO {
        return a;
    }
    if t == I::ONE {
        return b;
    }
    std::array::from_fn(|j| {
        if a[j] == b[j] {
            a[j]
        } else {
            (I::ONE - t) * a[j] + t * b[j]
        }
    })
}
fn ratio(x: f64, a: f64, b: f64) -> I {
    if x == a {
        return I::ZERO;
    }
    if x == b {
        return I::ONE;
    }
    let s = (I::exact(x) - I::exact(a)) / (I::exact(b) - I::exact(a));
    I {
        lo: s.lo.max(0.),
        hi: s.hi.min(1.),
    }
}

struct Span<'a> {
    from: usize,
    axis: &'a [f64],
    range: I,
}
impl<'a> Span<'a> {
    fn spans(knots: &'a [f64], order: usize, n: usize, trim: I) -> Result<Vec<Self>> {
        ensure!(
            order >= 2 && order <= n && knots.len() == n + order,
            "Inconsistent knot vector"
        );
        ensure!(
            knots.iter().all(|x| x.is_finite()) && knots.windows(2).all(|w| w[1] >= w[0]),
            "Non-monotone spline knots"
        );
        ensure!(trim.finite() && trim.lo < trim.hi, "Empty trim box");
        ensure!(
            trim.lo >= knots[order - 1] && trim.hi <= knots[n],
            "The trimmed face extends beyond the active knot domain"
        );
        let mut spans = vec![];
        for i in order - 1..n {
            let range = I {
                lo: knots[i].max(trim.lo),
                hi: knots[i + 1].min(trim.hi),
            };
            if range.lo < range.hi {
                spans.push(Self {
                    from: i + 1 - order,
                    axis: knots,
                    range,
                });
            }
        }
        ensure!(
            !spans.is_empty(),
            "Surface and trim UV ranges do not overlap"
        );
        Ok(spans)
    }
    // Evaluate one Bernstein control point as the B-spline blossom with
    // (degree-j) copies of the first endpoint, and j copies of the second.
    fn extract(&self, controls: &[H]) -> Vec<H> {
        let degree = controls.len() - 1;
        (0..=degree)
            .map(|j| {
                let mut d = controls.to_vec();
                for step in 1..=degree {
                    let t = if step + j <= degree {
                        self.range.lo
                    } else {
                        self.range.hi
                    };
                    for k in (step..=degree).rev() {
                        let a = self.axis[self.from + k];
                        let b = self.axis[self.from + k + degree + 1 - step];
                        d[k] = blend(d[k - 1], d[k], ratio(t, a, b));
                    }
                }
                d[degree]
            })
            .collect()
    }
}

fn hull<const N: usize>(xs: impl Iterator<Item = [I; N]>) -> [I; N] {
    xs.reduce(|a, b| std::array::from_fn(|j| a[j].hull(b[j])))
        .unwrap_or([I::ZERO; N])
}

fn casteljau(mut row: Vec<H>, x: I) -> (Vec<H>, Vec<H>) {
    let n = row.len();
    let mut a = Vec::with_capacity(n);
    let mut b = Vec::with_capacity(n);
    for m in (1..=n).rev() {
        a.push(row[0]);
        b.push(row[m - 1]);
        for j in 0..m - 1 {
            row[j] = blend(row[j], row[j + 1], x);
        }
    }
    b.reverse();
    (a, b)
}

impl Cell {
    pub fn from_net(
        order: [usize; 2],
        dims: [usize; 2],
        xyz_cm: &[f64],
        weights: &[f64],
        knots: &[Vec<f64>; 2],
        trim: Domain,
    ) -> Result<Vec<Self>> {
        ensure!(
            weights.len() == dims[0] * dims[1]
                && xyz_cm.len() == 3 * weights.len()
                && weights
                    .iter()
                    .all(|x| x.is_finite() && (1e-12..=1e12).contains(x))
                && xyz_cm.iter().all(|x| x.is_finite() && x.abs() < 1e10),
            "Require a finite control net with positive rational weights"
        );
        let [nu, nv] = order;
        let us = Span::spans(&knots[0], nu, dims[0], trim[0])?;
        let vs = Span::spans(&knots[1], nv, dims[1], trim[1])?;
        ensure!(
            us.len() * vs.len() * nu * nv <= 64_000,
            "Too many Bezier poles to enclose"
        );
        let mut cells = vec![];
        for u in &us {
            for v in &vs {
                // An exact run of identical control rows followed by an
                // exact run of a second row gives (1-b(t))A + b(t)B in
                // homogeneous coordinates. b is a sum of consecutive
                // trailing B-splines. Its derivative is a positive multiple
                // of one lower-degree basis function on this open span.
                // Test raw poles AND weights, never rounded hull overlap.
                let ruled = std::array::from_fn(|axis| {
                    if order[axis] <= 2 {
                        return false;
                    }
                    let index = |i: usize, j: usize| {
                        let [a, b] = if axis == 0 { [i, j] } else { [j, i] };
                        (u.from + a) * dims[1] + v.from + b
                    };
                    let differs = |&i: &usize| {
                        (0..order[1 - axis]).any(|j| {
                            let a = index(i - 1, j);
                            let b = index(i, j);
                            weights[a] != weights[b]
                                || xyz_cm[3 * a..3 * a + 3] != xyz_cm[3 * b..3 * b + 3]
                        })
                    };
                    (1..order[axis]).filter(differs).take(2).count() == 1
                });
                let triangle = (0..2).all(|i| order[i] == 2 || ruled[i]) && {
                    let corner = |a, b| {
                        let k = 3 * ((u.from + a) * dims[1] + v.from + b);
                        &xyz_cm[k..k + 3]
                    };
                    let c = [
                        corner(0, 0),
                        corner(0, nv - 1),
                        corner(nu - 1, nv - 1),
                        corner(nu - 1, 0),
                    ];
                    (0..4).any(|i| c[i] == c[(i + 1) % 4])
                };
                let mut p = Vec::with_capacity(nu * nv);
                for i in u.from..u.from + nu {
                    let row: Vec<_> = (v.from..v.from + nv)
                        .map(|j| {
                            let k = i * dims[1] + j;
                            let w = I::exact(weights[k]);
                            let pos = |d: usize| I::exact(xyz_cm[3 * k + d]) * I::exact(10.) * w;
                            [pos(0), pos(1), pos(2), w]
                        })
                        .collect();
                    p.extend(v.extract(&row));
                }
                for j in 0..nv {
                    let column: Vec<_> = (0..nu).map(|i| p[i * nv + j]).collect();
                    for (i, c) in u.extract(&column).into_iter().enumerate() {
                        p[i * nv + j] = c;
                    }
                }
                ensure!(
                    p.iter()
                        .all(|h| h[3].lo > 0. && h.iter().all(|x| x.finite())),
                    "Degenerate homogeneous controls"
                );
                cells.push(Self {
                    dim: order,
                    uv: [u.range, v.range],
                    p,
                    ruled,
                    triangle,
                });
            }
        }
        Ok(cells)
    }
    // Each rational chart uses a disjoint local domain so native trim
    // queries cannot collide at a seam. These are not native UV coordinates.
    pub fn chart(index: usize, rows: usize, controls: Vec<(V3, I)>) -> Result<Self> {
        ensure!(controls.len() == 3 * rows, "Invalid analytic chart");
        let mut p = Vec::with_capacity(controls.len());
        for ([x, y, z], w) in controls {
            let h = [x * w, y * w, z * w, w];
            ensure!(
                w.lo > 0. && h.iter().all(|v| v.finite()),
                "Unbounded analytic chart"
            );
            p.push(h);
        }
        let start = 2. * index as f64;
        Ok(Self {
            dim: [3, rows],
            ruled: [false; 2],
            triangle: false,
            uv: [
                I {
                    lo: start,
                    hi: start + 1.,
                },
                I { lo: 0., hi: 1. },
            ],
            p,
        })
    }
    pub fn plane(uv: Domain, points: [[f64; 3]; 4]) -> Self {
        let p = points
            .into_iter()
            .map(|q| {
                let x = q.map(|v| {
                    let e = 1e-12 * (1. + v.abs());
                    I::out(v - e, v + e)
                });
                [x[0], x[1], x[2], I::ONE]
            })
            .collect();
        Self {
            dim: [2; 2],
            uv,
            p,
            ruled: [false; 2],
            triangle: false,
        }
    }
    pub fn regularized(&self) -> bool {
        self.triangle || self.ruled.contains(&true)
    }
    pub fn center(&self) -> [f64; 2] {
        self.uv.map(I::mid)
    }
    pub fn count(&self) -> usize {
        self.p.len()
    }
    pub fn bisect(&self, axis: usize) -> Option<[Self; 2]> {
        let r = self.uv[axis];
        let t = r.mid();
        if !(r.lo < t && t < r.hi) {
            return None;
        }
        let alpha = ratio(t, r.lo, r.hi);
        let (mut a, mut b) = (self.clone(), self.clone());
        a.uv[axis].hi = t;
        b.uv[axis].lo = t;
        let idx = |i: usize, j: usize| {
            if axis == 0 {
                i * self.dim[1] + j
            } else {
                j * self.dim[1] + i
            }
        };
        for j in 0..self.dim[1 - axis] {
            let (left, right) = casteljau(
                (0..self.dim[axis]).map(|i| self.p[idx(i, j)]).collect(),
                alpha,
            );
            for i in 0..self.dim[axis] {
                a.p[idx(i, j)] = left[i];
                b.p[idx(i, j)] = right[i];
            }
        }
        Some([a, b])
    }
    fn derivative(&self, axis: usize) -> Self {
        let mut dim = self.dim;
        dim[axis] = dim[axis].saturating_sub(1);
        let d = I::exact(dim[axis] as f64);
        let stride = if axis == 0 { self.dim[1] } else { 1 };
        let mut p = Vec::with_capacity(dim[0] * dim[1]);
        for i in 0..dim[0] {
            for j in 0..dim[1] {
                let k = i * self.dim[1] + j;
                p.push(std::array::from_fn(|q| {
                    (self.p[k + stride][q] - self.p[k][q]) * d
                }));
            }
        }
        Self {
            p,
            dim,
            uv: self.uv,
            ruled: [false; 2],
            triangle: false,
        }
    }
    fn range(&self, local: Option<[I; 2]>) -> H {
        let Some([u, v]) = local else {
            return hull(self.p.iter().copied());
        };
        if self.p.is_empty() {
            return [I::ZERO; 4];
        }
        let at = |mut row: Vec<H>, x: I| {
            for n in (1..row.len()).rev() {
                for j in 0..n {
                    row[j] = blend(row[j], row[j + 1], x);
                }
            }
            row[0]
        };
        at(
            self.p
                .chunks(self.dim[1])
                .map(|r| at(r.to_vec(), v))
                .collect(),
            u,
        )
    }
    pub fn points(&self) -> impl Iterator<Item = V3> + '_ {
        self.p.iter().map(|h| std::array::from_fn(|k| h[k] / h[3]))
    }
    pub fn jet(&self, at: Option<[f64; 2]>) -> Jet {
        // A bilinear patch with a whole edge collapsed to A lies in
        // triangle ABC even with unequal positive corner weights. For
        // example with u=0 collapsed, the barycentric sum B+C strictly
        // increases in u, and C/(B+C) strictly increases in v alone.
        // Thus the normal is constant over the open cell and its limits.
        // Use its center frame on the plane, keeping the full position
        // hull. A collinear triangle still has no certifiable normal.
        if at.is_none() && self.triangle {
            return Jet {
                position: hull(self.points()),
                tangent: self.jet(Some(self.center())).tangent,
                second: [[I::ZERO; 3]; 3],
            };
        }
        // On *any* clipped subspan b is strictly increasing inside.
        // Replacing it by a linear traversal between its endpoint rows
        // preserves the complete image, orientation and one-sided limits.
        // Only hulls use this chart. Native UV point checks, derivatives
        // and the subdivision remain in the original parameterization.
        if at.is_none() && self.regularized() {
            let dim = std::array::from_fn(|i| if self.ruled[i] { 2 } else { self.dim[i] });
            let index = |axis: usize, i| {
                if self.ruled[axis] {
                    i * (self.dim[axis] - 1)
                } else {
                    i
                }
            };
            let mut p = Vec::with_capacity(dim[0] * dim[1]);
            for i in 0..dim[0] {
                for j in 0..dim[1] {
                    p.push(self.p[index(0, i) * self.dim[1] + index(1, j)]);
                }
            }
            return Self {
                dim,
                uv: self.uv,
                p,
                ruled: [false; 2],
                triangle: false,
            }
            .jet(None);
        }
        let local =
            at.map(|pt| std::array::from_fn(|i| ratio(pt[i], self.uv[i].lo, self.uv[i].hi)));
        let h = self.range(local);
        let position = if at.is_some() {
            std::array::from_fn(|k| h[k] / h[3])
        } else {
            hull(self.points())
        };
        let first = [self.derivative(0), self.derivative(1)];
        let f = first.each_ref().map(|v| v.range(local));
        // Derivatives are relative to the local unit square; principal
        // curvatures do not depend on the two positive parameter scales.
        let tangent: [V3; 2] =
            f.map(|d| std::array::from_fn(|j| (d[j] - d[3] * position[j]) / h[3]));
        let second = [(0, 0), (0, 1), (1, 1)].map(|(i, k)| {
            let dd = first[i].derivative(k).range(local);
            std::array::from_fn(|j| {
                (dd[j] - dd[3] * position[j] - f[i][3] * tangent[k][j] - f[k][3] * tangent[i][j])
                    / h[3]
            })
        });
        Jet {
            position,
            tangent,
            second,
        }
    }
}

impl Jet {
    pub fn normal(self) -> Option<V3> {
        normal(cross(self.tangent[0], self.tangent[1]))
    }
    pub fn lengths(self) -> [f64; 2] {
        self.tangent.map(|x| len2(x).sqrt().hi)
    }
    // Shape operator in an orthonormal tangent frame. Avoid subtracting
    // nearly equal squares of mean/Gaussian curvature at umbilic points.
    pub fn curvature(self) -> [I; 2] {
        let [du, dv] = self.tangent;
        let area = cross(du, dv);
        let det = len2(area);
        let a = len2(du);
        let full = I {
            lo: 0.,
            hi: f64::INFINITY,
        };
        if a.lo <= 0. || det.lo <= 0. {
            return [full; 2];
        }
        let s = det.sqrt();
        let q = dot(du, dv) / a;
        let [e, f, g] = self.second.map(|r| dot(area, r));
        let l = e / (a * s);
        let m = (f - q * e) / det;
        let n = (g - I::exact(2.) * q * f + q.sq() * e) * a / (det * s);
        let half = I::exact(0.5);
        let h = (l + n) * half;
        let d = (((l - n) * half).sq() + m.sq()).sqrt();
        let (x, y) = ((h + d).abs(), (h - d).abs());
        [
            I {
                lo: x.lo.min(y.lo),
                hi: x.hi.min(y.hi),
            },
            I {
                lo: x.lo.max(y.lo),
                hi: x.hi.max(y.hi),
            },
        ]
    }
}
