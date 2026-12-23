//! Linear end heights over a disk segment. The actual tool is a straight
//! extrusion. Exterior support planes clip the tool to the required material.
use super::*;
#[derive(Clone, Copy, Debug, Serialize)]
pub(in crate::modeling::reconstruction::polyhedron::hybrid) struct Height {
    pub offset: f64,
    pub gradient: P3,
}
impl Height {
    pub(super) fn value(self, p: P3) -> f64 {
        self.offset + dot(self.gradient, p)
    }
    pub(super) fn diff(self, lower: Self) -> Self {
        Self {
            offset: self.offset - lower.offset,
            gradient: sub(self.gradient, lower.gradient),
        }
    }
    pub(super) fn range(self, x: P3, r: f64, d: f64) -> [f64; 2] {
        // Extremes of a linear form on a circular segment are on its arc.
        let along = dot(self.gradient, x);
        let length = select::norm(self.gradient);
        let across = (length * length - along * along).max(0.).sqrt();
        let high = |u: f64| {
            if u >= length * d.cos() {
                length
            } else {
                u * d.cos() + across * d.sin()
            }
        };
        [
            self.offset - r * high(-along),
            self.offset + r * high(along),
        ]
    }
}
#[derive(Clone, Copy, Debug, Serialize)]
pub(in crate::modeling::reconstruction::polyhedron::hybrid) struct Clip {
    pub lower: Height,
    pub upper: Height,
}
impl Clip {
    // First and second area moments of the segment symmetric about x.
    // Subtract the triangle from the circular sector, then integrate the
    // affine axial height and the difference of squared end elevations.
    pub(in crate::modeling::reconstruction::polyhedron::hybrid) fn removal(
        self,
        rim: Rim,
        z: P3,
        x: P3,
    ) -> (f64, P3) {
        let y = cross(z, x);
        let d = rim.sweep / 2.;
        let (s, c) = d.sin_cos();
        let r = rim.r;
        let area = r * r * (d - s * c);
        let mx = 2. / 3. * (r * s).powi(3);
        let xx = r.powi(4) * ((d + s * c) / 4. - c.powi(3) * s / 2.);
        let yy = r.powi(4) * ((d - s * c) / 4. - c * s.powi(3) / 6.);
        let h = self.upper.diff(self.lower);
        let volume = h.offset * area + dot(h.gradient, x) * mx;
        let square = |a: Height| {
            let (u, v) = (dot(a.gradient, x), dot(a.gradient, y));
            a.offset * a.offset * area + 2. * a.offset * u * mx + u * u * xx + v * v * yy
        };
        let mz = (square(self.upper) - square(self.lower)) / 2.;
        let moment = add(
            add(mul(rim.c, volume), mul(z, mz)),
            add(
                mul(x, h.offset * mx + dot(h.gradient, x) * xx),
                mul(y, dot(h.gradient, y) * yy),
            ),
        );
        (volume, moment)
    }
}
