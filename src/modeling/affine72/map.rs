//! Affine maps in a right-handed local frame. Geometry is in world millimetres.
use super::*;
use crate::modeling::{
    cage::{add, cross},
    check,
    select::{dot, norm, sub, unit},
};

#[derive(Serialize, Deserialize, JsonSchema, Clone, Debug)]
#[serde(deny_unknown_fields)]
pub struct AffineMap {
    /// Fixed point shared by all selected bodies, in world mm.
    pub center_mm: P3,
    /// World direction of the local Z axis.
    pub axis: P3,
    /// World direction projected onto the plane perpendicular to Z to obtain local X.
    pub x_direction: P3,
    /// Positive local X, Y and Z scale factors, each from 0.00001 through 10000.
    pub factors: P3,
    /// Optional [hxy, hxz, hyz]. In local offsets X'=fx*X+hxy*Y+hxz*Z,
    /// Y'=fy*Y+hyz*Z, Z'=fz*Z. The coefficients multiply the original offsets.
    pub shear: Option<P3>,
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct Matrix {
    /// Row-major world matrix acting on offsets from center_mm.
    pub linear: [P3; 3],
    /// Row-major inverse acting on offsets from the same fixed point.
    pub inverse: [P3; 3],
    pub center_mm: P3,
    /// Positive volume multiplier.
    pub determinant: f64,
}

fn transpose(m: [P3; 3]) -> [P3; 3] {
    std::array::from_fn(|i| m.map(|row| row[i]))
}
fn product(a: [P3; 3], b: [P3; 3]) -> [P3; 3] {
    let columns = transpose(b);
    a.map(|row| columns.map(|column| dot(row, column)))
}
fn max_row_sum(m: [P3; 3]) -> f64 {
    m.into_iter()
        .map(|row| row.into_iter().map(f64::abs).sum::<f64>())
        .fold(0., f64::max)
}

impl AffineMap {
    pub fn resolve(&self) -> Result<Matrix> {
        check::coord(self.center_mm)?;
        ensure!(
            self.factors.iter().all(|v| (1e-5..=1e4).contains(v)),
            "Use positive scale factors from 0.00001 to 10000, without reflection"
        );
        let shear = self.shear.unwrap_or_default();
        ensure!(shear.into_iter().all(f64::is_finite), "Non-finite shear");
        let z = unit(self.axis)?;
        let y = cross(z, unit(self.x_direction)?);
        ensure!(
            norm(y) > f64::EPSILON.sqrt(),
            "X direction is parallel or too close to the Z axis"
        );
        let y = unit(y)?;
        let local = [cross(y, z), y, z];
        let world = transpose(local);

        let [a, b, c] = self.factors;
        let [xy, xz, yz] = shear;
        let upper = [[a, xy, xz], [0., b, yz], [0., 0., c]];
        // Invert the triangular map before changing basis. This avoids
        // subtracting nearly equal cofactors of a sheared world matrix.
        let inv = [
            [1. / a, -xy / (a * b), (xy * yz / b - xz) / (a * c)],
            [0., 1. / b, -yz / (b * c)],
            [0., 0., 1. / c],
        ];
        // Limit worst-case loss to about half the significant digits of f64.
        ensure!(
            inv.iter().flatten().all(|v| v.is_finite())
                && max_row_sum(upper) * max_row_sum(inv) <= 1. / f64::EPSILON.sqrt(),
            "Scale and shear produce an ill-conditioned transformation"
        );
        let in_world = |m| product(world, product(m, local));
        Ok(Matrix {
            linear: in_world(upper),
            inverse: in_world(inv),
            center_mm: self.center_mm,
            determinant: a * b * c,
        })
    }
}

impl Matrix {
    pub fn point(&self, p: P3) -> P3 {
        add(self.center_mm, self.vector(sub(p, self.center_mm)))
    }
    pub fn vector(&self, v: P3) -> P3 {
        self.linear.map(|row| dot(row, v))
    }
    /// Return a transformed world point to the original world coordinates.
    pub fn unmap(&self, p: P3) -> P3 {
        let d = sub(p, self.center_mm);
        add(self.center_mm, self.inverse.map(|row| dot(row, d)))
    }
    /// Unit normal in the transformed solid, via the inverse transpose.
    pub fn normal(&self, n: P3) -> Result<P3> {
        let n = unit(n)?;
        unit(transpose(self.inverse).map(|row| dot(row, n)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn example() -> AffineMap {
        AffineMap {
            center_mm: [8., -4., 3.],
            axis: [0., 0., 1.],
            x_direction: [1., 0., 0.],
            factors: [2., 3., 4.],
            shear: Some([0.5, -2., 1.25]),
        }
    }
    fn close(a: P3, b: P3) {
        assert!(norm(sub(a, b)) < 1e-10, "{a:?} differs from {b:?}");
    }

    #[test]
    fn shear_uses_unscaled_local_offsets() {
        let m = example().resolve().unwrap();
        assert_eq!(m.determinant, 24.);
        close(m.point(m.center_mm), m.center_mm);
        close(m.vector([1., 2., -3.]), [9., 2.25, -12.]);
        close(m.point([9., -2., 0.]), [17., -1.75, -9.]);
        close(m.unmap([17., -1.75, -9.]), [9., -2., 0.]);
    }

    #[test]
    fn oblique_frame_scales_relative_positions_and_volumes() {
        let m = AffineMap {
            center_mm: [-3.25, 14., 9.],
            axis: [0., 3., 4.],
            x_direction: [5., 3., 4.],
            factors: [0.65, 1.35, 1.7],
            shear: None,
        }
        .resolve()
        .unwrap();
        close(m.vector([1., 0., 0.]), [0.65, 0., 0.]);
        close(m.vector([0., 0.8, -0.6]), [0., 1.08, -0.81]);
        close(m.vector([0., 0.6, 0.8]), [0., 1.02, 1.36]);
        let (a, b) = ([37., 18., -21.], [-53., -31., 8.]);
        close(sub(m.point(a), m.point(b)), m.vector(sub(a, b)));
        close(m.unmap(m.point(a)), a);
        close(m.point(m.unmap(b)), b);
        let [u, v, w] = m.linear;
        assert!((dot(cross(u, v), w) - m.determinant).abs() < 1e-12);
    }

    #[test]
    fn normals_follow_oriented_tangents_after_shear() {
        let m = AffineMap {
            axis: [2., 3., -4.],
            x_direction: [3., 1., 1.],
            ..example()
        }
        .resolve()
        .unwrap();
        let (u, v) = ([2., -1., 3.], [-2., 5., 0.25]);
        let normal = m.normal(cross(u, v)).unwrap();
        close(normal, unit(cross(m.vector(u), m.vector(v))).unwrap());
        assert!(m.normal([0.; 3]).is_err());
        close(m.unmap(m.point(u)), u);
        close(m.point(m.unmap(v)), v);
    }

    #[test]
    fn invalid_or_unstable_maps_are_rejected() {
        for bad in [
            AffineMap {
                axis: [0.; 3],
                ..example()
            },
            AffineMap {
                x_direction: [1e-12, 0., 1.],
                ..example()
            },
            AffineMap {
                center_mm: [f64::NAN; 3],
                ..example()
            },
            AffineMap {
                factors: [-1., 2., 3.],
                ..example()
            },
            AffineMap {
                factors: [1., 0., 2.],
                ..example()
            },
            AffineMap {
                factors: [f64::INFINITY; 3],
                ..example()
            },
            AffineMap {
                shear: Some([f64::NAN; 3]),
                ..example()
            },
            AffineMap {
                shear: Some([1e6, 0., 1e6]),
                ..example()
            },
            AffineMap {
                shear: Some([f64::MAX; 3]),
                ..example()
            },
        ] {
            assert!(bad.resolve().is_err(), "accepted {bad:?}");
        }
    }
}
