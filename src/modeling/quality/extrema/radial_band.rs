//! Bound the axial height and radial offset of a tilted, trimmed regular ring in its
//! own coordinate system. Only exact circular supports are tightened.
use super::*;
use crate::modeling::quality::model_point;

fn padded(p: P3) -> V3 {
    p.map(|x| I::out(x - 1e-7, x + 1e-7))
}

impl Support {
    // On a circular arc an extremum is either at the ends or in one of
    // the two axial directions projected onto the plane of the circle.
    // The chord separates the two open arcs. Reject a stationary point
    // only when its half-plane is strictly opposite to the interior sample.
    fn arc_range(
        origin: V3,
        axis: V3,
        center: V3,
        r: I,
        n: V3,
        trim: Option<[V3; 3]>,
    ) -> Option<I> {
        let z = |p| inner(sub(p, origin), axis);
        let planar = sub(axis, scale(n, inner(axis, n)));
        let width = len2(planar).sqrt() * r;
        let full = z(center) + I::out(-width.hi, width.hi);
        let Some([a, inside, b]) = trim else {
            return Some(full);
        };
        // A nearly axial circle has a tiny height range even if the
        // direction of the in-plane projection is indeterminate.
        if width.hi < 1e-7 {
            return Some(full);
        }
        let Some(unit) = normal(planar) else {
            return Some(full);
        };
        let chord = cross(n, sub(b, a));
        let side = |p| inner(sub(p, a), chord);
        let test = side(inside);
        let mut result = z(a).hull(z(b)).hull(z(inside));
        for sign in [1., -1.] {
            let q = plus(center, scale(unit, r * I::exact(sign)));
            let other = side(q);
            if !(test.hi < 0. && other.lo > 0. || test.lo > 0. && other.hi < 0.) {
                // q is used for the side test only. Its interval can be
                // wide after normalizing a small vector. At a stationary
                // point the signed height relative to the centre is exact.
                result = result.hull(z(center) + width * I::exact(sign));
            }
        }
        result.finite().then_some(result)
    }
    // With rho the distance to the axis, the exact ring equation gives
    //   2 R (rho - R) = |p - O|² - R² - r² .
    // On a circular trim |p-C|² is constant. The remaining linear
    // projection avoids cancellation near the parabolic circles.
    fn arc_offset(self, center: V3, r: I, n: V3, trim: Option<[V3; 3]>) -> Option<I> {
        let major = self.major?;
        let delta = sub(center, self.origin);
        let t = Self::arc_range(center, delta, center, r, n, trim)?;
        let offset = (len2(delta) + r.sq() - major.sq() - self.radius.sq() + I::exact(2.) * t)
            / (I::exact(2.) * major);
        offset.finite().then_some(offset)
    }
    fn edge_range(self, edge: &Obj) -> Result<(I, I)> {
        if !matches!(edge.int("GeometryType")?, 5124 | 5125) {
            let hull = range(edge)?;
            let offset = len2(self.radial(hull)).sqrt() - self.major.context("Expected a ring")?;
            return Ok((inner(sub(hull, self.origin), self.axis), offset));
        }
        let g = edge.obj("Geometry")?;
        let center = padded(xyz(&g.obj("Center")?)?);
        let r = I::exact(g.number("Radius")?) * I::exact(10.);
        ensure!(r.finite() && r.lo > 0., "Invalid trim circle");
        let n = normal(mm(inspect::vector(&g.obj("Normal")?)?)).context("Invalid trim plane")?;
        let endpoints = || -> Result<_> {
            Ok([
                padded(xyz(&edge.obj("StartVertex")?.obj("Point")?)?),
                padded(xyz(&edge.obj("PointOnEdge")?)?),
                padded(xyz(&edge.obj("StopVertex")?.obj("Point")?)?),
            ])
        };
        let trim = endpoints().ok();
        let h = Self::arc_range(self.origin, self.axis, center, r, n, trim)
            .context("Unbounded circular trim")?;
        let offset = self.arc_offset(center, r, n, trim).unwrap_or(I::ANY);
        let pad = I::out(-1e-4, 1e-4);
        Ok((h + pad, offset + pad))
    }
    // On either branch |d|/(r (R+d)) increases with distance from d=0.
    fn offset_floor(self, d: I) -> Option<f64> {
        let major = self.major?;
        if !d.finite() || d.between(0.) || major.lo <= self.radius.hi {
            return None;
        }
        let nearest = I::exact(if d.lo > 0. { d.lo } else { d.hi });
        let k = nearest.abs() / (self.radius * (major + nearest));
        let lo = k.lo.min((I::ONE / self.radius).lo);
        (k.finite() && lo > 0.).then_some(lo)
    }
    pub(in super::super) fn trim_floors(
        self,
        app: &Obj,
        face: &Obj,
        point: P3,
        connected: Option<P3>,
    ) -> Result<(Option<f64>, Option<f64>)> {
        let edges = face.obj("Edges")?;
        let count = edges.int("Count")?;
        ensure!((1..=128).contains(&count), "Missing trimmed ring edges");
        let (mut z, first) = self.edge_range(&edges.item(1)?)?;
        let mut offset = self.offset_floor(first);
        for i in 2..=count {
            let (height, d) = self.edge_range(&edges.item(i)?)?;
            z = z.hull(height);
            offset = offset.zip(self.offset_floor(d)).map(|(a, b)| a.min(b));
        }
        let axial = self.height_floor(z, connected);
        ensure!(
            axial.is_some() || offset.is_some(),
            "Trim may reach a parabolic circle"
        );
        // Each bound excludes both parabolic circles on every edge.
        // Each circle is connected, so one certified off-face point
        // excludes the whole circle. Elsewhere an interior stationary
        // parallel curvature occurs only at an equator, a maximum on
        // that side. The meridian curvature magnitude is constant.
        let major = self.major.context("Expected a ring")?;
        let radial = normal(self.radial(mm(point))).context("Degenerate spine")?;
        let spine = plus(self.origin, scale(radial, major));
        for side in [1., -1.] {
            let p = plus(spine, scale(self.axis, self.radius * I::exact(side)));
            ensure!(
                p.iter().all(|x| x.finite() && x.hi - x.lo < 1e-7),
                "Ambiguous stationary point"
            );
            let q = p.map(I::mid);
            let nearest =
                xyz(&face.make("GetClosestPointTo", vec![model_point(app, q)?.as_arg()])?)?;
            let gap = distance(q, nearest);
            ensure!(
                gap.is_finite() && gap > 1e-4,
                "Stationary circle may belong to the face"
            );
        }
        Ok((axial, offset))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn oblique_arc_rejects_only_opposite_stationary_points() {
        let axis = normal(mm([3., 4., 0.])).unwrap();
        let s = Support {
            axis,
            origin: [I::ZERO; 3],
            major: Some(I::exact(30.)),
            radius: I::exact(4.),
        };
        let point = |x: f64, y: f64| padded([0.6 * x - 0.8 * y, 0.8 * x + 0.6 * y, 0.]);
        let parallel = normal(mm([0.6, 0.8, 1e-16])).unwrap();
        let bounds = Support::arc_range(
            s.origin,
            s.axis,
            [I::ZERO; 3],
            I::exact(30.),
            parallel,
            Some([mm([0., 0., 30.]), mm([24., -18., 0.]), mm([0., 0., -30.])]),
        )
        .unwrap();
        assert!(bounds.abs().hi < 1e-7 && bounds.lo <= 0. && bounds.hi >= 0.);
        let plane = [I::ZERO, I::ZERO, I::ONE];
        let arc = |t| {
            Support::arc_range(
                s.origin,
                s.axis,
                [I::ZERO; 3],
                I::ONE,
                plane,
                Some([point(0.6, -0.8), t, point(0.6, 0.8)]),
            )
            .unwrap()
        };
        let short = arc(point(1., 0.));
        assert!(short.hi >= 1. && short.lo <= 0.6 && short.lo > 0.599);
        let long = arc(point(-1., 0.));
        assert!(long.lo <= -1. && long.hi >= 0.6 && long.hi < 0.601);
        let uncertain = arc(point(0.6, 0.8));
        assert!(uncertain.lo <= -1. && uncertain.hi >= 1.);
    }

    #[test]
    fn oblique_near_parabolic_rims_keep_their_sign() {
        let axis = normal(mm([3., 4., 0.])).unwrap();
        let s = Support {
            origin: mm([7., -2., 4.]),
            axis,
            radius: I::exact(4.),
            major: Some(I::exact(30.)),
        };
        let center = mm([7., -2., 34.]);
        let n = normal(mm([-4., 3., 0.])).unwrap();
        let point = |t: f64, side: f64| {
            let (a, b) = t.to_radians().sin_cos();
            padded([7. + 2.4 * a, -2. + 3.2 * a, 34. + side * 4. * b])
        };
        for side in [-1., 1.] {
            let arc = |end| {
                s.arc_offset(
                    center,
                    s.radius,
                    n,
                    Some([point(-20., side), point(35., side), point(end, side)]),
                )
                .unwrap()
            };
            let d = arc(89.8) + I::out(-1e-4, 1e-4);
            let lo = s.offset_floor(d).unwrap();
            let e = 89.8_f64.to_radians().cos();
            let k = e / (30. + side * 4. * e);
            assert!(lo <= k && k - lo < 1e-6);
            for i in 0..=1000 {
                let t = (-20. + 109.8 * i as f64 / 1000.).to_radians();
                assert!(d.between(side * 4. * t.cos()));
            }
            for end in [90., 110.] {
                assert!(s.offset_floor(arc(end)).is_none());
            }
        }
        assert!(s.offset_floor(I::ANY).is_none());
        assert!(s.offset_floor(I::out(-0.001, 0.002)).is_none());
    }
}
