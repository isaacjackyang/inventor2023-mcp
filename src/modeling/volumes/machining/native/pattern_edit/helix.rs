//! Constant-pitch cylindrical helix. Parameter is exactly proportional
//! to arc length, even for a negative sweep or negative axial travel.
use super::*;
#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HelixRail {
    /// Center of the starting circle. Station 1 is radius_mm along local X.
    axis_origin_mm: P3,
    /// Positive axial travel direction.
    direction: P3,
    /// Initial radial vector, perpendicular to the axis.
    x_direction: P3,
    radius_mm: f64,
    /// Signed axial travel over the entire sweep, in mm.
    height_mm: f64,
    /// Signed total rotation. Right-hand positive. Up to 100 turns.
    sweep_deg: f64,
    locations: route::Locations,
}
fn principal(theta: f64) -> f64 {
    let (s, c) = theta.sin_cos();
    s.atan2(c).to_degrees()
}
impl HelixRail {
    pub(super) fn evaluate(&self) -> Result<Value> {
        check::coord(self.axis_origin_mm)?;
        positive(self.radius_mm)?;
        positive(self.height_mm.abs())?;
        ensure!(
            self.sweep_deg.abs() > 1e-6 && self.sweep_deg.abs() <= 36000.,
            "Use a nonzero helix sweep of at most 100 turns"
        );
        let z = unit(self.direction)?;
        let x = unit(self.x_direction)?;
        ensure!(dot(x, z).abs() < 1e-9, "Helix axes must be perpendicular");
        let y = unit(cross(z, x))?;
        let x = unit(cross(y, z))?;
        let total = self.sweep_deg.to_radians();
        let travel = total * self.radius_mm;
        let length = travel.hypot(self.height_mm);
        ensure!(
            length.is_finite() && length > 1e-6,
            "Invalid helical length"
        );
        let distances = self.locations.distances(length)?;
        let mut points = vec![];
        let mut angles = vec![];
        let mut parameters = vec![];
        let mut heights = vec![];
        let mut frames = vec![];
        for (i, &d) in distances.iter().enumerate() {
            let t = d / length;
            let theta = t * total;
            let h = t * self.height_mm;
            let (s, c) = theta.sin_cos();
            let normal = add(mul(x, c), mul(y, s));
            let around = add(mul(x, -s), mul(y, c));
            let tangent = unit(add(
                mul(around, travel / length),
                mul(z, self.height_mm / length),
            ))?;
            let side = unit(cross(normal, tangent))?;
            let center = add(
                self.axis_origin_mm,
                add(mul(normal, self.radius_mm), mul(z, h)),
            );
            check::coord(center)?;
            ensure!(
                points.iter().all(|&p| select::distance(center, p) > 1e-4),
                "Coincident helix stations"
            );
            let row = |k: usize| [tangent[k], side[k], normal[k], center[k]];
            let matrix = [row(0), row(1), row(2), [0., 0., 0., 1.]];
            frames.push(
                json!({"station":i+1,"center_mm":center,"distance_mm":d,"tangent":tangent,
                "normal":normal,"side":side,"matrix":matrix,
                "angle_deg":principal(theta+std::f64::consts::FRAC_PI_2*total.signum()),
                "rotation_deg":principal(theta)}),
            );
            parameters.push(t);
            angles.push(t * self.sweep_deg);
            heights.push(h);
            points.push(center);
        }
        Ok(
            json!({"kind":"helix","axis_origin_mm":self.axis_origin_mm,"origin_mm":points[0],
            "direction":z,"x_direction":x,"y_direction":y,"height_mm":self.height_mm,"sweep_deg":self.sweep_deg,"radius_mm":self.radius_mm,
            "points_mm":points,"frames":frames,"sample":{"length_mm":length,"stations_mm":distances,"parameters":parameters,
                "angles_deg":angles,"heights_mm":heights},"can_apply":false,
            "scope":"Tangent follows the 3D helix. Normal is radially outward. Frame angles describe the tangent projected onto the starting circle plane. Sample angles are unwrapped."}),
        )
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn rail() -> HelixRail {
        HelixRail {
            axis_origin_mm: [1., 2., 3.],
            direction: [2., 0., 0.],
            x_direction: [0., 0., 3.],
            radius_mm: 10.,
            height_mm: -16.,
            sweep_deg: -720.,
            locations: route::Locations::Equal { count: 9 },
        }
    }
    #[test]
    fn turns_preserve_height_and_handedness() -> Result<()> {
        let r = rail().evaluate()?;
        assert_eq!(r["origin_mm"], json!([1., 2., 13.]));
        assert_eq!(r["sample"]["angles_deg"][8], -720.);
        let p: P3 = serde_json::from_value(r["frames"][1]["center_mm"].clone())?;
        assert!(select::distance(p, [-1., 12., 3.]) < 1e-9);
        let p: P3 = serde_json::from_value(r["frames"][8]["center_mm"].clone())?;
        assert!(select::distance(p, [-15., 2., 13.]) < 1e-9);
        for f in r["frames"].as_array().unwrap() {
            let v = |name: &str| serde_json::from_value::<P3>(f[name].clone()).unwrap();
            assert!(select::distance(cross(v("tangent"), v("side")), v("normal")) < 1e-9);
            assert!(v("tangent")[0] < 0.);
        }
        Ok(())
    }
    #[test]
    fn rejects_ambiguous_or_unresolved_helices() {
        for r in [
            HelixRail {
                height_mm: 0.,
                ..rail()
            },
            HelixRail {
                radius_mm: -1.,
                ..rail()
            },
            HelixRail {
                sweep_deg: 36001.,
                ..rail()
            },
            HelixRail {
                direction: [0., 0., 1.],
                ..rail()
            },
            HelixRail {
                locations: route::Locations::Stations {
                    stations_mm: vec![300.],
                },
                ..rail()
            },
        ] {
            assert!(r.evaluate().is_err());
        }
    }
}
