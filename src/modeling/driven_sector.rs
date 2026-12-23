//! A single one-direction revolution with its sketch origin rotated by the
//! opposite angle. Both angles remain user parameters, independent of the
//! native read-only IsTwoDirectional flag.
use super::*;
use crate::profile::regions::Plan;
use cage::{add, cross, mul};
use select::{dot, norm, sub, unit};
mod native;
pub(super) use native::read_drivers;

request!(SectorPlan{
    /// Point on the axis serving as the zero axial coordinate, mm.
    origin_mm:P3,
    /// Positive X direction of the section.
    axis_direction:P3,
    /// Normal of the zero-angle plane. Positive sweep starts toward this normal.
    reference_normal:P3,
    direction:Direction,
    /// [primary, opposite] magnitudes in degrees. Each > 0, sum strictly below 360.
    angles_deg:[f64;2],
    /// Even-odd polygon loops of [axial_mm, radius_mm]. Omit repeated closure.
    loops_mm:Vec<Vec<P2>>
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum SectorSection {
    /// Closed polygon loops with even-odd holes. Y is nonnegative radius.
    Polygons {
        name: String,
        plane: String,
        loops_mm: Vec<Vec<P2>>,
    },
    /// A new fully editable network on the rotated start plane. Supply the reference work plane in sketch.plane.
    Constrained {
        sketch: Box<ConstrainedSketch>,
        contours: Option<Vec<i32>>,
    },
}
request!(SectorRevolve{
    /// Feature and driver prefix. ASCII letter followed by letters, digits or underscores.
    name:String,
    /// Origin axis X, Y, Z or a named work axis lying in the reference plane.
    axis:String,
    /// Optional named work point on the axis. Defaults to the part origin.
    origin_point:Option<String>,
    section:SectorSection,
    direction:Direction,
    /// [primary, opposite], degrees, with positive values and sum below 360.
    angles_deg:[f64;2],
    operation:Operation,
    affected_bodies:Option<Vec<i32>>
});
pub(super) fn check_angles(angles: [f64; 2]) -> Result<()> {
    ensure!(
        angles.iter().all(|&v| v > 1e-6) && angles[0] + angles[1] < 360. - 1e-6,
        "Use positive angles above 0.000001 deg and a total below 359.999999 deg. Use paired revolutions for a full turn"
    );
    Ok(())
}
fn sign(direction: Direction) -> Result<f64> {
    match direction {
        Direction::Positive => Ok(1.),
        Direction::Negative => Ok(-1.),
        Direction::Symmetric => bail!("Choose positive or negative for the primary side"),
    }
}
#[derive(Clone, Copy)]
struct Frame {
    origin: P3,
    axis: P3,
    radial: P3,
    normal: P3,
    start: f64,
    end: f64,
}
impl Frame {
    fn new(
        origin: P3,
        axis: P3,
        normal: P3,
        direction: Direction,
        angles: [f64; 2],
    ) -> Result<Self> {
        check_angles(angles)?;
        let s = sign(direction)?;
        check::coord(origin)?;
        check::vector(axis)?;
        check::vector(normal)?;
        let axis = unit(axis)?;
        let normal = unit(normal)?;
        ensure!(
            dot(axis, normal).abs() < 1e-9,
            "Axis must be in the reference plane"
        );
        let radial = unit(cross(normal, axis))?;
        let normal = cross(axis, radial);
        Ok(Self {
            origin,
            axis,
            radial,
            normal,
            start: -s * angles[1],
            end: s * angles[0],
        })
    }
    fn ray(&self, deg: f64) -> P3 {
        let (s, c) = deg.to_radians().sin_cos();
        add(mul(self.radial, c), mul(self.normal, s))
    }
    fn at(&self, [axial, radius]: P2, deg: f64) -> P3 {
        add(
            self.origin,
            add(mul(self.axis, axial), mul(self.ray(deg), radius)),
        )
    }
    fn report(&self) -> Value {
        json!({"origin_mm":self.origin,"axis_direction":self.axis,"reference_normal":self.normal,
        "reference_radial":self.radial,"start_deg":self.start,"end_deg":self.end,"sweep_deg":self.end-self.start,
        "start_radial":self.ray(self.start),"end_radial":self.ray(self.end),"start_normal":cross(self.axis,self.ray(self.start))})
    }
    fn predict(&self, p: &Plan) -> Result<Value> {
        let sweep = (self.end - self.start).abs();
        let volume = p
            .sweep(None, Some(sweep))?
            .context("Missing sector volume")?;
        ensure!(volume > 0., "Degenerate swept section");
        let mut lower = [f64::INFINITY; 3];
        let mut upper = [f64::NEG_INFINITY; 3];
        let (lo, hi) = (self.start.min(self.end), self.start.max(self.end));
        let mut angles = vec![lo, hi];
        // At a fixed angle each coordinate is affine on the profile. At a
        // vertex, only the endpoints and sinusoid extrema can bound it.
        for i in 0..3 {
            let peak = self.normal[i].atan2(self.radial[i]).to_degrees();
            for k in -3..=3 {
                let t = peak + 180. * k as f64;
                if t > lo && t < hi {
                    angles.push(t)
                }
            }
        }
        let mut first = 0.;
        let mut axial = 0.;
        let mut radial = 0.;
        let mut caps = vec![];
        for ring in &p.rings {
            let side = if ring.depth.is_multiple_of(2) {
                1.
            } else {
                -1.
            };
            let a = ring.points[0];
            for pair in ring.points[1..].windows(2) {
                let (b, c) = (pair[0], pair[1]);
                let area =
                    side * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2.;
                let x = a[0] + b[0] + c[0];
                let r = a[1] + b[1] + c[1];
                first += area * r / 3.;
                axial += area * (x * r + a[0] * a[1] + b[0] * b[1] + c[0] * c[1]) / 12.;
                radial += area * (r * r + a[1] * a[1] + b[1] * b[1] + c[1] * c[1]) / 12.;
            }
            for &v in &ring.points {
                for &deg in &angles {
                    let point = self.at(v, deg);
                    for i in 0..3 {
                        lower[i] = lower[i].min(point[i]);
                        upper[i] = upper[i].max(point[i]);
                    }
                }
            }
            let cap = |deg| {
                ring.points
                    .iter()
                    .map(|&v| self.at(v, deg))
                    .collect::<Vec<_>>()
            };
            caps.push(
                json!({"start_mm":cap(self.start),"end_mm":cap(self.end),"depth":ring.depth}),
            );
        }
        ensure!(
            first > 0. && (first * sweep.to_radians() - volume).abs() <= volume * 1e-7,
            "Ill-conditioned profile moment"
        );
        let half = sweep.to_radians() / 2.;
        let centroid = self.at(
            [axial / first, radial / first * half.sin() / half],
            (self.start + self.end) / 2.,
        );
        Ok(
            json!({"frame":self.report(),"profile":p.report(),"swept_volume_mm3":volume,"centroid_mm":centroid,
            "bounds_mm":{"min":lower,"max":upper},"caps":caps,"scope":"Uniform solid before Boolean operations. Cap vertices follow normalized counterclockwise loop order."}),
        )
    }
}
pub fn sector_plan(p: SectorPlan) -> Result<Value> {
    Frame::new(
        p.origin_mm,
        p.axis_direction,
        p.reference_normal,
        p.direction,
        p.angles_deg,
    )?
    .predict(&Plan::new(&p.loops_mm)?)
}

impl SectorSection {
    fn support(&self) -> Result<(&str, &str)> {
        Ok(match self {
            Self::Polygons { name, plane, .. } => (name, plane),
            Self::Constrained { sketch, .. } => (
                &sketch.name,
                sketch
                    .plane
                    .as_deref()
                    .context("Supply a reference work plane for the sector")?,
            ),
        })
    }
}
fn names(name: &str) -> [String; 3] {
    [
        format!("{name}_Primary"),
        format!("{name}_Opposite"),
        format!("{name}_Start"),
    ]
}
impl SectorRevolve {
    pub(super) fn validate(&self, s: &mut check::Symbols) -> Result<()> {
        ensure!(
            self.name.len() <= 48
                && self
                    .name
                    .as_bytes()
                    .first()
                    .is_some_and(u8::is_ascii_alphabetic)
                && self
                    .name
                    .bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b == b'_'),
            "Use an ASCII letter followed by letters, digits or underscores, up to 48 characters"
        );
        check_angles(self.angles_deg)?;
        sign(self.direction)?;
        let (_, plane) = self.section.support()?;
        s.needs("axis", &self.axis)?;
        if let Some(point) = &self.origin_point {
            s.needs("point", point)?;
        }
        match &self.section {
            SectorSection::Polygons {
                name,
                plane,
                loops_mm,
            } => {
                ensure!(
                    self.operation != Operation::Surface,
                    "Polygon sectors require a solid operation"
                );
                let plan = Plan::new(loops_mm)?;
                plan.sweep(None, Some(self.angles_deg.iter().sum()))?;
                s.needs("plane", plane)?;
                s.add("sketch", name)?;
                s.budget += loops_mm.iter().map(Vec::len).sum::<usize>() * 2;
                s.limits(
                    &None,
                    &None,
                    &self.affected_bodies,
                    self.operation,
                    self.direction,
                    true,
                )?;
            }
            SectorSection::Constrained { sketch, contours } => {
                sketch.validate(s)?;
                s.limits(
                    &None,
                    contours,
                    &self.affected_bodies,
                    self.operation,
                    self.direction,
                    true,
                )?;
            }
        }
        let [a, b, start] = names(&self.name);
        s.add("parameter", &a)?;
        s.add("parameter", &b)?;
        s.add("plane", &start)?;
        s.work_dependencies(
            "plane",
            &start,
            vec![
                format!("axis:{}", self.axis.to_lowercase()),
                format!("plane:{}", plane.to_lowercase()),
            ],
        )?;
        s.add("feature", &self.name)?;
        s.sector_frame(&self.axis, plane, self.origin_point.as_deref())?;
        s.budget += 8;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rotated_half_sleeve() -> Result<()> {
        let r = sector_plan(serde_json::from_value(
            json!({"origin_mm":[3,4,5],"axis_direction":[0,0,2],"reference_normal":[0,4,0],
            "direction":"negative","angles_deg":[90,90],"loops_mm":[[[0,0],[4,0],[4,3],[0,3]]]}),
        )?)?;
        let center: P3 = serde_json::from_value(r["centroid_mm"].clone())?;
        assert!(select::distance(center, [3. + 4. / std::f64::consts::PI, 4., 7.]) < 1e-10);
        assert_eq!(r["bounds_mm"]["min"], json!([3., 1., 5.]));
        assert_eq!(r["bounds_mm"]["max"], json!([6., 7., 9.]));
        Ok(())
    }
    #[test]
    fn direction_and_limit_guards() {
        assert!(check_angles([300., 60.]).is_err());
        assert!(check_angles([0., 80.]).is_err());
        assert!(check_angles([0.001, 359.998]).is_ok());
        assert!(
            Frame::new(
                [0.; 3],
                [1., 0., 0.],
                [1., 1., 0.],
                Direction::Positive,
                [70., 20.]
            )
            .is_err()
        );
    }
}
