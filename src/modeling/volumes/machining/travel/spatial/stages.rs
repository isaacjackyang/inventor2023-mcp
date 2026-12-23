//! One assembly sweep per planar leg, preserving the moving section frame.
use super::*;

#[derive(Serialize)]
pub(crate) struct Stage {
    pub name: String,
    #[serde(skip)]
    pub index: usize,
    #[serde(skip)]
    pub travel: Option<Travel>,
    pub frame: Frame,
}

pub(super) fn plan(name: &str, frame: &Frame, legs: &[Leg3]) -> Result<Vec<Stage>> {
    let mut stages = Vec::new();
    let mut current = *frame;
    for (index, leg) in legs.iter().enumerate() {
        ensure!(
            !leg.spatial,
            "3D cubic requires an explicit fit tolerance before splitting"
        );
        ensure!(
            select::distance(current.origin, leg.start_world_mm) < 1e-6
                && select::distance(current.z, leg.tangent) < 1e-7,
            "Invalid frame at step {}",
            index + 1
        );
        let label = if index == 0 {
            name.to_owned()
        } else {
            format!("{name}_{:02}", index + 1)
        };
        check::label(&label)?;
        stages.push(Stage {
            name: label,
            index,
            travel: None,
            frame: current,
        });
        let (s, c) = leg.turn_deg.to_radians().sin_cos();
        let z = add(mul(leg.tangent, c), mul(leg.normal, s));
        let shift = sub(mul(leg.normal, c - 1.), mul(leg.tangent, s));
        let x = add(current.x, mul(shift, dot(current.x, leg.normal)));
        let y = unit(cross(z, x))?;
        current = Frame {
            origin: leg.end_world_mm,
            x: unit(cross(y, z))?,
            y,
            z: unit(z)?,
        };
    }
    ensure!(!stages.is_empty(), "Empty split sweep");
    Ok(stages)
}
