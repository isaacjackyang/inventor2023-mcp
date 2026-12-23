//! Axis/point plane planning and associative in-place redefinition.
use super::*;
use crate::modeling::{
    cage::{add, cross, mul},
    select::{dot, norm, sub, unit},
};

const EPS_MM: f64 = 1e-6;
request!(AxisPlanePlan {
    /// Any point on the line, in mm.
    origin_mm: P3,
    /// Nonzero direction. Its magnitude is ignored.
    direction: P3,
    /// Off-axis point in mm.
    point_mm: P3
});

struct Frame {
    origin: P3,
    x: P3,
    y: P3,
    normal: P3,
    point: P3,
    foot: P3,
    gap: f64,
}
impl AxisPlanePlan {
    fn frame(&self) -> Result<Frame> {
        let origin = self.origin_mm;
        let point = self.point_mm;
        coord(origin)?;
        coord(point)?;
        check::vector(self.direction)?;
        let x = unit(self.direction)?;
        let offset = sub(point, origin);
        let perpendicular = cross(x, offset);
        let gap = norm(perpendicular);
        ensure!(
            gap > EPS_MM,
            "Point lies on or too close to the axis to define a plane"
        );
        let normal = unit(perpendicular)?;
        let y = unit(cross(normal, x))?;
        let foot = add(origin, mul(x, dot(offset, x)));
        Ok(Frame {
            origin,
            x,
            y,
            normal,
            point,
            foot,
            gap,
        })
    }
}
impl Frame {
    fn report(&self) -> Value {
        json!({"origin_mm":self.origin,"x_direction":self.x,"y_direction":self.y,"normal":self.normal,
            "point_mm":self.point,"projected_mm":self.foot,"distance_to_axis_mm":self.gap,"plane_constant_mm":dot(self.normal,self.origin)})
    }
    fn verify(&self, root: P3, n: P3) -> Result<Value> {
        let n = unit(n)?;
        let residual = [self.origin, self.point]
            .into_iter()
            .map(|p| dot(n, sub(p, root)).abs())
            .fold(0., f64::max);
        let sine = norm(cross(n, self.normal));
        ensure!(
            sine < 1e-8 && residual < EPS_MM,
            "Solved work plane misses the requested line or point"
        );
        Ok(
            json!({"normal":n,"origin_mm":root,"opposite_normal":dot(n,self.normal)<0.,
            "max_residual_mm":residual,"normal_cross_length":sine}),
        )
    }
}

pub fn axis_plane_plan(p: AxisPlanePlan) -> Result<Value> {
    Ok(p.frame()?.report())
}

fn geometry(line: &Obj, point: &Obj, edge: bool) -> Result<Frame> {
    let (line, base) = if edge {
        ensure!(line.int("GeometryType")? == 5123, "Expected a linear edge");
        (line.obj("Geometry")?, "StartPoint")
    } else {
        (line.obj("Line")?, "RootPoint")
    };
    AxisPlanePlan {
        origin_mm: xyz(&line.obj(base)?)?,
        direction: inspect::vector(&line.obj("Direction")?)?,
        point_mm: xyz(&point.obj("Point")?)?,
    }
    .frame()
}

pub(super) fn build(x: &Ctx<'_>, name: &str, refs: &[Support], redefine: bool) -> Result<Value> {
    let [a, b] = refs else {
        bail!("Provide an axis or linear edge followed by a point or vertex")
    };
    let line = a.get(x)?;
    let point = b.get(x)?;
    let edge = matches!(a, Support::Edge { .. });
    let frame = geometry(&line, &point, edge)?;
    let planes = x.c.obj("WorkPlanes")?;
    let (plane, aux) = if redefine {
        let plane = planes.item(name)?;
        ensure!(
            !plane.flag("IsCoordinateSystemElement")?
                && !plane.flag("Construction")?
                && !plane.flag("IsOwnedByFeature")?,
            "Cannot redefine an origin, construction or feature-owned plane"
        );
        // Inventor 2023 exposes no WorkPlane.SetByLineAndPoint. Keep the
        // original WorkPlane and use a parallel construction axis as line 2.
        let parallel = x.c.obj("WorkAxes")?.make(
            "AddByLineAndPoint",
            vec![line.as_arg(), point.as_arg(), true.into()],
        )?;
        plane.call("SetByTwoLines", vec![line.as_arg(), parallel.as_arg()])?;
        (plane, Some(parallel))
    } else {
        let plane = planes.make(
            "AddByLineAndPoint",
            vec![line.as_arg(), point.as_arg(), false.into()],
        )?;
        plane.set("Name", name)?;
        (plane, None)
    };
    if x.d.flag("RequiresUpdate")? {
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
            "Work plane or downstream update failed"
        );
    }
    ensure!(
        plane.same(&planes.item(name)?)? && plane.int("HealthStatus")? == 11778,
        "Work plane was replaced or is unhealthy"
    );
    let def = plane.obj("Definition")?;
    let inputs = if let Some(parallel) = &aux {
        ensure!(
            parallel.flag("Construction")?
                && parallel.int("HealthStatus")? == 11778
                && def.obj("Line1")?.same(&line)?
                && def.obj("Line2")?.same(parallel)?,
            "Work plane is missing a requested supporting line"
        );
        parallel.obj("Definition")?
    } else {
        def
    };
    ensure!(
        inputs.obj("Line")?.same(&line)? && inputs.obj("Point")?.same(&point)?,
        "Line or point associativity could not be confirmed"
    );
    let result = plane.obj("Plane")?;
    let root = xyz(&result.obj("RootPoint")?)?;
    let n = inspect::vector(&result.obj("Normal")?)?;
    let solved = frame.verify(root, n)?;
    geometry(&line, &point, edge)?.verify(root, n)?;
    Ok(
        json!({"work_geometry":plane.text("Name")?,"kind":"plane","redefined":redefine,
        "health":plane.int("HealthStatus")?,"construction_axis":aux.is_some(),"plan":frame.report(),"solved":solved,
        "references_verified":true}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn readback_checks_location_and_sign() {
        let f = AxisPlanePlan {
            origin_mm: [2., 3., 5.],
            point_mm: [2., -8., 5.],
            direction: [-4., 0., 0.],
        }
        .frame()
        .unwrap();
        assert_eq!(
            f.verify([0., 0., 5.], [0., 0., -1.]).unwrap()["opposite_normal"],
            true
        );
        assert!(f.verify([0., 0., 5.00001], [0., 0., 1.]).is_err());
        assert!(f.verify([0., 0., 5.], [0.01, 0., 1.]).is_err());
        assert!(f.verify([0., 0., 5.], [0., 0., 0.]).is_err());
    }
}
