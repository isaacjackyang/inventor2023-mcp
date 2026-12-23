//! Native elliptical arcs are created CCW. Their positive parameter sweep
//! can cross zero. Keep the caller's logical direction in the plan/report.
use super::*;
use crate::com::Dispatch;
pub(super) fn native(g: Guide) -> (Guide, bool) {
    if let Guide::Ellipse(o) = g
        && let Some(a) = o.arc
        && !a.ccw
    {
        let mut ccw = o;
        ccw.arc = Some(oval::Sweep {
            start: a.end,
            end: a.start,
            ccw: true,
        });
        return (Guide::Ellipse(ccw), true);
    }
    (g, false)
}
pub(super) fn end_key(end: End, reversed: bool) -> &'static str {
    if !reversed {
        key(end)
    } else if end == End::Start {
        key(End::End)
    } else {
        key(End::Start)
    }
}

pub(super) fn create(
    x: &Ctx<'_>,
    s: &Obj,
    source: &Obj,
    cutters: &[Obj],
    p: &Piece,
) -> Result<Obj> {
    let (Guide::Ellipse(o), reversed) = native(p.curve) else {
        bail!("Expected elliptical arc")
    };
    let (start, sweep) = o.span();
    let (start, sweep) = crate::modeling::ellipse_angles::sketch_angles(
        o.major_radius_mm,
        o.minor_radius_mm,
        start,
        sweep,
    );
    let [u, v] = o.axis(true);
    let dir =
        x.a.obj("TransientGeometry")?
            .make("CreateUnitVector2d", vec![u.into(), v.into()])?;
    let center = source.obj("CenterSketchPoint")?;
    let arc = s.obj("SketchEllipticalArcs")?.make(
        "Add",
        vec![
            center.as_arg(),
            dir.as_arg(),
            (o.major_radius_mm / 10.).into(),
            (o.minor_radius_mm / 10.).into(),
            start.into(),
            sweep.into(),
        ],
    )?;
    for (hit, end) in p.ends.iter().zip([End::Start, End::End]) {
        if let Some(existing) = shared(source, cutters, end, *hit)? {
            let k = end_key(end, reversed);
            let point = arc.obj(k)?;
            ensure!(
                dist(xy(&point)?, xy(&existing)?) < EPS,
                "Generated elliptical endpoint differs from intended joint"
            );
            if !point.same(&existing)? {
                point.call("Merge", vec![existing.as_arg()])?;
            }
            ensure!(
                arc.obj(k)?.same(&existing)?,
                "Failed to attach elliptical endpoint"
            );
        }
    }
    Ok(arc)
}

struct Radius {
    entity: Obj,
    dim: Obj,
    parameter: Obj,
    major: bool,
    created: bool,
    target: Option<Obj>,
}
impl Radius {
    fn get(
        dim: Obj,
        entity: &Obj,
        major: bool,
        created: bool,
        target: Option<Obj>,
    ) -> Result<Self> {
        let parameter = dim.obj("Parameter")?;
        if let Some(src) = &target {
            parameter.set("Expression", src.text("Name")?.as_str())?;
        }
        Ok(Self {
            entity: entity.clone(),
            dim,
            parameter,
            major,
            created,
            target,
        })
    }
    fn verify(&self, after: &mut State) -> Result<Value> {
        let par = self.dim.obj("Parameter")?;
        ensure!(
            par.same(&self.parameter)?
                && self.dim.obj("Entity")?.same(&self.entity)?
                && self.dim.flag("MajorRadius")? == self.major,
            "Ellipse radius dimension was rebound"
        );
        if self.created {
            ensure!(
                after.dimensions.remove(&object_id(&self.dim)?).is_some()
                    && self.dim.flag("Driven")? == self.target.is_none(),
                "Missing or incorrect ellipse radius dimension"
            );
        }
        let evidence = self
            .target
            .as_ref()
            .map(|source| crate::modeling::freedom::verify_radius_source(&par, source))
            .transpose()?;
        let value = par.number("Value")? * 10.;
        let name = if self.major {
            "MajorRadius"
        } else {
            "MinorRadius"
        };
        ensure!(
            (self.entity.number(name)? * 10. - value).abs() < EPS,
            "Ellipse radius dimension disagrees with solved geometry"
        );
        Ok(
            json!({"axis":if self.major{"major"}else{"minor"},"name":par.text("Name")?,
            "created":self.created,"reference":self.dim.flag("Driven")?,"radius_mm":value,
            "binding_evidence":evidence,"source_parameter":self.target.as_ref().map(|o|o.text("Name")).transpose()?}),
        )
    }
}
#[derive(Default)]
pub(super) struct Drivers {
    dimensions: Vec<Radius>,
}
impl Drivers {
    // Reuse a matching source dimension, preferring a driving dimension.
    // When absent measure the source through a driven reference. Never lock
    // an originally free source radius to a literal.
    pub(super) fn prepare(&mut self, x: &Ctx<'_>, s: &Obj, source: &Obj, o: Oval) -> Result<()> {
        let mut present = [None, None];
        for dim in items(s, "DimensionConstraints")? {
            if dim.int("Type")? != 83924224 {
                continue;
            }
            let d = dim.interface(Dispatch::EllipseRadiusDimConstraint)?;
            if !d.obj("Entity")?.same(source)? {
                continue;
            }
            let i = usize::from(!d.flag("MajorRadius")?);
            if present[i].is_none() || !d.flag("Driven")? {
                present[i] = Some(d)
            }
        }
        for (slot, major) in present.into_iter().zip([true, false]) {
            let r = if let Some(d) = slot {
                Radius::get(d, source, major, false, None)?
            } else {
                let dim = self.add(x, s, source, o, major, true)?;
                Radius::get(dim, source, major, true, None)?
            };
            self.dimensions.push(r);
        }
        Ok(())
    }
    fn add(
        &self,
        x: &Ctx<'_>,
        s: &Obj,
        e: &Obj,
        o: Oval,
        major: bool,
        driven: bool,
    ) -> Result<Obj> {
        let v = o.axis(major);
        let r = o.radius(major) + 5. + 3. * self.dimensions.len() as f64;
        let pos = [o.center[0] + r * v[0], o.center[1] + r * v[1]];
        s.obj("DimensionConstraints")?.make(
            "AddEllipseRadius",
            vec![
                e.as_arg(),
                major.into(),
                x.p2(pos)?.as_arg(),
                true.into(),
                driven.into(),
            ],
        )
    }
    pub(super) fn attach(&mut self, x: &Ctx<'_>, s: &Obj, entity: &Obj, o: Oval) -> Result<()> {
        for (i, major) in [true, false].into_iter().enumerate() {
            let source = self.dimensions[i].parameter.clone();
            let dim = self.add(x, s, entity, o, major, false)?;
            self.dimensions
                .push(Radius::get(dim, entity, major, true, Some(source))?);
        }
        Ok(())
    }
    pub(super) fn verify(&self, after: &mut State) -> Result<Vec<Value>> {
        self.dimensions.iter().map(|r| r.verify(after)).collect()
    }
}
