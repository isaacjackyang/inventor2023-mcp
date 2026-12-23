//! Native fit handles contribute their own endpoints and, in a planar
//! sketch, may include a construction arc. Only consume relations whose
//! operands are verified against the original spline and fit point.
use super::*;

fn contains(items: &[Obj], needle: &Obj) -> Result<bool> {
    for item in items {
        if item.same(needle)? {
            return Ok(true);
        }
    }
    Ok(false)
}

impl NativeSketch {
    pub(super) fn collect_internal_geometry(&mut self) -> Result<()> {
        let rules = group(&self.sketch, "GeometricConstraints", 512)?;
        let mut attached = Vec::new();
        let mut offsets = Vec::new();
        let mut null_links = Vec::new();
        for raw in &rules {
            let ty = raw.int("Type")?;
            match ty {
                // The curve network already shares the center point and
                // includes incidence equations for the two arc endpoints.
                // Other concentric or coincident constraints remain explicit.
                83900672 => {
                    let c = raw.interface(Dispatch::ConcentricConstraint)?;
                    let mut entity = c.obj("EntityOne")?;
                    let mut p = c.obj("EntityTwo")?;
                    if entity.int("Type")? == POINT {
                        std::mem::swap(&mut entity, &mut p);
                    }
                    let curves = match entity.int("Type")? {
                        ELLIPSE | ELLIPTICAL_ARC => &self.ellipses,
                        ARC => &self.arcs,
                        CIRCLE => &self.circles,
                        _ => continue,
                    };
                    if p.int("Type")? == POINT
                        && c.flag("CenterPointConstraint")?
                        && contains(curves, &entity)?
                        && contains(&self.points, &p)?
                        && entity.obj("CenterSketchPoint")?.same(&p)?
                    {
                        self.internal.push(raw.clone());
                    }
                }
                83900160 => {
                    let c = raw.interface(Dispatch::CoincidentConstraint)?;
                    let mut entity = c.obj("EntityOne")?;
                    let mut p = c.obj("EntityTwo")?;
                    if entity.int("Type")? == POINT {
                        std::mem::swap(&mut entity, &mut p);
                    }
                    if p.int("Type")? != POINT {
                        continue;
                    }
                    match entity.int("Type")? {
                        // The open end vertices and the shared seam of a
                        // closed spline are already part of its polygon.
                        // Other point-to-curve relations must reach the decoder.
                        CONTROL
                            if contains(&self.controls, &entity)?
                                && contains(&self.points, &p)? =>
                        {
                            let polygon = control::Polygon::read(&entity, 64)?;
                            let start = &polygon.points[0];
                            let end = polygon
                                .points
                                .last()
                                .context("Missing control spline end")?;
                            let endpoint = if polygon.closed {
                                start.same(&p)?
                            } else {
                                (start.same(&p)? && entity.obj("StartSketchPoint")?.same(&p)?)
                                    || (end.same(&p)? && entity.obj("EndSketchPoint")?.same(&p)?)
                            };
                            if endpoint {
                                self.internal.push(raw.clone());
                            }
                        }
                        ELLIPTICAL_ARC
                            if contains(&self.ellipses, &entity)?
                                && contains(&self.points, &p)? =>
                        {
                            if entity.obj("StartSketchPoint")?.same(&p)?
                                || entity.obj("EndSketchPoint")?.same(&p)?
                            {
                                self.internal.push(raw.clone());
                            }
                        }
                        LINE if contains(&self.lines, &entity)? => {
                            if entity.obj("StartSketchPoint")?.same(&p)?
                                || entity.obj("EndSketchPoint")?.same(&p)?
                            {
                                self.internal.push(raw.clone());
                            }
                        }
                        FIT_HANDLE => {
                            FitAxis::read_ground(&entity, &self.fits)?;
                            if entity.obj("FitPoint")?.same(&p)?
                                || entity.obj("StartSketchPoint")?.same(&p)?
                                || entity.obj("EndSketchPoint")?.same(&p)?
                            {
                                self.internal.push(raw.clone());
                            }
                        }
                        ARC => {
                            if contains(&self.arcs, &entity)?
                                && contains(&self.points, &p)?
                                && (entity.obj("StartSketchPoint")?.same(&p)?
                                    || entity.obj("EndSketchPoint")?.same(&p)?)
                            {
                                self.internal.push(raw.clone());
                            } else {
                                attached.push((raw.clone(), entity, p));
                            }
                        }
                        _ => {}
                    }
                }
                83902720 if !self.fits.is_empty() => {
                    let c = raw.interface(Dispatch::MidpointConstraint)?;
                    if let Ok(line) = c.obj("Line")
                        && line.int("Type")? == FIT_HANDLE
                        && line.obj("FitPoint")?.same(&c.obj("Point")?)?
                    {
                        FitAxis::read_ground(&line, &self.fits)?;
                        self.internal.push(raw.clone());
                    }
                }
                83901184 if !self.fits.is_empty() => {
                    let c = raw.interface(Dispatch::OffsetConstraint)?;
                    if !c.flag("Deletable")? {
                        offsets.push((raw.clone(), c.obj("EntityOne")?, c.obj("EntityTwo")?));
                    }
                }
                83900928 => {
                    let c = raw.interface(Dispatch::SplineFitPointConstraint)?;
                    // The extra relation for a curvature arc exposes no
                    // SketchPoint. Inventor 2023 can also report E_NOINTERFACE.
                    // Only consume it if the complete arc graph matches below.
                    match c.optional("Point") {
                        Ok(Some(_)) => continue,
                        Ok(None) => {}
                        Err(e) if e.to_string().contains("(scode 0x80004002)") => {}
                        Err(e) => return Err(e),
                    }
                    null_links.push((raw.clone(), c.obj("Spline")?));
                }
                _ => {}
            }
        }

        // A user sketch arc normally has both endpoints in SketchPoints.
        // The helper instead has hidden endpoints and an undeletable offset
        // between its start and the handle pivot. Reject incomplete matches
        // through the normal decoder. No coordinates are used as identities.
        for (joint, arc, pivot) in attached {
            if null_links.is_empty()
                || !arc.flag("Construction")?
                || contains(&self.points, &arc.obj("StartSketchPoint")?)?
                || contains(&self.points, &arc.obj("EndSketchPoint")?)?
            {
                continue;
            }
            let start = arc.obj("StartSketchPoint")?;
            let center = arc.obj("CenterSketchPoint")?;
            let mut matched = None;
            for (i, (_, spline)) in null_links.iter().enumerate() {
                if !contains(&self.fits, spline)? {
                    continue;
                }
                for slot in 1..=spline_spec::fit_count(spline)? {
                    let p = spline.indexed("FitPoint", slot)?;
                    if p.same(&pivot)?
                        && bool::try_from(&spline.call("GetHandleStatus", vec![p.as_arg()])?)?
                    {
                        matched = Some(i);
                    }
                }
            }
            let Some(link) = matched else { continue };
            let mut offset = None;
            for (raw, a, b) in &offsets {
                if a.same(&start)? && b.same(&pivot)? {
                    offset = Some(raw.clone());
                }
            }
            let Some(offset) = offset else { continue };
            let arc_rules = group(&arc, "Constraints", 512)?;
            ensure!(
                arc_rules.len() == 2 && contains(&arc_rules, &joint)?,
                "Extra constraint on handle arc"
            );
            let concentric = arc_rules
                .iter()
                .find(|c| c.int("Type").ok() == Some(83900672))
                .context("Missing handle center binding")?;
            let c = concentric.interface(Dispatch::ConcentricConstraint)?;
            ensure!(
                !c.flag("Deletable")?
                    && c.obj("EntityOne")?.same(&arc)?
                    && c.obj("EntityTwo")?.same(&center)?,
                "Unexpected handle center binding"
            );
            let ai = locate(&self.arcs, &arc)?;
            let pi = locate(&self.points, &center)?;
            self.arcs.remove(ai - 1);
            self.points.remove(pi - 1);
            if !contains(&self.internal, concentric)? {
                self.internal.push(concentric.clone());
            }
            self.internal
                .extend([joint, offset, null_links.remove(link).0]);
        }
        Ok(())
    }

    pub(super) fn internal_relation(&self, raw: &Obj) -> Result<bool> {
        contains(&self.internal, raw)
    }
}
