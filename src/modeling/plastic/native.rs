use super::*;
use crate::part::{circle, distance, ground, sketch};
const OWNER: &str = "Inventor2023MCP.Plastic/1";

fn update(x: &Ctx<'_>) -> Result<()> {
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?,
        "Failed to regenerate plastic part"
    );
    Ok(())
}
fn near(actual: f64, expected: f64, label: &str) -> Result<()> {
    ensure!(
        (actual - expected).abs() <= 1e-5_f64.max(expected.abs() * 1e-7),
        "Unexpected {label}: {actual} vs {expected}"
    );
    Ok(())
}
fn anchored(d: &D) -> D {
    D {
        mm: d.mm + 1.,
        expr: format!("{} + 1 mm", d.expr),
    }
}
fn drive(a: &Obj, s: &Obj, anchor: &Obj, pt: &Obj, [x, y]: &[D; 2]) -> Result<()> {
    distance(
        a,
        s,
        anchor,
        pt,
        &anchored(x).expr,
        false,
        [x.mm / 2., y.mm + 2.],
    )?;
    distance(
        a,
        s,
        anchor,
        pt,
        &anchored(y).expr,
        true,
        [x.mm + 2., y.mm / 2.],
    )
}
fn verify_driver(par: &Obj, d: &D) -> Result<()> {
    near(10. * par.number("Value")?, d.mm, "driving length")?;
    let expr = par.text("Expression")?;
    let names = expr
        .split(|c: char| !c.is_ascii_alphanumeric() && c != '_')
        .collect::<HashSet<_>>();
    for key in d
        .expr
        .split(|c: char| !c.is_ascii_alphanumeric() && c != '_')
        .filter(|v| v.contains('_'))
    {
        ensure!(names.contains(key), "Missing parameter {key} in {expr}");
    }
    Ok(())
}
impl Pad {
    fn make(&self, x: &Ctx<'_>) -> Result<()> {
        let s = if let Some(base) = &self.station {
            let planes = x.c.obj("WorkPlanes")?;
            let plane = planes.make(
                "AddByPlaneAndOffset",
                vec![
                    planes.item(3)?.as_arg(),
                    base.base_z.expr.as_str().into(),
                    false.into(),
                ],
            )?;
            plane.set("Name", base.plane.as_str())?;
            plane.set("Visible", false)?;
            x.c.obj("Sketches")?
                .make("Add", vec![plane.as_arg(), false.into()])?
        } else {
            sketch(x.c)?
        };
        s.set("Name", self.sketch.as_str())?;
        let pts = s.obj("SketchPoints")?;
        let lines = s.obj("SketchLines")?;
        let point_at = |u, v| pts.make("Add", vec![point(x.a, u, v)?.as_arg(), false.into()]);
        // A fixed datum outside every outline avoids unsigned zero-length constraints.
        let anchor = point_at(-1., -1.)?;
        ground(&s, &anchor)?;
        for outline in &self.outlines {
            match outline {
                Outline::Circle { center, diameter } => {
                    let pt = circle(
                        x.a,
                        &s,
                        center[0].mm,
                        center[1].mm,
                        diameter.mm,
                        Some(&diameter.expr),
                    )?;
                    drive(x.a, &s, &anchor, &pt, center)?;
                }
                Outline::Sector { profile } => {
                    let arcs = s.obj("SketchArcs")?;
                    let mut endpoints = Vec::new();
                    for q in &profile.arcs {
                        let pt = |v: &[D; 2]| point(x.a, v[0].mm, v[1].mm).map(|p| p.as_arg());
                        let arc = arcs.make(
                            "AddByCenterStartEndPoint",
                            vec![pt(&q.center)?, pt(&q.start)?, pt(&q.end)?, true.into()],
                        )?;
                        let center = arc.obj("CenterSketchPoint")?;
                        let start = arc.obj("StartSketchPoint")?;
                        let end = arc.obj("EndSketchPoint")?;
                        drive(x.a, &s, &anchor, &center, &q.center)?;
                        drive(x.a, &s, &anchor, &start, &q.start)?;
                        let axis = profile.end_axis;
                        distance(
                            x.a,
                            &s,
                            &anchor,
                            &end,
                            &anchored(&q.end[axis]).expr,
                            axis == 1,
                            [q.end[0].mm + 2., q.end[1].mm + 2.],
                        )?;
                        endpoints.push([start, end]);
                    }
                    for axis in 0..2 {
                        lines.call(
                            "AddByTwoPoints",
                            vec![endpoints[0][axis].as_arg(), endpoints[1][axis].as_arg()],
                        )?;
                    }
                }
                Outline::Rounded { corners } => {
                    let arcs = s.obj("SketchArcs")?;
                    let mut endpoints = Vec::new();
                    for (k, q) in corners.iter().enumerate() {
                        let pt = |v: &[D; 2]| point(x.a, v[0].mm, v[1].mm).map(|p| p.as_arg());
                        let arc = arcs.make(
                            "AddByCenterStartEndPoint",
                            vec![pt(&q.center)?, pt(&q.start)?, pt(&q.end)?, true.into()],
                        )?;
                        let center = arc.obj("CenterSketchPoint")?;
                        let start = arc.obj("StartSketchPoint")?;
                        let end = arc.obj("EndSketchPoint")?;
                        // Five independent driving dimensions. The radius determines the remaining coordinate.
                        drive(x.a, &s, &anchor, &center, &q.center)?;
                        drive(x.a, &s, &anchor, &start, &q.start)?;
                        let axis = 1 - k % 2;
                        distance(
                            x.a,
                            &s,
                            &anchor,
                            &end,
                            &anchored(&q.end[axis]).expr,
                            axis == 1,
                            [q.end[0].mm + 2., q.end[1].mm + 2.],
                        )?;
                        endpoints.push((start, end));
                    }
                    for ((_, end), (start, _)) in
                        endpoints.iter().zip(endpoints.iter().cycle().skip(1))
                    {
                        lines.call("AddByTwoPoints", vec![end.as_arg(), start.as_arg()])?;
                    }
                }
                Outline::Polygon { points } => {
                    let mut nodes = vec![];
                    for xy in points {
                        let pt = point_at(xy[0].mm, xy[1].mm)?;
                        drive(x.a, &s, &anchor, &pt, xy)?;
                        nodes.push(pt);
                    }
                    for (u, v) in nodes.iter().zip(nodes.iter().cycle().skip(1)) {
                        lines.call("AddByTwoPoints", vec![u.as_arg(), v.as_arg()])?;
                    }
                }
            }
        }
        s.call("Solve", vec![])?;
        let profile = s.obj("Profiles")?.make("AddForSolid", vec![true.into()])?;
        let mut args = vec![
            profile.as_arg(),
            self.depth.expr.as_str().into(),
            20993.into(),
            self.operation().into(),
        ];
        if let Some(d) = self.station.as_ref().and_then(|s| s.draft.as_ref()) {
            args.push(format!("-{}", d.name).as_str().into());
        }
        let feature = x
            .features()?
            .obj("ExtrudeFeatures")?
            .make("AddByDistanceExtent", args)?;
        feature.set("Name", self.name.as_str())?;
        Ok(())
    }
    fn operation(&self) -> i32 {
        if self.cut { 20482 } else { 20481 }
    }
    fn verify(&self, x: &Ctx<'_>, first: bool) -> Result<()> {
        let s = x.c.obj("Sketches")?.item(self.sketch.as_str())?;
        ensure!(
            s.int("ConstraintStatus")? == 51713,
            "Expected a fully constrained sketch {}",
            self.sketch
        );
        let dims = s.obj("DimensionConstraints")?;
        let mut id = 0;
        let mut check = |d: &D| -> Result<()> {
            id += 1;
            verify_driver(&dims.item(id)?.obj("Parameter")?, d)
        };
        let mut arc_index = 0;
        for o in &self.outlines {
            match o {
                Outline::Rounded { .. } | Outline::Sector { .. } => {
                    let (arcs, axis): (&[Quarter], _) = match o {
                        Outline::Rounded { corners } => (corners.as_slice(), None),
                        Outline::Sector { profile } => (&profile.arcs, Some(profile.end_axis)),
                        _ => unreachable!(),
                    };
                    for (k, q) in arcs.iter().enumerate() {
                        for d in q.center.iter().chain(&q.start) {
                            check(&anchored(d))?;
                        }
                        check(&anchored(&q.end[axis.unwrap_or(1 - k % 2)]))?;
                        arc_index += 1;
                        let arc = s.obj("SketchArcs")?.item(arc_index)?;
                        for (label, pair) in [
                            ("CenterSketchPoint", &q.center),
                            ("StartSketchPoint", &q.start),
                            ("EndSketchPoint", &q.end),
                        ] {
                            let actual = inspect::xy(&arc.obj(label)?)?;
                            for j in 0..2 {
                                near(actual[j], pair[j].mm, label)?;
                            }
                        }
                    }
                }
                Outline::Polygon { points } => {
                    for xy in points {
                        for d in xy {
                            check(&anchored(d))?;
                        }
                    }
                }
                Outline::Circle { center, diameter } => {
                    check(diameter)?;
                    for d in center {
                        check(&anchored(d))?;
                    }
                }
            }
        }
        if arc_index > 0 {
            ensure!(
                s.obj("SketchArcs")?.int("Count")? == arc_index,
                "Unexpected arc count"
            );
        }
        ensure!(id == dims.int("Count")?, "Unexpected sketch dimensions");
        let f = x
            .features()?
            .obj("ExtrudeFeatures")?
            .item(self.name.as_str())?;
        let health = f.int("HealthStatus")?;
        let suppressed = f.flag("Suppressed")?;
        let op = f.int("Operation")?;
        // Inventor can persist the initial join in an empty IPT as NewBody.
        // Accept this only on the first additive feature. All later pads
        // must keep their exact Join/Cut operation and the one-solid check.
        let base_body = first && !self.cut && op == 20485;
        ensure!(
            health == 11778 && !suppressed && (op == self.operation() || base_body),
            "Extrusion {}: health={health}, suppressed={suppressed}, operation={op}, expected={}, initial={first}",
            self.name,
            self.operation()
        );
        if let Some(base) = &self.station {
            let plane = s.obj("PlanarEntity")?;
            ensure!(plane.text("Name")? == base.plane, "Support plane changed");
            verify_driver(&plane.obj("Definition")?.obj("Offset")?, &base.base_z)?;
            if let Some(angle) = &base.draft {
                let par = f.obj("TaperAngle")?;
                near(
                    par.number("Value")?.to_degrees(),
                    -angle.deg,
                    "extrusion taper in degrees",
                )?;
                ensure!(
                    par.text("Expression")?
                        .split(|c: char| !c.is_ascii_alphanumeric() && c != '_')
                        .any(|k| k == angle.name),
                    "Draft lost its parameter"
                );
            }
        }
        let extent = f.obj("Extent")?;
        ensure!(
            extent.int("Direction")? == 20993,
            "Unexpected extrusion direction"
        );
        verify_driver(&extent.obj("Distance")?, &self.depth)
    }
}
fn users(c: &Obj) -> Result<Obj> {
    c.obj("Parameters")?.obj("UserParameters")
}
impl Plan {
    pub(super) fn build(&self, x: &Ctx<'_>) -> Result<Value> {
        ensure!(
            x.c.obj("SurfaceBodies")?.int("Count")? == 0 && x.features()?.int("Count")? == 0,
            "Start in an empty standard part"
        );
        let params = users(x.c)?;
        for (name, v) in &self.parameters_mm {
            let par = params.make(
                "AddByValue",
                vec![name.as_str().into(), (v / 10.).into(), "mm".into()],
            )?;
            par.set("Comment", OWNER)?;
        }
        for (name, v) in &self.parameters_deg {
            let par = params.make(
                "AddByValue",
                vec![name.as_str().into(), v.to_radians().into(), "deg".into()],
            )?;
            par.set("Comment", OWNER)?;
        }
        for p in &self.pads {
            p.make(x).with_context(|| format!("Creating {}", p.name))?;
        }
        update(x)?;
        self.verify(x)
    }
    fn verify(&self, x: &Ctx<'_>) -> Result<Value> {
        let params = users(x.c)?;
        for (name, &v) in self.parameters_mm.iter().chain(&self.parameters_deg) {
            let par = params.item(name.as_str())?;
            ensure!(
                par.text("Comment")? == OWNER
                    && par.text("Name")? == *name
                    && par.obj("DrivenBy")?.int("Count")? == 0,
                "Foreign or linked parameter {name}"
            );
            let value = par.number("Value")?;
            if self.parameters_deg.contains_key(name) {
                near(value.to_degrees(), v, name)?;
            } else {
                near(value * 10., v, name)?;
            }
        }
        ensure!(
            x.features()?.int("Count")? as usize == self.pads.len(),
            "Resize requires the original isolated feature stack"
        );
        for (index, pad) in self.pads.iter().enumerate() {
            pad.verify(x, index == 0)
                .with_context(|| format!("Verifying {}", pad.name))?;
        }
        let all = x.c.obj("SurfaceBodies")?;
        ensure!(all.int("Count")? == 1, "Expected exactly one body");
        let body = all.item(1)?;
        ensure!(body.flag("IsSolid")?, "Expected closed solid");
        if self.circular_support() {
            // Full circles may have no vertices. Check each horizontal
            // support area independently of the total body volume.
            let faces = body.obj("Faces")?;
            for (z_key, area_key) in [
                ("shoulder_z_mm", "shoulder_area_mm2"),
                ("seat_z_mm", "seat_area_mm2"),
            ] {
                let level = self.metrics[z_key].as_f64().context("Missing level")?;
                let mut area = 0.;
                for i in 1..=faces.int("Count")? {
                    let face = faces.item(i)?;
                    if face.int("SurfaceType")? == 5890
                        && (xyz(&face.obj("PointOnFace")?)?[2] - level).abs() < 1e-5
                    {
                        area += 100. * face.obj("Evaluator")?.number("Area")?;
                    }
                }
                near(
                    area,
                    self.metrics[area_key]
                        .as_f64()
                        .context("Missing support area")?,
                    area_key,
                )?;
            }
        } else if let Some(tiers) = self.rest_rings()? {
            let vertices = body.obj("Vertices")?;
            let mut expected: Vec<_> = tiers
                .into_iter()
                .flat_map(|(lo, hi)| lo.into_iter().chain(hi))
                .collect();
            let n = vertices.int("Count")?;
            ensure!(
                n as usize == expected.len(),
                "Unexpected support vertex count"
            );
            for id in 1..=n {
                let actual = xyz(&vertices.item(id)?.obj("Point")?)?;
                let key = expected
                    .iter()
                    .position(|p| (0..3).all(|k| (p[k] - actual[k]).abs() <= 1e-5))
                    .context("Unexpected support vertex")?;
                expected.swap_remove(key);
            }
        }
        let volume = body.precise_volume_cm3()? * 1000.;
        near(volume, self.volume_mm3, "volume mm3")?;
        // Closed circular rims may have no vertices at their highest station.
        let envelope = body.obj("PreciseRangeBox")?;
        let lo = xyz(&envelope.obj("MinPoint")?)?;
        let hi = xyz(&envelope.obj("MaxPoint")?)?;
        for j in 0..3 {
            near(lo[j], 0., "minimum coordinate")?;
            near(hi[j], self.size_mm[j], "size mm")?;
        }
        let mut report = json!({"volume_mm3":volume,"size_mm":hi,"parameters_mm":self.parameters_mm,"metrics":self.metrics,"features":self.pads.iter().map(|p|&p.name).collect::<Vec<_>>(),"geometry_version":x.c.text("ModelGeometryVersion")?});
        if !self.parameters_deg.is_empty() {
            report["parameters_deg"] = json!(self.parameters_deg);
        }
        Ok(report)
    }
}
impl Change {
    pub(super) fn resize(&self, x: &Ctx<'_>) -> Result<Value> {
        let before = self.old.verify(x)?;
        let params = users(x.c)?;
        for (k, &v) in &self.new.parameters_mm {
            if self.old.parameters_mm[k] != v {
                params.item(k.as_str())?.set("Value", v / 10.)?;
            }
        }
        for (k, &v) in &self.new.parameters_deg {
            if self.old.parameters_deg[k] != v {
                params.item(k.as_str())?.set("Value", v.to_radians())?;
            }
        }
        update(x)?;
        Ok(json!({"before":before,"after":self.new.verify(x)?,"plan":self.delta}))
    }
}
