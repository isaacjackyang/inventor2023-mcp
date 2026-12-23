//! Read and edit existing corner seams, point to point rips and lofted
//! flanges in place, keeping the native feature and its reference key.
use super::*;
use check::label;

/// Inventor 2023 RipTypeEnum.
const SINGLE_POINT: i32 = 90881;
const POINT_TO_POINT: i32 = 90882;
const FACE_EXTENTS: i32 = 90883;
const HEALTHY: i32 = 11778;
/// Largest gap the edit accepts, in mm.
const MAX_GAP_MM: f64 = 1000.;

request!(SheetEdits {
    document_id: String,
    /// Report only this feature.
    feature: Option<String>
});

#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum SheetChange {
    /// Corner seam or ripped corner: gap and overlap style. The gap measure is
    /// not editable: Inventor 2023 crashed when it was set on an existing seam.
    Corner {
        feature: String,
        gap_mm: Option<f64>,
        style: Option<SeamStyle>,
    },
    /// Point to point rip: new endpoints, gap width or gap side. Omitted values stay.
    Rip {
        feature: String,
        /// Body for vertex endpoints, default 1.
        body: Option<i32>,
        from: Option<RipPoint>,
        to: Option<RipPoint>,
        gap_mm: Option<f64>,
        side: Option<Direction>,
    },
    /// Replace one or both lofted flange sections with curves of other planar
    /// sketches. Omitted sections stay.
    LoftedFlange {
        feature: String,
        first: Option<FlangeSection>,
        second: Option<FlangeSection>,
    },
}
request!(SheetEdit {
    document_id: String,
    /// From inventor_sheet_edits. The edit is refused after any geometry change.
    geometry_version: String,
    edit: SheetChange
});

fn style_name(code: i32) -> &'static str {
    match code {
        76033 => "overlap",
        76034 => "no_overlap",
        76035 => "reverse_overlap",
        _ => "other",
    }
}
fn measure_name(code: i32) -> &'static str {
    match code {
        79105 => "maximum",
        79106 => "face_edge",
        _ => "other",
    }
}
fn rip_name(code: i32) -> &'static str {
    match code {
        SINGLE_POINT => "single_point",
        POINT_TO_POINT => "point_to_point",
        FACE_EXTENTS => "face_extents",
        _ => "other",
    }
}
fn side_name(code: i32) -> &'static str {
    match code {
        20993 => "positive",
        20994 => "negative",
        20995 => "symmetric",
        _ => "other",
    }
}
fn output_name(code: i32) -> &'static str {
    match code {
        91137 => "die_formed",
        91138 => "chord_tolerance",
        91139 => "facet_angle",
        91140 => "facet_distance",
        _ => "other",
    }
}

/// A plain length in mm (or unitless, read as mm) that no other parameter drives.
pub(super) fn length_literal(expression: &str) -> Option<f64> {
    let s = expression.trim().to_ascii_lowercase();
    let v = s.strip_suffix("mm").unwrap_or(&s).trim();
    if v.is_empty() || !v.chars().all(|c| c.is_ascii_digit() || c == '.') {
        return None;
    }
    v.parse::<f64>().ok().filter(|x| x.is_finite())
}
fn check_gap(mm: f64) -> Result<()> {
    ensure!(
        mm.is_finite() && mm > 0. && mm <= MAX_GAP_MM,
        "Gap must be greater than 0 and at most {MAX_GAP_MM} mm"
    );
    Ok(())
}

struct Param {
    obj: Obj,
    name: String,
    expression: String,
    mm: f64,
    independent: bool,
}
impl Param {
    fn read(obj: Obj) -> Result<Self> {
        let expression = obj.text("Expression")?;
        Ok(Self {
            name: obj.text("Name")?,
            mm: obj.number("Value")? * 10.,
            independent: length_literal(&expression).is_some()
                && obj.obj("DrivenBy")?.int("Count")? == 0,
            expression,
            obj,
        })
    }
    fn describe(&self) -> Value {
        json!({"parameter":self.name,"expression":self.expression,"mm":self.mm,"independent_literal":self.independent})
    }
    /// Write a new literal. Driven or formula gaps are left to the parameter tools.
    fn write(&self, mm: f64) -> Result<()> {
        ensure!(
            self.independent,
            "Gap parameter {} is `{}`. Edit that expression with the parameter tools instead.",
            self.name,
            self.expression
        );
        self.obj.set("Expression", format!("{mm} mm").as_str())
    }
}

/// Faces a feature produced. Planes carry their unit normal and signed offset,
/// so the gap of a rip or seam can be read without picking faces.
fn produced_faces(f: &Obj) -> Result<Vec<Value>> {
    let faces = f.obj("Faces")?;
    let n = faces.int("Count")?;
    let mut out = vec![];
    for i in 1..=n.min(64) {
        let face = faces.item(i)?;
        let kind = face.int("SurfaceType")?;
        let area = face.obj("Evaluator")?.number("Area")? * 100.;
        if kind == 5890 {
            let g = face.obj("Geometry")?;
            let normal = g.obj("Normal")?;
            let n = [
                normal.number("X")?,
                normal.number("Y")?,
                normal.number("Z")?,
            ];
            let root = xyz(&g.obj("RootPoint")?)?;
            let offset = n[0] * root[0] + n[1] * root[1] + n[2] * root[2];
            out.push(json!({"surface":"plane","normal":n,"offset_mm":offset,"area_mm2":area}));
        } else {
            out.push(json!({"surface":kind,"area_mm2":area}));
        }
    }
    Ok(out)
}

/// Native identity and state common to every edited feature.
fn identity(f: &Obj) -> Result<Value> {
    Ok(
        json!({"name":f.text("Name")?,"health":f.int("HealthStatus")?,
        "suppressed":f.flag("Suppressed")?,"reference_hash":references::hash(&f.read_key(0)?)}),
    )
}

fn element_name(e: Element) -> &'static str {
    match e {
        Element::Line => "line",
        Element::Arc => "arc",
        Element::Circle => "circle",
        Element::Point => "point",
        Element::Ellipse => "ellipse",
        Element::EllipticalArc => "elliptical_arc",
        Element::ControlSpline => "control_spline",
        Element::Equation => "equation",
        Element::FixedSpline => "fixed_spline",
        Element::Spline => "spline",
    }
}
/// The report form of a requested section, comparable with `section`.
fn requested(s: &FlangeSection) -> Value {
    let curves: Vec<Value> = s
        .curves
        .iter()
        .map(|c| json!({"kind":element_name(c.kind),"index":c.index}))
        .collect();
    json!({"sketch":s.sketch,"curves":curves})
}
fn point_kind(code: i32) -> &'static str {
    match code {
        83893504 => "work_point",
        67120432 => "vertex",
        83896576 => "sketch_point",
        83937792 => "sketch_point_3d",
        _ => "other",
    }
}
fn point_report(p: &Obj) -> Result<Value> {
    let code = p.int("Type")?;
    let at = match code {
        83896576 => xyz(&p.obj("Geometry3d")?)?,
        83937792 => xyz(&p.obj("Geometry")?)?,
        _ => xyz(&p.obj("Point")?)?,
    };
    let name = if code == 83893504 {
        p.text("Name").ok()
    } else {
        None
    };
    Ok(json!({"kind":point_kind(code),"name":name,"point_mm":at}))
}
fn point_mm(p: &Obj) -> Result<[f64; 3]> {
    let v = point_report(p)?;
    serde_json::from_value(v["point_mm"].clone()).context("Missing point")
}

/// Sketch and typed index of each curve of a lofted flange section.
fn section(path: &Obj) -> Result<Value> {
    let n = path.int("Count")?;
    ensure!((1..=256).contains(&n), "Unexpected section size");
    let mut sketch: Option<String> = None;
    let mut curves = vec![];
    for i in 1..=n {
        let e = path.item(i)?.obj("SketchEntity")?;
        let sk = e.obj("Parent")?;
        let name = sk.text("Name")?;
        ensure!(
            sketch.as_ref().is_none_or(|s| *s == name),
            "Section spans several sketches"
        );
        let mut found = None;
        'kinds: for kind in [
            Element::Line,
            Element::Arc,
            Element::Circle,
            Element::Ellipse,
            Element::Spline,
            Element::EllipticalArc,
            Element::ControlSpline,
            Element::FixedSpline,
            Element::Equation,
        ] {
            let list = sk.obj(kind.collection())?;
            for j in 1..=list.int("Count")?.min(10000) {
                if list.item(j)?.same(&e)? {
                    found = Some(json!({"kind":element_name(kind),"index":j}));
                    break 'kinds;
                }
            }
        }
        curves.push(found.context("Section curve not found in its sketch")?);
        sketch = Some(name);
    }
    Ok(json!({"sketch":sketch,"curves":curves}))
}

enum Kind {
    Corner,
    Rip,
    Loft,
}
impl Kind {
    fn collection(&self) -> &'static str {
        match self {
            Self::Corner => "CornerFeatures",
            Self::Rip => "RipFeatures",
            Self::Loft => "LoftedFlangeFeatures",
        }
    }
}

fn describe(kind: &Kind, f: &Obj) -> Result<Value> {
    let mut out = identity(f)?;
    if out["suppressed"] == true {
        // A suppressed feature may have no live definition or generated faces.
        out["kind"] = json!(match kind {
            Kind::Corner => "corner",
            Kind::Rip => "rip",
            Kind::Loft => "lofted_flange",
        });
        out["editable"] = json!([]);
        return Ok(out);
    }
    let def = f.obj("Definition")?;
    match kind {
        Kind::Corner => {
            let ripped = def.flag("IsRippedCorner")?;
            let gap = Param::read(def.obj("GapWidth")?)?;
            let style = def.int("CornerType")?;
            let measure = def.int("CornerDefinitionType")?;
            out["kind"] = json!(if ripped { "ripped_corner" } else { "seam" });
            out["style"] = json!(style_name(style));
            out["measure"] = json!(measure_name(measure));
            out["gap"] = gap.describe();
            out["overlap_percent"] = json!(def.number("PercentOverlap").ok());
            out["editable"] = if gap.independent {
                json!(["gap_mm", "style"])
            } else {
                json!(["style"])
            };
        }
        Kind::Rip => {
            let ty = def.int("RipType")?;
            out["kind"] = json!("rip");
            out["mode"] = json!(rip_name(ty));
            if ty == POINT_TO_POINT {
                let t = def.obj("RipTypeDefinition")?;
                out["points"] = json!([
                    point_report(&t.obj("PointOne")?)?,
                    point_report(&t.obj("PointTwo")?)?
                ]);
                let gap = Param::read(t.obj("GapSize")?)?;
                out["gap"] = gap.describe();
                out["side"] = json!(side_name(t.int("GapSide")?));
                out["editable"] = if gap.independent {
                    json!(["from", "to", "gap_mm", "side"])
                } else {
                    json!(["from", "to", "side"])
                };
            } else {
                out["editable"] = json!([]);
            }
        }
        Kind::Loft => {
            out["kind"] = json!("lofted_flange");
            out["sections"] = json!([
                section(&def.obj("ProfileOne")?)?,
                section(&def.obj("ProfileTwo")?)?
            ]);
            out["output"] = json!(output_name(def.int("OutputType")?));
            out["bend_radius"] = match def.optional("BendRadius") {
                Ok(Some(p)) => {
                    json!({"expression":p.text("Expression")?,"mm":p.number("Value")?*10.})
                }
                _ => Value::Null,
            };
            out["editable"] = json!(["first", "second"]);
        }
    }
    if out["health"] != HEALTHY {
        out["editable"] = json!([]);
    }
    out["faces"] = json!(produced_faces(f)?);
    Ok(out)
}

pub(super) fn flat(c: &Obj) -> Result<Value> {
    if !c.flag("HasFlatPattern")? {
        return Ok(Value::Null);
    }
    let fp = c.obj("FlatPattern")?;
    let body = fp.obj("Body")?;
    let b = body.obj("RangeBox")?;
    let [lo, hi] = [xyz(&b.obj("MinPoint")?)?, xyz(&b.obj("MaxPoint")?)?];
    Ok(
        json!({"length_mm":fp.number("Length")?*10.,"width_mm":fp.number("Width")?*10.,
        "range_mm":{"min":lo,"max":hi},"extent_mm":[hi[0]-lo[0],hi[1]-lo[1],hi[2]-lo[2]],
        "volume_mm3":body.precise_volume_cm3()?*1000.,"faces":body.obj("Faces")?.int("Count")?}),
    )
}

fn state(c: &Obj) -> Result<Value> {
    let bodies = c.obj("SurfaceBodies")?;
    let mut rows = vec![];
    for i in 1..=bodies.int("Count")?.min(64) {
        let b = bodies.item(i)?;
        rows.push(
            json!({"index":i,"name":b.text("Name")?,"volume_mm3":b.precise_volume_cm3()?*1000.,
            "faces":b.obj("Faces")?.int("Count")?}),
        );
    }
    let t = c.obj("Thickness")?;
    Ok(
        json!({"thickness":{"expression":t.text("Expression")?,"mm":t.number("Value")?*10.},
        "bodies":rows,"flat_pattern":flat(c)?}),
    )
}

pub(super) fn sheet(a: &Obj, id: &str) -> Result<(Obj, Obj, Obj)> {
    let d = target(a, id, &[PART])?;
    ensure!(
        d.text("SubType")?.eq_ignore_ascii_case(SHEET),
        "Requires a sheet metal part"
    );
    let plain = d.obj("ComponentDefinition")?;
    let c = plain.interface(Dispatch::SheetDefinition)?;
    Ok((d, plain, c))
}

fn find(c: &Obj, kind: &Kind, name: &str) -> Result<Obj> {
    label(name)?;
    let all = c
        .obj("Features")?
        .interface(Dispatch::SheetFeatures)?
        .obj(kind.collection())?;
    for i in 1..=all.int("Count")? {
        let f = all.item(i)?;
        if f.text("Name")? == name {
            return Ok(f);
        }
    }
    bail!("No {} named {name}", kind.collection())
}

pub fn sheet_edits(a: &Obj, p: SheetEdits) -> Result<Value> {
    let (_, _, c) = sheet(a, &p.document_id)?;
    let v = c.text("ModelGeometryVersion")?;
    let features = c.obj("Features")?.interface(Dispatch::SheetFeatures)?;
    let mut rows = vec![];
    for kind in [Kind::Corner, Kind::Rip, Kind::Loft] {
        let all = features.obj(kind.collection())?;
        let n = all.int("Count")?;
        ensure!(n <= 512, "Too many sheet metal features");
        for i in 1..=n {
            let f = all.item(i)?;
            let name = f.text("Name")?;
            if p.feature.as_ref().is_none_or(|wanted| *wanted == name) {
                rows.push(describe(&kind, &f)?);
            }
        }
    }
    if let Some(name) = &p.feature {
        ensure!(
            !rows.is_empty(),
            "No corner, rip or lofted flange named {name}"
        );
    }
    let out = json!({"geometry_version":v,"features":rows,"part":state(&c)?,
        "scope":"Corner seams and ripped corners, rips and lofted flanges. Offsets are along each plane normal, from the part origin."});
    ensure!(
        c.text("ModelGeometryVersion")? == v,
        "Model changed during inspection"
    );
    Ok(out)
}

impl SheetChange {
    fn feature(&self) -> &str {
        match self {
            Self::Corner { feature, .. }
            | Self::Rip { feature, .. }
            | Self::LoftedFlange { feature, .. } => feature,
        }
    }
    fn kind(&self) -> Kind {
        match self {
            Self::Corner { .. } => Kind::Corner,
            Self::Rip { .. } => Kind::Rip,
            Self::LoftedFlange { .. } => Kind::Loft,
        }
    }
    /// Offline checks before Inventor is touched.
    fn validate(&self) -> Result<()> {
        label(self.feature())?;
        match self {
            Self::Corner { gap_mm, style, .. } => {
                ensure!(
                    gap_mm.is_some() || style.is_some(),
                    "Supply gap_mm or style"
                );
                if let Some(mm) = gap_mm {
                    check_gap(*mm)?;
                }
            }
            Self::Rip {
                body,
                from,
                to,
                gap_mm,
                side,
                ..
            } => {
                ensure!(
                    from.is_some() || to.is_some() || gap_mm.is_some() || side.is_some(),
                    "Supply from, to, gap_mm or side"
                );
                if let Some(b) = body {
                    index(*b)?;
                }
                for p in [from, to].into_iter().flatten() {
                    check_point(p)?;
                }
                if let Some(mm) = gap_mm {
                    check_gap(*mm)?;
                }
                ensure!(
                    *side != Some(Direction::Symmetric),
                    "A rip gap lies on the positive or negative side"
                );
            }
            Self::LoftedFlange { first, second, .. } => {
                ensure!(
                    first.is_some() || second.is_some(),
                    "Supply first or second"
                );
                for s in [first, second].into_iter().flatten() {
                    label(&s.sketch)?;
                    route::planar_curves(&s.curves)?;
                }
                if let (Some(a), Some(b)) = (first, second) {
                    ensure!(
                        !a.sketch.eq_ignore_ascii_case(&b.sketch),
                        "Select two distinct flange sketches"
                    );
                }
            }
        }
        Ok(())
    }
}
fn check_point(p: &RipPoint) -> Result<()> {
    match p {
        RipPoint::Vertex { index: i } => index(*i),
        RipPoint::WorkPoint { name } => label(name),
        RipPoint::SketchPoint { sketch, index: i }
        | RipPoint::SpatialPoint {
            path: sketch,
            index: i,
        } => {
            label(sketch)?;
            index(*i)
        }
    }
}
fn close(a: [f64; 3], b: [f64; 3]) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() <= 1e-6)
}

fn distinct_sections(
    first: &Option<FlangeSection>,
    second: &Option<FlangeSection>,
    before: &Value,
) -> Result<()> {
    let mut names = Vec::with_capacity(2);
    for (i, section) in [first, second].into_iter().enumerate() {
        names.push(match section {
            Some(s) => s.sketch.as_str(),
            None => before["sections"][i]["sketch"]
                .as_str()
                .context("Missing current flange section")?,
        });
    }
    ensure!(
        names[0].to_lowercase() != names[1].to_lowercase(),
        "Select two distinct flange sketches"
    );
    Ok(())
}

struct Applied {
    changed: Value,
    // Keep the actual references alive across recompute. Two work points can
    // coincide today and still drive completely different edits tomorrow.
    rip_points: Option<[Obj; 2]>,
}

fn apply(x: &Ctx<'_>, f: &Obj, change: &SheetChange, before: &Value) -> Result<Applied> {
    let def = f.obj("Definition")?;
    let mut changed = serde_json::Map::new();
    let mut rip_points = None;
    match change {
        SheetChange::Corner { gap_mm, style, .. } => {
            if let Some(s) = style {
                let code = s.code();
                if def.int("CornerType")? != code {
                    def.set("CornerType", code)?;
                    changed.insert("style".into(), json!(style_name(code)));
                }
            }
            if let Some(mm) = gap_mm {
                let p = Param::read(def.obj("GapWidth")?)?;
                if (p.mm - mm).abs() > 1e-9 {
                    p.write(*mm)?;
                    changed.insert("gap_mm".into(), json!(mm));
                }
            }
        }
        SheetChange::Rip {
            body,
            from,
            to,
            gap_mm,
            side,
            ..
        } => {
            ensure!(
                def.int("RipType")? == POINT_TO_POINT,
                "Only point to point rips can be edited. This rip is {}.",
                rip_name(def.int("RipType")?)
            );
            let t = def.obj("RipTypeDefinition")?;
            let solid = x.body(body.unwrap_or(1))?;
            let ends = [
                from.as_ref().map(|p| p.get(x, &solid)).transpose()?,
                to.as_ref().map(|p| p.get(x, &solid)).transpose()?,
            ];
            let old = [t.obj("PointOne")?, t.obj("PointTwo")?];
            let [a, b] = ends;
            let [old_a, old_b] = &old;
            let new = [
                point_mm(a.as_ref().unwrap_or(old_a))?,
                point_mm(b.as_ref().unwrap_or(old_b))?,
            ];
            ensure!(!close(new[0], new[1]), "Rip endpoints must be different");
            for (i, (prop, end)) in ["PointOne", "PointTwo"]
                .into_iter()
                .zip([&a, &b])
                .enumerate()
            {
                if let Some(o) = end
                    && !o.same(&old[i])?
                {
                    t.set_ref(prop, o)?;
                    changed.insert(["from", "to"][i].into(), json!({"point_mm":new[i]}));
                }
            }
            let [old_a, old_b] = old;
            rip_points = Some([a.unwrap_or(old_a), b.unwrap_or(old_b)]);
            if let Some(s) = side {
                let code = i32::try_from(&s.code())?;
                if t.int("GapSide")? != code {
                    t.set("GapSide", code)?;
                    changed.insert("side".into(), json!(side_name(code)));
                }
            }
            if let Some(mm) = gap_mm {
                let p = Param::read(t.obj("GapSize")?)?;
                if (p.mm - mm).abs() > 1e-9 {
                    p.write(*mm)?;
                    changed.insert("gap_mm".into(), json!(mm));
                }
            }
        }
        SheetChange::LoftedFlange { first, second, .. } => {
            distinct_sections(first, second, before)?;
            // The live definition refuses new sections (E_FAIL). Edit a copy and
            // assign it back, which keeps the feature and its reference key.
            let copy = def.make("Copy", vec![])?;
            for (i, (prop, s)) in [("ProfileOne", first), ("ProfileTwo", second)]
                .into_iter()
                .enumerate()
            {
                if let Some(s) = s
                    && before["sections"][i] != requested(s)
                {
                    let path = route::planar_path(x, &s.sketch, &s.curves)?;
                    copy.set_ref(prop, &path)?;
                    changed.insert(
                        ["first", "second"][i].into(),
                        json!({"sketch":s.sketch,"curves":s.curves.len()}),
                    );
                }
            }
            if !changed.is_empty() {
                f.set_ref("Definition", &copy)?;
            }
        }
    }
    ensure!(
        !changed.is_empty(),
        "Nothing to change: the feature already has these values"
    );
    Ok(Applied {
        changed: Value::Object(changed),
        rip_points,
    })
}

/// After recompute: same native feature, healthy, same sheet thickness and the
/// requested values read back.
fn confirm(
    change: &SheetChange,
    changed: &Value,
    before: &Value,
    after: &Value,
    thickness: [f64; 2],
) -> Result<()> {
    ensure!(
        after["reference_hash"] == before["reference_hash"],
        "Inventor replaced the feature"
    );
    ensure!(
        after["health"] == HEALTHY
            && after["suppressed"] == false
            && after["kind"] == before["kind"],
        "The edited feature is not healthy (status {})",
        after["health"]
    );
    ensure!(
        (thickness[0] - thickness[1]).abs() <= 1e-9,
        "Sheet thickness changed"
    );
    if let SheetChange::Corner { gap_mm, .. } | SheetChange::Rip { gap_mm, .. } = change {
        if let Some(mm) = gap_mm {
            let got = after["gap"]["mm"].as_f64().unwrap_or(f64::NAN);
            ensure!((got - mm).abs() <= 1e-6, "Gap reads back {got} mm");
        } else {
            ensure!(after["gap"] == before["gap"], "Unrequested gap change");
        }
    }
    match change {
        SheetChange::Corner { style, .. } => {
            if let Some(s) = style {
                ensure!(
                    after["style"] == style_name(s.code()),
                    "Style reads back {}",
                    after["style"]
                );
            } else {
                ensure!(
                    after["style"] == before["style"],
                    "Unrequested style change"
                );
            }
            ensure!(after["measure"] == before["measure"], "Gap measure changed");
        }
        SheetChange::Rip { side, .. } => {
            ensure!(after["mode"] == "point_to_point", "Rip mode changed");
            for (i, key) in ["from", "to"].into_iter().enumerate() {
                let want = changed.get(key).unwrap_or(&before["points"][i]);
                let want: [f64; 3] = serde_json::from_value(want["point_mm"].clone())?;
                let got: [f64; 3] = serde_json::from_value(after["points"][i]["point_mm"].clone())?;
                ensure!(
                    close(want, got),
                    "Rip endpoint {} reads back {got:?}",
                    i + 1
                );
            }
            if let Some(s) = side {
                ensure!(
                    after["side"] == side_name(i32::try_from(&s.code())?),
                    "Side reads back {}",
                    after["side"]
                );
            } else {
                ensure!(
                    after["side"] == before["side"],
                    "Unrequested rip side change"
                );
            }
        }
        SheetChange::LoftedFlange { first, second, .. } => {
            ensure!(after["output"] == before["output"], "Flange output changed");
            for (i, s) in [first, second].into_iter().enumerate() {
                let expected = match s {
                    Some(s) => requested(s),
                    None => before["sections"][i].clone(),
                };
                ensure!(
                    after["sections"][i] == expected,
                    "Section {} reads back {}",
                    i + 1,
                    after["sections"][i]
                );
            }
        }
    }
    Ok(())
}

fn confirm_flat(before: &Value, after: &Value) -> Result<()> {
    let fp = &after["flat_pattern"];
    ensure!(
        before["flat_pattern"].is_null() == fp.is_null(),
        "Flat pattern presence changed"
    );
    if !fp.is_null() {
        for field in ["length_mm", "width_mm", "volume_mm3"] {
            ensure!(
                fp[field].as_f64().is_some_and(|v| v > 0.),
                "Invalid flat pattern {field}"
            );
        }
    }
    Ok(())
}

pub fn sheet_edit(a: &Obj, p: SheetEdit) -> Result<Value> {
    p.edit.validate()?;
    let (d, plain, c) = sheet(a, &p.document_id)?;
    ensure!(
        c.text("ModelGeometryVersion")? == p.geometry_version,
        "Geometry changed. Inspect with inventor_sheet_edits again."
    );
    let kind = p.edit.kind();
    let f = find(&c, &kind, p.edit.feature())?;
    let before = describe(&kind, &f)?;
    ensure!(
        before["suppressed"] == false && before["health"] == HEALTHY,
        "Select a healthy, unsuppressed feature"
    );
    if let SheetChange::Rip { .. } = &p.edit {
        ensure!(
            before["mode"] == "point_to_point",
            "Only point to point rips can be edited. This rip is {}.",
            before["mode"]
        );
    }
    let part_before = state(&c)?;
    let thickness = c.obj("Thickness")?.number("Value")?;
    let bodies = c.obj("SurfaceBodies")?.int("Count")?;
    let x = Ctx {
        a,
        d: &d,
        c: &plain,
    };
    let mut committed = transaction(a, &d, "MCP sheet metal edit", || {
        ensure!(
            c.text("ModelGeometryVersion")? == p.geometry_version,
            "Geometry changed. Inspect with inventor_sheet_edits again."
        );
        let applied = apply(&x, &f, &p.edit, &before)?;
        ensure!(
            bool::try_from(&d.call("Update2", vec![false.into()])?)?,
            "Inventor failed to recompute"
        );
        let f = find(&c, &kind, p.edit.feature())?;
        let after = describe(&kind, &f)?;
        if let Some(expected) = applied.rip_points {
            let t = f.obj("Definition")?.obj("RipTypeDefinition")?;
            for (prop, target) in ["PointOne", "PointTwo"].into_iter().zip(expected) {
                ensure!(
                    t.obj(prop)?.same(&target)?,
                    "Rip reference changed at {prop}"
                );
            }
        }
        confirm(
            &p.edit,
            &applied.changed,
            &before,
            &after,
            [thickness, c.obj("Thickness")?.number("Value")?],
        )?;
        ensure!(
            c.obj("SurfaceBodies")?.int("Count")? == bodies,
            "Body count changed"
        );
        let part_after = state(&c)?;
        confirm_flat(&part_before, &part_after)?;
        Ok(json!({"changed":applied.changed, "after":after, "part_after":part_after}))
    })?;
    // Return the checked snapshots. A failure to read the flat pattern must
    // still abort, never surface as a failed edit after a successful commit.
    let result = committed["result"]
        .as_object_mut()
        .expect("sheet edit result");
    let after = result.remove("after");
    let part_after = result.remove("part_after");
    let version = c
        .text("ModelGeometryVersion")
        .context("Edit committed but version unavailable. Inspect before continuing.")?;
    Ok(json!({"committed":committed,"before":before,"after":after,
        "part_before":part_before,"part_after":part_after,
        "geometry_version":version}))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn flat_pattern_survives_edit() {
        let fp = json!({"flat_pattern":{"length_mm":80.,"width_mm":50.,"volume_mm3":8000.}});
        let none = json!({"flat_pattern":null});
        assert!(confirm_flat(&none, &none).is_ok());
        assert!(confirm_flat(&fp, &fp).is_ok());
        assert!(confirm_flat(&fp, &none).is_err());
        assert!(confirm_flat(&none, &fp).is_err());
        for key in ["width_mm", "length_mm", "volume_mm3"] {
            let mut broken = fp.clone();
            broken["flat_pattern"][key] = json!(0.);
            assert!(confirm_flat(&fp, &broken).is_err());
        }
    }
    #[test]
    fn rejects_reusing_the_untouched_section() {
        let before = json!({"sections":[{"sketch":"Low"},{"sketch":"High"}]});
        let section = |name: &str| {
            Some(FlangeSection {
                sketch: name.to_string(),
                curves: vec![],
            })
        };
        assert!(distinct_sections(&None, &section("low"), &before).is_err());
        assert!(distinct_sections(&section("High"), &None, &before).is_err());
        assert!(distinct_sections(&section("New"), &None, &before).is_ok());
        assert!(distinct_sections(&section("High"), &section("Low"), &before).is_ok());
    }
    #[test]
    fn only_the_requested_field_may_change() -> Result<()> {
        let old = json!({"kind":"seam","health":HEALTHY,"style":"overlap","suppressed":false,
            "measure":"maximum","reference_hash":"a","gap":{"mm":0.5}});
        let mut new = old.clone();
        new["style"] = json!("no_overlap");
        let edit = parse(json!({"kind":"corner","feature":"Seam","style":"no_overlap"}))?;
        let check = |v: &Value| confirm(&edit, &json!({}), &old, v, [0.2, 0.2]);
        check(&new)?;
        for key in [
            "reference_hash",
            "gap",
            "kind",
            "measure",
            "health",
            "suppressed",
        ] {
            let mut bad = new.clone();
            bad[key] = Value::Null;
            assert!(check(&bad).is_err(), "{key}");
        }
        Ok(())
    }
    #[test]
    fn literal_lengths() {
        for (s, v) in [("0.500 mm", 0.5), ("1.5 mm", 1.5), ("2", 2.), (" 3mm ", 3.)] {
            assert_eq!(length_literal(s), Some(v), "{s}");
        }
        for s in [
            "Thickness",
            "Thickness * 0.5 ul",
            "1 in",
            "-1 mm",
            "1e3 mm",
            "",
            "0.5 cm",
        ] {
            assert_eq!(length_literal(s), None, "{s}");
        }
    }
    #[test]
    fn names() {
        assert_eq!(style_name(76033), "overlap");
        assert_eq!(style_name(SeamStyle::NoOverlap.code()), "no_overlap");
        assert_eq!(
            style_name(SeamStyle::ReverseOverlap.code()),
            "reverse_overlap"
        );
        assert_eq!(measure_name(79106), "face_edge");
        assert_eq!(rip_name(POINT_TO_POINT), "point_to_point");
        assert_eq!(side_name(20994), "negative");
        assert_eq!(point_kind(83893504), "work_point");
        assert_eq!(point_kind(67120432), "vertex");
    }
    fn parse(v: Value) -> Result<SheetChange> {
        Ok(serde_json::from_value(v)?)
    }
    #[test]
    fn offline_validation() {
        let ok = |v: Value| parse(v).and_then(|c| c.validate());
        assert!(ok(json!({"kind":"corner","feature":"Seam","gap_mm":1.5})).is_ok());
        assert!(ok(json!({"kind":"corner","feature":"Seam"})).is_err());
        assert!(ok(json!({"kind":"corner","feature":"Seam","gap_mm":0.0})).is_err());
        assert!(ok(json!({"kind":"corner","feature":"Seam","gap_mm":f64::MAX})).is_err());
        assert!(parse(json!({"kind":"corner","feature":"Seam","measure":"face_edge"})).is_err());
        assert!(
            ok(json!({"kind":"rip","feature":"WallRip","from":{"kind":"work_point","name":"A"},"to":{"kind":"work_point","name":"B"}}))
                .is_ok()
        );
        assert!(ok(json!({"kind":"rip","feature":"WallRip","side":"symmetric"})).is_err());
        assert!(ok(json!({"kind":"rip","feature":"WallRip"})).is_err());
        assert!(
            ok(json!({"kind":"rip","feature":"WallRip","from":{"kind":"vertex","index":0}}))
                .is_err()
        );
        let section = |s: &str| json!({"sketch":s,"curves":[{"kind":"arc","index":1}]});
        assert!(
            ok(json!({"kind":"lofted_flange","feature":"Reducer","second":section("UpperArc")}))
                .is_ok()
        );
        assert!(
            ok(json!({"kind":"lofted_flange","feature":"Reducer","first":section("A"),"second":section("a")}))
                .is_err()
        );
        assert!(ok(json!({"kind":"lofted_flange","feature":"Reducer"})).is_err());
        assert!(
            ok(json!({"kind":"lofted_flange","feature":"Reducer","second":{"sketch":"S","curves":[{"kind":"point","index":1}]}}))
                .is_err()
        );
        assert!(ok(json!({"kind":"corner","feature":" Seam","gap_mm":1.0})).is_err());
    }
}
