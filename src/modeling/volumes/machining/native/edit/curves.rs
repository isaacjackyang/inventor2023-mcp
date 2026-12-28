use super::*;
request!(CutCurves{
    document_id:String,
    sketch:String,
    /// Omit for IAM planar sketches. A part path selects its 3D sketch.
    occurrence:Option<OccPath>
});
#[derive(Clone, Copy, Serialize, Deserialize, JsonSchema, PartialEq, Eq, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
enum Curve {
    Line,
    Arc,
    EllipticalArc,
    Spline,
    FixedSpline,
    ControlPointSpline,
}
const COLLECTIONS: [(Curve, &str, i32, i32); 6] = [
    (Curve::Line, "SketchLines", 83896064, 83937280),
    (Curve::Arc, "SketchArcs", 83898880, 83938304),
    (
        Curve::EllipticalArc,
        "SketchEllipticalArcs",
        83904768,
        83939584,
    ),
    (Curve::Spline, "SketchSplines", 83899136, 83939072),
    (Curve::FixedSpline, "SketchFixedSplines", 83963904, 83964416),
    (
        Curve::ControlPointSpline,
        "SketchControlPointSplines",
        84017920,
        84018432,
    ),
];
#[derive(Serialize, Deserialize, JsonSchema, Clone, PartialEq, Eq, PartialOrd, Ord)]
#[serde(deny_unknown_fields)]
pub struct Pick {
    sketch: String,
    curve: Curve,
    index: i32,
    occurrence: Option<OccPath>,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
pub struct Leg {
    pub(super) source: Pick,
    pub(super) from_mm: P3,
    pub(super) to_mm: P3,
    pub(super) length_mm: f64,
    /// Point at half arc length in assembly XYZ. Required for resizing circular arcs.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) arc_mid_mm: Option<P3>,
    /// Full oriented NURBS data on an editable planar IAM spline.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) nurbs: Option<SplineGeometry>,
    /// Oriented native interpolation points, distinct from NURBS control poles.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(super) fit: Option<spline::Fit>,
    reference_hash: Option<String>,
}
impl Leg {
    pub(super) fn validate(&self) -> Result<()> {
        self.source.validate()?;
        check::coord(self.from_mm)?;
        check::coord(self.to_mm)?;
        let len = select::distance(self.from_mm, self.to_mm);
        ensure!(
            len > EPS && self.length_mm.is_finite() && self.length_mm + EPS >= len,
            "Invalid open curve or length"
        );
        ensure!(
            self.source.curve != Curve::Line || (self.length_mm - len).abs() < EPS,
            "Line length differs from chord"
        );
        if let Some(n) = &self.nurbs {
            ensure!(
                self.source.spline().is_some(),
                "NURBS data requires a planar IAM spline"
            );
            n.validate(self.from_mm, self.to_mm, self.length_mm)?;
        }
        if let Some(fit) = &self.fit {
            ensure!(
                self.source.spline() == Some(spline::Kind::Fit),
                "Fit points require a planar IAM fit spline"
            );
            fit.validate(self)?;
        }
        route::validate_mid(self)
    }
    fn reverse(&mut self) {
        std::mem::swap(&mut self.from_mm, &mut self.to_mm);
        if let Some(n) = &mut self.nurbs {
            n.reverse();
        }
        if let Some(fit) = &mut self.fit {
            fit.points_mm.reverse();
        }
    }
}
pub(super) fn matches(a: &[Leg], b: &[Leg]) -> bool {
    a.len() == b.len()
        && a.iter().zip(b).all(|(p, q)| {
            p.source == q.source
                && match (p.arc_mid_mm, q.arc_mid_mm) {
                    (Some(a), Some(b)) => select::distance(a, b) < EPS,
                    (None, None) => true,
                    _ => false,
                }
                && match (&p.nurbs, &q.nurbs) {
                    (Some(a), Some(b)) => a.matches(b),
                    (None, None) => true,
                    _ => false,
                }
                && match (&p.fit, &q.fit) {
                    (Some(a), Some(b)) => a.matches(b),
                    (None, None) => true,
                    _ => false,
                }
                && p.reference_hash == q.reference_hash
                && (p.length_mm - q.length_mm).abs() < EPS
                && select::distance(p.from_mm, q.from_mm) < EPS
                && select::distance(p.to_mm, q.to_mm) < EPS
        })
}
pub(super) fn validate(legs: &[Leg]) -> Result<()> {
    ensure!((1..=128).contains(&legs.len()), "Expected 1-128 curves");
    let mut seen = BTreeSet::new();
    for l in legs {
        l.validate()?;
        ensure!(seen.insert(&l.source), "Repeated curve");
    }
    ensure!(
        legs.windows(2)
            .all(|w| select::distance(w[0].to_mm, w[1].from_mm) < EPS),
        "Disconnected sweep curves"
    );
    Ok(())
}
pub(super) fn orient(mut legs: Vec<Leg>, mut start: P3) -> Result<Vec<Leg>> {
    for leg in &mut legs {
        if select::distance(start, leg.from_mm) >= EPS {
            leg.reverse();
        }
        ensure!(
            select::distance(start, leg.from_mm) < EPS,
            "Missing joint or incorrect section anchor"
        );
        start = leg.to_mm;
    }
    validate(&legs)?;
    Ok(legs)
}
fn locate(c: &Obj, name: &str, owner: Option<&OccPath>) -> Result<(Obj, Option<Obj>)> {
    check::label(name)?;
    let occurrence = owner.map(|o| o.resolve(c)).transpose()?;
    let sketches = if let Some(o) = &occurrence {
        ensure!(!o.flag("Suppressed")?, "Suppressed path source");
        o.obj("Definition")?.obj("Sketches3D")?
    } else {
        c.obj("Sketches")?
    };
    let s = sketches.item(name)?;
    ensure!(s.text("Name")? == name, "Sketch name mismatch");
    Ok((s, occurrence))
}
fn collection(s: &Obj, key: &str, part: bool) -> Result<Obj> {
    if part {
        s.obj(&format!("{key}3D"))
    } else {
        s.obj(key)
    }
}
impl Pick {
    pub(in crate::modeling::volumes::machining) fn planar(&self) -> Result<&str> {
        ensure!(
            self.occurrence.is_none(),
            "Select a planar assembly sketch. Component proxy paths are not supported"
        );
        Ok(&self.sketch)
    }
    pub(super) fn spline(&self) -> Option<spline::Kind> {
        if self.occurrence.is_some() {
            return None;
        }
        match self.curve {
            Curve::Spline => Some(spline::Kind::Fit),
            Curve::FixedSpline => Some(spline::Kind::Fixed),
            Curve::ControlPointSpline => Some(spline::Kind::Control),
            _ => None,
        }
    }
    pub(super) fn assembly_arc(&self) -> bool {
        self.curve == Curve::Arc && self.occurrence.is_none()
    }
    pub(in crate::modeling::volumes::machining) fn assembly_line(&self) -> bool {
        self.curve == Curve::Line && self.occurrence.is_none()
    }
    pub(in crate::modeling::volumes::machining) fn occurrence_line(&self) -> bool {
        self.curve == Curve::Line && self.occurrence.is_some()
    }
    pub(in crate::modeling::volumes::machining) fn validate(&self) -> Result<()> {
        check::label(&self.sketch)?;
        check::index(self.index)?;
        if let Some(o) = &self.occurrence {
            o.validate()?;
        }
        Ok(())
    }
    pub(in crate::modeling::volumes::machining) fn entity(&self, c: &Obj) -> Result<Obj> {
        self.validate()?;
        let (s, owner) = locate(c, &self.sketch, self.occurrence.as_ref())?;
        let key = COLLECTIONS
            .iter()
            .find(|t| t.0 == self.curve)
            .context("Unknown curve")?
            .1;
        let e = collection(&s, key, owner.is_some())?.item(self.index)?;
        if let Some(o) = owner {
            o.proxy(&e)
        } else {
            Ok(e)
        }
    }
}
fn read(e: &Obj, source: Pick) -> Result<Leg> {
    let space = source.occurrence.is_some();
    let pos = |k| {
        xyz(&e
            .obj(k)?
            .obj(if space { "Geometry" } else { "Geometry3d" })?)
    };
    let native = if space {
        e.obj("NativeObject")?
    } else {
        e.clone()
    };
    let leg = Leg {
        fit: if source.spline() == Some(spline::Kind::Fit) {
            spline::Fit::read(e).ok()
        } else {
            None
        },
        nurbs: if source.spline().is_some() {
            // Keep legacy inspection available for uncommon spline forms
            // that cannot be represented as open clamped NURBS.
            SplineGeometry::read(e).ok()
        } else {
            None
        },
        arc_mid_mm: if source.assembly_arc() {
            Some(travel_native::spatial::arc_midpoint(e)?)
        } else {
            None
        },
        source,
        from_mm: pos("StartSketchPoint")?,
        to_mm: pos("EndSketchPoint")?,
        length_mm: e.number("Length")? * 10.,
        reference_hash: Some(references::hash(&native.read_key(0)?)),
    };
    leg.validate()?;
    Ok(leg)
}
pub(super) fn inspect(path: &Obj) -> Result<Vec<Leg>> {
    let n = path.int("Count")?;
    ensure!(
        (1..=128).contains(&n),
        "Select a sweep with 1-128 open curves"
    );
    let mut legs = vec![];
    for i in 1..=n {
        let node = path.item(i)?;
        let e = node.obj("SketchEntity")?;
        let (native, occurrence) = if let Ok(native) = e.obj("NativeObject") {
            (
                native,
                Some(OccPath::native(&e.obj("ContainingOccurrence")?)?),
            )
        } else {
            (e.clone(), None)
        };
        let s = native.obj("Parent")?;
        let ty = native.int("Type")?;
        let space = occurrence.is_some();
        let &(curve, key, _, _) = COLLECTIONS
            .iter()
            .find(|v| ty == if space { v.3 } else { v.2 })
            .context("Unsupported sweep source. Expected an assembly sketch or part 3D sketch")?;
        let all = collection(&s, key, space)?;
        let mut index = None;
        for j in 1..=all.int("Count")? {
            if all.item(j)?.same(&native)? {
                index = Some(j);
                break;
            }
        }
        let mut leg = read(
            &e,
            Pick {
                sketch: s.text("Name")?,
                curve,
                index: index.context("Cannot resolve original sweep curve")?,
                occurrence,
            },
        )?;
        if node.flag("OpposedToSketchEntity")? {
            leg.reverse();
        }
        legs.push(leg);
    }
    validate(&legs)?;
    Ok(legs)
}
pub(super) fn build(x: &Ctx<'_>, ids: &[Pick]) -> Result<Obj> {
    let list = x.collection()?;
    for p in ids {
        list.call("Add", vec![p.entity(x.c)?.as_arg()])?;
    }
    x.c.obj("Features")?
        .make("CreateSpecifiedPath", vec![list.as_arg()])
}
pub fn assembly_cut_curves(a: &Obj, p: CutCurves) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    ensure!(!d.flag("RequiresUpdate")?, "Update the assembly first");
    let c = d.obj("ComponentDefinition")?;
    let version = c.text("ModelGeometryVersion")?;
    let (s, owner) = locate(&c, &p.sketch, p.occurrence.as_ref())?;
    let mut curves = vec![];
    let mut skipped = vec![];
    for (curve, key, _, _) in COLLECTIONS {
        let entities = collection(&s, key, owner.is_some())?;
        let count = entities.int("Count")?;
        ensure!(
            count >= 0 && curves.len() + skipped.len() + count as usize <= 1024,
            "Select a sketch with at most 1024 curves"
        );
        for index in 1..=count {
            let source = Pick {
                sketch: p.sketch.clone(),
                curve,
                index,
                occurrence: p.occurrence.clone(),
            };
            let native = entities.item(index)?;
            let e = if let Some(o) = &owner {
                o.proxy(&native)?
            } else {
                native
            };
            match read(&e, source.clone()) {
                Ok(leg) => curves.push(leg),
                Err(err) => skipped.push(json!({"source":source,"reason":format!("{err:#}")})),
            }
        }
    }
    ensure!(
        c.text("ModelGeometryVersion")? == version,
        "Assembly changed"
    );
    Ok(
        json!({"document_id":p.document_id,"geometry_version":version,"curves":curves,"skipped":skipped}),
    )
}
