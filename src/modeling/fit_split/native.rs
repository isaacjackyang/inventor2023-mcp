use super::*;
pub(super) mod driver;
pub(super) mod pivot;
pub(super) mod refresh;
mod spans;
use crate::com::Dispatch;
use sketch_guard::{RuleTable, group, key, point, sketch_constraints};
use std::collections::BTreeMap;

fn spline_collection(spatial: bool) -> &'static str {
    if spatial {
        "SketchSplines3D"
    } else {
        "SketchSplines"
    }
}
fn verify_points(spline: &Obj, pts: &[Obj], closed: bool) -> Result<()> {
    let count = spline.int("FitPointCount")?;
    let n = pts.len() as i32;
    ensure!(
        spline.flag("Closed")? == closed
            && !spline.flag("Reference")?
            && (count == n
                || (closed
                    && count == n + 1
                    && pts[0].same(&spline.indexed("FitPoint", count)?)?)),
        "Fit spline closure or count changed"
    );
    if !closed {
        ensure!(
            pts[0].same(&spline.obj("StartSketchPoint")?)?
                && pts.last().unwrap().same(&spline.obj("EndSketchPoint")?)?,
            "Open fit spline endpoint binding changed"
        );
    }
    for (j, p) in pts.iter().enumerate() {
        ensure!(
            p.same(&spline.indexed("FitPoint", j as i32 + 1)?)?,
            "Changed fit point {}",
            j + 1
        );
    }
    Ok(())
}

pub(in crate::modeling) fn read_handles(
    curve: &Obj,
    points: &[Obj],
    spatial: bool,
    method: FitMethod,
) -> Result<Vec<FitHandle>> {
    let mut handles = vec![];
    for (i, p) in points.iter().enumerate() {
        if !bool::try_from(&curve.call("GetHandleStatus", vec![p.as_arg()])?)? {
            continue;
        }
        let h = curve.make("GetHandle", vec![p.as_arg()])?;
        ensure!(
            h.obj("FitPoint")?.same(p)? && h.obj("Spline")?.same(curve)?,
            "Wrong tangent handle owner"
        );
        let v = h.obj("Tangent")?;
        let mut tangent = vec![v.number("X")?, v.number("Y")?];
        if spatial {
            tangent.push(v.number("Z")?)
        }
        handles.push(FitHandle {
            point: i + 1,
            tangent,
            weight: h.number("Weight")?,
        });
    }
    handles::normalize(handles, points.len(), spatial, method)
}
pub(in crate::modeling) fn verify_handles(
    expected: &[FitHandle],
    actual: &[FitHandle],
) -> Result<()> {
    ensure!(
        expected.len() == actual.len(),
        "Active handle count changed"
    );
    for (a, b) in expected.iter().zip(actual) {
        ensure!(
            a.point == b.point
                && a.tangent.len() == b.tangent.len()
                && a.tangent
                    .iter()
                    .zip(&b.tangent)
                    .all(|(x, y)| (x - y).abs() <= 1e-7)
                && (a.weight - b.weight).abs() <= 1e-7 * a.weight,
            "Handle {} direction, weight or binding changed",
            a.point
        );
    }
    Ok(())
}
pub(in crate::modeling) fn write_handle(
    tg: &Obj,
    curve: &Obj,
    p: &Obj,
    desired: Option<&FitHandle>,
    patch: Option<&FitHandlePatch>,
) -> Result<()> {
    let active = bool::try_from(&curve.call("GetHandleStatus", vec![p.as_arg()])?)?;
    if active != desired.is_some() {
        curve.call(
            "SetHandleStatus",
            vec![p.as_arg(), desired.is_some().into()],
        )?;
    }
    if let Some(value) = desired {
        let handle = curve.make("GetHandle", vec![p.as_arg()])?;
        ensure!(
            handle.obj("FitPoint")?.same(p)? && handle.obj("Spline")?.same(curve)?,
            "Invalid handle owner"
        );
        if !active || patch.is_none_or(|c| c.tangent.is_some()) {
            handle.set_ref("Tangent", &value.vector(tg)?)?;
        }
        if !active || patch.is_none_or(|c| c.weight.is_some() || c.length_mm.is_some()) {
            handle.set("Weight", value.weight)?;
        }
    }
    Ok(())
}
struct Snapshot {
    sketch: Obj,
    curve: Obj,
    points: Vec<Obj>,
    method: FitMethod,
    measured: Measured,
    rules: RuleTable,
    spans: Vec<spans::Span>,
    info: Value,
}
impl Snapshot {
    fn read(x: &Ctx<'_>, name: &str, spatial: bool, index: i32) -> Result<Self> {
        check::label(name)?;
        check::index(index)?;
        let sketch =
            x.c.obj(if spatial { "Sketches3D" } else { "Sketches" })?
                .item(name)?;
        let splines = sketch.obj(spline_collection(spatial))?;
        let curve = splines.item(index)?;
        let n = curve.int("FitPointCount")?;
        ensure!(
            (2..=65).contains(&n),
            "Select a spline with 2-64 fit points"
        );
        let closed = curve.flag("Closed")?;
        let mut points = (1..=n)
            .map(|i| curve.indexed("FitPoint", i))
            .collect::<Result<Vec<_>>>()?;
        // Closed sketches may expose the first object a second time at the end.
        if closed && points[0].same(points.last().unwrap())? {
            points.pop();
        }
        verify_points(&curve, &points, closed)?;
        let coords = points
            .iter()
            .map(|p| point(p, spatial))
            .collect::<Result<Vec<_>>>()?;
        validate_points(&coords, closed)?;
        let method = FitMethod::read(&curve)?;
        let handles = read_handles(&curve, &points, spatial, method)?;
        let measured = Measured::read(&curve.obj("Geometry")?, spatial, &coords, closed, handles)?;
        let keys = points.iter().map(key).collect::<Result<Vec<_>>>()?;
        let (rules, dims) = sketch_constraints(&sketch, spatial)?;
        let signatures = rules
            .iter()
            .map(|(k, (_, v))| (k, v))
            .collect::<BTreeMap<_, _>>();
        let status = curve.int("ConstraintStatus")?;
        let health = sketch.int("HealthStatus")?;
        let construction = curve.flag("Construction")?;
        let eligible = health == 11778 && matches!(status, 51713 | 51714) && !construction;
        let source = json!({"spatial":spatial,"method":method,"closed":closed,"handles":measured.handles,
            "points_mm":coords.iter().map(|p|&p[..if spatial{3}else{2}]).collect::<Vec<_>>()});
        let mut info = json!({"document_id":id(x.d)?,"geometry_version":x.c.text("ModelGeometryVersion")?,
            "sketch":sketch.text("Name")?,"index":index,"spatial":spatial,"fit_point_keys":keys,
            "fit_spline_count":splines.int("Count")?,"source":source,"reference_hash":key(&curve)?,
            "construction":construction,"constraints":rules.len(),"dimensions":dims,
            "constraints_hash":references::hash(&serde_json::to_vec(&signatures)?),
            "geometry":measured.describe(),"sketch_health":health,"constraint_status":status,
            "can_split":eligible});
        let spans = if spatial && !measured.handles.is_empty() {
            let spans = spans::read(&curve, &points, &measured.handles, &rules)?;
            info["handle_lengths_mm"] =
                json!(spans.iter().map(spans::Span::measure).collect::<Vec<_>>());
            info["handle_spans"] = json!(spans);
            info["sketch_key"] = json!(key(&sketch)?);
            spans
        } else {
            vec![]
        };
        info["fingerprint"] = json!(references::hash(&serde_json::to_vec(&info)?));
        Ok(Self {
            sketch,
            curve,
            points,
            method,
            measured,
            rules,
            spans,
            info,
        })
    }
    fn check_source(&self, closed: bool, fingerprint: &Option<String>) -> Result<()> {
        if let Some(fp) = fingerprint {
            ensure!(
                self.info["fingerprint"] == *fp,
                "Stale fit spline fingerprint. Inspect again"
            );
        }
        ensure!(
            self.info["can_split"] == true,
            "Select a healthy non-construction fit spline"
        );
        ensure!(
            closed == self.measured.closed,
            "Fit spline closure mismatch"
        );
        Ok(())
    }
    fn verify_identity(&self, after: &Self, added: usize) -> Result<()> {
        ensure!(
            self.sketch.same(&after.sketch)?
                && self.curve.same(&after.curve)?
                && after.info["can_split"] == true
                && self.method == after.method
                && self.info["reference_hash"] == after.info["reference_hash"]
                && self.info["fit_spline_count"] == after.info["fit_spline_count"]
                && self.info["dimensions"]
                    .as_u64()
                    .context("Missing dimension count")?
                    + added as u64
                    == after.info["dimensions"]
                        .as_u64()
                        .context("Missing new dimension count")?,
            "Source identity, health or dimensions changed"
        );
        Ok(())
    }
    fn prepare(
        &mut self,
        spatial: bool,
        closed: bool,
        fingerprint: &Option<String>,
        stations: &[FitStation],
    ) -> Result<Expansion> {
        self.check_source(closed, fingerprint)?;
        let coords = self
            .points
            .iter()
            .map(|p| point(p, spatial))
            .collect::<Result<Vec<_>>>()?;
        Expansion::resolve(&mut self.measured, &coords, spatial, stations)
    }
    fn verify_rules(
        &self,
        after: &Self,
        owners: &[Obj],
        links: &[Link],
        spatial: bool,
    ) -> Result<()> {
        for (id, (obj, entry)) in &self.rules {
            let (c, v) = after
                .rules
                .get(id)
                .context("Missing original sketch constraint")?;
            ensure!(
                c.same(obj)? && entry == v,
                "Original constraint or dimension changed"
            );
        }
        for link in links {
            let (obj, _) = after
                .rules
                .get(&link.id)
                .context("Missing cut point constraint")?;
            ensure!(
                !self.rules.contains_key(&link.id) && obj.same(&link.constraint)?,
                "Cut constraint was replaced"
            );
            let binding = obj.interface(if spatial {
                Dispatch::CoincidentConstraint3D
            } else {
                Dispatch::CoincidentConstraint
            })?;
            let (a, b) = (binding.obj("EntityOne")?, binding.obj("EntityTwo")?);
            ensure!(
                (a.same(&link.point)? && b.same(&self.curve)?)
                    || (b.same(&link.point)? && a.same(&self.curve)?),
                "Cut point not attached to source"
            );
        }
        for (id, (obj, _)) in &after.rules {
            if self.rules.contains_key(id) || links.iter().any(|l| &l.id == id) {
                continue;
            }
            let binding = match (spatial, obj.int("Type")?) {
                (true, 83955712) => obj.interface(Dispatch::SplineFitPointsConstraint3D)?,
                (false, 83900928) => obj.interface(Dispatch::SplineFitPointConstraint)?,
                _ => bail!("Unexpected new sketch constraint"),
            };
            let owner = binding.obj("Spline")?;
            let mut found = false;
            for c in owners {
                if c.same(&owner)? {
                    found = true;
                    break;
                }
            }
            ensure!(found, "New fit binding outside edited splines");
        }
        Ok(())
    }
    fn verify(&self, after: &Self, children: &[Obj], links: &[Link], spatial: bool) -> Result<()> {
        ensure!(
            self.sketch.same(&after.sketch)? && self.curve.same(&after.curve)?,
            "Source sketch or spline was replaced"
        );
        verify_points(&after.curve, &self.points, self.measured.closed)?;
        for k in [
            "reference_hash",
            "fit_point_keys",
            "source",
            "geometry",
            "dimensions",
        ] {
            ensure!(
                self.info[k] == after.info[k],
                "Source changed during division: {k}"
            );
        }
        self.verify_rules(after, children, links, spatial)?;
        if children.is_empty() {
            ensure!(self.info == after.info, "Fit spline state not restored");
            return Ok(());
        }
        ensure!(
            after.info["construction"] == true
                && after.info["sketch_health"] == 11778
                && matches!(
                    after.info["constraint_status"].as_i64(),
                    Some(51713 | 51714)
                )
                && after.info["fit_spline_count"].as_u64()
                    == self.info["fit_spline_count"]
                        .as_u64()
                        .map(|n| n + children.len() as u64),
            "Unexpected sketch health or retained count"
        );
        Ok(())
    }
}

struct Link {
    id: String,
    point: Obj,
    constraint: Obj,
    index: usize,
}
fn add_point(x: &Ctx<'_>, sketch: &Obj, spatial: bool, coords: P3) -> Result<Obj> {
    let (name, p) = if spatial {
        ("SketchPoints3D", x.p3(coords)?)
    } else {
        ("SketchPoints", x.p2([coords[0], coords[1]])?)
    };
    sketch
        .obj(name)?
        .make("Add", vec![p.as_arg(), false.into()])
}
fn solve(x: &Ctx<'_>, sketch: &Obj) -> Result<()> {
    sketch.call("Solve", vec![])?;
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?,
        "Rebuild failed after refitting"
    );
    Ok(())
}
fn check_location(p: &Obj, target: P3, spatial: bool) -> Result<()> {
    ensure!(
        distance(point(p, spatial)?, target) <= 1e-5,
        "Point moved after solving"
    );
    Ok(())
}
pub fn inspect_fit_spline(a: &Obj, p: ReadFitSpline) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    ensure!(
        !d.flag("RequiresUpdate")?,
        "Update the part before inspecting"
    );
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let version = c.text("ModelGeometryVersion")?;
    let source = Snapshot::read(&x, &p.sketch, p.spatial, p.index)?;
    ensure!(
        version == c.text("ModelGeometryVersion")?,
        "Geometry changed while reading the spline"
    );
    Ok(source.info)
}

impl FitSplit {
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let result = self.apply(x)?;
        ensure!(
            result["analysis"]["within_limits"] == true,
            "Fit split exceeds limits. Deviation upper bound {} mm, turn {} degrees",
            result["analysis"]["max_deviation_upper_mm"],
            result["analysis"]["max_turn_deg"]
        );
        Ok(result)
    }
    fn apply(&self, x: &Ctx<'_>) -> Result<Value> {
        let mut before = Snapshot::read(x, &self.sketch, self.spatial, self.index)?;
        let expansion = before.prepare(
            self.spatial,
            self.closed,
            &self.fingerprint,
            &self.division.stations,
        )?;
        let parts = self.division.parts(before.points.len(), self.closed)?;
        ensure!(
            parts
                .iter()
                .filter(|p| p.keep)
                .all(|p| p.last - p.first < 64),
            "Retained segment exceeds 64 fit points"
        );
        let n = expansion.points.len();
        let mut pool = expansion
            .origins
            .iter()
            .map(|i| i.map(|j| before.points[j].clone()))
            .collect::<Vec<_>>();
        let mut links = vec![];
        let coll = spline_collection(self.spatial);
        let mut children = Vec::new();
        before.curve.set("Construction", true)?;
        for p in parts.iter().filter(|p| p.keep) {
            let points = x.collection()?;
            for i in p.indices(n) {
                if pool[i].is_none() {
                    let q = add_point(x, &before.sketch, self.spatial, expansion.points[i])?;
                    let group = if self.spatial {
                        "GeometricConstraints3D"
                    } else {
                        "GeometricConstraints"
                    };
                    let constraint = before
                        .sketch
                        .obj(group)?
                        .make("AddCoincident", vec![q.as_arg(), before.curve.as_arg()])?;
                    links.push(Link {
                        id: key(&constraint)?,
                        point: q.clone(),
                        constraint,
                        index: i,
                    });
                    pool[i] = Some(q);
                }
                let pt = pool[i].as_ref().context("Missing cut point")?;
                points.call("Add", vec![pt.as_arg()])?;
            }
            let child = before
                .sketch
                .obj(coll)?
                .make("Add", vec![points.as_arg(), before.method.code().into()])?;
            for h in p.handles(&before.measured, &expansion) {
                let i = (p.first + h.point - 1) % n;
                write_handle(
                    &x.a.obj("TransientGeometry")?,
                    &child,
                    pool[i].as_ref().context("Missing fit point")?,
                    Some(&h),
                    None,
                )?;
            }
            children.push(child);
        }
        solve(x, &before.sketch)?;
        let after = Snapshot::read(x, &self.sketch, self.spatial, self.index)?;
        before.verify(&after, &children, &links, self.spatial)?;
        let mut attached = vec![];
        for link in &links {
            check_location(&link.point, expansion.points[link.index], self.spatial)?;
            attached.push(json!({"index":link.index+1,"point_key":key(&link.point)?,"constraint_key":link.id}));
        }
        let all = group(&after.sketch, coll)?;
        let mut retained = vec![];
        let analysis = analyze(&before.measured, &self.division, &expansion, |p| {
            let child = &children[retained.len()];
            let slice = p
                .indices(n)
                .map(|i| pool[i].clone().context("Missing retained point"))
                .collect::<Result<Vec<_>>>()?;
            verify_points(child, &slice, false)?;
            ensure!(
                !child.flag("Construction")?
                    && FitMethod::read(child)? == before.method
                    && matches!(child.int("ConstraintStatus")?, 51713 | 51714),
                "Unexpected fit flags or status"
            );
            let mut index = None;
            for (i, e) in all.iter().enumerate() {
                if child.same(e)? {
                    index = Some(i + 1);
                    break;
                }
            }
            let index = index.context("Retained fit spline missing from sketch")?;
            let pts = slice
                .iter()
                .map(|p| point(p, self.spatial))
                .collect::<Result<Vec<_>>>()?;
            retained.push(
                json!({"piece":p.id,"index":index,"reference_hash":key(child)?,
                "fit_point_keys":slice.iter().map(key).collect::<Result<Vec<_>>>()?}),
            );
            let handles = read_handles(child, &slice, self.spatial, before.method)?;
            verify_handles(&p.handles(&before.measured, &expansion), &handles)?;
            Measured::read(&child.obj("Geometry")?, self.spatial, &pts, false, handles)
        })?;
        let station_binding = (!attached.is_empty()).then(||json!({
            "sketch":self.sketch,"spatial":self.spatial,"index":self.index,
            "source_key":before.info["reference_hash"],"source_points":before.info["fit_point_keys"],
            "division":self.division,"children":retained,"attachments":attached,
            "order":expansion.placed.iter().map(|p|p.input).collect::<Vec<_>>()
        }));
        Ok(
            json!({"sketch":self.sketch,"spatial":self.spatial,"index":self.index,"original_as_construction":true,"station_binding":station_binding,
            "original_reference_hash":before.info["reference_hash"],"retained":retained,"attached_stations":attached,
            "constraints_preserved":before.rules.len(),"dimensions_preserved":before.info["dimensions"],"analysis":analysis}),
        )
    }
}

pub fn probe_fit_split(a: &Obj, p: ProbeFitSplit) -> Result<Value> {
    let job = p.edit;
    job.validate(&mut check::Symbols::external())?;
    trial(
        a,
        p.document_id,
        p.geometry_version,
        &job.sketch,
        job.spatial,
        job.index,
        |x| job.apply(x),
    )
}

pub fn probe_fit_insert(a: &Obj, p: ProbeFitInsert) -> Result<Value> {
    let job = p.edit;
    job.validate(&mut check::Symbols::external())?;
    trial(
        a,
        p.document_id,
        p.geometry_version,
        &job.sketch,
        job.spatial,
        job.index,
        |x| job.apply(x),
    )
}
fn trial(
    a: &Obj,
    document_id: String,
    geometry_version: Option<String>,
    sketch: &str,
    spatial: bool,
    index: i32,
    apply: impl FnOnce(&Ctx<'_>) -> Result<Value>,
) -> Result<Value> {
    let d = target(a, &document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let tm = a.obj("TransactionManager")?;
    let version = c.text("ModelGeometryVersion")?;
    ensure!(
        geometry_version.is_none_or(|v| v == version),
        "Stale geometry version"
    );
    ensure!(
        d.flag("IsModifiable")?
            && !d.flag("RequiresUpdate")?
            && tm.pending_transaction()?.is_none(),
        "Use an idle updated part"
    );
    let dirty = d.flag("Dirty")?;
    let before = Snapshot::read(&x, sketch, spatial, index)?;
    let tx = tm.make(
        "StartTransaction",
        vec![d.as_arg(), "MCP fit spline trial".into()],
    )?;
    let result = apply(&x);
    tx.call("Abort", vec![])
        .context("Fit spline rollback failed. Inspect before continuing")?;
    ensure!(
        tm.pending_transaction()?.is_none()
            && id(&active(a)?)? == document_id
            && d.flag("Dirty")? == dirty
            && !d.flag("RequiresUpdate")?
            && c.text("ModelGeometryVersion")? == version,
        "Part state differs after rollback"
    );
    before.verify(
        &Snapshot::read(&x, sketch, spatial, index)?,
        &[],
        &[],
        spatial,
    )?;
    Ok(match result {
        Ok(r) => {
            json!({"fits":r["analysis"]["within_limits"],"trial":r,"rollback_verified":true,"geometry_version":version})
        }
        Err(e) => {
            json!({"fits":false,"error":format!("{e:#}"),"rollback_verified":true,"geometry_version":version})
        }
    })
}

impl FitInsert {
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let result = self.apply(x)?;
        ensure!(
            result["analysis"]["within_limits"] == true,
            "Fit insertion exceeds limit. Deviation upper bound {} mm",
            result["analysis"]["max_deviation_upper_mm"]
        );
        Ok(result)
    }
    fn apply(&self, x: &Ctx<'_>) -> Result<Value> {
        let mut before = Snapshot::read(x, &self.sketch, self.spatial, self.index)?;
        self.insertion
            .check(Some(before.points.len()), self.closed)?;
        let expansion = before.prepare(
            self.spatial,
            self.closed,
            &self.fingerprint,
            &self.insertion.stations,
        )?;
        let mut points = expansion
            .origins
            .iter()
            .map(|i| i.map(|j| before.points[j].clone()))
            .collect::<Vec<_>>();
        // Reverse curve order keeps the original target indices stable, even
        // with multiple stations inside a single (possibly closing) interval.
        for s in expansion.placed.iter().rev() {
            let p = add_point(x, &before.sketch, self.spatial, expansion.points[s.index])?;
            let added = before.curve.make(
                "InsertFitPoint",
                vec![p.as_arg(), (s.after as i32).into(), false.into()],
            )?;
            ensure!(
                added.same(&p)?,
                "Inventor did not reuse the supplied fit point"
            );
            points[s.index] = Some(p);
        }
        solve(x, &before.sketch)?;
        let after = Snapshot::read(x, &self.sketch, self.spatial, self.index)?;
        before.verify_identity(&after, 0)?;
        before.verify_rules(
            &after,
            std::slice::from_ref(&before.curve),
            &[],
            self.spatial,
        )?;
        let points = points
            .into_iter()
            .collect::<Option<Vec<_>>>()
            .context("Missing inserted point")?;
        verify_points(&after.curve, &points, self.closed)?;
        for (i, p) in points.iter().enumerate() {
            check_location(p, expansion.points[i], self.spatial)?;
            if let Some(j) = expansion.origins[i] {
                ensure!(
                    before.info["fit_point_keys"][j] == after.info["fit_point_keys"][i],
                    "Original point reference changed"
                );
            }
        }
        let expected = handles::remap(&before.measured.handles, expansion.origins.iter().copied());
        verify_handles(&expected, &after.measured.handles)?;
        let analysis = expansion.insertion(
            &before.measured,
            &after.measured,
            self.insertion.max_deviation_mm,
        )?;
        Ok(
            json!({"sketch":self.sketch,"spatial":self.spatial,"index":self.index,"closed":self.closed,
            "reference_hash":before.info["reference_hash"],"fit_point_keys":after.info["fit_point_keys"],
            "constraints_preserved":before.rules.len(),"dimensions_preserved":before.info["dimensions"],
            "analysis":analysis}),
        )
    }
}

pub fn probe_fit_handles(a: &Obj, p: ProbeFitHandles) -> Result<Value> {
    let job = p.edit;
    job.validate(&mut check::Symbols::external())?;
    let d = target(a, &p.document_id, &[PART])?;
    if !d.flag("Dirty")? && !d.text("FullFileName")?.is_empty() {
        return job.saved_trial(a, &d, p.geometry_version.as_deref());
    }
    let mut report = trial(
        a,
        p.document_id,
        p.geometry_version,
        &job.sketch,
        job.spatial,
        job.index,
        |x| job.apply(x),
    )?;
    report["trial_mode"] = json!("active_transaction");
    Ok(report)
}

// The private document has a new ID. Require every other field of the
// reviewed input to match before editing, including the original native keys.
fn same_saved_geometry(original: &Value, copy: &Value) -> bool {
    let mut rebound = copy.clone();
    for field in ["document_id", "fingerprint"] {
        rebound[field] = original[field].clone();
    }
    original == &rebound
}

impl FitHandleEdit {
    // Aborting a 3D handle edit on a clean, saved IPT can set Dirty. Do not
    // touch it until the solver and the deviation check succeed on a copy.
    pub(in crate::modeling) fn preflight(&self, a: &Obj, d: &Obj) -> Result<()> {
        if !self.change.changes.iter().any(|c| c.length_mm.is_some())
            || d.flag("Dirty")?
            || d.text("FullFileName")?.is_empty()
        {
            return Ok(());
        }
        let report = self.saved_trial(a, d, None)?;
        ensure!(
            report["fits"] == true,
            "Handle edit failed preflight or exceeds deviation limit: {}",
            report["error"].as_str().unwrap_or("check max_deviation_mm")
        );
        Ok(())
    }

    fn saved_trial(&self, a: &Obj, d: &Obj, requested: Option<&str>) -> Result<Value> {
        let tm = a.obj("TransactionManager")?;
        ensure!(
            tm.pending_transaction()?.is_none()
                && d.flag("IsModifiable")?
                && !d.flag("RequiresUpdate")?,
            "Use an idle updated part"
        );
        let c = d.obj("ComponentDefinition")?;
        let version = c.text("ModelGeometryVersion")?;
        ensure!(
            requested.is_none_or(|v| v == version),
            "Stale geometry version"
        );
        let original = Ctx { a, d, c: &c };
        let read = |x: &Ctx<'_>| Snapshot::read(x, &self.sketch, self.spatial, self.index);
        let before = read(&original)?;
        before.check_source(self.closed, &self.fingerprint)?;
        let history = isolation::History::read(&tm)?;
        let result = isolation::isolated(a, &tm, d, |doc, root| {
            let x = Ctx { a, d: doc, c: root };
            let snapshot = read(&x)?;
            ensure!(
                same_saved_geometry(&before.info, &snapshot.info),
                "Isolated fit spline differs from reviewed geometry"
            );
            let tx = tm.make(
                "StartTransaction",
                vec![doc.as_arg(), "MCP isolated handle trial".into()],
            )?;
            let edit = self.apply_reviewed(&x, snapshot);
            tx.call("Abort", vec![])
                .context("Failed to cancel isolated handle trial")?;
            Ok(match edit {
                Ok(r) => json!({"fits":r["analysis"]["within_limits"],"trial":r}),
                Err(e) => json!({"fits":false,"error":format!("{e:#}")}),
            })
        });
        ensure!(
            tm.pending_transaction()?.is_none()
                && active(a)?.same(d)?
                && !d.flag("Dirty")?
                && !d.flag("RequiresUpdate")?
                && c.text("ModelGeometryVersion")? == version
                && history == isolation::History::read(&tm)?,
            "Part or history changed after isolated handle trial"
        );
        before.verify(&read(&original)?, &[], &[], self.spatial)?;
        let mut report = result?;
        report["trial_mode"] = json!("isolated_copy");
        report["history_verified"] = json!(true);
        report["rollback_verified"] = json!(true);
        report["geometry_version"] = json!(version);
        Ok(report)
    }
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let result = self.apply(x)?;
        ensure!(
            result["analysis"]["within_limits"] == true,
            "Handle edit exceeds deviation limit. Upper bound {} mm",
            result["analysis"]["max_deviation_upper_mm"]
        );
        Ok(result)
    }
    fn apply(&self, x: &Ctx<'_>) -> Result<Value> {
        let before = Snapshot::read(x, &self.sketch, self.spatial, self.index)?;
        before.check_source(self.closed, &self.fingerprint)?;
        self.apply_reviewed(x, before)
    }
    fn apply_reviewed(&self, x: &Ctx<'_>, mut before: Snapshot) -> Result<Value> {
        let lengths = before
            .spans
            .iter()
            .map(spans::Span::measure)
            .collect::<Vec<_>>();
        let sizing = self.change.changes.iter().any(|c| c.length_mm.is_some());
        let desired = self.change.resolve_lengths(
            &before.measured.handles,
            before.points.len(),
            self.spatial,
            before.method,
            if sizing { &lengths } else { &[] },
        )?;
        spans::prepare(&before, &self.change)?;
        let coords = before
            .points
            .iter()
            .map(|p| point(p, self.spatial))
            .collect::<Result<Vec<_>>>()?;
        let tg = x.a.obj("TransientGeometry")?;
        for c in &self.change.changes {
            let state = desired.iter().find(|h| h.point == c.point);
            write_handle(
                &tg,
                &before.curve,
                &before.points[c.point - 1],
                state,
                Some(c),
            )?;
        }
        let added = spans::add_references(&before, &self.change)?;
        solve(x, &before.sketch)?;
        let mut after = Snapshot::read(x, &self.sketch, self.spatial, self.index)?;
        before.verify_identity(&after, added.len())?;
        spans::verify(&mut before, &mut after, &self.change, &added)?;
        before.verify_rules(&after, &[], &[], self.spatial)?;
        verify_points(&after.curve, &before.points, self.closed)?;
        ensure!(
            before.info["fit_point_keys"] == after.info["fit_point_keys"],
            "Changed fit point references"
        );
        for (p, q) in after.points.iter().zip(coords) {
            check_location(p, q, self.spatial)?;
        }
        verify_handles(&desired, &after.measured.handles)?;
        let mut analysis = self.change.analysis(&before.measured, &after.measured)?;
        if sizing {
            analysis["length_targets"] = self.change.length_targets(&lengths, &desired)?;
            analysis["handle_spans"] = after.info["handle_spans"].clone();
            analysis["references_added"] = json!(added.len());
            analysis["sketch_key"] = after.info["sketch_key"].clone();
        }
        Ok(
            json!({"sketch":self.sketch,"spatial":self.spatial,"index":self.index,"closed":self.closed,
            "reference_hash":before.info["reference_hash"],"fit_point_keys":after.info["fit_point_keys"],
            "constraints_preserved":before.rules.len(),"dimensions_preserved":before.info["dimensions"],
            "analysis":analysis}),
        )
    }
}

#[cfg(test)]
mod copy_checks {
    use super::*;

    #[test]
    fn isolated_handle_trial_rebinds_only_document_and_review_id() {
        let a = json!({"document_id":"original","fingerprint":"a","geometry_version":"v1",
            "handle_spans":[{"point":2,"length_mm":8,"start_key":"a1","dimensions":[{"driven":true}]}]});
        let mut b = a.clone();
        b["document_id"] = json!("copy");
        b["fingerprint"] = json!("b");
        assert!(same_saved_geometry(&a, &b));
        for field in [
            "/geometry_version",
            "/handle_spans/0/start_key",
            "/handle_spans/0/length_mm",
            "/handle_spans/0/dimensions/0/driven",
        ] {
            let mut changed = b.clone();
            *changed.pointer_mut(field).unwrap() = Value::Null;
            assert!(!same_saved_geometry(&a, &changed));
        }
    }
}
