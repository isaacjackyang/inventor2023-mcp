//! Assembly-level cosmetic threads on existing unbroken walls.
//! The selector, local edge, exact workbook row and assembly state all
//! participate in the live review fingerprint.
use super::*;
const EPS: f64 = 1e-5;
request!(AssemblyThreadPlan {
    source: AssemblySource,
    thread: WallSpec
});
request!(AssemblyThread {
    document_id: String,
    thread: WallSpec,
    fingerprint: String
});

#[derive(Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WallSpec {
    name: String,
    occurrence: OccPath,
    body: i32,
    face: i32,
    /// Local circular edge 1 or 2, matching the order of ends_mm.
    start_edge: usize,
    geometry_version: String,
    internal: bool,
    /// Exact worksheet and designation from inventor_fastener_catalog.
    standard: String,
    designation: String,
    /// Required for straight threads. Omit on a cone.
    class: Option<String>,
    tapered: Option<bool>,
    left_handed: Option<bool>,
    /// Optional axial offset from the start edge. Requires depth_mm.
    offset_mm: Option<f64>,
    /// Axial thread depth after offset. Omit for full length.
    depth_mm: Option<f64>,
}

#[derive(Serialize, Debug)]
pub(in crate::modeling::volumes::machining) struct Wall {
    pub(in crate::modeling::volumes::machining) inward: bool,
    pub(in crate::modeling::volumes::machining) ends_mm: [P3; 2],
    pub(in crate::modeling::volumes::machining) diameters_mm: [f64; 2],
    pub(in crate::modeling::volumes::machining) length_mm: f64,
    pub(in crate::modeling::volumes::machining) included_deg: Option<f64>,
}
impl Wall {
    pub(in crate::modeling::volumes::machining) fn read(f: &Obj) -> Result<Self> {
        let ty = f.int("SurfaceType")?;
        if ty == 5891 {
            let b = thread_fit::Band::read(f)?;
            return Ok(Self {
                inward: b.inward,
                ends_mm: b.ends_mm,
                diameters_mm: [b.diameter_mm; 2],
                length_mm: b.length_mm,
                included_deg: None,
            });
        }
        ensure!(ty == 5893, "Select an uninterrupted cylinder or cone");
        let geom = f.obj("Geometry")?;
        let base = xyz(&geom.obj("BasePoint")?)?;
        let axis = unit(inspect::vector(&geom.obj("AxisVector")?)?)?;
        let edges = f.obj("Edges")?;
        ensure!(
            edges.int("Count")? == 2,
            "Select a complete conical frustum with two end circles"
        );
        let mut ends_mm = [[0.; 3]; 2];
        let mut diameters_mm = [0.; 2];
        for i in 0..2 {
            let e = edges.item(i as i32 + 1)?;
            ensure!(
                e.int("GeometryType")? == 5124,
                "Cone has a partial circular edge"
            );
            let g = e.obj("Geometry")?;
            ends_mm[i] = xyz(&g.obj("Center")?)?;
            ensure!(
                select::norm(cross(sub(ends_mm[i], base), axis)) < EPS,
                "Non-coaxial cone boundary"
            );
            diameters_mm[i] = g.number("Radius")? * 20.;
            positive(diameters_mm[i])?;
        }
        let length_mm = select::distance(ends_mm[0], ends_mm[1]);
        positive(length_mm)?;
        let dr = (diameters_mm[1] - diameters_mm[0]).abs() / 2.;
        let angle = 2. * dr.atan2(length_mm).to_degrees();
        let area =
            std::f64::consts::PI * (diameters_mm[0] + diameters_mm[1]) * 0.5 * length_mm.hypot(dr);
        ensure!(
            (angle - 2. * geom.number("HalfAngle")?.abs().to_degrees()).abs() < EPS
                && (area - f.obj("Evaluator")?.number("Area")? * 100.).abs() <= area.max(1.) * 1e-6,
            "Truncated or interrupted cone"
        );
        Ok(Self {
            inward: select::radial_inward(f)?,
            ends_mm,
            diameters_mm,
            length_mm,
            included_deg: Some(angle),
        })
    }
    fn same(&self, other: &Self) -> bool {
        self.inward == other.inward
            && self.included_deg.is_some() == other.included_deg.is_some()
            && (0..2).any(|i| {
                (0..2).all(|j| {
                    select::distance(self.ends_mm[j], other.ends_mm[i ^ j]) < EPS
                        && (self.diameters_mm[j] - other.diameters_mm[i ^ j]).abs() < EPS
                })
            })
    }
}

#[derive(Serialize)]
struct Run {
    direction: P3,
    start_mm: P3,
    end_mm: P3,
    offset_mm: f64,
    depth_mm: f64,
    pitches: f64,
    right_handed: bool,
    full_depth: bool,
    model_diameter_matches: bool,
    gauge_diameter_mm: Option<f64>,
    table: catalog::WallThread,
}
impl WallSpec {
    fn face(&self, c: &Obj) -> Result<Obj> {
        check::label(&self.name)?;
        check::index(self.face)?;
        ensure!(
            (1..=2).contains(&self.start_edge),
            "Use local start_edge 1 or 2"
        );
        ensure!(
            c.text("ModelGeometryVersion")? == self.geometry_version,
            "Stale face index. Refresh assembly_cut_faces"
        );
        face::faces(c, &self.occurrence, self.body)?.item(self.face)
    }
    fn run(&self, w: &Wall) -> Result<Run> {
        let tapered = self.tapered.unwrap_or(false);
        ensure!(
            self.internal == w.inward,
            "Thread side does not match the selected wall"
        );
        ensure!(
            tapered == w.included_deg.is_some(),
            "Tapered threads need a cone, straight threads need a cylinder"
        );
        ensure!(
            (1..=2).contains(&self.start_edge),
            "Expected one of two end edges"
        );
        let i = self.start_edge - 1;
        let direction = unit(sub(w.ends_mm[1 - i], w.ends_mm[i]))?;
        let offset = self.offset_mm.unwrap_or(0.);
        let depth = self.depth_mm.unwrap_or(w.length_mm);
        positive(depth)?;
        ensure!(
            offset >= 0. && (offset == 0. || self.depth_mm.is_some()),
            "Nonnegative thread offset needs explicit depth_mm when nonzero"
        );
        ensure!(
            offset + depth <= w.length_mm + 1e-7,
            "Offset and depth exceed the axial wall length"
        );
        let table = catalog::wall_thread(
            &self.standard,
            &self.designation,
            self.class.as_deref(),
            self.internal,
            tapered,
        )?;
        let d = w.diameters_mm[i];
        let mut gauge = None;
        let matches = if let Some(angle) = w.included_deg {
            ensure!(
                (angle - table.taper_deg.context("No taper angle")?).abs() < 0.001,
                "Selected cone angle differs from the table"
            );
            let slope = (w.diameters_mm[1 - i] - d) / w.length_mm;
            ensure!(
                (slope < 0.) == self.internal,
                "Select the large end of a bore or small end of a shaft for tapered threads"
            );
            // Diameter at the reference plane measured from the small
            // external end. The internal mouth is the gauge plane.
            let distance = if self.internal {
                0.
            } else {
                table.gauge_distance_mm.context("Missing gauge length")?
            };
            let current = d + (offset + distance) * slope;
            gauge = Some(current);
            (current - table.gauge_pitch_mm.context("Missing gauge diameter")?).abs()
                <= table.thread_height_mm.context("Missing thread height")? + EPS
        } else {
            table
                .model_ranges_mm
                .iter()
                .any(|[lo, hi]| d >= lo - EPS && d <= hi + EPS)
                || table
                    .reference_diameters_mm
                    .iter()
                    .any(|r| (r - d).abs() <= EPS)
        };
        let start_mm = add(w.ends_mm[i], mul(direction, offset));
        Ok(Run {
            direction,
            start_mm,
            end_mm: add(start_mm, mul(direction, depth)),
            offset_mm: offset,
            depth_mm: depth,
            pitches: depth / table.pitch_mm,
            right_handed: !self.left_handed.unwrap_or(false),
            full_depth: self.depth_mm.is_none(),
            model_diameter_matches: matches,
            gauge_diameter_mm: gauge,
            table,
        })
    }
}

struct Review {
    wall: Wall,
    run: Run,
    before: Option<Snapshot>,
    report: Value,
}
fn plan(c: &Obj, t: &WallSpec, id: Option<&str>) -> Result<Review> {
    let wall = Wall::read(&t.face(c)?)?;
    let run = t.run(&wall)?;
    let mut report = json!({"thread":t,"wall":wall,"run":run,"document_id":id,"can_apply":id.is_some() && run.model_diameter_matches,
        "scope":"Cosmetic thread on one complete wall. The catalog comparison screens model diameter only. No thread tolerance, sealing, compatibility or strength certification."});
    let before = if id.is_some() {
        let snapshot = Snapshot::read(c)?;
        ensure!(
            snapshot.volumes.contains_key(&t.occurrence),
            "Selected occurrence is missing"
        );
        report["assembly_sha256"] = json!(snapshot.hash()?);
        report["thread_count"] = json!(c.obj("Features")?.obj("ThreadFeatures")?.int("Count")?);
        report["fingerprint"] = json!(references::hash(&serde_json::to_vec(&report)?));
        Some(snapshot)
    } else {
        None
    };
    ensure!(
        c.text("ModelGeometryVersion")? == t.geometry_version,
        "Assembly changed during review"
    );
    Ok(Review {
        wall,
        run,
        before,
        report,
    })
}
pub fn assembly_thread_plan(p: AssemblyThreadPlan) -> Result<Value> {
    if let Some(key) = &p.source.document_id {
        let d = target(&connect()?, key, &[ASSEMBLY])?;
        ensure!(
            !d.flag("RequiresUpdate")?,
            "Update the assembly before preview"
        );
    }
    p.source
        .read(|c| Ok(plan(c, &p.thread, p.source.document_id.as_deref())?.report))
}
fn reviewed_thread(d: &Obj, c: &Obj, p: &AssemblyThread) -> Result<Review> {
    ensure!(!d.flag("RequiresUpdate")?, "Update before threading");
    let r = plan(c, &p.thread, Some(&p.document_id))?;
    ensure!(
        r.report["fingerprint"] == p.fingerprint,
        "Stale thread plan. Review assembly_thread_plan again"
    );
    ensure!(
        r.run.model_diameter_matches,
        "Selected diameter does not match the thread catalog"
    );
    Ok(r)
}
pub fn assembly_thread_trial(a: &Obj, p: AssemblyThread) -> Result<Value> {
    trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| reviewed_thread(d, c, &p),
        |x, r| create(x, &p.thread, r),
    )
}
pub fn assembly_thread(a: &Obj, p: AssemblyThread) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    transaction(a, &d, "MCP assembly thread", || {
        let r = reviewed_thread(&d, &c, &p)?;
        create(&Ctx { a, d: &d, c: &c }, &p.thread, r)
    })
}
fn create(x: &Ctx<'_>, t: &WallSpec, r: Review) -> Result<Value> {
    let c = x.c;
    let before = r.before.context("Expected an active assembly")?;
    let face = t.face(c)?;
    let edge = face.obj("Edges")?.item(t.start_edge as i32)?;
    let threads = c.obj("Features")?.obj("ThreadFeatures")?;
    let count = threads.int("Count")?;
    let run = &r.run;
    let mut keys = vec![
        t.internal.into(),
        run.right_handed.into(),
        t.standard.as_str().into(),
        t.designation.as_str().into(),
    ];
    let method = if let Some(class) = &t.class {
        keys.push(class.as_str().into());
        "CreateStandardThreadInfo"
    } else {
        "CreateTaperedThreadInfo"
    };
    let spec = threads.make(method, keys)?;
    let mut args = vec![
        face.as_arg(),
        edge.as_arg(),
        spec.as_arg(),
        false.into(),
        run.full_depth.into(),
    ];
    if !run.full_depth {
        // A raw double is rounded through the document's display units.
        // Millimetre expressions preserve the specified axial interval in inch IAMs.
        args.push(V::from(format!("{} mm", run.depth_mm).as_str()));
        args.push(V::from(format!("{} mm", run.offset_mm).as_str()));
    }
    let feature = threads.make("Add", args)?;
    feature.set("Name", t.name.as_str())?;
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?
            && threads.int("Count")? == count + 1,
        "Assembly thread did not recompute"
    );
    let health = verify_participation(&feature, &BTreeSet::from([t.occurrence.clone()]), &t.name)?;
    // The kernel can orient a wall opposite the requested start edge.
    // Always compare the native direction in assembly coordinates.
    let first = feature.obj("ThreadInfo")?;
    let reverse = dot(
        unit(inspect::vector(&first.obj("ThreadDirection")?)?)?,
        run.direction,
    ) < 0.;
    if reverse {
        feature.set("DirectionReversed", true)?;
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
                && !x.d.flag("RequiresUpdate")?,
            "Could not reverse thread direction"
        );
        verify_participation(&feature, &BTreeSet::from([t.occurrence.clone()]), &t.name)?;
    }
    let info = feature.obj("ThreadInfo")?;
    let metric = info.flag("Metric")?;
    let pitch = info.number("Pitch")? * if metric { 1. } else { 25.4 };
    ensure!(
        (info.text("ThreadTypeIdentifier")? == t.standard
            || info.text("ThreadType")? == t.standard)
            && info.text("ThreadDesignation")? == t.designation
            && metric == run.table.metric
            && info.flag("RightHanded")? == run.right_handed
            && info.flag("Internal")? == t.internal
            && (pitch - run.table.pitch_mm).abs() < EPS
            && feature.flag("FullDepth")? == run.full_depth
            && feature.flag("DirectionReversed")? == reverse,
        "Thread specification or direction changed"
    );
    if let Some(class) = &t.class {
        ensure!(
            info.text("Class")? == *class,
            "Native thread class mismatch"
        );
    }
    if !run.full_depth {
        let depth = feature.obj("ThreadDepth")?.number("Value")? * 10.;
        let offset = feature
            .optional("ThreadOffset")?
            .map(|v| v.number("Value"))
            .transpose()?
            .unwrap_or_default()
            * 10.;
        ensure!(
            (depth - run.depth_mm).abs() < EPS && (offset - run.offset_mm).abs() < EPS,
            "Native thread depth or offset mismatch"
        );
    }
    let bases = info.obj("ThreadBasePoints")?;
    ensure!(bases.int("Count")? == 1, "Expected one thread origin");
    let base = xyz(&bases.item(1)?)?;
    ensure!(
        select::distance(base, run.start_mm) < EPS,
        "Native thread base moved"
    );
    let faces = feature.obj("ThreadedFace")?;
    let edges = feature.obj("StartEdge")?;
    ensure!(
        faces.int("Count")? == 1 && edges.int("Count")? == 1,
        "Ambiguous threaded wall or start edge"
    );
    let wall = Wall::read(&faces.item(1)?)?;
    let center = xyz(&edges.item(1)?.obj("Geometry")?.obj("Center")?)?;
    let dir = unit(inspect::vector(&info.obj("ThreadDirection")?)?)?;
    ensure!(
        wall.same(&r.wall)
            && select::distance(center, r.wall.ends_mm[t.start_edge - 1]) < EPS
            && dot(dir, run.direction) > 1. - 1e-8,
        "Native threaded wall, start edge or axis changed"
    );
    before.verify(&Snapshot::read(c)?)?;
    Ok(
        json!({"feature":t.name,"health":health,"participant":t.occurrence,"run":run,"wall":wall,"verified_base_mm":base,"direction_reversed":reverse,"verified_pitch_mm":pitch,"verified_axis":dir,"verified_start_edge_mm":center,
        "unchanged_part_volumes":before.volumes.len(),"geometry_version":c.text("ModelGeometryVersion")?}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    #[ignore = "Inventor 2023 thread.xls"]
    fn tapered_internal_and_external_reference_planes() -> Result<()> {
        for internal in [true, false] {
            let mut spec: WallSpec = serde_json::from_value(
                json!({"name":"Pipe","occurrence":"A:1","body":1,"face":1,"geometry_version":"test",
                "start_edge":1,"standard":"NPT","designation":"1/16","internal":internal,"tapered":true}),
            )?;
            let (a, b) = if internal {
                (0.28118, 0.27118)
            } else {
                (0.27118, 0.28118)
            };
            let mut w = Wall {
                inward: internal,
                ends_mm: [[0., 0., 0.], [0., 0., 4.064]],
                diameters_mm: [a * 25.4, b * 25.4],
                length_mm: 4.064,
                included_deg: Some(2. * (1_f64 / 32.).atan().to_degrees()),
            };
            let v = spec.run(&w)?;
            assert!(v.model_diameter_matches);
            assert!((v.gauge_diameter_mm.unwrap() - 0.28118 * 25.4).abs() < EPS);
            assert!((v.pitches - 4.32).abs() < EPS);
            spec.start_edge = 2;
            assert!(spec.run(&w).is_err());
            w.ends_mm.reverse();
            w.diameters_mm.reverse();
            assert_eq!(spec.run(&w)?.start_mm, [0.; 3]);
            w.diameters_mm = w.diameters_mm.map(|d| d + 2.);
            assert!(!spec.run(&w)?.model_diameter_matches);
            w.included_deg = Some(90.);
            assert!(spec.run(&w).is_err());
        }
        Ok(())
    }
    #[test]
    #[ignore = "Inventor 2023 thread.xls"]
    fn one_sided_taper_sheets_and_inch_pitch() -> Result<()> {
        for (sheet, designation, internal) in [
            ("DIN Pipe Taper", "R 1/16", false),
            ("DIN Pipe Taper Internal", "Rc 1/16", true),
        ] {
            let t = catalog::wall_thread(sheet, designation, None, internal, true)?;
            assert!((t.pitch_mm - 0.9071).abs() < EPS);
            assert!(catalog::wall_thread(sheet, designation, None, !internal, true).is_err());
        }
        let t = catalog::wall_thread(
            "ANSI Unified Screw Threads",
            "30-318 UNM",
            Some("2A"),
            false,
            false,
        )?;
        assert!((t.pitch_mm - 25.4 / 318.).abs() < EPS);
        assert!(
            catalog::wall_thread(
                "ANSI Unified Screw Threads",
                "30-318 UNM",
                Some("2A"),
                true,
                false
            )
            .is_err()
        );
        Ok(())
    }
}
