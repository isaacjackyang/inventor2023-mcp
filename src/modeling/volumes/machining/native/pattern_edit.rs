//! In-place IAM pattern edits. Read parameters and sketch points afresh,
//! then verify every native transform against the proposed layout.
use super::super::route;
use super::pattern::{ADJUST, same_parent};
use super::*;
mod clearance;
pub use clearance::{HoleClearance, assembly_hole_clearance};
mod guide;
mod guide_path;
mod helix;
pub use guide_path::{GuidePath, PathFrames, assembly_path_frames};
mod locators;
mod nested;
mod rebind;
mod seed;
pub use locators::{LocatorPlan, assembly_locator_plan};
use seed::Seed;
const EPS: f64 = 1e-5;
request!(PatternReview{
    document_id:String,
    target:Target,
    /// Omit to inspect without proposing a change.
    change:Option<Change>
});
request!(PatternEdit {
    document_id: String,
    target: Target,
    change: Change,
    fingerprint: String
});
#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
pub struct Target {
    pub pattern: String,
    /// Parent hole name, or parent pattern name when inner_kind is set.
    pub seed: String,
    pub kind: Family,
    /// Select a pattern of a single-hole pattern. Both names refer to native IAM features.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inner_kind: Option<Family>,
}
#[derive(Serialize, Deserialize, JsonSchema, PartialEq, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum Family {
    Rectangular,
    Circular,
    Sketch,
}
fn is_pattern(ty: i32) -> bool {
    matches!(ty, 83913728 | 83909632 | 84051712)
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Change {
    /// Drive the parent bore diameter in mm. Recess diameter and depth or angle stay fixed.
    pub seed_diameter_mm: Option<f64>,
    /// Require more than this material web (0..100000 mm plus 0.00001 mm tolerance)
    /// within the pattern and to other coplanar IAM openings on shared participants.
    /// Specifying it includes suppressed stations, even for plain holes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub minimum_web_mm: Option<f64>,
    /// Replace the full set of suppressed one-based layout indices. Required if counts change.
    pub suppress: Option<Vec<usize>>,
    /// For a nested target only. Suppress these inner elements in every row, including the original.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inner_suppress: Option<Vec<usize>>,
    pub layout: Option<LayoutChange>,
    /// Explicitly replace a pattern at its history position to use an existing earlier seed.
    /// Cannot be combined with layout or diameter edits.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rebind: Option<rebind::Rebind>,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum LayoutChange {
    /// Keep the existing axes. Omit parameters to retain them.
    Rectangular {
        columns: Option<usize>,
        rows: Option<usize>,
        column_spacing_mm: Option<f64>,
        row_spacing_mm: Option<f64>,
    },
    /// Angular step magnitude. Native rotation direction is retained.
    Circular {
        count: Option<usize>,
        step_deg: Option<f64>,
    },
    /// Keep the existing grounded base point, plane and sketch.
    /// Path positions are relative to its first station in the supplied XY frame.
    AlongCurve {
        path: route::Route,
        direction: P3,
        x_direction: P3,
        /// For each new station, its old one-based sketch point or 0 to add.
        /// Required to resize. Unlisted points are deleted. Base 1 stays first.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        point_sources: Option<Vec<usize>>,
    },
    /// Persist an independent planar IAM sketch guide. Keep the first station at the seed.
    SketchGuide {
        guide: guide_path::GuidePath,
        /// Old one-based point numbers per station. 0 adds. Required when resizing.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        point_sources: Option<Vec<usize>>,
    },
    /// Re-read the linked curves and update positions with the stored station mapping.
    RefreshGuide {},
    /// Remove the MCP link only and retain every point.
    DetachGuide {},
    /// Absolute assembly XYZ positions in mm. First point must equal the existing base.
    SketchPoints {
        points_mm: Vec<P3>,
        /// Old one-based point numbers per station, 0 adds. Omitted old points are deleted.
        point_sources: Option<Vec<usize>>,
    },
}

use super::feature_key as key;
fn mask(ids: &[usize], n: usize) -> Result<Vec<bool>> {
    let mut flags = vec![false; n];
    for &i in ids {
        ensure!(
            (2..=n).contains(&i) && !flags[i - 1],
            "Invalid or duplicate suppressed element {i}"
        );
        flags[i - 1] = true;
    }
    ensure!(n > ids.len() + 1, "At least one copy must remain active");
    Ok(flags)
}
#[derive(Clone, Copy)]
enum Units {
    Length,
    Count,
    Angle,
}
struct Driver {
    name: &'static str,
    param: Obj,
    current: f64,
    next: f64,
    units: Units,
    expression: String,
}
impl Driver {
    fn read(obj: &Obj, name: &'static str, units: Units, to: Option<f64>) -> Result<Self> {
        let param = obj.obj(name)?;
        let v = param.number("Value")?;
        let expression = param.text("Expression")?;
        let current = match units {
            Units::Length => v * 10.,
            Units::Angle => v.to_degrees(),
            Units::Count => v,
        };
        let next = to.unwrap_or(current);
        positive(next)?;
        let driver = Self {
            name,
            param,
            current,
            next,
            units,
            expression,
        };
        if to.is_some() {
            driver.independent()?;
        }
        Ok(driver)
    }
    fn independent(&self) -> Result<()> {
        let lower = self.expression.trim().to_lowercase();
        let value = match self.units {
            Units::Angle => crate::modeling::revolution::literal(&lower),
            Units::Length => ["mm", "cm", "in", "ft", "m", "公釐", "英吋"]
                .iter()
                .find_map(|s| lower.strip_suffix(s))
                .unwrap_or(&lower)
                .trim()
                .replace(',', ".")
                .parse::<f64>()
                .is_ok_and(|v| v > 0. && v.is_finite()),
            Units::Count => lower
                .strip_suffix("ul")
                .unwrap_or(&lower)
                .trim()
                .parse::<usize>()
                .is_ok(),
        };
        ensure!(
            value && self.param.obj("DrivenBy")?.int("Count")? == 0,
            "{} is linked or formula driven",
            self.name
        );
        Ok(())
    }
    fn update(&self) -> Result<()> {
        if (self.next - self.current).abs() > 1e-9 {
            let val = match self.units {
                Units::Length => format!("{} mm", self.next),
                Units::Count => format!("{} ul", self.next),
                Units::Angle => format!("{} deg", self.next),
            };
            self.param.set("Expression", val.as_str())?;
        }
        Ok(())
    }
}
#[derive(Clone, Serialize, Debug)]
struct Pose3 {
    shift: P3,
    rotation: [P3; 3],
}
impl Pose3 {
    fn translated(shift: P3) -> Self {
        Self {
            shift,
            rotation: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        }
    }
    fn rotate(&self, p: P3) -> P3 {
        self.rotation.map(|r| dot(r, p))
    }
    fn point(&self, p: P3) -> P3 {
        add(self.shift, self.rotate(p))
    }
    fn around(origin: P3, axis: P3, angle: f64) -> Self {
        let (s, c) = angle.sin_cos();
        let rotate = |p| {
            add(
                add(mul(p, c), mul(cross(axis, p), s)),
                mul(axis, dot(axis, p) * (1. - c)),
            )
        };
        let columns = Self::translated([0.; 3]).rotation.map(rotate);
        Self {
            shift: sub(origin, rotate(origin)),
            rotation: std::array::from_fn(|i| columns.map(|q| q[i])),
        }
    }
    fn same(&self, v: &Self) -> bool {
        select::distance(self.shift, v.shift) < EPS
            && self
                .rotation
                .iter()
                .zip(v.rotation)
                .all(|(&a, b)| select::distance(a, b) < 1e-8)
    }
}
fn line(obj: &Obj, name: &str, dir: &str) -> Result<(P3, P3)> {
    let l = obj.obj(name)?.obj("Line")?;
    let axis = unit(inspect::vector(&l.obj("Direction")?)?)?;
    Ok((
        xyz(&l.obj("RootPoint")?)?,
        if obj.flag(dir)? { axis } else { mul(axis, -1.) },
    ))
}
fn grid(x: P3, y: P3, values: &[f64]) -> Result<Vec<Pose3>> {
    let n = values[0] as usize;
    let rows = if values.len() > 2 {
        values[2] as usize
    } else {
        1
    };
    ensure!(
        (2..=64).contains(&n) && (1..=64 / n).contains(&rows),
        "Use 2-64 columns and at most 64 total elements"
    );
    let dy = values.get(3).copied().unwrap_or_default();
    Ok((0..n * rows)
        .map(|i| {
            Pose3::translated(add(
                mul(x, values[1] * (i % n) as f64),
                mul(y, dy * (i / n) as f64),
            ))
        })
        .collect())
}
fn ring(origin: P3, axis: P3, values: &[f64]) -> Result<Vec<Pose3>> {
    let n = values[0] as usize;
    ensure!(
        (2..=64).contains(&n) && values[1] * ((n - 1) as f64) < 360. - 1e-6,
        "Use 2-64 elements spanning less than a full turn"
    );
    Ok((0..n)
        .map(|i| Pose3::around(origin, axis, (i as f64 * values[1]).to_radians()))
        .collect())
}
struct MovePoint {
    point: Obj,
    old: P3,
    new: P3,
    uv: Obj,
}
struct Placement {
    guide: Option<guide::Link>,
    drivers: Vec<Driver>,
    edits: Option<locators::Edits>,
    old: Vec<Pose3>,
    new: Vec<Pose3>,
    keys: Value,
    path: Value,
}
fn positions(x: &Ctx<'_>, f: &Obj, kind: Family, spec: Option<&LayoutChange>) -> Result<Placement> {
    let mut drivers = vec![];
    let mut edits = None;
    let mut guide = None;
    let mut path = Value::Null;
    let mut keys = json!({});
    let (old, new) = match kind {
        Family::Rectangular => {
            let (cols, rows, dx, dy) = match spec {
                Some(LayoutChange::Rectangular {
                    columns,
                    rows,
                    column_spacing_mm,
                    row_spacing_mm,
                }) => (*columns, *rows, *column_spacing_mm, *row_spacing_mm),
                None => (None, None, None, None),
                _ => bail!("Expected a rectangular edit"),
            };
            ensure!(
                !f.flag("XDirectionMidPlanePattern")? && f.int("XDirectionSpacingType")? == 33537,
                "Use a one-sided spacing pattern"
            );
            let (_, a) = line(f, "XDirectionEntity", "NaturalXDirection")?;
            keys["x_axis"] = json!(key(&f.obj("XDirectionEntity")?)?);
            drivers.push(Driver::read(
                f,
                "XCount",
                Units::Count,
                cols.map(|n| n as f64),
            )?);
            drivers.push(Driver::read(f, "XSpacing", Units::Length, dx)?);
            let mut b = [0.; 3];
            if let Some(dir) = f.optional("YDirectionEntity")? {
                ensure!(
                    !f.flag("YDirectionMidPlanePattern")?
                        && f.int("YDirectionSpacingType")? == 33537,
                    "Use a one-sided spacing pattern"
                );
                b = line(f, "YDirectionEntity", "NaturalYDirection")?.1;
                keys["y_axis"] = json!(key(&dir)?);
                drivers.push(Driver::read(
                    f,
                    "YCount",
                    Units::Count,
                    rows.map(|n| n as f64),
                )?);
                drivers.push(Driver::read(f, "YSpacing", Units::Length, dy)?);
                ensure!(
                    drivers[2].next >= 2.,
                    "Retain at least two rows on two-axis grids"
                );
            } else {
                ensure!(
                    rows.is_none() && dy.is_none(),
                    "Single-axis grid has no row driver"
                )
            }
            (
                grid(a, b, &drivers.iter().map(|d| d.current).collect::<Vec<_>>())?,
                grid(a, b, &drivers.iter().map(|d| d.next).collect::<Vec<_>>())?,
            )
        }
        Family::Circular => {
            let (n, step) = match spec {
                Some(LayoutChange::Circular { count, step_deg }) => (*count, *step_deg),
                None => (None, None),
                _ => bail!("Expected a circular edit"),
            };
            ensure!(
                !f.flag("FitWithinAngle")? && !f.flag("MidPlanePattern")?,
                "Expected one-sided incremental angle"
            );
            let (origin, axis) = line(f, "AxisEntity", "NaturalAxisDirection")?;
            keys["axis"] = json!(key(&f.obj("AxisEntity")?)?);
            drivers.push(Driver::read(f, "Count", Units::Count, n.map(|n| n as f64))?);
            drivers.push(Driver::read(f, "Angle", Units::Angle, step)?);
            (
                ring(origin, axis, &[drivers[0].current, drivers[1].current])?,
                ring(origin, axis, &[drivers[0].next, drivers[1].next])?,
            )
        }

        Family::Sketch => {
            let def = f.obj("Definition")?;
            let sketch = def.obj("Sketch")?;
            let anchor = def.obj("BasePoint")?;
            let base = xyz(&anchor.obj("Geometry3d")?)?;
            let pts = sketch.obj("SketchPoints")?;
            let n = pts.int("Count")?;
            ensure!((2..=64).contains(&n), "Use 2-64 dedicated sketch points");
            keys = json!({"sketch":key(&sketch)?,"base":key(&anchor)?,"points":[]});
            let mut old = vec![];
            let mut points = vec![];
            let mut ids = vec![];
            for i in 1..=n {
                let point = pts.item(i)?;
                ensure!(
                    point.flag("HoleCenter")? && point.same(&anchor)? == (i == 1),
                    "Expected dedicated hole locators, base first"
                );
                let a = xyz(&point.obj("Geometry3d")?)?;
                points.push(a);
                old.push(Pose3::translated(sub(a, base)));
                ids.push(key(&point)?);
            }
            keys["points"] = json!(ids);
            guide = guide::prepare(x, f, &keys, &points, spec)?;
            let layout = match &guide {
                Some(link) => link.effective.as_ref(),
                None => spec,
            };
            let new = if let Some(layout) = layout {
                let e = locators::Edits::prepare(x, sketch, f, points, layout)?;
                path = e.route();
                let poses = e.poses();
                edits = Some(e);
                poses
            } else {
                old.clone()
            };
            (old, new)
        }
    };
    Ok(Placement {
        guide,
        drivers,
        edits,
        old,
        new,
        keys,
        path,
    })
}
fn ground(p: &Obj) -> Result<Obj> {
    let g = p.obj("Constraints")?;
    ensure!(
        !p.flag("Reference")?
            && p.obj("AttachedEntities")?.int("Count")? == 0
            && g.int("Count")? == 1,
        "Locator is shared or constrained"
    );
    let g = g.item(1)?;
    ensure!(
        g.int("Type")? == 83901952 && g.obj("Entity")?.same(p)?,
        "Only isolated grounded points can be relocated"
    );
    Ok(g)
}
struct NativeElements {
    indices: Vec<i32>,
    masked: Vec<usize>,
    measured: Vec<Pose3>,
}
fn match_elements(f: &Obj, poses: &[Pose3]) -> Result<NativeElements> {
    let mut measured = poses.to_vec();
    let list = f.obj("PatternElements")?;
    let n = list.int("Count")?;
    ensure!(
        n as usize == poses.len(),
        "Element count differs from proposal"
    );
    let mut ids = vec![0; poses.len()];
    let mut masked = vec![];
    for i in 1..=n {
        let el = list.item(i)?;
        let m = el.obj("Transform")?;
        let actual = Pose3 {
            rotation: iam::rotation(&m)?,
            shift: xyz(&m.obj("Translation")?)?,
        };
        let mut found = poses.iter().enumerate().filter(|(_, p)| p.same(&actual));
        let (j, _) = found.next().context("Unexpected pattern transform")?;
        ensure!(
            found.next().is_none() && ids[j] == 0 && (i == 1) == (j == 0),
            "Ambiguous pattern transform"
        );
        ids[j] = i;
        measured[j] = actual;
        if el.flag("Suppressed")? {
            masked.push(j + 1);
        }
    }
    masked.sort_unstable();
    Ok(NativeElements {
        indices: ids,
        masked,
        measured,
    })
}
fn centers(origin: P3, poses: &[Pose3], suppressed: &[usize], d: f64) -> Result<Vec<P3>> {
    let off = mask(suppressed, poses.len())?;
    let points = poses
        .iter()
        .map(|pose| pose.point(origin))
        .collect::<Vec<_>>();
    for (i, &p) in points.iter().enumerate() {
        check::coord(p)?;
        for (j, &q) in points[..i].iter().enumerate() {
            ensure!(
                select::distance(p, q) > if off[i] || off[j] { EPS } else { d + EPS },
                "Overlapping or duplicate pattern centers {} and {}",
                j + 1,
                i + 1
            );
        }
    }
    Ok(points)
}
struct Review {
    scene: clearance::Scene,
    rebuild: Option<rebind::Replacement>,
    report: Value,
    feature: Obj,
    placement: Placement,
    before: Snapshot,
    paths: BTreeSet<OccPath>,
    suppressed: Vec<usize>,
}
fn review(
    x: &Ctx<'_>,
    id: &str,
    t: &Target,
    change: Option<&Change>,
    readback_web: Option<f64>,
) -> Result<Review> {
    ensure!(
        t.inner_kind.is_none() && change.is_none_or(|c| c.inner_suppress.is_none()),
        "Specify inner_kind with a nested pattern target for inner_suppress"
    );
    let web = change.and_then(|c| c.minimum_web_mm).or(readback_web);
    clearance::validate_web(web.unwrap_or_default())?;
    check::label(&t.pattern)?;
    check::label(&t.seed)?;
    ensure!(!x.d.flag("RequiresUpdate")?, "Update before editing");
    let v = x.c.text("ModelGeometryVersion")?;
    let all = x.c.obj("Features")?;
    let col = all.obj(match t.kind {
        Family::Rectangular => "RectangularPatternFeatures",
        Family::Circular => "CircularPatternFeatures",
        Family::Sketch => "SketchDrivenPatternFeatures",
    })?;
    let f = col.item(t.pattern.as_str())?;
    let seed = all.obj("HoleFeatures")?.item(t.seed.as_str())?;
    let props = if t.kind == Family::Sketch {
        f.obj("Definition")?
    } else {
        f.clone()
    };
    let parents = props.obj("ParentFeatures")?;
    ensure!(
        props.int("ComputeType")? == ADJUST
            && parents.int("Count")? == 1
            && same_parent(&parents.item(1)?, &seed)?,
        "Expected the specified single hole seed and Adjust compute type"
    );
    let items = participants(&f)?;
    let seed_items = participants(&seed)?;
    let mut paths = BTreeSet::new();
    let mut ids = json!({"feature":key(&f)?,"seed":key(&seed)?,"seed_sketch":key(&seed.obj("Sketch")?)?,"feature_count":all.int("Count")?});
    for (node, parts, name, field) in [
        (&f, &items, &t.pattern, "pattern_participants"),
        (&seed, &seed_items, &t.seed, "seed_participants"),
    ] {
        let scope = parts.keys().cloned().collect::<BTreeSet<_>>();
        ensure!(!scope.is_empty(), "No participants");
        verify_participation(node, &scope, name)?;
        paths.extend(scope);
        ids[field] = json!(parts.values().map(key).collect::<Result<Vec<_>>>()?);
    }
    let parent = Seed::read(x, &seed, &f, change.and_then(|c| c.seed_diameter_mm))?;
    parent.identities(&mut ids)?;
    let profile = parent.profile(false)?;
    let mut placement = positions(x, &f, t.kind, change.and_then(|c| c.layout.as_ref()))?;
    if let Some(link) = &placement.guide {
        link.guard(change, parent.center)?;
    }
    if parent.recessed() {
        ensure!(
            seed_items.keys().eq(items.keys()),
            "The recessed hole and pattern must cut the same participants"
        );
        for d in &placement.drivers {
            seed::isolated_driver(d)?;
        }
        ids[format!("{}_history", profile.kind)] = feature_history(x.c, &f)?;
    }
    let rebuild = if let Some(req) = change.and_then(|c| c.rebind.as_ref()) {
        ensure!(
            change.is_some_and(|c| c.seed_diameter_mm.is_none() && c.layout.is_none()),
            "Review a seed replacement separately from driver or sketch changes"
        );
        Some(rebind::Replacement::prepare(
            x, t, req, &f, &seed, &parent, &placement,
        )?)
    } else {
        None
    };
    let NativeElements {
        indices: native_indices,
        masked: current,
        measured,
    } = match_elements(&f, &placement.old)?;
    // Rotate around the measured native axis for readback. A tiny angular
    // tolerance may cause a significant position error far from the axis.
    placement.old = measured;
    let replacement = change.and_then(|c| c.suppress.as_ref());
    // A 4x2 to 2x4 grid still contains eight elements, but its station
    // numbers now refer to different rows and columns.
    let count_changed = placement.new.len() != placement.old.len()
        || placement
            .drivers
            .iter()
            .any(|d| matches!(d.units, Units::Count) && d.current != d.next);
    ensure!(
        !count_changed || replacement.is_some(),
        "Specify suppress explicitly when changing counts"
    );
    let mut suppressed = if let Some(e) = &placement.edits {
        e.suppression(replacement.map(Vec::as_slice), &current)?
    } else {
        replacement.unwrap_or(&current).clone()
    };
    suppressed.sort_unstable();
    let next = rebuild.as_ref().map_or(&parent, |rep| &rep.next);
    let next_profile = next.profile(true)?;
    let active = next.centers(&placement.new, &suppressed, next_profile)?;
    let old = parent.centers(&placement.old, &current, profile)?;
    if rebuild.is_some() {
        parent.check_retained(next, &active)?;
    }
    let mut clearance_paths = paths.clone();
    if let Some(rep) = &rebuild {
        let replacement = all.obj("HoleFeatures")?.item(rep.target.seed.as_str())?;
        clearance_paths.extend(participants(&replacement)?.into_keys());
    }
    let scene = clearance::Scene::read(x, Some((&f, &clearance_paths)))?;
    let current_clearance = scene.check(
        clearance::Layout {
            seed: &t.seed,
            profile,
            points: &old,
            poses: &placement.old,
            stations: None,
            suppressed: &current,
            participants: items.keys().cloned().collect(),
        },
        web,
        false,
    )?;
    let next_seed = rebuild.as_ref().map_or(&t.seed, |rep| &rep.target.seed);
    let proposed_clearance = scene.check(
        clearance::Layout {
            seed: next_seed,
            profile: next_profile,
            points: &active,
            poses: &placement.new,
            stations: placement.edits.as_ref().map(locators::Edits::stations),
            suppressed: &suppressed,
            participants: items.keys().cloned().collect(),
        },
        web,
        change.is_some(),
    )?;
    let mut params = json!({});
    let mut proposed = json!({});
    parent.fixed_parameters(&mut params)?;
    next_profile.fixed_values(&mut proposed);
    let mut diameter = parent.bore;
    diameter.next = next_profile.diameter_mm;
    placement.drivers.push(diameter);
    ids["layout"] = placement.keys.clone();
    for d in &placement.drivers {
        ids[d.name] = json!(key(&d.param)?);
        params[d.name] =
            json!({"name":d.param.text("Name")?,"expression":d.expression,"value":d.current});
        proposed[d.name] = json!(d.next);
    }
    if change.is_some() {
        ensure!(
            current != suppressed
                || rebuild.is_some()
                || placement
                    .guide
                    .as_ref()
                    .is_some_and(guide::Link::writes_metadata)
                || placement.edits.as_ref().is_some_and(|e| e.changed())
                || placement
                    .drivers
                    .iter()
                    .any(|d| (d.current - d.next).abs() > 1e-9),
            "No change"
        );
    }
    let before = Snapshot::read(x.c)?;
    ensure!(
        paths.iter().all(|p| before.volumes.contains_key(p)),
        "Missing participant"
    );
    if profile.recessed() {
        ensure!(
            paths.iter().all(|p| before.volumes[p] > 1e-7),
            "Recessed pattern requires solid material remaining in every participant"
        );
    }
    let mut report = json!({"document_id":id,"geometry_version":v,"target":t,"identities":ids,"assembly_sha256":before.hash()?,
        "seed_participants":seed_items.keys().collect::<Vec<_>>(),"pattern_participants":items.keys().collect::<Vec<_>>(),
        "current":{"seed_profile":profile,"parameters":params,"centers_mm":old,"suppress":current,"native_indices":native_indices},
        "change":change,"proposed":{"seed_profile":next_profile,"values":proposed,"centers_mm":active,"suppress":suppressed,"route":placement.path,
        "moves":placement.edits.iter().flat_map(|e|e.moves.iter()).map(|m|json!({"from_mm":m.old,"to_mm":m.new})).collect::<Vec<_>>()},
        "can_apply":change.is_some(),"scope":"Single plain hole. Layout numbers include the seed. Values in mm, degrees and counts. Native pattern and parent retained. Trial for material effects, interference and downstream dependencies."});
    if let Some(g) = &placement.guide {
        report["guide"] = g.report.clone();
    }
    if let Some(e) = &placement.edits {
        report["proposed"]["locators"] = e.report(&ids["layout"]["points"])?;
        report["scope"] = json!(
            "The pattern, base and retained points keep their keys. Unlisted old points are deleted. Input suppress uses station order. Proposed and regenerated arrays use final sketch order."
        );
    }
    if t.kind == Family::Sketch {
        let def = f.obj("Definition")?;
        let base = xyz(&def.obj("BasePoint")?.obj("Geometry3d")?)?;
        report["current"]["points_mm"] = json!(
            placement
                .old
                .iter()
                .map(|pose| pose.point(base))
                .collect::<Vec<_>>()
        );
    }
    if let Some(rep) = &rebuild {
        report["proposed"]["target"] = json!(rep.target);
        report["proposed"]["rebuild"] = rep.report.clone();
        report["scope"] = rep.report["warning"].clone();
    }
    report["hole_clearance"] = json!({"current":current_clearance,"proposed":proposed_clearance,
        "minimum_web_mm":web.unwrap_or_default(),
        "includes_suppressed_within_pattern":web.is_some() || profile.recessed(),
        "environment_sha256":scene.digest()?,
        "scope":"All proposed stations, including suppressed ones, against other coplanar IAM holes and enabled direct pattern copies on shared participants. Does not measure stock edges, part features or hole bottoms."});
    if profile.recessed() {
        if placement.edits.is_none() && rebuild.is_none() {
            report["scope"] = json!(
                "One sketch-placed recessed through hole. Layout numbers include the seed. Dimensions in mm, angles in degrees."
            );
        }
        let scope = match profile.kind {
            "counterbore" => "Fixed recess diameter and depth.",
            "countersink" => "Fixed mouth diameter and included angle.",
            "spotface" => "Fixed spotface diameter and depth.",
            _ => bail!("Unknown recessed hole profile"),
        };
        report[format!("{}_scope", profile.kind)] = json!(format!(
            "{scope} Checks include suppressed stations and the retained seed. Trial for material effects and other geometry."
        ));
    }
    ensure!(
        x.c.text("ModelGeometryVersion")? == v,
        "Assembly changed while reviewing pattern"
    );
    if change.is_some() {
        report["fingerprint"] = json!(references::hash(&serde_json::to_vec(&report)?));
    }
    Ok(Review {
        scene,
        rebuild,
        report,
        feature: f,
        placement,
        before,
        paths,
        suppressed,
    })
}

pub fn assembly_pattern_edit_plan(a: &Obj, p: PatternReview) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    if let Some(kind) = p.target.inner_kind {
        return nested::plan(&Ctx { a, d: &d, c: &c }, kind, &p);
    }
    Ok(review(
        &Ctx { a, d: &d, c: &c },
        &p.document_id,
        &p.target,
        p.change.as_ref(),
        None,
    )?
    .report)
}
fn reviewed(x: &Ctx<'_>, p: &PatternEdit) -> Result<Review> {
    let r = review(x, &p.document_id, &p.target, Some(&p.change), None)?;
    ensure!(
        r.report["fingerprint"] == p.fingerprint,
        "Stale pattern edit"
    );
    Ok(r)
}
fn regenerate(x: &Ctx<'_>) -> Result<()> {
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?,
        "Pattern regeneration failed"
    );
    Ok(())
}
fn apply_change(x: &Ctx<'_>, p: &PatternEdit, r: Review) -> Result<Value> {
    let mut added = vec![];
    let feature = if let Some(rep) = &r.rebuild {
        rep.rebuild(x, &r)?
    } else {
        // Shrink counts before increasing the other axis or the angular increment.
        for phase in 0..3 {
            for d in &r.placement.drivers {
                let order = match d.units {
                    Units::Count if d.next < d.current => 0,
                    Units::Count => 2,
                    _ => 1,
                };
                if phase == order {
                    d.update()?;
                }
            }
        }
        if let Some(e) = &r.placement.edits {
            added = e.apply()?;
        }
        regenerate(x)?;
        r.feature.clone()
    };
    let NativeElements {
        indices,
        masked: actual,
        ..
    } = match_elements(&feature, &r.placement.new)?;
    if actual != r.suppressed {
        let el = feature.obj("PatternElements")?;
        for value in [false, true] {
            for (j, &i) in indices.iter().enumerate().skip(1) {
                if r.suppressed.contains(&(j + 1)) == value && actual.contains(&(j + 1)) != value {
                    el.item(i)?.set("Suppressed", value)?;
                }
            }
        }
        regenerate(x)?;
    }
    let target = r.rebuild.as_ref().map_or(&p.target, |rep| &rep.target);
    let mut expected_ids = r.report["identities"].clone();
    if let Some(e) = &r.placement.edits {
        e.verify(&mut expected_ids, &added)?;
    }
    if let Some(link) = &r.placement.guide {
        link.persist(&feature, &expected_ids["layout"])?;
    }
    // Use the original threshold with the native, measured transforms.
    let after = review(x, &p.document_id, target, None, p.change.minimum_web_mm)?;
    if let Some(link) = &r.placement.guide {
        link.verify(after.placement.guide.as_ref())?;
    }
    r.scene.verify(&after.scene, &p.target.seed)?;
    ensure!(
        after.report["hole_clearance"]["current"]["conflicts"] == 0
            && after.report["hole_clearance"]["current"]["within_pattern"]["conflicts"] == 0,
        "Recomputed pattern violates minimum web"
    );
    if let Some(rep) = &r.rebuild {
        rep.verify(x, &r, &after)?;
    } else {
        ensure!(
            expected_ids == after.report["identities"],
            "Unexpected change in identities"
        );
        ensure!(
            r.report["seed_participants"] == after.report["seed_participants"],
            "Unexpected seed participant change"
        );
        for field in seed::FIXED_FIELDS {
            ensure!(
                r.report["current"]["parameters"][field]
                    == after.report["current"]["parameters"][field],
                "Unexpected change in fixed {}",
                field
            );
        }
    }
    ensure!(
        r.report["pattern_participants"] == after.report["pattern_participants"],
        "Unexpected pattern participant change"
    );
    ensure!(
        after.suppressed == r.suppressed
            && after.placement.old.len() == r.placement.new.len()
            && after
                .placement
                .old
                .iter()
                .zip(&r.placement.new)
                .all(|(a, b)| a.same(b)),
        "Regenerated pattern differs from proposal"
    );
    for (d, v) in r.placement.drivers.iter().zip(&after.placement.drivers) {
        ensure!(
            d.name == v.name
                && (v.current - d.next).abs() < 1e-6
                && ((d.current - d.next).abs() > 1e-9
                    || d.expression == v.expression
                    || (r.rebuild.is_some() && d.name == "HoleDiameter")),
            "Unexpected {} parameter",
            d.name
        );
    }
    let points = |v: &Value| serde_json::from_value::<Vec<P3>>(v["centers_mm"].clone());
    ensure!(
        points(&after.report["current"])?
            .into_iter()
            .zip(points(&r.report["proposed"])?)
            .all(|(a, b)| select::distance(a, b) < EPS),
        "Unexpected hole centers"
    );
    r.before
        .verify_allowed(&after.before, |k| r.paths.contains(k))?;
    Ok(
        json!({"target":target,"guide":after.report["guide"],"hole_clearance":after.report["hole_clearance"],"replaced_feature":r.rebuild.as_ref().map(|rep|&rep.report["old_feature"]),"added_points":added,"current":after.report["current"],"identities":after.report["identities"],
        "pattern_participants":after.report["pattern_participants"],"seed_participants":after.report["seed_participants"],
        "geometry_version":after.report["geometry_version"],"changes":r.paths.iter().map(|name|json!({"occurrence":name,"before_mm3":r.before.volumes[name],"after_mm3":after.before.volumes[name],"removed_delta_mm3":r.before.volumes[name]-after.before.volumes[name]})).collect::<Vec<_>>() }),
    )
}
pub fn assembly_pattern_edit_trial(a: &Obj, p: PatternEdit) -> Result<Value> {
    if let Some(kind) = p.target.inner_kind {
        return nested::test_edit(a, kind, &p);
    }
    trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| reviewed(&Ctx { a, d, c }, &p),
        |x, r| apply_change(x, &p, r),
    )
}
pub fn assembly_pattern_edit(a: &Obj, p: PatternEdit) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    if let Some(kind) = p.target.inner_kind {
        return nested::edit(&x, kind, &p);
    }
    transaction(a, &d, "MCP edit existing assembly pattern", || {
        let r = reviewed(&x, &p)?;
        apply_change(&x, &p, r)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rotate_about_offset_reversed_axis() {
        let p = ring([1., 2., 3.], [0., 0., -1.], &[4., 90.]).unwrap();
        let o = [3., 2., 10.];
        assert!(select::distance(p[1].point(o), [1., 0., 10.]) < EPS);
        assert!(ring(o, [0., 0., 1.], &[5., 90.]).is_err());
    }
    #[test]
    fn suppression_and_spacing_guards() {
        let p = grid([1., 0., 0.], [0., 1., 0.], &[3., 4., 2., 5.]).unwrap();
        assert_eq!(p[5].shift, [8., 5., 0.]);
        assert!(centers([0.; 3], &p, &[], 4.).is_err());
        assert!(centers([0.; 3], &p, &[2, 5], 4.).is_ok());
        for bad in [&[1][..], &[2, 2], &[2, 3, 4, 5, 6], &[7]] {
            assert!(mask(bad, 6).is_err());
        }
        assert!(grid([1., 0., 0.], [0., 1., 0.], &[8., 4., 9., 5.]).is_err());
    }
}
