//! Project native cosmetic runs from separate walls onto one assembly axis.
//! Use interval unions before reporting length: two disjoint segments must
//! neither bridge an unthreaded relief nor count shared coverage twice.
use super::*;
use native::threads::Wall;
mod scan;
mod taper;
pub use scan::{ThreadRuns, thread_runs};
pub use taper::{TaperProfile, taper_thread_profile};
const EPS: f64 = 1e-5;
type Span = [f64; 2];

request!(SegmentEngagement{
    source:AssemblySource,
    /// Version returned by thread_runs or assembly_cut_faces.
    geometry_version:String,
    /// Unit or nonzero vector along the bore, in root IAM coordinates.
    direction:P3,
    external:Side,
    internal:Side,
    /// Defaults to native thread metadata. Geometry mode requires explicit pitch.
    basis:Option<Basis>,
    minimum_mm:Option<f64>
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(crate) enum Basis {
    Native,
    /// Wall overlap after exclusions, regardless of any thread metadata.
    Geometry {
        pitch_mm: f64,
    },
}
#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(crate) struct Side {
    occurrence: OccPath,
    body: i32,
    /// 1 to 64 complete coaxial wall faces on the same occurrence.
    faces: Vec<Pick>,
}
#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct Pick {
    face: i32,
    /// End deductions per run, ordered along the requested direction.
    exclude_mm: Option<Span>,
}
impl Side {
    fn validate(&self) -> Result<()> {
        self.occurrence.validate()?;
        check::index(self.body)?;
        ensure!(
            (1..=64).contains(&self.faces.len()),
            "Select 1 to 64 wall faces per side"
        );
        let mut seen = BTreeSet::new();
        for p in &self.faces {
            check::index(p.face)?;
            ensure!(seen.insert(p.face), "Duplicate face {}", p.face);
            if let Some(v) = p.exclude_mm {
                ensure!(
                    v.iter().all(|n| n.is_finite() && *n >= 0.),
                    "End deductions must be nonnegative"
                );
            }
        }
        Ok(())
    }
    fn read(&self, c: &Obj, internal: bool, native: bool) -> Result<Vec<Band>> {
        let faces = face::faces(c, &self.occurrence, self.body)?;
        let placement = scan::Placement::read(c, &self.occurrence)?;
        let mut bands = vec![];
        for pick in &self.faces {
            let f = faces.item(pick.face)?;
            let wall = Wall::read(&f)
                .with_context(|| format!("{} face {}", self.occurrence, pick.face))?;
            ensure!(
                wall.inward == internal,
                "Wrong wall side at {} face {}",
                self.occurrence,
                pick.face
            );
            let runs = if native {
                let runs = scan::marks(&f, &wall, &placement)
                    .with_context(|| format!("{} face {}", self.occurrence, pick.face))?;
                ensure!(
                    !runs.is_empty(),
                    "No native threads on {} face {}. Select threaded faces or explicitly request geometry overlap",
                    self.occurrence,
                    pick.face
                );
                runs.into_iter()
                    .map(|r| Run {
                        ends: [r.start_mm, r.end_mm],
                        spec: Some(r.spec),
                    })
                    .collect()
            } else {
                vec![Run {
                    ends: wall.ends_mm,
                    spec: None,
                }]
            };
            bands.push(Band {
                face: pick.face,
                wall,
                exclude: pick.exclude_mm,
                runs,
            });
        }
        Ok(bands)
    }
}
struct Band {
    face: i32,
    wall: Wall,
    exclude: Option<Span>,
    runs: Vec<Run>,
}
struct Run {
    ends: [P3; 2],
    spec: Option<scan::Spec>,
}

fn ordered(a: P3, b: P3, origin: P3, axis: P3) -> Span {
    let u = dot(sub(a, origin), axis);
    let v = dot(sub(b, origin), axis);
    [u.min(v), u.max(v)]
}
fn length(r: &[Span]) -> f64 {
    r.iter().map(|x| x[1] - x[0]).sum()
}
fn endpoints(r: &[Span], origin: P3, axis: P3) -> Vec<[P3; 2]> {
    r.iter()
        .map(|v| v.map(|x| add(origin, mul(axis, x))))
        .collect()
}
fn union(mut spans: Vec<Span>) -> Vec<Span> {
    spans.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let mut out: Vec<Span> = vec![];
    for [lo, hi] in spans {
        if hi <= lo + 1e-9 {
            continue;
        }
        if let Some(last) = out.last_mut()
            && lo <= last[1] + 1e-9
        {
            last[1] = last[1].max(hi);
        } else {
            out.push([lo, hi]);
        }
    }
    out
}
fn gaps(bounds: Span, ranges: &[Span]) -> Vec<Span> {
    let mut pos = bounds[0];
    let mut out = vec![];
    for &[lo, hi] in ranges {
        if pos >= bounds[1] {
            break;
        }
        if lo > pos + 1e-9 {
            out.push([pos, lo.min(bounds[1])]);
        }
        pos = pos.max(hi);
    }
    if pos < bounds[1] - 1e-9 {
        out.push([pos, bounds[1]]);
    }
    out
}
fn common(a: &[Span], b: &[Span]) -> Vec<Span> {
    let (mut i, mut j) = (0, 0);
    let mut out = vec![];
    while i < a.len() && j < b.len() {
        let lo = a[i][0].max(b[j][0]);
        let hi = a[i][1].min(b[j][1]);
        if hi > lo + 1e-9 {
            out.push([lo, hi]);
        }
        if a[i][1] < b[j][1] { i += 1 } else { j += 1 }
    }
    out
}
struct Axis {
    origin: P3,
    direction: P3,
}
impl Axis {
    fn new(inside: &[Band], direction: P3) -> Result<Self> {
        let [a, b] = inside
            .first()
            .context("Missing internal faces")?
            .wall
            .ends_mm;
        let mut axis = unit(sub(b, a))?;
        if dot(axis, direction) < 0. {
            axis = mul(axis, -1.)
        }
        ensure!(
            dot(axis, direction) > 1. - 1e-9,
            "Direction must follow the selected bore axis"
        );
        let origin = inside
            .iter()
            .flat_map(|b| b.wall.ends_mm)
            .min_by(|p, q| dot(*p, axis).total_cmp(&dot(*q, axis)))
            .context("Empty wall")?;
        Ok(Self {
            origin,
            direction: axis,
        })
    }
    fn interval(&self, [a, b]: [P3; 2]) -> Span {
        ordered(a, b, self.origin, self.direction)
    }
    fn locate(&self, p: P3) -> f64 {
        dot(sub(p, self.origin), self.direction)
    }
    fn offset(&self, p: P3) -> f64 {
        select::norm(cross(sub(p, self.origin), self.direction))
    }
}
#[derive(Serialize)]
struct WallRow {
    face: i32,
    interval_mm: Span,
    diameters_mm: Span,
    diameter_slope: f64,
    runs_mm: Vec<Span>,
    usable_mm: Vec<Span>,
}
impl WallRow {
    fn diameter(&self, z: f64) -> f64 {
        self.diameters_mm[0] + self.diameter_slope * (z - self.interval_mm[0])
    }
}
#[derive(Serialize)]
struct Coverage {
    walls: Vec<WallRow>,
    wall_intervals_mm: Vec<Span>,
    run_intervals_mm: Vec<Span>,
    usable_intervals_mm: Vec<Span>,
    unthreaded_or_missing_mm: Vec<Span>,
    max_axis_offset_mm: f64,
}
fn coverage(bands: &[Band], axis: &Axis) -> Result<Coverage> {
    let mut max: f64 = 0.;
    let mut walls = vec![];
    for b in bands {
        let [a, z] = b.wall.ends_mm;
        let interval_mm = axis.interval([a, z]);
        max = max.max(axis.offset(a)).max(axis.offset(z));
        ensure!(
            max <= EPS && dot(unit(sub(z, a))?, axis.direction).abs() > 1. - 1e-9,
            "Non-coaxial face {} (offset {max} mm)",
            b.face
        );
        let mut ds = b.wall.diameters_mm;
        if axis.locate(a) > axis.locate(z) {
            ds.reverse();
        }
        let slope = (ds[1] - ds[0]) / b.wall.length_mm;
        let mut raw = vec![];
        let mut usable = vec![];
        for run in &b.runs {
            let span = axis.interval(run.ends);
            raw.push(span);
            usable.push(thread_fit::trimmed(span, b.exclude)?);
        }
        walls.push(WallRow {
            face: b.face,
            interval_mm,
            diameters_mm: ds,
            diameter_slope: slope,
            runs_mm: union(raw),
            usable_mm: union(usable),
        });
    }
    walls.sort_by(|a, b| a.interval_mm[0].total_cmp(&b.interval_mm[0]));
    let wall = union(walls.iter().map(|v| v.interval_mm).collect());
    let runs = union(
        walls
            .iter()
            .flat_map(|v| v.runs_mm.iter().copied())
            .collect(),
    );
    let usable = union(
        walls
            .iter()
            .flat_map(|v| v.usable_mm.iter().copied())
            .collect(),
    );
    let bounds = [
        wall.first().context("Empty wall coverage")?[0],
        wall.last().unwrap()[1],
    ];
    Ok(Coverage {
        walls,
        wall_intervals_mm: wall,
        unthreaded_or_missing_mm: gaps(bounds, &runs),
        run_intervals_mm: runs,
        usable_intervals_mm: usable,
        max_axis_offset_mm: max,
    })
}

fn check_specs<'a>(outer: &'a [Band], inner: &'a [Band]) -> Result<&'a scan::Spec> {
    let mut first: Option<&scan::Spec> = None;
    for b in outer.iter().chain(inner) {
        for run in &b.runs {
            let s = run.spec.as_ref().context("Missing thread specification")?;
            if let Some(prev) = first {
                ensure!(
                    prev.standard == s.standard
                        && prev.designation == s.designation
                        && prev.tapered == s.tapered
                        && prev.right_handed == s.right_handed
                        && (prev.pitch_mm - s.pitch_mm).abs() < EPS,
                    "Native thread family, designation, pitch, taper or handedness differs"
                );
            } else {
                first = Some(s)
            }
        }
    }
    first.context("No native threads")
}
fn measure(
    outer: &[Band],
    inner: &[Band],
    direction: P3,
    explicit: Option<f64>,
    minimum: Option<f64>,
) -> Result<Value> {
    let axis = Axis::new(inner, direction)?;
    let a = coverage(outer, &axis)?;
    let b = coverage(inner, &axis)?;
    let spec = if explicit.is_none() {
        Some(check_specs(outer, inner)?)
    } else {
        None
    };
    let pitch = explicit
        .or_else(|| spec.map(|s| s.pitch_mm))
        .context("Missing pitch")?;
    positive(pitch)?;
    let mut pairs = vec![];
    for i in &a.walls {
        for j in &b.walls {
            let spans = common(&i.usable_mm, &j.usable_mm);
            for interval in spans {
                ensure!(
                    (i.diameter_slope - j.diameter_slope).abs() < 1e-5,
                    "Overlapping faces {} and {} have different signed taper slopes",
                    i.face,
                    j.face
                );
                ensure!(pairs.len() < 1024, "Too many overlapping wall pairs");
                let external = interval.map(|s| i.diameter(s));
                let internal = interval.map(|s| j.diameter(s));
                pairs.push(
                    json!({"external_face":i.face,"internal_face":j.face,"interval_mm":interval,
                    "shaft_diameters_mm":external,"bore_diameters_mm":internal,
                    "shaft_minus_bore_mm":interval.map(|s|i.diameter(s)-j.diameter(s))}),
                );
            }
        }
    }
    let gross = length(&common(&a.wall_intervals_mm, &b.wall_intervals_mm));
    let marked = length(&common(&a.run_intervals_mm, &b.run_intervals_mm));
    let spans = common(&a.usable_intervals_mm, &b.usable_intervals_mm);
    let engaged = length(&spans);
    let longest = spans.iter().map(|r| r[1] - r[0]).fold(0., f64::max);
    let breaks = match (spans.first(), spans.last()) {
        (Some(s), Some(t)) => gaps([s[0], t[1]], &spans),
        _ => vec![],
    };
    Ok(
        json!({"basis":if spec.is_some(){"native"}else{"geometry"},"axis":axis.direction,"entry_mm":axis.origin,
        "external":a,"internal":b,"pitch_mm":pitch,
        "specification":spec.map(|v|json!({"standard":v.standard,"designation":v.designation,"tapered":v.tapered,"right_handed":v.right_handed})),
        "gross_wall_overlap_mm":gross,"run_overlap_mm":marked,"end_deductions_mm":(marked-engaged).max(0.),
        "engagement_mm":engaged,"engagement_pitches":engaged/pitch,"longest_continuous_mm":longest,
        "engaged_intervals_mm":spans,"engaged_endpoints_mm":endpoints(&spans,axis.origin,axis.direction),
        "interruptions_mm":breaks,"wall_pairs":pairs,"minimum_mm":minimum,
        "meets_minimum":minimum.map(|v|engaged+1e-9>=v),"continuous_meets_minimum":minimum.map(|v|longest+1e-9>=v),
        "scope":"Unique axial coverage, not a tolerance, flank contact, sealing or strength check. Diameter differences use the modeled walls. Native mode matches family, designation, pitch, taper and handedness. Geometry mode assumes each selected wall is threaded before deductions. Stations start at the first selected bore end in the requested direction."}),
    )
}
pub fn thread_engagement_segments(p: SegmentEngagement) -> Result<Value> {
    p.external.validate()?;
    p.internal.validate()?;
    ensure!(
        p.external.occurrence != p.internal.occurrence,
        "Select distinct occurrences"
    );
    check::vector(p.direction)?;
    let direction = unit(p.direction)?;
    if let Some(mm) = p.minimum_mm {
        positive(mm)?;
    }
    let pitch = match p.basis {
        None | Some(Basis::Native) => None,
        Some(Basis::Geometry { pitch_mm }) => {
            positive(pitch_mm)?;
            Some(pitch_mm)
        }
    };
    p.source.read(|c| {
        ensure!(
            c.text("ModelGeometryVersion")? == p.geometry_version,
            "Stale references. Refresh thread_runs"
        );
        let outer = p.external.read(c, false, pitch.is_none())?;
        let inner = p.internal.read(c, true, pitch.is_none())?;
        let mut r = measure(&outer, &inner, direction, pitch, p.minimum_mm)?;
        r["geometry_version"] = json!(p.geometry_version);
        r["external"]["occurrence"] = json!(p.external.occurrence);
        r["external"]["body"] = json!(p.external.body);
        r["internal"]["occurrence"] = json!(p.internal.occurrence);
        r["internal"]["body"] = json!(p.internal.body);
        ensure!(
            c.text("ModelGeometryVersion")? == p.geometry_version,
            "Assembly changed during thread inspection"
        );
        Ok(r)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    const Y: P3 = [0., 0.6, 0.8];
    const CENTER: P3 = [100., 30., 20.];
    fn at(z: f64) -> P3 {
        add(CENTER, mul(Y, z))
    }
    fn band(face: i32, inner: bool, range: Span, active: Span, slope: f64) -> Band {
        let diameter = |s: f64| {
            if slope == 0. {
                if inner { 6.8 } else { 8. }
            } else {
                7.141972 + s * slope
            }
        };
        Band {
            face,
            exclude: None,
            wall: Wall {
                inward: inner,
                ends_mm: range.map(at),
                diameters_mm: range.map(diameter),
                length_mm: (range[0] - range[1]).abs(),
                included_deg: if slope == 0. {
                    None
                } else {
                    Some(2. * (slope.abs() / 2.).atan().to_degrees())
                },
            },
            runs: vec![Run {
                ends: active.map(at),
                spec: Some(scan::Spec {
                    standard: "same".into(),
                    designation: "test".into(),
                    tapered: slope != 0.,
                    internal: inner,
                    right_handed: true,
                    pitch_mm: 1.25,
                    class: None,
                }),
            }],
        }
    }
    fn near(actual: &Value, expected: f64) {
        assert!(
            (actual.as_f64().unwrap() - expected).abs() < 1e-8,
            "{actual} versus {expected}"
        );
    }
    #[test]
    fn separated_thread_runs_include_a_relief() -> Result<()> {
        let mut a = [
            band(2, false, [19., 9.], [17., 10.], 0.),
            band(6, false, [-3., 7.], [-1., 5.], 0.),
        ];
        let mut b = [band(1, true, [0., 16.], [1., 15.], 0.)];
        let r = measure(&a, &b, Y, None, Some(8.))?;
        near(&r["gross_wall_overlap_mm"], 14.);
        near(&r["engagement_mm"], 9.);
        near(&r["engagement_pitches"], 7.2);
        near(&r["longest_continuous_mm"], 5.);
        near(&r["interruptions_mm"][0][0], 5.);
        near(&r["interruptions_mm"][0][1], 10.);
        assert_eq!(r["meets_minimum"], true);
        assert_eq!(r["continuous_meets_minimum"], false);
        a[0].exclude = Some([1., 0.]);
        b[0].exclude = Some([0., 1.]);
        let r = measure(&a, &b, Y, None, Some(8.))?;
        near(&r["engagement_mm"], 7.);
        near(&r["end_deductions_mm"], 2.);
        assert_eq!(r["meets_minimum"], false);
        a[0].exclude = Some([0., 1.]);
        b[0].exclude = Some([1., 0.]);
        let r = measure(&a, &b, mul(Y, -1.), None, None)?;
        near(&r["engagement_mm"], 7.);
        Ok(())
    }
    #[test]
    fn tapered_end_order_and_signed_slope() -> Result<()> {
        let a = [band(2, false, [4.064, -5.936], [-5.936, 4.064], -0.0625)];
        let b = [band(1, true, [0., 9.], [0., 9.], -0.0625)];
        let r = measure(&a, &b, Y, None, None)?;
        near(&r["engagement_mm"], 4.064);
        near(&r["wall_pairs"][0]["shaft_diameters_mm"][0], 7.141972);
        near(&r["wall_pairs"][0]["shaft_minus_bore_mm"][1], 0.);
        let r = measure(&a, &b, mul(Y, -1.), None, None)?;
        near(&r["engaged_intervals_mm"][0][0], 4.936);
        near(&r["engaged_intervals_mm"][0][1], 9.);
        let bad = [band(1, true, [0., 9.], [0., 9.], 0.0625)];
        assert!(measure(&a, &bad, Y, None, None).is_err());
        Ok(())
    }
    #[test]
    fn wrong_thread_definitions_and_noncoaxial_walls() {
        let a = [band(1, false, [0., 10.], [0., 8.], 0.)];
        for field in 0..5 {
            let mut b = band(1, true, [0., 10.], [0., 8.], 0.);
            let s = b.runs[0].spec.as_mut().unwrap();
            match field {
                0 => s.standard = "other".into(),
                1 => s.designation = "other".into(),
                2 => s.right_handed = false,
                3 => s.pitch_mm = 1.5,
                _ => s.tapered = true,
            }
            assert!(measure(&a, &[b], Y, None, None).is_err());
        }
        let mut b = band(1, true, [0., 10.], [0., 8.], 0.);
        for pt in &mut b.wall.ends_mm {
            pt[0] += 0.1;
        }
        assert!(measure(&a, &[b], Y, None, None).is_err());
    }
    #[test]
    fn touching_endpoints_and_overlapping_runs() -> Result<()> {
        let mut a = band(2, false, [0., 18.], [0., 7.], 0.);
        a.runs
            .push(band(2, false, [0., 18.], [5., 10.], 0.).runs.remove(0));
        let b = [band(1, true, [0., 16.], [0., 16.], 0.)];
        let res = measure(std::slice::from_ref(&a), &b, Y, None, None)?;
        near(&res["engagement_mm"], 10.);
        let b = [band(1, true, [10., 16.], [10., 16.], 0.)];
        let res = measure(&[a], &b, Y, None, None)?;
        near(&res["engagement_mm"], 0.);
        assert_eq!(res["engaged_endpoints_mm"], json!([]));
        Ok(())
    }
    #[test]
    fn interval_algebra_matches_each_cell_on_a_grid() {
        for i in 0..24 {
            for j in 0..24 {
                let raw = [[0., i as f64], [9., 21.], [j as f64, 24.]];
                let other = [[3., j as f64], [i as f64, 22.]];
                let first = union(raw.to_vec());
                let overlaps = common(&first, &union(other.to_vec()));
                let missing = gaps([0., 24.], &first);
                for k in 0..24 {
                    let x = k as f64 + 0.5;
                    let covers = |items: &[Span]| items.iter().any(|s| x >= s[0] && x < s[1]);
                    assert_eq!(covers(&overlaps), covers(&raw) && covers(&other));
                    assert_ne!(covers(&missing), covers(&raw));
                }
                assert_eq!(length(&first) + length(&missing), 24.);
            }
        }
    }
}
