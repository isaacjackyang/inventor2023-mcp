//! Compare nominal circular openings in assembly coordinates. The same
//! geometry checks live edits, offline snapshots, and post-solve readback.
use super::*;

mod desktop;
mod sidewalls;
pub(super) use desktop::Scene;

const MAX_OPENINGS: usize = 1024;
const MAX_VIOLATIONS: usize = 64;
const SCOPE: &str = "Circular openings on coplanar placement planes with a shared participant. Includes outer recess diameters and active nested pattern copies. Excludes part-level features, side walls, hole bottoms and stock boundaries.";

request!(HoleClearance {
    source: ClearanceSource,
    /// Required web in mm. Tangency or a gap within 0.00001 mm of this value fails.
    minimum_web_mm: Option<f64>
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ClearanceSource {
    Active {
        document_id: String,
    },
    Snapshot {
        holes: Vec<Opening>,
    },
    /// Read finite drilled volumes in the current IAM, including the tip and recess.
    ActiveBores {
        document_id: String,
    },
    /// Signed drilling axes in opening.normal, distances in millimetres.
    BoreSnapshot {
        bores: Vec<sidewalls::Bore>,
    },
}
#[derive(Serialize, Deserialize, JsonSchema, Clone, PartialEq, Eq, PartialOrd, Ord)]
#[serde(deny_unknown_fields)]
struct CopyId {
    name: String,
    /// Native pattern element number. 1 is the original and has no pattern field.
    element: usize,
    /// Inner element path, starting at the direct pattern of the hole.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    inner: Vec<InnerCopy>,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone, PartialEq, Eq, PartialOrd, Ord)]
#[serde(deny_unknown_fields)]
struct InnerCopy {
    name: String,
    element: usize,
}
#[derive(Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Opening {
    feature: String,
    center_index: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pattern: Option<CopyId>,
    center_mm: P3,
    normal: P3,
    outer_diameter_mm: f64,
    participants: Vec<OccPath>,
}
impl Opening {
    fn check(&self) -> Result<()> {
        check::label(&self.feature)?;
        ensure!(self.center_index > 0, "Use one-based hole center numbers");
        if let Some(p) = &self.pattern {
            check::label(&p.name)?;
            ensure!(p.element >= 2, "Use element 2 or later for a pattern copy");
            ensure!(p.inner.len() < 8, "At most eight pattern levels");
            let mut names = BTreeSet::from([p.name.to_lowercase()]);
            for inner in &p.inner {
                check::label(&inner.name)?;
                ensure!(
                    inner.element >= 2 && names.insert(inner.name.to_lowercase()),
                    "Invalid or recursive pattern copy"
                );
            }
        }
        check::coord(self.center_mm)?;
        ensure!(
            (dot(self.normal, self.normal) - 1.).abs() < 1e-8,
            "Expected a unit plane normal"
        );
        positive(self.outer_diameter_mm)?;
        ensure!(
            (1..=512).contains(&self.participants.len()),
            "Invalid participant count"
        );
        let mut paths = BTreeSet::new();
        for p in &self.participants {
            p.validate()?;
            ensure!(paths.insert(p), "Duplicate participant");
        }
        Ok(())
    }
    fn gap(&self, b: &Self) -> Option<Gap> {
        let delta = sub(self.center_mm, b.center_mm);
        let cross_axis = cross(self.normal, b.normal);
        if dot(cross_axis, cross_axis) > 1e-16
            || dot(self.normal, delta).abs() > EPS
            || dot(b.normal, delta).abs() > EPS
            || !self.participants.iter().any(|p| b.participants.contains(p))
        {
            return None;
        }
        let center_distance_mm = select::distance(self.center_mm, b.center_mm);
        Some(Gap {
            center_distance_mm,
            gap_mm: center_distance_mm - (self.outer_diameter_mm + b.outer_diameter_mm) * 0.5,
        })
    }
}
#[derive(Serialize, Copy, Clone)]
struct Gap {
    center_distance_mm: f64,
    gap_mm: f64,
}
#[derive(Serialize, Copy, Clone)]
struct Pair {
    first: usize,
    second: usize,
    #[serde(flatten)]
    gap: Gap,
}
fn validate(holes: &[Opening]) -> Result<()> {
    ensure!(
        holes.len() <= MAX_OPENINGS,
        "Use at most {MAX_OPENINGS} openings"
    );
    let mut ids = BTreeSet::new();
    let mut paths = 0;
    for h in holes {
        h.check()?;
        paths += h.participants.len();
        ensure!(paths <= 16384, "Too many opening participants");
        ensure!(
            ids.insert((
                h.feature.to_lowercase(),
                h.center_index,
                h.pattern.as_ref().map(|p| (
                    p.name.to_lowercase(),
                    p.element,
                    p.inner
                        .iter()
                        .map(|v| (v.name.to_lowercase(), v.element))
                        .collect::<Vec<_>>()
                ))
            )),
            "Duplicate opening"
        );
    }
    Ok(())
}
pub(super) fn validate_web(web: f64) -> Result<()> {
    ensure!(
        (0.0..=100000.).contains(&web),
        "Expected minimum web between 0 and 100000 mm"
    );
    Ok(())
}
impl Gap {
    fn violates(self, web: f64) -> bool {
        self.gap_mm <= web + EPS
    }
}
fn scan(holes: &[Opening], web: f64) -> Result<Value> {
    validate(holes)?;
    validate_web(web)?;
    let mut tested = 0;
    let mut conflicts = 0;
    let mut nearest: Option<Pair> = None;
    let mut violations: Vec<Pair> = vec![];
    for (i, a) in holes.iter().enumerate() {
        for (j, b) in holes.iter().enumerate().skip(i + 1) {
            let Some(gap) = a.gap(b) else { continue };
            let pair = Pair {
                first: i + 1,
                second: j + 1,
                gap,
            };
            tested += 1;
            if nearest.is_none_or(|v| gap.gap_mm < v.gap.gap_mm) {
                nearest = Some(pair);
            }
            if gap.violates(web) {
                conflicts += 1;
                let slot = violations.partition_point(|v| v.gap.gap_mm <= gap.gap_mm);
                if slot < MAX_VIOLATIONS {
                    violations.insert(slot, pair);
                    violations.truncate(MAX_VIOLATIONS);
                }
            }
        }
    }
    Ok(
        json!({"holes":holes,"minimum_web_mm":web,"tested_pairs":tested,"conflicts":conflicts,
        "minimum_gap_mm":nearest.map(|p|p.gap.gap_mm),"nearest":nearest,
        "violations":violations,"truncated":conflicts>MAX_VIOLATIONS,"can_apply":false,"scope":SCOPE}),
    )
}
pub fn assembly_hole_clearance(req: HoleClearance) -> Result<Value> {
    let web = req.minimum_web_mm.unwrap_or(0.);
    match req.source {
        ClearanceSource::ActiveBores { document_id } => sidewalls::active(&document_id, web),
        ClearanceSource::BoreSnapshot { bores } => sidewalls::report(bores, web),
        ClearanceSource::Snapshot { holes } => scan(&holes, web),
        ClearanceSource::Active { document_id } => {
            let a = connect()?;
            let d = target(&a, &document_id, &[ASSEMBLY])?;
            let c = d.obj("ComponentDefinition")?;
            ensure!(
                !d.flag("RequiresUpdate")?,
                "Update before reviewing hole spacing"
            );
            let version = c.text("ModelGeometryVersion")?;
            let scene = Scene::read(
                &Ctx {
                    a: &a,
                    d: &d,
                    c: &c,
                },
                None,
            )?;
            let mut data = scan(&scene.holes, web)?;
            ensure!(
                version == c.text("ModelGeometryVersion")? && !d.flag("RequiresUpdate")?,
                "Assembly changed during clearance review"
            );
            data["document_id"] = json!(document_id);
            data["geometry_version"] = json!(version);
            Ok(data)
        }
    }
}
pub(super) struct Layout<'a> {
    pub seed: &'a str,
    pub profile: seed::Profile,
    pub points: &'a [P3],
    pub poses: &'a [Pose3],
    pub stations: Option<&'a [usize]>,
    pub suppressed: &'a [usize],
    pub participants: Vec<OccPath>,
}

// Pair indices in a sketch edit refer to the incoming station order.
fn within_pattern(
    stations: &[Opening],
    index: impl Fn(usize) -> usize,
    omitted: &[usize],
    web: f64,
    enforce: bool,
) -> Result<Value> {
    let mut nearest: Option<Pair> = None;
    let mut tested = 0;
    let mut conflicts = 0;
    for (i, a) in stations.iter().enumerate() {
        if omitted.contains(&(i + 1)) {
            continue;
        }
        for (j, b) in stations.iter().enumerate().skip(i + 1) {
            if omitted.contains(&(j + 1)) {
                continue;
            }
            let Some(gap) = a.gap(b) else { continue };
            tested += 1;
            conflicts += usize::from(gap.violates(web));
            if nearest.is_none_or(|v| gap.gap_mm < v.gap.gap_mm) {
                nearest = Some(Pair {
                    first: index(i + 1),
                    second: index(j + 1),
                    gap,
                });
            }
        }
    }
    if let Some(pair) = nearest
        && enforce
    {
        ensure!(
            !pair.gap.violates(web),
            "Pattern stations {} and {} violate minimum web {:.6} mm (gap {:.6} mm)",
            pair.first,
            pair.second,
            web,
            pair.gap.gap_mm
        );
    }
    let at = nearest.map(|pair| {
        json!({"first_station":pair.first,"second_station":pair.second,
          "gap_mm":pair.gap.gap_mm,"center_distance_mm":pair.gap.center_distance_mm})
    });
    Ok(
        json!({"tested_pairs":tested,"conflicts":conflicts,"nearest":at,"minimum_gap_mm":nearest.map(|p|p.gap.gap_mm)}),
    )
}
impl Scene {
    pub(super) fn check(
        &self,
        layout: Layout<'_>,
        requested: Option<f64>,
        enforce: bool,
    ) -> Result<Value> {
        let web = requested.unwrap_or_default();
        let mut openings = Vec::with_capacity(layout.points.len());
        let seed = self
            .holes
            .iter()
            .find(|h| h.feature == layout.seed && h.pattern.is_none())
            .context("Missing seed opening in the current feature tree")?;
        let mut closest: Option<(usize, &Opening, Gap)> = None;
        let mut tested = 0;
        let mut conflicts = 0;
        ensure!(
            layout.poses.len() == layout.points.len(),
            "Missing station transform"
        );
        for (i, (&p, pose)) in layout.points.iter().zip(layout.poses).enumerate() {
            let station = Opening {
                center_mm: p,
                normal: unit(pose.rotate(seed.normal))?,
                outer_diameter_mm: layout.profile.outer_diameter_mm,
                participants: if i == 0 {
                    seed.participants.clone()
                } else {
                    layout.participants.clone()
                },
                ..seed.clone()
            };
            for other in &self.holes {
                if other.feature == layout.seed && other.pattern.is_none() {
                    continue;
                }
                let Some(gap) = station.gap(other) else {
                    continue;
                };
                tested += 1;
                if gap.violates(web) {
                    conflicts += 1;
                }
                if closest.is_none_or(|(_, _, g)| gap.gap_mm < g.gap_mm) {
                    closest = Some((i + 1, other, gap));
                }
            }
            openings.push(station);
        }
        let station = |i: usize| layout.stations.map_or(i, |map| map[i - 1]);
        // Ordinary patterns previously ignored suppressed copies for internal overlap.
        // Keep that behavior only when the caller left the web unspecified.
        let omitted = if requested.is_none() && !layout.profile.recessed() {
            layout.suppressed
        } else {
            &[]
        };
        let internal = within_pattern(&openings, station, omitted, web, enforce)?;
        if let Some((i, h, g)) = closest
            && enforce
        {
            ensure!(
                !g.violates(web),
                "Pattern station {} conflicts with hole {} center {}{} (gap {:.6} mm, minimum web {web:.6} mm)",
                station(i),
                h.feature,
                h.center_index,
                h.pattern
                    .as_ref()
                    .map(|p| format!(" in {} element {}", p.name, p.element))
                    .unwrap_or_default(),
                g.gap_mm
            );
        }
        let at = closest.map(|(i, h, g)| {
            json!({"station":station(i),"layout_index":i,"feature":h.feature,"center_index":h.center_index,
            "pattern":h.pattern,"gap_mm":g.gap_mm,"center_distance_mm":g.center_distance_mm})
        });
        Ok(
            json!({"tested_pairs":tested,"conflicts":conflicts,"nearest":at,"minimum_gap_mm":closest.map(|(_,_,g)|g.gap_mm),"within_pattern":internal}),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hole(x: f64) -> Opening {
        Opening {
            feature: "Seed".into(),
            center_index: 1,
            pattern: None,
            center_mm: [x, 0., 0.],
            normal: [0., 0., 1.],
            outer_diameter_mm: 9.,
            participants: vec![OccPath(vec!["Plate".into()])],
        }
    }

    #[test]
    fn requested_web_uses_reordered_station_numbers_and_suppression() -> Result<()> {
        let layout = [hole(0.), hole(30.), hole(40.), hole(55.)];
        let order = |i: usize| [1, 4, 2, 3][i - 1];
        let bad = within_pattern(&layout, order, &[], 1., false)?;
        assert_eq!(bad["conflicts"], 1);
        assert_eq!(bad["tested_pairs"], 6);
        assert_eq!(bad["nearest"]["first_station"], 4);
        assert_eq!(bad["nearest"]["second_station"], 2);
        assert_eq!(bad["minimum_gap_mm"], 1.);
        let reason = within_pattern(&layout, order, &[], 1., true).unwrap_err();
        assert!(reason.to_string().contains("stations 4 and 2"));
        let skipped = within_pattern(&layout, order, &[2], 1., true)?;
        assert_eq!(skipped["tested_pairs"], 3);
        assert_eq!(skipped["minimum_gap_mm"], 6.);
        Ok(())
    }

    #[test]
    fn internal_web_respects_participants_planes_and_tolerance() -> Result<()> {
        let mut layout = [hole(0.), hole(9.5), hole(9.), hole(9.5), hole(0.)];
        layout[1].normal = [0., 0., -1.];
        layout[2].normal = [0., 1., 0.];
        layout[3].participants[0].0[0] = "Second".into();
        layout[4].center_mm[2] = 3.;
        let result = within_pattern(&layout, |i| i, &[], 0.49998, true)?;
        assert_eq!(result["tested_pairs"], 1);
        assert_eq!(result["minimum_gap_mm"], 0.5);
        for value in [0.499995, 0.5, 0.8] {
            assert!(within_pattern(&layout, |i| i, &[], value, true).is_err());
        }
        Ok(())
    }

    #[test]
    fn web_is_optional_and_zero_is_explicit() -> Result<()> {
        let mut input = json!({"seed_diameter_mm":6.});
        let parse = |v| serde_json::from_value::<Change>(v);
        let absent = parse(input.clone())?;
        assert!(absent.minimum_web_mm.is_none());
        let object = serde_json::to_value(absent)?;
        assert!(!object.as_object().unwrap().contains_key("minimum_web_mm"));
        for value in [0., 0.00001, 100000.] {
            input["minimum_web_mm"] = json!(value);
            let v = parse(input.clone())?.minimum_web_mm.unwrap();
            validate_web(v)?;
            assert_eq!(v, value);
        }
        for v in [-EPS, 100001., f64::NAN, f64::INFINITY] {
            assert!(validate_web(v).is_err());
        }
        Ok(())
    }
}
