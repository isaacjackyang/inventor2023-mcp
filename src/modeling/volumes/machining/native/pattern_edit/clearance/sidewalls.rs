//! Finite drill envelopes in assembly coordinates, including skew axes,
//! blind ends, drill tips and stepped or tapered openings.
use super::*;
mod distance;
use distance::Section;

const LIMIT: usize = 128;

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Treatment {
    Counterbore { depth_mm: f64 },
    Spotface { depth_mm: f64 },
    Countersink { angle_deg: f64 },
}

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Bore {
    /// Placement point in assembly coordinates. The normal points INTO the cut.
    opening: Opening,
    /// Straight pilot diameter, not the larger opening.
    diameter_mm: f64,
    /// From the placement point to the flat bottom or the start of the tip.
    depth_mm: f64,
    /// Included angle. Omit for flat bottoms.
    tip_angle_deg: Option<f64>,
    recess: Option<Treatment>,
    /// True when depth_mm is an outer bound on a through hole, not a measured bottom.
    #[serde(default)]
    through_bound: bool,
}

fn taper(angle: f64, radius: f64) -> Result<f64> {
    ensure!((0.01..179.99).contains(&angle), "Invalid included angle");
    let height = radius / (0.5 * angle.to_radians()).tan();
    positive(height)?;
    Ok(height)
}

impl Bore {
    fn sections(&self) -> Result<Vec<Section>> {
        let op = &self.opening;
        let axis = unit(op.normal)?;
        positive(self.diameter_mm)?;
        positive(self.depth_mm)?;
        let r = self.diameter_mm * 0.5;
        let outer = op.outer_diameter_mm * 0.5;
        let mut parts = vec![];
        let mut push = |start: f64, length: f64, a: f64, b: f64, name| -> Result<()> {
            positive(length)?;
            check::coord(add(op.center_mm, mul(axis, start + length)))?;
            parts.push(Section {
                name,
                start: add(op.center_mm, mul(axis, start)),
                axis,
                length,
                radii: [a, b],
            });
            Ok(())
        };
        if let Some(ref treatment) = self.recess {
            ensure!(outer > r, "A recess must be wider than the pilot");
            let (h, end, name) = match *treatment {
                Treatment::Counterbore { depth_mm } => (depth_mm, outer, "counterbore"),
                Treatment::Spotface { depth_mm } => (depth_mm, outer, "spotface"),
                Treatment::Countersink { angle_deg } => {
                    (taper(angle_deg, outer - r)?, r, "countersink")
                }
            };
            ensure!(h <= self.depth_mm, "Recess exceeds the drilling depth");
            push(0., h, outer, end, name)?;
        } else {
            ensure!(
                (r - outer).abs() < 1e-8,
                "Plain bore and opening diameters must match"
            );
        }
        // The pilot remains inside the larger recess. Their union gives
        // the entire cut, including either side of a counterbore shoulder.
        push(0., self.depth_mm, r, r, "pilot")?;
        if let Some(angle) = self.tip_angle_deg {
            ensure!(
                !self.through_bound,
                "Cannot add a drill tip to a through hole"
            );
            push(self.depth_mm, taper(angle, r)?, r, 0., "tip")?;
        }
        Ok(parts)
    }
}

fn number(hole: &Obj, name: &str) -> Result<f64> {
    Ok(hole.obj(name)?.number("ModelValue")? * 10.)
}

fn projected_limits(low: P3, high: P3, center: P3, axis: P3) -> (f64, f64) {
    let near = std::array::from_fn(|i| if axis[i] >= 0. { low[i] } else { high[i] });
    let far = std::array::from_fn(|i| if axis[i] >= 0. { high[i] } else { low[i] });
    (dot(sub(near, center), axis), dot(sub(far, center), axis))
}

fn native(mut op: Opening, hole: &Obj, limits: (P3, P3)) -> Result<Bore> {
    ensure!(
        !hole.flag("Tapped")? && !hole.flag("IsClearanceHole")?,
        "Use nominal holes without thread or clearance tables"
    );
    let extent = hole.obj("Extent")?;
    // The drill extent enum runs opposite to extrusion along sketch Z.
    op.normal = match extent.int("Direction")? {
        20994 => op.normal,
        20993 => mul(op.normal, -1.),
        _ => bail!("Expected a one-directional drill"),
    };
    let (near, far) = projected_limits(limits.0, limits.1, op.center_mm, op.normal);
    // Some 2023 IAM holes expose ExtendStart in the type library but fail
    // on property access. A plane at or before the assembly bounds cannot
    // have material on its back side, irrespective of that flag.
    match hole.flag("ExtendStart") {
        Ok(true) => bail!("An extended start needs an explicit finite bore snapshot"),
        Ok(false) => (),
        Err(_) => ensure!(
            near >= -EPS,
            "Cannot rule out an extended hole start. Supply an explicit finite bore snapshot"
        ),
    }
    let (depth_mm, tip_angle_deg, through_bound) = match hole.int("ExtentType")? {
        20737 => (
            number(&extent, "Distance")?,
            if hole.flag("FlatBottom")? {
                None
            } else {
                Some(
                    hole.obj("BottomTipAngle")?
                        .number("ModelValue")?
                        .to_degrees(),
                )
            },
            false,
        ),
        20743 => (far, None, true),
        _ => bail!("A curved or variable-depth end requires an explicit finite bore snapshot"),
    };
    let recess = match hole.int("HoleType")? {
        21505 => None,
        21506 => Some(Treatment::Countersink {
            angle_deg: hole.obj("CSinkAngle")?.number("ModelValue")?.to_degrees(),
        }),
        21507 => Some(Treatment::Counterbore {
            depth_mm: number(hole, "CBoreDepth")?,
        }),
        21508 => Some(Treatment::Spotface {
            depth_mm: number(hole, "SpotFaceDepth")?,
        }),
        _ => bail!("Unknown IAM hole treatment"),
    };
    Ok(Bore {
        opening: op,
        diameter_mm: number(hole, "HoleDiameter")?,
        depth_mm,
        tip_angle_deg,
        recess,
        through_bound,
    })
}

pub(super) fn active(id: &str, web: f64) -> Result<Value> {
    validate_web(web)?;
    let a = connect()?;
    let d = target(&a, id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx {
        a: &a,
        d: &d,
        c: &c,
    };
    ensure!(
        !d.flag("RequiresUpdate")?,
        "Update before measuring drill envelopes"
    );
    let version = c.text("ModelGeometryVersion")?;
    let scene = Scene::read(&x, None)?;
    ensure!(scene.holes.len() <= LIMIT, "Use at most {LIMIT} bores");
    let list = c.obj("Features")?.obj("HoleFeatures")?;
    let mut bores = vec![];
    let range = c.obj("RangeBox")?;
    let bounds = (xyz(&range.obj("MinPoint")?)?, xyz(&range.obj("MaxPoint")?)?);
    let mut ids = BTreeMap::new();
    let mut features = BTreeMap::new();
    for opening in scene.holes {
        let name = opening.feature.clone();
        let hole = match features.entry(name.clone()) {
            std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
            std::collections::btree_map::Entry::Vacant(e) => {
                let h = list.item(name.as_str())?;
                ids.insert(name.clone(), key(&h)?);
                e.insert(h)
            }
        };
        bores
            .push(native(opening, hole, bounds).with_context(|| format!("Cannot measure {name}"))?);
    }
    let mut result = report(bores, web)?;
    ensure!(
        version == c.text("ModelGeometryVersion")?
            && !d.flag("RequiresUpdate")?
            && target(&a, id, &[ASSEMBLY])?.same(&d)?,
        "Assembly changed during sidewall review"
    );
    result["document_id"] = json!(id);
    result["geometry_version"] = json!(version);
    result["feature_keys"] = json!(ids);
    Ok(result)
}

#[derive(Serialize)]
struct Measurement {
    first: usize,
    second: usize,
    sections: [&'static str; 2],
    gap_lower_mm: f64,
    gap_upper_mm: f64,
    status: &'static str,
    through_bound: bool,
}

pub(super) fn report(bores: Vec<Bore>, web: f64) -> Result<Value> {
    validate_web(web)?;
    ensure!(bores.len() <= LIMIT, "Use at most {LIMIT} bores");
    validate(&bores.iter().map(|b| b.opening.clone()).collect::<Vec<_>>())?;
    let sections = bores
        .iter()
        .map(Bore::sections)
        .collect::<Result<Vec<_>>>()?;
    let mut tested = 0;
    let mut conflicts = 0;
    let mut unresolved = 0;
    let mut overlaps = 0;
    let mut results = vec![];
    for (i, a) in bores.iter().enumerate() {
        for (j, b) in bores.iter().enumerate().skip(i + 1) {
            if !a
                .opening
                .participants
                .iter()
                .any(|p| b.opening.participants.contains(p))
            {
                continue;
            }
            tested += 1;
            let (mut low, mut high) = (f64::INFINITY, f64::INFINITY);
            let mut pair = [""; 2];
            let mut overlaps_pair = false;
            for &left in &sections[i] {
                for &right in &sections[j] {
                    let (range, overlap) = distance::distance(left, right);
                    low = low.min(range.low);
                    if !overlaps_pair && (overlap || range.high < high) {
                        pair = [left.name, right.name];
                    }
                    high = high.min(range.high);
                    overlaps_pair |= overlap;
                }
            }
            let through_bound = a.through_bound || b.through_bound;
            let status = if overlaps_pair {
                overlaps += 1;
                "overlap"
            } else if low > web + EPS {
                "clear"
            } else if high <= EPS {
                "contact_or_within_tolerance"
            } else if high <= web + EPS {
                "below_minimum_web"
            } else {
                unresolved += 1;
                "unresolved"
            };
            conflicts += usize::from(status != "clear");
            results.push(Measurement {
                first: i + 1,
                second: j + 1,
                sections: pair,
                gap_lower_mm: low,
                gap_upper_mm: high,
                status,
                through_bound,
            });
        }
    }
    results.sort_by(|a, b| a.gap_lower_mm.total_cmp(&b.gap_lower_mm));
    let nearest = results.first();
    let violations = results
        .iter()
        .filter(|p| p.status != "clear")
        .take(MAX_VIOLATIONS)
        .collect::<Vec<_>>();
    Ok(
        json!({"bores":bores,"minimum_web_mm":web,"tested_pairs":tested,"conflicts":conflicts,
        "envelope_overlaps":overlaps,"unresolved":unresolved,"nearest":nearest,
        "violations":violations,"truncated":conflicts>MAX_VIOLATIONS,"can_apply":false,
        "scope":"Minimum 3D distance between closed drill envelopes with a shared participant, including recesses and tips. Through holes use the assembly range as an outer bound. Not clipped to irregular stock, voids or other cuts. Unresolved distances are conflicts."}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    const Z: P3 = [0., 0., 1.];
    const X: P3 = [1., 0., 0.];
    fn rod(start: P3, axis: P3, length: f64, radius: f64) -> Section {
        Section {
            start,
            axis,
            length,
            radii: [radius; 2],
            name: "test",
        }
    }
    fn check(a: Section, b: Section, gap: f64, hit: bool) {
        for (first, second) in [(a, b), (b, a)] {
            let (bounds, overlap) = distance::distance(first, second);
            assert_eq!(overlap, hit, "range {} to {}", bounds.low, bounds.high);
            assert!(
                bounds.low <= gap + 1e-8
                    && bounds.high >= gap - 1e-8
                    && bounds.high - bounds.low <= 1e-6,
                "{} .. {} vs {}",
                bounds.low,
                bounds.high,
                gap
            );
        }
    }
    #[test]
    fn start_proof_includes_the_entire_box_and_drilling_direction() {
        let low = [0., 0., 0.];
        let high = [10., 20., 30.];
        let center = [4., 8., 30.];
        assert_eq!(
            projected_limits(low, high, center, [0., 0., -1.]),
            (0., 30.)
        );
        assert_eq!(projected_limits(low, high, center, [1., 0., 0.]), (-4., 6.));
        let (lo, hi) = projected_limits(low, high, center, [0.6, -0.8, 0.]);
        assert!((lo + 12.).abs() < 1e-10 && (hi - 10.).abs() < 1e-10);
    }

    #[test]
    fn finite_flat_ends_do_not_use_capsules_or_infinite_lines() {
        let a = rod([0., 0., 0.], Z, 20., 3.);
        check(a, rod([0., 0., 30.], Z, 20., 4.), 10., false);
        check(a, rod([0., 0., 30.], mul(Z, -1.), 20., 2.), 0., true);
        check(a, rod([10., 0., 24.], Z, 10., 4.), 5., false);
        check(a, rod([7., 0., 0.], Z, 20., 4.), 0., false);
        check(a, rod([0., 0., 20.], Z, 20., 4.), 0., false);
    }
    #[test]
    fn skew_sidewalls_and_end_limited_distance() {
        let a = rod([0., 30., 12.], X, 80., 3.);
        check(a, rod([40., 30., 0.], Z, 20., 3.), 0., true);
        check(a, rod([40., 38., 0.], Z, 20., 3.), 2., false);
        check(a, rod([88., 30., 0.], Z, 20., 3.), 5., false);
        check(a, rod([40., 36., 0.], Z, 20., 3.), 0., false);
        for t in [0.01_f64, 0.25, 0.7, 1.1, 1.8, 2.6] {
            let axis = [t.cos(), 0., t.sin()];
            let start = sub([40., 39., 12.], mul(axis, 30.));
            check(a, rod(start, axis, 60., 2.), 4., false);
        }
    }
    #[test]
    fn variable_radius_tip_and_shoulder() {
        let a = Section {
            radii: [4., 0.],
            ..rod([0., 0., 0.], Z, 4., 4.)
        };
        check(a, rod([0., 0., 6.], Z, 20., 4.), 2., false);
        check(a, rod([0., 0., 3.], Z, 20., 1.), 0., true);
        check(a, rod([5., 0., 1.], Z, 5., 1.), 0.5_f64.sqrt(), false);
    }
}
