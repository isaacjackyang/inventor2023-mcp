//! Native drawing feature control frames. Never infer manufacturing requirements
//! from model geometry. The caller supplies every tolerance and datum.
use super::*;
use anyhow::Context;
use serde::Serialize;
use std::collections::BTreeSet;

// Inventor 2023 GeometricCharacteristicEnum.
#[derive(Clone, Copy, Deserialize, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
#[repr(i32)]
enum Characteristic {
    Straightness = 1,
    Flatness = 2,
    Circularity = 4,
    LineProfile = 8,
    SurfaceProfile = 16,
    Angularity = 32,
    Perpendicularity = 64,
    Parallelism = 128,
    Position = 256,
    Concentricity = 512,
    CircularRunout = 1024,
    Symmetry = 2048,
    TotalRunout = 4096,
    Cylindricity = 8192,
}

impl Characteristic {
    fn from_code(code: i32) -> Option<Self> {
        use Characteristic::*;
        [
            Straightness,
            Flatness,
            Circularity,
            LineProfile,
            SurfaceProfile,
            Angularity,
            Perpendicularity,
            Parallelism,
            Position,
            Concentricity,
            CircularRunout,
            Symmetry,
            TotalRunout,
            Cylindricity,
        ]
        .into_iter()
        .find(|k| *k as i32 == code)
    }

    fn validate(self, refs: &[String], diameter: bool) -> Result<()> {
        use Characteristic::*;
        match self {
            Straightness | Flatness | Circularity | Cylindricity => {
                ensure!(refs.is_empty(), "Form controls do not reference datums")
            }
            LineProfile | SurfaceProfile | Position => (),
            _ => ensure!(!refs.is_empty(), "This control requires a datum reference"),
        }
        ensure!(
            !diameter
                || matches!(
                    self,
                    Straightness
                        | Parallelism
                        | Perpendicularity
                        | Angularity
                        | Position
                        | Concentricity
                ),
            "This control does not use a cylindrical tolerance zone"
        );
        Ok(())
    }
}

/// A sheet geometry check for reusing a view/curve index from a preview.
#[derive(Deserialize, Serialize, PartialEq, JsonSchema)]
#[serde(deny_unknown_fields)]
struct CurveGuard {
    view_name: String,
    projected_type: i32,
    curve_type: i32,
    start_mm: Option<[f64; 2]>,
    end_mm: Option<[f64; 2]>,
    center_mm: Option<[f64; 2]>,
    radius_mm: Option<f64>,
}
impl CurveGuard {
    fn read(curve: &Obj) -> Result<Self> {
        let coord = |n: f64| (n * 1e6).round() / 1e6;
        let pt = |name: &str| -> Result<Option<[f64; 2]>> {
            Ok(curve
                .optional(name)?
                .as_ref()
                .map(xy)
                .transpose()?
                .map(|p| p.map(coord)))
        };
        let projected_type = curve.int("ProjectedCurveType")?;
        let radius_mm = if matches!(projected_type, 5252 | 5253) {
            let geometry = curve.obj("Segments")?.item(1)?.obj("Geometry")?;
            Some(coord(geometry.number("Radius")? * 10.))
        } else {
            None
        };
        Ok(Self {
            view_name: curve.obj("Parent")?.text("Name")?,
            projected_type,
            curve_type: curve.int("CurveType")?,
            start_mm: pt("StartPoint")?,
            end_mm: pt("EndPoint")?,
            center_mm: pt("CenterPoint")?,
            radius_mm,
        })
    }
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
struct Frame {
    /// One-based indices from inventor_curves on the active sheet.
    view_index: i32,
    curve_index: i32,
    /// Leader origin. Inventor adds its style-specific landing to this position.
    position_mm: [f64; 2],
    /// Optional intermediate leader bends from the symbol toward the drawing curve.
    #[serde(default)]
    bends_mm: Vec<[f64; 2]>,
    characteristic: Characteristic,
    /// Positive mm. Enter the design requirement, not a measured deviation.
    tolerance_mm: f64,
    /// Prefix a diameter symbol. Defaults to true for position and concentricity.
    diameter_zone: Option<bool>,
    /// Up to three unique, ordered datum references, e.g. ["A","B","C"].
    #[serde(default)]
    datums: Vec<String>,
    /// Designate this controlled feature as a datum with a native identifier.
    datum_identifier: Option<String>,
    /// Copy expected_curve from the preview to reject stale selections.
    expected_curve: Option<CurveGuard>,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GeometricTolerances {
    document_id: String,
    sheet: String,
    preview: bool,
    /// Omit or use [] with preview=true to read existing feature control frames.
    #[serde(default)]
    frames: Vec<Frame>,
    /// Optional guard from total in preview.
    expected_total: Option<i32>,
    /// Zero-based offset only for listing existing frames (100 per page).
    offset: Option<usize>,
}

fn datum_name(s: &str) -> bool {
    (1..=2).contains(&s.len()) && s.bytes().all(|b| b.is_ascii_uppercase())
}

impl Frame {
    fn tolerance(&self) -> Result<String> {
        let diameter = self.diameter_zone.unwrap_or(matches!(
            self.characteristic,
            Characteristic::Position | Characteristic::Concentricity
        ));
        self.characteristic.validate(&self.datums, diameter)?;
        let t = self.tolerance_mm;
        ensure!(
            (1e-8..=1e5).contains(&t) && ((t * 1e8).round() / 1e8 - t).abs() < 1e-12,
            "Use a positive tolerance in mm with up to eight decimal places"
        );
        // Tolerance is a formatted text field, not a quantity. Keep the unit
        // explicit even on inch templates, and use Inventor's diameter glyph.
        let prefix = if diameter {
            "<StyleOverride Font='AIGDT'>n</StyleOverride>"
        } else {
            ""
        };
        let t = (t * 1e8).round() / 1e8;
        Ok(format!("{prefix}{t} mm"))
    }

    fn validate(&self) -> Result<()> {
        ensure!(
            self.view_index > 0 && self.curve_index > 0,
            "Indices start at 1"
        );
        ensure!(self.bends_mm.len() <= 16, "Use at most 16 leader bends");
        let mut prev = self.position_mm;
        for &p in &self.bends_mm {
            ensure!(
                (p[0] - prev[0]).hypot(p[1] - prev[1]) > 0.001,
                "Coincident leader points"
            );
            prev = p;
        }
        let mut unique = BTreeSet::new();
        ensure!(
            self.datums.len() <= 3
                && self
                    .datums
                    .iter()
                    .chain(self.datum_identifier.iter())
                    .all(|x| datum_name(x) && unique.insert(x)),
            "Use up to three distinct datum references and a separate identifier (A-Z or AA-ZZ)"
        );
        self.tolerance()?;
        Ok(())
    }
}

fn validate_batch(p: &GeometricTolerances) -> Result<()> {
    ensure!(
        p.frames.len() <= 100 && (!p.frames.is_empty() || p.preview),
        "Apply 1-100 feature control frames, or preview with no frames to list them"
    );
    ensure!(
        p.offset.is_none() || p.frames.is_empty(),
        "Offset is only for listing existing frames"
    );
    for (i, f) in p.frames.iter().enumerate() {
        f.validate().with_context(|| format!("Frame {}", i + 1))?;
        ensure!(
            !p.frames[..i]
                .iter()
                .any(|prior| prior.position_mm == f.position_mm),
            "Two frame positions coincide"
        );
    }
    Ok(())
}

fn datum_check(frames: &[Frame], mut defined: BTreeSet<String>) -> Result<BTreeSet<&str>> {
    for name in frames.iter().filter_map(|f| f.datum_identifier.as_ref()) {
        ensure!(
            defined.insert(name.clone()),
            "Datum identifier {name} already exists on a frame"
        );
    }
    // A standalone datum symbol made in the UI need not be attached to a
    // feature control frame. Report such references for independent review.
    Ok(frames
        .iter()
        .flat_map(|f| &f.datums)
        .filter(|s| !defined.contains(*s))
        .map(String::as_str)
        .collect())
}

// The endpoint is a GeometryIntent. A bare leader ending at equal coordinates
// would lose the association when the view is moved.
fn attachment(frame: &Obj) -> Result<Obj> {
    frame
        .obj("Leader")?
        .obj("AllLeafNodes")?
        .item(1)?
        .obj("AttachedEntity")?
        .obj("Geometry")
}

fn read_frame(frame: &Obj, index: i32) -> Result<Value> {
    let rows = frame.obj("FeatureControlFrameRows")?;
    let mut contents = vec![];
    for i in 1..=rows.int("Count")? {
        let row = rows.item(i)?;
        let code = row.int("GeometricCharacteristic")?;
        let datums = ["DatumOne", "DatumTwo", "DatumThree"]
            .into_iter()
            .map(|k| row.text(k))
            .collect::<Result<Vec<_>>>()?;
        let datums = datums
            .into_iter()
            .filter(|s| !s.is_empty())
            .collect::<Vec<_>>();
        contents.push(
            json!({"characteristic":Characteristic::from_code(code),"code":code,
            "tolerance":row.text("Tolerance")?,"datums":datums}),
        );
    }
    let linked = attachment(frame).ok();
    let guard = linked.as_ref().and_then(|g| CurveGuard::read(g).ok());
    Ok(
        json!({"index":index,"position_mm":xy(&frame.obj("Position")?)?,
        "attached":linked.is_some(),"expected_curve":guard,
        "datum_identifier":frame.text("DatumIdentifier")?,"rows":contents}),
    )
}

fn list_frames(frames: &Obj, count: i32, offset: usize) -> Result<Value> {
    let start = offset.min(count as usize);
    let end = (start + 100).min(count as usize);
    let mut items = vec![];
    for i in start + 1..=end {
        items.push(read_frame(&frames.item(i as i32)?, i as i32)?);
    }
    Ok(
        json!({"preview":true,"total":count,"frames":items,"next_offset":(end<count as usize).then_some(end)}),
    )
}

fn create_frame(a: &Obj, s: &Obj, frames: &Obj, f: &Frame, curve: &Obj) -> Result<Obj> {
    let leader = a
        .obj("TransientObjects")?
        .make("CreateObjectCollection", vec![])?;
    for &[x, y] in std::iter::once(&f.position_mm).chain(&f.bends_mm) {
        let p = pos(a, s, x, y)?;
        leader
            .call("Add", vec![p.as_arg()])
            .context("Leader vertex")?;
    }
    let intent = s.make("CreateGeometryIntent", vec![curve.as_arg()])?;
    leader
        .call("Add", vec![intent.as_arg()])
        .context("Leader attachment")?;
    let rows = frames.make("CreateFeatureControlFrameRows", vec![])?;
    // Use the typelib defaults for optional text. Some Inventor methods
    // reject a null BSTR, even when the declared default is an empty string.
    let mut row = vec![
        (f.characteristic as i32).into(),
        f.tolerance()?.as_str().into(),
    ];
    if !f.datums.is_empty() {
        row.push(crate::com::missing()); // LowerTolerance
        for name in &f.datums {
            row.push(name.as_str().into());
        }
    }
    rows.call("Add", row).context("Control row")?;
    let mut args = vec![leader.as_arg(), rows.as_arg()];
    if let Some(name) = &f.datum_identifier {
        args.extend([false.into(), name.as_str().into()]);
    }
    frames.make("Add", args).context("Control frame")
}

pub fn geometric_tolerances(a: &Obj, p: GeometricTolerances) -> Result<Value> {
    validate_batch(&p)?;
    let (d, s) = sheet(a, &p.document_id, &p.sheet)?;
    let frames = s.obj("FeatureControlFrames")?;
    let count = frames.int("Count")?;
    ensure!(
        p.expected_total.is_none_or(|n| n == count),
        "Feature control frame count changed. Preview again"
    );
    if p.frames.is_empty() {
        return list_frames(&frames, count, p.offset.unwrap_or(0));
    }
    let mut defined = BTreeSet::new();
    for i in 1..=count {
        let name = frames.item(i)?.text("DatumIdentifier")?;
        if !name.is_empty() {
            defined.insert(name);
        }
    }
    let missing = datum_check(&p.frames, defined)?;
    let mut prepared = vec![];
    let mut plan = vec![];
    let paper = [s.number("Width")? * 10., s.number("Height")? * 10.];
    let in_sheet = |pt: [f64; 2]| (0..2).all(|k| (0.0..=paper[k]).contains(&pt[k]));
    for (i, f) in p.frames.iter().enumerate() {
        ensure!(
            in_sheet(f.position_mm) && f.bends_mm.iter().copied().all(in_sheet),
            "Frame {} or leader bend outside sheet",
            i + 1
        );
        let c = geometry(&s, f.view_index)?.item(f.curve_index)?;
        ensure!(
            c.obj("Parent")?.flag("UpToDate")?,
            "Update view {} first",
            f.view_index
        );
        let guard = CurveGuard::read(&c)?;
        ensure!(
            f.expected_curve.as_ref().is_none_or(|v| v == &guard),
            "Curve changed in frame {}. Preview again",
            i + 1
        );
        plan.push(
            json!({"view_index":f.view_index, "curve_index":f.curve_index,
            "expected_curve":guard, "position_mm":f.position_mm,"bends_mm":f.bends_mm,
            "characteristic":f.characteristic,"tolerance":f.tolerance()?,
            "datums":f.datums,"datum_identifier":f.datum_identifier}),
        );
        prepared.push((f, c, guard));
    }
    if p.preview {
        return Ok(json!({"preview":true,"total":count,"frames":plan,"unverified_datums":missing}));
    }
    transaction(a, &d, "MCP geometric tolerances", || {
        let mut created = vec![];
        for (i, (f, c, _)) in prepared.iter().enumerate() {
            created.push(
                create_frame(a, &s, &frames, f, c)
                    .with_context(|| format!("Creating frame {}", i + 1))?,
            );
        }
        ensure!(
            bool::try_from(&d.call("Update2", vec![false.into()])?)?,
            "Failed to update drawing after adding frames"
        );
        let total = frames.int("Count")?;
        ensure!(
            total == count + created.len() as i32,
            "Unexpected number of frames"
        );
        let mut items = vec![];
        for (i, (frame, (f, _, guard))) in created.iter().zip(prepared).enumerate() {
            let mut item = read_frame(frame, count + i as i32 + 1)?;
            let row = &item["rows"][0];
            ensure!(
                item["attached"] == true && item["expected_curve"] == json!(guard),
                "Frame {} is detached or linked to different geometry",
                i + 1
            );
            ensure!(
                row["code"] == f.characteristic as i32
                    && row["tolerance"] == f.tolerance()?
                    && row["datums"] == json!(f.datums)
                    && item["datum_identifier"]
                        == f.datum_identifier.as_deref().unwrap_or_default(),
                "Frame {} did not retain the control or datums. Check drawing style",
                i + 1
            );
            ensure!(
                in_sheet(xy(&frame.obj("Position")?)?),
                "Frame {} moved off sheet",
                i + 1
            );
            item["view_index"] = json!(f.view_index);
            item["curve_index"] = json!(f.curve_index);
            items.push(item);
        }
        Ok(json!({"preview":false,"total":total,"frames":items,"unverified_datums":missing}))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(name: &str, datums: &[&str]) -> Frame {
        serde_json::from_value(
            json!({"view_index":1,"curve_index":1,"position_mm":[50.,60.],
            "characteristic":name,"tolerance_mm":0.025,"datums":datums}),
        )
        .unwrap()
    }

    #[test]
    fn native_codes_and_tolerance_zone() -> Result<()> {
        for (name, code) in [
            ("flatness", 2),
            ("parallelism", 128),
            ("position", 256),
            ("cylindricity", 8192),
        ] {
            assert_eq!(json!(Characteristic::from_code(code)), name);
        }
        assert_eq!(frame("flatness", &[]).tolerance()?, "0.025 mm");
        let mut f = frame("position", &["A", "B", "C"]);
        assert_eq!(
            f.tolerance()?,
            "<StyleOverride Font='AIGDT'>n</StyleOverride>0.025 mm"
        );
        f.diameter_zone = Some(false);
        assert_eq!(f.tolerance()?, "0.025 mm");
        f.tolerance_mm = 0.00000001;
        assert_eq!(f.tolerance()?, "0.00000001 mm");
        f.tolerance_mm = 0.1 + 0.2;
        assert_eq!(f.tolerance()?, "0.3 mm");
        Ok(())
    }

    #[test]
    fn rejects_wrong_form_orientation_and_bad_datums() {
        assert!(frame("flatness", &["A"]).validate().is_err());
        assert!(frame("parallelism", &[]).validate().is_err());
        assert!(frame("position", &["B", "B"]).validate().is_err());
        assert!(frame("position", &["A", "B", "C", "D"]).validate().is_err());
        assert!(frame("perpendicularity", &["a"]).validate().is_err());
        assert!(
            frame("perpendicularity", &["<StyleOverride/>"])
                .validate()
                .is_err()
        );
        let mut f = frame("parallelism", &["A"]);
        f.datum_identifier = Some("A".into());
        assert!(f.validate().is_err());
        let mut f = frame("flatness", &[]);
        f.diameter_zone = Some(true);
        assert!(f.validate().is_err());
    }

    #[test]
    fn reject_loss_of_precision_indices_and_zero_leader_segments() {
        let mut f = frame("flatness", &[]);
        for invalid in [0., -0.2, 1e-9, 0.123456789, 1e6, f64::NAN, f64::INFINITY] {
            f.tolerance_mm = invalid;
            assert!(f.validate().is_err());
        }
        f.tolerance_mm = 0.02;
        f.curve_index = 0;
        assert!(f.validate().is_err());
        f.curve_index = 2;
        f.bends_mm.push(f.position_mm);
        assert!(f.validate().is_err());
    }

    #[test]
    fn checks_existing_and_new_datum_identifiers() -> Result<()> {
        let mut origin = frame("flatness", &[]);
        origin.datum_identifier = Some("A".into());
        let frames = [origin, frame("position", &["A", "B"])];
        assert_eq!(
            datum_check(&frames, BTreeSet::new())?,
            BTreeSet::from(["B"])
        );
        assert!(datum_check(&frames, BTreeSet::from(["A".into()])).is_err());
        assert!(datum_check(&frames, BTreeSet::from(["B".into()]))?.is_empty());
        Ok(())
    }

    #[test]
    fn empty_batch_for_listing_only() -> Result<()> {
        let mut p: GeometricTolerances = serde_json::from_value(json!({
            "document_id":"drawing","sheet":"sheet1","preview":true
        }))?;
        validate_batch(&p)?;
        p.preview = false;
        assert!(validate_batch(&p).is_err());
        p.frames.push(frame("flatness", &[]));
        validate_batch(&p)?;
        p.frames.push(frame("parallelism", &["A"]));
        assert!(validate_batch(&p).is_err());
        Ok(())
    }
}
