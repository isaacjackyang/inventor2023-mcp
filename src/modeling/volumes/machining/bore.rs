//! Keep the modeled cylinder, thread envelope and recommended drill distinct.
use super::*;

#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy, PartialEq, Debug)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Diameter {
    Major,
    Minor,
    Pitch,
    TapDrill,
}
impl Diameter {
    fn setting(code: i32) -> Result<Self> {
        Ok(match code {
            21761 => Self::Major,
            21762 => Self::Minor,
            21763 => Self::Pitch,
            21764 => Self::TapDrill,
            _ => bail!("Unsupported TappedHoleDiameter setting {code}"),
        })
    }
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(super) struct Tap {
    /// Exact internal straight or tapered worksheet in thread.xls.
    standard: String,
    designation: String,
    /// Required for straight threads, e.g. 6H. Omit for taper.
    class: Option<String>,
    /// True for a tapered pipe thread. Depth and diameter come from the table and Inventor.
    tapered: Option<bool>,
    left_handed: Option<bool>,
    /// Partial depth from the cutting plane or recess bottom, including through holes.
    /// Needs continuous stock over the major diameter in a single selected body. Omit for full depth.
    thread_depth_mm: Option<f64>,
    /// Offline default tap_drill. When live, an explicit value must match the assembly setting.
    model_diameter: Option<Diameter>,
}
#[derive(Serialize)]
pub(super) struct Bore {
    pub diameter_mm: f64,
    pub spacing_diameter_mm: f64,
    kind: &'static str,
    model_diameter: Option<Diameter>,
    diameter_source: &'static str,
    pub thread: Option<catalog::ThreadRow>,
    pub taper: Option<catalog::TaperRow>,
    pub native_diameter_setting: Option<Diameter>,
    pub thread_depth_mm: Option<f64>,
}
impl Bore {
    pub fn resolve(
        diameter: Option<f64>,
        tap: Option<&Tap>,
        clearance: Option<&Clearance>,
        active: Option<&Obj>,
    ) -> Result<Self> {
        let (d, kind, source) = match (diameter, tap, clearance) {
            (Some(d), None, None) => (d, "drill", "input"),
            (None, None, Some(c)) => (c.diameter()?, "clearance", "clearance.xls"),
            (None, Some(t), None) => return t.resolve(active),
            _ => bail!("Specify exactly one of diameter_mm, tap or clearance"),
        };
        positive(d)?;
        Ok(Self {
            diameter_mm: d,
            spacing_diameter_mm: d,
            kind,
            model_diameter: None,
            diameter_source: source,
            thread: None,
            taper: None,
            native_diameter_setting: None,
            thread_depth_mm: None,
        })
    }
    pub fn verify_cylinder(&self, feature: &Obj) -> Result<f64> {
        let faces = feature.obj("SideFaces")?;
        let mut found = Vec::new();
        for i in 1..=faces.int("Count")? {
            let face = faces.item(i)?;
            if face.int("SurfaceType")? == 5891 {
                let actual = face.obj("Geometry")?.number("Radius")? * 20.;
                if (actual - self.diameter_mm).abs() < 1e-5 {
                    return Ok(actual);
                }
                found.push(actual);
            }
        }
        bail!(
            "Expected {} mm cylinder on hole side faces, found {found:?}. Check design data and model diameter setting.",
            self.diameter_mm
        )
    }
}

impl Tap {
    fn resolve(&self, active: Option<&Obj>) -> Result<Bore> {
        let (mode, source) = if let Some(c) = active {
            let setting = c
                .obj("Document")?
                .interface(crate::com::Dispatch::Assembly)?
                .obj("ModelingSettings")?
                .int("TappedHoleDiameter")?;
            let mode = Diameter::setting(setting)?;
            ensure!(
                self.model_diameter.is_none_or(|d| d == mode),
                "Requested diameter does not match active assembly setting {mode:?}"
            );
            (mode, "assembly_setting")
        } else if let Some(mode) = self.model_diameter {
            (mode, "offline_input")
        } else {
            (Diameter::TapDrill, "offline_default")
        };
        if self.tapered.unwrap_or(false) {
            ensure!(
                self.class.is_none()
                    && self.thread_depth_mm.is_none()
                    && self.model_diameter.is_none(),
                "Tapered taps use automatic length and diameter. Omit class, thread_depth_mm and model_diameter"
            );
            let r = catalog::tapered_thread(&self.standard, &self.designation)?;
            return Ok(Bore {
                diameter_mm: r.tap_drill_mm,
                spacing_diameter_mm: r.envelope(),
                kind: "tapered_tap",
                model_diameter: None,
                diameter_source: "reference_tap_drill",
                thread: None,
                thread_depth_mm: None,
                native_diameter_setting: active.map(|_| mode),
                taper: Some(r),
            });
        }
        let row = catalog::internal_thread(
            &self.standard,
            &self.designation,
            self.class.as_deref().context(
                "Specify the straight tap class or set tapered=true for a tapered pipe thread",
            )?,
        )?;
        let d = match mode {
            Diameter::TapDrill => row
                .tap_drill_mm
                .context("No tap drill in this thread row")?,
            Diameter::Minor => row.minor_min_mm,
            Diameter::Major => row.major_min_mm,
            Diameter::Pitch => row.pitch_min_mm,
        };
        positive(d)?;
        let spacing = row.major_max_mm.unwrap_or(row.major_min_mm).max(d);
        Ok(Bore {
            diameter_mm: d,
            spacing_diameter_mm: spacing,
            kind: "tap",
            model_diameter: Some(mode),
            diameter_source: source,
            thread: Some(row),
            taper: None,
            native_diameter_setting: active.map(|_| mode),
            thread_depth_mm: self.thread_depth_mm,
        })
    }
    pub fn validate_depth(&self, depth: Option<f64>, seat: Option<drill::Seat>) -> Result<()> {
        if let Some(v) = self.thread_depth_mm {
            positive(v)?;
            // Through-all has no nominal cap. The preview checks the selected solids.
            let Some(limit) = depth else {
                return Ok(());
            };
            let usable = limit - seat.map_or(0., |s| s.depth);
            ensure!(
                v < usable - 1e-6,
                "Partial tap must be shorter than the cylindrical section. Omit thread_depth_mm for full depth"
            );
        }
        Ok(())
    }
    // Inventor 2023 can reset a tapered left-hand designation to right
    // during AddDrilled / AddCSink. Reassign the complete object before
    // recompute, then verify the persisted hand as well as the table row.
    pub fn restore_hand(&self, holes: &Obj, f: &Obj) -> Result<()> {
        if self.tapered == Some(true)
            && f.obj("TapInfo")?.flag("RightHanded")? == self.left_handed.unwrap_or(false)
        {
            f.set_ref("TapInfo", &self.info(holes)?)?;
        }
        Ok(())
    }
    pub fn info(&self, holes: &Obj) -> Result<Obj> {
        let mut args = vec![
            (!self.left_handed.unwrap_or(false)).into(),
            self.standard.as_str().into(),
            self.designation.as_str().into(),
        ];
        if self.tapered.unwrap_or(false) {
            return holes.make("CreateTaperedTapInfo", args);
        }
        args.push(self.class.as_deref().context("Missing class")?.into());
        args.push(self.thread_depth_mm.is_none().into());
        if let Some(depth) = self.thread_depth_mm {
            args.push((depth / 10.).into())
        }
        holes.make("CreateTapInfo", args)
    }
    pub fn verify(&self, feature: &Obj, bore: &Bore) -> Result<Option<f64>> {
        ensure!(feature.flag("Tapped")?, "Expected a tapped hole");
        let info = feature.obj("TapInfo")?;
        let row = bore.thread.as_ref().context("Missing thread row")?;
        ensure!(
            (info.text("ThreadTypeIdentifier")? == self.standard
                || info.text("ThreadType")? == self.standard)
                && info.text("ThreadDesignation")? == self.designation
                && info.text("Class")? == self.class.as_deref().context("Missing class")?
                && info.flag("Metric")? == row.metric
                && info.flag("RightHanded")? != self.left_handed.unwrap_or(false)
                && info.flag("FullTapDepth")? == self.thread_depth_mm.is_none(),
            "Thread definition mismatch"
        );
        if let Some(depth) = self.thread_depth_mm {
            let measured = info.obj("ThreadDepth")?.number("Value")? * 10.;
            ensure!((measured - depth).abs() < 1e-6, "Thread depth mismatch");
            return Ok(Some(measured));
        }
        Ok(None)
    }
}

pub(super) fn verify_clearance(c: &Clearance, feature: &Obj) -> Result<()> {
    ensure!(
        feature.flag("IsClearanceHole")?,
        "Expected a clearance hole"
    );
    let info = feature.obj("ClearanceInfo")?;
    ensure!(
        info.text("FastenerStandard")? == c.standard
            && info.text("FastenerType")? == c.fastener
            && info.text("FastenerSize")? == c.size
            && info.int("FastenerFitType")? == c.fit_code(),
        "Clearance hole definition mismatch"
    );
    Ok(())
}

impl Tap {
    pub fn verify_taper(&self, feature: &Obj, row: &catalog::TaperRow) -> Result<Value> {
        ensure!(feature.flag("Tapped")?, "Expected a tapered tapped hole");
        let info = feature.obj("TapInfo")?;
        ensure!(
            info.flag("Internal")?
                && (info.text("ThreadTypeIdentifier")? == self.standard
                    || info.text("ThreadType")? == self.standard)
                && info.text("ThreadDesignation")? == self.designation
                && info.flag("Metric")? == row.metric
                && info.flag("RightHanded")? != self.left_handed.unwrap_or(false),
            "Tapered thread definition mismatch"
        );
        // Unlike ordinary Inventor lengths, these thread-table properties
        // use worksheet units (mm or inches), not database centimeters.
        let scale = if row.metric { 1. } else { 25.4 };
        let mut measured = json!({});
        for (key, expected) in [
            ("Pitch", row.pitch_mm),
            ("TapDrillDiameter", row.tap_drill_mm),
            ("OutsidePipeDiameter", row.pipe_diameter_mm),
            ("EngagementLength", row.hand_tight_length_mm),
            ("WrenchMakeupLength", row.wrench_length_mm),
        ] {
            let actual = info.number(key)? * scale;
            ensure!(
                (actual - expected).abs() <= 1e-5,
                "Tapered thread {key} differs from the reviewed table"
            );
            measured[key] = json!(actual);
        }
        let faces = feature.obj("SideFaces")?;
        let mut walls = vec![];
        let mut taper_found = false;
        let mut cylindrical = false;
        for i in 1..=faces.int("Count")? {
            let face = faces.item(i)?;
            match face.int("SurfaceType")? {
                5891 => {
                    let d = face.obj("Geometry")?.number("Radius")? * 20.;
                    positive(d)?;
                    cylindrical = true;
                    walls.push(json!({"face":i,"kind":"cylinder","diameter_mm":d}));
                }
                5893 => {
                    let cone = face.obj("Geometry")?;
                    let angle = 2. * cone.number("HalfAngle")?.abs().to_degrees();
                    let matches = (angle - row.taper_deg).abs() < 0.001;
                    taper_found |= matches;
                    walls.push(json!({"face":i,"kind":"cone","included_deg":angle,"matches_taper":matches}));
                }
                _ => {}
            }
        }
        ensure!(
            taper_found || cylindrical,
            "No modeled cylinder or matching tapered side wall found"
        );
        Ok(
            json!({"standard":self.standard,"designation":self.designation,"right_handed":info.flag("RightHanded")?,
            "table_values_mm":measured,"full_thread_depth":info.flag("FullThreadDepth")?,
            "matching_cone":taper_found,"side_faces":walls}),
        )
    }
}
