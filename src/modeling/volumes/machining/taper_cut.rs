//! Axial profile of a native Inventor pipe tap. The pitch cone, the physical
//! tapered wall and the cosmetic thread have three distinct sets of endpoints.
use super::*;
use bore::Diameter;
use catalog::TaperRow;

request!(TaperHole {
    standard:String,
    designation:String,
    /// Use the TappedHoleDiameter setting of the target model.
    model_diameter: Diameter,
    /// Thickness of uniform stock normal to the hole axis starting at station zero.
    stock_mm:f64,
    /// Omit for through-all. Distance to the pilot end, excluding the drill point.
    depth_mm:Option<f64>,
    tip_deg:Option<f64>,
    /// Countersink only.
    recess:Option<Recess>
});

const EPS: f64 = 1e-7;
#[derive(Serialize, Clone, Copy, Debug)]
pub(super) struct Segment {
    kind: &'static str,
    pub stations_mm: [f64; 2],
    pub diameters_mm: [f64; 2],
}
impl Segment {
    fn new(kind: &'static str, a: f64, b: f64, da: f64, db: f64) -> Self {
        Self {
            kind,
            stations_mm: [a, b],
            diameters_mm: [da, db],
        }
    }
    fn volume(&self) -> f64 {
        let [a, b] = self.diameters_mm;
        std::f64::consts::PI * (self.stations_mm[1] - self.stations_mm[0]) * (a * a + a * b + b * b)
            / 12.
    }
    fn clip(self, end: f64) -> Option<Self> {
        let [a, b] = self.stations_mm;
        let [d, e] = self.diameters_mm;
        if a >= end {
            return None;
        }
        if b <= end {
            return Some(self);
        }
        Some(Self::new(
            self.kind,
            a,
            end,
            d,
            d + (e - d) * (end - a) / (b - a),
        ))
    }
}
#[derive(Serialize, Debug)]
pub(super) struct Shape {
    model_diameter: Diameter,
    pilot_diameter_mm: f64,
    pub entry: Vec<Segment>,
    pub unseated: Option<Segment>,
    pilot_start_mm: f64,
    thread_interval_mm: [f64; 2],
    shoulder_width_mm: f64,
}
impl Shape {
    pub fn new(r: &TaperRow, mode: Diameter, seat: Option<drill::Seat>) -> Result<Self> {
        let pilot = r.tap_drill_mm;
        let slope = 2. * (r.taper_deg.to_radians() / 2.).tan();
        // Inventor anchors the taper at the wrench end of the useful
        // length. The hand-tight diameter may be rounded independently.
        let root = r.wrench_diameter_mm
            + match mode {
                Diameter::Major => r.thread_height_mm,
                Diameter::Pitch => 0.,
                Diameter::Minor => -r.thread_height_mm,
                Diameter::TapDrill => 0.,
            };
        let mouth = root + slope * r.useful_mm;
        positive(root)?;
        positive(mouth)?;
        let cone = mode != Diameter::TapDrill && mouth > pilot + EPS;
        let z = if cone {
            r.useful_mm.min((mouth - pilot) / slope)
        } else {
            0.
        };
        let last = if cone { root.max(pilot) } else { pilot };
        let unseated = cone.then(|| Segment::new("taper", 0., z, mouth, last));
        let mut entry = vec![];
        let start = seat.map_or(0., |s| s.depth);
        ensure!(
            start + EPS < r.useful_mm,
            "Countersink consumes the useful thread length"
        );
        let mut join = 0.;
        if let Some(seat) = seat {
            ensure!(
                seat.width > r.envelope() + 1e-5,
                "Recess must clear thread major diameter"
            );
            join = if cone {
                let steep = (seat.width - pilot) / seat.depth;
                ensure!(
                    steep > slope && seat.width > mouth,
                    "Countersink does not clear tapered wall"
                );
                (seat.width - mouth) / (steep - slope)
            } else {
                start
            };
            ensure!(
                !cone || join + EPS < z,
                "Countersink obscures the full taper"
            );
            entry.push(Segment::new(
                "countersink",
                0.,
                join,
                seat.width,
                if cone { mouth - slope * join } else { pilot },
            ));
        }
        if cone {
            entry.push(Segment::new("taper", join, z, mouth - slope * join, last));
        }
        Ok(Self {
            model_diameter: mode,
            pilot_diameter_mm: pilot,
            entry,
            unseated,
            pilot_start_mm: z.max(join),
            thread_interval_mm: [start, r.useful_mm],
            shoulder_width_mm: (last - pilot) / 2.,
        })
    }

    fn profile(
        &self,
        stock: f64,
        depth: Option<f64>,
        bottom: Option<drill::Bottom>,
    ) -> Result<Value> {
        positive(stock)?;
        let base = depth.unwrap_or(stock);
        positive(base)?;
        let end = bottom.map_or(base, |b| b.end());
        let mut pieces = self.entry.clone();
        if base > self.pilot_start_mm {
            pieces.push(Segment::new(
                "pilot",
                self.pilot_start_mm,
                base,
                self.pilot_diameter_mm,
                self.pilot_diameter_mm,
            ));
        }
        if end > base {
            pieces.push(Segment::new("tip", base, end, self.pilot_diameter_mm, 0.));
        }
        let layers = pieces
            .into_iter()
            .filter_map(|x| x.clip(stock))
            .collect::<Vec<_>>();
        let first = layers.first().context("No wall in stock")?;
        let last = layers.last().unwrap();
        let [a, b] = self.thread_interval_mm;
        let marked = (stock.min(b) - a).max(0.);
        let volume: f64 = layers.iter().map(Segment::volume).sum();
        ensure!(volume.is_finite(), "Invalid taper volume");
        Ok(
            json!({"segments":layers,"entry_diameter_mm":first.diameters_mm[0],
            "end_diameter_mm":last.diameters_mm[1],"removed_mm3":volume,
            "thread_in_stock_mm":marked,"thread_limits_in_stock_mm":(marked>0.).then_some([a,stock.min(b)]),
            "usable_depth_mm":base.min(stock),"penetration_mm":end.min(stock),
            "apex_depth_mm":bottom.map(|v|v.end()),"remaining_floor_mm":(stock-end).max(0.),
            "breakthrough":end>=stock,"end_kind":if end>=stock{"exit"}else if end>base{"drill_point"}else{"flat"}}),
        )
    }
}
pub fn check_depth(row: &TaperRow, limit: Option<f64>) -> Result<()> {
    // A shallow blind call can create an unhealthy feature or extend the
    // physical cone past the requested floor, even with a flat bottom.
    ensure!(
        limit.is_none_or(|h| h + EPS >= row.useful_mm),
        "Tapered blind depth is shorter than the useful thread length {} mm",
        row.useful_mm
    );
    Ok(())
}
pub fn taper_hole_profile(p: TaperHole) -> Result<Value> {
    let row = catalog::tapered_thread(&p.standard, &p.designation)?;
    check_depth(&row, p.depth_mm)?;
    ensure!(
        !matches!(
            p.recess,
            Some(Recess::Counterbore { .. } | Recess::Spotface { .. })
        ),
        "Use a countersink only"
    );
    let seat = p
        .recess
        .as_ref()
        .map(|v| drill::Seat::new(v, row.tap_drill_mm, p.depth_mm))
        .transpose()?;
    let shape = Shape::new(&row, p.model_diameter, seat)?;
    let bottom = drill::Bottom::new(row.tap_drill_mm, p.depth_mm, p.tip_deg, None)?;
    let profile = shape.profile(p.stock_mm, p.depth_mm, bottom)?;
    Ok(
        json!({"standard":p.standard,"designation":p.designation,"table":row,"stock_mm":p.stock_mm,
        "depth_mm":p.depth_mm,"geometry":shape,"profile":profile,
        "scope":"Uniform stock normal to the drill axis, station zero at entry. Uses the specified model setting and local thread table. Physical walls are clipped by the pilot and stock. Thread in stock is nominal axial marking, not load-bearing contact."}),
    )
}

// Feature.SideFaces omits the pilot and recess on some tapped holes.
// Inspect every face, retaining distinct circles at a shoulder, and
// measure the marking independently of the physical wall edges.
pub(super) fn audit(feature: &Obj, tool: &Tool, centers: &[P2]) -> Result<Value> {
    let shape = tool.pipe.as_ref().context("Missing pipe geometry")?;
    let frame = &tool.frame;
    let mut rings = vec![Vec::<[f64; 2]>::new(); centers.len()];
    let faces = feature.obj("Faces")?;
    let mut ignored = 0;
    let mut count = 0;
    for j in 1..=faces.int("Count")? {
        let f = faces.item(j)?;
        let edges = f.obj("Edges")?;
        for k in 1..=edges.int("Count")? {
            count += 1;
            ensure!(count <= 8192, "Too many edges to audit");
            let e = edges.item(k)?;
            if e.int("GeometryType")? != 5124 {
                ignored += 1;
                continue;
            }
            let g = e.obj("Geometry")?;
            let [x, y, z] = frame.local(xyz(&g.obj("Center")?)?);
            let Some(i) = centers
                .iter()
                .position(|p| (p[0] - x).hypot(p[1] - y) < 1e-5)
            else {
                ignored += 1;
                continue;
            };
            let d = g.number("Radius")? * 20.;
            if !rings[i]
                .iter()
                .any(|&[h, v]| (z - h).abs() < 1e-6 && (d - v).abs() < 1e-6)
            {
                rings[i].push([z, d]);
            }
        }
    }
    let info = feature.obj("TapInfo")?;
    let bases = info.obj("ThreadBasePoints")?;
    let delta = mul(inspect::vector(&info.obj("ThreadDirection")?)?, 10.);
    let mut marks = vec![None; centers.len()];
    for j in 1..=bases.int("Count")? {
        let base = xyz(&bases.item(j)?)?;
        let [x, y, z] = frame.local(base);
        if let Some(i) = centers
            .iter()
            .position(|p| (p[0] - x).hypot(p[1] - y) < 1e-5)
        {
            marks[i] = Some([z, frame.local(add(base, delta))[2]]);
        }
    }
    let mut expected = vec![];
    for part in &shape.entry {
        for i in 0..2 {
            let pair = [part.stations_mm[i], part.diameters_mm[i]];
            if expected.last() != Some(&pair) {
                expected.push(pair);
            }
        }
    }
    expected.push([shape.pilot_start_mm, shape.pilot_diameter_mm]);
    if let Some(depth) = tool.depth {
        expected.push([depth, shape.pilot_diameter_mm]);
    }
    let mut reports = vec![];
    for (i, mut edges) in rings.into_iter().enumerate() {
        edges.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        let missing = expected
            .iter()
            .filter(|&&[z, d]| {
                !edges
                    .iter()
                    .any(|&[h, v]| (z - h).abs() < 1e-5 && (d - v).abs() < 1e-5)
            })
            .collect::<Vec<_>>();
        let threads = marks[i].map(|v| {
            v.into_iter()
                .zip(shape.thread_interval_mm)
                .all(|(z, h)| (z - h).abs() < 1e-5)
        });
        reports.push(json!({"center_mm":centers[i],"rings_mm":edges,"missing_expected_rings_mm":missing,
            "all_expected_rings_found":missing.is_empty(),"thread_interval_mm":marks[i],"thread_matches":threads}));
    }
    Ok(
        json!({"centers":reports,"expected_rings_mm":expected,"ignored_edges":ignored,
        "scope":"Axial station and diameter of complete circular edges, in the seed cut frame. Clipped, interrupted or through cuts can lack reference rings. Additional circles need individual review."}),
    )
}

#[cfg(test)]
mod tests {
    use super::super::super::tests::block;
    use super::*;

    fn npt() -> TaperRow {
        TaperRow {
            row: 4,
            metric: false,
            pitch_mm: 25.4 / 27.,
            pipe_diameter_mm: 7.9375,
            tap_drill_mm: 5.9436,
            taper_deg: 3.5798,
            useful_mm: 6.88594,
            runout_mm: 5. * 25.4 / 27.,
            hand_tight_length_mm: 4.064,
            hand_tight_diameter_mm: 7.141972,
            wrench_length_mm: 2.82194,
            wrench_diameter_mm: 6.711696,
            thread_height_mm: 0.752602,
        }
    }
    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-7, "{a} versus {b}")
    }
    fn sink(r: &TaperRow) -> Result<drill::Seat> {
        drill::Seat::new(
            &Recess::Countersink {
                diameter_mm: 12.,
                angle_deg: 90.,
            },
            r.tap_drill_mm,
            None,
        )
    }

    #[test]
    fn npt_model_modes_and_marked_depth() -> Result<()> {
        let r = npt();
        for (mode, end) in [
            (Diameter::Minor, 5.959094),
            (Diameter::Major, 7.464298),
            (Diameter::Pitch, 6.711696),
        ] {
            let s = Shape::new(&r, mode, None)?;
            near(s.entry[0].diameters_mm[1], end);
            near(s.entry[0].diameters_mm[0], end + 0.43036869766258);
            near(s.shoulder_width_mm, (end - r.tap_drill_mm) / 2.);
        }
        let s = Shape::new(&r, Diameter::Minor, Some(sink(&r)?))?;
        near(s.entry[0].stations_mm[1], 2.895760634321);
        near(s.entry[1].diameters_mm[0], 6.20847873135801);
        near(s.thread_interval_mm[0], 3.0282);
        near(s.thread_interval_mm[1], 6.88594);
        let p = Shape::new(&r, Diameter::TapDrill, None)?;
        assert!(p.entry.is_empty());
        near(
            p.profile(24., None, None)?["removed_mm3"].as_f64().unwrap(),
            std::f64::consts::PI * 6. * r.tap_drill_mm.powi(2),
        );
        assert!(check_depth(&r, Some(5.)).is_err());
        assert!(check_depth(&r, Some(9.)).is_ok());
        Ok(())
    }
    #[test]
    fn iso_pilot_intersects_before_useful_end() -> Result<()> {
        let mut r = npt();
        r.tap_drill_mm = 6.;
        r.wrench_diameter_mm = 6.561;
        r.thread_height_mm = 0.581;
        r.useful_mm = 7.4;
        let s = Shape::new(&r, Diameter::Minor, None)?;
        near(s.entry[0].diameters_mm[1], 6.);
        near(s.shoulder_width_mm, 0.);
        near(
            s.pilot_start_mm,
            7.4 - 0.02 / (2. * (3.5798_f64.to_radians() / 2.).tan()),
        );
        near(s.thread_interval_mm[1], 7.4);
        Ok(())
    }
    #[test]
    fn native_volume_reference_cases() -> Result<()> {
        let r = npt();
        for (depth, angle, recess, expected) in [
            (None, None, false, 681.0877961709048),
            (Some(16.), None, false, 459.12559836701257),
            (Some(16.), Some(118.), false, 475.6399335100432),
            (Some(16.), Some(118.), true, 580.2647005020408),
        ] {
            let seat = if recess { Some(sink(&r)?) } else { None };
            let b = drill::Bottom::new(r.tap_drill_mm, depth, angle, None)?;
            let p = Shape::new(&r, Diameter::Minor, seat)?.profile(24., depth, b)?;
            near(p["removed_mm3"].as_f64().unwrap(), expected);
        }
        Ok(())
    }

    #[test]
    fn bounded_taper_mesh_clips_at_every_layer() -> Result<()> {
        let r = npt();
        for mode in [
            Diameter::Minor,
            Diameter::Major,
            Diameter::Pitch,
            Diameter::TapDrill,
        ] {
            for seat in [None, Some(sink(&r)?)] {
                let b = drill::Bottom::new(r.tap_drill_mm, Some(16.), Some(118.), None)?;
                let shape = Shape::new(&r, mode, seat)?;
                let drill = Drill::new(
                    [1., 2.],
                    r.tap_drill_mm,
                    seat,
                    b,
                    Some(r.envelope()),
                    Some(&shape),
                )?;
                for z in [1., 3., 4.5, 6.88594, 7., 16., 16.6, 24.] {
                    let mesh = block([-9., -9., 0.], [12., 12., z]);
                    let surface = Surface::project(&mesh, [0.; 3])?;
                    let est = drill.measure(&surface, &mesh, Some(Cap::Flat(16.)));
                    let v = shape.profile(z, Some(16.), b)?["removed_mm3"]
                        .as_f64()
                        .unwrap();
                    let [lo, hi] = est.cut;
                    assert!(
                        lo <= v && hi >= v && (hi - lo) / v < 0.00061,
                        "{mode:?} at {z}: {lo} {v} {hi}"
                    );
                }
            }
        }
        Ok(())
    }
}
