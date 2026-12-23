use super::*;
request!(TaperProfile{
    /// Exact tapered worksheet in Inventor thread.xls.
    standard:String, designation:String, internal:bool,
    /// Axial stations from the large bore mouth or small external tip, mm.
    stations_mm:Vec<f64>
});

#[derive(Serialize)]
pub(super) struct Profile {
    pub(super) included_deg: f64,
    pub(super) pitch_mm: f64,
    pub(super) gauge_distance_mm: f64,
    pub(super) gauge_diameter_mm: f64,
    pub(super) diameter_slope: f64,
    pub(super) thread_height_mm: f64,
    catalog_row: usize,
}
impl Profile {
    pub(super) fn read(standard: &str, designation: &str, internal: bool) -> Result<Self> {
        let t = catalog::wall_thread(standard, designation, None, internal, true)?;
        let angle = t.taper_deg.context("Missing taper")?;
        let slope = 2. * (angle.to_radians() / 2.).tan();
        Ok(Self {
            included_deg: angle,
            pitch_mm: t.pitch_mm,
            gauge_distance_mm: if internal {
                0.
            } else {
                t.gauge_distance_mm.context("No gauge distance")?
            },
            gauge_diameter_mm: t.gauge_pitch_mm.context("No gauge diameter")?,
            diameter_slope: if internal { -slope } else { slope },
            thread_height_mm: t.thread_height_mm.context("No thread height")?,
            catalog_row: t.row,
        })
    }
    pub(super) fn diameter(&self, s: f64) -> Result<f64> {
        ensure!(
            s.is_finite() && (0.0..=1e6).contains(&s),
            "Invalid axial station"
        );
        let d = self.gauge_diameter_mm + (s - self.gauge_distance_mm) * self.diameter_slope;
        ensure!(
            d > 0. && d.is_finite(),
            "Station reaches or exceeds cone apex"
        );
        Ok(d)
    }
}
pub fn taper_thread_profile(p: TaperProfile) -> Result<Value> {
    ensure!(
        (1..=256).contains(&p.stations_mm.len()),
        "Use 1 to 256 axial stations"
    );
    let profile = Profile::read(&p.standard, &p.designation, p.internal)?;
    let stations=p.stations_mm.iter().map(|&s|->Result<_>{
        let diameter=profile.diameter(s)?;
        Ok(json!({"station_mm":s,"pitch_diameter_mm":diameter,"pitch_radius_mm":diameter/2.,"pitches":s/profile.pitch_mm}))
    }).collect::<Result<Vec<_>>>()?;
    Ok(
        json!({"standard":p.standard,"designation":p.designation,"internal":p.internal,
        "profile":profile,"stations":stations,"origin":if p.internal{"large bore mouth"}else{"small shaft end"},
        "scope":"Nominal pitch cone from the local Inventor table. Extrapolation along the cone does not specify usable thread depth, crest, root, drill diameter, sealing or fit."}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn tip_gauge_and_bore_limits() -> Result<()> {
        let mut p = Profile {
            included_deg: 3.58,
            pitch_mm: 25.4 / 27.,
            gauge_distance_mm: 4.064,
            gauge_diameter_mm: 7.141972,
            diameter_slope: 0.0625,
            thread_height_mm: 0.75,
            catalog_row: 4,
        };
        assert!((p.diameter(0.)? - 6.887972).abs() < EPS);
        assert_eq!(p.diameter(4.064)?, p.gauge_diameter_mm);
        p.diameter_slope = -0.0625;
        p.gauge_distance_mm = 0.;
        assert!((p.diameter(4.064)? - 6.887972).abs() < EPS);
        for s in [-1., f64::NAN, 115., f64::INFINITY] {
            assert!(p.diameter(s).is_err());
        }
        Ok(())
    }
}
