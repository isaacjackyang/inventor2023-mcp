//! A drafted tier starts at its exposed footprint, never inside the lower tier.
use super::*;

#[derive(Serialize)]
pub(super) struct Station {
    pub plane: String,
    pub base_z: D,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub draft: Option<Draft>,
}
#[derive(Serialize)]
pub(super) struct Draft {
    pub name: String,
    pub deg: f64,
}
impl Station {
    pub fn angle(&self) -> f64 {
        self.draft.as_ref().map_or(0., |d| d.deg)
    }
}
pub(super) type Ring = Vec<P3>;
impl Plan {
    pub(super) fn rest_rings(&self) -> Result<Option<Vec<(Ring, Ring)>>> {
        if self.cylindrical() || !self.pads.iter().any(|pad| pad.station.is_some()) {
            return Ok(None);
        }
        ensure!(self.pads.len() == 3, "Expected three support levels");
        let mut tiers = Vec::new();
        for pad in &self.pads {
            if let [Outline::Circle { center, diameter }] = pad.outlines.as_slice() {
                let station = pad
                    .station
                    .as_ref()
                    .context("Missing circular tier datum")?;
                let ring = |height: f64| {
                    let radius = diameter.mm / 2. - height * station.angle().to_radians().tan();
                    (0..192)
                        .map(|i| {
                            let (s, c) = (f64::from(i) * std::f64::consts::TAU / 192.).sin_cos();
                            [
                                center[0].mm + radius * c,
                                center[1].mm + radius * s,
                                station.base_z.mm + height,
                            ]
                        })
                        .collect::<Ring>()
                };
                tiers.push((ring(0.), ring(pad.depth.mm)));
                continue;
            }
            let [Outline::Polygon { points }] = &pad.outlines[..] else {
                bail!("Expected a single support outline")
            };
            ensure!(points.len() >= 3 && !pad.cut, "Expected a support polygon");
            let (z, d) = pad.station.as_ref().map_or((0., 0.), |s| {
                (s.base_z.mm, pad.depth.mm * s.angle().to_radians().tan())
            });
            let xy = points
                .iter()
                .map(|pair| pair.each_ref().map(|v| v.mm))
                .collect::<Vec<_>>();
            let at = |ring: Vec<P2>, height| {
                ring.into_iter()
                    .map(|[x, y]| [x, y, height])
                    .collect::<Ring>()
            };
            let top = at(polygon::shift(&xy, d)?, z + pad.depth.mm);
            let bottom = at(xy, z);
            tiers.push((bottom, top));
        }
        Ok(Some(tiers))
    }
    pub(super) fn rest_tier(
        &mut self,
        key: &str,
        level: &D,
        rise: &D,
        outline: Outline,
        deg: Option<f64>,
    ) {
        let draft = deg.map(|deg| {
            let name = format!("{}_{}Draft", self.prefix, key);
            self.parameters_deg.insert(name.clone(), deg);
            Draft { name, deg }
        });
        self.pad(key, rise, false, vec![outline]);
        let pad = self.pads.last_mut().expect("just inserted");
        pad.station = Some(Station {
            plane: format!("{}BasePlane", pad.name),
            base_z: level.clone(),
            draft,
        });
    }
}
struct Tier {
    top: P2,
    volume: f64,
}
fn tier([x, y]: P2, h: f64, angle: Option<f64>) -> Result<Tier> {
    let deg = angle.unwrap_or_default();
    check::taper(deg)?;
    let d = h * deg.to_radians().tan();
    let top = [x - 2. * d, y - 2. * d];
    ensure!(
        top.iter().all(|v| v.is_finite() && *v >= 0.01 - 1e-12),
        "Draft leaves less than 0.01 mm at the top of a tier"
    );
    // The cross-sectional area is quadratic in height.
    let volume = h * (x * y + 4. * (x - d) * (y - d) + top[0] * top[1]) / 6.;
    Ok(Tier { top, volume })
}
pub(super) fn generate(shape: &PlasticShape, p: &mut Plan) -> Result<()> {
    let PlasticShape::Rest {
        panel,
        center_mm,
        foot_mm,
        seat_mm,
        foot_rise_mm,
        seat_rise_mm,
        foot_draft_deg,
        seat_draft_deg,
    } = shape
    else {
        unreachable!()
    };
    let [w, h, t] = p.panel(panel, true);
    let [x, y] = p.pair("Center", *center_mm);
    let [a, b] = p.pair("FootSize", *foot_mm);
    let [u, v] = p.pair("SeatSize", *seat_mm);
    let f = p.param("FootRise", *foot_rise_mm);
    let s = p.param("SeatRise", *seat_rise_mm);
    let foot = tier(*foot_mm, f.mm, *foot_draft_deg)?;
    let seat = tier(*seat_mm, s.mm, *seat_draft_deg)?;
    let ledge = [(foot.top[0] - u.mm) / 2., (foot.top[1] - v.mm) / 2.];
    ensure!(
        ledge.iter().all(|&d| d >= 0.01 - 1e-12),
        "Foot shoulder must extend beyond seat root by at least 0.01 mm"
    );
    let gap = shapes::margin(
        &w,
        &h,
        &x,
        &y,
        a.mm.max(foot.top[0]).max(seat.top[0]),
        b.mm.max(foot.top[1]).max(seat.top[1]),
    )?;
    let shoulder = t.plus(&f);
    let top = shoulder.plus(&s);
    let lower = Outline::centered(&x, &y, &a, &b);
    let upper = Outline::centered(&x, &y, &u, &v);
    p.metrics = json!({"seat_z_mm":top.mm,"seat_area_mm2":seat.top[0]*seat.top[1],"panel_margins_mm":gap,"ledge_mm":ledge});
    if foot_draft_deg.is_some() || seat_draft_deg.is_some() {
        p.rest_tier("Foot", &t, &f, lower, *foot_draft_deg);
        p.rest_tier("Seat", &shoulder, &s, upper, *seat_draft_deg);
        p.metrics["foot_top_mm"] = json!(foot.top);
        p.metrics["seat_top_mm"] = json!(seat.top);
        p.metrics["shoulder_z_mm"] = json!(shoulder.mm);
        p.metrics["tier_volumes_mm3"] = json!([foot.volume, seat.volume]);
    } else {
        // Preserve the original XY profiles and feature stack for earlier parts.
        p.pad("Foot", &shoulder, false, vec![lower]);
        p.pad("Seat", &top, false, vec![upper]);
    }
    p.size_mm[2] = top.mm;
    p.volume_mm3 += foot.volume + seat.volume;
    Ok(())
}
