use super::*;
use std::f64::consts::PI;
const MIN: f64 = 0.01;
impl Plan {
    pub(super) fn panel(&mut self, v: &Panel, base: bool) -> [D; 3] {
        let w = self.param("PanelX", v.width_mm);
        let h = self.param("PanelY", v.height_mm);
        let t = self.param("Thickness", v.thickness_mm);
        if base {
            self.pad("Base", &t, false, vec![Outline::frame(&w, &h, &D::zero())]);
        }
        self.size_mm = [w.mm, h.mm, t.mm];
        self.volume_mm3 = w.mm * h.mm * t.mm;
        [w, h, t]
    }
    pub(super) fn pair(&mut self, key: &str, v: P2) -> [D; 2] {
        [
            self.param(&format!("{key}X"), v[0]),
            self.param(&format!("{key}Y"), v[1]),
        ]
    }
}
pub(super) fn margin(w: &D, h: &D, x: &D, y: &D, dx: f64, dy: f64) -> Result<P2> {
    let gap = [
        x.mm.min(w.mm - x.mm) - dx / 2.,
        y.mm.min(h.mm - y.mm) - dy / 2.,
    ];
    ensure!(
        gap.iter().all(|&d| d >= MIN),
        "Feature crosses the panel or leaves less than 0.01 mm margin"
    );
    Ok(gap)
}
impl Outline {
    pub(super) fn round_frame(w: &D, h: &D, d: &D, a: &D) -> Self {
        let b = w.less(a);
        let c = h.less(a);
        let x = w.less(d);
        let y = h.less(d);
        let pt = |u: &D, v: &D| [u.clone(), v.clone()];
        Outline::Rounded {
            corners: Box::new([
                Quarter {
                    center: pt(&b, a),
                    start: pt(&b, d),
                    end: pt(&x, a),
                },
                Quarter {
                    center: pt(&b, &c),
                    start: pt(&x, &c),
                    end: pt(&b, &y),
                },
                Quarter {
                    center: pt(a, &c),
                    start: pt(a, &y),
                    end: pt(d, &c),
                },
                Quarter {
                    center: pt(a, a),
                    start: pt(d, a),
                    end: pt(a, d),
                },
            ]),
        }
    }
}
impl PlasticShape {
    pub(super) fn generate(&self, p: &mut Plan) -> Result<()> {
        match self {
            Self::NurbsRest { .. } | Self::NurbsGrill { .. } => {
                bail!("A NURBS support or grille requires an existing body and mount")
            }
            Self::Boss {
                panel,
                center_mm,
                outer_diameter_mm,
                bore_mm,
                bore_depth_mm,
                rise_mm,
                ribs,
            } => {
                let [w, h, t] = p.panel(panel, true);
                let [x, y] = p.pair("Center", *center_mm);
                let dia = p.param("Outer", *outer_diameter_mm);
                let bore = p.param("BoreDia", *bore_mm);
                let rise = p.param("Rise", *rise_mm);
                let r = dia.mm / 2.;
                let wall = r - bore.mm / 2.;
                ensure!(wall >= MIN, "Bore must leave a positive boss wall");
                let mut gap = margin(&w, &h, &x, &y, dia.mm, dia.mm)?;
                let height = t.plus(&rise);
                let circle = |d: D| Outline::Circle {
                    center: [x.clone(), y.clone()],
                    diameter: d,
                };
                p.pad("Barrel", &height, false, vec![circle(dia.clone())]);
                p.size_mm[2] = height.mm;
                p.volume_mm3 += PI * (r * r * rise.mm - height.mm * (bore.mm / 2.).powi(2));
                let mut extra = 0.;
                if let Some(v) = ribs {
                    let a = p.param("RibWidth", v.width_mm);
                    let span = p.param("RibSpan", v.span_mm);
                    let z = p.param("RibRise", v.rise_mm);
                    ensure!(
                        z.mm <= rise.mm
                            && span.mm >= dia.mm + 2. * MIN
                            && a.mm * 2f64.sqrt() < dia.mm - MIN,
                        "Rib overlap must stay within barrel and span must exceed diameter"
                    );
                    gap = margin(&w, &h, &x, &y, span.mm, span.mm)?;
                    p.pad(
                        "RibX",
                        &t.plus(&z),
                        false,
                        vec![Outline::centered(&x, &y, &span, &a)],
                    );
                    p.pad(
                        "RibY",
                        &t.plus(&z),
                        false,
                        vec![Outline::centered(&x, &y, &a, &span)],
                    );
                    let half = a.mm / 2.;
                    let strip =
                        2. * (half * (r * r - half * half).sqrt() + r * r * (half / r).asin());
                    extra = 2. * z.mm * (a.mm * span.mm - strip);
                    p.volume_mm3 += extra;
                }
                p.pad("Bore", &height.plus(&t), true, vec![circle(bore.clone())]);
                p.metrics = json!({"wall_mm":wall,"rib_added_mm3":extra,"panel_margins_mm":gap});
                if let Some(depth) = bore_depth_mm {
                    let depth = p.param("BoreDepth", *depth);
                    let mut floor = height.less(&depth);
                    ensure!(
                        depth.mm <= height.mm - MIN,
                        "Blind bore must leave at least 0.01 mm below the floor"
                    );
                    // The subtraction 16 - 15.99 falls just below 0.01 in binary64.
                    floor.mm = floor.mm.max(MIN);
                    // The join overlaps the barrel by half its wall thickness.
                    // All sketches keep the original XY datum, including after a resize.
                    p.pad(
                        "BoreFloor",
                        &floor,
                        false,
                        vec![circle(dia.plus(&bore).half())],
                    );
                    let restored = PI * (bore.mm / 2.).powi(2) * floor.mm;
                    p.volume_mm3 += restored;
                    p.metrics["floor_z_mm"] = json!(floor.mm);
                    p.metrics["bore_depth_mm"] = json!(depth.mm);
                    p.metrics["bore_removed_mm3"] = json!(PI * (bore.mm / 2.).powi(2) * depth.mm);
                }
            }
            Self::Grill {
                panel,
                columns,
                rows,
                window_mm,
                web_mm,
            } => {
                let (nx, ny) = (*columns, *rows);
                ensure!(
                    nx > 0 && ny > 0 && nx.saturating_mul(ny) <= 64,
                    "Use 1 to 64 windows"
                );
                let [w, h, t] = p.panel(panel, true);
                let [a, b] = p.pair("Window", *window_mm);
                let [dx, dy] = p.pair("Web", *web_mm);
                let px = a.plus(&dx);
                let py = b.plus(&dy);
                let sx = w.less(&a.times(nx).plus(&dx.times(nx - 1))).half();
                let sy = h.less(&b.times(ny).plus(&dy.times(ny - 1))).half();
                ensure!(
                    sx.mm >= MIN && sy.mm >= MIN,
                    "Window grid leaves insufficient frame"
                );
                let mut holes = vec![];
                for j in 0..ny {
                    for i in 0..nx {
                        holes.push(Outline::rect(
                            &sx.plus(&px.times(i)),
                            &sy.plus(&py.times(j)),
                            &a,
                            &b,
                        ));
                    }
                }
                p.pad("Windows", &t.times(2), true, holes);
                let area = a.mm * b.mm * f64::from(nx * ny);
                p.volume_mm3 -= area * t.mm;
                p.metrics = json!({"open_area_mm2":area,"open_fraction":area/(w.mm*h.mm),"pitch_mm":[px.mm,py.mm],"border_mm":[sx.mm,sy.mm]});
            }
            Self::Lip {
                panel,
                side,
                inset_mm,
                wall_mm,
                rise_mm,
                side_gap_mm,
                end_gap_mm,
                corner_chamfer_mm,
                corner_radius_mm,
            } => {
                let tongue = *side == LipSide::Tongue;
                let [w, h, t] = p.panel(panel, tongue);
                let i = p.param("Inset", *inset_mm);
                let wall = p.param("Wall", *wall_mm);
                let z = p.param("Rise", *rise_mm);
                let g = p.param("SideGap", *side_gap_mm);
                let e = p.param("EndGap", *end_gap_mm);
                let j = i.plus(&wall);
                let lo = i.less(&g);
                let hi = j.plus(&g);
                let depth = z.plus(&e);
                let floor = t.less(&depth);
                ensure!(
                    lo.mm >= MIN && w.mm.min(h.mm) - 2. * hi.mm >= MIN && floor.mm >= MIN,
                    "Check groove inner and outer edges, panel thickness and end gap"
                );
                ensure!(
                    corner_radius_mm.is_none() || corner_chamfer_mm.is_none(),
                    "Choose round corners or chamfers, not both"
                );
                let radius = corner_radius_mm.map(|v| p.param("CornerRadius", v));
                if let Some(r) = &radius {
                    ensure!(
                        r.mm - wall.mm - g.mm >= MIN - 1e-12
                            && w.mm.min(h.mm) - 2. * (i.mm + r.mm) >= MIN - 1e-12,
                        "Rounded lip must retain positive inner groove radius and straight sides of at least 0.01 mm"
                    );
                }
                let corner = corner_chamfer_mm.map(|mm| p.param("Chamfer", mm));
                // A side offset v moves the diagonal by sqrt(2)*v in x+y.
                // Relative to the new square corner each leg shortens by (2-sqrt(2))*v.
                let leg = |d: &D| {
                    let Some(c) = &corner else { return D::zero() };
                    let shift = d.less(&i);
                    let k = 2. - std::f64::consts::SQRT_2;
                    c.less(&D {
                        mm: shift.mm * k,
                        expr: format!("({} * {k:.16})", shift.expr),
                    })
                };
                if corner.is_some() {
                    ensure!(
                        leg(&hi).mm >= MIN && w.mm.min(h.mm) - 2. * (hi.mm + leg(&hi).mm) >= MIN,
                        "Chamfer must leave an octagonal tongue and groove with positive corner legs and flats"
                    );
                }
                let area = |d: &D| {
                    (w.mm - 2. * d.mm) * (h.mm - 2. * d.mm)
                        - 2. * leg(d).mm.powi(2)
                        - radius
                            .as_ref()
                            .map_or(0., |r| (4. - PI) * (r.mm - (d.mm - i.mm)).powi(2))
                };
                let frame = |d: &D| {
                    if let Some(r) = &radius
                        && d.mm != 0.
                    {
                        // Offsetting changes every radius, leaving the four centers fixed.
                        return Outline::round_frame(&w, &h, d, &i.plus(r));
                    }
                    if corner.is_none() || d.mm == 0. {
                        return Outline::frame(&w, &h, d);
                    }
                    let end = d.plus(&leg(d));
                    let x = w.less(d);
                    let y = h.less(d);
                    let a = w.less(&end);
                    let b = h.less(&end);
                    Outline::Polygon {
                        points: vec![
                            [end.clone(), d.clone()],
                            [a.clone(), d.clone()],
                            [x.clone(), end.clone()],
                            [x, b.clone()],
                            [a, y.clone()],
                            [end.clone(), y],
                            [d.clone(), b],
                            [d.clone(), end],
                        ],
                    }
                };
                if tongue {
                    p.pad("Tongue", &t.plus(&z), false, vec![frame(&i), frame(&j)]);
                    p.volume_mm3 += (area(&i) - area(&j)) * z.mm;
                    p.size_mm[2] += z.mm;
                } else {
                    p.pad("Floor", &floor, false, vec![frame(&D::zero())]);
                    p.pad("Rim", &t, false, vec![frame(&D::zero()), frame(&lo)]);
                    p.pad("Island", &t, false, vec![frame(&hi)]);
                    p.volume_mm3 -= (area(&lo) - area(&hi)) * depth.mm;
                }
                p.metrics = json!({"groove_width_mm":wall.mm+2.*g.mm,"groove_depth_mm":depth.mm,"floor_mm":floor.mm,
 "side_gap_mm":g.mm,"end_gap_mm":e.mm,"socket_to_tongue":{"rotation":[[1,0,0],[0,-1,0],[0,0,-1]],"translation_mm":[0.,h.mm,2.*t.mm]}});
                if let Some(r) = &radius {
                    p.metrics["corner_radii_mm"] = json!({"tongue_outer":r.mm,"tongue_inner":r.mm-wall.mm,"socket_outer":r.mm+g.mm,"socket_inner":r.mm-wall.mm-g.mm});
                }
                if let Some(c) = &corner {
                    p.metrics["chamfer_legs_mm"] = json!({"tongue_outer":c.mm,"tongue_inner":leg(&j).mm,"socket_outer":leg(&lo).mm,"socket_inner":leg(&hi).mm});
                }
            }
            Self::PolygonRest { .. } => polygon::support(self, p)?,
            Self::ProfileGrill { .. } => polygon::grill(self, p)?,
            Self::Rest { .. } => rest::generate(self, p)?,
            Self::CircularRest { .. } => curved::support(self, p)?,
            Self::CylindricalGrill { .. } => curved::grill(self, p)?,
            Self::SnapFit {
                side,
                arm_mm,
                width_mm,
                length_mm,
                tooth_mm,
                land_mm,
                ramp_mm,
                engagement_mm,
                gap_mm,
                keeper_mm,
            } => {
                let a = p.param("Arm", *arm_mm);
                let w = p.param("Width", *width_mm);
                let l = p.param("Length", *length_mm);
                let t = p.param("Tooth", *tooth_mm);
                let flat = p.param("Land", *land_mm);
                let ramp = p.param("Ramp", *ramp_mm);
                let lock = p.param("Engagement", *engagement_mm);
                let g = p.param("Gap", *gap_mm);
                let k = p.param("KeeperDepth", *keeper_mm);
                let base = a.times(2);
                let shoulder = base.plus(&l);
                let tip = shoulder.plus(&flat).plus(&ramp);
                let top = a.times(3);
                let peak = top.plus(&t);
                let bottom = base.less(&lock).less(&g);
                let ceiling = peak.less(&lock);
                let root_h = a.times(4);
                let at = shoulder.mm - g.mm - k.mm;
                ensure!(
                    t.mm <= a.mm
                        && t.mm - lock.mm >= g.mm
                        && bottom.mm >= MIN
                        && at - base.mm >= MIN,
                    "Check tooth height, engagement, gap and available arm length"
                );
                if *side == SnapSide::Hook {
                    let zero = D::zero();
                    let polygon = [
                        (&zero, &zero),
                        (&base, &zero),
                        (&base, &base),
                        (&tip, &base),
                        (&tip, &top),
                        (&shoulder.plus(&flat), &peak),
                        (&shoulder, &peak),
                        (&shoulder, &top),
                        (&base, &top),
                        (&base, &root_h),
                        (&zero, &root_h),
                    ];
                    let points = polygon
                        .into_iter()
                        .map(|(x, y)| [x.clone(), y.clone()])
                        .collect();
                    p.pad("Hook", &w, false, vec![Outline::Polygon { points }]);
                    p.size_mm = [tip.mm, root_h.mm, w.mm];
                    p.volume_mm3 = (base.mm * root_h.mm
                        + (tip.mm - base.mm) * a.mm
                        + t.mm * (flat.mm + ramp.mm / 2.))
                        * w.mm;
                } else {
                    // Local X,Y,Z of the keeper are hook Y,Z,X.
                    let wide = w.plus(&g.times(2));
                    let high = wide.plus(&a.times(2));
                    let outer = root_h.plus(&a);
                    let window = ceiling.less(&bottom);
                    p.pad(
                        "Keeper",
                        &k,
                        false,
                        vec![
                            Outline::frame(&outer, &high, &D::zero()),
                            Outline::rect(&bottom, &a, &window, &wide),
                        ],
                    );
                    p.size_mm = [outer.mm, high.mm, k.mm];
                    p.volume_mm3 = (outer.mm * high.mm - window.mm * wide.mm) * k.mm;
                }
                p.metrics = json!({"engagement_mm":lock.mm,"lateral_gap_mm":g.mm,"axial_gap_mm":g.mm,"underside_gap_mm":lock.mm+g.mm,
 "shoulder_x_mm":shoulder.mm,"window_y_mm":[bottom.mm,ceiling.mm],"ramp_angle_deg":t.mm.atan2(ramp.mm).to_degrees(),
 "keeper_to_hook":{"rotation":[[0,0,1],[1,0,0],[0,1,0]],"translation_mm":[at,0.,-a.mm-g.mm]}});
            }
        }
        Ok(())
    }
}
