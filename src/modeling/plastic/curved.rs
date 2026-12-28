//! Circular ledges and genuine cylindrical walls. Numeric profiles, named
//! drivers and tessellated previews all use the same angular stations.
use super::*;
use std::f64::consts::{FRAC_PI_2, PI};

fn diameter(bottom: f64, rise: f64, draft: f64) -> Result<f64> {
    check::taper(draft)?;
    let top = bottom - 2. * rise * draft.to_radians().tan();
    ensure!(
        top.is_finite() && top >= 0.01,
        "Draft collapses a circular support"
    );
    Ok(top)
}
fn frustum(a: f64, b: f64, h: f64) -> f64 {
    PI * h * (a * a + a * b + b * b) / 12.
}

pub(super) fn support(shape: &PlasticShape, p: &mut Plan) -> Result<()> {
    let PlasticShape::CircularRest {
        panel,
        center_mm,
        foot_diameter_mm,
        seat_diameter_mm,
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
    let foot = p.param("FootDiameter", *foot_diameter_mm);
    let seat = p.param("SeatDiameter", *seat_diameter_mm);
    let lower = p.param("FootRise", *foot_rise_mm);
    let upper = p.param("SeatRise", *seat_rise_mm);
    let shoulder = t.plus(&lower);
    let top = shoulder.plus(&upper);
    let a = diameter(foot.mm, lower.mm, *foot_draft_deg)?;
    let b = diameter(seat.mm, upper.mm, *seat_draft_deg)?;
    let ledge = (a - seat.mm) / 2.;
    ensure!(
        ledge >= 0.01,
        "Circular shoulder must extend beyond seat by 0.01 mm"
    );
    let width = foot.mm.max(a).max(b);
    let margins = shapes::margin(&w, &h, &x, &y, width, width)?;
    let va = frustum(foot.mm, a, lower.mm);
    let vb = frustum(seat.mm, b, upper.mm);
    p.metrics = json!({"seat_z_mm":top.mm,"seat_area_mm2":PI*b*b/4.,"panel_margins_mm":margins,
        "ledge_mm":ledge,"foot_top_diameter_mm":a,"seat_top_diameter_mm":b,"shoulder_z_mm":shoulder.mm,
        "shoulder_area_mm2":PI*(a*a-seat.mm*seat.mm)/4.,"tier_volumes_mm3":[va,vb]});
    let circle = |diameter| Outline::Circle {
        center: [x.clone(), y.clone()],
        diameter,
    };
    p.rest_tier("Foot", &t, &lower, circle(foot), Some(*foot_draft_deg));
    p.rest_tier(
        "Seat",
        &shoulder,
        &upper,
        circle(seat),
        Some(*seat_draft_deg),
    );
    p.size_mm[2] = top.mm;
    p.volume_mm3 += va + vb;
    Ok(())
}

impl Plan {
    pub(super) fn circular_support(&self) -> bool {
        self.pads.iter().any(|p| {
            p.station.is_some() && matches!(p.outlines.as_slice(), [Outline::Circle { .. }])
        })
    }
    pub(super) fn cylindrical(&self) -> bool {
        matches!(
            self.pads.first().map(|p| p.outlines.as_slice()),
            Some([Outline::Sector { .. }])
        )
    }
}

#[derive(Serialize)]
pub(super) struct Sector {
    pub start_deg: f64,
    pub end_deg: f64,
    pub inner_radius_mm: f64,
    pub outer_radius_mm: f64,
    // Both native arcs have positive winding. Connect like endpoints.
    pub arcs: [Quarter; 2],
    pub end_axis: usize,
}
impl Sector {
    pub(super) fn numeric(&self) -> Vec<Value> {
        let xy = |a: &[D; 2]| a.each_ref().map(|p| p.mm);
        let [outer, inner] = &self.arcs;
        let (s, c) = self.start_deg.midpoint(self.end_deg).to_radians().sin_cos();
        let mid = |r: f64| [r * c, r * s];
        vec![
            json!({"kind":"arc","start":xy(&outer.start),"mid":mid(self.outer_radius_mm),"end":xy(&outer.end)}),
            json!({"kind":"line","start":xy(&outer.end),"end":xy(&inner.end)}),
            json!({"kind":"arc","start":xy(&inner.end),"mid":mid(self.inner_radius_mm),"end":xy(&inner.start)}),
            json!({"kind":"line","start":xy(&inner.start),"end":xy(&outer.start)}),
        ]
    }
}
fn sector(inner: &D, outer: &D, start: &D, end: &D, axis: usize) -> Outline {
    let arc = |r: &D| {
        let at = |angle: &D| {
            if angle.mm == 0. {
                return [r.clone(), D::zero()];
            }
            if angle.mm == 90. {
                return [D::zero(), r.clone()];
            }
            let (s, c) = angle.mm.to_radians().sin_cos();
            let coord = |m: f64, f: &str| D {
                mm: r.mm * m,
                expr: format!("({} * {f}({}))", r.expr, angle.expr),
            };
            [coord(c, "cos"), coord(s, "sin")]
        };
        Quarter {
            center: [D::zero(), D::zero()],
            start: at(start),
            end: at(end),
        }
    };
    Outline::Sector {
        profile: Box::new(Sector {
            start_deg: start.mm,
            end_deg: end.mm,
            inner_radius_mm: inner.mm,
            outer_radius_mm: outer.mm,
            arcs: [arc(outer), arc(inner)],
            end_axis: axis,
        }),
    }
}
pub(super) fn grill(shape: &PlasticShape, p: &mut Plan) -> Result<()> {
    let PlasticShape::CylindricalGrill {
        inner_radius_mm,
        thickness_mm,
        height_mm,
        columns,
        rows,
        window_deg,
        window_height_mm,
        web_deg,
        web_height_mm,
    } = shape
    else {
        unreachable!()
    };
    let (nx, ny) = (*columns, *rows);
    ensure!(
        nx > 0 && ny > 0 && nx.saturating_mul(ny) <= 64,
        "Use 1 to 64 cylindrical windows"
    );
    ensure!(
        (0.01..=89.99).contains(window_deg) && (0.01..=89.99).contains(web_deg),
        "Use positive window and web angles below 90 degrees"
    );
    let ri = p.param("InnerRadius", *inner_radius_mm);
    let t = p.param("Thickness", *thickness_mm);
    let ro = ri.plus(&t);
    let height = p.param("Height", *height_mm);
    let z = p.param("WindowHeight", *window_height_mm);
    let gap = p.param("WebHeight", *web_height_mm);
    let mut angle = |key: &str, value: f64| {
        let expr = format!("{}_{}", p.prefix, key);
        p.parameters_deg.insert(expr.clone(), value);
        D { mm: value, expr }
    };
    let width = angle("WindowAngle", *window_deg);
    let web = angle("WebAngle", *web_deg);
    let full = D {
        mm: 90.,
        expr: "90 deg".into(),
    };
    // Zero lengths carry mm in D::times(0). Keep degree expressions unit-pure.
    let occupied = if nx == 1 {
        width.clone()
    } else {
        width.times(nx).plus(&web.times(nx - 1))
    };
    let edge = full.less(&occupied).half();
    let base = height.less(&z.times(ny).plus(&gap.times(ny - 1))).half();
    let pitch = width.plus(&web);
    let dz = z.plus(&gap);
    let chord = |angle: f64| 2. * ri.mm * (angle.to_radians() * 0.5).sin();
    ensure!(
        ri.mm >= 0.04
            && edge.mm >= 0.01
            && base.mm >= 0.01
            && chord(edge.mm) >= 0.01
            && chord(width.mm) >= 0.02
            && (nx == 1 || chord(web.mm) >= 0.01),
        "Check cylindrical window pitch, inner arc length, axial frame and side margins"
    );
    p.pad(
        "Shell",
        &height,
        false,
        vec![sector(&ri, &ro, &D::zero(), &full, 0)],
    );
    let start = ri.half();
    let end = ro.plus(&t);
    for j in 0..ny {
        let level = base.plus(&dz.times(j));
        let holes = (0..nx)
            .map(|i| {
                let a = if i == 0 {
                    edge.clone()
                } else {
                    edge.plus(&pitch.times(i))
                };
                let b = a.plus(&width);
                // Use Y for ends nearer 0° and X near 90°. The axis must
                // not switch when the dimensions of a window change.
                sector(&start, &end, &a, &b, usize::from(2 * i + 1 < nx))
            })
            .collect();
        p.pad(&format!("Windows{}", j + 1), &z, true, holes);
        let pad = p.pads.last_mut().expect("window row");
        pad.station = Some(rest::Station {
            plane: format!("{}BasePlane", pad.name),
            base_z: level,
            draft: None,
        });
    }
    let opened = width.mm.to_radians() * z.mm * f64::from(nx * ny);
    let total = FRAC_PI_2 * height.mm;
    p.volume_mm3 = (total - opened) * (ri.mm + ro.mm) * t.mm / 2.;
    p.size_mm = [ro.mm, ro.mm, height.mm];
    p.metrics = json!({"inner_radius_mm":ri.mm,"outer_radius_mm":ro.mm,
        "sweep_deg":90.,"pitch_deg":pitch.mm,"pitch_z_mm":dz.mm,
        "border_deg":edge.mm,"border_z_mm":base.mm,"inner_border_chord_mm":chord(edge.mm),
        "inner_web_chord_mm":(nx>1).then(||chord(web.mm)),
        "window_arc_lengths_mm":[ri.mm*width.mm.to_radians(),ro.mm*width.mm.to_radians()],
        "inner_open_area_mm2":ri.mm*opened,"outer_open_area_mm2":ro.mm*opened,
        "open_fraction":opened/total});
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    fn design(shape: Value) -> Result<Plastic> {
        Ok(serde_json::from_value(
            json!({"name":"Case","shape":shape}),
        )?)
    }
    #[test]
    fn cylindrical_openings_are_exact_arcs_with_nonzero_axial_and_radial_webs() -> Result<()> {
        let mut shape = json!({"kind":"cylindrical_grill","inner_radius_mm":32,"height_mm":40,
            "thickness_mm":2,"window_deg":14,"web_deg":7,"window_height_mm":8,"web_height_mm":4,
            "rows":2,"columns":3});
        let r = plastic_plan(design(shape.clone())?)?;
        let m = &r["model"];
        let v = (40. * FRAC_PI_2 - 6. * 8. * 14_f64.to_radians()) * 66.;
        assert!((m["volume_mm3"].as_f64().unwrap() - v).abs() < 1e-8);
        assert_eq!(m["metrics"]["border_deg"], 17.);
        assert_eq!(m["metrics"]["border_z_mm"], 10.);
        assert_eq!(
            r["snapshot"]["steps"][3]["input"]["entities"]
                .as_array()
                .unwrap()
                .len(),
            12
        );
        let current = design(shape.clone())?;
        shape["window_deg"] = json!(15.);
        let change = changes(&current, &design(shape.clone())?)?;
        assert!(change.new.volume_mm3 < change.old.volume_mm3);
        shape["columns"] = json!(5);
        assert!(design(shape)?.plan().is_err());
        Ok(())
    }
    #[test]
    fn tapered_ring_shoulder_has_exact_radial_width_and_seat_area() -> Result<()> {
        let mut shape = json!({"kind":"circular_rest","panel":{"width_mm":80,"height_mm":60,"thickness_mm":2},
            "center_mm":[40,30],"foot_diameter_mm":20,"seat_diameter_mm":12,
            "foot_rise_mm":10,"seat_rise_mm":4,"foot_draft_deg":2,"seat_draft_deg":0});
        let r = plastic_plan(design(shape.clone())?)?;
        let m = &r["model"]["metrics"];
        assert!(
            (m["ledge_mm"].as_f64().unwrap() - 4. + 10. * 2_f64.to_radians().tan()).abs() < 1e-9
        );
        assert!((m["seat_area_mm2"].as_f64().unwrap() - 36. * PI).abs() < 1e-9);
        shape["seat_diameter_mm"] = json!(19.5);
        assert!(design(shape)?.plan().is_err());
        Ok(())
    }
}
