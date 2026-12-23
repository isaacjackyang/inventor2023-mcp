use super::*;
pub(super) fn steps(
    profile: &Profile,
    cut: Cut,
    origin: P3,
    sx: f64,
    sz: f64,
) -> Result<(Value, Vec<Value>)> {
    let f = profile.frame;
    let scale = |[h, r]: P2| [h * sz, r * sx];
    let mut entities = vec![];
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let mut radius = 0_f64;
    for s in &profile.path {
        let start = scale(s.start);
        let end = scale(s.end);
        lo = lo.min(start[0]);
        hi = hi.max(start[0]);
        radius = radius.max(start[1]);
        entities.push(match s.arc{
            None=>json!({"kind":"line","start":start,"end":end}),
            Some(a) if sx==sz=>json!({"kind":"arc","start":start,"mid":scale(a.mid()),"end":end}),
            Some(a)=>{
                let rotation=if sz>sx{0.}else{90.};
                let t=a.start_rad+a.sweep_rad.min(0.);
                json!({"kind":"elliptical_arc","center":scale(a.disk.center),"major_radius_mm":sz.max(sx)*a.disk.radius,
                "minor_radius_mm":sz.min(sx)*a.disk.radius,"rotation_deg":rotation,
                "start_deg":(t.to_degrees()-rotation).rem_euclid(360.),"sweep_deg":a.sweep_rad.abs().to_degrees()})
            }
        })
    }
    let mut steps = vec![
        json!({"op":"work_geometry","input":{"kind":"axis","name":"TurnAxis","origin_mm":origin,"direction":f.z}}),
        json!({"op":"work_geometry","input":{"kind":"fixed_plane","name":"TurnPlane","origin_mm":origin,"x_direction":f.z,"y_direction":f.x}}),
        json!({"op":"sketch","input":{"name":"RoundSection","plane":"TurnPlane","entities":entities}}),
        json!({"op":"revolve","input":{"name":"RoundBlank","sketch":"RoundSection","axis":"TurnAxis","direction":"positive","operation":"join","angle_deg":360}}),
    ];
    let mut features = vec![json!({"name":"RoundBlank","operation":"revolve","step":4})];
    if !matches!(cut, Cut::None) {
        let x = cut.normal(f.x);
        let y = cross(f.z, x);
        let margin = radius.max(1.) * 0.1;
        let extent = radius + margin;
        let d = cut.span() * sx;
        let (name, a, b, c, e) = match cut {
            Cut::Flat { .. } => ("ShaftFlat", lo - margin, hi + margin, d, extent),
            Cut::Slot {
                end_mm, floor_mm, ..
            } => {
                let (a, b) = if end_mm < floor_mm {
                    (lo - margin, floor_mm * sz)
                } else {
                    (floor_mm * sz, hi + margin)
                };
                ("EndSlot", a, b, -d, d)
            }
            Cut::None => unreachable!(),
        };
        steps.push(json!({"op":"work_geometry","input":{"kind":"fixed_plane","name":"MillPlane","origin_mm":sub(origin,mul(y,extent)),"x_direction":f.z,"y_direction":x}}));
        steps.push(json!({"op":"sketch","input":{"name":"MillProfile","plane":"MillPlane","entities":[{"kind":"polygon","points":[[a,c],[b,c],[b,e],[a,e]]}]}}));
        steps.push(json!({"op":"extrude","input":{"name":name,"sketch":"MillProfile","direction":"positive","operation":"cut","distance_mm":extent*2.}}));
        features.push(json!({"name":name,"operation":"cut","step":7,"start_mm":a,"end_mm":b,"lateral_mm":[c,e]}))
    }
    let recipe = json!({"steps":steps});
    Job::parse(serde_json::from_value(recipe.clone())?)?.check()?;
    Ok((recipe, features))
}
