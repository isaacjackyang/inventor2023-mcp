//! Recover the meridian of a single closed solid of revolution.
//! Use oriented rims, so a misplaced cap or inverted bore cannot silently
//! become a different valid-looking section.
use super::*;
use infer::{Frame, gap};

fn chain(mut edges: Vec<(P2, P2)>) -> Result<Vec<P2>> {
    ensure!(
        (3..=256).contains(&edges.len()),
        "Use 3 to 256 section edges"
    );
    for &(a, b) in &edges {
        ensure!(gap(a, b) > EPS, "Zero length meridian edge");
        ensure!(
            edges.iter().filter(|(p, _)| gap(*p, a) < EPS).count() == 1
                && edges.iter().filter(|(_, q)| gap(*q, a) < EPS).count() == 1,
            "Missing, reversed or ambiguous rim"
        );
    }
    edges.sort_by(|(a, _), (b, _)| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    let (first, mut next) = edges.remove(0);
    let mut path = vec![first];
    while !edges.is_empty() {
        ensure!(gap(next, first) > EPS, "Disconnected section loops");
        let index = edges
            .iter()
            .position(|(a, _)| gap(*a, next) < EPS)
            .context("Open meridian")?;
        let (a, b) = edges.swap_remove(index);
        path.push(a);
        next = b;
    }
    ensure!(gap(first, next) < EPS, "Open meridian");
    infer::area(&path)?;
    Ok(path)
}

pub(super) fn meridian(b: &Body, frame: Frame, origin: P3) -> Result<Vec<P2>> {
    let project = |c: P3, r: f64| -> Result<P2> {
        let offset = sub(c, origin);
        ensure!(
            select::norm(cross(offset, frame.z)) < EPS && (r == 0. || r > EPS),
            "Rim is off axis or degenerate"
        );
        Ok([dot(offset, frame.z), r])
    };
    let mut edges = vec![];
    let mut caps = vec![];
    for w in &b.walls {
        ensure!(
            (w.sweep - TAU).abs() < 1e-6
                && select::norm(w.moment) < 1e-6
                && parallel(unit(sub(w.a, w.b))?, frame.z),
            "Expected full coaxial walls"
        );
        let a = project(w.a, w.r)?;
        let end = project(w.b, w.end_r)?;
        // Counterclockwise in (axial position, radius). Inner walls run forward.
        let edge = if (end[0] > a[0]) == w.inward {
            (a, end)
        } else {
            (end, a)
        };
        if edge.0[1] == 0. {
            caps.push((edge.0, true))
        }
        if edge.1[1] == 0. {
            caps.push((edge.1, false))
        }
        edges.push(edge);
    }
    for plane in &b.planes {
        ensure!(
            parallel(plane.n, frame.z) && (1..=2).contains(&plane.loops.len()),
            "Expected normal disks or annuli"
        );
        let mut rims = vec![];
        for wire in &plane.loops {
            let Boundary3::Circle(c, r) = wire else {
                bail!("Expected circular section rims")
            };
            rims.push(project(*c, *r)?);
        }
        let plus = dot(plane.n, frame.z) > 0.;
        if rims.len() == 1 {
            let pole = [rims[0][0], 0.];
            rims.push(pole);
            caps.push((pole, plus));
        }
        rims.sort_by(|a, b| a[1].total_cmp(&b[1]));
        ensure!((rims[0][0] - rims[1][0]).abs() < EPS, "Noncoplanar cap");
        edges.push(if plus {
            (rims[0], rims[1])
        } else {
            (rims[1], rims[0])
        });
    }
    if !caps.is_empty() {
        ensure!(
            caps.len() == 2 && caps[0].1 != caps[1].1,
            "Expected opposite end caps"
        );
        caps.sort_by_key(|p| p.1);
        ensure!(caps[1].0[0] > caps[0].0[0] + EPS, "Inverted axis interval");
        edges.push((caps[0].0, caps[1].0));
    }
    chain(edges)
}

pub(super) fn measure(points: &[P2]) -> Result<(f64, f64, f64)> {
    let (mut vol, mut area, mut moment) = (0., 0., 0.);
    for (&[x, r], &[y, s]) in points.iter().zip(points.iter().cycle().skip(1)) {
        let h = y - x;
        let dv = -PI * h * (r * r + r * s + s * s) / 3.;
        vol += dv;
        area += PI * (r + s) * h.hypot(s - r);
        moment += x * dv - PI * h * h * (r * r + 2. * r * s + 3. * s * s) / 12.;
    }
    ensure!(
        vol.is_finite() && vol > EPS && area.is_finite() && moment.is_finite(),
        "Invalid volume of revolution"
    );
    Ok((vol, area, moment / vol))
}

pub(super) fn plan(b: &Body, p: &Reconstruct) -> Result<Value> {
    ensure!(
        p.bores.as_ref().is_none_or(Vec::is_empty),
        "Turned profiles do not expose hole parameters"
    );
    blank(b, p)
}
pub(super) fn blank(b: &Body, p: &Reconstruct) -> Result<Value> {
    let w = b
        .walls
        .first()
        .context("No wall defining the turning axis")?;
    let mut axis = sub(w.b, w.a);
    if let Some(direction) = p.axis {
        axis = direction
    } else {
        let i = (0..3)
            .max_by(|&i, &j| axis[i].abs().total_cmp(&axis[j].abs()))
            .unwrap_or(0);
        if axis[i] < 0. {
            axis = mul(axis, -1.);
        }
    }
    let frame = Frame::new(axis, p.x_direction)?;
    let center = p.center_mm.unwrap_or_default();
    check::coord(center)?;
    let factors = p.factors.unwrap_or([1.; 3]);
    let [sx, sy, sz] = factors;
    ensure!(
        factors.iter().all(|x| (1e-5..=1e4).contains(x)) && sx == sy,
        "Turning requires equal radial factors and scales from 0.00001 to 10000"
    );
    // Put the section origin on the axis, in the plane through the scaling center.
    let base = sub(w.a, mul(frame.z, dot(sub(w.a, center), frame.z)));
    let origin = add(center, mul(sub(base, center), sx));
    let original = meridian(b, frame, base)?;
    let (source, _, _) = measure(&original)?;
    if let Some(raw) = b.volume {
        ensure!(
            (raw - source).abs() < 0.001 + source * 1e-5,
            "Turned volume disagrees with the source"
        )
    }
    let (edited, diameters) =
        edit_profile(&original, p.turn_diameters.as_deref().unwrap_or_default())?;
    let (edited_volume, _, _) = measure(&edited)?;
    let scaled: Vec<P2> = edited.iter().map(|&[x, r]| [sz * x, sx * r]).collect();
    infer::area(&scaled)?;
    let (volume, area, station) = measure(&scaled)?;
    ensure!(
        (edited_volume * sx * sy * sz - volume).abs() < 0.0001 + volume * 1e-7,
        "Turned volume scaling mismatch"
    );
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for &[h, r] in &scaled {
        let q = add(origin, mul(frame.z, h));
        for i in 0..3 {
            let half = r * frame.x[i].hypot(frame.y[i]);
            min[i] = min[i].min(q[i] - half);
            max[i] = max[i].max(q[i] + half);
        }
    }
    let recipe = json!({"steps":[
        {"op":"work_geometry","input":{"kind":"axis","name":"TurnAxis","origin_mm":origin,"direction":frame.z}},
        {"op":"work_geometry","input":{"kind":"fixed_plane","name":"TurnPlane","origin_mm":origin,"x_direction":frame.z,"y_direction":frame.x}},
        {"op":"sketch","input":{"name":"TurnSection","plane":"TurnPlane","entities":[{"kind":"polygon","points":scaled}]}},
        {"op":"revolve","input":{"name":"TurnedBody","sketch":"TurnSection","axis":"TurnAxis","operation":"join","direction":"positive","angle_deg":360}}
    ]});
    Job::parse(serde_json::from_value(recipe.clone())?)?.check()?;
    Ok(json!({"method":"turned","body_count":1,"recipe":recipe,
        "features":[{"name":"TurnedBody","operation":"revolve","step":4}],
        "model":{"frame":frame,"origin_mm":base,"profile_mm":original,"diameters":diameters,"edited_profile_mm":edited,"scaled_origin_mm":origin,"scaled_profile_mm":scaled},
        "source_volume_mm3":source,"measured_source_volume_mm3":b.volume,"edited_volume_mm3":edited_volume,
        "volume_mm3":volume,"area_mm2":area,"centroid_mm":add(origin,mul(frame.z,station)),
        "bounds_mm":{"min":min,"max":max},"elliptical_cuts":false,"factors":factors,"center_mm":center,
        "scope":"A single editable full revolution. Section coordinates are axial distance and radius in mm. No recovered thread, hole parameters or original feature history."}))
}

fn edit_profile(original: &[P2], changes: &[ResizeBore]) -> Result<(Vec<P2>, Vec<Value>)> {
    let mut requested = BTreeMap::new();
    for edit in changes {
        ensure!(
            requested.insert(edit.feature.as_str(), edit).is_none(),
            "Duplicate turned diameter"
        );
    }
    let mut profile = original.to_vec();
    let mut diameters = vec![];
    for (i, &[a, r]) in original.iter().enumerate() {
        let j = (i + 1) % original.len();
        let [b, s] = original[j];
        if r <= EPS || (r - s).abs() > 1e-8 || (a - b).abs() < EPS {
            continue;
        }
        let feature = format!("TurnDiameter{:03}", diameters.len() + 1);
        let mut diameter = 2. * r;
        if let Some(edit) = requested.remove(feature.as_str()) {
            ensure!(
                (edit.expected_diameter_mm - diameter).abs() < EPS,
                "Stale turned diameter"
            );
            positive(edit.diameter_mm)?;
            diameter = edit.diameter_mm;
            ensure!(diameter > 2. * EPS, "Cylinder too small");
            profile[i][1] = diameter / 2.;
            profile[j][1] = diameter / 2.;
        }
        diameters.push(json!({"feature":feature,"internal":b>a,"stations_mm":[a,b],"original_diameter_mm":2.*r,"diameter_mm":diameter}));
    }
    ensure!(requested.is_empty(), "Unknown turned diameter");
    for i in 0..original.len() {
        let j = (i + 1) % original.len();
        let old = original[j][1] - original[i][1];
        let new = profile[j][1] - profile[i][1];
        if old.abs() <= 1e-8 {
            ensure!(
                new.abs() <= 1e-8,
                "Adjacent cylinder segments must share a diameter"
            )
        } else if (new - old).abs() > 1e-8 {
            ensure!(
                new * old.signum() > EPS,
                "Edit removes or reverses a shoulder or taper"
            );
        }
    }
    infer::area(&profile)?;
    Ok((profile, diameters))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn oriented_edges() -> Result<()> {
        let a = [0., 0.];
        let b = [4., 0.];
        let c = [4., 3.];
        let v = chain(vec![(c, a), (b, c), (a, b)])?;
        let (volume, area, z) = measure(&v)?;
        assert!((volume - 12. * PI).abs() < 1e-9);
        assert!((area - 24. * PI).abs() < 1e-9);
        assert!((z - 3.).abs() < 1e-9);
        assert!(chain(vec![(c, a), (b, c), (b, a)]).is_err());
        assert!(chain(vec![(c, a), (b, c), (a, b), (a, c)]).is_err());
        let d = [0., 3.];
        assert!(chain(vec![(a, c), (c, d), (d, b), (b, a)]).is_err());
        assert!(chain(vec![(a, b), (b, a), (c, d), (d, c)]).is_err());
        Ok(())
    }
}
