//! Recover an annular axial section crossed by a centered through drilling.
//! Evaluate the common volume and the areas of both drilled openings.
//! Coordinates in the bore plane are y=r sin(t), z=h cos(t).
use super::*;

#[derive(Clone, Copy, Debug)]
pub(super) struct Drill {
    pub(super) direction: P3,
    pub(super) center: P3,
    pub(super) radius: f64,
}
fn axis_data(g: &Obj) -> Result<(P3, P3)> {
    Ok((
        xyz(&g.obj("BasePoint")?)?,
        unit(inspect::vector(&g.obj("AxisVector")?)?)?,
    ))
}
pub(super) struct Input {
    blank: Body,
    bores: Vec<Drill>,
    measured: Option<(f64, f64)>,
    traces: Vec<Vec<P3>>,
}
pub(super) fn other_wall(face: &Obj, axis: P3) -> Result<bool> {
    let (_, v) = axis_data(&face.obj("Geometry")?)?;
    Ok(dot(v, axis).abs() < 1e-7)
}
pub(super) fn read(b: &Obj) -> Result<Input> {
    let faces = b.obj("Faces")?;
    let count = faces.int("Count")?;
    ensure!((4..=256).contains(&count), "Invalid drilled solid");
    let mut axis = None;
    let mut base = None;
    let mut area = 0.;
    for i in 1..=count {
        let face = faces.item(i)?;
        match face.int("SurfaceType")? {
            5890 => {
                let n = select::normal(&face)?;
                ensure!(axis.is_none_or(|v| parallel(n, v)), "Nonparallel caps");
                axis = Some(n);
            }
            5891 => (),
            _ => bail!("Use cylindrical walls"),
        }
        area += face.obj("Evaluator")?.number("Area")? * 100.;
    }
    let axis = axis.context("Missing axial face")?;
    let mut bores: Vec<Drill> = vec![];
    for i in 1..=count {
        let face = faces.item(i)?;
        if face.int("SurfaceType")? != 5891 {
            continue;
        }
        let g = face.obj("Geometry")?;
        let (p, v) = axis_data(&g)?;
        if parallel(v, axis) {
            ensure!(
                base.is_none_or(|q| select::norm(cross(sub(q, p), axis)) < EPS),
                "Different cylinder axes"
            );
            base = Some(p);
        } else {
            ensure!(
                dot(axis, v).abs() < 1e-7 && select::radial_inward(&face)?,
                "Expected radial drill"
            );
            bores.push(Drill {
                direction: v,
                center: p,
                radius: g.number("Radius")? * 10.,
            });
        }
    }
    base.context("Missing turning center")?;
    ensure!(!bores.is_empty(), "Missing transverse cylinder");
    let edges = b.obj("Edges")?;
    let mut samples = vec![];
    ensure!((4..=512).contains(&edges.int("Count")?), "Edge limit");
    for i in 1..=edges.int("Count")? {
        let edge = edges.item(i)?;
        match edge.int("GeometryType")? {
            5122..=5125 => (),
            5128 => {
                let adjacent = edge.obj("Faces")?;
                ensure!(adjacent.int("Count")? == 2, "Unpaired edge");
                let mut radial = 0;
                for k in 1..=2 {
                    let face = adjacent.item(k)?;
                    ensure!(face.int("SurfaceType")? == 5891, "Expected cylinders");
                    if other_wall(&face, axis)? {
                        radial += 1;
                    }
                }
                ensure!(radial == 1, "Not a cross drilling");
                samples.push(edge.obj("Evaluator")?.edge_samples(32)?);
            }
            _ => bail!("Unsupported trim"),
        }
    }
    ensure!(!samples.is_empty(), "Missing intersection traces");
    let mut blank = Body::native_filtered(b, Some(axis))?;
    blank.volume = None;
    Ok(Input {
        blank,
        bores,
        measured: Some((b.precise_volume_cm3()? * 1000., area)),
        traces: samples,
    })
}

fn section(path: &[P2], z: f64, r: f64) -> Result<[f64; 2]> {
    let mut radii = vec![];
    for (&[a, x], &[b, y]) in path.iter().zip(path.iter().cycle().skip(1)) {
        if a.min(b) > z + r + EPS || a.max(b) < z - r - EPS {
            continue;
        }
        ensure!(
            a.min(b) < z - r - EPS && a.max(b) > z + r + EPS && (x - y).abs() < EPS,
            "Bore reaches a step, taper or end face"
        );
        radii.push(x);
    }
    ensure!(radii.len() == 2, "Expected a single annular section");
    radii.sort_by(f64::total_cmp);
    let (inner, outer) = (radii[0], radii[1]);
    ensure!(
        r > EPS && (inner == 0. || inner > r + EPS) && outer > r.max(inner) + EPS,
        "Radial hole breaks through its support"
    );
    Ok([inner, outer])
}

fn integrate([inner, outer]: [f64; 2], r: f64, h: f64, n: usize) -> [f64; 2] {
    let mut v = 0.;
    let mut a = 0.;
    let dt = PI / (2. * n as f64);
    for i in 0..=n {
        let (sin, cos) = (i as f64 * dt).sin_cos();
        let w = if i == 0 || i == n {
            1.
        } else if i % 2 == 1 {
            4.
        } else {
            2.
        };
        let y = r * sin;
        let high = (outer * outer - y * y).sqrt();
        let mut length = high;
        let mut surface = outer / high;
        if inner > 0. {
            let low = (inner * inner - y * y).sqrt();
            length -= low;
            surface += inner / low;
        }
        let strip = r * h * cos * cos;
        v += w * length * strip;
        a += w * (length * (r * cos).hypot(h * sin) - surface * strip);
    }
    [v * 8. * dt / 3., a * 8. * dt / 3.]
}
fn measures(pair: [f64; 2], r: f64, h: f64) -> Result<[f64; 2]> {
    let mut prev = integrate(pair, r, h, 32);
    for n in [64, 128, 256, 512, 1024, 2048, 4096] {
        let next = integrate(pair, r, h, n);
        if (0..2).all(|i| (prev[i] - next[i]).abs() < 1e-8 + next[i].abs() * 1e-10) {
            return Ok(next);
        }
        prev = next;
    }
    bail!("Cylinder intersection integration did not converge")
}
fn coverage(arcs: &mut [(f64, f64)]) -> Result<()> {
    arcs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut end = 0.;
    for &(lo, hi) in arcs.iter() {
        ensure!((lo - end).abs() < 1e-4, "Gap or overlap in drilled opening");
        end = hi;
    }
    ensure!((end - TAU).abs() < 1e-4, "Incomplete drilled opening");
    Ok(())
}
impl Drill {
    fn check_traces(&self, pair: [f64; 2], axis: P3, curves: &[&[P3]]) -> Result<(f64, usize)> {
        let mut arcs: [Vec<(f64, f64)>; 4] = Default::default();
        let tangent = cross(axis, self.direction);
        let mut peak = 0_f64;
        let mut count = 0;
        for curve in curves {
            let mut last = None;
            let mut branch = None;
            let mut sign = 0.;
            for &pt in *curve {
                let delta = sub(pt, self.center);
                let axial = select::norm(cross(delta, axis));
                let radial = select::norm(cross(delta, self.direction));
                let i = usize::from((axial - pair[0]).abs() > (axial - pair[1]).abs());
                ensure!(pair[i] > EPS, "Trim on axis");
                peak = peak
                    .max((axial - pair[i]).abs())
                    .max((radial - self.radius).abs());
                let k = 2 * i + usize::from(dot(delta, self.direction) > 0.);
                ensure!(
                    branch.replace(k).is_none_or(|j| j == k),
                    "Boundary changes support"
                );
                let angle = dot(delta, tangent).atan2(dot(delta, axis)).rem_euclid(TAU);
                if let Some(a) = last.replace(angle) {
                    let sweep = (angle - a + PI).rem_euclid(TAU) - PI;
                    ensure!(
                        sweep.abs() < PI / 2. && sign * sweep >= 0. && sweep.abs() > 1e-12,
                        "Folded or empty drilled boundary"
                    );
                    sign = sweep.signum();
                    let start = if sweep > 0. { a } else { angle };
                    let end = start + sweep.abs();
                    let list = &mut arcs[k];
                    list.push((start, end.min(TAU)));
                    if end > TAU + 1e-12 {
                        list.push((0., end - TAU));
                    }
                }
                count += 1;
            }
        }
        for list in &mut arcs[if pair[0] == 0. { 2 } else { 0 }..] {
            coverage(list)?;
        }
        ensure!(
            peak < 0.001 && peak < self.radius * 0.001,
            "Cylinder intersection error {peak} mm"
        );
        Ok((peak, count))
    }
}
impl Input {
    pub(super) fn from_step(blank: Body, bores: Vec<Drill>, traces: Vec<Vec<P3>>) -> Self {
        Self {
            blank,
            bores,
            measured: None,
            traces,
        }
    }

    pub(super) fn plan(self, p: &Reconstruct) -> Result<Value> {
        ensure!(
            p.bore_stages.as_ref().is_none_or(Vec::is_empty),
            "Radial holes have no shoulder"
        );
        ensure!(
            !matches!(p.mode, Some(RecoveryMode::Planar | RecoveryMode::Hybrid)),
            "Select turned or feature reconstruction"
        );
        ensure!(
            matches!(p.mode, Some(RecoveryMode::Turned))
                || p.turn_diameters.as_ref().is_none_or(Vec::is_empty),
            "Select turned mode to edit profile diameters"
        );
        ensure!(
            self.blank.bands.is_empty(),
            "Interrupted cylinder in turning profile"
        );
        let mut plan = turned::blank(&self.blank, p)?;
        let m = &plan["model"];
        let old: Vec<P2> = serde_json::from_value(m["profile_mm"].clone())?;
        let edited: Vec<P2> = serde_json::from_value(m["edited_profile_mm"].clone())?;
        let axis: P3 = serde_json::from_value(m["frame"]["z"].clone())?;
        let base: P3 = serde_json::from_value(m["origin_mm"].clone())?;
        let origin: P3 = serde_json::from_value(m["scaled_origin_mm"].clone())?;
        let mut drills: Vec<(f64, Drill)> = vec![];
        for mut drill in self.bores {
            let z = dot(sub(drill.center, base), axis);
            let point = add(base, mul(axis, z));
            ensure!(
                dot(axis, drill.direction).abs() < 1e-7
                    && select::norm(cross(sub(drill.center, point), drill.direction)) < EPS,
                "Uncentered radial hole"
            );
            drill.center = point;
            if let Some((_, other)) = drills.iter().find(|(a, _)| (z - *a).abs() < EPS) {
                ensure!(
                    parallel(other.direction, drill.direction)
                        && (other.radius - drill.radius).abs() < EPS,
                    "Different drills at one station"
                );
            } else {
                drills.push((z, drill));
            }
        }
        ensure!(
            (1..=16).contains(&drills.len()),
            "Use 1 to 16 radial drills"
        );
        drills.sort_by(|a, b| a.0.total_cmp(&b.0));
        for d in drills.windows(2) {
            ensure!(
                d[0].0 + d[0].1.radius + EPS < d[1].0 - d[1].1.radius,
                "Overlapping drill intervals"
            );
        }
        let mut curves = vec![vec![]; drills.len()];
        for trace in &self.traces {
            let z = dot(
                sub(*trace.first().context("Missing intersection")?, base),
                axis,
            );
            let j = drills
                .iter()
                .position(|(t, d)| (z - t).abs() < d.radius + EPS)
                .context("Unassigned cylinder intersection")?;
            curves[j].push(trace.as_slice());
        }
        let mut changes = BTreeMap::new();
        for edit in p.bores.as_deref().unwrap_or_default() {
            ensure!(
                changes.insert(edit.feature.as_str(), edit).is_none(),
                "Duplicate radial edit"
            );
        }
        let [sx, _, sz] = p.factors.unwrap_or([1.; 3]);
        let (mut source, mut source_area, _) = turned::measure(&old)?;
        let (mut modified, _, _) = turned::measure(&edited)?;
        let mut volume = plan["volume_mm3"].as_f64().context("Missing volume")?;
        let mut area = plan["area_mm2"].as_f64().context("Missing area")?;
        let center: P3 = serde_json::from_value(plan["centroid_mm"].clone())?;
        let mut moment = mul(center, volume);
        let mut steps = plan["recipe"]["steps"]
            .as_array()
            .context("Missing recipe")?
            .clone();
        let mut previous = f64::NEG_INFINITY;
        let mut results = vec![];
        for (i, (z, d)) in drills.into_iter().enumerate() {
            let name = format!("CrossBore{:03}", i + 1);
            let mut target = d.radius;
            if let Some(edit) = changes.remove(name.as_str()) {
                ensure!(
                    (edit.expected_diameter_mm - 2. * target).abs() < EPS,
                    "Stale cross drilling"
                );
                positive(edit.diameter_mm)?;
                target = edit.diameter_mm / 2.;
            }
            ensure!(
                previous + EPS < z - target,
                "Edited radial holes touch or overlap"
            );
            previous = z + target;
            let original = section(&old, z, d.radius)?;
            let (peak, count) = d.check_traces(original, axis, &curves[i])?;
            let [removed, delta] = measures(original, d.radius, d.radius)?;
            source -= removed;
            source_area += delta;
            let pair = section(&edited, z, target)?;
            let [v, _] = measures(pair, target, target)?;
            let [cut, da] = measures(pair.map(|x| x * sx), target * sx, target * sz)?;
            let point = add(origin, mul(axis, z * sz));
            modified -= v;
            volume -= cut;
            moment = sub(moment, mul(point, cut));
            area += da;
            let dir = d.direction;
            let distance = pair[1] * sx + 1.;
            let entry = sub(point, mul(dir, distance));
            let plane = format!("{name}Plane");
            steps.push(json!({"op":"work_geometry","input":{"name":plane,"kind":"fixed_plane","origin_mm":entry,
                "x_direction":cross(axis,dir),"y_direction":axis}}));
            let (a, b) = (target * sx, target * sz);
            let op = if sx == sz {
                steps.push(json!({"op":"hole","input":{"name":name,"centers_mm":[[0.,0.]],"plane":plane,"diameter_mm":2.*a,"direction":"positive"}}));
                "hole"
            } else {
                let sketch = format!("{name}Profile");
                steps.push(json!({"op":"sketch","input":{"name":sketch,"plane":plane,"entities":[
                    {"kind":"ellipse","center":[0.,0.],"major_radius_mm":a.max(b),"minor_radius_mm":a.min(b),"rotation_deg":if a>b{0}else{90}}]}}));
                steps.push(json!({"op":"extrude","input":{"name":name,"sketch":sketch,"direction":"positive","operation":"cut","distance_mm":2.*distance}}));
                "cut"
            };
            plan["features"].as_array_mut().context("Missing features")?.push(json!({"name":name,"operation":op,"step":steps.len(),"through":true,"radii_mm":[a,b]}));
            results.push(
                json!({"feature":name,"axis":dir,"original_diameter_mm":2.*d.radius,
                "diameter_mm":2.*target,"station_mm":z,"center_mm":point,"radii_mm":[a,b],
                "trim_samples":count,"max_trim_deviation_mm":peak,"removed_mm3":cut}),
            );
        }
        ensure!(changes.is_empty(), "Unknown radial feature");
        if let Some((raw, measured_area)) = self.measured {
            ensure!(
                (source - raw).abs() < 0.001,
                "Cross drilling volume mismatch {source} vs {raw}"
            );
            ensure!(
                (source_area - measured_area).abs() < 0.001 + source_area * 0.0001,
                "Cross drilling area mismatch"
            );
            plan["measured_source_volume_mm3"] = json!(raw);
            plan["measured_source_area_mm2"] = json!(measured_area);
        }
        ensure!(
            source > EPS
                && area > EPS
                && volume > EPS
                && (modified * sx * sx * sz - volume).abs() < 1e-5 + volume * 1e-8,
            "Invalid material removal"
        );
        let job = json!({"steps":steps});
        Job::parse(serde_json::from_value(job.clone())?)?.check()?;
        plan["recipe"] = job;
        plan["source_volume_mm3"] = json!(source);
        plan["source_area_mm2"] = json!(source_area);
        plan["edited_volume_mm3"] = json!(modified);
        plan["volume_mm3"] = json!(volume);
        plan["area_mm2"] = json!(area);
        plan["centroid_mm"] = json!(mul(moment, 1. / volume));
        plan["elliptical_cuts"] = json!(sx != sz);
        plan["model"]["radial_drills"] = json!(results);
        plan["scope"] = json!(
            "Turned part with centered radial through holes on separate axial intervals. Positions and source diameters are unscaled. Centers, result radii and removal volumes are scaled."
        );
        Ok(plan)
    }
}
