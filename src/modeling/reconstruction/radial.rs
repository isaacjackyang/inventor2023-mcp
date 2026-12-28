//! Through drillings in shafts and sleeves. In a local frame X is the
//! transverse projection of the drill, Z the turning axis, and Y = Z × X.
//! A drill at station z0, distance e along Y and inclination alpha has
//! bore-plane coordinates y-e, (z-z0)cos(alpha) - x sin(alpha).
use super::*;
mod crossing;
mod inner;
mod shoulder;
pub(super) use shoulder::Rims;

#[derive(Clone, Copy, Debug)]
pub(super) struct Drill {
    pub(super) direction: P3,
    pub(super) center: P3,
    pub(super) radius: f64,
}
// Oblique trims can exceed the 0.001 mm³ absolute reconstruction
// threshold at the usual relative accuracy of 1e-7. Use the tighter
// query for both the original and the resulting solid.
pub(super) fn drilled_volume_cm3(body: &Obj) -> Result<f64> {
    let v = f64::try_from(&body.property_at("Volume", vec![1e-9f64.into()])?)?;
    ensure!(v.is_finite() && v > 0., "Invalid drilled volume");
    Ok(v)
}
fn axis_data(g: &Obj) -> Result<(P3, P3)> {
    Ok((
        xyz(&g.obj("BasePoint")?)?,
        unit(inspect::vector(&g.obj("AxisVector")?)?)?,
    ))
}
pub(super) struct Input {
    blank: Body,
    interrupted: usize,
    bores: Vec<Drill>,
    measured: Option<(f64, f64)>,
    traces: Vec<Vec<P3>>,
}
pub(super) fn other_wall(face: &Obj, axis: P3) -> Result<bool> {
    let (_, v) = axis_data(&face.obj("Geometry")?)?;
    Ok(!parallel(v, axis))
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
            ensure!(select::radial_inward(&face)?, "Expected transverse drill");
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
            5126..=5128 => {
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
                ensure!(radial > 0, "Not a cross drilling");
                samples.push(edge.obj("Evaluator")?.edge_samples(32)?);
            }
            _ => bail!("Unsupported trim"),
        }
    }
    ensure!(!samples.is_empty(), "Missing intersection traces");
    let mut rims = Rims::default();
    let mut blank = Body::native_filtered(b, Some((axis, &mut rims)))?;
    let (interrupted, _) = rims.finish(&mut blank, &bores, axis)?;
    blank.volume = None;
    Ok(Input {
        blank,
        interrupted,
        bores,
        measured: Some((drilled_volume_cm3(b)? * 1000., area)),
        traces: samples,
    })
}

// A station and its offset are invariant under translations of the
// (arbitrary) origin of a cylinder along its axis.
#[derive(Clone, Copy)]
struct Located {
    drill: Drill,
    station: f64,
    tangent: P3,
    offset: f64,
    cos: f64,
    sin: f64,
}
impl Located {
    fn new(mut drill: Drill, base: P3, axis: P3) -> Result<Self> {
        let delta = sub(drill.center, base);
        let normal = cross(axis, drill.direction);
        let cos = select::norm(normal);
        let sin = dot(axis, drill.direction);
        ensure!(
            cos > 1e-6 && drill.radius > EPS,
            "Invalid transverse drilling"
        );
        let tangent = unit(normal)?;
        let offset = dot(delta, tangent);
        let station = dot(delta, cross(drill.direction, tangent)) / cos;
        drill.center = add(add(base, mul(axis, station)), mul(tangent, offset));
        Ok(Self {
            drill,
            station,
            tangent,
            offset,
            cos,
            sin,
        })
    }

    // Conservative over the entire blank, including remote shoulders.
    // |z-z0| <= (r + |x sin(alpha)|)/cos(alpha) for every possible contact.
    fn span(&self, path: &[P2], r: f64) -> f64 {
        let outside = path.iter().fold(0_f64, |a, &[_, b]| a.max(b));
        (r + outside * self.sin.abs()) / self.cos
    }

    fn section(&self, path: &[P2], r: f64, allow_partial: bool) -> Result<[f64; 2]> {
        let z = self.station;
        let span = self.span(path, r);
        let mut radii = vec![];
        for (&[a, x], &[b, y]) in path.iter().zip(path.iter().cycle().skip(1)) {
            if a.min(b) > z + span + EPS || a.max(b) < z - span - EPS {
                continue;
            }
            ensure!(
                a.min(b) < z - span - EPS && a.max(b) > z + span + EPS && (x - y).abs() < EPS,
                "Bore reaches a step, taper or end face"
            );
            radii.push(x);
        }
        ensure!(radii.len() == 2, "Expected a single annular section");
        radii.sort_by(f64::total_cmp);
        let (inner, outer) = (radii[0], radii[1]);
        let e = self.offset.abs();
        ensure!(
            r > EPS && outer > (e + r).max(inner) + EPS,
            "Transverse hole breaks through its support"
        );
        Ok([self.lumen(inner, r, allow_partial)?, outer])
    }

    // An axial opening depends only on the drill and the constant lumen.
    // External lands are checked separately, including every clipped rim.
    fn lumen(&self, inner: f64, r: f64, allow_partial: bool) -> Result<f64> {
        let e = self.offset.abs();
        if inner == 0. || e - r > inner + EPS {
            Ok(0.)
        } else {
            ensure!(
                inner > e + r + EPS
                    || (allow_partial && inner > (e - r).abs() + EPS && inner + EPS < e + r),
                "Tangent or unsupported opening into axial bore. Use turned mode for a partial opening"
            );
            Ok(inner)
        }
    }

    fn cut(&self, pair: [f64; 2], radius: f64, sx: f64, sz: f64) -> Cut {
        let run = sx * self.cos;
        let rise = sz * self.sin;
        let length = run.hypot(rise);
        // In the plane normal to the new drill, an axial stretch changes
        // the second semi-axis by det(scale XZ) / |scale(direction)|.
        Cut {
            pair: pair.map(|r| r * sx),
            offset: self.offset * sx,
            width: radius * sx,
            height: if sx == sz {
                radius * sx
            } else {
                radius * sx * sz / length
            },
            cos: run / length,
            sin: rise / length,
        }
    }
}

struct Cut {
    pair: [f64; 2],
    offset: f64,
    width: f64,
    height: f64,
    cos: f64,
    sin: f64,
}

impl Cut {
    // One partial opening interrupts the axial lumen over y in
    // [|e|-r, inner]. Return overlap volume, both missing surface patches
    // and signed Y moment. A sine-squared substitution cancels the square
    // roots in the surface Jacobians at both ends, including for oblique
    // bores. Reflection (x, z-z0) -> (-x, z0-z) cancels X and Z moments.
    fn partial_overlap(&self, n: usize) -> [f64; 3] {
        let inner = self.pair[0];
        let e = self.offset.abs();
        let r = self.width;
        let ratio = self.height / r;
        let lo = e - r;
        let len = inner - lo;
        let dt = PI / (2. * n as f64);
        let mut sum = [0.; 3];
        for i in 0..=n {
            let (s, c) = (dt * i as f64).sin_cos();
            let w = if i == 0 || i == n {
                1.
            } else if i % 2 == 1 {
                4.
            } else {
                2.
            };
            let y = lo + len * s * s;
            let q = (len * (r + e - y)).sqrt();
            let x = (len * (inner + y)).sqrt();
            let h = ratio * q * s;
            let strip = x * c * h * s * c;
            let patches = x * c * c * (s * q).hypot(ratio * (y - e)) / q + inner * h * s / x;
            sum[0] += w * strip;
            sum[1] += w * patches;
            sum[2] += w * strip * y;
        }
        let k = 8. * len * dt / (3. * self.cos);
        [k * sum[0], k * sum[1], k * sum[2] * self.offset.signum()]
    }

    // At y=e+w sin(t) the available chord along the drill is
    // 2*length/cos(alpha). The shaft surfaces lose two strips of
    // vertical height 2*h cos(t)/cos(alpha).
    fn integrate(&self, n: usize) -> [f64; 3] {
        let [inner, outer] = self.pair;
        if inner > 0. && inner < self.offset.abs() + self.width {
            let solid = Self {
                pair: [0., outer],
                ..*self
            };
            let [v, area, cy] = solid.integrate(n);
            let [dv, da, my] = self.partial_overlap(n);
            return [v - dv, area - da, (cy * v - my) / (v - dv)];
        }
        let (r, h) = (self.width, self.height);
        let mut totals = [0.; 3];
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
            let strip = r * h * cos * cos;
            let edge = (r * cos).hypot(h * sin);
            let mut pair = [0.; 3];
            for y in [self.offset - r * sin, self.offset + r * sin] {
                let high = ((outer - y) * (outer + y)).sqrt();
                let mut length = high;
                let mut surface = outer / high;
                if inner > 0. {
                    let low = ((inner - y) * (inner + y)).sqrt();
                    length = (outer - inner) * (outer + inner) / (high + low);
                    surface += inner / low;
                }
                pair[0] += length * strip;
                pair[1] += length * edge - surface * strip;
                pair[2] += length * strip * y;
            }
            for j in 0..3 {
                totals[j] += w * pair[j];
            }
        }
        // Express the first moment as a centroid to compare convergence
        // in physical units rather than in fourth powers of length.
        let k = 4. * dt / (3. * self.cos);
        [totals[0] * k, totals[1] * k, totals[2] / totals[0]]
    }

    fn measures(&self) -> Result<[f64; 3]> {
        let mut prev = self.integrate(32);
        for n in [64, 128, 256, 512, 1024, 2048, 4096] {
            let next = self.integrate(n);
            if (0..3).all(|i| (prev[i] - next[i]).abs() < 1e-8 + next[i].abs() * 1e-10) {
                return Ok(next);
            }
            prev = next;
        }
        bail!("Cylinder intersection integration did not converge")
    }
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
impl Located {
    fn check_traces(
        &self,
        pair: [f64; 2],
        land: &[shoulder::Shoulder],
        axis: P3,
        curves: &[&[P3]],
    ) -> Result<(f64, usize)> {
        let mut outer: [Vec<(f64, f64)>; 2] = Default::default();
        let mut bands = inner::Band::for_drill(self, pair[0], land);
        let tangent = self.tangent;
        let run = cross(tangent, axis);
        let up = cross(self.drill.direction, tangent);
        let on_axis = sub(self.drill.center, mul(tangent, self.offset));
        let mut peak = 0_f64;
        let mut count = 0;
        for curve in curves {
            let mut actual = pair;
            let mut index = 0;
            if !land.is_empty() {
                let station = |pt: P3| dot(sub(pt, self.drill.center), axis) + self.station;
                let mean = curve.iter().map(|&pt| station(pt)).sum::<f64>() / curve.len() as f64;
                let mut bounds = [(f64::NEG_INFINITY, f64::INFINITY); 2];
                for step in land {
                    let k = usize::from(!step.inward);
                    if step.station < mean {
                        index += usize::from(step.inward);
                        actual[k] = step.radii[1];
                        bounds[k].0 = step.station;
                    } else if !bounds[k].1.is_finite() {
                        actual[k] = step.radii[0];
                        bounds[k].1 = step.station;
                    }
                }
                let first = select::norm(cross(sub(curve[0], on_axis), axis));
                let side = usize::from((first - actual[0]).abs() > (first - actual[1]).abs());
                let (lo, hi) = bounds[side];
                ensure!(
                    curve.iter().all(|&pt| {
                        let z = station(pt);
                        z >= lo - EPS && z <= hi + EPS
                    }),
                    "Trim crosses shoulder without a generator"
                );
            }
            let mut last = None;
            let mut branch = None;
            let mut sign = 0.;
            for &pt in *curve {
                let delta = sub(pt, self.drill.center);
                let axial = select::norm(cross(sub(pt, on_axis), axis));
                let radial = select::norm(cross(delta, self.drill.direction));
                let i = usize::from((axial - actual[0]).abs() > (axial - actual[1]).abs());
                ensure!(pair[i] > EPS, "Trim on axis");
                peak = peak
                    .max((axial - actual[i]).abs())
                    .max((radial - self.drill.radius).abs());
                // For one interrupted lumen trim the two sides join at
                // x=0. Its projection on (x, drill-up) winds once.
                let joined = bands[index].joined && i == 0;
                let k = if joined {
                    0
                } else {
                    2 * i + usize::from(dot(delta, run) > 0.)
                };
                ensure!(
                    branch.replace(k).is_none_or(|j| j == k),
                    "Boundary changes support"
                );
                let horizontal = dot(delta, if joined { run } else { tangent });
                let angle = horizontal.atan2(dot(delta, up)).rem_euclid(TAU);
                if let Some(a) = last.replace(angle) {
                    let sweep = (angle - a + PI).rem_euclid(TAU) - PI;
                    ensure!(
                        sweep.abs() < PI / 2. && sign * sweep >= 0. && sweep.abs() > 1e-12,
                        "Folded or empty drilled boundary"
                    );
                    sign = sweep.signum();
                    let start = if sweep > 0. { a } else { angle };
                    let end = start + sweep.abs();
                    let list = if i == 0 {
                        &mut bands[index].arcs[k]
                    } else {
                        &mut outer[k - 2]
                    };
                    list.push((start, end.min(TAU)));
                    if end > TAU + 1e-12 {
                        list.push((0., end - TAU));
                    }
                }
                count += 1;
            }
        }
        for list in &mut outer {
            coverage(list)?;
        }
        if pair[0] > 0. {
            for band in &mut bands {
                band.check()?;
            }
        }
        ensure!(
            peak < 0.001 && peak < self.drill.radius * 0.001,
            "Cylinder intersection error {peak} mm"
        );
        Ok((peak, count))
    }
}
impl Input {
    pub(super) fn from_step(blank: Body, bores: Vec<Drill>, traces: Vec<Vec<P3>>) -> Self {
        Self {
            blank,
            interrupted: 0,
            bores,
            measured: None,
            traces,
        }
    }

    pub(super) fn interrupted(mut self, value: usize) -> Self {
        self.interrupted = value;
        self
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
        let mut drills: Vec<Located> = vec![];
        for drill in self.bores {
            let d = Located::new(drill, base, axis)?;
            if let Some(other) = drills.iter().find(|q| {
                (q.station - d.station).abs() < EPS
                    && parallel(q.drill.direction, d.drill.direction)
            }) {
                ensure!(
                    close(other.drill.center, d.drill.center)
                        && (other.drill.radius - d.drill.radius).abs() < EPS,
                    "Different drills at one station"
                );
            } else {
                drills.push(d);
            }
        }
        ensure!(
            (1..=16).contains(&drills.len()),
            "Use 1 to 16 radial drills"
        );
        drills.sort_by(|a, b| a.station.total_cmp(&b.station));
        // Tie-break by the unoriented axis in the requested local frame.
        // Treat angles close to either end of [0,pi) as zero.
        let x: P3 = serde_json::from_value(m["frame"]["x"].clone())?;
        let y: P3 = serde_json::from_value(m["frame"]["y"].clone())?;
        let azimuth = |d: &Located| {
            let v = d.drill.direction;
            let phi = dot(v, y).atan2(dot(v, x)).rem_euclid(PI);
            if PI - phi < 1e-9 { 0. } else { phi }
        };
        for group in drills.chunk_by_mut(|a, b| (b.station - a.station).abs() < 1e-8) {
            group.sort_by(|a, b| azimuth(a).total_cmp(&azimuth(b)));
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
        let mut targets = Vec::with_capacity(drills.len());
        for (i, d) in drills.iter().enumerate() {
            let name = format!("CrossBore{:03}", i + 1);
            let mut target = d.drill.radius;
            if let Some(edit) = changes.remove(name.as_str()) {
                ensure!(
                    (edit.expected_diameter_mm - 2. * target).abs() < EPS,
                    "Stale cross drilling"
                );
                positive(edit.diameter_mm)?;
                target = edit.diameter_mm / 2.;
            }
            targets.push(target);
        }
        let (curves, corrections) = crossing::Station {
            drills: &drills,
            targets: &targets,
            old: &old,
            edited: &edited,
            axis,
            scale: [sx, sz],
        }
        .check(&self.traces)?;
        let allow_partial = matches!(p.mode, Some(RecoveryMode::Turned));
        let allow_step = drills.len() == 1
            && (allow_partial || p.mode.is_none() || matches!(p.mode, Some(RecoveryMode::Auto)));
        let mut results = vec![];
        let mut crossings = vec![];
        for (i, d) in drills.into_iter().enumerate() {
            let z = d.station;
            let name = format!("CrossBore{:03}", i + 1);
            let target = targets[i];
            let (original, source_land) =
                d.resolve(&old, d.drill.radius, allow_partial, allow_step)?;
            ensure!(
                self.interrupted == source_land.len(),
                "Missing or unexpected interrupted rims"
            );
            let (peak, count) = d.check_traces(original, &source_land, axis, &curves[i])?;
            let [removed, delta, _, _] = shoulder::metrics(
                &d,
                &d.cut(original, d.drill.radius, 1., 1.),
                &source_land,
                1.,
                1.,
            )?;
            let adj = corrections[i];
            source -= removed - adj.source;
            source_area += delta - adj.source_area;
            let (pair, land) = d.resolve(&edited, target, allow_partial, allow_step)?;
            let [v, _, _, _] = shoulder::metrics(&d, &d.cut(pair, target, 1., 1.), &land, 1., 1.)?;
            let scaled = d.cut(pair, target, sx, sz);
            let [cut, da, offset_centroid, axial_centroid] =
                shoulder::metrics(&d, &scaled, &land, sx, sz)?;
            let on_axis = add(origin, mul(axis, z * sz));
            let point = add(on_axis, mul(d.tangent, scaled.offset));
            let removed_center = add(
                add(on_axis, mul(axis, axial_centroid)),
                mul(d.tangent, offset_centroid),
            );
            let overlap = adj.edited * sx * sx * sz;
            if adj.sine > 0. {
                crossings.push(json!({"features":[format!("CrossBore{i:03}"),&name],"angle_deg":adj.sine.min(1.).asin().to_degrees(),
                    "source_overlap_mm3":adj.source,"overlap_mm3":overlap,"occluded_wall_mm2":adj.scaled_area,
                    "trim_samples":adj.samples,"max_trim_deviation_mm":adj.deviation}));
            }
            let cut = cut - overlap;
            ensure!(cut > 0., "No incremental drill volume");
            modified -= v - adj.edited;
            volume -= cut;
            moment = sub(moment, mul(removed_center, cut));
            area += da - adj.scaled_area;
            let run = cross(d.tangent, axis);
            let dir = add(mul(run, scaled.cos), mul(axis, scaled.sin));
            let up = cross(dir, d.tangent);
            // Both extreme points of the oblique profile must be outside
            // the turning envelope at entry and exit.
            let distance = (scaled.pair[1] + scaled.height * scaled.sin.abs() + 1.) / scaled.cos;
            let entry = sub(point, mul(dir, distance));
            let plane = format!("{name}Plane");
            steps.push(json!({"op":"work_geometry","input":{"name":plane,"kind":"fixed_plane","origin_mm":entry,
                "x_direction":d.tangent,"y_direction":up}}));
            let (a, b) = (scaled.width, scaled.height);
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
                json!({"feature":name,"axis":dir,"original_diameter_mm":2.*d.drill.radius,
                "source_crossed_shoulder":shoulder::Shoulder::single(&source_land),"crossed_shoulder":shoulder::Shoulder::single(&land),
                "source_crossed_shoulders":source_land.iter().filter(|p|!p.inward).map(shoulder::Shoulder::description).collect::<Vec<_>>(),
                "crossed_shoulders":land.iter().filter(|p|!p.inward).map(shoulder::Shoulder::description).collect::<Vec<_>>(),
                "source_crossed_inner_shoulders":source_land.iter().filter(|p|p.inward).map(shoulder::Shoulder::description).collect::<Vec<_>>(),
                "crossed_inner_shoulders":land.iter().filter(|p|p.inward).map(shoulder::Shoulder::description).collect::<Vec<_>>(),
                "source_axis":d.drill.direction, "offset_mm":d.offset.abs(),
                "inclination_deg":d.sin.abs().atan2(d.cos).to_degrees(),
                "scaled_offset_mm":scaled.offset.abs(),
                "scaled_inclination_deg":scaled.sin.abs().atan2(scaled.cos).to_degrees(),
                "source_partial_lumen":shoulder::Shoulder::partial(&source_land,original[0],d.offset.abs(),d.drill.radius),
                "partial_lumen":shoulder::Shoulder::partial(&land,pair[0],d.offset.abs(),target),
                "removed_centroid_mm":removed_center,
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
        plan["model"]["drill_crossings"] = json!(crossings);
        plan["scope"] = json!(
            "Transverse through holes on separate axial intervals or a centered pair at one station. Ties use unsigned local azimuth modulo 180 degrees. Removed volumes are incremental in recipe order. One perpendicular bore may cross multiple external steps on a solid shaft or a constant sleeve. Turned mode also accepts stepped lumens with partial openings on multiple lands. The drill axis offset must be inside each affected lumen. The near side must survive on every section. Each inner shoulder reports its surviving generator_count (2, 3 or 4). See source_crossed_inner_shoulders and crossed_inner_shoulders. Partial lumen openings require turned mode. Read source_crossed_shoulders and crossed_shoulders for external steps. Singular fields describe only a single crossing. Shoulder radii are given in increasing station order before scaling. Station, offset and diameter are before scaling. Inclination is measured from a plane normal to the turning axis. Center, axis, radii, removed volume and its centroid describe the scaled result."
        );
        Ok(plan)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const Z: P3 = [0., 0., 1.];

    fn request() -> Result<Reconstruct> {
        Ok(serde_json::from_value(
            json!({"source":{"path":"test.step"},
            "body":1,"axis":Z,"mode":"turned"}),
        )?)
    }

    // Explicit intersection vertices in world space for a line rising
    // 3 mm per 4 mm of run. Use two different origins on that line.
    fn fixture(inner: f64, e: f64) -> Input {
        let mut blank = Body::default();
        let mut traces = vec![];
        for z in [0., 60.] {
            let mut rims = vec![Boundary3::Circle([0., 0., z], 15.)];
            if inner > 0. {
                rims.push(Boundary3::Circle([0., 0., z], inner));
            }
            blank.planes.push(Plane {
                n: if z == 0. { mul(Z, -1.) } else { Z },
                loops: rims,
            });
        }
        for radius in [15., inner] {
            if radius == 0. {
                continue;
            }
            blank.walls.push(Wall {
                a: [0.; 3],
                b: [0., 0., 60.],
                r: radius,
                end_r: radius,
                inward: radius < 15.,
                sweep: TAU,
                moment: [0.; 3],
            });
            if radius < e - 2. {
                continue;
            }
            for side in [-1., 1.] {
                traces.push(
                    (0..=64)
                        .map(|i| {
                            let (s, c) = (TAU * i as f64 / 64.).sin_cos();
                            let y = e + 2. * s;
                            let x = side * (radius * radius - y * y).sqrt();
                            [x, y, 30. + 0.75 * x + 2.5 * c]
                        })
                        .collect(),
                );
            }
        }
        let mut bores = vec![Drill {
            center: [-24., e, 12.],
            direction: [0.8, 0., 0.6],
            radius: 2.,
        }];
        if inner > e + 2. {
            bores.push(Drill {
                center: [16., e, 42.],
                direction: [-0.8, 0., -0.6],
                radius: 2.,
            });
        }
        Input::from_step(blank, bores, traces)
    }

    fn near(value: &Value, expected: f64) {
        assert!(
            (value.as_f64().unwrap() - expected).abs() < 1e-7,
            "{value} vs {expected}"
        );
    }

    #[test]
    fn eccentric_oblique_cross_hole_and_elliptical_resize() -> Result<()> {
        let mut q = request()?;
        let plain = fixture(0., 4.).plan(&q)?;
        let d = &plain["model"]["radial_drills"][0];
        near(&d["station_mm"], 30.);
        near(&d["offset_mm"], 4.);
        near(&d["inclination_deg"], 36.86989764584402);
        near(&d["center_mm"][1], 4.);
        near(&d["removed_centroid_mm"][1], 3.980711760608385);
        near(&plain["volume_mm3"], 41958.49967176633);
        near(&plain["area_mm2"], 7487.713837277049);
        near(&plain["centroid_mm"][1], -0.0429773949552905);
        assert_eq!(plain["recipe"]["steps"][5]["op"], "hole");
        q.factors = Some([1.25, 1.25, 0.75]);
        q.bores = Some(vec![ResizeBore {
            feature: "CrossBore001".into(),
            expected_diameter_mm: 4.,
            diameter_mm: 5.,
        }]);
        let edited = fixture(8., 4.).plan(&q)?;
        let d = &edited["model"]["radial_drills"][0];
        near(&d["radii_mm"][0], 3.125);
        near(&d["radii_mm"][1], 2.1373160277541556);
        near(&d["center_mm"][1], 5.);
        near(&d["center_mm"][2], 22.5);
        near(&d["removed_centroid_mm"][1], 5.08365623711881);
        near(&edited["source_volume_mm3"], 30109.32543917897);
        near(&edited["volume_mm3"], 35125.015690306805);
        near(&edited["area_mm2"], 9959.123193846293);
        near(&edited["centroid_mm"][1], -0.06350694415929369);
        assert_eq!(edited["recipe"]["steps"][6]["op"], "extrude");
        let plane = &edited["recipe"]["steps"][4]["input"];
        let x = serde_json::from_value(plane["x_direction"].clone())?;
        let y = serde_json::from_value(plane["y_direction"].clone())?;
        assert!(close(cross(x, y), unit([1., 0., 0.45])?));
        let start = serde_json::from_value(plane["origin_mm"].clone())?;
        assert!(select::norm(cross(sub(start, [0., 5., 22.5]), cross(x, y))) < EPS);
        Ok(())
    }

    #[test]
    fn sleeve_can_be_drilled_clear_of_the_inner_wall() -> Result<()> {
        let q = request()?;
        let shaft = fixture(0., 11.).plan(&q)?;
        let mut tube = fixture(8., 11.);
        let sleeve = fixture(8., 11.).plan(&q)?;
        near(
            &sleeve["volume_mm3"],
            shaft["volume_mm3"].as_f64().unwrap() - 64. * PI * 60.,
        );
        near(
            &sleeve["area_mm2"],
            shaft["area_mm2"].as_f64().unwrap() + 16. * PI * 52.,
        );
        tube.traces.pop();
        assert!(tube.plan(&q).is_err());
        Ok(())
    }

    #[test]
    fn oblique_rejects_missing_displaced_or_ambiguous_wall_and_interference() -> Result<()> {
        let mut q = request()?;
        for f in 0..5 {
            let mut tube = fixture(8., 4.);
            match f {
                0 => {
                    tube.traces.pop();
                }
                1 => tube.traces[1][20][1] += 0.2,
                2 => tube.bores[1].center[1] += 0.5,
                3 => tube.traces.push(tube.traces[0].clone()),
                _ => tube.bores[1].direction = Z,
            }
            assert!(tube.plan(&q).is_err());
        }
        for e in [6., 8., 10., 13.] {
            let d = Located::new(
                Drill {
                    direction: [0.8, 0., 0.6],
                    center: [0., e, 30.],
                    radius: 2.,
                },
                [0.; 3],
                Z,
            )?;
            assert!(
                d.section(&[[0., 8.], [60., 8.], [60., 15.], [0., 15.]], 2., false)
                    .is_err()
            );
        }
        let near_end = Located::new(
            Drill {
                direction: [0.8, 0., 0.6],
                center: [0., 4., 12.],
                radius: 2.,
            },
            [0.; 3],
            Z,
        )?;
        assert!(
            near_end
                .section(&[[0., 0.], [60., 0.], [60., 15.], [0., 15.]], 2., false)
                .is_err()
        );
        q.bores = Some(vec![ResizeBore {
            feature: "CrossBore001".into(),
            expected_diameter_mm: 4.,
            diameter_mm: 8.,
        }]);
        assert!(fixture(8., 4.).plan(&q).is_err());
        Ok(())
    }
}
