//! Recover a regular prism with coaxial turned end cuts. A cone/flat
//! intersection is often stored as a spline. Use the supporting surfaces
//! and validate their trims, rather than treating that spline as a circle.
use super::*;
use infer::{Band, Disk, Frame, Layer, Model, Profile, Taper};

#[derive(Clone, Copy, Debug, Serialize)]
struct Section {
    lo: f64,
    hi: f64,
    r0: f64,
    r1: f64,
}
impl Section {
    fn cylinder(self) -> bool {
        (self.r0 - self.r1).abs() < EPS
    }
    fn same(self, q: Self) -> bool {
        [
            self.lo - q.lo,
            self.hi - q.hi,
            self.r0 - q.r0,
            self.r1 - q.r1,
        ]
        .iter()
        .all(|x| x.abs() < EPS)
    }
    fn band(self, center: P2) -> Band {
        let radius = self.r0.max(self.r1);
        let taper = (!self.cylinder()).then(|| Taper {
            narrow_radius: self.r0.min(self.r1),
            entry_high: self.r1 > self.r0,
            angle_deg: 2.
                * (self.r1 - self.r0)
                    .abs()
                    .atan2(self.hi - self.lo)
                    .to_degrees(),
        });
        Band {
            disk: Disk { center, radius },
            taper,
            lo: self.lo,
            hi: self.hi,
        }
    }
    fn volume(self) -> f64 {
        PI * (self.hi - self.lo) * (self.r0 * self.r0 + self.r0 * self.r1 + self.r1 * self.r1) / 3.
    }
    fn mantle(self) -> f64 {
        PI * (self.r0 + self.r1) * (self.hi - self.lo).hypot(self.r1 - self.r0)
    }
}

#[derive(Clone, Copy, Debug, Serialize)]
struct End {
    z: f64,
    /// Positive indicates an end cut, measured from the end towards the middle.
    depth: f64,
    land_radius: f64,
}
struct Stock {
    model: Model,
    center: P2,
    ends: [End; 2],
    normals: Vec<P2>,
    flat: f64,
    corner: f64,
    nose: Option<Section>,
    raw: f64,
    area: f64,
    delta: f64,
}
fn read_surface(face: &Obj, f: Frame, c: P2) -> Result<Section> {
    let g = face.obj("Geometry")?;
    let origin = xyz(&g.obj("BasePoint")?)?;
    let axis = unit(inspect::vector(&g.obj("AxisVector")?)?)?;
    ensure!(
        parallel(f.z, axis) && infer::gap(f.xy(origin), c) < EPS,
        "Non-coaxial face"
    );
    let radius = g.number("Radius")? * 10.;
    let m = if face.int("SurfaceType")? == 5893 {
        let a = g.number("HalfAngle")?.abs();
        ensure!(a > 0. && a < PI / 2., "Invalid cone angle");
        dot(f.z, axis) * a.tan() * if g.flag("IsExpanding")? { 1. } else { -1. }
    } else {
        0.
    };
    let r = |z: f64| radius + (z - dot(origin, f.z)) * m;
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    let verts = face.obj("Vertices")?;
    ensure!((2..=128).contains(&verts.int("Count")?), "Invalid meridian");
    for i in 1..=verts.int("Count")? {
        let v = xyz(&verts.item(i)?.obj("Point")?)?;
        let z = dot(v, f.z);
        ensure!(
            (infer::gap(f.xy(v), c) - r(z)).abs() < EPS,
            "Vertex off surface"
        );
        lo = lo.min(z);
        hi = hi.max(z);
    }
    ensure!(
        lo + EPS < hi && r(lo) > EPS && r(hi) > EPS,
        "Empty radial section"
    );
    Ok(Section {
        lo,
        hi,
        r0: r(lo),
        r1: r(hi),
    })
}

fn read(b: &Obj, p: &Reconstruct) -> Result<Stock> {
    ensure!(
        b.flag("IsSolid")? && b.obj("FaceShells")?.int("Count")? == 1,
        "Single solid required"
    );
    let faces = b.obj("Faces")?;
    let n = faces.int("Count")?;
    ensure!((7..=140).contains(&n), "Invalid prism face count");
    let mut base = None;
    for i in 1..=n {
        let face = faces.item(i)?;
        match face.int("SurfaceType")? {
            5890 => (),
            5891 | 5893 if base.is_none() => base = Some(face.obj("Geometry")?),
            5891 | 5893 => (),
            _ => bail!("Non-analytic surface"),
        }
    }
    let g = base.context("Missing axial surface")?;
    let mut axis = unit(inspect::vector(&g.obj("AxisVector")?)?)?;
    let k = (0..3)
        .max_by(|&i, &j| axis[i].abs().total_cmp(&axis[j].abs()))
        .unwrap_or(0);
    if axis[k] < 0. {
        axis = mul(axis, -1.);
    }
    let f = Frame::new(p.axis.unwrap_or(axis), p.x_direction)?;
    let c = f.xy(xyz(&g.obj("BasePoint")?)?);
    let mut caps = vec![];
    let mut flats = vec![];
    let mut inner = vec![];
    let mut outer: Vec<Section> = vec![];
    let mut area = 0.;
    for i in 1..=n {
        let face = faces.item(i)?;
        area += face.obj("Evaluator")?.number("Area")? * 100.;
        if face.int("SurfaceType")? == 5890 {
            let normal = select::normal(&face)?;
            let pt = xyz(&face.obj("PointOnFace")?)?;
            if parallel(normal, f.z) {
                caps.push(dot(pt, f.z));
            } else {
                ensure!(
                    dot(normal, f.z).abs() < 1e-7 && face.obj("EdgeLoops")?.int("Count")? == 1,
                    "Invalid flat"
                );
                let d = dot(normal, sub(pt, f.world(c, 0.)));
                let [x, y] = f.xy(normal);
                flats.push((y.atan2(x), d, [x, y]));
            }
        } else {
            let s = read_surface(&face, f, c)?;
            if select::radial_inward(&face)? {
                inner.push(s);
            } else if !outer.iter().any(|v| v.same(s)) {
                outer.push(s);
            }
        }
    }
    let count = flats.len();
    ensure!((3..=32).contains(&count), "Expected regular prism");
    flats.sort_by(|a, b| a.0.total_cmp(&b.0));
    let a = flats[0].1;
    let step = TAU / count as f64;
    ensure!(a > EPS, "Missing apothem");
    let corner = a / (step / 2.).cos();
    let mut polygon = vec![];
    let mut normals = vec![];
    for (i, &(angle, d, normal)) in flats.iter().enumerate() {
        ensure!(
            (a - d).abs() < EPS && (angle - flats[0].0 - step * i as f64).abs() < 1e-7,
            "Irregular flats"
        );
        normals.push(normal);
        let theta = angle + step / 2.;
        polygon.push([c[0] + corner * theta.cos(), c[1] + corner * theta.sin()]);
    }
    caps.sort_by(f64::total_cmp);
    ensure!(
        (2..=4).contains(&caps.len()) && caps.windows(2).all(|w| w[0] + EPS < w[1]),
        "Invalid end planes"
    );
    let collars = outer
        .iter()
        .filter(|s| s.cylinder())
        .copied()
        .collect::<Vec<_>>();
    let mut lower = caps[0];
    let mut upper = caps[caps.len() - 1];
    for s in &collars {
        ensure!(s.r0 < a - EPS, "Collar extends beyond flats");
        if (s.hi - caps[1]).abs() < EPS {
            lower = s.hi;
        } else if (s.lo - caps[caps.len() - 2]).abs() < EPS {
            upper = s.lo;
        } else {
            bail!("Unattached collar");
        }
    }
    ensure!(
        lower + EPS < upper && caps.len() == 2 + collars.len(),
        "Missing head"
    );
    let mut ends = [lower, upper].map(|z| End {
        z,
        depth: 0.,
        land_radius: 0.,
    });
    let mut nose = None;
    for s in outer.iter().copied().filter(|s| !s.cylinder()) {
        let low = s.r0 < s.r1;
        let end = &mut ends[usize::from(!low)];
        let (r0, r1, z) = if low {
            (s.r0, s.r1, s.lo)
        } else {
            (s.r1, s.r0, s.hi)
        };
        if (r1 - corner).abs() < EPS && (z - end.z).abs() < EPS {
            ensure!(end.depth == 0. && r0 <= a + EPS, "Invalid polygon end");
            end.depth = s.hi - s.lo;
            end.land_radius = r0.min(a);
        } else {
            ensure!(
                inner.is_empty()
                    && nose.is_none()
                    && collars.iter().any(|q| (r1 - q.r0).abs() < EPS
                        && if low {
                            (s.hi - q.lo).abs() < EPS && (s.lo - caps[0]).abs() < EPS
                        } else {
                            (s.lo - q.hi).abs() < EPS && (s.hi - caps[caps.len() - 1]).abs() < EPS
                        }),
                "Unexpected outer taper"
            );
            nose = Some(s);
        }
    }
    ensure!(
        ends[0].depth + ends[1].depth > EPS && lower + ends[0].depth + EPS < upper - ends[1].depth,
        "Missing prismatic land"
    );
    let bosses = collars
        .iter()
        .map(|q| Layer {
            bottom: q.lo,
            top: q.hi,
            section: Profile::Round(Disk {
                center: c,
                radius: q.r0,
            }),
        })
        .collect();
    let mut model = Model {
        frame: f,
        stock: Layer {
            bottom: lower,
            top: upper,
            section: Profile::Polygon(polygon),
        },
        bosses,
        pockets: vec![],
        holes: vec![],
        cross_holes: vec![],
    };
    if !inner.is_empty() {
        model.add_bores(inner.iter().map(|q| q.band(c)).collect())?;
        ensure!(
            model.holes.len() == 1 && model.holes[0].through,
            "Only a single through bore is supported"
        );
    }
    let mut stock = Stock {
        model,
        ends,
        flat: a,
        corner,
        center: c,
        normals,
        nose,
        raw: b.volume_cm3()? * 1000.,
        area,
        delta: 0.,
    };
    stock.validate(&inner, &collars)?;
    Ok(stock)
}
impl Stock {
    fn trim_samples(&self, b: &Obj) -> Result<(usize, f64)> {
        let edges = b.obj("Edges")?;
        let count = edges.int("Count")?;
        ensure!((1..=768).contains(&count), "Unsupported number of edges");
        let f = self.model.frame;
        let mut peak = 0_f64;
        let mut samples = 0;
        let mut coverage = [0u64; 2];
        for i in 1..=count {
            let edge = edges.item(i)?;
            match edge.int("GeometryType")? {
                5122..=5125 => continue,
                5128 => (),
                _ => bail!("Unrecognized trim curve"),
            }
            let faces = edge.obj("Faces")?;
            ensure!(faces.int("Count")? == 2, "Unpaired trim");
            let mut kinds = [
                faces.item(1)?.int("SurfaceType")?,
                faces.item(2)?.int("SurfaceType")?,
            ];
            kinds.sort_unstable();
            ensure!(kinds == [5890, 5893], "Expected plane/cone trim");
            for p in edge.obj("Evaluator")?.edge_samples(12)? {
                let [x, y] = f.xy(p);
                let (u, v) = (x - self.center[0], y - self.center[1]);
                let (j, projection) = self
                    .normals
                    .iter()
                    .map(|[nx, ny]| u * nx + v * ny)
                    .enumerate()
                    .max_by(|a, b| a.1.total_cmp(&b.1))
                    .context("No side planes")?;
                let z = dot(p, f.z);
                let (k, dz) = self
                    .ends
                    .iter()
                    .enumerate()
                    .filter(|(_, e)| e.depth > 0.)
                    .map(|(k, e)| {
                        let sign = if k == 0 { 1. } else { -1. };
                        let expected = e.z
                            + sign * e.depth * (u.hypot(v) - e.land_radius)
                                / (self.corner - e.land_radius);
                        (k, (expected - z).abs())
                    })
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                    .context("No tapered end")?;
                peak = peak.max(dz).max((projection - self.flat).abs());
                coverage[k] |= 1 << j;
                samples += 1;
            }
        }
        for (end, mask) in self.ends.iter().zip(coverage) {
            ensure!(
                end.depth == 0. || mask.count_ones() as usize == self.normals.len(),
                "Missing side trim"
            );
        }
        ensure!(peak < 0.001, "Trim diverges from the supports by {peak} mm");
        Ok((samples, peak))
    }
    fn clearance(&self) -> Result<()> {
        for band in self.model.holes.iter().flat_map(infer::Bore::bands) {
            for e in self.ends {
                if e.depth > 0. && band.hi > e.z - e.depth - EPS && band.lo < e.z + e.depth + EPS {
                    ensure!(
                        band.disk.radius + EPS < e.land_radius,
                        "Bore intersects outer taper"
                    );
                }
            }
        }
        Ok(())
    }
    fn validate(&mut self, inside: &[Section], collars: &[Section]) -> Result<()> {
        self.clearance()?;
        let a = self.flat;
        let r = self.corner;
        let b = (r * r - a * a).sqrt();
        let n = self.normals.len() as f64;
        let area = n * a * b;
        let mut skin = 2. * area + 2. * n * b * (self.ends[1].z - self.ends[0].z);
        // Integral of radius along one flat, then over the prism section.
        let edge = b * r + a * a * (b / a).asinh();
        let moment = n * a * edge / 3.;
        for end in self.ends {
            if end.depth == 0. {
                continue;
            }
            let q = end.land_radius;
            let slope = end.depth / (r - q);
            self.delta -= slope * (moment - q * area + PI * q.powi(3) / 3.);
            skin +=
                (area - PI * q * q) * (1f64.hypot(slope) - 1.) - n * slope * (edge - 2. * b * q);
        }
        for &s in collars {
            skin += s.mantle();
        }
        if let Some(t) = self.nose {
            self.delta += t.volume();
            skin += t.mantle() - PI * (t.r0 * t.r0 - t.r1 * t.r1).abs();
        }
        if !inside.is_empty() {
            let mut sorted = inside.to_vec();
            sorted.sort_by(|a, b| a.lo.total_cmp(&b.lo));
            let first = sorted[0];
            let last = sorted[sorted.len() - 1];
            let mut low = self.ends[0].z;
            let mut high = self.ends[1].z;
            for s in collars {
                low = low.min(s.lo);
                high = high.max(s.hi);
            }
            ensure!(
                (first.lo - low).abs() < EPS && (last.hi - high).abs() < EPS,
                "Partial bore"
            );
            skin -= PI * (first.r0 * first.r0 + last.r1 * last.r1);
            for &q in &sorted {
                skin += q.mantle();
            }
            for w in sorted.windows(2) {
                skin += PI * (w[0].r1.powi(2) - w[1].r0.powi(2)).abs();
            }
        }
        let volume = self.model.volume()? + self.delta;
        ensure!(
            volume > EPS && (self.raw - volume).abs() < 0.001 + volume * 1e-5,
            "Prism volume mismatch {volume} vs {}",
            self.raw
        );
        ensure!(
            (self.area - skin).abs() < 0.001 + skin * 1e-5,
            "Prism area mismatch {skin} vs {}",
            self.area
        );
        Ok(())
    }
    fn bounds(&self, origin: P3, sx: f64, sz: f64) -> Value {
        let f = self.model.frame;
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let mut include = |p: P3, rad: f64| {
            for i in 0..3 {
                let span = sx * rad * f.x[i].hypot(f.y[i]);
                lo[i] = lo[i].min(p[i] - span);
                hi[i] = hi[i].max(p[i] + span);
            }
        };
        let center = |z: f64| add(origin, mul(f.z, z * sz));
        for layer in &self.model.bosses {
            if let Profile::Round(d) = layer.section {
                for z in [layer.bottom, layer.top] {
                    include(center(z), d.radius);
                }
            }
        }
        if let Some(s) = self.nose {
            include(center(s.lo), s.r0);
            include(center(s.hi), s.r1);
        }
        let a = self.flat;
        let b = (self.corner.powi(2) - a * a).sqrt();
        for (end, sign) in self.ends.into_iter().zip([1., -1.]) {
            let slope = sign * end.depth / (self.corner - end.land_radius);
            include(center(end.z), end.land_radius);
            for &[x, y] in &self.normals {
                let normal = f.world([x, y], 0.);
                let tangent = f.world([-y, x], 0.);
                let mut sample = |t: f64| {
                    let z = end.z + (a.hypot(t) - end.land_radius) * slope;
                    include(
                        add(center(z), add(mul(normal, sx * a), mul(tangent, sx * t))),
                        0.,
                    );
                };
                sample(-b);
                sample(b);
                // On the cone/flat intersection z varies with hypot(a,t).
                // Include any stationary point along each world coordinate.
                for (u, v) in tangent.into_iter().zip(f.z) {
                    let k = v * slope * sz;
                    if k.abs() > (u * sx).abs() {
                        let q = -u * sx / k;
                        let t = a * q / (1. - q * q).sqrt();
                        if t.abs() < b {
                            sample(t);
                        }
                    }
                }
            }
        }
        json!({"min":lo,"max":hi})
    }
    fn plan(mut self, p: &Reconstruct) -> Result<Value> {
        let source = self.model.volume()? + self.delta;
        let stages = self.model.resize(
            p.bores.as_deref().unwrap_or_default(),
            p.bore_stages.as_deref().unwrap_or_default(),
        )?;
        self.clearance()?;
        let mut result = recipe::plan(&self.model, p)?;
        let [sx, sy, sz] = p.factors.unwrap_or([1.; 3]);
        ensure!(sx == sy, "Turned ends require equal radial scaling");
        let f = self.model.frame;
        let pivot = p.center_mm.unwrap_or_default();
        let origin = add(
            add(pivot, mul(sub(f.world(self.center, 0.), pivot), sx)),
            mul(f.z, (sx - sz) * dot(f.z, pivot)),
        );
        let mut steps = result["recipe"]["steps"]
            .as_array()
            .context("Missing steps")?
            .clone();
        steps.push(json!({"op":"work_geometry","input":{"kind":"axis","name":"EndAxis","origin_mm":origin,"direction":f.z}}));
        steps.push(json!({"op":"work_geometry","input":{"kind":"fixed_plane","name":"EndPlane","origin_mm":origin,"x_direction":f.z,"y_direction":f.x}}));
        let mut turn = |name: &str, operation: &str, section: Vec<P2>| -> Result<()> {
            let sketch = format!("{name}Section");
            let points = section
                .into_iter()
                .map(|[z, r]| [sz * z, sx * r])
                .collect::<Vec<_>>();
            infer::area(&points)?;
            steps.push(json!({"op":"sketch","input":{"name":sketch,"plane":"EndPlane","entities":[{"kind":"polygon","points":points}]}}));
            steps.push(json!({"op":"revolve","input":{"name":name,"sketch":sketch,"axis":"EndAxis","operation":operation,"direction":"positive","angle_deg":360}}));
            result["features"].as_array_mut().context("Missing features")?.push(json!({"name":name,"operation":format!("revolve_{operation}"),"step":steps.len()}));
            Ok(())
        };
        for (i, e) in self.ends.iter().enumerate() {
            if e.depth == 0. {
                continue;
            }
            let sign = if i == 0 { 1. } else { -1. };
            let outer = self.corner + 0.1 * (self.corner - e.land_radius);
            turn(
                if i == 0 { "LowerBevel" } else { "UpperBevel" },
                "cut",
                vec![
                    [e.z, e.land_radius],
                    [e.z, outer],
                    [e.z + sign * 1.1 * e.depth, outer],
                ],
            )?;
        }
        if let Some(s) = self.nose {
            turn(
                "EndExtension",
                "join",
                vec![[s.lo, 0.], [s.hi, 0.], [s.hi, s.r1], [s.lo, s.r0]],
            )?;
        }
        let job = json!({"steps":steps});
        Job::parse(serde_json::from_value(job.clone())?)?.check()?;
        let edited = self.model.volume()? + self.delta;
        result["recipe"] = job;
        result["bounds_mm"] = self.bounds(origin, sx, sz);
        result["method"] = json!("features");
        result["body_count"] = json!(1);
        result["source_volume_mm3"] = json!(source);
        result["measured_source_volume_mm3"] = json!(self.raw);
        result["measured_source_area_mm2"] = json!(self.area);
        result["edited_volume_mm3"] = json!(edited);
        result["volume_mm3"] = json!(edited * sx * sy * sz);
        result["model"] = json!(self.model);
        result["model"]["turned_ends"] = json!({"sides":self.normals.len(),"across_flats_mm":2.*self.flat,"ends":self.ends,"extension":self.nose});
        result["bore_stages"] = json!(stages);
        Ok(result)
    }
}

pub(super) fn plan(b: &Obj, p: &Reconstruct, original: anyhow::Error) -> Result<Value> {
    ensure!(
        p.turn_diameters.as_ref().is_none_or(Vec::is_empty),
        "Turned edits require turned mode"
    );
    let stock = match read(b, p) {
        Ok(s) => s,
        Err(reason) => return Err(original.context(format!("No matching turned prism ({reason})"))),
    };
    let (count, peak) = stock.trim_samples(b)?;
    let mut result = stock.plan(p)?;
    result["model"]["turned_ends"]["trim_samples"] = json!(count);
    result["model"]["turned_ends"]["max_trim_deviation_mm"] = json!(peak);
    Ok(result)
}
