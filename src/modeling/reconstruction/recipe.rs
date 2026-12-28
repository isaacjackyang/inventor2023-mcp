use super::infer::{Band, Disk, Frame, Layer, Model, Profile};
use super::*;
struct Writer {
    frame: Frame,
    center: P3,
    factors: P3,
    steps: Vec<Value>,
    planes: Vec<(f64, String)>,
    low: P3,
    high: P3,
    mapped: Vec<Value>,
}
impl Writer {
    fn xy(&self, p: P2) -> P2 {
        std::array::from_fn(|i| self.center[i] + self.factors[i] * (p[i] - self.center[i]))
    }
    fn z(&self, v: f64) -> f64 {
        self.center[2] + self.factors[2] * (v - self.center[2])
    }
    fn plane(&mut self, z: f64) -> String {
        let z = self.z(z);
        if let Some((_, name)) = self.planes.iter().find(|(v, _)| (v - z).abs() < 1e-8) {
            return name.clone();
        }
        let name = format!("Level{:03}", self.planes.len() + 1);
        self.steps.push(json!({"op":"work_geometry","input":{"name":name,"kind":"fixed_plane","origin_mm":mul(self.frame.z,z),
            "x_direction":self.frame.x,"y_direction":self.frame.y}}));
        self.planes.push((z, name.clone()));
        name
    }
    fn circle(&self, d: Disk) -> Value {
        let center = self.xy(d.center);
        let (a, b) = (self.factors[0] * d.radius, self.factors[1] * d.radius);
        if self.factors[0] == self.factors[1] {
            json!({"kind":"circle","center":center,"diameter_mm":2.*a})
        } else {
            json!({"kind":"ellipse","center":center,"major_radius_mm":a.max(b),"minor_radius_mm":a.min(b),"rotation_deg":if a>b{0}else{90}})
        }
    }
    fn include(&mut self, center: P3, r: P3) {
        for i in 0..3 {
            self.low[i] = self.low[i].min(center[i] - r[i]);
            self.high[i] = self.high[i].max(center[i] + r[i]);
        }
    }
    fn layer(&mut self, name: &str, shape: &Layer, operation: &str, up: bool) -> Result<()> {
        let plane = self.plane(if up { shape.bottom } else { shape.top });
        let sketch = format!("{name}Profile");
        let mut dim = None;
        let entities = match &shape.section {
            Profile::Mixed(path) => {
                let mut entities = vec![];
                let [sx, sy, _] = self.factors;
                for seg in path {
                    let start = self.xy(seg.start);
                    let end = self.xy(seg.end);
                    let mut points = vec![start];
                    let entity = if let Some(arc) = seg.arc {
                        for i in 0..3 {
                            let t = (sy * self.frame.y[i]).atan2(sx * self.frame.x[i]);
                            for t in [t, t + PI] {
                                if arc.covers(t) {
                                    points.push(self.xy(arc.point(t)))
                                }
                            }
                        }
                        if sx == sy {
                            json!({"kind":"arc","start":start,"mid":self.xy(arc.mid()),"end":end})
                        } else {
                            let rotation = if sx > sy { 0. } else { 90. };
                            let first = arc.start_rad + arc.sweep_rad.min(0.);
                            json!({"kind":"elliptical_arc","center":self.xy(arc.disk.center),
                                "major_radius_mm":arc.disk.radius*sx.max(sy),"minor_radius_mm":arc.disk.radius*sx.min(sy),
                                "rotation_deg":rotation,"start_deg":(first.to_degrees()-rotation).rem_euclid(360.),
                                "sweep_deg":arc.sweep_rad.abs().to_degrees()})
                        }
                    } else {
                        json!({"kind":"line","start":start,"end":end})
                    };
                    for q in points {
                        for z in [shape.bottom, shape.top] {
                            self.include(self.frame.world(q, self.z(z)), [0.; 3]);
                        }
                    }
                    entities.push(entity);
                }
                entities
            }
            Profile::Polygon(p) => {
                let points = p.iter().map(|&q| self.xy(q)).collect::<Vec<_>>();
                for &q in &points {
                    for z in [shape.bottom, shape.top] {
                        self.include(self.frame.world(q, self.z(z)), [0.; 3]);
                    }
                }
                vec![json!({"kind":"polygon","points":points})]
            }
            Profile::Round(d) => {
                let center = self.xy(d.center);
                let r = d.radius * self.factors[0];
                if operation != "cut" {
                    let range = std::array::from_fn(|i| {
                        (self.frame.x[i] * r).hypot(self.frame.y[i] * self.factors[1] * d.radius)
                    });
                    for z in [shape.bottom, shape.top] {
                        self.include(self.frame.world(center, self.z(z)), range);
                    }
                }
                if self.factors[0] == self.factors[1] {
                    dim = Some(
                        json!({"op":"sketch_constraint","input":{"sketch":sketch,"relation":"diameter",
                        "first":{"kind":"circle","index":1},"parameter":format!("{name}Diameter"),"text_mm":[center[0]+1.4*r,center[1]+1.4*r]}}),
                    );
                }
                vec![self.circle(*d)]
            }
        };
        self.steps
            .push(json!({"op":"sketch","input":{"name":sketch,"plane":plane,"entities":entities}}));
        if let Some(step) = dim {
            self.steps.push(step)
        }
        let depth = (shape.top - shape.bottom) * self.factors[2];
        positive(depth)?;
        self.steps.push(
            json!({"op":"extrude","input":{"name":name,"sketch":sketch,"operation":operation,
            "direction":if up{"positive"}else{"negative"},"distance_mm":depth}}),
        );
        self.mapped.push(
            json!({"name":name,"operation":operation,"step":self.steps.len(),"distance_mm":depth}),
        );
        Ok(())
    }
    fn shoulder(&mut self, name: &str, r: Band, from_top: bool) -> Result<()> {
        if let Some(t) = r.taper {
            let mut sections = vec![];
            for (suffix, radius, z) in [
                (
                    "Entry",
                    r.disk.radius,
                    if t.entry_high { r.hi } else { r.lo },
                ),
                (
                    "Neck",
                    t.narrow_radius,
                    if t.entry_high { r.lo } else { r.hi },
                ),
            ] {
                let plane = self.plane(z);
                let sketch = format!("{name}{suffix}");
                let entity = self.circle(Disk { radius, ..r.disk });
                self.steps.push(json!({"op":"sketch","input":{"name":sketch,"plane":plane,"entities":[entity]}}));
                sections.push(sketch);
            }
            self.steps.push(
                json!({"op":"loft","input":{"name":name,"sections":sections,"operation":"cut"}}),
            );
            self.mapped
                .push(json!({"name":name,"operation":"loft_cut","step":self.steps.len()}));
        } else {
            self.cut(name, r, !from_top)?;
        }

        Ok(())
    }
    fn drill(
        &mut self,
        h: &infer::Bore,
        low: f64,
        high: f64,
        tip_height: f64,
        with_recess: bool,
    ) -> Result<()> {
        let plane = self.plane(if h.from_top { high } else { low });
        let center = self.xy(h.shaft.disk.center);
        let diameter = h.shaft.disk.radius * 2. * self.factors[0];
        let mut input = json!({"name":h.feature,"plane":plane,"centers_mm":[center],"diameter_mm":diameter,
                "direction":if h.from_top{"negative"}else{"positive"}});
        if !h.through {
            input["depth_mm"] = json!((high - low - tip_height) * self.factors[2]);
        }
        if h.tip.is_some() {
            input["tip_deg"] = json!(
                2. * (diameter / 2.)
                    .atan2(tip_height * self.factors[2])
                    .to_degrees()
            );
        }
        if with_recess && let Some(r) = h.recess {
            let diameter_mm = 2. * r.disk.radius * self.factors[0];
            let depth_mm = (r.hi - r.lo) * self.factors[2];
            input["recess"] = if let Some(t) = r.taper {
                let angle_deg = 2.
                    * ((r.disk.radius - t.narrow_radius) * self.factors[0])
                        .atan2(depth_mm)
                        .to_degrees();
                json!({"kind":"countersink","diameter_mm":diameter_mm,"angle_deg":angle_deg})
            } else {
                json!({"kind":"counterbore","diameter_mm":diameter_mm,"depth_mm":depth_mm})
            };
        }
        self.steps.push(json!({"op":"hole","input":input}));
        self.mapped.push(json!({"name":h.feature,"operation":"hole","step":self.steps.len(),"through":h.through,"diameter_mm":diameter}));
        Ok(())
    }
    fn cut(&mut self, name: &str, band: Band, up: bool) -> Result<()> {
        self.layer(
            name,
            &Layer {
                section: Profile::Round(band.disk),
                bottom: band.lo,
                top: band.hi,
            },
            "cut",
            up,
        )
    }
}

pub(super) fn plan(m: &Model, p: &Reconstruct) -> Result<Value> {
    let factors = p.factors.unwrap_or([1.; 3]);
    ensure!(
        factors.iter().all(|x| (1e-5..=1e4).contains(x)),
        "Scale factors must be 0.00001 to 10000"
    );
    let pivot = p.center_mm.unwrap_or_default();
    check::coord(pivot)?;
    let [cx, cy] = m.frame.xy(pivot);
    let mut w = Writer {
        frame: m.frame,
        center: [cx, cy, dot(m.frame.z, pivot)],
        factors,
        steps: vec![],
        planes: vec![],
        low: [f64::INFINITY; 3],
        high: [f64::NEG_INFINITY; 3],
        mapped: vec![],
    };
    w.layer("Stock", &m.stock, "new_body", true)?;
    for (i, b) in m.bosses.iter().enumerate() {
        w.layer(
            &format!("Boss{:03}", i + 1),
            b,
            "join",
            b.bottom >= m.stock.top - EPS,
        )?;
    }
    for (i, layer) in m.pockets.iter().enumerate() {
        w.layer(
            &format!("Pocket{:03}", i + 1),
            layer,
            "cut",
            (layer.bottom - m.stock.bottom).abs() < EPS,
        )?;
    }
    let elliptical = factors[0] != factors[1];
    for h in &m.holes {
        let [low, high] = h.span();
        let tip_height = h.tip.map_or(0., |tip| tip.hi - tip.lo);
        if elliptical || !h.steps.is_empty() || !h.opposite.is_empty() {
            ensure!(
                !elliptical || h.tip.is_none(),
                "A drill point requires equal radial factors"
            );
            if elliptical {
                w.cut(
                    &h.feature,
                    Band {
                        lo: low,
                        hi: high,
                        ..h.shaft
                    },
                    !h.from_top,
                )?;
            } else {
                w.drill(h, low, high, tip_height, false)?;
            }
            // The full-depth pilot has already removed all equal-diameter
            // lands. A redundant cut in a land fails in the native kernel.
            let removes_material =
                |r: Band| r.taper.is_some() || r.disk.radius > h.shaft.disk.radius + EPS;
            for (i, &step) in h.steps.iter().enumerate() {
                if removes_material(step) {
                    w.shoulder(&format!("{}Step{:02}", h.feature, i + 1), step, h.from_top)?;
                }
            }
            if let Some(r) = h.recess
                && removes_material(r)
            {
                w.shoulder(&format!("{}Recess", h.feature), r, h.from_top)?;
            }
            for (i, &r) in h.opposite.iter().enumerate() {
                if removes_material(r) {
                    w.shoulder(
                        &format!("{}Opposite{:02}", h.feature, i + 1),
                        r,
                        !h.from_top,
                    )?;
                }
            }
        } else {
            w.drill(h, low, high, tip_height, true)?;
        }
    }
    let mut elliptical_cuts = elliptical && !m.holes.is_empty();
    for (index, h) in m.cross_holes.iter().enumerate() {
        let name = format!("CrossBore{:03}", index + 1);
        let plane = format!("{name}Plane");
        let i = h.axis;
        let j = 1 - i;
        let [x, y, z] = h.entry;
        let origin = m.frame.world(w.xy([x, y]), w.z(z));
        let basis = [m.frame.x, m.frame.y];
        let inward = mul(basis[i], (h.end[i] - h.entry[i]).signum());
        w.steps.push(json!({"op":"work_geometry","input":{"name":plane,"kind":"fixed_plane","origin_mm":origin,
            "x_direction":basis[j],"y_direction":cross(inward,basis[j])}}));
        let depth = h.depth() * factors[i];
        let (a, b) = (h.radius * factors[j], h.radius * factors[2]);
        let operation = if a == b {
            let mut input = json!({"name":name,"plane":plane,"centers_mm":[[0.,0.]],"diameter_mm":2.*a,"direction":"positive"});
            if !h.through {
                input["depth_mm"] = json!(depth);
            }
            w.steps.push(json!({"op":"hole","input":input}));
            "hole"
        } else {
            elliptical_cuts = true;
            let sketch = format!("{name}Profile");
            w.steps.push(json!({"op":"sketch","input":{"name":sketch,"plane":plane,"entities":[
                {"kind":"ellipse","center":[0.,0.],"major_radius_mm":a.max(b),"minor_radius_mm":a.min(b),"rotation_deg":if a>b{0}else{90}}]}}));
            w.steps.push(json!({"op":"extrude","input":{"name":name,"sketch":sketch,"direction":"positive","operation":"cut","distance_mm":depth}}));
            "cut"
        };
        w.mapped.push(json!({"name":name,"operation":operation,"step":w.steps.len(),"through":h.through,"original_diameter_mm":2.*h.radius,"radii_mm":[a,b],"distance_mm":depth}));
    }
    let volume = m.volume()?;
    let scaled = volume * factors.iter().product::<f64>();
    ensure!(
        scaled.is_finite() && scaled > EPS,
        "Degenerate scaled volume"
    );
    let job = json!({"steps":w.steps});
    Job::parse(serde_json::from_value(job.clone())?)?.check()?;
    Ok(
        json!({"recipe":job,"features":w.mapped,"factors":factors,"center_mm":pivot,"edited_volume_mm3":volume,
        "volume_mm3":scaled,"bounds_mm":{"min":w.low,"max":w.high},"elliptical_cuts":elliptical_cuts,
        "scope":"New geometric reconstruction. No original history, annotations, threads, material or external links. Lengths in mm. Scaling uses the reported local frame."}),
    )
}
pub(super) fn build(a: &Obj, report: Value) -> Result<Value> {
    let job = Job::parse(serde_json::from_value(report["recipe"].clone())?)?;
    job.check()?;
    ensure!(
        job.key.is_none()
            && a.obj("TransactionManager")?
                .pending_transaction()?
                .is_none(),
        "Finish the active edit before creating a part"
    );
    let d = new_doc(a, PART)?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    cleanup_new(true, &d, || {
        transaction(a, &d, "MCP reconstruct solid", || {
            let mut diameters = vec![];
            for (i, step) in job.steps.iter().enumerate() {
                x.run(step)
                    .with_context(|| format!("Reconstruction step {}", i + 1))?;
                ensure!(
                    bool::try_from(&d.call("Update2", vec![false.into()])?)?,
                    "Rebuild failed after step {}",
                    i + 1
                );
                if let Step::Hole(h) = step {
                    let hole = x.features()?.obj("HoleFeatures")?.item(h.name.as_str())?;
                    if let Some(angle) = h.tip_deg {
                        ensure!(
                            !hole.flag("FlatBottom")?
                                && (hole.obj("BottomTipAngle")?.number("Value")?.to_degrees()
                                    - angle)
                                    .abs()
                                    < 1e-6,
                            "Incorrect drill point"
                        );
                    }
                    let param = hole.obj("HoleDiameter")?;
                    let mm = param.number("Value")? * 10.;
                    ensure!(
                        (mm - h.diameter_mm.context("Missing hole size")?).abs() < EPS,
                        "Unexpected hole diameter"
                    );
                    diameters.push(json!({"feature":h.name,"name":param.text("Name")?,"expression":param.text("Expression")?,"diameter_mm":mm}));
                }
            }
            let bodies = c.obj("SurfaceBodies")?;
            if report["method"] == "planar" {
                ensure!(
                    bodies.int("Count")? == job.steps.len() as i32,
                    "Incorrect planar body count"
                );
                let mut measurements = vec![];
                let mut volume = 0.;
                for step in &job.steps {
                    let Step::PlanarSolid(s) = step else {
                        bail!("Unexpected planar step")
                    };
                    let feature = x
                        .features()?
                        .obj("NonParametricBaseFeatures")?
                        .item(s.name.as_str())?;
                    let measured = s.read_back(&feature)?;
                    volume += measured["volume_mm3"]
                        .as_f64()
                        .context("Missing planar volume")?;
                    measurements.push(measured);
                }
                return Ok(
                    json!({"geometry_version":c.text("ModelGeometryVersion")?,"features":report["features"],
                "bodies":measurements,"body_count":measurements.len(),"diameter_parameters":[],"volume_mm3":volume,
                "bounds_mm":report["bounds_mm"],"fingerprint":report["fingerprint"],"saved":false}),
                );
            }
            ensure!(
                bodies.int("Count")? == 1,
                "Expected exactly one output body"
            );
            let b = bodies.item(1)?;
            ensure!(
                b.flag("IsSolid")? && b.obj("FaceShells")?.int("Count")? == 1,
                "Expected one closed solid"
            );
            let drilled =
                report["model"]["radial_drills"].is_array() || report["method"] == "machined";
            let precise = drilled
                || report["method"] == "rounded"
                || report["model"]["oblique_edges"].is_number();
            let volume = if drilled {
                super::radial::drilled_volume_cm3(&b)?
            } else if precise {
                b.precise_volume_cm3()?
            } else {
                b.volume_cm3()?
            } * 1000.;
            let expected = report["volume_mm3"]
                .as_f64()
                .context("Missing expected volume")?;
            ensure!(
                (volume - expected).abs() < 0.001 + if precise { 0. } else { expected * 1e-4 },
                "Rebuilt volume differs ({volume} vs {expected} mm3)"
            );
            let measured = inspect::bounds(&b.obj("PreciseRangeBox")?)?;
            for k in ["min", "max"] {
                let p: P3 = serde_json::from_value(measured[k].clone())?;
                let q: P3 = serde_json::from_value(report["bounds_mm"][k].clone())?;
                ensure!(distance(p, q) < 0.001, "Unexpected rebuilt {k} coordinates");
            }
            Ok(
                json!({"geometry_version":c.text("ModelGeometryVersion")?,"features":report["features"],"diameter_parameters":diameters,
            "volume_mm3":volume,"bounds_mm":measured,"fingerprint":report["fingerprint"],"saved":false}),
            )
        })
    })
}
