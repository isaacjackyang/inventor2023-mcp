//! Cut projected windows or join a two-tier rest on an existing solid.
//! The panel dimensions define the local layout envelope only. All
//! intersections are resolved by Inventor against the existing B-rep.
use super::*;

request!(
    #[derive(Serialize)]
    SurfaceMount {
        /// The current saved or unsaved standard IPT, with one closed solid.
        document_id:String,
        geometry_version:String,
        /// Local XY datum for the nominal panel. For rests this is the base of the foot. No panel is added.
        origin_mm:P3,
        /// Orthogonal sketch axes. Their right-handed normal gives positive build direction.
        x_direction:P3,
        y_direction:P3,
        /// Required for grille windows, forbidden for rests. Cut from the datum to this positive depth.
        cut_depth_mm:Option<f64>,
        /// For nonconic rational NURBS only, explicitly permit a bounded cubic approximation (0.00001..0.01 mm). Omit to require exact spans. Full canonical circles and ellipses use analytic sketch entities.
        rational_tolerance_mm:Option<f64>
    }
);

pub(super) struct Mounted {
    job: Job,
    recipe: Value,
    counts: Vec<(String, String, String, usize)>,
    cutting: bool,
    nominal: Value,
}

impl SurfaceMount {
    pub(super) fn plan(&self, input: &Plastic) -> Result<Mounted> {
        input.check_name()?;
        ensure!(
            !self.geometry_version.trim().is_empty(),
            "Require a current geometry version"
        );
        let x = select::unit(self.x_direction)?;
        let y = select::unit(self.y_direction)?;
        ensure!(
            select::dot(x, y).abs() < 1e-9,
            "Expected perpendicular mounting axes"
        );
        let normal = select::unit(cage::cross(x, y))?;
        let cutting = match input.shape {
            PlasticShape::NurbsRest { .. } | PlasticShape::NurbsGrill { .. } => {
                return self.curves(input, x, y, normal);
            }
            PlasticShape::ProfileGrill { .. } | PlasticShape::Grill { .. } => true,
            PlasticShape::PolygonRest { .. }
            | PlasticShape::CircularRest { .. }
            | PlasticShape::Rest { .. } => false,
            _ => bail!("Mount a planar grille or two-tier rest on an existing body"),
        };
        ensure!(
            self.rational_tolerance_mm.is_none(),
            "A rational tolerance requires a NURBS profile"
        );
        let layout = input.nominal()?;
        ensure!(
            if cutting {
                self.cut_depth_mm
                    .is_some_and(|z| (0.01..=100000.).contains(&z))
            } else {
                self.cut_depth_mm.is_none()
            },
            "Supply cut_depth_mm in 0.01..100000 only for a mounted grille"
        );
        let mut steps = vec![];
        let mut counts = vec![];
        let mut height = 0.;
        for (tier, pad) in layout.pads.iter().skip(1).enumerate() {
            // Legacy rectangular tiers can both start at the panel XY plane.
            // Mounts instead place each tier at its own exposed shoulder.
            let depth = match &input.shape {
                PlasticShape::Rest {
                    foot_rise_mm,
                    seat_rise_mm,
                    ..
                } => {
                    if tier == 0 {
                        *foot_rise_mm
                    } else {
                        *seat_rise_mm
                    }
                }
                _ => self.cut_depth_mm.unwrap_or(pad.depth.mm),
            };
            ensure!(pad.cut == cutting, "Unexpected layout operation");
            let plane = format!("{}Datum", pad.name);
            let origin: P3 = std::array::from_fn(|k| self.origin_mm[k] + height * normal[k]);
            steps.push(json!({"op":"work_geometry","input":{"kind":"fixed_plane","name":plane,"origin_mm":origin,"x_direction":x,"y_direction":y}}));
            for (i, outline) in pad.outlines.iter().enumerate() {
                let name = if cutting {
                    format!("{}_{}", pad.name, i + 1)
                } else {
                    pad.name.clone()
                };
                let sketch = format!("{name}Profile");
                steps.push(json!({"op":"sketch","input":{"name":sketch,"plane":plane,"entities":outline.numeric()}}));
                let mut feature = json!({"name":name,"sketch":sketch,"operation":if cutting{"cut"}else{"join"},"direction":"positive","distance_mm":depth});
                if let Some(taper) = pad.station.as_ref().and_then(|b| b.draft.as_ref()) {
                    feature["taper_deg"] = json!(-taper.deg);
                }
                steps.push(json!({"op":"extrude","input":feature}));
                counts.push((
                    if i == 0 { plane.clone() } else { String::new() },
                    sketch,
                    name,
                    outline.count(),
                ));
            }
            height += depth;
        }
        self.assemble(steps, counts, cutting, layout.metrics)
    }
    fn assemble(
        &self,
        steps: Vec<Value>,
        counts: Vec<(String, String, String, usize)>,
        cutting: bool,
        nominal: Value,
    ) -> Result<Mounted> {
        ensure!(
            !counts.is_empty() && steps.len() <= 128,
            "Use at most 63 individual windows"
        );
        let recipe = json!({"document_id":self.document_id,"geometry_version":self.geometry_version,"steps":steps});
        let job = Job::parse(serde_json::from_value(recipe.clone())?)?;
        job.check()?;
        Ok(Mounted {
            job,
            recipe,
            counts,
            cutting,
            nominal,
        })
    }
}
// The wire representation is shared by the section integrator and the
// sketch builder. Keep this serializable because plastic jobs are replayable.
request!(
    #[derive(Serialize)]
    MountCurve {
        order:i32,
        poles_mm:Vec<P2>,
        #[serde(default)]
        knots:Vec<f64>,
        weights:Option<Vec<f64>>,
        periodic:Option<bool>
    }
);

// A full conic made of four canonical rational quarter spans can be
// represented without passing weights through SketchFixedSplines.Add.
// Check every endpoint, tangent intersection and normalized weight.
// Matching a few points on the curve would also accept non-conic profiles.
fn conic(profile: &[Value]) -> Option<Value> {
    if profile.len() != 4 {
        return None;
    }
    let mut p = [[[0.; 2]; 3]; 4];
    for (piece, points) in profile.iter().zip(&mut p) {
        if piece["order"] != 3 {
            return None;
        }
        let [a, b, c]: [f64; 3] = serde_json::from_value(piece["weights"].clone()).ok()?;
        if !(a > 0.
            && (c / a - 1.).abs() < 2e-14
            && (b / a - std::f64::consts::FRAC_1_SQRT_2).abs() < 2e-14)
        {
            return None;
        }
        *points = serde_json::from_value(piece["poles_mm"].clone()).ok()?;
    }
    let center: P2 = std::array::from_fn(|j| 0.5 * (p[0][0][j] + p[2][0][j]));
    let axes: [P2; 4] = p.map(|seg| std::array::from_fn(|j| seg[0][j] - center[j]));
    let [a, b] = [axes[0], axes[1]].map(|v| v[0].hypot(v[1]));
    if a.min(b) < 1e-6 || (axes[0][0] * axes[1][0] + axes[0][1] * axes[1][1]).abs() > 1e-13 * a * b
    {
        return None;
    }
    let eps = (2e-13 * a.max(b)).clamp(1e-13, 1e-9);
    for (i, segment) in p.iter().enumerate() {
        let next = (i + 1) % 4;
        for (j, &origin) in center.iter().enumerate() {
            if (axes[i][j] + axes[(i + 2) % 4][j]).abs() > eps
                || (segment[1][j] - origin - axes[i][j] - axes[next][j]).abs() > eps
                || (segment[2][j] - p[next][0][j]).abs() > eps
            {
                return None;
            }
        }
    }
    if (a - b).abs() <= eps {
        return Some(json!({"kind":"circle","center":center,"diameter_mm":2.*a}));
    }
    let v = axes[usize::from(b > a)];
    Some(
        json!({"kind":"ellipse","center":center,"major_radius_mm":a.max(b),"minor_radius_mm":a.min(b),"rotation_deg":v[1].atan2(v[0]).to_degrees()}),
    )
}

impl SurfaceMount {
    fn curves(&self, input: &Plastic, x: P3, y: P3, normal: P3) -> Result<Mounted> {
        let (loops, depths, cutting) = match &input.shape {
            PlasticShape::NurbsRest {
                foot,
                seat,
                foot_rise_mm,
                seat_rise_mm,
            } => {
                ensure!(
                    self.cut_depth_mm.is_none(),
                    "Omit cut_depth_mm for a support"
                );
                (vec![foot, seat], vec![*foot_rise_mm, *seat_rise_mm], false)
            }
            PlasticShape::NurbsGrill { boundary, openings } => {
                ensure!(
                    (1..=31).contains(&openings.len()),
                    "Use 1..31 disjoint window outlines"
                );
                let depth = self
                    .cut_depth_mm
                    .context("Specify cut_depth_mm for windows")?;
                let mut rings = vec![boundary];
                rings.extend(openings);
                (rings, vec![depth; openings.len()], true)
            }
            _ => bail!("Expected a NURBS layout"),
        };
        ensure!(
            depths.iter().all(|z| (0.01..=100000.).contains(z)),
            "Use depths of 0.01..100000 mm"
        );
        let mut section = nurbs::nurbs_section(serde_json::from_value(
            json!({"loops":loops,"height_mm":1.}),
        )?)?;
        let recipe = section["recipe"].take();
        let entities = recipe["steps"][0]["input"]["entities"]
            .as_array()
            .context("No section profiles")?;
        let mut steps = vec![];
        let mut counts = vec![];
        let mut height = 0.;
        if let Some(t) = self.rational_tolerance_mm {
            ensure!(
                (1e-5..=0.01).contains(&t),
                "Use rational_tolerance_mm in 0.00001..0.01"
            );
        }
        let mut profiles = Vec::new();
        for (i, depth) in depths.iter().enumerate() {
            let info = &section["loops"][i + usize::from(cutting)];
            let start = info["first_entity"]
                .as_u64()
                .context("Missing section index")? as usize
                - 1;
            let count = info["span_count"]
                .as_u64()
                .context("Missing section size")? as usize;
            let profile = entities
                .get(start..start + count)
                .context("Missing section entities")?;
            let mut bound = 0_f64;
            let profile = if let Some(entity) = conic(profile) {
                vec![entity]
            } else if let Some(t) = self.rational_tolerance_mm {
                let mut mapped = Vec::new();
                for piece in profile {
                    let (entity, b) = nurbs::mounted_span(piece, t)?;
                    bound = bound.max(b);
                    mapped.push(entity);
                }
                mapped
            } else {
                profile.to_vec()
            };
            profiles.push(json!({"kind":profile[0]["kind"],"spans":profile.len(),"approximation_bound_mm":bound}));
            let name = if cutting {
                format!("{}_Window{}", input.name, i + 1)
            } else if i == 0 {
                format!("{}_Foot", input.name)
            } else {
                format!("{}_Seat", input.name)
            };
            let plane = format!("{name}Datum");
            let sketch = format!("{name}Profile");
            let origin: P3 = std::array::from_fn(|k| self.origin_mm[k] + height * normal[k]);
            steps.push(json!({"op":"work_geometry","input":{"kind":"fixed_plane","name":plane,"origin_mm":origin,"x_direction":x,"y_direction":y}}));
            steps.push(
                json!({"op":"sketch","input":{"name":sketch,"plane":plane,"entities":profile}}),
            );
            steps.push(json!({"op":"extrude","input":{"name":name,"sketch":sketch,"operation":if cutting{"cut"}else{"join"},"direction":"positive","distance_mm":depth}}));
            let budget = profile
                .iter()
                .filter_map(|e| e["poles_mm"].as_array())
                .map(Vec::len)
                .sum();
            counts.push((plane, sketch, name, budget));
            if !cutting {
                height += depth;
            }
        }
        let metrics = json!({"native_profiles":profiles,"loops":section["loops"],"topology_screen":section["topology_screen"],
            "net_area_mm2":section["area_mm2"], "net_region":if cutting {"grille_frame"}else{"shoulder"}});
        self.assemble(steps, counts, cutting, metrics)
    }
}
impl Mounted {
    pub(super) fn symbols(&self, s: &mut check::Symbols) -> Result<()> {
        for (plane, sketch, feature, count) in &self.counts {
            if !plane.is_empty() {
                s.add("plane", plane)?;
            }
            s.add("sketch", sketch)?;
            s.add("feature", feature)?;
            s.budget += *count + 3;
        }
        Ok(())
    }

    fn volume(x: &Ctx<'_>) -> Result<f64> {
        let bodies = x.c.obj("SurfaceBodies")?;
        ensure!(bodies.int("Count")? == 1, "Mount on exactly one solid");
        let body = bodies.item(1)?;
        ensure!(
            body.flag("IsSolid")?
                && bool::try_from(
                    &body.call("IsEntityValid", vec![crate::com::missing(), 7.into()])?
                )?,
            "Expected one valid solid"
        );
        let v = body.precise_volume_cm3()? * 1000.;
        ensure!(v.is_finite() && v > 0., "Invalid mounted body volume");
        Ok(v)
    }

    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        ensure!(
            self.job.key.as_ref() == Some(&crate::cad::id(x.d)?)
                && self.job.version.as_ref() == Some(&x.c.text("ModelGeometryVersion")?),
            "Stale mounting target"
        );
        let start = Self::volume(x)?;
        let mut v = start;
        let mut results = vec![];
        for step in &self.job.steps {
            let report = x.run(step)?;
            if x.d.flag("RequiresUpdate")? {
                isolation::files::update(x.d)?;
            }
            if matches!(step, Step::Extrude(_)) {
                let after = Self::volume(x)?;
                let delta = after - v;
                ensure!(
                    if self.cutting {
                        delta < -1e-6
                    } else {
                        delta > 1e-6
                    },
                    "A mounting operation did not change the body as expected"
                );
                results.push(json!({"feature":report,"delta_mm3":delta}));
                v = after;
            }
        }
        ensure!(
            results.len() == self.counts.len(),
            "Unexpected mounted feature count"
        );
        Ok(
            json!({"mounted":true,"native_profiles":self.nominal.get("native_profiles"),"features":results,"before_mm3":start,"volume_mm3":v,
            "delta_mm3":v-start,"geometry_version":x.c.text("ModelGeometryVersion")?}),
        )
    }
    pub(super) fn preview(&self, input: &Plastic) -> Value {
        json!({"mounted":true,"cutting":self.cutting,"features":self.counts.len(),"nominal_panel_metrics":self.nominal,
            "snapshot":self.recipe,"mount_job":{"document_id":self.job.key,"geometry_version":self.job.version,
            "steps":[{"op":"plastic","input":input}]},
            "scope":"Projected numeric profiles on an existing solid in a fixed local frame. Nominal panel metrics describe only the reference layout. Run mount_job for atomic, volume-checked native extrusions. Depth determines whether a cut breaks through. No conformal offsets or automatic surface following."})
    }
}
