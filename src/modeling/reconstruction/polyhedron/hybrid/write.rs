use super::*;
struct Map {
    frame: Frame,
    scale: P3,
    center: P3,
}
impl Map {
    fn linear(&self, p: P3) -> P3 {
        let f = self.frame;
        f.world(
            [dot(f.x, p) * self.scale[0], dot(f.y, p) * self.scale[1]],
            dot(f.z, p) * self.scale[2],
        )
    }
    fn point(&self, p: P3) -> P3 {
        add(self.center, self.linear(sub(p, self.center)))
    }
    fn axes(&self, a: P3, b: P3) -> Result<(Frame, P3)> {
        let z = unit(sub(b, a))?;
        let basis = [self.frame.x, self.frame.y, self.frame.z];
        let i = (0..3)
            .min_by(|&i, &j| dot(z, basis[i]).abs().total_cmp(&dot(z, basis[j]).abs()))
            .unwrap();
        let local = Frame::new(z, Some(basis[i]))?;
        let mut scales = [0.; 3];
        for (i, v) in [local.x, local.y, z].into_iter().enumerate() {
            let vec = self.linear(v);
            scales[i] = select::norm(vec);
            ensure!(
                distance(unit(vec)?, v) < 1e-10,
                "Anisotropic scaling would shear the cylindrical flank. Align the scaling frame or use equal factors"
            );
            if let Some(&exact) = self
                .scale
                .iter()
                .find(|&&k| (scales[i] - k).abs() < k * 1e-12)
            {
                scales[i] = exact
            }
        }
        Ok((local, scales))
    }
}
struct Writer {
    transform: Map,
    steps: Vec<Value>,
    features: Vec<Value>,
    holes: Vec<Value>,
    flanks: Vec<Value>,
    points: Vec<P3>,
    volume: f64,
    moment: P3,
    ellipses: bool,
}
impl Writer {
    fn plane(&mut self, name: &str, a: P3, b: P3) -> Result<(String, Frame, P3)> {
        let (f, s) = self.transform.axes(a, b)?;
        let plane = format!("{name}Plane");
        self.steps.push(json!({"op":"work_geometry","input":{"name":plane,"kind":"fixed_plane","origin_mm":self.transform.point(a),"x_direction":f.x,"y_direction":f.y}}));
        Ok((plane, f, s))
    }
    fn extrude(&mut self, name: &str, plane: &str, entities: Value, depth: f64, op: &str) {
        let sketch = format!("{name}Profile");
        self.steps
            .push(json!({"op":"sketch","input":{"name":sketch,"plane":plane,"entities":entities}}));
        self.steps.push(json!({"op":"extrude","input":{"name":name,"sketch":sketch,"direction":"positive","operation":op,"distance_mm":depth}}));
    }
    fn patch(&mut self, index: usize, patch: Patch) -> Result<()> {
        let name = format!("Flank{:03}", index + 1);
        let Rim {
            c,
            p,
            q,
            r,
            mid,
            sweep,
        } = patch.rim;
        let end = patch.end;
        let (plane, f, [sx, sy, sz]) = self.plane(&name, c, end)?;
        let v = unit(sub(mid, c))?;
        let angle = dot(v, f.y).atan2(dot(v, f.x));
        let xy = |p| [dot(sub(p, c), f.x) * sx, dot(sub(p, c), f.y) * sy];
        let (a, b) = (r * sx, r * sy);
        let arc = if sx == sy {
            json!({"kind":"arc","start":xy(p),"mid":xy(mid),"end":xy(q)})
        } else {
            self.ellipses = true;
            let rot = if a > b { 0. } else { 90. };
            json!({"kind":"elliptical_arc","center":[0.,0.],"major_radius_mm":a.max(b),"minor_radius_mm":a.min(b),"rotation_deg":rot,"start_deg":((angle-sweep/2.).to_degrees()-rot).rem_euclid(360.),"sweep_deg":sweep.to_degrees()})
        };
        let op = if patch.cut { "cut" } else { "join" };
        let h = distance(c, end);
        self.extrude(
            &name,
            &plane,
            json!([arc,{"kind":"line","start":xy(q),"end":xy(p)}]),
            h * sz,
            op,
        );
        if let Some(clip) = patch.clip {
            // At each end the plane contributes a linear axial displacement
            // to the projected support of the transformed circular arc.
            for height in [clip.lower, clip.upper] {
                let origin = self.transform.point(add(c, mul(f.z, height.offset)));
                let lift = |u| {
                    self.transform
                        .linear(add(u, mul(f.z, dot(height.gradient, u))))
                };
                let (u, w) = (lift(mul(f.x, r)), lift(mul(f.y, r)));
                for i in 0..3 {
                    let t = w[i].atan2(u[i]);
                    for phi in [t, t + PI] {
                        if (phi - angle + sweep / 2.).rem_euclid(TAU) <= sweep {
                            self.points
                                .push(add(origin, add(mul(u, phi.cos()), mul(w, phi.sin()))))
                        }
                    }
                }
            }
            let (dv, moment) = clip.removal(patch.rim, f.z, v);
            ensure!(patch.cut && dv > 1e-9, "Empty clipped segment");
            self.moment = sub(self.moment, moment);
            self.volume -= dv;
            self.features.push(json!({"name":name,"step":self.steps.len(),"operation":op,"distance_mm":h*sz,"radii_mm":[a,b]}));
            self.flanks.push(json!({"feature":name,"centers_mm":[c,end],"radius_mm":r,"sweep_deg":sweep.to_degrees(),"mid_mm":mid,"operation":op,"volume_delta_mm3":-dv,"limits_mm":clip}));
            return Ok(());
        }
        // Axis-aligned bounds include interior extrema of the transformed arc.
        for i in 0..3 {
            let t = (b * f.y[i]).atan2(a * f.x[i]);
            for u in [t, t + PI] {
                if (u - angle + sweep / 2.).rem_euclid(TAU) <= sweep {
                    for pt in [c, end] {
                        self.points.push(add(
                            self.transform.point(pt),
                            f.world([a * u.cos(), b * u.sin()], 0.),
                        ));
                    }
                }
            }
        }
        let segment = sweep - sweep.sin();
        let dv = 0.5 * r * r * segment * h * if patch.cut { -1. } else { 1. };
        let centroid = add(
            mul(add(c, end), 0.5),
            mul(v, 4. * r * (sweep / 2.).sin().powi(3) / (3. * segment)),
        );
        self.moment = add(self.moment, mul(centroid, dv));
        self.volume += dv;
        self.features.push(json!({"name":name,"step":self.steps.len(),"operation":op,"distance_mm":h*sz,"radii_mm":[a,b]}));
        self.flanks.push(json!({"feature":name,"centers_mm":[c,end],"radius_mm":r,"sweep_deg":sweep.to_degrees(),"mid_mm":mid,"operation":op,"volume_delta_mm3":dv}));
        Ok(())
    }
    fn taper(&mut self, index: usize, t: Wall) -> Result<()> {
        let name = format!("HybridSink{:03}", index + 1);
        let (f, [sx, sy, _]) = self.transform.axes(t.a, t.b)?;
        let mut sections = vec![];
        for (suffix, origin, r) in [("Mouth", t.b, t.end_r), ("Neck", t.a, t.r)] {
            let plane = format!("{name}{suffix}Plane");
            let sketch = format!("{name}{suffix}");
            self.steps.push(json!({"op":"work_geometry","input":{"name":plane,"kind":"fixed_plane","origin_mm":self.transform.point(origin),"x_direction":f.x,"y_direction":f.y}}));
            let (a, b) = (r * sx, r * sy);
            let e = if sx == sy {
                json!({"kind":"circle","center":[0.,0.],"diameter_mm":2.*a})
            } else {
                self.ellipses = true;
                json!({"kind":"ellipse","center":[0.,0.],"major_radius_mm":a.max(b),"minor_radius_mm":a.min(b),"rotation_deg":if a>b{0}else{90}})
            };
            self.steps
                .push(json!({"op":"sketch","input":{"name":sketch,"plane":plane,"entities":[e]}}));
            sections.push(sketch);
        }
        self.steps
            .push(json!({"op":"loft","input":{"name":name,"sections":sections,"operation":"cut"}}));
        self.features
            .push(json!({"name":name,"step":self.steps.len(),"operation":"loft_cut"}));
        let (a, b) = (t.r, t.end_r);
        let sum = a * a + a * b + b * b;
        let dv = PI * distance(t.a, t.b) * sum / 3.;
        let centroid = add(
            t.a,
            mul(
                sub(t.b, t.a),
                (a * a + 2. * a * b + 3. * b * b) / (4. * sum),
            ),
        );
        self.volume -= dv;
        self.moment = sub(self.moment, mul(centroid, dv));
        Ok(())
    }
    fn drill(
        &mut self,
        index: usize,
        w: Wall,
        r: f64,
        slope: Option<inclined::Slope>,
    ) -> Result<()> {
        let name = format!("HybridBore{:03}", index + 1);
        let tool = if let Some(s) = slope {
            s.tool(w, r)?
        } else {
            w
        };
        let (plane, _, [sx, sy, sz]) = self.plane(&name, tool.a, tool.b)?;
        let (a, b) = (r * sx, r * sy);
        let h = distance(w.a, w.b);
        let depth = distance(tool.a, tool.b) * sz;
        let op = if sx == sy && slope.is_none() {
            self.steps.push(json!({"op":"hole","input":{"name":name,"plane":plane,"centers_mm":[[0.,0.]],"diameter_mm":2.*a,"depth_mm":depth,"direction":"positive"}}));
            "hole"
        } else if sx == sy {
            self.extrude(
                &name,
                &plane,
                json!([{"kind":"circle","center":[0.,0.],"diameter_mm":2.*a}]),
                depth,
                "cut",
            );
            "cut"
        } else {
            self.ellipses = true;
            self.extrude(&name,&plane,json!([{"kind":"ellipse","center":[0.,0.],"major_radius_mm":a.max(b),"minor_radius_mm":a.min(b),"rotation_deg":if a>b{0}else{90}}]),depth,"cut");
            "cut"
        };
        let dv = PI * r * r * h;
        self.volume -= dv;
        let center = if let Some(s) = slope {
            s.centroid(w, r)?
        } else {
            mul(add(w.a, w.b), 0.5)
        };
        self.moment = sub(self.moment, mul(center, dv));
        self.features.push(json!({"name":name,"operation":op,"step":self.steps.len(),"radii_mm":[a,b],"distance_mm":depth,"original_diameter_mm":w.r*2.}));
        self.holes.push(json!({"feature":name,"entry_mm":w.a,"end_mm":w.b,"original_diameter_mm":2.*w.r,"diameter_mm":2.*r,"depth_mm":h}));
        if let Some(s) = slope {
            let entry = self.holes.last_mut().context("Missing hole")?;
            entry["oblique"] = json!({"gradients":s.gradients,"cutter_start_mm":tool.a,"cutter_end_mm":tool.b,"centroid_mm":center});
        }
        Ok(())
    }
}
pub(super) fn recipe(core: &Core, measured: Option<f64>, p: &Reconstruct) -> Result<Value> {
    let mut solid = PlanarSolid::from_body(&core.base, "HybridCore".into())?;
    let stats = solid.inspect()?;
    let radii = edit::radii(core, &solid, p)?;
    let frame = Frame::new(p.axis.unwrap_or([0., 0., 1.]), p.x_direction)?;
    let factors = p.factors.unwrap_or([1.; 3]);
    ensure!(
        factors.iter().all(|v| (1e-5..=1e4).contains(v)),
        "Invalid hybrid scale factors"
    );
    let center = p.center_mm.unwrap_or_default();
    check::coord(center)?;
    let transform = Map {
        frame,
        scale: factors,
        center,
    };
    for pt in &mut solid.vertices_mm {
        *pt = transform.point(*pt);
    }
    let scaled = solid.inspect()?;
    let det = factors.iter().product::<f64>();
    ensure!(
        (stats.volume_mm3 * det - scaled.volume_mm3).abs() < 1e-5 + scaled.volume_mm3 * 1e-7,
        "Core scaling mismatch"
    );
    let mut w = Writer {
        transform,
        volume: stats.volume_mm3,
        moment: mul(stats.centroid_mm, stats.volume_mm3),
        points: solid.vertices_mm.clone(),
        ellipses: false,
        steps: vec![json!({"op":"planar_solid","input":solid})],
        features: vec![
            json!({"name":"HybridCore","step":1,"operation":"planar_solid","faces":scaled.faces,"inner_loops":scaled.inner_loops}),
        ],
        holes: vec![],
        flanks: vec![],
    };
    for (i, &patch) in core.patches.iter().enumerate() {
        w.patch(i, patch)?
    }
    for (i, &t) in core.tapers.iter().enumerate() {
        w.taper(i, t)?
    }
    let source = w.volume
        - core
            .drills
            .iter()
            .map(|d| PI * d.r * d.r * distance(d.a, d.b))
            .sum::<f64>();
    ensure!(
        (source - core.volume).abs() < 1e-5 + core.volume * 1e-7,
        "Curved boundary and reconstructed volume differ ({source} vs {})",
        core.volume
    );
    for (i, &d) in core.drills.iter().enumerate() {
        w.drill(i, d, radii[i], core.slopes.get(&i).copied())?
    }
    ensure!(w.volume * det > EPS, "Degenerate hybrid volume");
    let centroid = w.transform.point(mul(w.moment, 1. / w.volume));
    let [min, max] = range(w.points.into_iter());
    let job = json!({"steps":w.steps});
    Job::parse(serde_json::from_value(job.clone())?)?.check()?;
    Ok(
        json!({"method":"hybrid","body_count":1,"recipe":job,"features":w.features,
       "model":{"frame":frame,"core":stats,"flanks":w.flanks,"holes":w.holes,"countersinks":core.tapers.iter().enumerate().map(|(i,t)|json!({"feature":format!("HybridSink{:03}",i+1),"centers_mm":[t.a,t.b],"radii_mm":[t.r,t.end_r]})).collect::<Vec<_>>()},
       "source_area_mm2":core.area,"source_volume_mm3":core.volume,"measured_source_volume_mm3":measured,
       "edited_volume_mm3":w.volume,"volume_mm3":w.volume*det,"centroid_mm":centroid,"factors":factors,"center_mm":center,
       "elliptical_cuts":w.ellipses,"bounds_mm":{"min":min,"max":max},
       "scope":"One planar base feature followed by exact cylindrical segment joins/cuts and finite bores. No original timeline or thread data. Hole and flank geometry in model is in unscaled coordinates."}),
    )
}
