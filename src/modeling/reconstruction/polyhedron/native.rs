use super::*;

impl PlanarSolid {
    fn transient(&self, x: &Ctx<'_>) -> Result<Obj> {
        let tg = x.a.obj("TransientGeometry")?;
        let def =
            x.a.obj("TransientBRep")?
                .make("CreateSurfaceBodyDefinition", vec![])?;
        let shell = def
            .obj("LumpDefinitions")?
            .make("Add", vec![])?
            .obj("FaceShellDefinitions")?
            .make("Add", vec![])?;
        let faces = shell.obj("FaceDefinitions")?;
        let list = def.obj("VertexDefinitions")?;
        let mut vertices = vec![];
        let mut pts = vec![];
        for &p in &self.vertices_mm {
            let at = x.p3(p)?;
            vertices.push(list.make("Add", vec![at.as_arg()])?);
            pts.push(at);
        }
        let curves = def.obj("EdgeDefinitions")?;
        let mut used = BTreeMap::new();
        for wires in &self.faces {
            let n = unit(winding(&wires[0], &self.vertices_mm))?;
            let normal = tg.make("CreateVector", n.map(V::from).to_vec())?;
            let origin = &pts[wires[0][0] - 1];
            let plane = tg.make("CreatePlane", vec![origin.as_arg(), normal.as_arg()])?;
            let face = faces.make("Add", vec![plane.as_arg(), false.into()])?;
            let loops = face.obj("EdgeLoopDefinitions")?;
            for ring in wires {
                let uses = loops.make("Add", vec![])?.obj("EdgeUseDefinitions")?;
                for (a, b) in pairs(ring) {
                    let (i, j) = key(a, b);
                    let edge = match used.entry((i, j)) {
                        std::collections::btree_map::Entry::Occupied(o) => o.into_mut(),
                        std::collections::btree_map::Entry::Vacant(v) => {
                            let line = tg.make(
                                "CreateLineSegment",
                                vec![pts[i - 1].as_arg(), pts[j - 1].as_arg()],
                            )?;
                            v.insert(curves.make(
                                "Add",
                                vec![
                                    vertices[i - 1].as_arg(),
                                    vertices[j - 1].as_arg(),
                                    line.as_arg(),
                                ],
                            )?)
                        }
                    };
                    uses.call("Add", vec![edge.as_arg(), (a != i).into()])?;
                }
            }
        }
        let opts =
            x.a.obj("TransientObjects")?
                .make("CreateNameValueMap", vec![])?;
        for arg in ["DoStitch", "MergeFaces"] {
            opts.call("Add", vec![arg.into(), false.into()])?;
        }
        def.transient_body(&opts)
    }

    fn verify_counts(&self, body: &Obj, s: &Stats) -> Result<()> {
        ensure!(
            body.flag("IsSolid")? && body.obj("FaceShells")?.int("Count")? == 1,
            "Expected one closed planar shell"
        );
        for (key, count) in [
            ("Faces", s.faces),
            ("Edges", s.edges),
            ("Vertices", s.vertices),
        ] {
            ensure!(
                body.obj(key)?.int("Count")? == count as i32,
                "Unexpected {key} count"
            );
        }
        let volume = body.volume_cm3()? * 1000.;
        ensure!(
            (volume - s.volume_mm3).abs() < 0.001 + s.volume_mm3 * 1e-5,
            "Native volume mismatch"
        );
        Ok(())
    }
    pub(in crate::modeling) fn read_back(&self, feature: &Obj) -> Result<Value> {
        let s = self.inspect()?;
        let bodies = feature.obj("SurfaceBodies")?;
        ensure!(
            bodies.int("Count")? == 1,
            "Expected one solid per planar feature"
        );
        let b = bodies.item(1)?;
        self.verify_counts(&b, &s)?;
        let extents = inspect::bounds(&b.obj("PreciseRangeBox")?)?;
        for k in ["min", "max"] {
            let p: P3 = serde_json::from_value(extents[k].clone())?;
            let q: P3 = serde_json::from_value(s.bounds_mm[k].clone())?;
            ensure!(distance(p, q) < 0.001, "Unexpected planar bounds");
        }
        let rebuilt = Self::from_body(&Body::native(&b)?, self.name.clone())?;
        ensure!(
            self.same_shell(&rebuilt)?,
            "Planar face loops changed after native rebuild"
        );
        Ok(
            json!({"name":self.name,"volume_mm3":b.volume_cm3()?*1000.,"bounds_mm":extents,"loops_verified":true}),
        )
    }
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let s = self.inspect()?;
        let body = self.transient(x)?;
        self.verify_counts(&body, &s)?;
        let before = x.c.obj("SurfaceBodies")?.int("Count")?;
        let feature = x
            .features()?
            .obj("NonParametricBaseFeatures")?
            .make("Add", vec![body.as_arg()])?;
        let mut result = finish_feature(feature.clone(), &self.name)?;
        ensure!(
            x.c.obj("SurfaceBodies")?.int("Count")? == before + 1,
            "Expected a separate new body"
        );
        result["planar_solid"] = self.read_back(&feature)?;
        Ok(result)
    }
}
