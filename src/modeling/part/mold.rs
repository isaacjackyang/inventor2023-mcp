use super::*;
request!(CoreCavity{
    name:String,part_body:i32,workpiece_body:i32,
    /// One or more open part or work-surface bodies.
    runoff:Vec<BodyRef>,hole_patches:Option<Vec<BodyRef>>,
    /// Additional distinct solids.
    inserts:Option<Vec<i32>>,pull:P3,
    /// Gap repair tolerance in mm. Omit for Inventor's default.
    tolerance_mm:Option<f64>
});

impl CoreCavity {
    pub(in crate::modeling) fn validate(&self, s: &mut Symbols) -> Result<()> {
        let mut solids = vec![self.part_body, self.workpiece_body];
        if let Some(ids) = &self.inserts {
            solids.extend(ids);
        }
        indices(&solids)?;
        check::vector(self.pull)?;
        if let Some(t) = self.tolerance_mm {
            mold_tolerance(t)?;
        }
        let mut used: HashSet<_> = solids.iter().map(|&i| (None, i)).collect();
        ensure!(
            !self.runoff.is_empty(),
            "At least one runoff surface is required"
        );
        for b in self.runoff.iter().chain(self.hole_patches.iter().flatten()) {
            b.validate()?;
            ensure!(used.insert((b.work_surface, b.body)), "Repeated mold body");
            ensure!(used.len() <= 512, "Up to 512 mold inputs");
        }
        s.budget += used.len();
        s.add("feature", &self.name)
    }
    pub(in crate::modeling) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let part = checked_body(x, self.part_body, true)?;
        let block = checked_body(x, self.workpiece_body, true)?;
        let mut used = Vec::<Obj>::new();
        let mut surfaces = |refs: &[BodyRef]| -> Result<Obj> {
            let list = x.collection()?;
            for r in refs {
                let b = r.get(x.c)?;
                ensure!(
                    !b.flag("IsSolid")?,
                    "Runoff and hole patches require open surface bodies"
                );
                for other in &used {
                    ensure!(!b.same(other)?, "Repeated mold surface");
                }
                list.call("Add", vec![b.as_arg()])?;
                used.push(b);
            }
            Ok(list)
        };
        let runoff = surfaces(&self.runoff)?;
        let pull = select::unit(self.pull)?;
        let all = x.features()?.obj("CoreCavityFeatures")?;
        let def = all.make(
            "CreateDefinition",
            vec![
                part.as_arg(),
                block.as_arg(),
                runoff.as_arg(),
                x.unit(pull)?.as_arg(),
            ],
        )?;
        if let Some(patches) = &self.hole_patches {
            def.set_ref("HolePatches", &surfaces(patches)?)?;
        }
        if let Some(ids) = &self.inserts {
            let items = x.collection()?;
            for &id in ids {
                items.call("Add", vec![checked_body(x, id, true)?.as_arg()])?;
            }
            def.set_ref("Inserts", &items)?;
        }
        if let Some(mm) = self.tolerance_mm {
            def.set("Tolerance", mm / 10.)?;
        }
        let tolerance = def.number("Tolerance")? * 10.;
        ensure!(
            def.obj("RunoffSurfaces")?.int("Count")? as usize == self.runoff.len()
                && def.obj("PartBody")?.same(&part)?
                && def.obj("WorkpieceBody")?.same(&block)?,
            "Mold input selection changed"
        );
        let f = all.make("Add", vec![def.as_arg()])?;
        let (core, cavity) = outputs(&f)?;
        finish(
            f,
            &self.name,
            json!({"core":core,"cavity":cavity,"pull":pull,"tolerance_mm":tolerance}),
        )
    }
}

// Replace selected inputs of an existing native core/cavity definition.
// Omitted fields retain the original values. Empty inserts or patches clear them.
request!(MoldRevision{
    part_body: Option<i32>, workpiece_body: Option<i32>,
    runoff: Option<Vec<BodyRef>>, hole_patches: Option<Vec<BodyRef>>,
    inserts: Option<Vec<i32>>, pull: Option<P3>, tolerance_mm: Option<f64>
});

impl MoldRevision {
    pub(in crate::modeling) fn validate(&self, s: &mut Symbols) -> Result<()> {
        ensure!(
            self.part_body.is_some()
                || self.workpiece_body.is_some()
                || self.runoff.is_some()
                || self.hole_patches.is_some()
                || self.inserts.is_some()
                || self.pull.is_some()
                || self.tolerance_mm.is_some(),
            "No mold edit"
        );
        if let Some(p) = self.pull {
            check::vector(p)?;
        }
        if let Some(t) = self.tolerance_mm {
            mold_tolerance(t)?;
        }
        let mut used = HashSet::new();
        for &i in self
            .part_body
            .iter()
            .chain(&self.workpiece_body)
            .chain(self.inserts.iter().flatten())
        {
            index(i)?;
            ensure!(used.insert((None, i)), "Repeated mold body");
        }
        if let Some(r) = &self.runoff {
            ensure!(!r.is_empty(), "At least one runoff surface is required");
        }
        for b in self
            .runoff
            .iter()
            .flatten()
            .chain(self.hole_patches.iter().flatten())
        {
            b.validate()?;
            ensure!(used.insert((b.work_surface, b.body)), "Repeated mold body");
        }
        ensure!(used.len() <= 512, "Up to 512 mold inputs");
        s.budget += used.len();
        Ok(())
    }

    pub(in crate::modeling) fn revise(&self, x: &Ctx<'_>, f: &Obj) -> Result<Value> {
        let old = f.obj("Definition")?;
        let def = old.make("Copy", vec![])?;
        let mut expected = Vec::new();
        for (key, id) in [
            ("PartBody", self.part_body),
            ("WorkpieceBody", self.workpiece_body),
        ] {
            let body = if let Some(i) = id {
                let b = checked_body(x, i, true)?;
                def.set_ref(key, &b)?;
                b
            } else {
                old.obj(key)?
            };
            expected.push((key, vec![body]));
        }
        for (key, patch) in [
            ("RunoffSurfaces", &self.runoff),
            ("HolePatches", &self.hole_patches),
        ] {
            let bodies = if let Some(refs) = patch {
                let bodies = refs
                    .iter()
                    .map(|r| r.get(x.c))
                    .collect::<Result<Vec<_>>>()?;
                for b in &bodies {
                    ensure!(!b.flag("IsSolid")?, "Expected an open surface for {key}");
                }
                assign_bodies(x, &def, key, &bodies)?;
                bodies
            } else {
                mold_input_bodies(&old, key)?
            };
            expected.push((key, bodies));
        }
        let inserts = if let Some(ids) = &self.inserts {
            let bodies = ids
                .iter()
                .map(|&i| checked_body(x, i, true))
                .collect::<Result<Vec<_>>>()?;
            assign_bodies(x, &def, "Inserts", &bodies)?;
            bodies
        } else {
            mold_input_bodies(&old, "Inserts")?
        };
        expected.push(("Inserts", inserts));
        let mut used = Vec::new();
        for b in expected.iter().flat_map(|(_, list)| list) {
            ensure!(used.len() < 512, "Up to 512 mold inputs");
            let id = b.identity()?;
            ensure!(!used.contains(&id), "Repeated native mold input");
            used.push(id);
        }
        let pull = if let Some(p) = self.pull {
            let u = select::unit(p)?;
            def.set_ref("PullDirection", &x.unit(u)?)?;
            u
        } else {
            read_pull(&old)?
        };
        let tolerance = if let Some(t) = self.tolerance_mm {
            def.set("Tolerance", t / 10.)?;
            t
        } else {
            old.number("Tolerance")? * 10.
        };
        f.set_ref("Definition", &def)?;
        verify_redefinition(x, f)?;
        let updated = f.obj("Definition")?;
        ensure!(
            select::distance(read_pull(&updated)?, pull) < 1e-8
                && (updated.number("Tolerance")? * 10. - tolerance).abs() < 1e-8,
            "Mold direction or tolerance changed"
        );
        let mut inputs = json!({});
        for (key, bodies) in expected {
            let actual = if matches!(key, "PartBody" | "WorkpieceBody") {
                vec![updated.obj(key)?]
            } else {
                mold_input_bodies(&updated, key)?
            };
            ensure!(bodies.len() == actual.len(), "Unexpected {key} count");
            for (b, a) in bodies.iter().zip(&actual) {
                ensure!(b.same(a)?, "Unexpected {key} selection");
            }
            inputs[key] = json!(actual.len());
        }
        let (core, cavity) = outputs(f)?;
        Ok(
            json!({"core":core,"cavity":cavity,"pull":pull,"tolerance_mm":tolerance,"input_counts":inputs}),
        )
    }
}

fn read_pull(def: &Obj) -> Result<P3> {
    let v = def.obj("PullDirection")?;
    select::unit([v.number("X")?, v.number("Y")?, v.number("Z")?])
}

pub(in crate::modeling) fn mold_input_bodies(def: &Obj, key: &str) -> Result<Vec<Obj>> {
    let Some(list) = def.optional(key)? else {
        return Ok(Vec::new());
    };
    let n = list.int("Count")?;
    ensure!((0..=512).contains(&n), "Unsupported {key} count");
    let mut result = Vec::new();
    for i in 1..=n {
        let item = list.item(i)?;
        // Inventor accepts SurfaceBody inputs but normalizes a runoff or
        // patch body to its owning WorkSurface on readback. Resolve every
        // body, so a multi-body surface cannot silently widen the selection.
        match item.int("Type")? {
            67118896 => result.push(item),
            83945216 if matches!(key, "RunoffSurfaces" | "HolePatches") => {
                let bodies = item.obj("SurfaceBodies")?;
                let count = bodies.int("Count")?;
                ensure!(
                    (1..=512).contains(&count) && result.len() + count as usize <= 512,
                    "Unsupported mold work surface"
                );
                for j in 1..=count {
                    result.push(bodies.item(j)?);
                }
            }
            kind => bail!("Unsupported native {key} input type {kind}"),
        }
        ensure!(result.len() <= 512, "Too many {key} bodies");
    }
    Ok(result)
}

fn assign_bodies(x: &Ctx<'_>, def: &Obj, key: &str, bodies: &[Obj]) -> Result<()> {
    let list = x.collection()?;
    for b in bodies {
        list.call("Add", vec![b.as_arg()])?;
    }
    def.set_ref(key, &list)
}

fn mold_tolerance(t: f64) -> Result<()> {
    ensure!(
        t.is_finite() && t / 10. > 0. && t <= 100000.,
        "Invalid mold tolerance"
    );
    Ok(())
}

fn outputs(f: &Obj) -> Result<(String, String)> {
    let core = f.obj("Core")?;
    let cavity = f.obj("Cavity")?;
    ensure!(
        !core.same(&cavity)? && core.flag("IsSolid")? && cavity.flag("IsSolid")?,
        "Expected separate core and cavity solids"
    );
    Ok((core.text("Name")?, cavity.text("Name")?))
}
