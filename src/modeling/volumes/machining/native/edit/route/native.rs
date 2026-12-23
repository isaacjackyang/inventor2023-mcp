//! Keep native paths, curve keys and incidences. A point is admissible
//! only if every attached entity and constraint belongs to this path.
use super::*;
mod driven;

struct Vertex {
    point: Obj,
    owners: Vec<Obj>,
    position: P3,
    center: bool,
    pin: bool,
    ground: Option<Obj>,
    target: Obj,
}
impl Vertex {
    fn new(x: &Ctx<'_>, point: Obj, entity: &Obj, position: P3, center: bool) -> Result<Self> {
        let sketch = point.obj("Parent")?;
        let target = sketch.make("ModelToSketchSpace", vec![x.p3(position)?.as_arg()])?;
        let model = xyz(&sketch.make("SketchToModelSpace", vec![target.as_arg()])?)?;
        ensure!(
            distance(model, position) < EPS,
            "Resize would leave the sketch plane"
        );
        Ok(Self {
            point,
            owners: vec![entity.clone()],
            position,
            center,
            pin: center,
            ground: None,
            target,
        })
    }
    fn owns(&self, entity: &Obj) -> Result<bool> {
        for e in &self.owners {
            if e.same(entity)? {
                return Ok(true);
            }
        }
        Ok(false)
    }
    fn check(&mut self, dimension: Option<&Obj>) -> Result<Value> {
        self.check_distances(dimension.into_iter().collect())
    }
    fn check_distances(&mut self, mut distances: Vec<&Obj>) -> Result<Value> {
        ensure!(
            !self.point.flag("Reference")?,
            "Projected point cannot be moved"
        );
        let attached = self.point.obj("AttachedEntities")?;
        for i in 1..=attached.int("Count")? {
            ensure!(self.owns(&attached.item(i)?)?, "Shared path point");
        }
        let cs = self.point.obj("Constraints")?;
        let mut pairs = 0;
        for i in 1..=cs.int("Count")? {
            let item = cs.item(i)?;
            let kind = item.int("Type")?;
            if kind == 83905792 {
                let mut matched = None;
                for (i, dim) in distances.iter().enumerate() {
                    if item.same(dim)? {
                        matched = Some(i);
                        break;
                    }
                }
                distances.swap_remove(matched.context("Unexpected distance on sweep point")?);
                continue;
            }
            if kind == 83901952 && self.ground.is_none() && item.obj("Entity")?.same(&self.point)? {
                self.ground = Some(item);
                continue;
            }
            ensure!(
                kind == if self.center { 83900672 } else { 83900160 },
                "Dimensioned or constrained vertex. Edit its existing driving parameter"
            );
            let a = item.obj("EntityOne")?;
            let b = item.obj("EntityTwo")?;
            ensure!(
                (a.same(&self.point)? && self.owns(&b)?)
                    || (b.same(&self.point)? && self.owns(&a)?),
                "Constraint is shared outside the path"
            );
            pairs += 1;
        }
        ensure!(
            distances.is_empty(),
            "Distance must constrain both path endpoints"
        );
        ensure!(pairs == self.owners.len(), "Missing native point incidence");
        Ok(
            json!({"key":live::key(&self.point)?,"grounded":self.ground.is_some(),"center":self.center,"incidences":pairs}),
        )
    }
    fn reached(&self) -> Result<bool> {
        Ok(distance(xyz(&self.point.obj("Geometry3d")?)?, self.position) < EPS)
    }
    fn hold(&self) -> Result<Obj> {
        self.point
            .obj("Parent")?
            .obj("GeometricConstraints")?
            .make("AddGround", vec![self.point.as_arg()])
    }
}

fn check_sketch(s: &Obj, section: &Obj, f: &Obj, name: &str) -> Result<()> {
    ensure!(
        !s.same(section)? && !s.flag("DeferUpdates")?,
        "Path must be separate from the section and fully solved"
    );
    // A rebuilt sweep can leave an unnamed stale Dependent. Only
    // the live sweep is allowed to consume the route sketch.
    let deps = s.obj("Dependents")?;
    let mut internal = false;
    for j in 1..=deps.int("Count")? {
        let dep = deps.item(j)?;
        if dep.same(f)? {
            continue;
        }
        ensure!(
            !internal && dep.int("Type")? == f.int("Type")? && dep.text("Name")?.is_empty(),
            "Sketch {name} has another dependent"
        );
        internal = true;
    }
    Ok(())
}

struct Chain {
    vertices: Vec<Vertex>,
    sketches: BTreeMap<String, Obj>,
    guard: Value,
}
impl Chain {
    fn inspect(x: &Ctx<'_>, f: &Obj, path: &Obj, legs: &[Leg]) -> Result<Self> {
        ensure!(
            path.int("Count")? as usize == legs.len(),
            "Changed segment count"
        );
        let mut vertices: Vec<Vertex> = vec![];
        let mut sketches = BTreeMap::new();
        let mut curves = vec![];
        let section = f.obj("Profile")?.obj("Parent")?;
        for (i, leg) in legs.iter().enumerate() {
            let node = path.item(i as i32 + 1)?;
            let e = node.obj("SketchEntity")?;
            let s = e.obj("Parent")?;
            let name = leg.source.planar()?;
            ensure!(
                s.text("Name")? == name && !e.flag("Reference")? && !e.flag("Construction")?,
                "Select an ordinary IAM path entity"
            );
            if !sketches.contains_key(name) {
                check_sketch(&s, &section, f, name)?;
                sketches.insert(name.to_owned(), s);
            }
            let is_arc = leg.source.assembly_arc();
            let constraints = e.obj("Constraints")?;
            for j in 1..=constraints.int("Count")? {
                let k = constraints.item(j)?.int("Type")?;
                ensure!(
                    k == 83900160 || is_arc && k == 83900672,
                    "Constrained line or arc"
                );
            }
            let reverse = node.flag("OpposedToSketchEntity")?;
            let mut a = e.obj("StartSketchPoint")?;
            let mut b = e.obj("EndSketchPoint")?;
            if reverse {
                std::mem::swap(&mut a, &mut b);
            }
            if let Some(last) = vertices.last_mut()
                && last.point.same(&a)?
            {
                ensure!(
                    distance(last.position, leg.from_mm) < EPS,
                    "Conflicting joint positions"
                );
                last.owners.push(e.clone());
                last.pin = is_arc;
            } else {
                let mut start = Vertex::new(x, a, &e, leg.from_mm, false)?;
                start.pin = is_arc;
                vertices.push(start);
            }
            if is_arc {
                let arc = Arc::read(leg)?;
                vertices.push(Vertex::new(
                    x,
                    e.obj("CenterSketchPoint")?,
                    &e,
                    arc.center,
                    true,
                )?);
            }
            vertices.push(Vertex::new(x, b, &e, leg.to_mm, false)?);
            curves.push(json!({"key":live::key(&e)?,"reversed":reverse}));
        }
        let mut keys = BTreeSet::new();
        let mut points = Vec::new();
        for v in &mut vertices {
            let point = v.check(None)?;
            ensure!(
                keys.insert(point["key"].as_str().context("No point key")?.to_string()),
                "Repeated vertex or center"
            );
            points.push(point);
        }
        let guard = json!({"curves":curves,"points":points});
        Ok(Self {
            vertices,
            sketches,
            guard,
        })
    }
    fn write(&self) -> Result<()> {
        let mut release = vec![];
        let mut restore = vec![false; self.vertices.len()];
        for (i, v) in self.vertices.iter().enumerate() {
            if let Some(g) = &v.ground
                && !v.reached()?
            {
                g.call("Delete", vec![])?;
                restore[i] = true;
            }
        }
        // Fix each arc's start before setting its radius via the center.
        // Otherwise an unconstrained solver will translate earlier points.
        for (i, v) in self.vertices.iter().enumerate() {
            if !v.reached()? {
                v.point.call("MoveTo", vec![v.target.as_arg()])?;
                if v.center && !v.reached()? {
                    // Inventor can return success without moving the center
                    // when changing radius along its current radial line.
                    // Move the free end first, then fit the center again.
                    let end = self.vertices.get(i + 1).context("Arc has no end")?;
                    ensure!(
                        !end.center && (end.ground.is_none() || restore[i + 1]),
                        "Arc center did not move and the end is fixed"
                    );
                    end.point.call("MoveTo", vec![end.target.as_arg()])?;
                    v.point.call("MoveTo", vec![v.target.as_arg()])?;
                    ensure!(
                        v.reached()?,
                        "Cannot place arc center at the requested radius"
                    );
                }
            }
            if restore[i] {
                v.hold()?;
            } else if v.pin && v.ground.is_none() {
                release.push(v.hold()?);
            }
        }
        for pin in release.into_iter().rev() {
            pin.call("Delete", vec![])?;
        }
        for sketch in self.sketches.values() {
            sketch.call("Solve", vec![])?;
        }
        for (i, v) in self.vertices.iter().enumerate() {
            ensure!(v.reached()?, "Native solver moved route point {}", i + 1);
        }
        Ok(())
    }
}

pub(in crate::modeling::volumes::machining::native::edit) fn apply(
    x: &Ctx<'_>,
    f: &Obj,
    change: &Change,
    next: &State,
    approved: Option<&Value>,
) -> Result<Value> {
    if matches!(change, Change::SweepSpline { .. }) {
        return spline::apply(x, f, change, next, approved);
    }
    let (Change::SweepRoute { path: p, guide: g }, Definition::Sweep { path, guide }) =
        (change, &next.definition)
    else {
        bail!("Expected sweep route edit")
    };
    let def = f.obj("Definition")?;
    let mut guard = rebuild::route_history(x.c, f)?;
    let mut jobs = vec![];
    if p.is_some() {
        let native = def.obj("Path")?;
        if g.is_none()
            && guide.is_none()
            && let [leg] = path.as_slice()
            && leg.source.assembly_line()
            && driven::apply(x, f, &native, leg, &mut guard, approved)?
        {
            return Ok(guard);
        }
        if guide.is_none()
            && g.is_none()
            && path.len() >= 2
            && path
                .iter()
                .all(|l| l.source.assembly_line() || l.source.assembly_arc())
            && let Some(edits) = p
            && driven::chain::apply(x, f, &native, (path, edits), &mut guard, approved)?
        {
            return Ok(guard);
        }
        jobs.push(("path", Chain::inspect(x, f, &native, path)?));
    }
    if g.is_some() {
        jobs.push((
            "guide",
            Chain::inspect(
                x,
                f,
                &def.obj("GuideRail")?,
                guide.as_ref().context("Missing guide")?,
            )?,
        ));
    }
    for (key, job) in &mut jobs {
        guard[*key] = job.guard.take();
    }
    if live::authorize_route(approved, &guard)? {
        for (key, job) in jobs {
            job.write().with_context(|| format!("Resize {key}"))?;
        }
    }
    Ok(guard)
}
