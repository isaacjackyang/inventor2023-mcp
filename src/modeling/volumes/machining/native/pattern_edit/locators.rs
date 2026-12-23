//! Map station order to Inventor sketch order. Surviving points stay
//! in their original order. Additions are appended even when a user
//! inserts a station between two retained points along the path.
use super::*;
request!(LocatorPlan {
    /// Existing grounded sketch points in assembly XYZ, base first, in mm.
    points_mm:Vec<P3>,
    /// Use along_curve or sketch_points. First point stays fixed.
    layout: LayoutChange,
    /// One-based station indices, not the final sketch order.
    suppress:Vec<usize>
});
#[derive(Serialize)]
struct Mapping {
    station_to_layout: Vec<usize>,
    layout_to_station: Vec<usize>,
    previous_by_layout: Vec<usize>,
    removed: Vec<usize>,
    added: Vec<usize>,
}
pub(super) fn station_order(n: usize, m: usize, sources: Option<&[usize]>) -> Result<Vec<usize>> {
    Ok(Mapping::new(n, m, sources)?.station_to_layout)
}
impl Mapping {
    fn new(n: usize, m: usize, src: Option<&[usize]>) -> Result<Self> {
        ensure!(
            (2..=64).contains(&n) && (2..=64).contains(&m),
            "Use 2-64 dedicated points"
        );
        ensure!(
            n == m || src.is_some(),
            "Specify point_sources when resizing a locator sketch"
        );
        let mut ordered = (1..=m).collect::<Vec<_>>();
        let sources = src.unwrap_or(&ordered);
        ensure!(
            sources.len() == m && sources[0] == 1,
            "Provide one source per station and retain base 1 first"
        );
        let mut used = vec![false; n];
        for &i in sources {
            if i > 0 {
                ensure!(
                    i <= n && !used[i - 1],
                    "Invalid or duplicate locator source {i}"
                );
                used[i - 1] = true;
            }
        }
        let mut layout_to_station = ordered.clone();
        layout_to_station.sort_by_key(|&station| match sources[station - 1] {
            0 => n + 1,
            idx => idx,
        });
        let mut previous_by_layout = vec![];
        let mut added = vec![];
        for (i, &s) in layout_to_station.iter().enumerate() {
            let old = sources[s - 1];
            previous_by_layout.push(old);
            if old == 0 {
                added.push(i + 1)
            }
        }
        for (i, &s) in layout_to_station.iter().enumerate() {
            ordered[s - 1] = i + 1;
        }
        let removed = (1..=n).filter(|&i| !used[i - 1]).collect();
        Ok(Self {
            station_to_layout: ordered,
            layout_to_station,
            previous_by_layout,
            removed,
            added,
        })
    }
    fn changed(&self) -> bool {
        !self.removed.is_empty()
            || !self.added.is_empty()
            || self
                .station_to_layout
                .iter()
                .enumerate()
                .any(|(i, s)| *s != i + 1)
    }
    fn remap(&self, ids: &[usize]) -> Result<Vec<usize>> {
        mask(ids, self.station_to_layout.len())?;
        let mut out = ids
            .iter()
            .map(|&i| self.station_to_layout[i - 1])
            .collect::<Vec<_>>();
        out.sort_unstable();
        Ok(out)
    }
}
struct Plan {
    old: Vec<P3>,
    next: Vec<P3>,
    map: Mapping,
    path: Value,
}
impl Plan {
    fn build(old: Vec<P3>, spec: &LayoutChange) -> Result<Self> {
        ensure!((2..=64).contains(&old.len()), "Use 2-64 existing locators");
        for &v in &old {
            check::coord(v)?;
        }
        let base = old[0];
        let (stations, sources, path) = match spec {
            LayoutChange::AlongCurve {
                path,
                direction,
                x_direction,
                point_sources,
            } => {
                let sample = path.sample()?;
                let z = unit(*direction)?;
                let x = unit(*x_direction)?;
                ensure!(dot(z, x).abs() < 1e-9, "Path axes must be perpendicular");
                let y = unit(cross(z, x))?;
                let [u, v] = sample.points_mm[0];
                let stations = sample
                    .points_mm
                    .iter()
                    .map(|p| add(base, add(mul(x, p[0] - u), mul(y, p[1] - v))))
                    .collect::<Vec<_>>();
                (
                    stations,
                    point_sources,
                    json!({"sample":sample,"x":x,"y":y,"origin_mm":base}),
                )
            }
            LayoutChange::SketchPoints {
                points_mm,
                point_sources,
            } => {
                ensure!((2..=64).contains(&points_mm.len()), "Use 2-64 points");
                ensure!(
                    select::distance(points_mm[0], base) < 1e-7,
                    "Cannot move the base point"
                );
                (points_mm.clone(), point_sources, Value::Null)
            }
            _ => bail!("Expected along_curve or sketch_points"),
        };
        for (i, &p) in stations.iter().enumerate() {
            check::coord(p)?;
            ensure!(
                stations[..i].iter().all(|&q| select::distance(p, q) > EPS),
                "Duplicate stations"
            );
        }
        let map = Mapping::new(old.len(), stations.len(), sources.as_deref())?;
        let next = map
            .layout_to_station
            .iter()
            .map(|&i| stations[i - 1])
            .collect();
        Ok(Self {
            old,
            next,
            map,
            path,
        })
    }
    fn report(&self) -> Value {
        let retained=self.map.previous_by_layout.iter().enumerate().filter_map(|(i,&idx)|{
            if idx==0{return None}
            Some(json!({"previous":idx,"layout":i+1,"from_mm":self.old[idx-1],"to_mm":self.next[i]}))
        }).collect::<Vec<_>>();
        json!({"order":self.map,"retained":retained,"points_mm":self.next,
            "removed_mm":self.map.removed.iter().map(|&k|self.old[k-1]).collect::<Vec<_>>(),
            "added_mm":self.map.added.iter().map(|&k|self.next[k-1]).collect::<Vec<_>>()})
    }
}
pub fn assembly_locator_plan(p: LocatorPlan) -> Result<Value> {
    let plan = Plan::build(p.points_mm, &p.layout)?;
    Ok(
        json!({"locators":plan.report(),"suppress":plan.map.remap(&p.suppress)?,"route":plan.path,
        "can_apply":false,"scope":"Offline station mapping only. Use assembly_pattern_edit_plan for actual sketch plane, dependents, hole interference and identities."}),
    )
}
pub(super) struct Edits {
    sketch: Obj,
    remove: Vec<Obj>,
    create: Vec<Obj>,
    plan: Plan,
    pub(super) moves: Vec<MovePoint>,
}
pub(super) fn dedicated(sketch: &Obj, f: &Obj) -> Result<()> {
    ensure!(
        !sketch.flag("IsOwnedByFeature")? && sketch.flag("Consumed")?,
        "Expected a dedicated consumed sketch"
    );
    let deps = sketch.obj("Dependents")?;
    let count = deps.int("Count")?;
    ensure!(count > 0, "Missing locator sketch owner");
    for i in 1..=count {
        ensure!(
            deps.item(i)?.same(f)?,
            "Cannot change a locator sketch used by another feature"
        );
    }
    Ok(())
}
fn to_uv(x: &Ctx<'_>, sketch: &Obj, p: P3) -> Result<Obj> {
    let uv = sketch.make("ModelToSketchSpace", vec![x.p3(p)?.as_arg()])?;
    let check = xyz(&sketch.make("SketchToModelSpace", vec![uv.as_arg()])?)?;
    ensure!(
        select::distance(p, check) < EPS,
        "Station is outside the sketch plane"
    );
    Ok(uv)
}
impl Edits {
    pub(super) fn prepare(
        x: &Ctx<'_>,
        sketch: Obj,
        f: &Obj,
        old: Vec<P3>,
        spec: &LayoutChange,
    ) -> Result<Self> {
        let plan = Plan::build(old, spec)?;
        dedicated(&sketch, f)?;
        let pts = sketch.obj("SketchPoints")?;
        let mut remove = vec![];
        let mut create = vec![];
        let mut moves = vec![];
        for &i in plan.map.removed.iter().rev() {
            let point = pts.item(i as i32)?;
            let g = ground(&point)?;
            ensure!(
                point.obj("AttributeSets")?.int("Count")? == 0
                    && g.obj("AttributeSets")?.int("Count")? == 0,
                "Cannot delete a locator with custom attributes"
            );
            remove.push(point);
        }
        for (&i, &p) in plan.map.previous_by_layout.iter().zip(&plan.next) {
            if i == 0 {
                create.push(to_uv(x, &sketch, p)?);
            } else if select::distance(plan.old[i - 1], p) > 1e-7 {
                let point = pts.item(i as i32)?;
                ground(&point)?;
                moves.push(MovePoint {
                    point,
                    old: plan.old[i - 1],
                    new: p,
                    uv: to_uv(x, &sketch, p)?,
                });
            }
        }
        Ok(Self {
            sketch,
            remove,
            create,
            plan,
            moves,
        })
    }
    pub(super) fn stations(&self) -> &[usize] {
        &self.plan.map.layout_to_station
    }
    pub(super) fn poses(&self) -> Vec<Pose3> {
        self.plan
            .next
            .iter()
            .map(|&p| Pose3::translated(sub(p, self.plan.old[0])))
            .collect()
    }
    pub(super) fn route(&self) -> Value {
        self.plan.path.clone()
    }
    pub(super) fn suppression(
        &self,
        requested: Option<&[usize]>,
        old: &[usize],
    ) -> Result<Vec<usize>> {
        ensure!(
            !self.plan.map.changed() || requested.is_some(),
            "Specify suppress in station order when changing locator identities"
        );
        self.plan.map.remap(requested.unwrap_or(old))
    }
    pub(super) fn report(&self, ids: &Value) -> Result<Value> {
        let mut value = self.plan.report();
        let points = ids.as_array().context("Missing source keys")?;
        value["removed_keys"] = json!(
            self.plan
                .map
                .removed
                .iter()
                .map(|&i| &points[i - 1])
                .collect::<Vec<_>>()
        );
        Ok(value)
    }
    pub(super) fn changed(&self) -> bool {
        !self.moves.is_empty() || !self.create.is_empty() || !self.remove.is_empty()
    }
    pub(super) fn apply(&self) -> Result<Vec<String>> {
        for point in &self.remove {
            point.call("Delete", vec![])?;
        }
        let gc = self.sketch.obj("GeometricConstraints")?;
        for m in &self.moves {
            ground(&m.point)?.call("Delete", vec![])?;
            m.point.call("MoveTo", vec![m.uv.as_arg()])?;
            gc.call("AddGround", vec![m.point.as_arg()])?;
        }
        let points = self.sketch.obj("SketchPoints")?;
        let mut added = vec![];
        for uv in &self.create {
            let q = points.make("Add", vec![uv.as_arg(), true.into()])?;
            gc.call("AddGround", vec![q.as_arg()])?;
            added.push(q);
        }
        if self.changed() {
            self.sketch.call("Solve", vec![])?;
        }
        for m in &self.moves {
            ground(&m.point)?;
        }
        for p in &added {
            ground(p)?;
        }
        added.iter().map(key).collect()
    }
    pub(super) fn verify(&self, ids: &mut Value, added: &[String]) -> Result<()> {
        let points = ids["layout"]["points"]
            .as_array()
            .context("No locator keys")?;
        let mut result = vec![];
        let mut keys = added.iter();
        for &i in &self.plan.map.previous_by_layout {
            let k = if i > 0 {
                points[i - 1].clone()
            } else {
                let new = keys.next().context("Missing added key")?;
                ensure!(
                    points.iter().all(|q| q != new),
                    "An old reference key was reused"
                );
                json!(new)
            };
            ensure!(!result.contains(&k), "Duplicate locator identity");
            result.push(k);
        }
        ensure!(keys.next().is_none(), "Unexpected new locator");
        ids["layout"]["points"] = json!(result);
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn station_insertions_and_deleted_positions() -> Result<()> {
        let m = Mapping::new(6, 7, Some(&[1, 0, 2, 4, 0, 6, 5]))?;
        assert_eq!(m.removed, [3]);
        assert_eq!(m.added, [6, 7]);
        assert_eq!(m.previous_by_layout, [1, 2, 4, 5, 6, 0, 0]);
        assert_eq!(m.layout_to_station, [1, 3, 4, 7, 6, 2, 5]);
        assert_eq!(m.station_to_layout, [1, 6, 2, 3, 7, 5, 4]);
        assert_eq!(m.remap(&[2, 6])?, [5, 6]);
        assert!(m.remap(&[1]).is_err());
        Ok(())
    }
    #[test]
    fn require_explicit_unique_sources() {
        for a in [&[0, 2, 3][..], &[1, 1, 3], &[1, 4, 0], &[1, 3, 3], &[1, 2]] {
            assert!(Mapping::new(3, 3, Some(a)).is_err());
        }
        assert!(Mapping::new(3, 2, None).is_err());
        assert!(Mapping::new(3, 3, None).is_ok());
        assert!(Mapping::new(3, 65, None).is_err());
    }
}
