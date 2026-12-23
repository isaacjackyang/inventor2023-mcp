//! Nested IAM hole patterns. A parent pattern contributes only its generated
//! copies. The seed is repeated only when the outer pattern also consumes it.
//! Resolve all native references anew on each review, including on the trial IAM.
use super::*;

struct Layer {
    feature: Obj,
    parents: Obj,
    placement: Placement,
    mask: Vec<usize>,
    indices: Vec<i32>,
    ids: Value,
    paths: BTreeSet<OccPath>,
    faces: Vec<usize>,
}

impl Layer {
    fn read(x: &Ctx<'_>, name: &str, family: Family) -> Result<Self> {
        check::label(name)?;
        let col = match family {
            Family::Rectangular => "RectangularPatternFeatures",
            Family::Circular => "CircularPatternFeatures",
            Family::Sketch => "SketchDrivenPatternFeatures",
        };
        let feature = x.c.obj("Features")?.obj(col)?.item(name)?;
        let props = if family == Family::Sketch {
            feature.obj("Definition")?
        } else {
            feature.clone()
        };
        ensure!(
            props.int("ComputeType")? == ADJUST,
            "Use Adjust compute on {name}"
        );
        let parts = participants(&feature)?;
        let paths = parts.keys().cloned().collect::<BTreeSet<_>>();
        ensure!(!paths.is_empty(), "No participants on {name}");
        verify_participation(&feature, &paths, name)?;
        let mut placement = positions(x, &feature, family, None)?;
        ensure!(
            placement.guide.is_none(),
            "Detach the sketch guide before nesting {name}"
        );
        let NativeElements {
            indices,
            masked,
            measured,
        } = match_elements(&feature, &placement.old)?;
        placement.old = measured;
        mask(&masked, indices.len())?;
        let elements = feature.obj("PatternElements")?;
        let mut keys = Vec::new();
        let mut faces = Vec::new();
        for &id in &indices {
            let element = elements.item(id)?;
            let k = key(&element)?;
            ensure!(!keys.contains(&k), "Repeated native element key on {name}");
            keys.push(k);
            faces.push(element.obj("Faces")?.int("Count")? as usize);
        }
        let mut drivers = json!({});
        for d in &placement.drivers {
            drivers[d.name] =
                json!({"key":key(&d.param)?,"expression":d.expression,"value":d.current});
        }
        let ids = json!({"name":name,"feature":key(&feature)?,"layout":placement.keys,"elements":keys,
            "drivers":drivers,"participants":parts.values().map(key).collect::<Result<Vec<_>>>()?});
        Ok(Self {
            feature,
            parents: props.obj("ParentFeatures")?,
            placement,
            mask: masked,
            indices,
            ids,
            paths,
            faces,
        })
    }
    fn check_faces(&self, copies: usize) -> Result<()> {
        for (i, &faces) in self.faces.iter().enumerate().skip(1) {
            ensure!(
                if self.mask.contains(&(i + 1)) {
                    faces == 0
                } else {
                    faces >= copies
                },
                "Missing or unexpected nested hole faces at {} element {}",
                self.ids["name"],
                i + 1
            );
        }
        Ok(())
    }
    fn suppress(&self, x: &Ctx<'_>, feature: &Obj, desired: &[usize]) -> Result<()> {
        let mapping = match_elements(feature, &self.placement.old)?;
        if mapping.masked == desired {
            return Ok(());
        }
        let elements = feature.obj("PatternElements")?;
        for state in [false, true] {
            for (j, id) in mapping.indices.iter().enumerate().skip(1) {
                if desired.contains(&(j + 1)) == state && mapping.masked.contains(&(j + 1)) != state
                {
                    elements.item(*id)?.set("Suppressed", state)?;
                }
            }
        }
        regenerate(x)
    }
}

struct Parent {
    layer: Layer,
    hole: Obj,
    spec: Seed,
    ids: Value,
    name: String,
}
impl Parent {
    fn read(x: &Ctx<'_>, family: Family, name: &str, outer: &Layer) -> Result<Self> {
        let layer = Layer::read(x, name, family)?;
        ensure!(
            !layer.feature.same(&outer.feature)?
                && layer.paths == outer.paths
                && layer.parents.int("Count")? == 1,
            "Select a direct single-hole parent pattern on the same participants"
        );
        let parent = layer.parents.item(1)?;
        ensure!(
            parent.int("Type")? == 83912192,
            "Expected a single native hole under {name}"
        );
        let holes = x.c.obj("Features")?.obj("HoleFeatures")?;
        let mut found = None;
        for i in 1..=holes.int("Count")? {
            let candidate = holes.item(i)?;
            if same_parent(&parent, &candidate)? {
                ensure!(found.is_none(), "Ambiguous hole under {name}");
                found = Some(candidate);
            }
        }
        let hole = found.context("No matching native hole under the inner pattern")?;
        let name = hole.text("Name")?;
        ensure!(
            hole.int("ExtentType")? == 20743 && hole.int("HoleType")? == 21505,
            "Nested editing requires a plain through hole"
        );
        verify_participation(&hole, &layer.paths, &name)?;
        let spec = Seed::read(x, &hole, &layer.feature, None)?;
        let mut ids = json!({"name":name,"feature":key(&hole)?,"sketch":key(&hole.obj("Sketch")?)?,
            "diameter":key(&spec.bore.param)?,"expression":spec.bore.expression,
            "extent_direction":hole.obj("Extent")?.int("Direction")?});
        spec.identities(&mut ids)?;
        layer.check_faces(1)?;
        Ok(Self {
            layer,
            hole,
            spec,
            ids,
            name,
        })
    }

    fn recipe(&self, outer: &Layer) -> Result<Vec<bool>> {
        let n = outer.parents.int("Count")?;
        ensure!(
            (1..=2).contains(&n),
            "Expected a parent pattern with or without its hole"
        );
        let mut order = Vec::new();
        for i in 1..=n {
            let p = outer.parents.item(i)?;
            let inner = p.same(&self.layer.feature)?;
            ensure!(
                inner || same_parent(&p, &self.hole)?,
                "Unexpected outer parent"
            );
            ensure!(!order.contains(&inner), "Duplicate outer parent");
            order.push(inner);
        }
        ensure!(order.contains(&true), "Expected the named inner pattern");
        Ok(order)
    }
}

struct Grid {
    cells: Vec<[usize; 2]>,
    poses: Vec<Pose3>,
    suppressed: Vec<usize>,
}
fn compose(outer: &Pose3, inner: &Pose3) -> Pose3 {
    Pose3 {
        shift: outer.point(inner.shift),
        rotation: outer
            .rotation
            .map(|r| std::array::from_fn(|j| (0..3).map(|k| r[k] * inner.rotation[k][j]).sum())),
    }
}
fn expand(
    outer: &[Pose3],
    inner: &[Pose3],
    rows: &[usize],
    columns: &[usize],
    paired: bool,
) -> Result<Grid> {
    ensure!(
        outer.len().saturating_mul(inner.len()) <= 512,
        "At most 512 nested stations including suppressed copies"
    );
    let a = mask(rows, outer.len())?;
    let b = mask(columns, inner.len())?;
    let mut result = Grid {
        cells: vec![],
        poses: vec![],
        suppressed: vec![],
    };
    for (i, o) in outer.iter().enumerate() {
        for (j, p) in inner.iter().enumerate() {
            if i > 0 && j == 0 && !paired {
                continue;
            }
            result.cells.push([i + 1, j + 1]);
            result.poses.push(compose(o, p));
            if a[i] || b[j] {
                result.suppressed.push(result.cells.len())
            }
        }
    }
    Ok(result)
}
struct Prediction<'a> {
    outer: &'a Layer,
    parent: &'a Parent,
    paired: bool,
    scene: &'a clearance::Scene,
    web: f64,
}
impl Prediction<'_> {
    fn state(&self, rows: &[usize], columns: &[usize], enforce: bool) -> Result<Value> {
        let inner = &self.parent.layer;
        let grid = expand(
            &self.outer.placement.old,
            &inner.placement.old,
            rows,
            columns,
            self.paired,
        )?;
        let spec = &self.parent.spec;
        let profile = spec.profile(false)?;
        let points = grid
            .poses
            .iter()
            .map(|t| t.point(spec.center))
            .collect::<Vec<_>>();
        let scene = self.scene.excluding(self.parent.layer_name()?)?;
        let normal = scene.seed_normal(&self.parent.name)?;
        for (&p, pose) in points.iter().zip(&grid.poses) {
            check::coord(p)?;
            ensure!(
                select::distance(pose.rotate(normal), normal) < 1e-8
                    && dot(sub(p, spec.center), normal).abs() < EPS,
                "Nested copies must be coplanar and parallel to the parent hole"
            );
        }
        let clearance = scene.check(
            clearance::Layout {
                seed: &self.parent.name,
                profile,
                points: &points,
                poses: &grid.poses,
                stations: None,
                suppressed: &grid.suppressed,
                participants: inner.paths.iter().cloned().collect(),
            },
            Some(self.web),
            enforce,
        )?;
        Ok(json!({"suppress":rows,"inner_suppress":columns,
            "native_indices":self.outer.indices,"inner_native_indices":inner.indices,
            "hole":self.parent.name,"seed_profile":profile,"includes_seed":self.paired,
            "cells":grid.cells,"centers_mm":points,"suppressed_stations":grid.suppressed,
            "active_count":grid.cells.len()-grid.suppressed.len(),"hole_clearance":clearance}))
    }
}
impl Parent {
    fn layer_name(&self) -> Result<&str> {
        self.layer.ids["name"]
            .as_str()
            .context("Missing inner name")
    }
}

struct Rebuild {
    builder: rebind::Builder,
    parent: Parent,
}
struct Plan {
    before: Snapshot,
    scene: clearance::Scene,
    outer: Layer,
    parent: Parent,
    order: Vec<bool>,
    replacement: Option<Rebuild>,
    next: Target,
    rows: Vec<usize>,
    columns: Vec<usize>,
    report: Value,
    web: f64,
}
fn change_masks(
    change: Option<&Change>,
    outer: &[usize],
    inner: &[usize],
) -> Result<(Vec<usize>, Vec<usize>)> {
    let mut rows = outer.to_vec();
    let mut columns = inner.to_vec();
    if let Some(c) = change {
        ensure!(
            c.seed_diameter_mm.is_none() && c.layout.is_none(),
            "Nested editing preserves all hole and layout dimensions"
        );
        ensure!(
            c.rebind.is_none() || c.inner_suppress.is_none(),
            "Do not change the replacement parent during a rebind"
        );
        if let Some(values) = &c.suppress {
            rows.clone_from(values);
            rows.sort_unstable()
        }
        if let Some(values) = &c.inner_suppress {
            columns.clone_from(values);
            columns.sort_unstable()
        }
        ensure!(
            c.rebind.is_some() || rows != outer || columns != inner,
            "No change"
        );
    }
    Ok((rows, columns))
}

fn read(
    x: &Ctx<'_>,
    id: &str,
    t: &Target,
    kind: Family,
    change: Option<&Change>,
    web: f64,
) -> Result<Plan> {
    clearance::validate_web(web)?;
    ensure!(
        !x.d.flag("RequiresUpdate")? && x.c.obj("ModelStates")?.int("Count")? == 1,
        "Use an updated, single-model-state IAM"
    );
    let version = x.c.text("ModelGeometryVersion")?;
    let outer = Layer::read(x, &t.pattern, t.kind)?;
    let parent = Parent::read(x, kind, &t.seed, &outer)?;
    let order = parent.recipe(&outer)?;
    let paired = order.len() == 2;
    outer
        .check_faces(parent.layer.indices.len() - parent.layer.mask.len() - usize::from(!paired))?;
    let history = feature_history(x.c, &outer.feature)?;
    let scene = clearance::Scene::read(x, Some((&outer.feature, &outer.paths)))?;
    let current = Prediction {
        outer: &outer,
        parent: &parent,
        paired,
        scene: &scene,
        web,
    }
    .state(&outer.mask, &parent.layer.mask, false)?;
    let mut next = t.clone();
    let replacement = if let Some(r) = change.and_then(|c| c.rebind.as_ref()) {
        ensure!(
            outer.ids["feature"] == r.replace_feature_key,
            "replace_feature_key does not match the outer pattern"
        );
        check::label(&r.seed)?;
        ensure!(
            !r.seed.eq_ignore_ascii_case(&t.seed),
            "Choose a different parent pattern"
        );
        let index = history["order"]
            .as_array()
            .context("Missing feature history")?
            .iter()
            .position(|e| e[0] == r.seed)
            .context("Missing replacement pattern")?;
        ensure!(
            index + 1 < history["index"].as_u64().context("Missing outer slot")? as usize,
            "Replacement pattern must precede the outer pattern"
        );
        let new_parent = Parent::read(x, kind, &r.seed, &outer)?;
        let builder =
            rebind::Builder::prepare(t, &outer.feature, &outer.placement, outer.paths.clone())?;
        next.seed.clone_from(&r.seed);
        Some(Rebuild {
            builder,
            parent: new_parent,
        })
    } else {
        None
    };
    let goal = replacement.as_ref().map_or(&parent, |r| &r.parent);
    let (rows, columns) = change_masks(change, &outer.mask, &goal.layer.mask)?;
    let mut proposed = Prediction {
        outer: &outer,
        parent: goal,
        paired,
        scene: &scene,
        web,
    }
    .state(&rows, &columns, change.is_some())?;
    proposed["target"] = json!(next);
    if let Some(r) = &replacement {
        proposed["rebuild"] = json!({"old_feature":outer.ids["feature"],"replaced_parameters":r.builder.lost,
            "inner":goal.layer.ids,"hole":goal.ids,
            "warning":"Replace only the outer pattern. Its feature, parameter and element keys will become stale. Both parent patterns and holes remain."});
    }
    let before = Snapshot::read(x.c)?;
    ensure!(
        outer
            .paths
            .iter()
            .all(|k| before.volumes.get(k).is_some_and(|v| *v > 1e-7)),
        "Missing solid participant"
    );
    let mut ids = outer.ids.clone();
    ids["inner"] = parent.layer.ids.clone();
    ids["hole"] = parent.ids.clone();
    let mut report = json!({"document_id":id,"geometry_version":version,"target":t,"identities":ids,
        "current":current,"proposed":proposed,"pattern_participants":outer.paths,
        "history":history,"change":change,"minimum_web_mm":web,"can_apply":change.is_some(),
        "environment_sha256":scene.digest()?,"assembly_sha256":before.hash()?,
        "scope":"Two levels with one plain through hole. cells are [outer, inner] layout indices. The outer pattern copies the hole only if includes_seed. All potential stations, including suppressed ones, must clear coplanar openings."});
    ensure!(
        x.c.text("ModelGeometryVersion")? == version && !x.d.flag("RequiresUpdate")?,
        "Assembly changed while reading nested pattern"
    );
    if change.is_some() {
        report["fingerprint"] = json!(references::hash(&serde_json::to_vec(&report)?));
    }
    Ok(Plan {
        before,
        scene,
        outer,
        parent,
        order,
        replacement,
        next,
        rows,
        columns,
        report,
        web,
    })
}
pub(super) fn plan(x: &Ctx<'_>, kind: Family, p: &PatternReview) -> Result<Value> {
    let web = p
        .change
        .as_ref()
        .and_then(|c| c.minimum_web_mm)
        .unwrap_or_default();
    Ok(read(x, &p.document_id, &p.target, kind, p.change.as_ref(), web)?.report)
}
fn checked(x: &Ctx<'_>, kind: Family, p: &PatternEdit) -> Result<Plan> {
    let review = read(
        x,
        &p.document_id,
        &p.target,
        kind,
        Some(&p.change),
        p.change.minimum_web_mm.unwrap_or_default(),
    )?;
    ensure!(
        review.report["fingerprint"] == p.fingerprint,
        "Stale pattern edit"
    );
    Ok(review)
}

fn check_rebuilt(old: &Value, new: &Value) -> Result<()> {
    ensure!(
        old["feature"] != new["feature"]
            && old["layout"] == new["layout"]
            && old["participants"] == new["participants"],
        "Outer pattern replacement changed layout references or reused the old feature"
    );
    let keys =
        |v: &Value| -> Result<Vec<String>> { Ok(serde_json::from_value(v["elements"].clone())?) };
    let before = keys(old)?;
    let after = keys(new)?;
    ensure!(
        before.len() == after.len() && !after.iter().any(|key| before.contains(key)),
        "Rebuilt pattern retained an obsolete element key"
    );
    for (name, d) in old["drivers"]
        .as_object()
        .context("Missing layout drivers")?
    {
        let other = &new["drivers"][name];
        ensure!(
            d["key"] != other["key"]
                && d["expression"] == other["expression"]
                && d["value"] == other["value"],
            "Replacement changed or reused {name}"
        );
    }
    Ok(())
}

fn execute(x: &Ctx<'_>, kind: Family, p: &PatternEdit, r: Plan) -> Result<Value> {
    let (outer, goal) = if let Some(rep) = &r.replacement {
        let seeds = r
            .order
            .iter()
            .map(|&inner| {
                if inner {
                    &rep.parent.layer.feature
                } else {
                    &rep.parent.hole
                }
            })
            .collect::<Vec<_>>();
        (
            rep.builder
                .rebuild(x, &r.outer.feature, &r.outer.placement.drivers, &seeds)?,
            &rep.parent,
        )
    } else {
        if r.columns != r.parent.layer.mask {
            r.parent
                .layer
                .suppress(x, &r.parent.layer.feature, &r.columns)?;
        }
        (r.outer.feature.clone(), &r.parent)
    };
    r.outer.suppress(x, &outer, &r.rows)?;
    let after = read(x, &p.document_id, &r.next, kind, None, r.web)?;
    let actual = &after.report["current"];
    let expected = &r.report["proposed"];
    ensure!(
        after.report["history"] == r.report["history"] && r.order == after.order,
        "Unrelated assembly history or nested pattern parent order changed"
    );
    ensure!(
        after.parent.layer.ids == goal.layer.ids && after.parent.ids == goal.ids,
        "Native parent hole or inner element identities changed"
    );
    if r.replacement.is_some() {
        check_rebuilt(&r.outer.ids, &after.outer.ids)?;
        let prior = Parent::read(x, kind, &p.target.seed, &after.outer)?;
        ensure!(
            prior.ids == r.parent.ids
                && prior.layer.ids == r.parent.layer.ids
                && prior.layer.mask == r.parent.layer.mask,
            "Original pattern changed during rebind"
        );
    } else {
        ensure!(
            r.outer.ids == after.outer.ids,
            "Outer element keys or layout changed"
        );
    }
    for field in [
        "suppress",
        "inner_suppress",
        "cells",
        "suppressed_stations",
        "includes_seed",
        "hole",
        "seed_profile",
    ] {
        ensure!(
            actual[field] == expected[field],
            "Unexpected nested pattern {field}"
        );
    }
    let points = |v: &Value| serde_json::from_value::<Vec<P3>>(v["centers_mm"].clone());
    ensure!(
        points(actual)?
            .into_iter()
            .zip(points(expected)?)
            .all(|(a, b)| select::distance(a, b) < EPS),
        "Nested center changed after regeneration"
    );
    let clearance = &actual["hole_clearance"];
    ensure!(
        clearance["conflicts"] == 0 && clearance["within_pattern"]["conflicts"] == 0,
        "Regenerated nested pattern violates the required web"
    );
    let excluded = if r.columns == r.parent.layer.mask || r.replacement.is_some() {
        ""
    } else {
        &p.target.seed
    };
    r.scene
        .excluding(excluded)?
        .verify(&after.scene.excluding(excluded)?, "")?;
    r.before
        .verify_allowed(&after.before, |k| r.outer.paths.contains(k))?;
    let mut changes = Vec::new();
    for path in &r.outer.paths {
        let before = r.before.volumes[path];
        let now = after.before.volumes[path];
        ensure!(now > 1e-7, "Pattern removed a participant");
        changes.push(json!({"occurrence":path,"before_mm3":before,"after_mm3":now,"removed_delta_mm3":before-now}));
    }
    Ok(
        json!({"target":r.next,"current":actual,"identities":after.report["identities"],
        "geometry_version":after.report["geometry_version"],"history":after.report["history"],
        "pattern_participants":r.outer.paths,"changes":changes,
        "replaced_feature":r.replacement.as_ref().map(|_|&r.outer.ids["feature"])}),
    )
}
pub(super) fn test_edit(a: &Obj, kind: Family, p: &PatternEdit) -> Result<Value> {
    trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| checked(&Ctx { a, d, c }, kind, p),
        |x, r| execute(x, kind, p, r),
    )
}
pub(super) fn edit(x: &Ctx<'_>, kind: Family, p: &PatternEdit) -> Result<Value> {
    transaction(x.a, x.d, "MCP edit nested assembly pattern", || {
        let r = checked(x, kind, p)?;
        execute(x, kind, p, r)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn nested_grid_respects_the_native_parent_selection_and_masks() -> Result<()> {
        let col = grid([1., 0., 0.], [0.; 3], &[3., 20.])?;
        let row = grid([0., 1., 0.], [0.; 3], &[3., 30.])?;
        let single = expand(&row, &col, &[2], &[3], false)?;
        assert_eq!(
            single.cells,
            [[1, 1], [1, 2], [1, 3], [2, 2], [2, 3], [3, 2], [3, 3]]
        );
        assert_eq!(single.suppressed, [3, 4, 5, 7]);
        let both = expand(&row, &col, &[2], &[3], true)?;
        assert_eq!(both.suppressed, [3, 4, 5, 6, 9]);
        assert_eq!(both.poses[7].point([10., 10., 0.]), [30., 70., 0.]);
        assert!(expand(&row, &col, &[1], &[], false).is_err());
        assert!(expand(&row, &col, &[], &[2, 3], true).is_err());
        let many = vec![col[1].clone(); 23];
        assert!(expand(&many, &many, &[], &[], true).is_err());
        Ok(())
    }
    #[test]
    fn nested_rotation_is_applied_after_inner_translation() -> Result<()> {
        let col = grid([1., 0., 0.], [0.; 3], &[3., 20.])?;
        let row = ring([5., 10., 0.], [0., 0., 1.], &[2., 90.])?;
        let nested = expand(&row, &col, &[], &[], false)?;
        let last = &nested.poses[4];
        assert!(select::distance(last.point([10., 10., 0.]), [5., 55., 0.]) < EPS);
        assert!(select::distance(last.rotate([1., 0., 0.]), [0., 1., 0.]) < EPS);
        Ok(())
    }
    #[test]
    fn nested_request_and_rebind_guards() -> Result<()> {
        let t: Target = serde_json::from_value(
            json!({"pattern":"Grid","kind":"rectangular","seed":"Row","inner_kind":"circular"}),
        )?;
        assert!(matches!(t.inner_kind, Some(Family::Circular)));
        for value in [
            json!({"seed_diameter_mm":4}),
            json!({"inner_suppress":[]}),
            json!({"layout":{"kind":"rectangular","rows":3}}),
            json!({"inner_suppress":[2],"rebind":{"seed":"Row","replace_feature_key":"old"}}),
        ] {
            let c: Change = serde_json::from_value(value)?;
            assert!(change_masks(Some(&c), &[], &[]).is_err());
        }
        let a = json!({"feature":"old","elements":["a","b"],"drivers":{"XCount":{"key":"c","value":2,"expression":"2 ul"}}});
        let mut b = json!({"feature":"new","elements":["x","y"],"drivers":{"XCount":{"key":"z","value":2,"expression":"2 ul"}}});
        check_rebuilt(&a, &b)?;
        b["elements"][0] = json!("b");
        assert!(check_rebuilt(&a, &b).is_err());
        Ok(())
    }
}
