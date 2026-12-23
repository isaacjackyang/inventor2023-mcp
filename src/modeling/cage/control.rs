//! Editable MCP cage recipes stored on the faceted Inventor base feature.
use super::*;
const RECORD: &str = "InventorMcpControlShapeV1";

request!(CageControl {
    document_id: String,
    feature: String
});
request!(CageRedefine{document_id:String, feature:String, geometry_version:String, shape_sha256:String,
    replacement:Shape, commit:Option<bool>});
request!(CageRepair{shape:Shape, vertices:Vec<i32>, delta_mm:P3});

pub(super) fn feature_report_new(f: &Obj, name: &str, shape: &Shape) -> Result<Value> {
    f.set("Name", name)?;
    let mut report = advanced::feature_report(f, name)?;
    let data = serde_json::to_vec(shape)?;
    if data.len() <= 65536 {
        record::write(f, RECORD, &data)?;
        report["shape_sha256"] = json!(references::hash(&data));
    } else {
        report["control_warning"] =
            json!("Recipe exceeds 64 KiB. Keep the external JSON to rebuild this feature.");
    }
    Ok(report)
}
fn inspect(x: &Ctx<'_>, name: &str) -> Result<(Obj, Value)> {
    check::label(name)?;
    let features = x.features()?;
    let bases = features.obj("NonParametricBaseFeatures")?;
    let bodies = x.c.obj("SurfaceBodies")?;
    ensure!(
        features.int("Count")? == 1 && bases.int("Count")? == 1 && bodies.int("Count")? == 1,
        "Use a standalone MCP cage solid with no downstream features"
    );
    let f = bases.item(1)?;
    ensure!(
        f.text("Name")? == name
            && f.int("HealthStatus")? == 11778
            && !f.flag("Suppressed")?
            && !x.d.flag("RequiresUpdate")?,
        "Select a healthy up-to-date cage by exact name"
    );
    let bytes = record::read(&f, RECORD)?;
    let shape: Shape = serde_json::from_slice(&bytes)?;
    let mesh = checked(&shape)?;
    let b = bodies.item(1)?;
    let vol = b.precise_volume_cm3()? * 1000.;
    ensure!(
        b.flag("IsSolid")? && (vol - mesh.volume).abs() <= 0.001 + mesh.volume * 1e-5,
        "Current volume disagrees with the stored cage"
    );
    // Merging adjacent coplanar faces can remove redundant vertices.
    let list = b.obj("Vertices")?;
    ensure!(
        (4..=mesh.cage.v.len() as i32).contains(&list.int("Count")?),
        "Unexpected BRep vertex count"
    );
    for i in 1..=list.int("Count")? {
        let p = xyz(&list.item(i)?.obj("Point")?)?;
        ensure!(
            mesh.cage.v.iter().any(|&v| distance(v, p) < 1e-4),
            "Native vertex differs from the stored cage"
        );
    }
    let data = json!({"feature":name,"native_type":"NonParametricBaseFeature","geometry_version":x.c.text("ModelGeometryVersion")?,
        "shape":shape,"shape_sha256":references::hash(&bytes),"volume_mm3":vol,"mesh":mesh.summary()});
    Ok((f, data))
}
fn checked(shape: &Shape) -> Result<Mesh> {
    let m = shape.build()?;
    ensure!(
        m.triangles.len() <= 1024,
        "Use up to 1024 triangles for native conversion"
    );
    m.check_intersections()?;
    Ok(m)
}
pub fn cage_control(a: &Obj, p: CageControl) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    Ok(inspect(&Ctx { a, d: &d, c: &c }, &p.feature)?.1)
}
pub fn cage_redefine(a: &Obj, p: CageRedefine) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let (_, before) = inspect(&x, &p.feature)?;
    ensure!(
        before["geometry_version"] == p.geometry_version
            && before["shape_sha256"] == p.shape_sha256,
        "Stale cage control"
    );
    let m = checked(&p.replacement)?;
    let bytes = serde_json::to_vec(&p.replacement)?;
    ensure!(
        bytes.len() <= 65536 && references::hash(&bytes) != p.shape_sha256,
        "Unchanged or too large cage"
    );
    let commit = p.commit.unwrap_or(false);
    let out = ipt_trial::edit(&x, "MCP redefine cage", commit, |part| {
        let (f, source) = inspect(part, &p.feature)?;
        ensure!(
            source["shape_sha256"] == p.shape_sha256,
            "Cage changed since inspection"
        );
        let d = part.d;
        let body = m.native_body(part)?;
        f.call("Redefine", vec![body.as_arg()])?;
        ensure!(
            bool::try_from(&d.call("Update2", vec![false.into()])?)?,
            "Failed to rebuild cage"
        );
        if record::contains(&f, RECORD)? {
            f.obj("AttributeSets")?
                .item(RECORD)?
                .call("Delete", vec![])?;
        }
        record::write(&f, RECORD, &bytes)?;
        let (next, after) = inspect(part, &p.feature)?;
        ensure!(
            next.same(&f)? && after["shape_sha256"] == references::hash(&bytes),
            "Base feature changed"
        );
        Ok(after)
    });
    if !commit {
        ensure!(
            inspect(&x, &p.feature)?.1 == before,
            "Stored cage changed after trial rollback"
        );
    }
    out
}

// At a shared vertex the two triangle cones may also share a finite ray.
// At a shared edge coplanar triangles must be on opposite sides.
pub(super) fn adjacent_overlap(a: Tri, b: Tri, v: &[P3]) -> bool {
    let shared = a
        .iter()
        .copied()
        .filter(|i| b.contains(i))
        .collect::<Vec<_>>();
    if shared.len() == 3 {
        return true;
    }
    if shared.is_empty() {
        return false;
    }
    let p = v[shared[0]];
    let ray = |i: usize| sub(v[i], p);
    if shared.len() == 2 {
        let edge = ray(shared[1]);
        let side = |t: Tri| {
            cross(
                edge,
                ray(t.into_iter().find(|i| !shared.contains(i)).unwrap()),
            )
        };
        let (u, w) = (side(a), side(b));
        return dot(u, w) > 0. && norm(cross(u, w)) <= 1e-12 * norm(u) * norm(w);
    }
    let cone = |t: Tri| {
        let mut r = t.into_iter().filter(|&i| i != shared[0]).map(ray);
        let (x, y) = (r.next().unwrap(), r.next().unwrap());
        (x, y, cross(x, y))
    };
    let (u, w) = (cone(a), cone(b));
    let inside = |(x, y, n): (P3, P3, P3), r: P3| {
        let eps = 1e-12 * norm(n) * norm(r);
        dot(cross(x, r), n) >= -eps * norm(x) && dot(cross(r, y), n) >= -eps * norm(y)
    };
    let dir = cross(u.2, w.2);
    if norm(dir) < 1e-12 * norm(u.2) * norm(w.2) {
        inside(u, w.0) || inside(u, w.1) || inside(w, u.0) || inside(w, u.1)
    } else {
        [dir, mul(dir, -1.)]
            .into_iter()
            .any(|r| inside(u, r) && inside(w, r))
    }
}

pub fn cage_repair(mut p: CageRepair) -> Result<Value> {
    indices(&p.vertices)?;
    check::vector(p.delta_mm)?;
    let initial = checked(&p.shape)?;
    ensure!(
        p.vertices
            .iter()
            .all(|i| *i > 0 && *i as usize <= initial.cage.v.len()),
        "Missing vertex"
    );
    ensure!(
        p.shape.edits.as_ref().is_none_or(|e| e.len() < 64),
        "Recipe edit limit reached"
    );
    let mut first_failure = None;
    for level in 0..=20 {
        let fraction = 2_f64.powi(-level);
        let shift = mul(p.delta_mm, fraction);
        p.shape
            .edits
            .get_or_insert_default()
            .push(CageEdit::MoveVertices {
                vertices: p.vertices.clone(),
                delta_mm: shift,
            });
        let result = checked(&p.shape).and_then(|mesh| {
            // Reject inverted or collapsed triangles even after the proposed
            // motion passes all the way through an opposite wall.
            for t in &initial.triangles {
                let normal = |m: &Mesh| {
                    let [a, b, c] = t.map(|i| m.cage.v[i]);
                    cross(sub(b, a), sub(c, a))
                };
                ensure!(
                    dot(normal(&initial), normal(&mesh)) > 0.,
                    "Vertex motion flips a triangle"
                );
            }
            Ok(mesh)
        });
        match result {
            Ok(mesh) => {
                return Ok(
                    json!({"repaired":level>0,"rejected_full_move":first_failure,"fraction":fraction,
                "applied_delta_mm":shift,"shape":p.shape,"before":initial.summary(),"after":mesh.summary(),
                "scope":"Discrete backtracking of one vertex group. Verified closed mesh at the endpoint only."}),
                );
            }
            Err(e) => {
                if level == 0 {
                    first_failure = Some(format!("{e:#}"));
                }
            }
        }
        p.shape.edits.as_mut().unwrap().pop();
    }
    bail!("No valid reduced displacement")
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn adjacent_fold_and_shared_vertex_crossings() {
        let points = [
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0.3, 0.5, 0.],
            [0., -1., 0.],
            [0.2, 0.2, 1.],
            [0.2, 0.2, -1.],
        ];
        assert!(adjacent_overlap([0, 1, 2], [1, 0, 3], &points));
        assert!(!adjacent_overlap([0, 1, 2], [1, 0, 4], &points));
        assert!(adjacent_overlap([0, 1, 2], [0, 5, 6], &points));
    }
    #[test]
    fn repair_an_inverted_lid() -> Result<()> {
        let p: CageRepair = serde_json::from_value(
            json!({"shape":{"seed":{"kind":"box","size_mm":[10,10,10]}},"vertices":[5,6,7,8],"delta_mm":[0,0,-12]}),
        )?;
        let report = cage_repair(p)?;
        assert_eq!(report["fraction"], 0.5);
        assert!((report["after"]["volume_mm3"].as_f64().unwrap() - 400.).abs() < 0.0001);
        Ok(())
    }
}
