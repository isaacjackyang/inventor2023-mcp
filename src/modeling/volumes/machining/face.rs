//! Resolve a planar or curved occurrence face in assembly coordinates.
//! Project the selected trimmed face onto the actual cutting profiles.
use super::*;

request!(AssemblyCutFaces {
    source:AssemblySource,
    /// Top-level name or full occurrence path from assembly_tree.
    occurrence:OccPath,
    body:i32,
    offset:Option<u32>
});

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(super) struct FaceLimit {
    occurrence: OccPath,
    body: i32,
    /// 1-based face index from assembly_cut_faces.
    face: i32,
    /// Explicitly permit extending a planar face beyond its trimmed edges.
    #[serde(default)]
    extend: bool,
    /// Required only on curved faces. Farthest or nearest positive ray crossing.
    /// Multiple positive crossings require nearest_section for native near-side machining.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    solution: Option<envelope::Solution>,
    /// Opt into a static native cut matching the near-side section. Supports rectangular slots along a cylinder or polynomial cubic strip, and a concentric plain spherical-ended bore. The source face identity is recorded, not linked.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub(super) nearest_section: bool,
    /// From assembly_cut_faces, to reject stale face indices.
    geometry_version: String,
}
pub(super) fn faces(c: &Obj, name: &OccPath, body: i32) -> Result<Obj> {
    check::index(body)?;
    let o = name.resolve(c)?;
    let b = o.obj("SurfaceBodies")?.item(body)?;
    ensure!(b.flag("IsSolid")?, "Select a solid occurrence body");
    b.obj("Faces")
}
fn plane(f: &Obj) -> Result<(P3, P3)> {
    ensure!(
        f.int("SurfaceType")? == 5890,
        "Select a planar termination face"
    );
    let g = f.obj("Geometry")?;
    Ok((
        xyz(&g.obj("RootPoint")?)?,
        unit(inspect::vector(&g.obj("Normal")?)?)?,
    ))
}
fn describe(f: &Obj) -> Result<Value> {
    let ty = inspect::surface(f.int("SurfaceType")?);
    let curved = || -> Result<Value> {
        Ok(
            json!({"surface":ty,"eligible":true,"requires_solution":true,"solutions":["farthest","nearest"],
        "point_on_face_mm":xyz(&f.obj("PointOnFace")?)?,"area_mm2":f.obj("Evaluator")?.number("Area")?*100.}),
        )
    };
    if ty == "cylinder" {
        let mut result = curved()?;
        match thread_fit::Band::read(f) {
            Ok(b) => result["thread_band"] = json!(b),
            Err(e) => result["thread_band_issue"] = json!(format!("{e:#}")),
        }
        return Ok(result);
    }
    if ty == "cone" {
        let mut result = curved()?;
        match native::threads::Wall::read(f) {
            Ok(w) => result["thread_cone"] = json!(w),
            Err(e) => result["thread_cone_issue"] = json!(format!("{e:#}")),
        }
        return Ok(result);
    }
    if ty != "plane" && ty != "other" {
        return curved();
    }
    if ty != "plane" {
        return Ok(json!({"surface":ty,"eligible":false}));
    }
    let (point, normal) = plane(f)?;
    Ok(
        json!({"surface":ty,"eligible":true,"plane_point_mm":point,"normal":normal,
        "point_on_face_mm":xyz(&f.obj("PointOnFace")?)?,"area_mm2":f.obj("Evaluator")?.number("Area")?*100.}),
    )
}
pub fn assembly_cut_faces(p: AssemblyCutFaces) -> Result<Value> {
    p.source.read(|c| {
        let version = c.text("ModelGeometryVersion")?;
        let list = faces(c, &p.occurrence, p.body)?;
        let mut result = inspect::page(&list, p.offset, describe)?;
        ensure!(
            version == c.text("ModelGeometryVersion")?,
            "Assembly changed during face lookup"
        );
        result["geometry_version"] = json!(version);
        result["occurrence"] = json!(p.occurrence);
        result["body"] = json!(p.body);
        Ok(result)
    })
}
pub(super) struct Termination {
    pub entity: Option<Obj>,
    pub work: Option<(P3, P3)>,
    pub extend: bool,
    pub cap: Option<Cap>,
    pub curved: Option<envelope::Envelope>,
    pub report: Value,
    pub covered: bool,
}
pub(super) fn local_plane(frame: &Frame, point: P3, normal: P3) -> Result<Cap> {
    let den = dot(normal, frame.z);
    ensure!(
        den.abs() > 1e-8,
        "Cut direction is parallel to termination plane"
    );
    let h = dot(normal, sub(point, frame.origin)) / den;
    let dx = -dot(normal, frame.x) / den;
    let dy = -dot(normal, frame.y) / den;
    Ok(if dx.hypot(dy) < 1e-13 {
        Cap::Flat(h)
    } else {
        Cap::Plane { h, dx, dy }
    })
}
impl FaceLimit {
    pub fn resolve(&self, c: &Obj, frame: &Frame) -> Result<Termination> {
        check::index(self.face)?;
        ensure!(
            !self.nearest_section || self.solution == Some(envelope::Solution::Nearest),
            "nearest_section requires solution=nearest"
        );
        ensure!(
            self.geometry_version == c.text("ModelGeometryVersion")?,
            "Stale termination face. Read assembly_cut_faces again"
        );
        let face = faces(c, &self.occurrence, self.body)?.item(self.face)?;
        let mut report = describe(&face)?;
        report["body"] = json!(self.body);
        report["face"] = json!(self.face);
        let (cap, curved) = if face.int("SurfaceType")? == 5890 {
            ensure!(self.solution.is_none(), "Omit solution for planar faces");
            let (point, normal) = plane(&face)?;
            (Some(local_plane(frame, point, normal)?), None)
        } else {
            ensure!(
                report["eligible"] == true && !self.extend,
                "Use a supported curved face without extension"
            );
            let s = self
                .solution
                .context("Curved to_face requires solution: farthest or nearest")?;
            (None, Some(envelope::Envelope::new(s, frame)))
        };
        report["occurrence"] = json!(self.occurrence);
        Ok(Termination {
            entity: Some(face),
            work: None,
            extend: self.extend,
            cap,
            curved,
            report,
            covered: false,
        })
    }
}

// Flatten the face to a unit-height surface, so integrating z over a
// footprint measures its covered area. Holes in the face stay uncovered.
fn projected(mesh: Facets, frame: &Frame, cap: Cap) -> Result<Surface> {
    ensure!(
        mesh.tris.len() <= 250_000,
        "Too many facets on termination face"
    );
    let mut faces = vec![];
    let mut volume = 0.;
    for tri in mesh.tris {
        let mut t = tri.map(|i| frame.local(mesh.pts[i]));
        for p in &mut t {
            ensure!(
                (p[2] - cap.height(*p)).abs() < 1e-5,
                "Face mesh does not match the selected plane"
            );
            p[2] = 1.;
        }
        let det = side(t[0], t[1], t[2]);
        if det.abs() <= 1e-15 {
            continue;
        }
        if det < 0. {
            t.swap(1, 2);
        }
        faces.push(Facet {
            t,
            area2: det.abs(),
            sign: 1.,
            x: bounds(&t, 0),
            y: bounds(&t, 1),
        });
        volume += det.abs() / 2.;
    }
    ensure!(volume > 1e-10, "Termination face has no projected area");
    faces.sort_unstable_by(|a, b| a.x.0.total_cmp(&b.x.0));
    Ok(Surface { faces, volume })
}
fn coverage(aperture: &Aperture, face: Option<&Surface>, cap: Cap) -> Result<(Value, bool)> {
    let mut area = Sum::default();
    let mut covered = Sum::default();
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    let mut add_piece = |w: &Window, sign: f64| {
        area.add(sign * linear_integral(&w.ring, |_| 1.));
        if let Some(surface) = face {
            covered.add(sign * w.removed(surface, None));
        }
        for p in &w.ring {
            min = min.min(cap.height(*p));
            max = max.max(cap.height(*p));
        }
    };
    match aperture {
        Aperture::Drill(d) => add_piece(d.outer_bore(), 1.),
        Aperture::Region(pieces) => {
            for (w, sign) in pieces {
                add_piece(w, *sign);
            }
        }
    }
    positive(min).context("Termination face must lie ahead of the entire profile")?;
    positive(max)?;
    if let Aperture::Drill(d) = aperture
        && let Some(s) = d.seat
    {
        ensure!(
            min > s.depth + 1e-9,
            "Termination plane intersects the recess"
        );
    }
    if face.is_none() {
        covered.value = area.value;
    }
    let eps = area.value * 1e-9 + 1e-10;
    ensure!(
        area.value > eps && covered.value >= -eps && covered.value <= area.value + eps,
        "Inconsistent projected face coverage"
    );
    let missing = (area.value - covered.value).max(0.);
    let complete = missing <= eps;
    Ok((
        json!({"depth_range_mm":[min,max],"footprint_mm2":area.value,
        "uncovered_mm2":missing,"within_boundary":complete}),
        complete,
    ))
}
impl Termination {
    pub fn check(&mut self, frame: &Frame, windows: &[Aperture], chord: f64) -> Result<()> {
        if let Some(ref mut surface) = self.curved {
            let mesh = self
                .entity
                .as_ref()
                .context("Missing end face")?
                .facets(chord)?;
            self.covered = surface.check(mesh, windows, chord, &mut self.report)?;
            return Ok(());
        }
        let cap = self.cap.context("Missing end plane")?;
        let face = if self.work.is_none() {
            Some(projected(self.native()?.facets(chord)?, frame, cap)?)
        } else {
            None
        };
        let mut profiles = vec![];
        let mut outside = vec![];
        for (i, aperture) in windows.iter().enumerate() {
            let (info, complete) = coverage(aperture, face.as_ref(), cap)?;
            profiles.push(info);
            if !complete {
                outside.push(i + 1);
            }
        }
        self.covered = outside.is_empty();
        self.report["profiles"] = json!(profiles);
        self.report["outside_profiles"] = json!(outside);
        self.report["extension_enabled"] = json!(self.extend);
        self.report["projected_area_mm2"] = json!(face.as_ref().map(|f| f.volume));
        self.report["within_boundary"] = json!(self.covered);
        Ok(())
    }
    pub fn verify(&self, feature: &Obj) -> Result<Value> {
        ensure!(
            feature.int("ExtentType")? == 20741,
            "Expected a native to-face extent"
        );
        let extent = feature.obj("Extent")?;
        if let Some(surface) = &self.curved {
            return surface.verify(self.native()?, feature, &extent);
        }
        ensure!(
            self.work.is_some() || extent.flag("ExtendToFace")? == self.extend,
            "Face extension changed"
        );
        let mut actual = extent.obj("ToEntity").or_else(|_| extent.obj("ToFace"))?;
        if actual.int("Type")? == 67118592 {
            ensure!(actual.int("Count")? == 1, "Expected one face");
            actual = actual.item(1)?;
        }
        if let Some(expected) = self.work {
            self.verify_work(&actual, expected)?;
            return Ok(Value::Null);
        }
        let (origin, normal) = plane(&actual)?;
        let expected_point: P3 = serde_json::from_value(self.report["plane_point_mm"].clone())?;
        let expected_normal: P3 = serde_json::from_value(self.report["normal"].clone())?;
        ensure!(
            dot(normal, expected_normal).abs() > 1. - 1e-10
                && dot(sub(origin, expected_point), normal).abs() < 1e-5,
            "Native termination plane changed"
        );
        ensure!(
            json!(OccPath::native(&actual.obj("ContainingOccurrence")?)?)
                == self.report["occurrence"],
            "Native termination occurrence changed"
        );
        Ok(Value::Null)
    }
}

#[cfg(test)]
mod tests {
    use super::super::super::tests::block;
    use super::*;
    fn axes() -> Frame {
        Frame {
            origin: [0.; 3],
            x: [1., 0., 0.],
            y: [0., 1., 0.],
            z: [0., 0., 1.],
        }
    }
    fn panel(x: f64, y: f64, cap: Cap) -> Facets {
        let pts = [[0., 0., 0.], [x, 0., 0.], [x, y, 0.], [0., y, 0.]]
            .map(|mut p| {
                p[2] = cap.height(p);
                p
            })
            .to_vec();
        Facets {
            pts,
            tris: vec![[0, 1, 2], [3, 2, 0]],
            normals: vec![],
        }
    }
    fn window() -> Result<Aperture> {
        let plan = Plan::new(&[
            vec![[0., 0.], [4., 0.], [4., 2.], [0., 2.]],
            vec![[1., 0.5], [3., 0.5], [3., 1.5], [1., 1.5]],
        ])?;
        Ok(region_windows(&plan, &axes())?.remove(0))
    }
    #[test]
    fn oblique_face_clips_islands_and_limits_material() -> Result<()> {
        let cap = local_plane(&axes(), [0., 0., 2.], [-0.5, -1., 1.])?;
        let window = window()?;
        for (x, missing) in [(4., 0.), (2., 3.), (0.5, 5.)] {
            let target = projected(panel(x, 2., cap), &axes(), cap)?;
            let (info, ok) = coverage(&window, Some(&target), cap)?;
            assert_eq!(info["depth_range_mm"], json!([2., 6.]));
            assert_eq!(info["footprint_mm2"], 6.);
            assert_eq!(ok, missing == 0.);
            assert!((info["uncovered_mm2"].as_f64().unwrap() - missing).abs() < 1e-9);
        }
        let material = block([-1., -1., 1.], [5., 3., 8.]);
        let surface = Surface::project(&material, [0.; 3])?;
        let got = window.measure(&surface, &material, Some(cap));
        assert!((got.cut[0] - 18.).abs() < 1e-8);
        Ok(())
    }
    #[test]
    fn reject_parallel_intersecting_or_inconsistent_face() -> Result<()> {
        assert!(local_plane(&axes(), [0.; 3], [1., 0., 0.]).is_err());
        let cap = local_plane(&axes(), [0., 0., -0.1], [-1., 0., 1.])?;
        let target = projected(panel(5., 3., cap), &axes(), cap)?;
        assert!(coverage(&window()?, Some(&target), cap).is_err());
        assert!(projected(panel(5., 3., cap), &axes(), Cap::Flat(1.)).is_err());
        Ok(())
    }
}
