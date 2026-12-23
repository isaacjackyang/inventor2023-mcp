use super::*;

fn norm(v: P3) -> f64 {
    dot(v, v).sqrt()
}
fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn sub(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] - b[i])
}

#[derive(Serialize, Deserialize, Debug, Copy, Clone)]
#[serde(deny_unknown_fields)]
pub(super) struct Pose {
    pub(super) eye_mm: P3,
    pub(super) target_mm: P3,
    pub(super) up: P3,
    pub(super) extents_mm: P2,
}

impl Pose {
    fn axis(self) -> P3 {
        let axis = sub(self.eye_mm, self.target_mm);
        let len = norm(axis);
        axis.map(|x| x / len)
    }
    pub(super) fn check(&self) -> Result<()> {
        ensure!(
            self.eye_mm
                .into_iter()
                .chain(self.target_mm)
                .all(|x| x.abs() <= 1e9)
                && norm(sub(self.eye_mm, self.target_mm)) > 1e-6,
            "Invalid camera eye or target"
        );
        ensure!(
            (norm(self.up) - 1.).abs() < 1e-6 && dot(self.axis(), self.up).abs() < 1e-5,
            "Invalid camera up vector"
        );
        ensure!(
            self.extents_mm.iter().all(|x| (1e-6..=1e9).contains(x)),
            "Invalid camera extents"
        );
        Ok(())
    }
    pub(super) fn change(&self, other: &Self) -> Option<Gesture> {
        // A wheel operation about an off-centre cursor also moves the target.
        // Keep the entire absolute camera and label the dominant effect.
        if norm(sub(self.axis(), other.axis())) > 1e-7 || norm(sub(self.up, other.up)) > 1e-7 {
            return Some(Gesture::Orbit);
        }
        if self
            .extents_mm
            .iter()
            .zip(other.extents_mm)
            .any(|(x, y)| (x / y - 1.).abs() > 1e-7)
        {
            return Some(Gesture::Zoom);
        }
        if norm(sub(self.target_mm, other.target_mm)) > 1e-6
            || norm(sub(self.eye_mm, other.eye_mm)) > 1e-6
        {
            return Some(Gesture::Pan);
        }
        None
    }
    fn matches(self, other: Self) -> bool {
        norm(sub(self.eye_mm, other.eye_mm)) < 1e-4
            && norm(sub(self.target_mm, other.target_mm)) < 1e-4
            && norm(sub(self.up, other.up)) < 1e-6
            && self
                .extents_mm
                .iter()
                .zip(other.extents_mm)
                .all(|(x, y)| (x - y).abs() < 1e-4)
    }
    fn from_camera(camera: &Obj) -> Result<Self> {
        ensure!(
            !camera.flag("Perspective")?,
            "Select an orthographic Inventor view"
        );
        let pose = Self {
            eye_mm: xyz(&camera.obj("Eye")?)?,
            target_mm: xyz(&camera.obj("Target")?)?,
            up: crate::modeling::inspect::vector(&camera.obj("UpVector")?)?,
            extents_mm: camera.out_numbers::<2>("GetExtents")?.map(|x| 10. * x),
        };
        pose.check()?;
        Ok(pose)
    }
}

// Only plain values move from the request STA to the background worker.
// HWND is checked during recording and replay, never persisted in a trace.
pub(super) struct View {
    document_id: String,
    version: String,
    pub(super) dirty: bool,
    window: [i32; 3],
}
impl View {
    fn window(view: &Obj) -> Result<[i32; 3]> {
        Ok([view.int("HWND")?, view.int("Width")?, view.int("Height")?])
    }
    pub(super) fn size(&self) -> [i32; 2] {
        [self.window[1], self.window[2]]
    }
    pub(super) fn matches_size(&self, [w, h]: [i32; 2]) -> bool {
        // GetExtents reports the fitted model rectangle, whose aspect may change
        // after Fit or an orientation switch in an unchanged viewport.
        let [width, height] = self.size();
        i64::from(w) * i64::from(height) == i64::from(h) * i64::from(width)
    }
    pub(super) fn open(a: &Obj, document_id: &str, version: &str) -> Result<Self> {
        ensure!(!version.is_empty(), "Expected a geometry version");
        let d = target(a, document_id, &[PART, ASSEMBLY])?;
        let view = a.obj("ActiveView")?;
        let source = Self {
            document_id: document_id.into(),
            version: version.into(),
            dirty: d.flag("Dirty")?,
            window: Self::window(&view)?,
        };
        ensure!(
            source.size().into_iter().all(|v| v > 0),
            "Open an Inventor model viewport"
        );
        source.guard(a, &d, &view)?;
        Ok(source)
    }
    fn guard(&self, a: &Obj, d: &Obj, view: &Obj) -> Result<()> {
        ensure!(
            d.obj("ComponentDefinition")?.text("ModelGeometryVersion")? == self.version,
            "Stale gesture geometry"
        );
        ensure!(
            d.flag("Dirty")? == self.dirty && !d.flag("RequiresUpdate")?,
            "Document changed or needs an update"
        );
        ensure!(
            view.obj("Document")?.same(d)?
                && a.obj("ActiveView")?.same(view)?
                && Self::window(view)? == self.window,
            "Active viewport changed during gesture"
        );
        Ok(())
    }
    pub(super) fn read(&self, a: &Obj) -> Result<Pose> {
        let d = target(a, &self.document_id, &[PART, ASSEMBLY])?;
        let view = a.obj("ActiveView")?;
        let pose = Pose::from_camera(&view.obj("Camera")?)?;
        self.guard(a, &d, &view)?;
        Ok(pose)
    }
    pub(super) fn apply(&self, a: &Obj, pose: Pose) -> Result<Pose> {
        let d = target(a, &self.document_id, &[PART, ASSEMBLY])?;
        let c = d.obj("ComponentDefinition")?;
        let view = a.obj("ActiveView")?;
        self.guard(a, &d, &view)?;
        let x = Ctx { a, d: &d, c: &c };
        let camera = view.obj("Camera")?;
        ensure!(!camera.flag("Perspective")?, "Projection changed");
        camera.set_ref("Eye", &x.p3(pose.eye_mm)?)?;
        camera.set_ref("Target", &x.p3(pose.target_mm)?)?;
        camera.set_ref("UpVector", &x.unit(pose.up)?)?;
        camera.call(
            "SetExtents",
            pose.extents_mm.map(|d| V::from(d / 10.)).to_vec(),
        )?;
        self.guard(a, &d, &view)?;
        camera.call("ApplyWithoutTransition", vec![])?;
        let observed = self.read(a)?;
        ensure!(
            pose.matches(observed),
            "Camera did not match after replay. Requested {pose:?}, observed {observed:?}"
        );
        Ok(observed)
    }
}
