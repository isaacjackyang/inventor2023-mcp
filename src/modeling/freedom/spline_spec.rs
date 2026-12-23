//! Common inputs, native point bindings and topology checks for 2D and 3D splines.
use super::*;
use cage::cross;
use native::{locate, pair};
use select::{distance, norm as length, sub, unit};
pub(super) fn handle(ids: &[usize], endpoint: usize) -> [usize; 2] {
    let n = ids.len();
    if ids[0] == endpoint {
        [ids[0], ids[1]]
    } else {
        [ids[n - 2], ids[n - 1]]
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema)]
#[serde(untagged, deny_unknown_fields)]
pub enum ControlSpec {
    /// Open non-construction spline, in control point order.
    Open(Vec<usize>),
    Polygon {
        /// 3 to 64 distinct point IDs, without a repeated seam point.
        points: Vec<usize>,
        #[serde(default)]
        closed: bool,
        #[serde(default)]
        construction: bool,
    },
}

impl ControlSpec {
    pub(super) fn from_native(points: Vec<usize>, closed: bool, construction: bool) -> Self {
        if !closed && !construction {
            Self::Open(points)
        } else {
            Self::Polygon {
                points,
                closed,
                construction,
            }
        }
    }
    pub(super) fn points(&self) -> &[usize] {
        match self {
            Self::Open(points) | Self::Polygon { points, .. } => points,
        }
    }
    pub(super) fn points_mut(&mut self) -> &mut [usize] {
        match self {
            Self::Open(points) | Self::Polygon { points, .. } => points,
        }
    }
    pub(super) fn closed(&self) -> bool {
        matches!(self, Self::Polygon { closed: true, .. })
    }
    pub(super) fn construction(&self) -> bool {
        matches!(
            self,
            Self::Polygon {
                construction: true,
                ..
            }
        )
    }
    pub(super) fn edges(&self) -> impl Iterator<Item = [usize; 2]> + '_ {
        polygon_edges(self.points(), self.closed())
    }
}
impl PartialEq for ControlSpec {
    // Compare native and requested slots strictly, even at the seam. An open
    // specification may have been supplied in either input representation.
    fn eq(&self, other: &Self) -> bool {
        self.closed() == other.closed()
            && self.construction() == other.construction()
            && self.points() == other.points()
    }
}

fn polygon_edges(ids: &[usize], closed: bool) -> impl Iterator<Item = [usize; 2]> + '_ {
    ids.windows(2)
        .map(|w| [w[0], w[1]])
        .chain(closed.then(|| [ids[ids.len() - 1], ids[0]]))
}
// Sequences are already validated and have distinct IDs.
fn same_path(a: &[usize], b: &[usize], closed: bool) -> bool {
    if a.len() != b.len() {
        return false;
    }
    if !closed {
        return a == b || a.iter().eq(b.iter().rev());
    }
    let Some(start) = b.iter().position(|&id| id == a[0]) else {
        return false;
    };
    let n = a.len();
    let same = |step| {
        a.iter()
            .enumerate()
            .all(|(j, &id)| b[(start + j * step) % n] == id)
    };
    same(1) || same(n - 1)
}

// A fit spline interpolates its points. With no active handles there are no
// independent pole variables and no known analytic endpoint tangent offline.
#[derive(Clone, Copy, Default, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum FitMethod {
    #[default]
    Sweet,
    Smooth,
    Acad,
}
impl FitMethod {
    pub(in crate::modeling) fn code(self) -> i32 {
        match self {
            Self::Smooth => 26369,
            Self::Sweet => 26370,
            Self::Acad => 26371,
        }
    }
    pub(in crate::modeling) fn read(o: &Obj) -> Result<Self> {
        let code = o.int("FitMethod")?;
        [Self::Smooth, Self::Sweet, Self::Acad]
            .into_iter()
            .find(|m| m.code() == code)
            .with_context(|| format!("Unsupported fit method {code}"))
    }
}
#[derive(Clone, Debug, Serialize, Deserialize, JsonSchema, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct FitSpline {
    /// Distinct one-based point IDs in order. Do not repeat the first point for closure.
    pub(super) points: Vec<usize>,
    /// Active tangent handles, indexed by local fit slot. Sweet or smooth only.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub(super) handles: Vec<FitHandle>,
    /// At least three noncollinear points for a loop, two points for an open spline.
    #[serde(default)]
    pub(super) closed: bool,
    #[serde(default)]
    pub(super) method: FitMethod,
    #[serde(default)]
    pub(super) construction: bool,
}
impl FitSpline {
    pub(super) fn chords(&self) -> impl Iterator<Item = [usize; 2]> + '_ {
        polygon_edges(&self.points, self.closed)
    }
    fn duplicate(&self, other: &Self) -> bool {
        self.method == other.method
            && self.closed == other.closed
            && same_path(&self.points, &other.points, self.closed)
    }
}
pub(super) fn validate_controls(
    all: &[ControlSpec],
    point: impl Fn(usize) -> Result<P3>,
) -> Result<()> {
    ensure!(
        all.len() <= 16 && all.iter().map(|s| s.points().len()).sum::<usize>() <= 256,
        "Limit of 16 control splines and 256 control point references"
    );
    for (i, s) in all.iter().enumerate() {
        let ids = s.points();
        ensure!(
            (3..=64).contains(&ids.len()),
            "Use 3 to 64 control points per spline"
        );
        let mut pts = vec![];
        for &id in ids {
            let p = point(id)?;
            ensure!(
                pts.iter().all(|&q| distance(p, q) > FIT),
                "Repeated control point in spline {}. Use closed without repeating the first point",
                i + 1
            );
            pts.push(p);
        }
        if s.closed() {
            control::validate_loop(&pts)?;
        }
        ensure!(
            !all[..i].iter().any(
                |prev| prev.closed() == s.closed() && same_path(ids, prev.points(), s.closed())
            ),
            "Duplicate control spline"
        );
    }
    Ok(())
}
pub(super) fn validate_fits(
    all: &[FitSpline],
    spatial: bool,
    point: impl Fn(usize) -> Result<P3>,
) -> Result<()> {
    ensure!(
        all.len() <= 16 && all.iter().map(|f| f.points.len()).sum::<usize>() <= 256,
        "Limit of 16 fit splines and 256 fit point references"
    );
    for (i, f) in all.iter().enumerate() {
        let min = if f.closed { 3 } else { 2 };
        ensure!(
            (min..=64).contains(&f.points.len()),
            "Use {min} to 64 distinct fit points"
        );
        f.normalized(spatial)?;
        let mut pts = Vec::new();
        for &id in &f.points {
            let p = point(id)?;
            ensure!(
                pts.iter().all(|&q| distance(p, q) > FIT),
                "Repeated fit point in spline {}. Set closed instead of repeating the start",
                i + 1
            );
            pts.push(p);
        }
        if f.closed {
            let dir = unit(sub(pts[1], pts[0]))?;
            ensure!(
                pts[2..]
                    .iter()
                    .any(|&p| length(cross(sub(p, pts[0]), dir)) > FIT),
                "Closed fit spline requires noncollinear points"
            );
        }
        ensure!(
            !all[..i].iter().any(|other| f.duplicate(other)),
            "Duplicate fit spline"
        );
    }
    Ok(())
}
pub(super) fn fit_count(o: &Obj) -> Result<i32> {
    ensure!(!o.flag("Reference")?, "External fit spline is unsupported");
    let count = o.int("FitPointCount")?;
    ensure!(
        (2..=65).contains(&count),
        "Unsupported fit point count {count}"
    );
    Ok(count)
}
pub(super) fn normalize_fit(ids: &mut Vec<usize>, closed: bool) -> Result<()> {
    if closed && ids.len() > 1 && ids.first() == ids.last() {
        ids.pop();
    }
    let min = if closed { 3 } else { 2 };
    ensure!(
        (min..=64).contains(&ids.len()) && ids.iter().collect::<HashSet<_>>().len() == ids.len(),
        "Invalid native fit point list"
    );
    Ok(())
}
pub(super) fn read_controls(splines: &[Obj], vertices: &[Obj]) -> Result<Vec<ControlSpec>> {
    splines
        .iter()
        .map(|o| {
            ensure!(
                !o.flag("Reference")?,
                "External control spline is unsupported"
            );
            let polygon = control::Polygon::read(o, 64)?;
            let controls = polygon
                .points
                .iter()
                .map(|p| locate(vertices, p))
                .collect::<Result<Vec<_>>>()?;
            if !polygon.closed {
                ensure!(
                    pair(o, vertices, "StartSketchPoint", "EndSketchPoint")?
                        == [controls[0], controls[controls.len() - 1]],
                    "Control spline endpoints are not shared"
                );
            }
            Ok(ControlSpec::from_native(
                controls,
                polygon.closed,
                polygon.construction,
            ))
        })
        .collect()
}
impl FitSpline {
    fn normalized(&self, spatial: bool) -> Result<Vec<FitHandle>> {
        fit_split::normalize_handles(
            self.handles.clone(),
            self.points.len(),
            spatial,
            self.method,
        )
    }
    pub(super) fn activate(&self, o: &Obj, x: &Ctx<'_>, spatial: bool) -> Result<()> {
        if self.handles.is_empty() {
            return Ok(());
        }
        let tg = x.a.obj("TransientGeometry")?;
        for h in self.normalized(spatial)? {
            let p = o.indexed("FitPoint", h.point as i32)?;
            fit_split::write_handle(&tg, o, &p, Some(&h), None)?;
        }
        Ok(())
    }
}
pub(super) fn verify_fits(
    actual: &[FitSpline],
    expected: &[FitSpline],
    spatial: bool,
) -> Result<()> {
    ensure!(
        actual.len() == expected.len(),
        "Native fit spline count changed"
    );
    for (a, b) in actual.iter().zip(expected) {
        ensure!(
            a.method == b.method
                && a.closed == b.closed
                && a.construction == b.construction
                && a.points == b.points,
            "Fit spline points, method or flags changed"
        );
        fit_split::verify_handles(&b.normalized(spatial)?, &a.handles)?;
    }
    Ok(())
}
pub(super) fn read_fit(o: &Obj, vertices: &[Obj], spatial: bool) -> Result<FitSpline> {
    let mut points = vec![];
    for j in 1..=fit_count(o)? {
        let p = o.indexed("FitPoint", j)?;
        points.push(locate(vertices, &p)?);
    }
    let closed = o.flag("Closed")?;
    normalize_fit(&mut points, closed)?;
    if !closed {
        ensure!(
            pair(o, vertices, "StartSketchPoint", "EndSketchPoint")?
                == [points[0], points[points.len() - 1]],
            "Native fit spline endpoints are not shared"
        );
    }
    let method = FitMethod::read(o)?;
    let objects = points
        .iter()
        .map(|i| vertices[i - 1].clone())
        .collect::<Vec<_>>();
    let handles = fit_split::read_handles(o, &objects, spatial, method)?;
    if !handles.is_empty() {
        fit_split::check_handle_geometry(o, &objects, spatial, closed, &handles)?;
    }
    Ok(FitSpline {
        points,
        handles,
        closed,
        method,
        construction: o.flag("Construction")?,
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn fit_duplicates_respect_orientation_and_seam() {
        let f = |points, closed| FitSpline {
            points,
            handles: vec![],
            closed,
            method: FitMethod::Sweet,
            construction: false,
        };
        for closed in [false, true] {
            let base = f(vec![1, 2, 3, 4], closed);
            for mut ids in [vec![1, 2, 3, 4], vec![4, 3, 2, 1]] {
                for shift in 0..4 {
                    assert_eq!(
                        base.duplicate(&f(ids.clone(), closed)),
                        closed || shift == 0
                    );
                    ids.rotate_left(1);
                }
            }
            assert!(!base.duplicate(&f(vec![1, 3, 2, 4], closed)));
            assert!(!base.duplicate(&f(vec![1, 2, 3, 4], !closed)));
        }
    }
}

#[cfg(test)]
mod control_tests {
    use super::*;
    #[test]
    fn control_spec_round_trip() -> Result<()> {
        let legacy: ControlSpec = serde_json::from_value(json!([1, 2, 3]))?;
        let detailed: ControlSpec = serde_json::from_value(json!({"points":[1,2,3]}))?;
        assert_eq!(legacy, detailed);
        assert_eq!(json!(legacy), json!([1, 2, 3]));
        for closed in [false, true] {
            for construction in [false, true] {
                let spec = ControlSpec::from_native(vec![1, 2, 3], closed, construction);
                assert_eq!(spec.edges().count(), if closed { 3 } else { 2 });
                assert_eq!(legacy == spec, !closed && !construction);
                assert_eq!(serde_json::from_value::<ControlSpec>(json!(spec))?, spec);
            }
        }
        assert!(
            serde_json::from_value::<ControlSpec>(json!({"points":[1,2,3],"close":true})).is_err()
        );
        Ok(())
    }
    #[test]
    fn seam_rotation_is_a_duplicate_but_changes_native_indices() {
        let spec = |p| ControlSpec::from_native(p, true, false);
        let a = spec(vec![1, 2, 3, 4]);
        for arr in [vec![3, 4, 1, 2], vec![4, 3, 2, 1], vec![1, 4, 3, 2]] {
            assert!(same_path(a.points(), &arr, true));
            assert_ne!(a, spec(arr));
        }
        assert!(!same_path(a.points(), &[3, 4, 1, 2], false));
        assert!(!same_path(a.points(), &[1, 3, 2, 4], true));
    }
}
