//! A recessed seed has two diameters. Only the pilot can be edited here.
//! Keep the recess drivers out of the list of pattern parameters that is
//! written or recreated during a rebind.
use super::super::super::drill::Seat;
use super::*;
use crate::modeling::Recess;

const DRILLED: i32 = 21505;
const COUNTERSINK: i32 = 21506;
const COUNTERBORE: i32 = 21507;
const SPOTFACE: i32 = 21508;
const THROUGH_ALL: i32 = 20743;
pub(super) const FIXED_FIELDS: [&str; 6] = [
    "CBoreDiameter",
    "CBoreDepth",
    "CSinkDiameter",
    "CSinkAngle",
    "SpotFaceDiameter",
    "SpotFaceDepth",
];

#[derive(Serialize, Clone, Copy)]
pub(super) struct Profile {
    pub(super) kind: &'static str,
    pub(super) diameter_mm: f64,
    pub(super) outer_diameter_mm: f64,
    counterbore_depth_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    countersink_angle_deg: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    spotface_depth_mm: Option<f64>,
}
impl Profile {
    fn new(diameter_mm: f64, recess: Option<Recess>) -> Result<Self> {
        positive(diameter_mm)?;
        let mut profile = Self {
            kind: "drilled",
            diameter_mm,
            outer_diameter_mm: diameter_mm,
            counterbore_depth_mm: None,
            countersink_angle_deg: None,
            spotface_depth_mm: None,
        };
        if let Some(recess) = recess {
            match recess {
                Recess::Counterbore {
                    diameter_mm,
                    depth_mm,
                } => {
                    profile.kind = "counterbore";
                    profile.outer_diameter_mm = diameter_mm;
                    profile.counterbore_depth_mm = Some(depth_mm);
                }
                Recess::Countersink {
                    diameter_mm,
                    angle_deg,
                } => {
                    profile.kind = "countersink";
                    profile.outer_diameter_mm = diameter_mm;
                    profile.countersink_angle_deg = Some(angle_deg);
                }
                Recess::Spotface {
                    diameter_mm,
                    depth_mm,
                } => {
                    // The seat is cylindrical, but its native parameters and
                    // depth datum are distinct from a counterbore's.
                    profile.kind = "spotface";
                    profile.outer_diameter_mm = diameter_mm;
                    profile.spotface_depth_mm = Some(depth_mm);
                }
            }
            ensure!(
                profile.outer_diameter_mm > diameter_mm + EPS,
                "Bore diameter must be smaller than the fixed {} diameter",
                profile.kind
            );
            // Apply the assembly drilling bounds, including the cone depth
            // produced by this particular pilot and the included angle.
            Seat::new(&recess, diameter_mm, None)?;
        }
        Ok(profile)
    }
    pub(super) fn recessed(self) -> bool {
        self.counterbore_depth_mm.is_some()
            || self.countersink_angle_deg.is_some()
            || self.spotface_depth_mm.is_some()
    }
    pub(super) fn fixed_values(self, values: &mut Value) {
        if let Some(depth) = self.counterbore_depth_mm {
            values["CBoreDiameter"] = json!(self.outer_diameter_mm);
            values["CBoreDepth"] = json!(depth);
        } else if let Some(angle) = self.countersink_angle_deg {
            values["CSinkDiameter"] = json!(self.outer_diameter_mm);
            values["CSinkAngle"] = json!(angle);
        } else if let Some(depth) = self.spotface_depth_mm {
            values["SpotFaceDiameter"] = json!(self.outer_diameter_mm);
            values["SpotFaceDepth"] = json!(depth);
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
enum RecessKind {
    Counterbore,
    Countersink,
    Spotface,
}
impl RecessKind {
    fn from_hole_type(kind: i32) -> Result<Option<Self>> {
        match kind {
            DRILLED => Ok(None),
            COUNTERBORE => Ok(Some(Self::Counterbore)),
            COUNTERSINK => Ok(Some(Self::Countersink)),
            SPOTFACE => Ok(Some(Self::Spotface)),
            _ => bail!("Use a drilled, counterbored, countersunk or spotfaced hole seed"),
        }
    }
    fn fields(self) -> (&'static str, &'static str, Units) {
        match self {
            Self::Counterbore => ("CBoreDiameter", "CBoreDepth", Units::Length),
            Self::Countersink => ("CSinkDiameter", "CSinkAngle", Units::Angle),
            Self::Spotface => ("SpotFaceDiameter", "SpotFaceDepth", Units::Length),
        }
    }
    fn dimensions(self, diameter_mm: f64, measure: f64) -> Recess {
        match self {
            Self::Counterbore => Recess::Counterbore {
                diameter_mm,
                depth_mm: measure,
            },
            Self::Countersink => Recess::Countersink {
                diameter_mm,
                angle_deg: measure,
            },
            Self::Spotface => Recess::Spotface {
                diameter_mm,
                depth_mm: measure,
            },
        }
    }
}

struct RecessDrivers {
    kind: RecessKind,
    outer: Driver,
    measure: Driver,
    direction: i32,
    axis: P3,
}
pub(super) struct Seed {
    pub(super) bore: Driver,
    pub(super) center: P3,
    point_key: String,
    recess: Option<RecessDrivers>,
}

pub(super) fn isolated_driver(d: &Driver) -> Result<()> {
    d.independent()?;
    ensure!(
        d.param.obj("Dependents")?.int("Count")? == 0,
        "{} drives another parameter",
        d.name
    );
    ensure!(
        (d.param.number("ModelValue")? - d.param.number("Value")?).abs() < 1e-8,
        "{} has a non-nominal model value",
        d.name
    );
    Ok(())
}

// A second array of the same hole would also resize when the bore changes.
// A nested array can consume the feature that is about to be recreated.
fn check_consumers(c: &Obj, sketch: &Obj, hole: &Obj, pattern: &Obj) -> Result<()> {
    let dependencies = sketch.obj("Dependents")?;
    for i in 1..=dependencies.int("Count")? {
        let item = dependencies.item(i)?;
        ensure!(
            item.same(pattern)? || same_parent(&item, hole)?,
            "The recessed hole placement sketch is shared"
        );
    }
    check_external_patterns(c, hole, pattern)
}
fn check_external_patterns(c: &Obj, hole: &Obj, pattern: &Obj) -> Result<()> {
    let all = c.obj("Features")?;
    for kind in [
        "RectangularPatternFeatures",
        "CircularPatternFeatures",
        "SketchDrivenPatternFeatures",
    ] {
        let patterns = all.obj(kind)?;
        for i in 1..=patterns.int("Count")? {
            let other = patterns.item(i)?;
            if other.same(pattern)? {
                continue;
            }
            let owner = if kind == "SketchDrivenPatternFeatures" {
                other.obj("Definition")?
            } else {
                other.clone()
            };
            let parents = owner.obj("ParentFeatures")?;
            for j in 1..=parents.int("Count")? {
                let parent = parents.item(j)?;
                ensure!(
                    !same_parent(&parent, hole)? && !same_parent(&parent, pattern)?,
                    "Another pattern {} uses this seed or pattern",
                    other.text("Name")?
                );
            }
        }
    }
    Ok(())
}

impl RecessDrivers {
    fn read(x: &Ctx<'_>, hole: &Obj, pattern: &Obj, point: &Obj, kind: RecessKind) -> Result<Self> {
        ensure!(
            x.c.obj("ModelStates")?.int("Count")? == 1,
            "Use a single-model-state IAM for recessed hole patterns"
        );
        ensure!(
            hole.int("ExtentType")? == THROUGH_ALL
                && hole.obj("PlacementDefinition")?.int("Type")? == 83966720
                && !hole.flag("IsOwnedByFeature")?,
            "Expected an independent sketch-placed recessed through hole"
        );
        let direction = hole.obj("Extent")?.int("Direction")?;
        ensure!(
            matches!(direction, 20993 | 20994),
            "Use a one-sided recessed through hole"
        );
        let sketch = hole.obj("Sketch")?;
        ensure!(
            point.obj("Parent")?.same(&sketch)?
                && x.c
                    .obj("Sketches")?
                    .item(sketch.text("Name")?.as_str())?
                    .same(&sketch)?
                && !point.flag("Reference")?
                && point.obj("AttachedEntities")?.int("Count")? == 0,
            "Use an isolated native assembly sketch point"
        );
        if point.obj("Constraints")?.int("Count")? != 0 {
            ground(point)?;
        }
        check_consumers(x.c, &sketch, hole, pattern)?;
        let world = |uv| -> Result<P3> {
            xyz(&sketch.make("SketchToModelSpace", vec![x.p2(uv)?.as_arg()])?)
        };
        let origin = world([0., 0.])?;
        let normal = unit(cross(
            sub(world([1., 0.])?, origin),
            sub(world([0., 1.])?, origin),
        ))?;
        // Only relative direction matters for checking coplanar arrays.
        let axis = if direction == 20993 {
            normal
        } else {
            mul(normal, -1.)
        };
        let (diameter, size, units) = kind.fields();
        let outer = Driver::read(hole, diameter, Units::Length, None)?;
        let measure = Driver::read(hole, size, units, None)?;
        isolated_driver(&outer)?;
        isolated_driver(&measure)?;
        Ok(Self {
            kind,
            outer,
            measure,
            direction,
            axis,
        })
    }
}

impl Seed {
    pub(super) fn read(x: &Ctx<'_>, hole: &Obj, pattern: &Obj, pilot: Option<f64>) -> Result<Self> {
        let kind = RecessKind::from_hole_type(hole.int("HoleType")?)?;
        ensure!(
            !hole.flag("Tapped")? && !hole.flag("IsClearanceHole")?,
            "Use a hole seed without threads or clearance settings"
        );
        let points = hole.obj("HoleCenterPoints")?;
        ensure!(points.int("Count")? == 1, "Use a single hole center");
        let point = points.item(1)?;
        let bore = Driver::read(hole, "HoleDiameter", Units::Length, pilot)?;
        let recess = if let Some(kind) = kind {
            isolated_driver(&bore)?;
            Some(RecessDrivers::read(x, hole, pattern, &point, kind)?)
        } else {
            if (bore.next - bore.current).abs() > 1e-9 {
                check_external_patterns(x.c, hole, pattern)?;
            }
            // Spacing must use the real opening, including on the old and
            // replacement seeds. Do not predict edits at tolerance limits.
            ensure!(
                (bore.param.number("ModelValue")? * 10. - bore.current).abs() < 1e-7,
                "Use nominal hole dimensions for pattern clearance"
            );
            None
        };
        let seed = Self {
            bore,
            center: xyz(&point.obj("Geometry3d")?)?,
            point_key: key(&point)?,
            recess,
        };
        seed.profile(false)?;
        seed.profile(true)?;
        Ok(seed)
    }
    pub(super) fn recessed(&self) -> bool {
        self.recess.is_some()
    }
    pub(super) fn same_kind(&self, other: &Self) -> bool {
        self.recess.as_ref().map(|r| r.kind) == other.recess.as_ref().map(|r| r.kind)
    }
    /// Signed normal used for same-direction and in-plane distance checks.
    pub(super) fn axis(&self) -> Option<P3> {
        self.recess.as_ref().map(|r| r.axis)
    }
    pub(super) fn profile(&self, proposed: bool) -> Result<Profile> {
        Profile::new(
            if proposed {
                self.bore.next
            } else {
                self.bore.current
            },
            self.recess
                .as_ref()
                .map(|r| r.kind.dimensions(r.outer.current, r.measure.current)),
        )
    }
    pub(super) fn identities(&self, ids: &mut Value) -> Result<()> {
        ids["center"] = json!(self.point_key);
        if let Some(r) = &self.recess {
            for d in [&r.outer, &r.measure] {
                ids[d.name] = json!(key(&d.param)?);
            }
            ids["extent_direction"] = json!(r.direction);
        }
        Ok(())
    }
    pub(super) fn fixed_parameters(&self, params: &mut Value) -> Result<()> {
        if let Some(r) = &self.recess {
            for d in [&r.outer, &r.measure] {
                params[d.name] = json!({"name":d.param.text("Name")?,"expression":d.expression,"value":d.current});
            }
        }
        Ok(())
    }
    pub(super) fn centers(
        &self,
        poses: &[Pose3],
        suppressed: &[usize],
        profile: Profile,
    ) -> Result<Vec<P3>> {
        if let Some(axis) = self.axis() {
            return recessed_centers(
                self.center,
                axis,
                poses,
                suppressed,
                profile.outer_diameter_mm,
            );
        }
        centers(self.center, poses, suppressed, profile.diameter_mm)
    }
    pub(super) fn check_retained(&self, next: &Self, points: &[P3]) -> Result<()> {
        if let (Some(old), Some(new)) = (&self.recess, &next.recess) {
            ensure!(
                select::distance(old.axis, new.axis) < 1e-8
                    && dot(old.axis, sub(self.center, next.center)).abs() < EPS,
                "Both recessed seeds must be coplanar and face the same direction"
            );
            retained_clearance(self.center, old.outer.current, new.outer.current, points)?;
        }
        Ok(())
    }
}

fn recessed_centers(
    origin: P3,
    axis: P3,
    poses: &[Pose3],
    suppressed: &[usize],
    outer: f64,
) -> Result<Vec<P3>> {
    mask(suppressed, poses.len())?;
    // Rebuilding creates every copy before suppression is reapplied. Check
    // every station, including the temporary intermediate unsuppressed array.
    let points = centers(origin, poses, &[], outer)?;
    for (p, pose) in points.iter().zip(poses) {
        ensure!(
            dot(axis, sub(*p, origin)).abs() < EPS
                && select::distance(axis, pose.rotate(axis)) < 1e-8,
            "Expected all recessed holes on the same plane and in the same direction"
        );
    }
    Ok(points)
}
fn retained_clearance(center: P3, old: f64, new: f64, points: &[P3]) -> Result<()> {
    for (i, &point) in points.iter().enumerate() {
        ensure!(
            select::distance(center, point) > (old + new) * 0.5 + EPS,
            "Recessed hole station {} touches or overlaps the retained original seed",
            i + 1
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    const X: P3 = [1., 0., 0.];
    const Y: P3 = [0., 1., 0.];
    const Z: P3 = [0., 0., 1.];
    const O: P3 = [0.; 3];

    #[test]
    fn fixed_recess_is_independent_of_the_pilot() -> Result<()> {
        let plain = Profile::new(5., None)?;
        assert!(!plain.recessed());
        assert_eq!(
            json!(plain),
            json!({"kind":"drilled","diameter_mm":5.,
            "outer_diameter_mm":5.,"counterbore_depth_mm":null})
        );
        let mut values = json!({});
        plain.fixed_values(&mut values);
        assert_eq!(values, json!({}));
        for diameter in [5., 6.] {
            let cb = Profile::new(diameter, Some(RecessKind::Counterbore.dimensions(9., 3.)))?;
            cb.fixed_values(&mut values);
            assert_eq!(values, json!({"CBoreDiameter":9.,"CBoreDepth":3.}));
            assert_eq!(
                json!(cb),
                json!({"kind":"counterbore","diameter_mm":diameter,
                "outer_diameter_mm":9.,"counterbore_depth_mm":3.})
            );
        }
        for pilot in [0., 9. - EPS / 2., 9., 10., f64::INFINITY] {
            assert!(Profile::new(pilot, Some(RecessKind::Counterbore.dimensions(9., 3.))).is_err());
        }
        for dims in [
            (9., 0.),
            (9., f64::NAN),
            (9., 100001.),
            (0., 3.),
            (f64::INFINITY, 3.),
        ] {
            assert!(
                Profile::new(5., Some(RecessKind::Counterbore.dimensions(dims.0, dims.1))).is_err()
            );
        }
        Ok(())
    }

    #[test]
    fn countersink_keeps_outer_diameter_and_included_angle_as_pilot_changes() -> Result<()> {
        for (pilot, outer, included, depth) in [
            (5., 9., 90., 2.),
            (6., 9., 90., 1.5),
            (4., 8., 100., 1.67819926235456),
        ] {
            let kind = RecessKind::from_hole_type(21506)?.context("Expected a countersink")?;
            let (diameter, angle, units) = kind.fields();
            assert_eq!((diameter, angle), ("CSinkDiameter", "CSinkAngle"));
            assert!(matches!(units, Units::Angle));
            let seat = kind.dimensions(outer, included);
            assert!((Seat::new(&seat, pilot, None)?.depth - depth).abs() < 1e-10);
            let profile = Profile::new(pilot, Some(seat))?;
            assert!(profile.recessed());
            assert_eq!(
                json!(profile),
                json!({"kind":"countersink","diameter_mm":pilot,
                "outer_diameter_mm":outer,"counterbore_depth_mm":null,"countersink_angle_deg":included})
            );
            let mut values = json!({});
            profile.fixed_values(&mut values);
            assert_eq!(values, json!({"CSinkDiameter":outer,"CSinkAngle":included}));
        }
        Ok(())
    }

    #[test]
    fn reject_invalid_countersink_angles_and_unmeasurable_cones() {
        let profile = |pilot, outer, angle| {
            Profile::new(
                pilot,
                Some(RecessKind::Countersink.dimensions(outer, angle)),
            )
        };
        for angle in [-90., 0., 180., 181., f64::NAN, f64::INFINITY] {
            assert!(profile(5., 9., angle).is_err());
        }
        // Valid mathematical angles can still make the axial depth unsafe.
        assert!(profile(5., 100., 0.01).is_err());
        assert!(profile(5., 9., 179.999999).is_err());
        for pilot in [0., 9. - EPS / 2., 9., 10., f64::NAN] {
            assert!(profile(pilot, 9., 90.).is_err());
        }
        assert!(profile(5., 9., 82.).is_ok());
    }

    #[test]
    fn spotface_uses_its_own_native_length_parameters_when_resizing_the_pilot() -> Result<()> {
        let kind = RecessKind::from_hole_type(21508)?.context("Expected a spotface")?;
        let (outer, depth, units) = kind.fields();
        assert_eq!((outer, depth), ("SpotFaceDiameter", "SpotFaceDepth"));
        assert!(matches!(units, Units::Length));
        for pilot in [5., 6.] {
            let profile = Profile::new(pilot, Some(kind.dimensions(9., 1.5)))?;
            assert!(profile.recessed());
            assert_eq!(
                json!(profile),
                json!({"kind":"spotface","diameter_mm":pilot,
                "outer_diameter_mm":9.,"counterbore_depth_mm":null,"spotface_depth_mm":1.5})
            );
            let mut values = json!({});
            profile.fixed_values(&mut values);
            assert_eq!(values, json!({"SpotFaceDiameter":9.,"SpotFaceDepth":1.5}));
        }
        Ok(())
    }

    #[test]
    fn spotface_rejects_invalid_depth_or_diameter_and_checks_the_outer_opening() -> Result<()> {
        let spotface = |pilot, outer, depth| {
            Profile::new(pilot, Some(RecessKind::Spotface.dimensions(outer, depth)))
        };
        for depth in [-1., 0., 100001., f64::INFINITY, f64::NAN] {
            assert!(spotface(5., 9., depth).is_err());
        }
        for pilot in [0., 9. - EPS / 2., 9., 10., f64::NAN] {
            assert!(spotface(pilot, 9., 1.5).is_err());
        }
        for outer in [0., 5., f64::INFINITY, f64::NAN] {
            assert!(spotface(5., outer, 1.5).is_err());
        }
        let guide = grid(X, Y, &[3., 8.])?;
        let p = spotface(5., 9., 1.5)?;
        assert!(centers(O, &guide, &[], p.diameter_mm).is_ok());
        assert!(recessed_centers(O, Z, &guide, &[2], p.outer_diameter_mm).is_err());
        let other = spotface(4., 8., 1.)?;
        assert!(
            retained_clearance(
                O,
                p.outer_diameter_mm,
                other.outer_diameter_mm,
                &[[8.5, 0., 0.]]
            )
            .is_err()
        );
        retained_clearance(
            O,
            p.outer_diameter_mm,
            other.outer_diameter_mm,
            &[[9., 0., 0.]],
        )?;
        Ok(())
    }

    #[test]
    fn native_recess_types_and_immutable_roles_are_distinct() -> Result<()> {
        assert!(RecessKind::from_hole_type(DRILLED)?.is_none());
        assert!(RecessKind::from_hole_type(21509).is_err());
        assert!(RecessKind::from_hole_type(21506)? != RecessKind::from_hole_type(21507)?);
        assert!(RecessKind::from_hole_type(21508)? != RecessKind::from_hole_type(21506)?);
        assert!(RecessKind::from_hole_type(21508)? != RecessKind::from_hole_type(21507)?);
        let mut names = BTreeSet::new();
        for kind in [
            RecessKind::Counterbore,
            RecessKind::Countersink,
            RecessKind::Spotface,
        ] {
            let (diameter, measure, _) = kind.fields();
            assert!(names.insert(diameter) && names.insert(measure));
        }
        assert_eq!(names, BTreeSet::from(FIXED_FIELDS));
        Ok(())
    }

    #[test]
    fn outer_diameter_applies_even_before_suppression() -> Result<()> {
        for spacing in [7., 9.] {
            let poses = grid(X, Y, &[3., spacing])?;
            assert!(centers(O, &poses, &[], 5.).is_ok());
            assert!(recessed_centers(O, Z, &poses, &[2], 9.).is_err());
        }
        let poses = grid(X, Y, &[3., 20., 3., 13.])?;
        let points = recessed_centers([120., 15., 0.], Z, &poses, &[2, 7], 9.)?;
        assert_eq!(points[8], [160., 41., 0.]);
        assert!(recessed_centers(O, Z, &poses, &[1], 9.).is_err());
        assert!(recessed_centers(O, Z, &grid(Z, X, &[2., 20.])?, &[], 9.).is_err());
        let pose = ring(O, X, &[2., 180.])?;
        assert!(recessed_centers([0., 20., 0.], Z, &pose, &[], 9.).is_err());
        Ok(())
    }

    #[test]
    fn replacement_must_leave_room_for_the_retained_seed() -> Result<()> {
        let poses = grid(X, Y, &[3., 20., 3., 13.])?;
        let points = recessed_centers([120., 60., 0.], Z, &poses, &[2, 5], 8.)?;
        retained_clearance([120., 15., 0.], 9., 8., &points)?;
        assert!(retained_clearance([120., 51.5, 0.], 9., 8., &points).is_err());
        assert!(retained_clearance([140., 63., 0.], 9., 8., &points).is_err());
        Ok(())
    }
}
