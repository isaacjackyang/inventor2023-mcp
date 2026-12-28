//! Assembly machining in a user-defined coordinate system. The same profile
//! drives the mesh preview and the native sketch.
use super::*;
use crate::profile::regions::Plan;
use cage::cross;
use select::{dot, unit};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};
mod bore;
mod taper_cut;
pub use taper_cut::{TaperHole, taper_hole_profile};
mod drill;
mod engagement;
mod envelope;
mod face;
mod near;
pub use face::{AssemblyCutFaces, assembly_cut_faces};
mod native;
pub use native::edit::{
    CutCurves, CutEdit, CutEditPlan, HoleGroupSync, HoleGroupSyncPlan, HoleGroupsEdit,
    HoleGroupsPlan, assembly_cut_curves, assembly_cut_edit, assembly_cut_edit_plan,
    assembly_cut_edit_trial, assembly_hole_group_sync, assembly_hole_group_sync_plan,
    assembly_hole_group_sync_trial, assembly_hole_groups, assembly_hole_groups_plan,
    assembly_hole_groups_trial,
};
pub(in crate::modeling) use native::edit::{linked_plastic_length, linked_plastic_value};
pub use native::finish::*;
pub use native::pattern_edit::{
    GuidePath, HoleClearance, LocatorPlan, PathFrames, PatternEdit, PatternReview,
    assembly_hole_clearance, assembly_locator_plan, assembly_path_frames, assembly_pattern_edit,
    assembly_pattern_edit_plan, assembly_pattern_edit_trial,
};
pub use native::threads::{
    AssemblyThread, AssemblyThreadPlan, assembly_thread, assembly_thread_plan,
    assembly_thread_trial,
};
mod contact;
mod occurrence;
mod thread_fit;
pub use contact::*;
mod travel;
use occurrence::OccPath;
pub use thread_fit::{ThreadEngagement, thread_engagement};
mod pattern;
mod plane;
mod route;
use drill::{Cap, Drill};
pub use native::audit::{AssemblySweepAudit, assembly_sweep_audit};
pub use native::variant::*;
pub use native::{assembly_cut, assembly_cut_trial};
pub use pattern::{AssemblyCutLayout, assembly_cut_layout};
pub use plane::{AssemblyCutPlanes, assembly_cut_planes};

request!(AssemblyCutPlan {
    source: AssemblySource,
    cut: Machining,
    /// Replay a previous proxy_binding for this active IAM spatial sweep. Reject changes to the cut, ordered source curves, owners or guide. Does not enable unsupported native sweeps.
    expected_proxy_binding: Option<String>,
    /// Pass the previous proxy_refresh_key with its original cut to reread changed source poles from the same native curves. Replans only. Cannot combine with expected_proxy_binding.
    refresh_proxy_key: Option<String>
});
request!(AssemblyCut {
    document_id: String,
    cut: Machining,
    fingerprint: String,
    /// For assembly_cut_trial and assembly_cut only. Explicitly create only the native section sketch for a fully bound spatial path. Requires an isolated trial. No cut, selection or dialog.
    prepare_spatial_profile:Option<SpatialPreparation>
});
request!(SpatialPreparation {
    /// Exact new native section sketch name.
    sketch_name: String,
    /// Current proxy_binding from assembly_cut_plan, including any independent guide.
    expected_proxy_binding: String,
    /// Must be true. A section does not remove material or create a sweep.
    confirm_profile_only: bool
});

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Machining {
    name: String,
    /// Exact top-level part names or root-to-leaf name arrays from assembly_tree. Do not include the IAM filename.
    participants: Vec<OccPath>,
    /// Origin of the cutting plane in assembly coordinates.
    origin_mm: P3,
    /// Positive direction of material removal, perpendicular to x_direction.
    direction: P3,
    x_direction: P3,
    /// Full-diameter depth from the cutting plane. The optional drill tip extends beyond it. Omit depth_mm, to_face and to_plane for through-all.
    depth_mm: Option<f64>,
    /// Terminate on a trimmed occurrence face. Supply solution for curved faces. Incompatible with depth_mm.
    to_face: Option<face::FaceLimit>,
    /// Terminate on an origin plane, named native work plane or new fixed plane in assembly coordinates.
    to_plane: Option<plane::PlaneLimit>,
    profile: Footprint,
    /// Native associative feature pattern. The seed and all active elements share the profile.
    pattern: Option<pattern::Pattern>,
    /// Tessellation tolerance for preview. Defaults to 0.05 mm.
    chord_mm: Option<f64>,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
enum Footprint {
    /// Signed right-hand angle around the local X axis. Local Y is radial, nonnegative. 360 makes a full revolution.
    Revolve {
        loops_mm: Vec<Vec<P2>>,
        angle_deg: f64,
    },
    /// Normal sweep along a tangent chain in local YZ, starting at the origin along direction.
    Sweep {
        loops_mm: Vec<Vec<P2>>,
        segments: Vec<travel::Segment>,
    },
    /// Tangent 3D path from local +Z. Local XY is transported without twist. Omit depth and targets.
    SpatialSweep {
        sections: Vec<travel::spatial::Section>,
        segments: Vec<travel::spatial::Segment>,
        guide: Option<travel::spatial::Guide>,
        /// One native IAM sweep per leg, in a single transaction. Unguided, no pattern. Participants are determined independently for each stage.
        #[serde(skip_serializing_if = "Option::is_none")]
        split_features: Option<bool>,
        /// Use existing IAM sketch curves for the exact path and optional guide. Copy source and reference_hash from assembly_cut_curves for each segment. No new route sketches, split, approximation, occurrence proxy or pattern.
        #[serde(skip_serializing_if = "Option::is_none")]
        iam_sources: Option<Box<travel::spatial::IamSources>>,
        /// Explicit centerline error limit for a G1 arc approximation of an unguided bezier_3d chain. Requires split_features. Not a volume or surface tolerance.
        #[serde(skip_serializing_if = "Option::is_none")]
        biarc_tolerance_mm: Option<f64>,
    },
    Drill {
        centers_mm: Vec<P2>,
        /// Provide exactly one of diameter_mm, tap (straight or tapered), clearance.
        diameter_mm: Option<f64>,
        tap: Option<Box<bore::Tap>>,
        clearance: Option<Box<Clearance>>,
        /// Optional counterbore, spotface or countersink on the starting plane.
        recess: Option<Recess>,
        /// Included angle of a blind drill tip in degrees. Omit for a flat end.
        tip_deg: Option<f64>,
        /// Require axial material beyond the entire drill bottom in a single selected body per hole. Blind only.
        minimum_floor_mm: Option<f64>,
    },
    Polygon {
        vertices_mm: Vec<P2>,
    },
    /// Simple polygon loops in any order. Nesting alternates cut and retained material.
    Contours {
        loops_mm: Vec<Vec<P2>>,
    },
}
#[derive(Clone, Copy, Serialize)]
struct Frame {
    origin: P3,
    x: P3,
    y: P3,
    z: P3,
}
impl Frame {
    fn world(&self, p: P2) -> P3 {
        add(self.origin, add(mul(self.x, p[0]), mul(self.y, p[1])))
    }
    fn local(&self, p: P3) -> P3 {
        let d = sub(p, self.origin);
        [dot(d, self.x), dot(d, self.y), dot(d, self.z)]
    }
}
struct Window {
    ring: Vec<P3>,
    x: (f64, f64),
    y: (f64, f64),
}
impl Window {
    fn new(mut ring: Vec<P3>) -> Result<Self> {
        let n = ring.len();
        ensure!(
            (3..=128).contains(&n),
            "Use 3-128 ordered vertices without a repeated closing point"
        );
        if side(ring[0], ring[1], ring[2]) < 0. {
            ring.reverse();
        }
        for i in 0..n {
            let j = (i + 1) % n;
            // All non-adjacent vertices must be strictly left of every edge.
            // Unlike a local turn test, this rejects winding stars too.
            for k in 0..n {
                ensure!(
                    k == i || k == j || side(ring[i], ring[j], ring[k]) > 1e-10,
                    "Use a strictly convex polygon with distinct non-collinear vertices"
                );
            }
        }
        let extent = |axis: usize| {
            ring.iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| {
                    (a.min(p[axis]), b.max(p[axis]))
                })
        };
        Ok(Self {
            x: extent(0),
            y: extent(1),
            ring,
        })
    }
    fn circle([x, y]: P2, r: f64) -> Result<Self> {
        Self::new(
            (0..128)
                .map(|i| {
                    let a = std::f64::consts::TAU * (i as f64) / 128.;
                    [x + r * a.cos(), y + r * a.sin(), 0.]
                })
                .collect(),
        )
    }
    // Integrate the solid indicator from zero to depth in the local frame.
    // Each oriented face contributes sign * clamp(z, 0, depth) over its
    // intersection with the convex footprint. Includes partial and blind cuts.
    fn removed(&self, part: &Surface, depth: Option<f64>) -> f64 {
        self.integrate(part, depth.map(Cap::Flat))
    }
    fn integrate(&self, part: &Surface, cap: Option<Cap>) -> f64 {
        self.layer(part, 0., cap)
    }
    // Cap is relative to the start of the layer, including for drill points.
    fn layer(&self, part: &Surface, base: f64, cap: Option<Cap>) -> f64 {
        let mut sum = Sum::default();
        let mut poly = Vec::new();
        let mut tmp = Vec::new();
        for f in &part.faces {
            if f.x.0 >= self.x.1 {
                break;
            }
            if f.x.1 <= self.x.0 || f.y.1 <= self.y.0 || f.y.0 >= self.y.1 {
                continue;
            }
            clip(&f.t, &mut poly, |p| p[2] - base);
            let mut start = self.ring[self.ring.len() - 1];
            for &end in &self.ring {
                if poly.len() < 3 {
                    break;
                }
                clip(&poly, &mut tmp, |p| side(start, end, p));
                std::mem::swap(&mut poly, &mut tmp);
                start = end;
            }
            let mut v = linear_integral(&poly, |p| p[2] - base);
            if let Some(h) = cap {
                let excess = |p: P3| p[2] - base - h.height(p);
                clip(&poly, &mut tmp, excess);
                v -= linear_integral(&tmp, excess);
            }
            sum.add(f.sign * v);
        }
        sum.value
    }
}

#[derive(Default)]
struct Contribution {
    cut: [f64; 2],
    extra: [f64; 2],
    tip: [f64; 2],
    contained: bool,
    stock: f64,
}
enum Aperture {
    Drill(Box<Drill>),
    Region(Vec<(Window, f64)>),
}
impl Aperture {
    fn measure(&self, surface: &Surface, mesh: &Facets, depth: Option<Cap>) -> Contribution {
        match self {
            Self::Drill(drill) => drill.measure(surface, mesh, depth),
            Self::Region(pieces) => {
                let mut total = Sum::default();
                for (tri, sign) in pieces {
                    total.add(sign * tri.integrate(surface, depth));
                }
                Contribution {
                    cut: [total.value; 2],
                    ..Default::default()
                }
            }
        }
    }
}
fn region_windows(plan: &Plan, frame: &Frame) -> Result<Vec<Aperture>> {
    let mut apertures = vec![];
    for &outer in &plan.outer {
        let mut pieces = vec![];
        for i in std::iter::once(outer).chain(plan.children(outer)) {
            let sign = if i == outer { 1. } else { -1. };
            let ring = &plan.rings[i].points;
            for &p in ring {
                check::coord(frame.world(p))?;
            }
            let pts = ring.iter().map(|&[x, y]| [x, y, 0.]).collect::<Vec<_>>();
            if pts.len() <= 128
                && (0..pts.len()).all(|j| {
                    side(pts[j], pts[(j + 1) % pts.len()], pts[(j + 2) % pts.len()]) > 1e-10
                })
            {
                pieces.push((Window::new(pts)?, sign));
                continue;
            }
            // The signed triangle fan has winding number one inside the ring
            // and zero outside. Internal diagonals cancel even at concavities.
            for pair in pts[1..].windows(2) {
                let det = side(pts[0], pair[0], pair[1]);
                if det.abs() > 1e-10 {
                    pieces.push((
                        Window::new(vec![pts[0], pair[0], pair[1]])?,
                        sign * det.signum(),
                    ));
                }
            }
        }
        ensure!(!pieces.is_empty(), "No measurable region");
        apertures.push(Aperture::Region(pieces));
    }
    Ok(apertures)
}
struct Tool {
    pipe: Option<taper_cut::Shape>,
    pipe_limit: Option<f64>,
    bore: Option<bore::Bore>,
    frame: Frame,
    // Each drill uses an inscribed and a circumscribed regular polygon.
    windows: Vec<Aperture>,
    plan: Option<Plan>,
    copies: pattern::Copies,
    depth: Option<f64>,
    termination: Option<face::Termination>,
    near: Option<Box<near::Section>>,
    chord: f64,
    travel: Option<travel::Travel>,
}
impl Machining {
    #[cfg(test)]
    fn tool(&self) -> Result<Tool> {
        self.prepare(None, false)
    }
    fn prepare(&self, c: Option<&Obj>, active: bool) -> Result<Tool> {
        check::label(&self.name)?;
        ensure!(
            (1..=256).contains(&self.participants.len()),
            "Specify 1-256 participants"
        );
        let mut seen = HashSet::new();
        for name in &self.participants {
            name.validate()?;
            ensure!(seen.insert(name), "Duplicate participant");
        }
        check::coord(self.origin_mm)?;
        check::vector(self.direction)?;
        check::vector(self.x_direction)?;
        let z = unit(self.direction)?;
        let x = unit(self.x_direction)?;
        ensure!(
            dot(x, z).abs() <= 1e-8,
            "x_direction must be perpendicular to direction"
        );
        let y = unit(cross(z, x))?;
        let frame = Frame {
            origin: self.origin_mm,
            x: cross(y, z),
            y,
            z,
        };
        if let Some(d) = self.depth_mm {
            positive(d)?;
        }
        if matches!(
            self.profile,
            Footprint::Revolve { .. } | Footprint::Sweep { .. } | Footprint::SpatialSweep { .. }
        ) {
            ensure!(
                self.depth_mm.is_none() && self.to_face.is_none() && self.to_plane.is_none(),
                "Revolve and sweep define their own extent"
            );
        }
        let mut termination = match (&self.to_face, &self.to_plane, self.depth_mm) {
            (None, None, _) => None,
            (Some(limit), None, None) => {
                Some(limit.resolve(c.context("No assembly for face lookup")?, &frame)?)
            }
            (None, Some(limit), None) => Some(limit.resolve(c, active, &frame)?),
            _ => bail!("Use only one of depth_mm, to_face and to_plane"),
        };
        let depth = match termination.as_ref().and_then(|t| t.cap) {
            Some(Cap::Flat(h)) => Some(h),
            _ => self.depth_mm,
        };
        let chord = quality::chord(self.chord_mm.or(Some(0.05)))?;
        let mut copies = pattern::Copies::new(self)?;
        if let Some(points) = &copies.locators {
            for &p in points {
                check::coord(frame.world(p))?;
            }
        }
        let mut bore = None;
        let mut pipe = None;
        let mut pipe_limit = None;
        let mut windows = vec![];
        let mut plan = None;
        let mut travel = None;
        match &self.profile {
            Footprint::Revolve { loops_mm, .. } | Footprint::Sweep { loops_mm, .. } => {
                let profile = Plan::new(loops_mm)?;
                travel = Some(travel::Travel::prepare(
                    &self.profile,
                    &profile,
                    &frame,
                    &copies,
                    chord,
                )?);
                plan = Some(profile);
            }
            Footprint::SpatialSweep {
                sections,
                segments,
                guide,
                split_features,
                iam_sources,
                biarc_tolerance_mm,
            } => {
                let split = split_features.unwrap_or(false);
                ensure!(
                    !split || (guide.is_none() && self.pattern.is_none()),
                    "Split features require an unguided sweep without a pattern"
                );
                ensure!(
                    split || biarc_tolerance_mm.is_none(),
                    "A biarc tolerance requires split_features=true"
                );
                let prepare = |path: &[travel::spatial::Segment]| {
                    travel::spatial::prepare(sections, path, guide.as_ref(), &frame, &copies, chord)
                };
                let (mut shape, mut motion) = prepare(segments)?;
                if let Some(bindings) = iam_sources {
                    ensure!(
                        !split && self.pattern.is_none(),
                        "Use an exact, unpatterned single IAM sweep with iam_sources"
                    );
                    motion
                        .spatial
                        .as_mut()
                        .context("Missing spatial sweep")?
                        .bind(bindings)?;
                    motion.report["iam_sources"] = json!(bindings);
                }
                let fitted;
                let mut actual = segments.as_slice();
                if let Some(tol) = biarc_tolerance_mm {
                    let (chain, mut fit) = travel::spatial::fit(segments, *tol)?;
                    let original = motion;
                    fitted = chain;
                    actual = &fitted;
                    (shape, motion) = prepare(actual)?;
                    travel::spatial::record_fit(&mut motion, original, &mut fit)?;
                }
                if split {
                    travel::spatial::split(
                        &mut motion,
                        &self.name,
                        &frame,
                        actual,
                        |one, local| {
                            Ok(travel::spatial::prepare(
                                sections, one, None, local, &copies, chord,
                            )?
                            .1)
                        },
                    )?;
                }
                plan = Some(shape);
                travel = Some(motion);
            }
            Footprint::Drill {
                centers_mm,
                diameter_mm,
                tap,
                clearance,
                recess,
                tip_deg,
                minimum_floor_mm,
            } => {
                let resolved = bore::Bore::resolve(
                    *diameter_mm,
                    tap.as_deref(),
                    clearance.as_deref(),
                    c.filter(|_| active),
                )?;
                if termination.as_ref().is_some_and(|t| t.curved.is_some()) {
                    ensure!(
                        tap.is_none() && clearance.is_none(),
                        "Curved hole ends require an untapped drill without clearance metadata"
                    );
                }
                if resolved.taper.is_some() {
                    ensure!(
                        !matches!(
                            recess,
                            Some(Recess::Counterbore { .. } | Recess::Spotface { .. })
                        ),
                        "Tapered threads do not support counterbore or spotface"
                    );
                }
                let diameter_mm = &resolved.diameter_mm;
                ensure!(
                    (1..=64).contains(&centers_mm.len()),
                    "Use 1-64 drill centers"
                );
                let seat = recess
                    .as_ref()
                    .map(|r| drill::Seat::new(r, *diameter_mm, depth))
                    .transpose()?;
                let bottom = drill::Bottom::new(*diameter_mm, depth, *tip_deg, *minimum_floor_mm)
                    .context(
                    "A tip or minimum floor needs a distance or a perpendicular end plane",
                )?;
                let centers_mm = copies.centers(centers_mm)?;
                if let Some(t) = tap {
                    let shortest = if let Some(Cap::Plane { h, dx, dy }) =
                        termination.as_ref().and_then(|t| t.cap)
                    {
                        let radius = resolved.spacing_diameter_mm * 0.5;
                        let min = centers_mm
                            .iter()
                            .map(|p| h + dx * p[0] + dy * p[1] - radius * dx.hypot(dy))
                            .fold(f64::INFINITY, f64::min);
                        ensure!(
                            min > seat.map_or(0., |s| s.depth),
                            "Termination crosses the thread envelope"
                        );
                        Some(min)
                    } else {
                        depth
                    };
                    t.validate_depth(shortest, seat)?;
                    if let Some(row) = &resolved.taper {
                        pipe_limit = shortest;
                        if let Some(mode) = resolved.native_diameter_setting
                            && taper_cut::check_depth(row, shortest).is_ok()
                        {
                            pipe = Some(taper_cut::Shape::new(row, mode, seat)?);
                        }
                    }
                    ensure!(
                        seat.is_none_or(|s| s.width > resolved.spacing_diameter_mm + 1e-5),
                        "Recess must clear thread major diameter"
                    );
                }
                let width = seat.map_or(resolved.spacing_diameter_mm, |s| s.width);
                for (i, &p) in centers_mm.iter().enumerate() {
                    check::coord(p)?;
                    check::coord(frame.world(p))?;
                    ensure!(
                        centers_mm[..i]
                            .iter()
                            .all(|q| (q[0] - p[0]).hypot(q[1] - p[1]) > width + 1e-7),
                        "Holes may not overlap or touch"
                    );
                    windows.push(Aperture::Drill(Box::new(Drill::new(
                        p,
                        *diameter_mm,
                        seat,
                        bottom,
                        tap.as_ref().map(|_| resolved.spacing_diameter_mm),
                        pipe.as_ref(),
                    )?)));
                }
                bore = Some(resolved);
            }
            Footprint::Polygon { vertices_mm } => {
                plan = Some(Plan::new(std::slice::from_ref(vertices_mm))?)
            }
            Footprint::Contours { loops_mm } => plan = Some(Plan::new(loops_mm)?),
        }
        if let Some(areas) = &plan
            && travel.is_none()
        {
            windows = copies.regions(areas, &frame)?;
        }
        let count = travel.as_ref().map_or(windows.len(), travel::Travel::count);
        copies.per = count / copies.active().count();
        ensure!(
            copies.per > 0 && copies.per * copies.active().count() == count,
            "Unexpected pattern profile count"
        );
        if let Some(t) = &mut termination {
            t.check(&frame, &windows, chord)?;
        }
        let near = if self.to_face.as_ref().is_some_and(|t| t.nearest_section) {
            let t = termination.as_mut().context("Expected an end face")?;
            let section = near::Section::read(self, &frame, t)?;
            t.report["nearest_section"] = json!(section);
            Some(Box::new(section))
        } else {
            None
        };
        Ok(Tool {
            near,
            pipe,
            pipe_limit,
            bore,
            copies,
            frame,
            windows,
            plan,
            depth,
            termination,
            travel,
            chord,
        })
    }
}
struct Estimate {
    volume: f64,
    cuts: Vec<[f64; 2]>,
    recesses: Vec<[f64; 2]>,
    tips: Vec<[f64; 2]>,
    contained: Vec<bool>,
    stock: Vec<f64>,
}
impl Tool {
    // Reuse the solid intersection engine for each transported section.
    // The complete tool estimate is still required to check the full path.
    fn stage_intersections(&self, mesh: &Facets, totals: &mut [[f64; 2]]) -> Result<()> {
        if totals.is_empty() {
            return Ok(());
        }
        let mut local = Facets {
            pts: Vec::with_capacity(mesh.pts.len()),
            tris: mesh.tris.clone(),
            normals: mesh.normals.clone(),
        };
        for (stage, total) in self.stages().iter().zip(totals) {
            local.pts.clear();
            local
                .pts
                .extend(mesh.pts.iter().map(|&p| stage.frame.local(p)));
            let surface = Surface::project(&local, [0.; 3])?;
            let travel = stage.travel.as_ref().context("Unprepared split sweep")?;
            for pair in travel.estimate(&surface, &local)?.cuts {
                total[0] += pair[0];
                total[1] += pair[1];
            }
        }
        Ok(())
    }
    fn stages(&self) -> &[travel::spatial::Stage] {
        self.travel
            .as_ref()
            .and_then(|t| t.spatial.as_ref())
            .map_or(&[][..], |d| d.stages.as_slice())
    }
    fn count(&self) -> usize {
        self.travel
            .as_ref()
            .map_or(self.windows.len(), travel::Travel::count)
    }
    fn pipe_report(&self, report: &mut Value) {
        let Some(row) = self.bore.as_ref().and_then(|b| b.taper.as_ref()) else {
            return;
        };
        let seat = match self.windows.first() {
            Some(Aperture::Drill(d)) => d.seat,
            _ => None,
        };
        if let Some(shape) = &self.pipe {
            report["volume_basis"] = json!("native_taper_profile");
            report["taper_prediction"] = json!(shape);
            report["scope"] = json!(
                "Tapered tap in the active assembly diameter setting. Mesh intersections use polygonal bounds for the countersink, physical taper, shoulder, pilot and drill point. Recess depth and thread stock refer to the pilot intersection. See taper_prediction.entry for actual wall stations. Review assembly_cut_trial before writing."
            );
        } else {
            report["volume_basis"] = json!("reference_tap_drill");
            report["scope"] = json!(
                "No applicable active taper setting. The reference cylinder uses the table pilot diameter. Alternative entry profiles assume continuous material. For stock thickness and drill point use taper_hole_profile."
            );
            use bore::Diameter::*;
            let variants = [Minor, Pitch, Major, TapDrill].map(|m| {
                match taper_cut::Shape::new(row, m, seat) {
                    Ok(v) => json!(v),
                    Err(e) => json!({"model_diameter":m,"error":e.to_string()}),
                }
            });
            report["taper_choices"] = json!(variants);
        }
        if let Err(e) = taper_cut::check_depth(row, self.pipe_limit) {
            report["can_apply"] = json!(false);
            report["blocked_reason"] = json!(e.to_string());
        }
    }
    fn path_report(&self, report: &mut Value) {
        if let Some(path) = &self.travel {
            report["travel"] = path.report.clone();
            report["scope"] = json!(
                "Closed regions in the seed frame. Curve vertices in loops_world_mm are chord samples. Volume intervals include circular tool chord error against tessellated occurrence solids, not stock tessellation error. Near contacts may remain inconclusive. Only an active plan can be trialed or committed."
            );
        }
    }
    #[cfg(test)]
    fn measure(&self, mesh: Facets) -> Result<(f64, Vec<[f64; 2]>)> {
        let estimate = self.estimate(mesh)?;
        Ok((estimate.volume, estimate.cuts))
    }
    fn estimate(&self, mut mesh: Facets) -> Result<Estimate> {
        for p in &mut mesh.pts {
            *p = self.frame.local(*p);
        }
        let surface = Surface::project(&mesh, [0.; 3])?;
        if let Some(path) = &self.travel {
            return path.estimate(&surface, &mesh);
        }
        let mut per = vec![];
        let mut recesses = vec![];
        let mut tips = vec![];
        let mut contained = vec![];
        let mut stock = vec![];
        if let Some(env) = self.termination.as_ref().and_then(|t| t.curved.as_ref()) {
            env.check_work(surface.faces.len())?;
        }
        for (index, aperture) in self.windows.iter().enumerate() {
            let Contribution {
                cut: [low, high],
                extra,
                tip,
                contained: inside,
                stock: available,
            } = if let Some(env) = self.termination.as_ref().and_then(|t| t.curved.as_ref()) {
                env.measure(index, aperture, &surface, &mesh)
            } else {
                aperture.measure(
                    &surface,
                    &mesh,
                    self.termination
                        .as_ref()
                        .and_then(|t| t.cap)
                        .or_else(|| self.depth.map(Cap::Flat)),
                )
            };
            let eps = surface.volume * 1e-8 + 1e-7;
            ensure!(
                low.is_finite()
                    && high.is_finite()
                    && tip.iter().all(|v| v.is_finite())
                    && tip[0] >= -eps
                    && tip[1] + eps >= tip[0]
                    && tip[1] <= high + eps
                    && extra[0].is_finite()
                    && extra[1].is_finite()
                    && extra[0] <= extra[1] + eps
                    && extra[1] <= high + eps
                    && low >= -eps
                    && high <= surface.volume + eps
                    && high + eps >= low,
                "Inconsistent cut estimate, try finer tessellation"
            );
            tips.push([tip[0].max(0.), tip[1].max(tip[0]).max(0.)]);
            contained.push(inside);
            stock.push(available);
            recesses.push([extra[0], extra[1].max(extra[0])]);
            per.push([
                low.clamp(0., surface.volume),
                high.max(low).clamp(0., surface.volume),
            ]);
        }
        Ok(Estimate {
            volume: surface.volume,
            cuts: per,
            recesses,
            tips,
            contained,
            stock,
        })
    }
}

struct Preview {
    report: Value,
    before: BTreeMap<OccPath, f64>,
    nested: occurrence::NestedState,
    seed_names: BTreeSet<OccPath>,
    stage_names: Vec<BTreeSet<OccPath>>,
    copy_names: BTreeSet<OccPath>,
    tool: Tool,
}
fn volumes(o: &Obj) -> Result<f64> {
    let bodies = o.obj("SurfaceBodies")?;
    let mut volume = 0.;
    for i in 1..=bodies.int("Count")? {
        let b = bodies.item(i)?;
        if b.flag("IsSolid")? {
            volume += b.volume_cm3()? * 1000.;
        }
    }
    ensure!(
        volume.is_finite() && volume >= 0.,
        "Invalid native occurrence volume"
    );
    Ok(volume)
}

fn preview(c: &Obj, p: &Machining, active_id: Option<&str>) -> Result<Preview> {
    let tool = p.prepare(Some(c), active_id.is_some())?;
    let version = c.text("ModelGeometryVersion")?;
    let nodes = iam::occurrence_tree(c)?;
    ensure!(!nodes.is_empty(), "No occurrences");
    let nested = if active_id.is_some() {
        occurrence::nested_state(&nodes)?
    } else {
        BTreeMap::new()
    };
    let mut seen_paths = BTreeSet::new();
    let mut subassemblies = 0;
    let chosen = p.participants.iter().cloned().collect::<BTreeSet<_>>();
    let mut affected = BTreeSet::new();
    let mut seed_names = BTreeSet::new();
    let mut stage_names = vec![BTreeSet::new(); tool.stages().len()];
    let mut stage_uncertain = vec![];
    let mut stage_checks = 0usize;
    let mut copy_names = BTreeSet::new();
    let mut profile_totals = vec![[0., 0.]; tool.count()];
    let mut rows = vec![];
    let mut skipped = vec![];
    let mut excluded = vec![];
    let mut confirmed = vec![];
    let mut uncertain = vec![];
    let mut before = BTreeMap::new();
    let mut hits = vec![false; tool.count()];
    let recess_depth = match tool.windows.first() {
        Some(Aperture::Drill(d)) => d.seat.map(|s| s.depth),
        _ => None,
    };
    let bottom = match tool.windows.first() {
        Some(Aperture::Drill(d)) => d.bottom,
        _ => None,
    };
    let threaded = tool
        .bore
        .as_ref()
        .is_some_and(|b| b.thread.is_some() || b.taper.is_some());
    let mut continuous = vec![0_f64; hits.len()];
    let curved_drill = tool.bore.is_some()
        && tool
            .termination
            .as_ref()
            .is_some_and(|t| t.curved.is_some());
    let mut covered = vec![bottom.is_none() && !curved_drill; hits.len()];
    let mut recess_hits = vec![recess_depth.is_none(); hits.len()];
    let mut total = [0., 0.];
    let mut triangles = 0;
    for node in nodes {
        let o = node.obj;
        let name = OccPath(node.path);
        ensure!(
            seen_paths.insert(name.clone()),
            "Ambiguous occurrence path {name}"
        );
        let selected = chosen.contains(&name);
        ensure!(node.suppressed || !node.missing, "Missing reference {name}");
        if !node.part {
            ensure!(
                !selected,
                "Select an unsuppressed leaf part from assembly_tree, got {name}"
            );
            if !node.suppressed && o.int("DefinitionDocumentType")? == ASSEMBLY {
                subassemblies += 1;
            } else {
                skipped.push(name);
            }
            continue;
        }
        if active_id.is_some() && name.0.len() > 1 {
            ensure!(
                OccPath::native(&o)? == name,
                "Part context mismatch for {name}"
            );
        }
        let descriptor = o.obj("ReferencedDocumentDescriptor")?;
        ensure!(
            !descriptor.flag("ReferenceMissing")?,
            "Missing reference {name}"
        );
        let bodies = o.obj("SurfaceBodies")?;
        let mut stage_cuts = vec![[0.; 2]; if selected { stage_names.len() } else { 0 }];
        let mut mesh_mm3 = 0.;
        let mut per = vec![[0., 0.]; hits.len()];
        let mut recesses = vec![[0., 0.]; hits.len()];
        let mut tips = vec![[0., 0.]; hits.len()];
        let mut stock = vec![engagement::Stock::default(); hits.len()];
        let mut floor_bodies = vec![Vec::new(); hits.len()];
        for j in 1..=bodies.int("Count")? {
            let b = bodies.item(j)?;
            if !b.flag("IsSolid")? {
                continue;
            }
            let mesh = b.facets(tool.chord)?;
            triangles += mesh.tris.len();
            ensure!(
                triangles <= 1_000_000,
                "Over a million triangles. Increase chord_mm"
            );
            stage_checks += mesh.tris.len() * stage_cuts.len();
            ensure!(
                stage_checks <= 16_000_000,
                "Too many stage-triangle checks. Increase chord_mm"
            );
            tool.stage_intersections(&mesh, &mut stage_cuts)?;
            let estimate = tool
                .estimate(mesh)
                .with_context(|| format!("Estimate {name} body {j}"))?;
            mesh_mm3 += estimate.volume;
            for (s, v) in stock.iter_mut().zip(estimate.stock) {
                s.include(j, v);
            }
            for (bodies, inside) in floor_bodies.iter_mut().zip(estimate.contained) {
                if inside {
                    bodies.push(j);
                }
            }
            for (pair, add) in per
                .iter_mut()
                .zip(estimate.cuts)
                .chain(recesses.iter_mut().zip(estimate.recesses))
                .chain(tips.iter_mut().zip(estimate.tips))
            {
                pair[0] += add[0];
                pair[1] += add[1];
            }
        }
        for (stage, range) in stage_cuts.iter().enumerate() {
            let eps = (mesh_mm3 * 1e-9).max(1e-7);
            if range[0] > eps {
                stage_names[stage].insert(name.clone());
            } else if range[1] > eps {
                stage_uncertain.push(json!({"stage":stage+1,"occurrence":name}));
            }
        }
        let lower = per.iter().map(|r| r[0]).sum::<f64>().min(mesh_mm3);
        let upper = per.iter().map(|r| r[1]).sum::<f64>().min(mesh_mm3);
        if selected && lower > 1e-7 {
            ensure!(
                upper < mesh_mm3 - 1e-7,
                "Cut could consume the entire occurrence {name}"
            );
            affected.insert(name.clone());
            let (first, rest) = per.split_at(tool.copies.per);
            if first.iter().any(|v| v[0] > 1e-7) {
                seed_names.insert(name.clone());
            }
            if rest.iter().any(|v| v[0] > 1e-7) {
                copy_names.insert(name.clone());
            }
            for (sum, v) in profile_totals.iter_mut().zip(&per) {
                sum[0] += v[0];
                sum[1] += v[1];
            }
            for (best, actual) in continuous.iter_mut().zip(&stock) {
                *best = best.max(actual.continuous_mm);
            }
            for (ok, bodies) in covered.iter_mut().zip(&floor_bodies) {
                *ok |= !bodies.is_empty();
            }
            total[0] += lower;
            total[1] += upper;
            for (hit, v) in hits
                .iter_mut()
                .zip(&per)
                .chain(recess_hits.iter_mut().zip(&recesses))
            {
                *hit |= v[0] > 1e-7;
            }
        } else if !selected && upper > 1e-7 {
            excluded.push(name.clone());
            if lower > 1e-7 {
                confirmed.push(name.clone());
            } else {
                uncertain.push(name.clone());
            }
        }
        let native = volumes(&o)?;
        before.insert(name.clone(), native);
        rows.push(json!({"occurrence":name,"path":name.0,"file":descriptor.text("FullDocumentName")?,"participant":selected,
            "before_mm3":native,"mesh_mm3":mesh_mm3,"intersection_mm3":[lower,upper],"per_profile_mm3":per,"per_stage_mm3":(!stage_cuts.is_empty()).then_some(stage_cuts),"per_element_mm3":p.pattern.as_ref().map(|_|tool.copies.by_element(&per)),"recess_extra_mm3":recess_depth.map(|_|recesses),
            "thread_stock":threaded.then_some(stock),
            "tip_mm3":bottom.map(|_|tips),"bottom_contained_by_bodies":bottom.map(|_|floor_bodies)}));
    }
    ensure!(
        chosen.iter().all(|key| before.contains_key(key)),
        "Unknown participant path. Use exact root-to-leaf names from assembly_tree"
    );
    ensure!(
        c.text("ModelGeometryVersion")? == version,
        "Assembly changed during preview"
    );
    let missed = chosen.difference(&affected).collect::<Vec<_>>();
    let misses = hits
        .iter()
        .enumerate()
        .filter_map(|(i, v)| (!v).then_some(i + 1))
        .collect::<Vec<_>>();
    let missed_recesses = recess_hits
        .iter()
        .enumerate()
        .filter_map(|(i, v)| (!v).then_some(i + 1))
        .collect::<Vec<_>>();
    let valid = missed.is_empty() && misses.is_empty() && missed_recesses.is_empty();
    let unconfirmed = covered
        .iter()
        .enumerate()
        .filter_map(|(i, v)| (!v).then_some(i + 1))
        .collect::<Vec<_>>();
    let (thread_ok, thread_engagement) = tool
        .bore
        .as_ref()
        .and_then(|b| engagement::report(b, recess_depth.unwrap_or(0.), &continuous))
        .unwrap_or((true, Value::Null));
    let floor_ok = bottom.is_none_or(|b| b.floor.is_none()) || unconfirmed.is_empty();
    let face_ok = tool
        .termination
        .as_ref()
        .is_none_or(|t| t.covered || t.extend);
    let mut report = json!({"document_id":active_id,"geometry_version":version,"bore":tool.bore,"occurrences":rows,
        "subassemblies_traversed":subassemblies,"excluded_intersections":excluded,"excluded_confirmed":confirmed,"excluded_uncertain":uncertain,"unexamined_suppressed_or_nonparts":skipped,
        "missed_participants":missed,"missed_profiles":misses,"missed_recesses":missed_recesses,"recess_depth_mm":recess_depth,"cut":p,"chord_mm":tool.chord,
        "region_plan":tool.plan.as_ref().map(Plan::report),"cut_frame":[tool.frame.x,tool.frame.y,tool.frame.z],"triangles":triangles,
        "estimated_removed_mm3":total,"all_targets_hit":valid,"can_apply":active_id.is_some() && valid && floor_ok && face_ok && thread_ok,
        "thread_engagement":thread_engagement,
        "termination":tool.termination.as_ref().map(|t|&t.report),"extent_valid":face_ok,
        "tip_height_mm":bottom.map(|b|b.rise),"apex_depth_mm":bottom.map(|b|b.end()),
        "unconfirmed_bottoms":unconfirmed,"floor_requirement_met":bottom.and_then(|b|b.floor).map(|_|floor_ok),
        "scope":"Positive direction from the specified origin plane. Estimates refer to tessellated, closed part solids in root assembly coordinates, including nested occurrence proxies. Drill ranges use 128-sided inner and outer sections and do not bound CAD tessellation error. Bottom checks require the entire outer polygonal drill end and any requested axial allowance strictly inside one selected mesh body. Nonparticipants are excluded."});
    if let Some(env) = tool.termination.as_ref().and_then(|t| t.curved.as_ref()) {
        report["volume_basis"] = json!("trimmed_surface_envelope");
        report["scope"] = json!(
            "Positive ray intersections on a tessellated trimmed face. No extension beyond the face. Drill ranges cover inner/outer polygon approximation, not tessellation error. Trial verifies native volume per participant. For native drilled features each center needs a physical curved floor. The API may omit the end reference on drilled features."
        );
        if curved_drill {
            report["termination"]["missing_drill_floors"] = json!(unconfirmed);
            if !unconfirmed.is_empty() {
                report["can_apply"] = json!(false);
                report["blocked_reason"] = json!(
                    "No physical curved drill floor on the selected stock for one or more centers"
                );
            }
        }
        if tool.near.is_some() {
            report["scope"] = json!(
                "Static native near-side section. Exact extrusion or revolution, without a live ToFace link. The selected face is recorded on the feature. Rebuild after source or placement changes."
            );
        }
        if (env.preview_only() && tool.near.is_none()) || !face_ok {
            report["can_apply"] = json!(false);
            report["blocked_reason"] = json!(if !face_ok {
                "Incomplete forward face coverage or intersects start/recess"
            } else {
                "Nearest has multiple forward hits. Opt into to_face.nearest_section for supported static cuts or use preview only."
            });
        }
    }
    tool.path_report(&mut report);
    if !stage_names.is_empty() {
        let covered = stage_names
            .iter()
            .flatten()
            .cloned()
            .collect::<BTreeSet<_>>();
        let mut empty = vec![];
        for (i, parts) in stage_names.iter().enumerate() {
            report["travel"]["native_features"][i]["participants"] = json!(parts);
            if parts.is_empty() {
                empty.push(i + 1);
            }
        }
        if covered != chosen || !empty.is_empty() || !stage_uncertain.is_empty() {
            report["can_apply"] = json!(false);
            report["blocked_reason"] = json!(
                "Split stages need definite material intersections for each stage and each requested participant"
            );
        }
        report["empty_stages"] = json!(empty);
        report["uncertain_stages"] = json!(stage_uncertain);
    }
    native::bindings(c, &tool, active_id.is_some(), &mut report);
    if active_id.is_some()
        && !report["ordered_proxy_chains"].is_null()
        && let Ok(id) = c.obj("Document").and_then(|doc| doc.text("InternalName"))
        && let Some(binding) = proxy_binding(&id, &report)?
    {
        report["proxy_binding"] = json!(binding);
    }
    tool.pipe_report(&mut report);
    if p.pattern.is_some() {
        let mut info = tool.copies.report(&tool, &p.profile);
        info["seed_participants"] = json!(seed_names);
        info["copy_participants"] = json!(copy_names);
        info["estimated_removed_by_element_mm3"] = json!(tool.copies.by_element(&profile_totals));
        report["pattern"] = info;
    } else {
        seed_names = chosen;
    }
    if active_id.is_some() {
        let layout = iam::layout::AssemblyState::read(c, "", iam::layout::placements(c)?)?;
        let nested_rows = nested.iter().collect::<Vec<_>>();
        report["assembly_sha256"] = json!(references::hash(&serde_json::to_vec(&(
            &layout,
            nested_rows
        ))?));
        report["fingerprint"] = json!(references::hash(&serde_json::to_vec(&report)?));
    }
    Ok(Preview {
        nested,
        stage_names,
        seed_names,
        copy_names,
        report,
        before,
        tool,
    })
}

// A chain proof alone does not certify that every requested spatial span
// was bound. Require complete ordered coverage, including any guide and
// any source used to compute a biarc approximation. Exclude session IDs.
fn proxy_binding(assembly: &str, report: &Value) -> Result<Option<String>> {
    let (Some(chains), Some(checks)) = (
        report["ordered_proxy_chains"].as_object(),
        report["space_bindings"].as_array(),
    ) else {
        return Ok(None);
    };
    if assembly.is_empty() || checks.is_empty() || report["cut"].is_null() {
        return Ok(None);
    }
    let mut rows = checks.iter();
    for role in ["path", "guide", "source"] {
        let Some(chain) = chains.get(role) else {
            continue;
        };
        let (Some(keys), Some(owners)) = (
            chain["source_keys"].as_array(),
            chain["owner_keys"].as_array(),
        ) else {
            return Ok(None);
        };
        if chain["verified"] != true
            || keys.is_empty()
            || chain["spans"] != keys.len()
            || owners.len() != keys.len()
            || owners.iter().any(|owner| !owner.is_string())
        {
            return Ok(None);
        }
        for key in keys {
            let Some(row) = rows.next() else {
                return Ok(None);
            };
            let check = &row["check"];
            if check["verified"] != true
                || check["path_verified"] != true
                || !key.is_string()
                || check["key"] != *key
            {
                return Ok(None);
            }
        }
    }
    if rows.next().is_some() {
        return Ok(None);
    }
    Ok(Some(references::hash(&serde_json::to_vec(&(
        "assembly-proxy-binding-v1",
        assembly,
        &report["cut"],
        chains,
        checks,
    ))?)))
}

pub fn assembly_cut_plan(p: AssemblyCutPlan) -> Result<Value> {
    ensure!(
        p.expected_proxy_binding.is_none() || p.refresh_proxy_key.is_none(),
        "Use either expected_proxy_binding or refresh_proxy_key"
    );
    if let Some(expected) = p
        .expected_proxy_binding
        .as_ref()
        .or(p.refresh_proxy_key.as_ref())
    {
        ensure!(
            expected.len() == 64
                && expected
                    .bytes()
                    .all(|v| v.is_ascii_digit() || (b'a'..=b'f').contains(&v)),
            "expected_proxy_binding or refresh_proxy_key requires 64 lowercase hexadecimal characters"
        );
        ensure!(
            p.source.document_id.is_some()
                && p.source.path.is_none()
                && matches!(&p.cut.profile, Footprint::SpatialSweep { .. }),
            "expected_proxy_binding or refresh_proxy_key requires an active IAM spatial sweep with source.document_id"
        );
    }
    if let Some(key) = &p.source.document_id {
        let d = target(&connect()?, key, &[ASSEMBLY])?;
        ensure!(
            !d.flag("RequiresUpdate")?,
            "Update the assembly before preview"
        );
    }
    p.source.read(|c| {
        let active = p.source.document_id.as_deref();
        if let Some(key) = &p.refresh_proxy_key {
            return native::refresh::update(c, p.cut, key, active);
        }
        let mut plan = preview(c, &p.cut, active)?;
        native::refresh::offer(c, &p.cut, &mut plan);
        let report = plan.report;
        if let Some(expected) = &p.expected_proxy_binding {
            ensure!(report["proxy_binding"].as_str() == Some(expected.as_str()),
                "Stale or unverified proxy binding. Review a fresh assembly_cut_plan without expected_proxy_binding");
        }
        Ok(report)
    })
}

#[cfg(test)]
mod tests {
    use super::super::tests::block;
    use super::*;
    fn tool(profile: Footprint, depth: Option<f64>) -> Machining {
        Machining {
            name: "cut".into(),
            participants: vec![OccPath(vec!["Part:1".into()])],
            origin_mm: [0.; 3],
            x_direction: [1., 0., 0.],
            direction: [0., 0., 1.],
            depth_mm: depth,
            to_face: None,
            to_plane: None,
            pattern: None,
            profile,
            chord_mm: None,
        }
    }
    #[test]
    fn proxy_replay_needs_full_ordered_proof() {
        let mut report = json!({
            "cut":{"profile":{"guide":"scale"}},
            "ordered_proxy_chains":{
                "path":{"verified":true,"spans":2,"source_keys":["a","b"],"owner_keys":["1","1"]},
                "guide":{"verified":true,"spans":1,"source_keys":["r"],"owner_keys":["2"]}
            },
            "space_bindings":(["a","b","r"].map(|key|json!({"check":{"verified":true,"path_verified":true,"key":key}})))
        });
        let token = |r: &Value| proxy_binding("iam", r).unwrap();
        let original = token(&report).unwrap();
        report["document_id"] = json!("reopened");
        assert_eq!(token(&report).unwrap(), original);
        assert_ne!(proxy_binding("new", &report).unwrap().unwrap(), original);
        for (path, value) in [
            ("/cut/profile/guide", json!("twist")),
            ("/ordered_proxy_chains/guide/owner_keys/0", json!("3")),
        ] {
            let mut changed = report.clone();
            *changed.pointer_mut(path).unwrap() = value;
            assert_ne!(token(&changed).unwrap(), original);
        }
        for (path, value) in [
            ("/ordered_proxy_chains/path/source_keys", json!(["b", "a"])),
            ("/ordered_proxy_chains/guide/verified", json!(false)),
            ("/ordered_proxy_chains/guide/owner_keys/0", Value::Null),
            ("/space_bindings/1/check/path_verified", json!(false)),
        ] {
            let mut bad = report.clone();
            *bad.pointer_mut(path).unwrap() = value;
            assert!(token(&bad).is_none());
        }
        report["ordered_proxy_chains"]
            .as_object_mut()
            .unwrap()
            .remove("guide");
        assert!(token(&report).is_none());
    }
    fn drill() -> Footprint {
        Footprint::Drill {
            centers_mm: vec![[1., 2.], [4., 3.]],
            diameter_mm: Some(2.),
            tap: None,
            clearance: None,
            recess: None,
            tip_deg: None,
            minimum_floor_mm: None,
        }
    }
    fn square() -> Footprint {
        Footprint::Polygon {
            vertices_mm: vec![[0., 0.], [0., 4.], [4., 4.], [4., 0.]],
        }
    }
    fn pointed(angle: Option<f64>, floor: Option<f64>) -> Machining {
        tool(
            Footprint::Drill {
                centers_mm: vec![[0., 0.]],
                diameter_mm: Some(2.),
                tap: None,
                clearance: None,
                tip_deg: angle,
                minimum_floor_mm: floor,
                recess: None,
            },
            Some(3.),
        )
    }
    #[test]
    fn bound_cone_volume_and_check_the_entire_floor() -> Result<()> {
        let op = pointed(Some(90.), Some(0.5)).tool()?;
        for (bottom, portion, inside) in [
            (6., 1., true),
            (4.501, 1., true),
            (4.5, 1., false),
            (4.1, 1., false),
            (3.5, 0.875, false),
            (3., 0., false),
            (2., 0., false),
        ] {
            let estimate = op.estimate(block([-3., -3., 0.], [3., 3., bottom]))?;
            assert_eq!(estimate.contained, [inside], "bottom {bottom}");
            for (interval, volume) in [
                (estimate.tips[0], portion / 3.),
                (estimate.cuts[0], bottom.min(3.) + portion / 3.),
            ] {
                let v = volume * std::f64::consts::PI;
                assert!(
                    interval[0] - 1e-9 <= v
                        && interval[1] + 1e-9 >= v
                        && interval[1] - interval[0] < v * 0.00061 + 1e-9,
                    "{interval:?} vs {v}"
                );
            }
        }
        let half = op.estimate(block([0., -5., -2.], [5., 5., 10.]))?;
        let [lo, hi] = half.tips[0];
        assert!(
            lo < std::f64::consts::PI / 6. && hi > std::f64::consts::PI / 6. && !half.contained[0]
        );
        let between = op.estimate(block([-3., -3., 3.1], [3., 3., 3.5]))?;
        let v = std::f64::consts::PI * (0.9_f64.powi(3) - 0.125) / 3.;
        assert!(between.tips[0][0] < v && v < between.tips[0][1] && !between.contained[0]);
        Ok(())
    }
    #[test]
    fn detect_interior_cavities_and_vertical_side_contacts() -> Result<()> {
        let op = pointed(Some(90.), Some(0.5)).tool()?;
        for (a, b, inside) in [
            ([0.8, -0.1, 2.], [1.2, 0.1, 5.], false),
            ([1.01, -0.1, 2.], [1.2, 0.1, 5.], true),
            ([0.8, -0.1, 4.], [1.2, 0.1, 5.], true),
            ([-0.1, -0.1, 4.2], [0.1, 0.1, 4.3], false),
            ([-2., -2., 2.], [2., 2., 5.], false),
        ] {
            let mut outer = block([-3., -3., 0.], [3., 3., 6.]);
            let void = block(a, b);
            let offset = outer.pts.len();
            outer.pts.extend(void.pts);
            outer.tris.extend(
                void.tris
                    .into_iter()
                    .map(|[a, b, c]| [a + offset, c + offset, b + offset]),
            );
            assert_eq!(op.estimate(outer)?.contained, [inside], "{a:?} to {b:?}");
        }
        let flat = pointed(None, Some(0.5)).tool()?;
        assert!(
            flat.estimate(block([-2., -2., 0.], [2., 2., 3.51]))?
                .contained[0]
        );
        assert!(
            !flat
                .estimate(block([-2., -2., 0.], [2., 2., 3.49]))?
                .contained[0]
        );
        Ok(())
    }
    #[test]
    fn blind_tip_invalid_dimensions_and_through_extent() {
        for angle in [-5., 0., 180., 270., 0.00001] {
            assert!(pointed(Some(angle), None).tool().is_err());
        }
        for floor in [0., -1., 1e6] {
            assert!(pointed(None, Some(floor)).tool().is_err());
        }
        for mut p in [pointed(Some(118.), None), pointed(None, Some(1.))] {
            p.depth_mm = None;
            assert!(p.tool().is_err());
        }
    }
    fn seat(recess: Recess, depth: Option<f64>) -> Machining {
        tool(
            Footprint::Drill {
                centers_mm: vec![[0., 0.]],
                diameter_mm: Some(2.),
                tap: None,
                clearance: None,
                recess: Some(recess),
                tip_deg: None,
                minimum_floor_mm: None,
            },
            depth,
        )
    }
    #[test]
    fn recessed_holes_bound_full_half_and_partial_depth() -> Result<()> {
        // Bore radius 1, rim radius 3, the cone has R(z)=3-z.
        for depth in [None, Some(5.)] {
            for r in [
                Recess::Counterbore {
                    diameter_mm: 6.,
                    depth_mm: 2.,
                },
                Recess::Spotface {
                    diameter_mm: 6.,
                    depth_mm: 2.,
                },
                Recess::Countersink {
                    diameter_mm: 6.,
                    angle_deg: 90.,
                },
            ] {
                let tapered = matches!(r, Recess::Countersink { .. });
                let op = seat(r, depth).tool()?;
                for (z0, z1) in [
                    (-3_f64, 12_f64),
                    (0., 1.),
                    (0.25, 1.75),
                    (1., 8.),
                    (2., 7.),
                    (2.5, 4.),
                ] {
                    let a = z0.clamp(0., 2.);
                    let b = z1.clamp(0., 2.);
                    let extra = if tapered {
                        ((3. - a).powi(3) - (3. - b).powi(3)) / 3. - (b - a)
                    } else {
                        8. * (b - a)
                    };
                    let whole = z1.min(depth.unwrap_or(z1)) - z0.max(0.) + extra;
                    for (x, fraction) in [(-5., 1.), (0., 0.5)] {
                        let got = op.estimate(block([x, -4., z0], [5., 4., z1]))?;
                        for ([lo, hi], area) in [(got.cuts[0], whole), (got.recesses[0], extra)] {
                            let expected = area * fraction * std::f64::consts::PI;
                            assert!(
                                lo <= expected + 1e-8 && hi >= expected - 1e-8,
                                "{lo}..{hi} vs {expected}"
                            );
                            assert!(hi - lo < whole * 0.01);
                            if expected == 0. {
                                assert!(hi < 1e-8);
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }
    #[test]
    fn reject_bad_seats_and_rim_contacts() {
        for r in [
            Recess::Spotface {
                diameter_mm: 2.,
                depth_mm: 1.,
            },
            Recess::Counterbore {
                diameter_mm: 3.,
                depth_mm: 2.,
            },
            Recess::Countersink {
                diameter_mm: 6.,
                angle_deg: 90.,
            },
            Recess::Countersink {
                diameter_mm: 3.,
                angle_deg: 180.,
            },
            Recess::Countersink {
                diameter_mm: 3.,
                angle_deg: 0.,
            },
        ] {
            assert!(seat(r, Some(2.)).tool().is_err());
        }
        let mut spec = seat(
            Recess::Counterbore {
                diameter_mm: 6.,
                depth_mm: 1.,
            },
            None,
        );
        if let Footprint::Drill { centers_mm, .. } = &mut spec.profile {
            centers_mm.push([6., 0.]);
        }
        assert!(spec.tool().is_err());
    }
    #[test]
    fn drills_bound_full_half_and_blind_volumes() -> Result<()> {
        for depth in [None, Some(3.), Some(40.)] {
            let op = tool(drill(), depth).tool()?;
            let mesh = block([1., -1., -3.], [6., 9., 10.]);
            let (before, per) = op.measure(mesh)?;
            assert!((before - 650.).abs() < 1e-8);
            for (item, fraction) in per.iter().zip([0.5, 1.]) {
                let expected = fraction * std::f64::consts::PI * depth.unwrap_or(10.).min(10.);
                assert!(item[0] < expected && expected < item[1], "{item:?}");
                assert!(item[1] - item[0] < expected * 0.00061);
            }
        }
        Ok(())
    }
    #[test]
    fn profile_caps_and_oblique_axes() -> Result<()> {
        let cube = || block([0.; 3], [4.; 3]);
        for depth in [None, Some(0.1), Some(2.), Some(6.)] {
            let mut s = tool(square(), depth);
            s.direction = [-3., 0., 0.];
            s.x_direction = [0., 0., 1.];
            s.origin_mm = [4., 0., 0.];
            let (_, r) = s.tool()?.measure(cube())?;
            assert!((r[0][0] - 16. * depth.unwrap_or(4.).min(4.)).abs() < 1e-8);
        }
        let mut s = tool(
            Footprint::Polygon {
                vertices_mm: vec![[-12., -12.], [12., -12.], [12., 12.], [-12., 12.]],
            },
            None,
        );
        s.origin_mm = [2.; 3];
        for d in [[1., 2., 3.], [5., -4., 0.], [0., -1., 1.]] {
            s.direction = d;
            s.x_direction = [-d[1], d[0], 0.];
            let (_, r) = s.tool()?.measure(cube())?;
            assert!((r[0][0] - 32.).abs() < 1e-8, "{r:?}");
        }
        Ok(())
    }
    #[test]
    fn concave_islands_and_region_misses() -> Result<()> {
        let cut = tool(
            Footprint::Contours {
                loops_mm: vec![
                    vec![[0.5, 3.], [1.5, 3.], [1.5, 5.], [0.5, 5.]],
                    vec![
                        [0., 0.],
                        [8., 0.],
                        [8., 2.],
                        [2., 2.],
                        [2., 6.],
                        [8., 6.],
                        [8., 8.],
                        [0., 8.],
                    ],
                    vec![[0.75, 3.5], [0.75, 4.5], [1.25, 4.5], [1.25, 3.5]],
                    vec![[10., 2.], [12., 2.], [12., 4.], [10., 4.]],
                ],
            },
            Some(6.),
        )
        .tool()?;
        let measure = |a, b| -> Result<Vec<f64>> {
            let (_, v) = cut.measure(block(a, b))?;
            Ok(v.into_iter()
                .map(|[lo, hi]| {
                    assert_eq!(lo, hi);
                    lo
                })
                .collect())
        };
        let check = |got: Vec<f64>, expected: [f64; 3]| {
            assert_eq!(got.len(), 3);
            for (v, w) in got.iter().zip(expected) {
                assert!((v - w).abs() < 1e-8, "{got:?} vs {expected:?}");
            }
        };
        check(measure([-1., -1., 1.], [13., 9., 10.])?, [190., 2.5, 20.]);
        check(measure([2., 2., 0.], [8., 6., 9.])?, [0.; 3]);
        check(measure([0.5, 3., 0.], [1.5, 5., 2.])?, [0., 1., 0.]);
        check(measure([1., 1., -5.], [5., 7., 3.])?, [33., 0.75, 0.]);
        Ok(())
    }
    #[test]
    fn rejects_overlap_self_crossing_and_bad_frame() {
        for profile in [
            Footprint::Drill {
                centers_mm: vec![[0., 0.], [0., 1.]],
                diameter_mm: Some(1.),
                tap: None,
                clearance: None,
                recess: None,
                tip_deg: None,
                minimum_floor_mm: None,
            },
            Footprint::Polygon {
                vertices_mm: vec![[0., 0.], [1., 1.], [0., 1.], [1., 0.]],
            },
            Footprint::Polygon {
                vertices_mm: vec![[0., 0.], [1., 0.], [2., 0.]],
            },
            Footprint::Contours { loops_mm: vec![] },
        ] {
            assert!(tool(profile, None).tool().is_err());
        }
        let mut s = tool(square(), None);
        s.x_direction = [0., 1., 1.];
        assert!(s.tool().is_err());
        s.x_direction = [0., 1., 0.];
        s.participants.push(OccPath(vec!["Part:1".into()]));
        assert!(s.tool().is_err());
    }
}
