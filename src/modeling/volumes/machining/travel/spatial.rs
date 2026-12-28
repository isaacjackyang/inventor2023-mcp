//! Spatial assembly cuts. Native sketches retain arcs, while the offline
//! intersection uses an interval enclosure of the faceted cutter.
use super::*;
use crate::modeling::reconstruction::outline::Segment as Edge;
use envelope::Box3;
mod biarc;
pub(in crate::modeling::volumes::machining) use biarc::convert as fit;
pub(in crate::modeling::volumes::machining) fn record_fit(
    fitted: &mut Travel,
    original: Travel,
    report: &mut Value,
) -> Result<()> {
    let d = fitted.spatial.as_mut().context("Missing arc chain")?;
    let source = original.spatial.context("Missing original path")?.path;
    let position = |l: &[Leg3]| -> Result<P3> { Ok(l.last().context("Empty path")?.end_world_mm) };
    let error = select::distance(position(&source)?, position(&d.path)?);
    ensure!(error < 1e-7, "Fitted endpoint drift");
    report["end_error_mm"] = json!(error);
    for key in [
        "path_length_mm",
        "seed_volume_mm3",
        "end_tangent",
        "end_x_direction",
        "end_y_direction",
    ] {
        report["source"][key] = original.report[key].clone();
    }
    report["source"]["segments"] = json!(source);
    fitted.report["biarc_fit"] = report.take();
    d.source = source;
    Ok(())
}
mod path;
mod section;
mod solid;
mod stages;
pub(in crate::modeling::volumes::machining) use stages::Stage;
pub(in crate::modeling::volumes::machining) fn split(
    travel: &mut Travel,
    name: &str,
    frame: &Frame,
    segments: &[Segment],
    prepare: impl Fn(&[Segment], &Frame) -> Result<Travel>,
) -> Result<()> {
    let d = travel.spatial.as_mut().context("No path to split")?;
    let mut stages = stages::plan(name, frame, &d.path)?;
    ensure!(stages.len() == segments.len(), "Inconsistent stage count");
    for (stage, segment) in stages.iter_mut().zip(segments) {
        let motion = prepare(std::slice::from_ref(segment), &stage.frame)?;
        let single = &motion
            .spatial
            .as_ref()
            .context("Stage geometry missing")?
            .path;
        let requested = &d.path[stage.index];
        ensure!(
            single.len() == 1
                && select::distance(single[0].end_world_mm, requested.end_world_mm) < 1e-6
                && (single[0].length_mm - requested.length_mm).abs() < 1e-6,
            "Stage geometry does not match requested path"
        );
        stage.travel = Some(motion);
    }
    travel.report["native_features"] = json!(stages);
    d.stages = stages;
    Ok(())
}
use path::Motion3;
pub(crate) use section::Section;
use section::Shape;
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(rename = "SpatialSegment")]
pub(crate) enum Segment {
    Line {
        length_mm: f64,
    },
    /// Cubic Bezier in this segment's tangent/bend plane. Start is implicit.
    Bezier {
        /// Three [forward,lateral] poles in mm from the segment start. First must be [positive,0].
        control_mm: [P2; 3],
        bend_plane_deg: f64,
    },
    /// Nonplanar cubic. Three absolute [X,Y,Z] control points in the cut frame.
    /// The first must continue the incoming tangent. The starting point is implicit.
    #[serde(rename = "bezier_3d")]
    Bezier3d {
        control_mm: [P3; 3],
        /// Optional for layout. Native cuts require a matching part sketch in assembly coordinates.
        #[serde(skip_serializing_if = "Option::is_none")]
        source_3d: Option<SplineRef>,
    },
    Arc {
        radius_mm: f64,
        angle_deg: f64,
        /// Bend direction in the transported section frame. 0 = +Y, 90 = +X.
        bend_plane_deg: f64,
    },
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(crate) struct Guide {
    /// Nonzero point on an outer loop. Carried by the moving frame.
    offset_mm: P2,
    /// Default 1. Isotropic change requires a single line.
    end_scale: Option<f64>,
    /// Independent tangent cubic spans in the cut frame. Cross each normal plane once in forward order.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(in crate::modeling::volumes::machining) rail: Option<Vec<RailSpan>>,
    /// xy (default) varies size and twist. none controls only twist. Requires rail.
    #[serde(skip_serializing_if = "Option::is_none")]
    scaling: Option<RailScaling>,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy, PartialEq)]
#[serde(rename_all = "snake_case")]
pub(crate) enum RailScaling {
    Xy,
    None,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(crate) struct RailSpan {
    /// Absolute local [X,Y,Z] poles P1,P2,P3. P0 is the previous endpoint or [offset.x,offset.y,0].
    pub control_mm: [P3; 3],
    /// Set true for a space cubic. Otherwise planarity is required.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub spatial: Option<bool>,
    /// Set spatial=true to bind to a part's native 3D curve.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source_3d: Option<SplineRef>,
}
#[derive(Clone, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(crate) struct SplineRef {
    pub occurrence: OccPath,
    pub sketch: String,
    /// One-based within the specified 3D spline collection.
    pub index: i32,
    pub spline: SplineKind,
}
#[derive(Clone, Copy, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub(crate) enum SplineKind {
    Fixed,
    ControlPoint,
}
impl SplineRef {
    fn validate(&self) -> Result<()> {
        self.occurrence.validate()?;
        check::label(&self.sketch)?;
        check::index(self.index)?;
        Ok(())
    }
}
#[derive(Serialize)]
pub(crate) struct Leg3 {
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub spatial: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source_3d: Option<SplineRef>,
    pub start_world_mm: P3,
    pub end_world_mm: P3,
    pub mid_world_mm: Option<P3>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub poles_world_mm: Option<[P3; 4]>,
    pub tangent: P3,
    pub normal: P3,
    pub length_mm: f64,
    pub turn_deg: f64,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
pub(crate) struct IamCurve {
    /// Native IAM curve selector from assembly_cut_curves. Omit occurrence.
    pub source: native::edit::Pick,
    /// Hash of the original curve identity. Never transfer it to a different curve.
    pub reference_hash: String,
    /// Trace both endpoints of a projected IAM line back to the original IPT line.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub via_3d: Option<LineMates>,
}

#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
pub(crate) struct LineMates {
    /// 3D line selector from assembly_cut_curves, including the part occurrence.
    pub source: native::edit::Pick,
    /// Reference hash returned for the original 3D line.
    pub reference_hash: String,
    /// Existing zero-offset IAM mates connecting the projected work points to the 3D line's start and end, in line order.
    pub mates: [String; 2],
}

#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
pub(crate) struct IamSources {
    /// All native path segments in travel order, from one existing IAM sketch.
    pub path: Vec<IamCurve>,
    /// All guide segments from a separate IAM sketch. Omit for an unguided sweep.
    pub guide: Option<Vec<IamCurve>>,
}

pub(crate) struct Data {
    pub iam: Option<IamSources>,
    pub source: Vec<Leg3>,
    pub stages: Vec<Stage>,
    pub path: Vec<Leg3>,
    pub rail: Option<Vec<Leg3>>,
    pub scaled: bool,
    pub wires: Vec<Vec<Edge>>,
}
impl Data {
    pub(in crate::modeling::volumes::machining) fn bind(
        &mut self,
        binding: &IamSources,
    ) -> Result<()> {
        ensure!(
            self.space_legs().next().is_none()
                && binding.path.len() == self.path.len()
                && binding.guide.as_ref().map(Vec::len) == self.rail.as_ref().map(Vec::len),
            "Bind every path and guide segment. Do not mix IAM and occurrence sources"
        );
        let mut seen = BTreeSet::new();
        let mut ids = BTreeSet::new();
        let mut sketches = BTreeSet::new();
        for chain in std::iter::once(&binding.path).chain(binding.guide.iter()) {
            let name = chain
                .first()
                .context("Empty IAM sweep chain")?
                .source
                .planar()?;
            ensure!(
                sketches.insert(name.to_lowercase()),
                "Use separate native sketches for path and guide"
            );
            for curve in chain {
                curve.source.validate()?;
                if let Some(original) = &curve.via_3d {
                    original.source.validate()?;
                    for name in &original.mates {
                        check::label(name)?;
                    }
                    ensure!(
                        curve.source.assembly_line()
                            && original.source.occurrence_line()
                            && original.reference_hash.len() == 64
                            && original
                                .reference_hash
                                .bytes()
                                .all(|b| b.is_ascii_hexdigit())
                            && !original.mates[0].eq_ignore_ascii_case(&original.mates[1]),
                        "Bind a projected IAM line to a keyed IPT line and two distinct mates"
                    );
                }
                ensure!(
                    curve.source.planar()? == name && seen.insert(&curve.source),
                    "Use one IAM sketch per chain with distinct curves"
                );
                let hash = &curve.reference_hash;
                ensure!(
                    hash.len() == 64
                        && hash.bytes().all(|b| b.is_ascii_hexdigit())
                        && ids.insert(hash.to_lowercase()),
                    "Missing or duplicate IAM sweep curve key"
                );
            }
        }
        self.iam = Some(binding.clone());
        Ok(())
    }
    pub fn space_legs(&self) -> impl Iterator<Item = &Leg3> {
        self.path
            .iter()
            .chain(self.rail.iter().flatten())
            .filter(|l| l.spatial)
    }
}
fn dot2(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn intervals(turn: f64, r: f64, tol: f64, limit: f64) -> usize {
    let step = (4. * (0.5 * tol / r).min(1.).sqrt().asin()).min(limit);
    (turn.abs() / step).ceil().max(1.) as usize
}
fn sector(t: f64) -> f64 {
    if t.abs() < 0.001 {
        t.powi(3) * (1. / 6. - t * t / 120.)
    } else {
        t - t.sin()
    }
}
pub(in crate::modeling::volumes::machining) fn prepare(
    sections: &[Section],
    segments: &[Segment],
    guide: Option<&Guide>,
    frame: &Frame,
    copies: &pattern::Copies,
    chord: f64,
) -> Result<(Plan, Travel)> {
    let variable = guide.is_some_and(|g| g.rail.is_some());
    let mut max_scale = path::scale_bound(guide, segments)?;
    let fraction = if variable || segments.iter().any(|s| !matches!(s, Segment::Line { .. })) {
        0.5
    } else {
        1.
    };
    let paired = variable && !matches!(segments, [Segment::Line { .. }]);
    let mut shape = Shape::new(sections, chord * fraction / max_scale)?;
    if let Some(g) = guide {
        shape.check_guide(g.offset_mm)?;
    }
    let mut motion = Motion3::new(
        segments,
        guide,
        shape.span,
        if paired {
            chord * 0.5
        } else {
            chord - shape.sag * max_scale
        },
        frame,
    )?;
    if paired && motion.pairing.peak > 1. {
        max_scale = motion.pairing.peak;
        shape = Shape::new(sections, chord * 0.5 / max_scale)?;
    }
    motion.sag += shape.sag * max_scale;
    let plan = shape.plan;
    let n = motion.stations.len();
    let size = plan.rings.iter().map(|r| r.points.len()).sum::<usize>();
    ensure!(
        (n + 1) * size * copies.active().count() <= 125000,
        "Over 125000 swept vertices. Increase chord_mm"
    );
    let mut pieces = vec![];
    let mut boxes = vec![];
    for pose in copies.active() {
        let mut area = Box3::empty();
        for &outer in &plan.outer {
            let piece = solid::build(&motion, frame, pose, &plan, outer, &shape.gaps)?;
            area.include(&piece.range);
            pieces.push(piece);
        }
        ensure!(
            boxes.iter().all(|other| area.separate(other)),
            "Spatial pattern envelopes overlap or touch"
        );
        boxes.push(area);
    }
    let seed = &pieces[..plan.outer.len()];
    let exact = seed.iter().map(|p| p.exact).sum::<f64>();
    let last = motion.stations.last().context("Missing end station")?;
    let dir = |p: P3| {
        add(
            add(mul(frame.x, p[0]), mul(frame.y, p[1])),
            mul(frame.z, p[2]),
        )
    };
    let scale = last.scale;
    let scaled = if variable {
        guide.is_some_and(|g| g.scaling != Some(RailScaling::None))
    } else {
        scale != 1.
    };
    let mut report = json!({"kind":"spatial_sweep","seed_volume_mm3":exact,"active_volume_mm3":exact*copies.active().count() as f64,
        "seed_mesh_mm3":seed.iter().map(|r|r.surface.volume).sum::<f64>(),"max_sagitta_mm":motion.sag,"intervals":n-1,
        "profile_volume_mm3":seed.iter().map(|r|r.exact).collect::<Vec<_>>(),
        "mesh_error_mm3":seed.iter().map(|r|[-r.excess,r.missing]).collect::<Vec<_>>(),
        "start_world_mm":frame.origin,"segments":motion.path,"path_length_mm":motion.length,
        "end_tangent":dir(last.t),"end_x_direction":dir(last.x),"end_y_direction":dir(last.y),
        "guide":guide,"rail_segments":motion.rail,"end_scale":scale,"sections":sections,
        "section_sagitta_mm":shape.sag,"section_metrics":plan.report()});
    if !motion.deviations.is_empty() {
        report["path_length_error_mm"] = json!(motion.length_error);
        report["seed_volume_error_mm3"] = json!(seed.iter().map(|p| p.uncertainty).sum::<f64>());
        report["station_scale_range"] = json!(
            motion
                .stations
                .iter()
                .fold([1_f64, 1_f64], |[a, b], s| [a.min(s.scale), b.max(s.scale)])
        );
        report["frames"]=json!(motion.stations.iter().map(|s|json!({"origin_mm":add(frame.origin,dir(s.c)),"x":dir(s.x),"y":dir(s.y),"scale":s.scale})).collect::<Vec<_>>());
    }
    if paired {
        report["pairing"] = json!({"method":"normal_plane","spans":motion.pairing.spans,"interval_checks":motion.pairing.checks,
            "scale_upper_bound":motion.pairing.peak,"rail_points_world_mm":motion.pairing.points});
    }
    let data = Data {
        iam: None,
        source: vec![],
        stages: vec![],
        path: motion.path,
        rail: motion.rail,
        scaled,
        wires: shape.wires,
    };
    let spatial = data.space_legs().count();
    if spatial > 0 {
        let bound = data.space_legs().filter(|l| l.source_3d.is_some()).count();
        report["space_curves"] = json!({"spans":spatial,"bindings":bound,"needs_sources":spatial!=bound,
            "transport":if paired || variable {"guide"}else{"rotation_minimizing"},
            "frame_error_rad":motion.frame_error,
            "native_requirement":"Inventor 2023 rejected direct occurrence spline sweeps. Use source_3d for read-only proxy checks or explicitly request split_features with biarc_tolerance_mm for an unguided arc approximation."});
    }
    Ok((
        plan,
        Travel {
            legs: vec![],
            spatial: Some(data),
            pieces,
            report,
        },
    ))
}
