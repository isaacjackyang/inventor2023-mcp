//! Existing assembly features. The same state transition is applied to
//! exported snapshots, native preflight and the post-regeneration audit.
use super::*;
mod curves;
mod groups;
mod linked;

/// Read and invert only the local length grammar shared by sweep and IPT
/// features. Keep any COM validation and writes at the caller.
pub(in crate::modeling) fn linked_plastic_value(
    driver: &str,
    formula: &str,
    value_mm: f64,
) -> Result<f64> {
    linked::system_value(&[(driver.to_owned(), value_mm)], formula)
}
pub(in crate::modeling) fn linked_plastic_length(
    driver: &str,
    formula: &str,
    value_mm: f64,
    target_mm: f64,
) -> Result<f64> {
    linked_plastic_value(driver, formula, value_mm)?;
    let expression = (formula.trim() != driver).then_some(formula);
    let next = linked::sweep_goals(driver, [(expression, target_mm)])?;
    let verified = linked_plastic_value(driver, formula, next)?;
    ensure!(
        (verified - target_mm).abs() < 1e-7,
        "Dependent plastic distance lost precision"
    );
    Ok(next)
}

pub use groups::*;
use linked::{Dimension, DistanceWrite, UserParameter, UserWrite};
mod limits;
mod live;
use limits::RevolveLimit;
mod nodes;
mod rebuild;
mod route;
mod sector;
mod stops;
use sector::RevolveFrame;
mod spline;
use crate::modeling::nurbs::sweep_shape::SplineGeometry;
use route::SegmentSize;
use spline::SplineEdit;
mod transition;
mod xy;
use curves::Leg;
pub(in crate::modeling::volumes::machining) use curves::Pick;
pub use curves::{CutCurves, assembly_cut_curves};
const EPS: f64 = 1e-5;
request!(CutEditPlan{
    source:EditSource,
    /// Omit to inspect the current definition.
    change:Option<Change>
});
request!(CutEdit {
    document_id: String,
    target: CutTarget,
    change: Change,
    fingerprint: String
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum EditSource {
    Active {
        document_id: String,
        target: CutTarget,
    },
    Snapshot {
        state: State,
        curves: Option<Vec<Leg>>,
    },
}
#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
pub struct CutTarget {
    name: String,
    kind: Family,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy, PartialEq)]
#[serde(rename_all = "snake_case")]
enum Family {
    Revolve,
    Sweep,
    Hole,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
pub struct State {
    target: CutTarget,
    participants: Vec<OccPath>,
    definition: Definition,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
enum Definition {
    RevolvePlanes {
        stops: Box<stops::Planes>,
    },
    RevolveLimit {
        extent: RevolveLimit,
    },
    Revolve {
        extent: Angular,
        independent: bool,
        #[serde(skip_serializing_if = "Option::is_none")]
        frame: Option<Box<RevolveFrame>>,
    },
    Sweep {
        path: Vec<Leg>,
        guide: Option<Vec<Leg>>,
    },
    Hole {
        sketch: String,
        centers: Vec<Center>,
        /// Reachable assembly length parameters, ordered by exact name.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        user_parameters: Vec<UserParameter>,
    },
}
#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy, PartialEq)]
#[serde(rename_all = "snake_case")]
enum Sense {
    Positive,
    Negative,
    Symmetric,
    Full,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy)]
#[serde(deny_unknown_fields)]
pub struct Angular {
    direction: Sense,
    /// Positive magnitude. Full requires 360. For a two-sided feature keep direction and specify both angles.
    angle_deg: f64,
    opposite_deg: Option<f64>,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy, PartialEq)]
#[serde(rename_all = "snake_case")]
enum Mobility {
    Free,
    Grounded,
    Dimensioned,
    Linked,
    Locked,
}
#[derive(Serialize, Deserialize, JsonSchema, Clone)]
#[serde(deny_unknown_fields)]
struct Center {
    position_mm: P2,
    mobility: Mobility,
    /// Grounded point used by the two XY distances.
    #[serde(skip_serializing_if = "Option::is_none")]
    anchor_mm: Option<P2>,
    /// For a linked group, one-based center driving each axis (self for literal dimensions).
    #[serde(skip_serializing_if = "Option::is_none")]
    driver_indices: Option<[usize; 2]>,
    /// X then Y for a multi-level or cross-axis group. Replaces driver_indices.
    #[serde(skip_serializing_if = "Option::is_none")]
    xy_parameters: Option<[Dimension; 2]>,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Relocate {
    /// One-based in the inspected center list.
    index: i32,
    /// Absolute sketch coordinates, not assembly coordinates.
    position_mm: P2,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Change {
    /// Rotate the original dedicated radial stop planes, preserving the IAM
    /// to-face or from-to feature. Signed degrees about the sketch line from
    /// the centroid ray. Supply from_deg only for existing from-to stops.
    RevolvePlanes {
        geometry_version: String,
        from_deg: Option<f64>,
        to_deg: f64,
    },
    /// Rebind an existing native to-face or from-to IAM revolution.
    /// Use geometry_version and face indices from the current assembly.
    RevolveLimit {
        extent: RevolveLimit,
        geometry_version: String,
    },
    /// Move an existing IAM revolve cut with its in-sketch axis. Bounds increase
    /// by the right-hand rule about the oriented line, in degrees. The zero ray
    /// points towards the current section centroid unless explicitly specified.
    RevolveSector {
        from_deg: f64,
        to_deg: f64,
        /// Translation of the line start in assembly XYZ.
        offset_mm: Option<P3>,
        /// New axis direction. Supply a perpendicular reference_direction when tilting.
        axis_direction: Option<P3>,
        reference_direction: Option<P3>,
    },

    /// Change literal assembly user lengths driving shared-datum holes.
    /// Use names returned by inspection. Dependent expressions stay intact.
    HoleParameters {
        writes: Vec<UserWrite>,
    },
    /// Set independent shared-datum distances in order. Dependent formulas
    /// are preserved. Each write includes its own intermediate position check.
    HoleDimensions {
        writes: Vec<DistanceWrite>,
    },
    /// Edit fixed splines and control-point splines in existing assembly sketches.
    /// Keep both ends. Oriented indices are one-based, poles use assembly XYZ in mm.
    SweepSpline {
        path: Option<Vec<SplineEdit>>,
        guide: Option<Vec<SplineEdit>>,
    },
    /// Resize existing IAM lines and circular arcs in place. Unlisted segments
    /// retain their sizes and follow the new tangent. Keep the start fixed.
    SweepRoute {
        path: Option<Vec<SegmentSize>>,
        guide: Option<Vec<SegmentSize>>,
    },
    /// Copy the geometry of an ordered IAM line chain onto the existing
    /// line path. Keeps the original feature and sketch; no live association.
    SweepTrace {
        path: Vec<Pick>,
    },
    /// Replace an unguided IAM sweep with a new native feature using the
    /// original profile. Invalidates external references to the old feature.
    /// Supply identities.feature from inspection to explicitly allow replacement.
    SweepRebuild {
        path: Vec<Pick>,
        replace_feature_key: String,
    },
    /// Move existing IAM line vertices. Coordinates are absolute assembly XYZ in mm.
    SweepVertices {
        path: Option<Vec<NodeMove>>,
        guide: Option<Vec<NodeMove>>,
    },
    Revolve {
        extent: Angular,
    },
    /// Select ordered, connected curves by the source objects from assembly_cut_curves.
    /// Omit path or guide to leave it unchanged. Keep the same sweep mode.
    Sweep {
        path: Option<Vec<Pick>>,
        guide: Option<Vec<Pick>>,
    },
    /// Drive a shared-datum center, preserving direct XY distance formulas.
    /// Inspect the proposed positions of all affected centers before trial.
    LinkedHole {
        driver: Relocate,
    },
    /// Drive existing independent X and Y dimensions only. Never remove either constraint.
    DimensionedHole {
        moves: Vec<Relocate>,
    },
    Hole {
        moves: Vec<Relocate>,
    },
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NodeMove {
    /// One-based leg whose oriented end should move.
    after: i32,
    position_mm: P3,
}
pub fn assembly_cut_edit_plan(p: CutEditPlan) -> Result<Value> {
    match p.source {
        EditSource::Snapshot { state, curves } => {
            let choices = curves.unwrap_or_default();
            let mut lookup = BTreeMap::new();
            ensure!(choices.len() <= 1024, "Too many candidate curves");
            for leg in &choices {
                leg.validate()?;
                ensure!(
                    lookup.insert(&leg.source, leg).is_none(),
                    "Duplicate candidate"
                );
            }
            let (_, report) = state.proposal(p.change.as_ref(), |ids, start| {
                let legs = ids
                    .iter()
                    .map(|id| {
                        lookup
                            .get(id)
                            .map(|x| (*x).clone())
                            .context("Provide the selected curves in source.curves")
                    })
                    .collect::<Result<Vec<_>>>()?;
                curves::orient(legs, start)
            })?;
            Ok(report)
        }
        EditSource::Active {
            document_id,
            target: pick,
        } => {
            let a = connect()?;
            let d = target(&a, &document_id, &[ASSEMBLY])?;
            let c = d.obj("ComponentDefinition")?;
            Ok(live::plan(
                &Ctx {
                    a: &a,
                    d: &d,
                    c: &c,
                },
                &document_id,
                &pick,
                p.change.as_ref(),
            )?
            .report)
        }
    }
}
pub fn assembly_cut_edit_trial(a: &Obj, p: CutEdit) -> Result<Value> {
    trial(
        a,
        &p.document_id,
        &p.fingerprint,
        |d, c| live::reviewed(&Ctx { a, d, c }, &p),
        |x, r| live::apply(x, &p, r),
    )
}
pub fn assembly_cut_edit(a: &Obj, p: CutEdit) -> Result<Value> {
    let d = target(a, &p.document_id, &[ASSEMBLY])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    transaction(a, &d, "MCP edit existing assembly cut", || {
        let r = live::reviewed(&x, &p)?;
        live::apply(&x, &p, r)
    })
}
