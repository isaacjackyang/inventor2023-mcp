//! Typed modeling commands shared by individual tools and atomic multi-step builds.
mod occ;
mod plastic;
pub use plastic::*;
mod import2d;
pub use import2d::*;
mod middle;
pub use middle::*;
mod copy69;
mod rebind70;
mod repair74;
pub use rebind70::*;
pub use repair74::*;
mod freedom;
mod impact;
pub use copy69::*;
mod projection;
pub use projection::*;
mod isolation;
pub use impact::*;
mod driven_sector;
pub use driven_sector::{SectorPlan, SectorRevolve, sector_plan};
mod revolution;
mod sector;
pub use freedom::*;
pub use revolution::{RevolutionPlan, revolution_plan};
mod fillet;
pub use fillet::*;
mod fit_split;
mod sketch_guard;
pub use fit_split::*;
mod cuts;
mod ellipse_angles;
pub use cuts::*;
mod nurbs;
pub use nurbs::*;
mod revision;
pub use revision::*;
mod sections;
pub use sections::*;
mod volumes;
pub use volumes::*;
mod gap;
pub use gap::*;
mod visual;
pub use visual::*;
mod quality;
pub use quality::*;
mod cage;
pub use cage::*;
mod automation;
pub use automation::*;
mod parameters;
pub use parameters::*;
mod reconstruction;
pub use reconstruction::*;
mod affine72;
pub use affine72::*;
mod direct;
pub use direct::*;
mod surfaces;
pub use surfaces::*;
mod helix;
pub use helix::*;
mod derive;
pub use derive::*;
mod links;
pub use links::*;
mod iam;
pub use iam::*;
mod part;
pub use part::*;
mod ipt_trial;
mod metal;
pub use metal::*;
mod route;
pub use route::*;
mod patterns;
pub use patterns::*;
mod rounds;
pub use rounds::*;
mod catalog;
pub use catalog::*;
mod advanced;
pub use advanced::*;
mod control;
mod spatial;
pub use spatial::*;
mod datum;
mod planar;
pub use datum::*;
pub use planar::*;
mod check;
mod features;
pub use features::*;
mod execute;
mod inspect;
mod record;
mod references;
mod select;
pub use references::*;
pub use select::*;
mod sketch;
use crate::{
    cad::*,
    com::{Obj, V},
    model::{Target, positive, request},
};
use anyhow::{Context, Result, bail, ensure};
pub use inspect::*;
use rmcp::schemars::{self, JsonSchema};
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::HashSet;

macro_rules! choices {
    ($name:ident {$($opt:ident),+})=>{
        #[derive(Deserialize,JsonSchema,Copy,Clone,Debug,PartialEq)]
        #[serde(rename_all="snake_case")]
        pub enum $name{$($opt),+}
    }
}
pub(crate) use choices;
type P2 = [f64; 2];
type P3 = [f64; 3];
choices!(Operation {
    Join,
    Cut,
    Intersect,
    NewBody,
    Surface
});
choices!(Direction {
    Positive,
    Negative,
    Symmetric
});
choices!(ShellSide {
    Inside,
    Outside,
    Both
});
choices!(Curve {
    Polyline,
    Arc,
    Spline
});
choices!(Element {
    Line,
    Arc,
    Circle,
    Point,
    Ellipse,
    EllipticalArc,
    ControlSpline,
    Equation,
    FixedSpline,
    Spline
});
choices!(Relation {
    Horizontal,
    Vertical,
    Ground,
    Parallel,
    Perpendicular,
    Collinear,
    EqualLength,
    EqualRadius,
    Concentric,
    Tangent,
    Coincident,
    Midpoint,
    HorizontalAlign,
    VerticalAlign,
    Diameter,
    Radius,
    Distance,
    DistanceX,
    DistanceY,
    Angle
});
choices!(EdgeKind { Fillet, Chamfer });
impl Operation {
    fn code(self) -> V {
        match self {
            Self::Join => 20481,
            Self::Cut => 20482,
            Self::Intersect => 20483,
            Self::Surface => 20484,
            Self::NewBody => 20485,
        }
        .into()
    }
}
impl Direction {
    // A positive Inventor hole extent drills into the support, opposite
    // its normal. Public MCP directions follow the normal as extrusions do.
    fn drill_code(self) -> Result<V> {
        match self {
            Self::Positive => Ok(Self::Negative.code()),
            Self::Negative => Ok(Self::Positive.code()),
            Self::Symmetric => bail!("A hole requires a single direction"),
        }
    }

    fn code(self) -> V {
        match self {
            Self::Positive => 20993,
            Self::Negative => 20994,
            Self::Symmetric => 20995,
        }
        .into()
    }
}
#[cfg(test)]
#[test]
fn drill_sign_follows_material_removal_vector() -> Result<()> {
    assert_eq!(i32::try_from(&Direction::Positive.drill_code()?)?, 20994);
    assert_eq!(i32::try_from(&Direction::Negative.drill_code()?)?, 20993);
    assert!(Direction::Symmetric.drill_code().is_err());
    Ok(())
}
impl Element {
    fn collection(self) -> &'static str {
        match self {
            Self::Line => "SketchLines",
            Self::Arc => "SketchArcs",
            Self::Circle => "SketchCircles",
            Self::Point => "SketchPoints",
            Self::Ellipse => "SketchEllipses",
            Self::EllipticalArc => "SketchEllipticalArcs",
            Self::Equation => "SketchEquationCurves",
            Self::ControlSpline => "SketchControlPointSplines",
            Self::FixedSpline => "SketchFixedSplines",
            Self::Spline => "SketchSplines",
        }
    }
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Work {
    /// Associative references in method order. Use redefine only for existing work geometry.
    Derived {
        name: String,
        method: Datum,
        refs: Vec<Support>,
        near_mm: Option<P3>,
        redefine: Option<bool>,
    },
    OffsetPlane {
        name: String,
        plane: String,
        offset_mm: f64,
    },
    AnglePlane {
        name: String,
        plane: String,
        axis: String,
        angle_deg: f64,
    },
    Axis {
        name: String,
        origin_mm: P3,
        direction: P3,
    },
    Point {
        name: String,
        at_mm: P3,
    },
    FaceAxis {
        name: String,
        body: i32,
        face: i32,
    },
    FixedPlane {
        name: String,
        origin_mm: P3,
        x_direction: P3,
        y_direction: P3,
    },
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Entity {
    Nurbs(Nurbs),
    RegularPolygon {
        center: P2,
        vertex: P2,
        sides: i32,
        inscribed: Option<bool>,
    },
    EllipticalArc {
        center: P2,
        major_radius_mm: f64,
        minor_radius_mm: f64,
        rotation_deg: f64,
        /// Ellipse parameter t in degrees, measured from the major axis using (a cos t, b sin t).
        start_deg: f64,
        /// Signed parameter change in degrees. Inventor stores clockwise spans with endpoints reversed.
        sweep_deg: f64,
    },
    Equation {
        x: String,
        y: String,
        min: f64,
        max: f64,
        polar: Option<bool>,
        explicit: Option<bool>,
    },
    Text {
        at: P2,
        text: String,
        height_mm: Option<f64>,
        rotation_deg: Option<f64>,
    },
    ControlSpline {
        points: Vec<P2>,
    },
    Image {
        path: String,
        at: P2,
        width_mm: f64,
    },
    Point {
        at: P2,
    },
    Line {
        start: P2,
        end: P2,
        construction: Option<bool>,
    },
    Arc {
        start: P2,
        mid: P2,
        end: P2,
    },
    Rectangle {
        a: P2,
        b: P2,
    },
    Polygon {
        points: Vec<P2>,
    },
    Polyline {
        points: Vec<P2>,
    },
    Circle {
        center: P2,
        diameter_mm: f64,
    },
    Ellipse {
        center: P2,
        major_radius_mm: f64,
        minor_radius_mm: f64,
        rotation_deg: Option<f64>,
    },
    Slot {
        start: P2,
        end: P2,
        width_mm: f64,
    },
    ArcSlot {
        start: P2,
        mid: P2,
        end: P2,
        width_mm: f64,
    },
    Spline {
        points: Vec<P2>,
        closed: Option<bool>,
    },
    /// Intersect the model with the sketch plane. The resulting curves stay associated with the model.
    ProjectCut {
        name: String,
    },
    ProjectEdge {
        body: i32,
        edge: i32,
    },
}
request!(FaceRef {
    body: i32,
    face: i32
});
request!(Sketch{
    name:String,
    /// XY, XZ, YZ or a custom work plane. Omit if face is provided.
    plane:Option<String>,face:Option<FaceRef>,entities:Vec<Entity>
});
request!(Path3{name:String,curve:Curve,points_mm:Vec<P3>,bend_radius_mm:Option<f64>});
request!(EntityRef {
    kind: Element,
    index: i32
});
request!(Constraint{
    sketch:String,relation:Relation,first:EntityRef,second:Option<EntityRef>,
    /// Required for dimensions, local sketch coordinates.
    text_mm:Option<P2>,parameter:Option<String>,expression:Option<String>
});
request!(Extrude{
    name:String,sketch:String,operation:Operation,direction:Direction,
    /// Choose exactly one of distance_mm, through_all=true, to_plane or limit.
    limit:Option<Limit>,contours:Option<Vec<i32>>,affected_bodies:Option<Vec<i32>>,
    distance_mm:Option<f64>,through_all:Option<bool>,to_plane:Option<String>,
    opposite_mm:Option<f64>,taper_deg:Option<f64>
});
request!(Revolve {
    name: String,
    sketch: String,
    axis: String,
    /// Supply an angle in (0,360] or a termination limit.
    angle_deg: Option<f64>,
    /// Independent rotation on the other side, using two named revolutions sharing one sketch. Sum <= 360.
    opposite_deg:Option<f64>,
    limit:Option<Limit>,contours:Option<Vec<i32>>,affected_bodies:Option<Vec<i32>>,
    direction: Direction,
    operation: Operation
});
request!(Loft{name:String,rails:Option<Vec<String>>,centerline:Option<String>,start:Option<LoftEnd>,end:Option<LoftEnd>,map_points_mm:Option<Vec<Vec<P3>>>,sections:Vec<String>,operation:Operation,merge_tangent_faces:Option<bool>,closed:Option<bool>});
request!(Sweep{name:String,guide:Option<SweepGuide>,affected_bodies:Option<Vec<i32>>,sketch:String,path:String,segments:Option<Vec<PathSegment3d>>,operation:Operation,twist_deg:Option<f64>,taper_deg:Option<f64>});
request!(Coil{name:String,sketch:String,axis:String,pitch_mm:Option<f64>,turns:Option<f64>,height_mm:Option<f64>,taper_deg:Option<f64>,flat_start:Option<Flat>,flat_end:Option<Flat>,clockwise:bool,reverse:Option<bool>,spiral:Option<bool>,operation:Operation});
request!(ThreadSpec{standard:String,designation:String,class:Option<String>,tapered:Option<bool>,left_handed:Option<bool>});
#[derive(Deserialize, serde::Serialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Recess {
    Counterbore { diameter_mm: f64, depth_mm: f64 },
    Spotface { diameter_mm: f64, depth_mm: f64 },
    Countersink { diameter_mm: f64, angle_deg: f64 },
}
// Pass explicit expressions for variant-valued inputs. Numeric values can
// be rounded through the document's inch display settings before evaluation.
fn drill_mm(length: f64) -> V {
    format!("{length} mm").as_str().into()
}
fn drill_deg(angle: f64) -> V {
    format!("{angle} deg").as_str().into()
}
impl Recess {
    fn native_args(&self, args: &mut Vec<V>) -> &'static str {
        let (prefix, d, value) = match *self {
            Self::Counterbore {
                diameter_mm,
                depth_mm,
            } => ("CBore", diameter_mm, drill_mm(depth_mm)),
            Self::Spotface {
                diameter_mm,
                depth_mm,
            } => ("SpotFace", diameter_mm, drill_mm(depth_mm)),
            Self::Countersink {
                diameter_mm,
                angle_deg,
            } => ("CSink", diameter_mm, drill_deg(angle_deg)),
        };
        args.extend([drill_mm(d), value]);
        prefix
    }
    // Tap diameters depend on the active thread table. For a tapered recess
    // the shoulder depth can only be validated with a known bore diameter.
    fn dimensions(&self, bore: Option<f64>, limit: Option<f64>) -> Result<(f64, Option<f64>)> {
        let (d, depth) = match *self {
            Self::Counterbore {
                diameter_mm,
                depth_mm,
            }
            | Self::Spotface {
                diameter_mm,
                depth_mm,
            } => {
                positive(depth_mm)?;
                (diameter_mm, Some(depth_mm))
            }
            Self::Countersink {
                diameter_mm,
                angle_deg,
            } => {
                ensure!(
                    angle_deg > 0. && angle_deg < 180.,
                    "Countersink angle out of range"
                );
                (
                    diameter_mm,
                    bore.map(|b| (diameter_mm - b) / (2. * (angle_deg.to_radians() / 2.).tan())),
                )
            }
        };
        positive(d)?;
        ensure!(
            d > bore.unwrap_or(0.),
            "Recess diameter must exceed hole diameter"
        );
        if let Some(h) = depth {
            ensure!(
                h.is_finite() && h > 0. && limit.is_none_or(|v| h < v - 1e-9),
                "Recess must be shallower than blind hole"
            );
        }
        Ok((d, depth))
    }
}
request!(Hole{
    name:String,plane:Option<String>,face:Option<FaceRef>,centers_mm:Option<Vec<P2>>,placement:Option<Placement>,clearance:Option<Clearance>,to_face:Option<FaceRef>,extend:Option<bool>,tip_deg:Option<f64>,
    /// Choose diameter_mm, tap or clearance. Omit depth_mm and to_face for through-all.
    diameter_mm:Option<f64>,tap:Option<ThreadSpec>,depth_mm:Option<f64>,
    /// Positive travels along the sketch normal. Negative travels against it.
    direction:Direction,recess:Option<Recess>
});
request!(Thread{name:String,body:i32,face:i32,
    /// Index within this face's boundary, not the body's edge index.
    local_edge:i32,internal:bool,spec:ThreadSpec,reverse:Option<bool>,depth_mm:Option<f64>});
request!(Rib {
    name: String,
    sketch: String,
    thickness_mm: f64,
    draft_deg:Option<f64>, extend:Option<bool>, draft_ends:Option<bool>,body:Option<i32>,side:Option<Direction>,
    web: bool,
    reverse: bool
});
request!(Emboss {
    name: String,
    sketch: String,
    wrap:Option<FaceRef>,
    engrave: bool,
    depth_mm: f64,
    direction: Direction
});
request!(Spacing{axis:String,count:i32,spacing_mm:f64,reverse:Option<bool>});
request!(Grid{name:String,features:Vec<String>,first:Spacing,second:Option<Spacing>});
request!(Polar{name:String,features:Vec<String>,axis:String,count:i32,angle_deg:f64,reverse:Option<bool>});
request!(Mirror{name:String,features:Vec<String>,plane:String});
request!(Shell{name:String,thickness_sets:Option<Vec<Wall>>, body:i32,open_faces:Vec<i32>,thickness_mm:f64,side:ShellSide});
request!(Draft{name:String,body:i32,faces:Vec<i32>,plane:Option<String>,method:Option<DraftMethod>,angle_deg:f64});
request!(Thicken{name:String,body:i32,faces:Vec<i32>,distance_mm:f64,direction:Direction,operation:Operation});
request!(Patch {
    name: String,
    sketch: String
});
request!(Split {
    name: String,
    body: i32,
    plane: Option<String>,work_surface:Option<i32>,faces:Option<Vec<i32>>,remove_positive:Option<bool>
});
request!(Combine{name:String,base:i32,tools:Vec<i32>,operation:Operation,keep_tools:bool});
request!(Rotation {
    axis: String,
    angle_deg: f64
});
request!(Move{name:String,bodies:Vec<i32>,translation_mm:Option<P3>,rotation:Option<Rotation>});
request!(Finish{name:String,body:i32,edges:Vec<i32>,kind:EdgeKind,size_mm:f64});
request!(Edit{feature:String,new_name:Option<String>,suppressed:Option<bool>});
request!(Parameter {
    name: String,
    expression: String,
    units: String
});
request!(Material{library:Option<String>,asset:String});

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EditRequest<T> {
    pub document_id: String,
    /// Optional value from inventor_part_tree. Reject edits after geometry changes.
    pub geometry_version: Option<String>,
    pub input: T,
}

#[derive(Deserialize)]
#[serde(tag = "op", content = "input", deny_unknown_fields)]
pub enum Step {
    #[serde(rename = "rule_fillet")]
    RuleFillet(RuleInput),
    #[serde(rename = "plastic")]
    Plastic(Plastic),
    #[serde(rename = "constrained_path")]
    ConstrainedPath(ConstrainedPath),
    #[serde(rename = "constrained_sketch")]
    Constrained(ConstrainedSketch),
    #[serde(rename = "revise_feature")]
    Revision(Revision),
    #[serde(rename = "sheet_feature")]
    MetalFeature(MetalFeature),
    #[serde(rename = "bend_part")]
    BendPart(BendPart),
    #[serde(rename = "mark")]
    MarkPart(MarkPart),
    #[serde(rename = "decal")]
    PartDecal(PartDecal),
    #[serde(rename = "core_cavity")]
    CoreCavity(CoreCavity),
    #[serde(rename = "client_feature")]
    Composite(Composite),

    #[serde(rename = "cage_solid")]
    Freeform(Freeform),
    #[serde(rename = "planar_solid")]
    PlanarSolid(PlanarSolid),

    #[serde(rename = "insert_ifeature")]
    InsertFeature(InsertFeature),
    #[serde(rename = "apply_styles")]
    StyleBatch(StyleBatch),

    #[serde(rename = "direct_edit")]
    Direct(Direct),
    #[serde(rename = "import_step")]
    StepImport(StepImport),

    #[serde(rename = "surface")]
    SurfaceEdit(SurfaceEdit),

    #[serde(rename = "thread_cut")]
    ThreadCut(ThreadCut),

    #[serde(rename = "derive")]
    Derive(Derive),

    #[serde(rename = "blend")]
    Blend(Blend),
    #[serde(rename = "pattern")]
    AdvancedPattern(AdvancedPattern),

    #[serde(rename = "solid_sweep")]
    SolidSweep(SolidSweep),

    #[serde(rename = "import_sketch")]
    ImportSketch(ImportSketch),

    #[serde(rename = "spatial_curve")]
    SpaceCurve(SpaceCurve),
    #[serde(rename = "spatial_constraint")]
    SpaceConstraint(SpaceConstraint),
    #[serde(rename = "edit_fit_handles")]
    FitHandles(FitHandleEdit),
    #[serde(rename = "insert_fit_points")]
    FitInsert(FitInsert),
    #[serde(rename = "split_fit_spline")]
    FitSplit(FitSplit),
    #[serde(rename = "insert_control_knots")]
    ControlKnots(ControlKnots),
    #[serde(rename = "edit_nurbs")]
    FixedEdit(NurbsEdit),
    #[serde(rename = "edit_spatial_spline")]
    SplineEdit(SplineEdit),

    #[serde(rename = "modify_sketch")]
    SketchEdit(SketchEdit),

    #[serde(rename = "work_geometry")]
    Work(Work),
    #[serde(rename = "sketch")]
    Sketch(Sketch),
    #[serde(rename = "path_3d")]
    Path3(Path3),
    #[serde(rename = "sketch_constraint")]
    Constraint(Constraint),
    #[serde(rename = "extrude")]
    Extrude(Extrude),
    #[serde(rename = "sector_revolve")]
    SectorRevolve(SectorRevolve),
    #[serde(rename = "revolve")]
    Revolve(Revolve),
    #[serde(rename = "loft")]
    Loft(Loft),
    #[serde(rename = "sweep")]
    Sweep(Sweep),
    #[serde(rename = "coil")]
    Coil(Coil),
    #[serde(rename = "hole")]
    Hole(Hole),
    #[serde(rename = "thread")]
    Thread(Thread),
    #[serde(rename = "rib")]
    Rib(Rib),
    #[serde(rename = "emboss")]
    Emboss(Emboss),
    #[serde(rename = "rectangular_pattern")]
    Grid(Grid),
    #[serde(rename = "circular_pattern")]
    Polar(Polar),
    #[serde(rename = "mirror")]
    Mirror(Mirror),
    #[serde(rename = "shell")]
    Shell(Shell),
    #[serde(rename = "draft")]
    Draft(Draft),
    #[serde(rename = "thicken")]
    Thicken(Thicken),
    #[serde(rename = "boundary_patch")]
    Patch(Patch),
    #[serde(rename = "split_body")]
    Split(Split),
    #[serde(rename = "combine")]
    Combine(Combine),
    #[serde(rename = "move_bodies")]
    Move(Move),
    #[serde(rename = "finish_edges")]
    Finish(Finish),
    #[serde(rename = "edit_feature")]
    Edit(Edit),
    #[serde(rename = "add_parameter")]
    Parameter(Parameter),
    #[serde(rename = "set_material")]
    Material(Material),
}
request!(RecipeEntry{
    /// Modeling tool suffix. rule_fillet, plastic, bend_part, mark, decal, core_cavity, client_feature, revise_feature, sheet_feature, cage_solid, planar_solid, insert_ifeature, apply_styles, direct_edit, import_step, surface, thread_cut, derive, blend, pattern, solid_sweep, import_sketch, spatial_curve, spatial_constraint, edit_spatial_spline, insert_control_knots, edit_fit_handles, insert_fit_points, split_fit_spline, edit_nurbs, modify_sketch, work_geometry, sketch, constrained_sketch, constrained_path, path_3d, sketch_constraint, extrude, revolve, sector_revolve, loft, sweep, coil, hole, thread, rib, emboss, rectangular_pattern, circular_pattern, mirror, shell, draft, thicken, boundary_patch, split_body, combine, move_bodies, finish_edges, edit_feature, add_parameter, set_material.
    op:String,
    /// Exact fields inside the matching tool's input object.
    input:serde_json::Map<String,Value>
});
request!(Recipe{
    /// Omit to create a new part. Supply the exact document_id to edit an existing part.
    document_id:Option<String>,geometry_version:Option<String>,
    /// Ordered objects {"op":"sketch","input":{...}}. Use the corresponding inventor_* tool's input schema. No nested recipes.
    steps:Vec<RecipeEntry>
});
pub struct Job {
    key: Option<String>,
    version: Option<String>,
    steps: Vec<Step>,
}
impl Job {
    pub fn single<T>(p: EditRequest<T>, wrap: fn(T) -> Step) -> Self {
        Self {
            key: Some(p.document_id),
            version: p.geometry_version,
            steps: vec![wrap(p.input)],
        }
    }
    pub fn parse(p: Recipe) -> Result<Self> {
        ensure!(
            (1..=128).contains(&p.steps.len()),
            "Expected 1-128 modeling steps"
        );
        let steps = p
            .steps
            .into_iter()
            .enumerate()
            .map(|(i, item)| {
                serde_json::from_value(json!({"op":item.op,"input":item.input}))
                    .with_context(|| format!("Step {} has invalid input", i + 1))
            })
            .collect::<Result<_>>()?;
        Ok(Self {
            key: p.document_id,
            version: p.geometry_version,
            steps,
        })
    }
    fn needs_metal(&self) -> bool {
        self.steps
            .iter()
            .any(|step| matches!(step, Step::MetalFeature(_)))
    }
    pub fn execute(self, a: &Obj) -> Result<Value> {
        let sheet = self.needs_metal();
        let created = self.key.is_none();
        let d = if let Some(key) = self.key {
            target(a, &key, &[PART])?
        } else if sheet {
            new_metal_doc(a)?
        } else {
            new_doc(a, PART)?
        };
        ensure!(
            !sheet || d.text("SubType")?.eq_ignore_ascii_case(SHEET),
            "sheet_feature requires a sheet metal IPT"
        );
        let c = d.obj("ComponentDefinition")?;
        if let Some(expected) = self.version {
            ensure!(
                c.text("ModelGeometryVersion")? == expected,
                "Geometry changed. Refresh indices before editing."
            );
        }
        if !created && let Some(Step::FitHandles(edit)) = self.steps.first() {
            edit.preflight(a, &d)?;
        }
        cleanup_new(created, &d, || {
            transaction(a, &d, "MCP 3D model", || {
                let ctx = Ctx { a, d: &d, c: &c };
                let mut results = vec![];
                for (i, step) in self.steps.iter().enumerate() {
                    let value = ctx
                        .run(step)
                        .with_context(|| format!("Step {} failed", i + 1))?;
                    if d.flag("RequiresUpdate")? {
                        ensure!(
                            bool::try_from(&d.call("Update2", vec![false.into()])?)?,
                            "Failed to recompute step {}",
                            i + 1
                        );
                    }
                    results.push(value);
                }
                Ok(
                    json!({"steps":results,"bodies":c.obj("SurfaceBodies")?.int("Count")?,"geometry_version":c.text("ModelGeometryVersion")?}),
                )
            })
        })
    }
}
struct Ctx<'a> {
    a: &'a Obj,
    d: &'a Obj,
    c: &'a Obj,
}
impl Ctx<'_> {
    fn plane(&self, name: &str) -> Result<Obj> {
        let planes = self.c.obj("WorkPlanes")?;
        match name.to_ascii_uppercase().as_str() {
            "XY" => planes.item(3),
            "XZ" => planes.item(2),
            "YZ" => planes.item(1),
            _ => planes.item(name),
        }
    }
    fn axis(&self, name: &str) -> Result<Obj> {
        let axes = self.c.obj("WorkAxes")?;
        match name.to_ascii_uppercase().as_str() {
            "X" => axes.item(1),
            "Y" => axes.item(2),
            "Z" => axes.item(3),
            _ => axes.item(name),
        }
    }
    fn body(&self, i: i32) -> Result<Obj> {
        self.c.obj("SurfaceBodies")?.item(i)
    }
    fn collection(&self) -> Result<Obj> {
        self.a
            .obj("TransientObjects")?
            .make("CreateObjectCollection", vec![])
    }
    fn sketch(&self, name: &str) -> Result<Obj> {
        self.c.obj("Sketches")?.item(name)
    }
    fn p2(&self, p: P2) -> Result<Obj> {
        point(self.a, p[0], p[1])
    }
    fn p3(&self, p: P3) -> Result<Obj> {
        self.a.obj("TransientGeometry")?.make(
            "CreatePoint",
            p.into_iter().map(|v| (v / 10.).into()).collect(),
        )
    }
    fn unit(&self, v: P3) -> Result<Obj> {
        self.a
            .obj("TransientGeometry")?
            .make("CreateUnitVector", v.into_iter().map(V::from).collect())
    }
}
