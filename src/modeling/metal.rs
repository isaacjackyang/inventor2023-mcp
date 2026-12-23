//! Native features on a sheet metal IPT, within the same transaction as its sketches.
use super::*;
mod corners;
mod edit;
mod loft;
mod rip;
mod roll;
use crate::com::Dispatch;
use check::{Symbols, index, indices};
pub use corners::*;
pub use edit::{SheetEdit, SheetEdits, sheet_edit, sheet_edits};
pub use loft::*;
pub use rip::*;
pub use roll::*;
choices!(BendSite { Center, Start, End });
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum HemType {
    Single { gap_mm: f64, length_mm: f64 },
    Double { gap_mm: f64, length_mm: f64 },
    Rolled { radius_mm: f64, angle_deg: f64 },
    Teardrop { radius_mm: f64, angle_deg: f64 },
}
impl HemType {
    fn parameters(&self) -> Result<(&'static str, f64, f64)> {
        use HemType::*;
        match self {
            Single {
                gap_mm: g,
                length_mm: l,
            }
            | Double {
                gap_mm: g,
                length_mm: l,
            } => {
                positive(*l)?;
                ensure!((0.0..=100000.).contains(g), "Invalid hem gap");
                Ok((
                    if matches!(self, Single { .. }) {
                        "SetSingleHemType"
                    } else {
                        "SetDoubleHemType"
                    },
                    g / 10.,
                    l / 10.,
                ))
            }
            Rolled {
                radius_mm: r,
                angle_deg: a,
            }
            | Teardrop {
                radius_mm: r,
                angle_deg: a,
            } => {
                positive(*r)?;
                ensure!(*a > 0. && *a < 360., "Invalid hem angle");
                Ok((
                    if matches!(self, Rolled { .. }) {
                        "SetRolledHemType"
                    } else {
                        "SetTeardropHemType"
                    },
                    r / 10.,
                    a.to_radians(),
                ))
            }
        }
    }
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum MetalCut {
    Through {
        direction: Direction,
    },
    Distance {
        distance_mm: f64,
        direction: Direction,
    },
    AcrossBends {
        distance_mm: f64,
    },
    Next {
        direction: Direction,
    },
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum MetalOp {
    /// Two edges for a seam. Select one or two edges for a ripped corner.
    Corner {
        body: i32,
        edges: Vec<i32>,
        ripped: bool,
        gap_mm: Option<f64>,
        style: Option<SeamStyle>,
        measure: Option<GapMeasure>,
        overlap_percent: Option<f64>,
        aligned: Option<bool>,
    },
    CornerRound {
        body: i32,
        groups: Vec<RoundSet>,
    },
    CornerChamfer {
        body: i32,
        bevel: CornerBevel,
    },
    /// Select a sheet face, not a thickness face.
    Rip {
        body: i32,
        face: i32,
        mode: RipMode,
    },
    LoftedFlange {
        profiles: [FlangeSection; 2],
        output: FlangeOutput,
        /// Omit for a new solid. Supply one existing body to join.
        join_body: Option<i32>,
        thickness_mm: Option<f64>,
        radius_mm: Option<f64>,
        direction: Option<Direction>,
        converge: Option<bool>,
    },
    Face {
        sketch: String,
        thickness_mm: Option<f64>,
        direction: Option<Direction>,
    },
    ContourFlange {
        sketch: String,
        curves: Vec<EntityRef>,
        distance_mm: f64,
        direction: Direction,
        thickness_mm: Option<f64>,
        radius_mm: Option<f64>,
    },
    Flange {
        body: i32,
        edges: Vec<i32>,
        angle_deg: f64,
        height_mm: f64,
        radius_mm: Option<f64>,
    },
    Bend {
        body: i32,
        edges: Vec<i32>,
        extend: Option<bool>,
        radius_mm: Option<f64>,
    },
    Hem {
        body: i32,
        edges: Vec<i32>,
        style: HemType,
        edge_side: Option<bool>,
        width_mm: Option<f64>,
    },
    Fold {
        sketch: String,
        line: i32,
        angle_deg: f64,
        radius_mm: Option<f64>,
        positive_side: Option<bool>,
        positive_direction: Option<bool>,
        location: Option<BendSite>,
    },
    Cut {
        sketch: String,
        extent: MetalCut,
        normal_to_flat: Option<bool>,
    },
    Unfold {
        body: i32,
        stationary_face: i32,
        bends: Option<Vec<i32>>,
    },
    Refold {
        body: i32,
        stationary_face: i32,
        bends: Option<Vec<i32>>,
    },
    Punch {
        sketch: String,
        points: Vec<i32>,
        tool: InsertFeature,
        angle_deg: Option<f64>,
        across_bends: Option<bool>,
    },
}
request!(MetalFeature {
    name: String,
    feature: MetalOp
});
fn angle(d: f64) -> Result<()> {
    ensure!(
        d > 0. && d < 180.,
        "Bend angle must be between 0 and 180 degrees"
    );
    Ok(())
}
fn optional_mm(n: Option<f64>) -> Result<()> {
    if let Some(v) = n {
        positive(v)?
    }
    Ok(())
}
impl MetalFeature {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        use MetalOp::*;
        match &self.feature {
            Corner {
                body,
                edges,
                ripped,
                gap_mm,
                style,
                overlap_percent,
                ..
            } => {
                index(*body)?;
                indices(edges)?;
                ensure!(
                    edges.len() == 2 || (*ripped && edges.len() == 1),
                    "Select two seam edges or one or two ripped corner edges"
                );
                if let Some(mm) = gap_mm {
                    ensure!((0.0..=100000.).contains(mm), "Invalid corner gap");
                }
                if let Some(percent) = overlap_percent {
                    ensure!(
                        matches!(style, Some(SeamStyle::Overlap | SeamStyle::ReverseOverlap))
                            && (0.0..=100.).contains(percent),
                        "Select overlap or reverse_overlap with a percentage from 0 to 100"
                    );
                }
                s.budget += edges.len();
            }
            CornerRound { body, groups } => {
                index(*body)?;
                s.budget += corners::check_sets(groups)?;
            }
            CornerChamfer { body, bevel } => {
                index(*body)?;
                s.budget += bevel.check()?;
            }
            Rip { body, face, mode } => {
                index(*body)?;
                index(*face)?;
                mode.check(s)?;
            }
            LoftedFlange {
                profiles,
                output,
                join_body,
                thickness_mm,
                radius_mm,
                ..
            } => {
                output.check(s, profiles, *join_body, *thickness_mm)?;
                optional_mm(*radius_mm)?;
            }
            Face {
                sketch,
                thickness_mm,
                ..
            } => {
                s.needs("sketch", sketch)?;
                optional_mm(*thickness_mm)?;
            }
            ContourFlange {
                sketch,
                curves,
                distance_mm,
                thickness_mm,
                radius_mm,
                ..
            } => {
                s.needs("sketch", sketch)?;
                s.budget += route::planar_curves(curves)?;
                positive(*distance_mm)?;
                optional_mm(*thickness_mm)?;
                optional_mm(*radius_mm)?;
            }
            Flange {
                body,
                edges,
                angle_deg,
                height_mm,
                radius_mm,
            } => {
                index(*body)?;
                indices(edges)?;
                s.budget += edges.len();
                angle(*angle_deg)?;
                positive(*height_mm)?;
                optional_mm(*radius_mm)?;
            }
            Bend {
                body,
                edges,
                radius_mm,
                ..
            } => {
                index(*body)?;
                indices(edges)?;
                ensure!(edges.len() <= 2, "A bend requires one or two edges");
                optional_mm(*radius_mm)?;
            }
            Hem {
                body,
                edges,
                style,
                width_mm,
                ..
            } => {
                index(*body)?;
                indices(edges)?;
                s.budget += edges.len();
                optional_mm(*width_mm)?;
                style.parameters()?;
            }
            Fold {
                sketch,
                line,
                angle_deg,
                radius_mm,
                ..
            } => {
                s.needs("sketch", sketch)?;
                index(*line)?;
                angle(*angle_deg)?;
                optional_mm(*radius_mm)?;
            }
            Cut { sketch, extent, .. } => {
                s.needs("sketch", sketch)?;
                if let MetalCut::Distance { distance_mm, .. }
                | MetalCut::AcrossBends { distance_mm } = extent
                {
                    positive(*distance_mm)?
                }
            }
            Unfold {
                body,
                stationary_face,
                bends,
            }
            | Refold {
                body,
                stationary_face,
                bends,
            } => {
                index(*body)?;
                index(*stationary_face)?;
                if let Some(ids) = bends {
                    indices(ids)?;
                    s.budget += ids.len();
                }
            }
            Punch {
                sketch,
                points,
                tool,
                angle_deg,
                ..
            } => {
                s.needs("sketch", sketch)?;
                indices(points)?;
                s.budget += points.len();
                tool.check_bindings(s)?;
                ensure!(
                    angle_deg.unwrap_or(0.).abs() <= 360.,
                    "Invalid punch rotation"
                );
                ensure!(
                    tool.name == self.name,
                    "Set tool.name to the punch feature name"
                );
            }
        }
        s.add("feature", &self.name)
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        use MetalOp::*;
        let sheet = x.c.interface(Dispatch::SheetDefinition)?;
        let features = sheet.obj("Features")?.interface(Dispatch::SheetFeatures)?;
        let thickness = |v: Option<f64>| -> Result<()> {
            if let Some(mm) = v {
                ensure!(
                    sheet.obj("SurfaceBodies")?.int("Count")? == 0,
                    "Set thickness only on the initial feature. Use sheet_style for existing bodies"
                );
                sheet.set("UseSheetMetalStyleThickness", false)?;
                sheet.obj("Thickness")?.set("Value", mm / 10.)?;
            }
            Ok(())
        };
        let create = |coll: &Obj, def: Obj, r: Option<f64>| -> Result<Obj> {
            if let Some(mm) = r {
                def.set("BendRadius", mm / 10.)?;
            }
            coll.make("Add", vec![def.as_arg()])
        };
        let result = match &self.feature {
            Corner {
                body,
                edges,
                ripped,
                gap_mm,
                style,
                measure,
                overlap_percent,
                aligned,
            } => {
                let all = features.obj("CornerFeatures")?;
                let def = all.make(
                    "CreateCornerDefinition",
                    vec![x.edges(*body, edges)?.as_arg(), (*ripped).into()],
                )?;
                if let Some(v) = style {
                    def.set("CornerType", v.code())?;
                }
                if let Some(v) = measure {
                    def.set("CornerDefinitionType", v.code())?;
                }
                if let Some(mm) = gap_mm {
                    def.set("GapWidth", mm / 10.)?;
                }
                if let Some(v) = overlap_percent {
                    def.set("PercentOverlap", *v)?;
                }
                if let Some(v) = aligned {
                    def.set("AlignedCornerExtension", *v)?;
                }
                ensure!(
                    def.flag("IsRippedCorner")? == *ripped,
                    "Corner type changed"
                );
                corners::verify(&x.body(*body)?, edges, &def.obj("Edges")?)?;
                all.make("Add", vec![def.as_arg()])?
            }
            CornerRound { body, groups } => corners::round(x, &features, *body, groups)?,
            CornerChamfer { body, bevel } => bevel.make(x, &features, *body)?,
            Rip { body, face, mode } => mode.make(x, &features, *body, *face)?,
            LoftedFlange {
                profiles,
                output,
                join_body,
                thickness_mm,
                radius_mm,
                direction,
                converge,
            } => {
                thickness(*thickness_mm)?;
                let all = features.obj("LoftedFlangeFeatures")?;
                let def =
                    output.definition(x, &all, profiles, *join_body, *direction, *converge)?;
                create(&all, def, *radius_mm)?
            }
            Face {
                sketch,
                thickness_mm,
                direction,
            } => {
                thickness(*thickness_mm)?;
                let c = features.obj("FaceFeatures")?;
                let f = c.make(
                    "CreateFaceFeatureDefinition",
                    vec![x.profile(sketch, false)?.as_arg()],
                )?;
                if let Some(d) = direction {
                    f.set("Direction", d.code())?;
                }
                create(&c, f, None)?
            }
            ContourFlange {
                sketch,
                curves,
                distance_mm,
                direction,
                thickness_mm,
                radius_mm,
            } => {
                thickness(*thickness_mm)?;
                let c = features.obj("ContourFlangeFeatures")?;
                let path = route::planar_path(x, sketch, curves)?;
                let f = c.make("CreateContourFlangeDefinition", vec![path.as_arg()])?;
                f.call(
                    "SetDistanceExtent",
                    vec![(distance_mm / 10.).into(), direction.code()],
                )?;
                create(&c, f, *radius_mm)?
            }
            Flange {
                body,
                edges,
                angle_deg,
                height_mm,
                radius_mm,
            } => {
                let c = features.obj("FlangeFeatures")?;
                let f = c.make(
                    "CreateFlangeDefinition",
                    vec![
                        x.edges(*body, edges)?.as_arg(),
                        angle_deg.to_radians().into(),
                        (height_mm / 10.).into(),
                    ],
                )?;
                create(&c, f, *radius_mm)?
            }
            Bend {
                body,
                edges,
                extend,
                radius_mm,
            } => {
                let c = features.obj("BendFeatures")?;
                let f = c.make(
                    "CreateBendDefinition",
                    vec![x.edges(*body, edges)?.as_arg()],
                )?;
                if let Some(v) = extend {
                    f.set("ExtendFaces", *v)?;
                }
                create(&c, f, *radius_mm)?
            }
            Hem {
                body,
                edges,
                style,
                edge_side,
                width_mm,
            } => {
                let c = features.obj("HemFeatures")?;
                let f = c.make("CreateHemDefinition", vec![x.edges(*body, edges)?.as_arg()])?;
                let (method, u, v) = style.parameters()?;
                f.call(method, vec![u.into(), v.into()])?;
                if let Some(side) = edge_side {
                    f.set("IsOnEdgeSide", *side)?;
                }
                if let Some(mm) = width_mm {
                    f.call("SetCenteredWidthExtent", vec![(mm / 10.).into()])?;
                }
                create(&c, f, None)?
            }
            Fold {
                sketch,
                line,
                angle_deg,
                radius_mm,
                positive_side,
                positive_direction,
                location,
            } => {
                let c = features.obj("FoldFeatures")?;
                let bend = x.sketch(sketch)?.obj("SketchLines")?.item(*line)?;
                let f = c.make(
                    "CreateFoldDefinition",
                    vec![bend.as_arg(), angle_deg.to_radians().into()],
                )?;
                if let Some(site) = location {
                    f.set(
                        "BendLocation",
                        match site {
                            BendSite::Center => 75777,
                            BendSite::Start => 75778,
                            BendSite::End => 75779,
                        },
                    )?;
                }
                if let Some(v) = positive_side {
                    f.set("IsPositiveBendSide", *v)?;
                }
                if let Some(v) = positive_direction {
                    f.set("IsPositiveBendDirection", *v)?;
                }
                create(&c, f, *radius_mm)?
            }
            Cut {
                sketch,
                extent,
                normal_to_flat,
            } => {
                let c = features.obj("CutFeatures")?;
                let f = c.make(
                    "CreateCutDefinition",
                    vec![x.profile(sketch, false)?.as_arg()],
                )?;
                match extent {
                    MetalCut::Through { direction } => {
                        f.call("SetThroughAllExtent", vec![direction.code()])?
                    }
                    MetalCut::Next { direction } => {
                        f.call("SetToNextExtent", vec![direction.code()])?
                    }
                    MetalCut::Distance {
                        distance_mm,
                        direction,
                    } => f.call(
                        "SetDistanceExtent",
                        vec![(distance_mm / 10.).into(), direction.code()],
                    )?,
                    MetalCut::AcrossBends { distance_mm } => {
                        f.call("SetCutAcrossBendsExtent", vec![(distance_mm / 10.).into()])?
                    }
                };
                if let Some(v) = normal_to_flat {
                    f.set("CutNormalToFlat", *v)?;
                }
                create(&c, f, None)?
            }
            Unfold {
                body,
                stationary_face,
                bends,
            }
            | Refold {
                body,
                stationary_face,
                bends,
            } => {
                let refold = matches!(&self.feature, Refold { .. });
                let fixed = x.body(*body)?.obj("Faces")?.item(*stationary_face)?;
                ensure!(
                    fixed.int("SurfaceType")? == 5890,
                    "Select a planar stationary face"
                );
                let mut args = vec![fixed.as_arg()];
                if let Some(ids) = bends {
                    let all = sheet.obj("Bends")?;
                    let list = x.collection()?;
                    for &id in ids {
                        let bend = all.item(id)?;
                        ensure!(
                            bend.flag("IsFlat")? == refold,
                            "Wrong fold state for bend {id}"
                        );
                        list.call("Add", vec![bend.as_arg()])?;
                    }
                    args.push(list.as_arg());
                }
                features
                    .obj(if refold {
                        "RefoldFeatures"
                    } else {
                        "UnfoldFeatures"
                    })?
                    .make("Add", args)?
            }
            Punch {
                sketch,
                points,
                tool,
                angle_deg,
                across_bends,
            } => {
                let c = features.obj("PunchToolFeatures")?;
                let all = x.sketch(sketch)?.obj("SketchPoints")?;
                let centers = x.collection()?;
                for &i in points {
                    let pt = all.item(i)?;
                    ensure!(
                        !pt.flag("Reference")? && pt.obj("AttachedEntities")?.int("Count")? == 0,
                        "Specify isolated punch centers"
                    );
                    pt.set("HoleCenter", true)?;
                    centers.call("Add", vec![pt.as_arg()])?;
                }
                let def = tool.definition(x, &c)?;
                ensure!(def.flag("IsPunchTool")?, "Not a punch tool definition");
                c.make(
                    "Add",
                    vec![
                        centers.as_arg(),
                        def.as_arg(),
                        angle_deg.unwrap_or(0.).to_radians().into(),
                        across_bends.unwrap_or(false).into(),
                    ],
                )?
            }
        };
        finish_feature(result, &self.name)
    }
}
