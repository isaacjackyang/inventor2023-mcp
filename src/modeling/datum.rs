use super::check::{Symbols, coord, index};
use super::*;
mod assembly;
pub(in crate::modeling) use assembly::visit_assembly_path;
pub use assembly::{AssemblyDatums, assembly_datums};
mod axis_plane;
pub use axis_plane::{AxisPlanePlan, axis_plane_plan};

choices!(Datum {
    LineTangentPlane,
    ParallelAxis,
    ProjectedAxis,
    CurveIntersection,
    VertexPoint,
    ThreePointPlane,
    MidPlane,
    TangentPlane,
    NormalPlane,
    PlaneThroughPoint,
    PlaneThroughLines,
    PlaneThroughAxisPoint,
    PointTangentPlane,
    TorusPlane,
    TwoPointAxis,
    TwoPlaneAxis,
    NormalAxis,
    EdgeAxis,
    NormalSurfaceAxis,
    ThreePlanePoint,
    AxesIntersection,
    EdgeMidpoint,
    EdgeCentroid,
    SphereCenter,
    TorusCenter,
    Ucs
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Support {
    Point { name: String },
    Plane { name: String },
    Axis { name: String },
    Face { body: i32, index: i32 },
    Edge { body: i32, index: i32 },
    Vertex { body: i32, index: i32 },
}
impl Support {
    pub(super) fn check(&self, s: &mut Symbols) -> Result<char> {
        Ok(match self {
            Self::Point { name } => {
                s.needs("point", name)?;
                'P'
            }
            Self::Plane { name } => {
                s.needs("plane", name)?;
                'F'
            }
            Self::Axis { name } => {
                s.needs("axis", name)?;
                'L'
            }
            Self::Face { body, index: i }
            | Self::Edge { body, index: i }
            | Self::Vertex { body, index: i } => {
                index(*body)?;
                index(*i)?;
                match self {
                    Self::Face { .. } => 'F',
                    Self::Edge { .. } => 'E',
                    _ => 'P',
                }
            }
        })
    }
    pub(super) fn get(&self, x: &Ctx<'_>) -> Result<Obj> {
        match self {
            Self::Point { name } => x.c.obj("WorkPoints")?.item(name.as_str()),
            Self::Axis { name } => x.axis(name),
            Self::Plane { name } => x.plane(name),
            Self::Face { body, index } => x.body(*body)?.obj("Faces")?.item(*index),
            Self::Edge { body, index } => x.body(*body)?.obj("Edges")?.item(*index),
            Self::Vertex { body, index } => x.body(*body)?.obj("Vertices")?.item(*index),
        }
    }
}
impl Datum {
    pub(super) fn spec(self) -> (&'static str, &'static str, &'static str) {
        use Datum::*;
        match self {
            LineTangentPlane => ("plane", "ByLineAndTangent", "LF"),
            ParallelAxis => ("axis", "ByLineAndPoint", "LP"),
            ProjectedAxis => ("axis", "ByLineAndPlane", "LF"),
            CurveIntersection => ("point", "ByCurveAndEntity", "EF"),
            VertexPoint => ("point", "ByPoint", "P"),
            ThreePointPlane => ("plane", "ByThreePoints", "PPP"),
            MidPlane => ("plane", "ByTwoPlanes", "FF"),
            TangentPlane => ("plane", "ByPlaneAndTangent", "FF"),
            NormalPlane => ("plane", "ByNormalToCurve", "EP"),
            PlaneThroughPoint => ("plane", "ByPlaneAndPoint", "FP"),
            PlaneThroughLines => ("plane", "ByTwoLines", "LL"),
            PlaneThroughAxisPoint => ("plane", "ByLineAndPoint", "LP"),
            PointTangentPlane => ("plane", "ByPointAndTangent", "PF"),
            TorusPlane => ("plane", "ByTorusMidPlane", "F"),
            TwoPointAxis => ("axis", "ByTwoPoints", "PP"),
            TwoPlaneAxis => ("axis", "ByTwoPlanes", "FF"),
            NormalAxis => ("axis", "ByPointAndPlane", "PF"),
            EdgeAxis => ("axis", "ByAnalyticEdge", "E"),
            NormalSurfaceAxis => ("axis", "ByNormalToSurface", "FP"),
            ThreePlanePoint => ("point", "ByThreePlanes", "FFF"),
            AxesIntersection => ("point", "ByTwoLines", "LL"),
            EdgeMidpoint => ("point", "ByMidPoint", "E"),
            EdgeCentroid => ("point", "AtCentroid", "E"),
            SphereCenter => ("point", "BySphereCenterPoint", "F"),
            TorusCenter => ("point", "ByTorusCenterPoint", "F"),
            Ucs => ("ucs", "ByThreePoints", "PPP"),
        }
    }
    pub(super) fn validate(
        self,
        s: &mut Symbols,
        name: &str,
        refs: &[Support],
        near: Option<P3>,
        redefine: bool,
    ) -> Result<()> {
        use Datum::*;
        let (kind, _, pattern) = self.spec();
        ensure!(
            near.is_some() || !matches!(self, TangentPlane | LineTangentPlane | CurveIntersection),
            "Tangent plane or curve intersection requires near_mm to resolve the solution"
        );
        if let Some(p) = near {
            ensure!(
                matches!(
                    self,
                    TangentPlane | MidPlane | LineTangentPlane | CurveIntersection
                ),
                "Unexpected proximity point"
            );
            coord(p)?;
        }
        ensure!(
            if self == EdgeCentroid {
                (1..=256).contains(&refs.len())
            } else {
                refs.len() == pattern.len()
            },
            "Expected {pattern} where P is point/vertex, L axis, F plane/face, E edge"
        );
        let mut seen = HashSet::new();
        let mut dependencies = vec![];
        if self == VertexPoint {
            ensure!(
                matches!(refs.first(), Some(Support::Vertex { .. })),
                "Vertex point requires a vertex"
            );
        }
        for (i, r) in refs.iter().enumerate() {
            let expected = pattern.as_bytes()[i % pattern.len()] as char;
            let actual = r.check(s)?;
            ensure!(
                actual == expected || (actual == 'E' && (expected == 'L' || self == Ucs)),
                "Incorrect support {} for {self:?}",
                i + 1
            );
            let key = match r {
                Support::Point { name: n }
                | Support::Plane { name: n }
                | Support::Axis { name: n } => {
                    let k = match r {
                        Support::Point { .. } => "point",
                        Support::Axis { .. } => "axis",
                        _ => "plane",
                    };
                    ensure!(
                        kind != k || n.to_lowercase() != name.to_lowercase(),
                        "Self reference"
                    );
                    let key = format!("{k}:{}", n.to_lowercase());
                    dependencies.push(key.clone());
                    key
                }
                Support::Face { body, index } => format!("f{body}:{index}"),
                Support::Vertex { body, index } => format!("v{body}:{index}"),
                Support::Edge { body, index } => format!("e{body}:{index}"),
            };
            ensure!(seen.insert(key), "Repeated support");
        }
        if matches!(
            self,
            TangentPlane
                | LineTangentPlane
                | PointTangentPlane
                | TorusPlane
                | SphereCenter
                | TorusCenter
        ) {
            ensure!(
                matches!(refs.last(), Some(Support::Face { .. })),
                "A curved face is required"
            );
        }
        if redefine {
            s.needs(kind, name)?;
        } else {
            s.add(kind, name)?;
        }
        s.work_dependencies(kind, name, dependencies)
    }
}
impl Ctx<'_> {
    pub(super) fn derived(
        &self,
        name: &str,
        m: Datum,
        refs: &[Support],
        near: Option<P3>,
        redefine: bool,
    ) -> Result<Value> {
        if m == Datum::PlaneThroughAxisPoint {
            return axis_plane::build(self, name, refs, redefine);
        }
        let (kind, suffix, pattern) = m.spec();
        let coll = self.c.obj(match kind {
            "plane" => "WorkPlanes",
            "point" => "WorkPoints",
            "axis" => "WorkAxes",
            _ => "UserCoordinateSystems",
        })?;
        let mut args = vec![];
        if m == Datum::EdgeCentroid {
            let edges = self
                .a
                .obj("TransientObjects")?
                .make("CreateEdgeCollection", vec![])?;
            for r in refs {
                edges.call("Add", vec![r.get(self)?.as_arg()])?;
            }
            args.push(edges.as_arg());
        } else {
            for (r, expected) in refs.iter().zip(pattern.bytes()) {
                let entity = r.get(self)?;
                if expected == b'L' && matches!(r, Support::Edge { .. }) {
                    ensure!(
                        entity.int("GeometryType")? == 5123,
                        "Expected a linear edge"
                    );
                }
                if m == Datum::CurveIntersection
                    && expected == b'F'
                    && matches!(r, Support::Face { .. })
                    && entity.int("SurfaceType")? != 5890
                {
                    ensure!(
                        refs[0].get(self)?.int("GeometryType")? == 5123,
                        "Nonplanar faces require a linear intersecting edge"
                    );
                }
                args.push(entity.as_arg());
            }
        }
        if let Some(p) = near {
            args.push(self.p3(p)?.as_arg());
        }
        let obj = if redefine {
            let o = coll.item(name)?;
            match m {
                Datum::Ucs => {
                    o.obj("Definition")?.call("SetByThreePoints", args)?;
                }
                Datum::NormalAxis => {
                    args.reverse();
                    o.call("SetByNormalToSurface", args)?;
                }
                _ => {
                    o.call(&format!("Set{suffix}"), args)?;
                }
            }
            o
        } else {
            let o = if m == Datum::Ucs {
                let def = coll.make("CreateDefinition", vec![])?;
                def.call("SetByThreePoints", args)?;
                coll.make("Add", vec![def.as_arg()])?
            } else {
                coll.make(&format!("Add{suffix}"), args)?
            };
            o.set("Name", name)?;
            o
        };
        Ok(
            json!({"work_geometry":obj.text("Name")?,"kind":kind,"redefined":redefine,"health":obj.int("HealthStatus")?}),
        )
    }
}
