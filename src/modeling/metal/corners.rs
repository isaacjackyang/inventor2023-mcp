//! Native sheet-metal corners. Inventor may silently discard non-corner
//! edges, so check the definition against the requested topology before Add.
use super::*;

choices!(SeamStyle {
    NoOverlap,
    Overlap,
    ReverseOverlap
});
choices!(GapMeasure { Maximum, FaceEdge });
request!(RoundSet {edges:Vec<i32>, radius_mm:f64});

#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum CornerBevel {
    Distance {
        edges: Vec<i32>,
        distance_mm: f64,
    },
    DistanceAngle {
        edges: Vec<i32>,
        face: i32,
        distance_mm: f64,
        angle_deg: f64,
    },
    TwoDistances {
        edge: i32,
        face: i32,
        first_mm: f64,
        second_mm: f64,
    },
}

impl SeamStyle {
    pub(super) fn code(self) -> i32 {
        match self {
            Self::Overlap => 76033,
            Self::NoOverlap => 76034,
            Self::ReverseOverlap => 76035,
        }
    }
}
impl GapMeasure {
    pub(super) fn code(self) -> i32 {
        match self {
            Self::Maximum => 79105,
            Self::FaceEdge => 79106,
        }
    }
}

pub(super) fn check_sets(sets: &[RoundSet]) -> Result<usize> {
    ensure!((1..=512).contains(&sets.len()), "Use 1-512 corner groups");
    let mut all = Vec::new();
    for set in sets {
        positive(set.radius_mm)?;
        ensure!(
            !set.edges.is_empty() && all.len() + set.edges.len() <= 512,
            "Select 1-512 corner edges in total, no empty groups"
        );
        all.extend_from_slice(&set.edges);
    }
    indices(&all)?;
    Ok(all.len())
}

pub(super) fn verify(body: &Obj, ids: &[i32], actual: &Obj) -> Result<()> {
    ensure!(
        actual.int("Count")? as usize == ids.len(),
        "Inventor did not accept every selected corner edge"
    );
    let edges = body.obj("Edges")?;
    let mut keys = HashSet::new();
    for &id in ids {
        keys.insert(edges.item(id)?.int("TransientKey")?);
    }
    for i in 1..=ids.len() as i32 {
        ensure!(
            keys.remove(&actual.item(i)?.int("TransientKey")?),
            "Corner edge selection changed"
        );
    }
    ensure!(keys.is_empty(), "Missing corner edges");
    Ok(())
}

pub(super) fn round(x: &Ctx<'_>, features: &Obj, body: i32, sets: &[RoundSet]) -> Result<Obj> {
    let all = features.obj("CornerRoundFeatures")?;
    let first = sets.first().context("No corner round groups")?;
    let def = all.make(
        "CreateCornerRoundDefinition",
        vec![
            x.edges(body, &first.edges)?.as_arg(),
            (first.radius_mm / 10.).into(),
        ],
    )?;
    for set in &sets[1..] {
        def.make(
            "AddEdgeSet",
            vec![
                x.edges(body, &set.edges)?.as_arg(),
                (set.radius_mm / 10.).into(),
            ],
        )?;
    }
    ensure!(
        def.int("EdgeSetCount")? as usize == sets.len(),
        "Corner round group count changed"
    );
    let solid = x.body(body)?;
    for (i, set) in sets.iter().enumerate() {
        let group = def.indexed("EdgeSetItem", i as i32 + 1)?;
        verify(&solid, &set.edges, &group.obj("Edges")?)?;
    }
    all.make("Add", vec![def.as_arg()])
}

impl CornerBevel {
    fn edges(&self) -> &[i32] {
        match self {
            Self::Distance { edges, .. } | Self::DistanceAngle { edges, .. } => edges,
            Self::TwoDistances { edge, .. } => std::slice::from_ref(edge),
        }
    }
    pub(super) fn check(&self) -> Result<usize> {
        indices(self.edges())?;
        match self {
            Self::Distance { distance_mm, .. } => positive(*distance_mm)?,
            Self::DistanceAngle {
                face,
                distance_mm,
                angle_deg,
                ..
            } => {
                index(*face)?;
                positive(*distance_mm)?;
                ensure!(
                    *angle_deg > 0. && *angle_deg < 90.,
                    "Chamfer angle must be between 0 and 90 degrees"
                );
            }
            Self::TwoDistances {
                face,
                first_mm,
                second_mm,
                ..
            } => {
                index(*face)?;
                positive(*first_mm)?;
                positive(*second_mm)?;
            }
        }
        Ok(self.edges().len())
    }
    pub(super) fn make(&self, x: &Ctx<'_>, features: &Obj, body: i32) -> Result<Obj> {
        let all = features.obj("CornerChamferFeatures")?;
        let solid = x.body(body)?;
        let edges = x.edges(body, self.edges())?;
        let supporting_face = |index: i32| -> Result<Obj> {
            let face = solid.obj("Faces")?.item(index)?;
            let key = face.int("TransientKey")?;
            for i in 1..=edges.int("Count")? {
                let sides = edges.item(i)?.obj("Faces")?;
                let mut found = false;
                for j in 1..=sides.int("Count")? {
                    found |= sides.item(j)?.int("TransientKey")? == key;
                }
                ensure!(
                    found,
                    "Reference face must contain every selected corner edge"
                );
            }
            Ok(face)
        };
        let make = |mm: f64| {
            all.make(
                "CreateCornerChamferDefinition",
                vec![edges.as_arg(), (mm / 10.).into()],
            )
        };
        let def = match self {
            Self::Distance { distance_mm, .. } => make(*distance_mm)?,
            Self::DistanceAngle {
                distance_mm,
                angle_deg,
                face,
                ..
            } => {
                let side = supporting_face(*face)?;
                let def = make(*distance_mm)?;
                def.call(
                    "SetDistanceAndAngle",
                    vec![
                        edges.as_arg(),
                        side.as_arg(),
                        (distance_mm / 10.).into(),
                        angle_deg.to_radians().into(),
                    ],
                )?;
                def
            }
            Self::TwoDistances {
                face,
                first_mm,
                second_mm,
                ..
            } => {
                let side = supporting_face(*face)?;
                let def = make(*first_mm)?;
                def.call(
                    "SetTwoDistances",
                    vec![
                        edges.item(1)?.as_arg(),
                        side.as_arg(),
                        (first_mm / 10.).into(),
                        (second_mm / 10.).into(),
                    ],
                )?;
                def
            }
        };
        verify(&solid, self.edges(), &def.obj("CornerEdges")?)?;
        all.make("Add", vec![def.as_arg()])
    }
}
