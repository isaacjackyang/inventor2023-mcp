//! One rigid transform per pattern element, in the plane of the seed.
//! The compacted profile numbers refer only to active elements.
use super::*;

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(super) struct Pattern {
    pub name: String,
    pub layout: Layout,
    /// One-based layout numbers. The seed (1) cannot be suppressed.
    pub suppress: Option<Vec<usize>>,
}
#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum Layout {
    /// Columns advance first. Rows advance 90 degrees counterclockwise.
    Rectangular {
        columns: usize,
        column_spacing_mm: f64,
        rows: Option<usize>,
        row_spacing_mm: Option<f64>,
        /// Column direction measured from local X.
        angle_deg: Option<f64>,
    },
    /// Signed angle per step. The count includes the seed.
    Circular {
        center_mm: P2,
        count: usize,
        step_deg: f64,
    },
    /// Grounded locator points in cut XY. First point is the anchor, not a second cut.
    Sketch { points_mm: Vec<P2> },
    /// First vertex anchors the seed. Extra stations are increasing cumulative distances.
    AlongPolyline {
        points_mm: Vec<P2>,
        stations_mm: Vec<f64>,
    },
    /// Translate along a continuous path by true arc length, retaining seed orientation.
    AlongCurve { path: route::Route },
    /// Reflect about a line in the cut plane, measured from local X.
    Mirror { point_mm: P2, axis_angle_deg: f64 },
}

#[derive(Clone, Copy)]
pub(super) struct Pose {
    pub matrix: [P2; 2],
    pub translation: P2,
    pub suppressed: bool,
}
impl Pose {
    const SEED: Self = Self {
        matrix: [[1., 0.], [0., 1.]],
        translation: [0.; 2],
        suppressed: false,
    };
    fn fixed(matrix: [P2; 2], anchor: P2) -> Self {
        let mut t = Self {
            matrix,
            ..Self::SEED
        };
        let q = t.apply(anchor);
        t.translation = [anchor[0] - q[0], anchor[1] - q[1]];
        t
    }
    pub fn apply(&self, p: P2) -> P2 {
        std::array::from_fn(|i| {
            self.translation[i] + self.matrix[i][0] * p[0] + self.matrix[i][1] * p[1]
        })
    }
    pub fn axes(&self, f: &Frame) -> [P3; 3] {
        let vector = |c: usize| add(mul(f.x, self.matrix[0][c]), mul(f.y, self.matrix[1][c]));
        [vector(0), vector(1), f.z]
    }
}
pub(super) struct Copies {
    pub poses: Vec<Pose>,
    pub per: usize,
    pub locators: Option<Vec<P2>>,
    curve: Option<route::Sample>,
}
fn angle(degrees: f64) -> Result<f64> {
    ensure!(
        degrees.abs() <= 360.,
        "Use a direction between -360 and 360 degrees"
    );
    Ok(degrees.to_radians())
}
impl Copies {
    pub fn new(cut: &Machining) -> Result<Self> {
        let mut poses = vec![Pose::SEED];
        let mut locators = None;
        let mut curve = None;
        if let Some(pattern) = &cut.pattern {
            check::label(&pattern.name)?;
            ensure!(
                !cut.name.eq_ignore_ascii_case(&pattern.name),
                "Use different seed and pattern names"
            );
            match pattern.layout {
                Layout::Rectangular {
                    columns,
                    column_spacing_mm,
                    rows,
                    row_spacing_mm,
                    angle_deg,
                } => {
                    let rows = rows.unwrap_or(1);
                    ensure!(
                        (2..=64).contains(&columns) && (1..=64 / columns).contains(&rows),
                        "Use 2-64 columns, 1 or more rows and at most 64 elements"
                    );
                    positive(column_spacing_mm)?;
                    ensure!(
                        (rows > 1) == row_spacing_mm.is_some(),
                        "Specify row_spacing_mm for multiple rows only"
                    );
                    if let Some(v) = row_spacing_mm {
                        positive(v)?;
                    }
                    let (s, c) = angle(angle_deg.unwrap_or(0.))?.sin_cos();
                    for i in 1..rows * columns {
                        let x = (i % columns) as f64 * column_spacing_mm;
                        let y = (i / columns) as f64 * row_spacing_mm.unwrap_or(0.);
                        poses.push(Pose {
                            translation: [x * c - y * s, x * s + y * c],
                            ..Pose::SEED
                        });
                    }
                }
                Layout::Circular {
                    center_mm,
                    count,
                    step_deg,
                } => {
                    check::coord(center_mm)?;
                    ensure!(
                        (2..=64).contains(&count)
                            && step_deg.abs() >= 1e-5
                            && step_deg.abs() * ((count - 1) as f64) < 360. - 1e-5,
                        "Use 2-64 elements with nonzero angular steps spanning less than 360 degrees"
                    );
                    for i in 1..count {
                        let (s, c) = (step_deg * i as f64).to_radians().sin_cos();
                        poses.push(Pose::fixed([[c, -s], [s, c]], center_mm));
                    }
                }
                Layout::Sketch { ref points_mm } | Layout::AlongPolyline { ref points_mm, .. } => {
                    let points = if let Layout::AlongPolyline { stations_mm, .. } = &pattern.layout
                    {
                        ensure!(
                            stations_mm.len() <= 63 && points_mm.len() <= 256,
                            "At most 63 extra stations and 256 vertices"
                        );
                        let chain = points_mm
                            .iter()
                            .map(|p| [p[0], p[1], 0.])
                            .collect::<Vec<_>>();
                        crate::modeling::patterns::stations(&chain, stations_mm)?
                            .into_iter()
                            .map(|p| [p[0], p[1]])
                            .collect()
                    } else {
                        ensure!(
                            (2..=64).contains(&points_mm.len()),
                            "Use 2-64 sketch points including the base point"
                        );
                        points_mm.clone()
                    };
                    for (i, &p) in points.iter().enumerate() {
                        check::coord(p)?;
                        ensure!(
                            points[..i]
                                .iter()
                                .all(|q| (p[0] - q[0]).hypot(p[1] - q[1]) > 1e-4),
                            "Coincident or ambiguous sketch locators"
                        );
                        if i != 0 {
                            let translation = [p[0] - points[0][0], p[1] - points[0][1]];
                            poses.push(Pose {
                                translation,
                                ..Pose::SEED
                            });
                        }
                    }
                    locators = Some(points);
                }
                Layout::AlongCurve { ref path } => {
                    let sampled = path.sample()?;
                    let [x, y] = sampled.points_mm[0];
                    for &[u, v] in sampled.points_mm.iter().skip(1) {
                        poses.push(Pose {
                            translation: [u - x, v - y],
                            ..Pose::SEED
                        });
                    }
                    locators = Some(sampled.points_mm.clone());
                    curve = Some(sampled);
                }
                Layout::Mirror {
                    point_mm,
                    axis_angle_deg,
                } => {
                    check::coord(point_mm)?;
                    let (s, c) = (2. * angle(axis_angle_deg)?).sin_cos();
                    poses.push(Pose::fixed([[c, s], [s, -c]], point_mm));
                }
            }
            for &id in pattern.suppress.as_deref().unwrap_or_default() {
                ensure!(
                    (2..=poses.len()).contains(&id) && !poses[id - 1].suppressed,
                    "Invalid or duplicate suppressed element"
                );
                poses[id - 1].suppressed = true;
            }
            ensure!(
                poses.iter().filter(|p| !p.suppressed).count() > 1,
                "The pattern must create at least one active copy"
            );
        }
        Ok(Self {
            poses,
            per: 0,
            locators,
            curve,
        })
    }
    pub fn active(&self) -> impl Iterator<Item = &Pose> {
        self.poses.iter().filter(|t| !t.suppressed)
    }
    pub fn centers(&self, points: &[P2]) -> Result<Vec<P2>> {
        ensure!(
            points.len() * self.active().count() <= 64,
            "At most 64 active holes per cut"
        );
        Ok(self
            .active()
            .flat_map(|pose| points.iter().map(|&p| pose.apply(p)))
            .collect())
    }
    pub fn regions(&self, seed: &Plan, frame: &Frame) -> Result<Vec<Aperture>> {
        if self.poses.len() == 1 {
            return region_windows(seed, frame);
        }
        let n = self.active().count();
        ensure!(
            seed.rings.len() * n <= 64
                && seed.rings.iter().map(|r| r.points.len()).sum::<usize>() * n <= 1024,
            "At most 64 active loops and 1024 vertices per cut"
        );
        let loops = self
            .active()
            .flat_map(|pose| {
                seed.rings.iter().map(move |ring| {
                    ring.points
                        .iter()
                        .map(|&p| pose.apply(p))
                        .collect::<Vec<_>>()
                })
            })
            .collect::<Vec<_>>();
        let all = Plan::new(&loops).context("Pattern contours touch, overlap or are invalid")?;
        ensure!(
            all.rings
                .iter()
                .zip(seed.rings.iter().cycle())
                .all(|(a, b)| a.depth == b.depth),
            "Nested pattern elements would change the cut regions"
        );
        region_windows(&all, frame)
    }
    pub fn report(&self, tool: &Tool, profile: &Footprint) -> Value {
        let mut next = 1;
        let elements = self
            .poses
            .iter()
            .enumerate()
            .map(|(i, t)| {
                let mut ids = vec![];
                if !t.suppressed {
                    ids.extend(next..next + self.per);
                    next += self.per;
                }
                let f = &tool.frame;
                let mut value = json!({"element":i+1,"seed":i==0,"suppressed":t.suppressed,
                "profiles":ids,"matrix_xy":t.matrix,"translation_mm":t.translation,
                "origin_world_mm":f.world(t.translation),"axes_world":t.axes(f)});
                if let Some(points) = &self.locators {
                    value["locator_mm"] = json!(points[i]);
                    value["locator_world_mm"] = json!(f.world(points[i]));
                }
                if !t.suppressed {
                    if let Footprint::Drill { centers_mm, .. } = profile {
                        value["centers_world_mm"] = json!(
                            centers_mm
                                .iter()
                                .map(|&p| f.world(t.apply(p)))
                                .collect::<Vec<_>>()
                        );
                    } else if let Some(plan) = &tool.plan {
                        value["loops_world_mm"] = json!(
                            plan.rings
                                .iter()
                                .map(|r| r
                                    .points
                                    .iter()
                                    .map(|&p| f.world(t.apply(p)))
                                    .collect::<Vec<_>>())
                                .collect::<Vec<_>>()
                        );
                    }
                }
                value
            })
            .collect::<Vec<_>>();
        let mut out = json!({"elements":elements,"active_count":self.active().count(),"profiles_per_element":self.per,
        "total_profiles":tool.count()});
        if let Some(route) = &self.curve {
            out["route"] = json!(route);
            out["placement"] = json!(
                "Sketch-driven translations at grounded stations. Recompute after path changes."
            );
        }
        out
    }
    pub fn by_element(&self, per: &[[f64; 2]]) -> Vec<Option<[f64; 2]>> {
        let mut groups = per.chunks_exact(self.per);
        self.poses
            .iter()
            .map(|pose| {
                if pose.suppressed {
                    None
                } else {
                    groups.next().map(|chunk| {
                        chunk
                            .iter()
                            .fold([0., 0.], |a, v| [a[0] + v[0], a[1] + v[1]])
                    })
                }
            })
            .collect()
    }
}
request!(AssemblyCutLayout { cut: Machining });
pub fn assembly_cut_layout(p: AssemblyCutLayout) -> Result<Value> {
    ensure!(
        p.cut.to_face.is_none(),
        "Resolve a termination face with assembly_cut_plan and an IAM"
    );
    let tool = p.cut.prepare(None, false)?;
    let layout = tool.copies.report(&tool, &p.cut.profile);
    let mut report = json!({"layout":layout,"bore":tool.bore,"termination":tool.termination.as_ref().map(|t|&t.report),"seed_region":tool.plan.as_ref().map(Plan::report),"cut":p.cut,
        "scope":"Coordinate layout only. No assembly intersections or floor checks. Use assembly_cut_plan before writing."});
    tool.path_report(&mut report);
    tool.pipe_report(&mut report);
    Ok(report)
}
