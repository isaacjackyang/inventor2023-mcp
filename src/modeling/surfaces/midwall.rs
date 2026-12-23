//! Sample a trimmed face in native UV, verify a two-way projection at each
//! station and use a true offset surface only when one wall has uniform gap.
use super::*;
use select::norm;

request!(WallMate {
    target: BodyRef,
    face: i32
});
request!(FreeformWall {
    name:String,
    first:WallMate,
    /// Each candidate is tested independently for a mutually normal projection.
    opposite:Vec<WallMate>,
    /// Square UV grid, 3..11, default 5. Trimmed-out stations are skipped.
    grid:Option<usize>,
    /// Additional locations to project onto the first face, in mm.
    near_mm:Option<Vec<P3>>,
    /// Projection and full wall-thickness spread tolerance. Default 0.001 mm.
    tolerance_mm:Option<f64>
});
request!(FreeformMidPlan {
    source: Source,
    wall: FreeformWall
});

impl WallMate {
    fn key(&self) -> (Option<i32>, i32, i32) {
        (self.target.work_surface, self.target.body, self.face)
    }
    fn read(&self, c: &Obj) -> Result<Obj> {
        self.target.get(c)?.obj("Faces")?.item(self.face)
    }
    fn spec(&self) -> Value {
        json!({"target":{"work_surface":self.target.work_surface,"body":self.target.body},"face":self.face})
    }
}
fn scale(v: P3, t: f64) -> P3 {
    v.map(|x| x * t)
}
fn midpoint(v: P3, w: P3) -> P3 {
    sub(v, scale(sub(v, w), 0.5))
}
fn closest(a: &Obj, f: &Obj, p: P3) -> Result<P3> {
    xyz(&f.make(
        "GetClosestPointTo",
        vec![quality::model_point(a, p)?.as_arg()],
    )?)
}
fn normal_gap(p: P3, n: P3, q: P3, m: P3, back: P3, tol: f64) -> Option<f64> {
    let gap = sub(q, p);
    let signed = dot(gap, n);
    (signed.abs() > tol * 2.
        && norm(sub(gap, scale(n, signed))) <= tol
        && dot(n, m) < -1. + 1e-6
        && distance(back, p) <= tol)
        .then_some(signed)
}
struct Matched {
    mate: usize,
    gap: f64,
    midpoint: P3,
}
fn constant_gap(matches: &[Matched], required: usize, tol: f64) -> Option<f64> {
    if matches.len() < 3 || matches.len() != required {
        return None;
    }
    let first = &matches[0];
    let mut min = first.gap;
    let mut max = first.gap;
    for row in matches {
        if first.mate != row.mate {
            return None;
        }
        min = min.min(row.gap);
        max = max.max(row.gap);
    }
    (max - min <= tol).then_some((min + max) / 2.)
}
struct WallPlan {
    report: Value,
    hash: String,
    pairs: Vec<Matched>,
    offset: Option<f64>,
}
impl FreeformWall {
    pub(super) fn validate(&self) -> Result<()> {
        check::label(&self.name)?;
        let n = self.grid.unwrap_or(5);
        ensure!((3..=11).contains(&n), "Use a 3..11 sample grid");
        ensure!(
            (1e-5..=0.1).contains(&self.tolerance_mm.unwrap_or(0.001)),
            "Use 0.00001..0.1 mm tolerance"
        );
        let seeds = self.near_mm.as_deref().unwrap_or_default();
        ensure!(
            seeds.len() <= 32
                && (1..=8).contains(&self.opposite.len())
                && (n * n + seeds.len()) * self.opposite.len() <= 512,
            "At most 32 extra samples, 8 opposite faces and 512 candidate projections"
        );
        for &s in seeds {
            check::coord(s)?;
        }
        let mut used = HashSet::new();
        for entry in std::iter::once(&self.first).chain(&self.opposite) {
            entry.target.validate()?;
            index(entry.face)?;
            ensure!(used.insert(entry.key()), "Repeated wall face");
        }
        Ok(())
    }
    fn spec(&self) -> Value {
        json!({"name":self.name,"first":self.first.spec(),"opposite":self.opposite.iter().map(WallMate::spec).collect::<Vec<_>>(),
            "grid":self.grid.unwrap_or(5),"near_mm":self.near_mm,"tolerance_mm":self.tolerance_mm.unwrap_or(0.001)})
    }
    fn plan(&self, a: &Obj, c: &Obj, doc: Option<&str>) -> Result<WallPlan> {
        self.validate()?;
        let tol = self.tolerance_mm.unwrap_or(0.001);
        let face = self.first.read(c)?;
        let others = self
            .opposite
            .iter()
            .map(|t| t.read(c))
            .collect::<Result<Vec<_>>>()?;
        let keys = std::iter::once(&face)
            .chain(&others)
            .map(|f| f.int("TransientKey"))
            .collect::<Result<Vec<_>>>()?;
        ensure!(
            keys.iter().collect::<HashSet<_>>().len() == keys.len(),
            "Repeated native face"
        );
        let eval = face.obj("Evaluator")?;
        let rect = eval.obj("ParamRangeRect")?;
        let corner = |name: &str| -> Result<P2> {
            let point = rect.obj(name)?;
            Ok([point.number("X")?, point.number("Y")?])
        };
        let lo = corner("MinPoint")?;
        let hi = corner("MaxPoint")?;
        let n = self.grid.unwrap_or(5);
        let mut sites = vec![];
        for i in 0..n {
            for j in 0..n {
                let uv = std::array::from_fn(|k| {
                    lo[k] + (hi[k] - lo[k]) * ([i, j][k] as f64 + 0.5) / n as f64
                });
                let p = eval.surface_jet(uv)?[0];
                let on = closest(a, &face, p).context("Locate source UV on first trim")?;
                if distance(on, p) <= 1e-5 {
                    sites.push(on);
                }
            }
        }
        let grid_sites = sites.len();
        for &p in self.near_mm.as_deref().unwrap_or_default() {
            sites.push(closest(a, &face, p)?);
        }
        let mut pairs = vec![];
        let mut samples = vec![];
        let mut missing = 0;
        let mut ambiguous = 0;
        for &p in &sites {
            let n = middle::face_normal(&face, p)?;
            let mut hits = vec![];
            for (i, f) in others.iter().enumerate() {
                let q = closest(a, f, p).context("Locate opposite wall")?;
                let m = middle::face_normal(f, q)?;
                let back = closest(a, &face, q).context("Reverse projection onto first wall")?;
                if let Some(gap) = normal_gap(p, n, q, m, back, tol) {
                    hits.push(Matched {
                        mate: i,
                        gap,
                        midpoint: midpoint(p, q),
                    });
                }
            }
            let state = match hits.len() {
                0 => {
                    missing += 1;
                    "no_match"
                }
                1 => "unique",
                _ => {
                    ambiguous += 1;
                    "ambiguous"
                }
            };
            let matches=hits.iter().map(|h|json!({"candidate":h.mate+1,"signed_gap_mm":h.gap,"midpoint_mm":h.midpoint})).collect::<Vec<_>>();
            samples.push(json!({"point_mm":p,"state":state,"matches":matches}));
            if hits.len() == 1 {
                pairs.push(hits.remove(0));
            }
        }
        let offset = constant_gap(&pairs, sites.len(), tol)
            .filter(|_| grid_sites >= 3)
            .map(|v| v / 2.);
        let signature = json!({"spec":self.spec(),"doc":doc,"geometry_version":c.text("ModelGeometryVersion")?,"faces":keys,"samples":samples});
        let hash = references::hash(&serde_json::to_vec(&signature)?);
        let mut report = json!({"samples":samples,"grid_sites":grid_sites,"outside_trim":n*n-grid_sites,"no_match":missing,"ambiguous":ambiguous,
            "uniform_signed_offset_mm":offset,"can_apply":offset.is_some() && doc.is_some(),"fingerprint":hash,
            "scope":"Mutually closest points and aligned opposite normals at sampled stations. Ambiguity is across supplied faces. Does not certify all projection roots, material continuity or regions between samples. A uniform gap supports a native half-offset of the first trim."});
        if offset.is_some() && doc.is_some() {
            report["surface_input"] =
                json!({"edit":{"action":"freeform_mid","wall":self.spec(),"fingerprint":hash}});
        }
        Ok(WallPlan {
            report,
            hash,
            pairs,
            offset,
        })
    }
    pub(super) fn create(&self, x: &Ctx<'_>, fp: &str) -> Result<Value> {
        let plan = self.plan(x.a, x.c, Some(&id(x.d)?))?;
        ensure!(plan.hash == fp, "Stale freeform middle preview");
        let offset = plan
            .offset
            .context("Need one corresponding opposite face and uniform normal gap")?;
        let first = self.first.read(x.c)?;
        let mate = &self.opposite[plan.pairs[0].mate];
        let selection =
            x.a.obj("TransientObjects")?
                .make("CreateFaceCollection", vec![])?;
        selection.call("Add", vec![first.as_arg()])?;
        let dir = if offset > 0. {
            Direction::Positive
        } else {
            Direction::Negative
        };
        let feature = x.features()?.obj("ThickenFeatures")?.make(
            "Add",
            vec![
                selection.as_arg(),
                (offset.abs() / 10.).into(),
                dir.code(),
                Operation::Surface.code(),
                false.into(),
            ],
        )?;
        let mut result = finish_feature(feature.clone(), &self.name)?;
        // Adding the surface can invalidate previously returned Face COM
        // objects even though both original wall geometries are unchanged.
        if x.d.flag("RequiresUpdate")? {
            ensure!(
                bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
                "Native mid-surface did not rebuild"
            );
        }
        let first = self
            .first
            .read(x.c)
            .context("Reload first support after offset")?;
        let second = mate
            .read(x.c)
            .context("Reload opposite support after offset")?;
        let sheets = feature.obj("SurfaceBodies")?;
        ensure!(sheets.int("Count")? == 1, "Expected a single work surface");
        let body = sheets.item(1)?;
        ensure!(!body.flag("IsSolid")?, "Expected a sheet");
        let faces = body.obj("Faces")?;
        ensure!(faces.int("Count")? == 1, "Expected one native offset face");
        let mid = faces.item(1)?;
        let tol = self.tolerance_mm.unwrap_or(0.001);
        let mut error = 0f64;
        for row in &plan.pairs {
            let p = closest(x.a, &mid, row.midpoint).context("Measure created surface")?;
            let a = distance(
                closest(x.a, &first, p).context("Measure first source wall after offset")?,
                p,
            );
            let b = distance(
                closest(x.a, &second, p).context("Measure opposite source wall after offset")?,
                p,
            );
            error = error.max(distance(p, row.midpoint)).max((a - b).abs());
            ensure!(
                error <= tol,
                "Offset surface missed the measured midpoint or equal-distance check"
            );
        }
        result["max_midpoint_or_balance_error_mm"] = json!(error);
        result["samples_checked"] = json!(plan.pairs.len());
        result["signed_offset_mm"] = json!(offset);
        Ok(result)
    }
}

pub fn freeform_mid_plan(p: FreeformMidPlan) -> Result<Value> {
    p.wall.validate()?;
    p.source
        .read(|a, _, c| Ok(p.wall.plan(a, c, p.source.document_id.as_deref())?.report))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wall_filter_rejects_trim_endpoints_and_non_normal_projections() {
        let p = [4., 5., 7.];
        let n = [0., 0., 1.];
        let q = [4., 5., 5.];
        let m = [0., 0., -1.];
        assert_eq!(normal_gap(p, n, q, m, p, 1e-5), Some(-2.));
        assert_eq!(midpoint(p, q), [4., 5., 6.]);
        assert_eq!(normal_gap(p, n, q, n, p, 1e-5), None);
        assert_eq!(normal_gap(p, n, q, m, q, 1e-5), None);
        assert_eq!(normal_gap(p, n, [4.1, 5., 5.], m, p, 1e-5), None);
    }
    #[test]
    fn uniform_wall_requires_all_samples_on_one_face() {
        let hit = |mate, gap| Matched {
            mate,
            gap,
            midpoint: [0.; 3],
        };
        let mut pairs = [hit(0, 2.), hit(0, 2.), hit(0, 2.)];
        assert_eq!(constant_gap(&pairs, 3, 0.001), Some(2.));
        assert_eq!(constant_gap(&pairs, 4, 0.001), None);
        pairs[2].mate = 1;
        assert_eq!(constant_gap(&pairs, 3, 0.001), None);
        pairs[2] = hit(0, 2.005);
        assert_eq!(constant_gap(&pairs, 3, 0.001), None);
    }
}
