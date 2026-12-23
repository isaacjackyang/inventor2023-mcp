//! Read hole openings in feature history order. A pattern parent contributes
//! only its copies. Its own seed is repeated only if also a named parent.
use super::*;

pub(in super::super) struct Scene {
    pub(super) holes: Vec<Opening>,
    keys: Vec<String>,
}
struct NativeHole {
    feature: Obj,
    rows: std::ops::Range<usize>,
}
fn diameter(f: &Obj) -> Result<f64> {
    let role = match f.int("HoleType")? {
        21505 => "HoleDiameter",
        21506 => "CSinkDiameter",
        21507 => "CBoreDiameter",
        21508 => "SpotFaceDiameter",
        _ => bail!("Unknown hole treatment on {}", f.text("Name")?),
    };
    let d = f.obj(role)?.number("ModelValue")? * 10.;
    positive(d)?;
    Ok(d)
}
fn normal(x: &Ctx<'_>, s: &Obj) -> Result<P3> {
    let p = |uv| -> Result<P3> { xyz(&s.make("SketchToModelSpace", vec![x.p2(uv)?.as_arg()])?) };
    let o = p([0., 0.])?;
    unit(cross(sub(p([1., 0.])?, o), sub(p([0., 1.])?, o)))
}
fn active(f: &Obj) -> Result<bool> {
    if f.flag("Suppressed")? {
        return Ok(false);
    }
    ensure!(
        f.int("HealthStatus")? == 11778,
        "Check the health of {} before reviewing clearance",
        f.text("Name")?
    );
    Ok(true)
}
fn paths(f: &Obj) -> Result<Vec<OccPath>> {
    let p = participants(f)?;
    ensure!(!p.is_empty(), "No participants on {}", f.text("Name")?);
    Ok(p.into_keys().collect())
}
impl Scene {
    pub(in super::super) fn read(
        x: &Ctx<'_>,
        skip: Option<(&Obj, &BTreeSet<OccPath>)>,
    ) -> Result<Self> {
        let all = x.c.obj("Features")?;
        let list = all.obj("HoleFeatures")?;
        let mut scene = Scene {
            holes: vec![],
            keys: vec![],
        };
        let mut native = vec![];
        for i in 1..=list.int("Count")? {
            let f = list.item(i)?;
            if !active(&f)? {
                continue;
            }
            let feature = f.text("Name")?;
            let participants = paths(&f)?;
            // A tapped hole can be sized by a thread table with no diameter
            // parameter. Do not require a size for one on an unrelated part.
            let outer_diameter_mm = match diameter(&f) {
                Ok(size)=>size,
                Err(_) if skip.is_some_and(|(_,wanted)|!participants.iter().any(|p|wanted.contains(p)))&&f.flag("Tapped")?=>{
                    native.push(NativeHole{feature:f,rows:0..0});
                    continue
                }
                Err(e)=>return Err(e).with_context(||format!("Cannot measure opening of {feature}. A thread-table diameter may have no model parameter")),
            };
            let points = f.obj("HoleCenterPoints")?;
            let count = points.int("Count")?;
            ensure!(
                count > 0 && scene.holes.len() + count as usize <= MAX_OPENINGS,
                "Expected 1 to {MAX_OPENINGS} total centers"
            );
            let s = f.obj("Sketch")?;
            let normal = normal(x, &s)?;

            let start = scene.holes.len();
            scene.keys.extend([key(&f)?, key(&s)?]);
            for k in 1..=count {
                let pt = points.item(k)?;
                ensure!(
                    pt.obj("Parent")?.same(&s)?,
                    "Mismatched placement sketch on {feature}"
                );
                scene.keys.push(key(&pt)?);
                scene.holes.push(Opening {
                    feature: feature.clone(),
                    center_index: k as usize,
                    pattern: None,
                    center_mm: xyz(&pt.obj("Geometry3d")?)?,
                    normal,
                    outer_diameter_mm,
                    participants: participants.clone(),
                });
            }
            native.push(NativeHole {
                feature: f,
                rows: start..scene.holes.len(),
            });
        }
        for i in 1..=all.int("Count")? {
            let f = all.item(i)?;
            let ty = f.int("Type")?;
            if !is_pattern(ty) {
                continue;
            }
            if let Some((omit, _)) = skip
                && omit.same(&f)?
            {
                continue;
            }
            if !active(&f)? {
                continue;
            }
            let owner = if ty == 84051712 {
                f.obj("Definition")?
            } else {
                f.clone()
            };
            let parents = owner.obj("ParentFeatures")?;
            let mut seeds = vec![];
            for j in 1..=parents.int("Count")? {
                let p = parents.item(j)?;
                let parent_type = p.int("Type")?;
                if parent_type != 83912192 && !is_pattern(parent_type) {
                    continue;
                }
                let mut matched = None;
                for candidate in &native {
                    let same = if parent_type == 83912192 {
                        same_parent(&p, &candidate.feature)?
                    } else {
                        p.same(&candidate.feature)?
                    };
                    if same {
                        ensure!(matched.is_none(), "Ambiguous hole parent");
                        matched = Some(candidate.rows.clone());
                    }
                }
                let rows = matched.context("Cannot verify an active parent. For an inner pattern, select its outer pattern with inner_kind")?;
                if rows.is_empty() && parent_type == 83912192 {
                    let affected = paths(&f)?;
                    ensure!(
                        skip.is_some_and(|(_, wanted)| !affected
                            .iter()
                            .any(|p| wanted.contains(p))),
                        "An unmeasurable tapped hole is patterned onto a selected participant"
                    );
                }
                seeds.extend(rows);
            }
            let start = scene.holes.len();
            if !seeds.is_empty() {
                scene.copies(&f, &seeds)?;
            }
            native.push(NativeHole {
                feature: f,
                rows: start..scene.holes.len(),
            });
        }
        validate(&scene.holes)?;
        Ok(scene)
    }
    fn copies(&mut self, f: &Obj, seeds: &[usize]) -> Result<()> {
        let items = f.obj("PatternElements")?;
        let name = f.text("Name")?;
        let participants = paths(f)?;
        self.keys.push(key(f)?);
        for i in 2..=items.int("Count")? {
            let element = items.item(i)?;
            if element.flag("Suppressed")? {
                continue;
            }
            let transform = element.obj("Transform")?;
            let pose = Pose3 {
                rotation: iam::rotation(&transform)?,
                shift: xyz(&transform.obj("Translation")?)?,
            };
            ensure!(
                self.holes.len() + seeds.len() <= MAX_OPENINGS,
                "Too many pattern openings"
            );
            for &k in seeds {
                let h = &self.holes[k];
                let mut inner = Vec::new();
                if let Some(parent) = &h.pattern {
                    ensure!(parent.inner.len() < 7, "At most eight pattern levels");
                    inner.clone_from(&parent.inner);
                    inner.push(InnerCopy {
                        name: parent.name.clone(),
                        element: parent.element,
                    });
                }
                let copy = Opening {
                    center_mm: pose.point(h.center_mm),
                    normal: unit(pose.rotate(h.normal))?,
                    pattern: Some(CopyId {
                        name: name.clone(),
                        element: i as usize,
                        inner,
                    }),
                    participants: participants.clone(),
                    ..h.clone()
                };
                self.holes.push(copy);
            }
        }
        Ok(())
    }
    pub(in super::super) fn digest(&self) -> Result<String> {
        Ok(references::hash(&serde_json::to_vec(&(
            &self.keys,
            &self.holes,
        ))?))
    }
    pub(in super::super) fn seed_normal(&self, name: &str) -> Result<P3> {
        self.holes
            .iter()
            .find(|h| h.feature == name && h.pattern.is_none())
            .map(|h| h.normal)
            .context("Missing original hole")
    }
    pub(in super::super) fn excluding(&self, name: &str) -> Result<Self> {
        let mut holes = Vec::with_capacity(self.holes.len());
        for h in &self.holes {
            if let Some(p) = &h.pattern {
                ensure!(
                    !p.inner.iter().any(|item| item.name == name),
                    "Another pattern also consumes {name}"
                );
                if p.name == name {
                    continue;
                }
            }
            holes.push(h.clone());
        }
        Ok(Self {
            holes,
            keys: self.keys.clone(),
        })
    }
    pub(in super::super) fn verify(&self, after: &Self, edited: &str) -> Result<()> {
        ensure!(
            self.keys == after.keys && self.holes.len() == after.holes.len(),
            "Other hole or pattern references changed"
        );
        for (a, b) in self.holes.iter().zip(&after.holes) {
            ensure!(
                a.feature == b.feature
                    && a.center_index == b.center_index
                    && a.pattern == b.pattern
                    && a.participants == b.participants
                    && select::distance(a.normal, b.normal) < 1e-8
                    && select::distance(a.center_mm, b.center_mm) < EPS
                    && ((a.feature == edited && a.pattern.is_none())
                        || (a.outer_diameter_mm - b.outer_diameter_mm).abs() < EPS),
                "Hole clearance input changed on {}",
                a.feature
            );
        }
        Ok(())
    }
}
