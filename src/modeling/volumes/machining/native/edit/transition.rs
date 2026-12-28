use super::*;

impl Angular {
    pub(super) fn sides(&self) -> Result<P2> {
        use Sense::*;
        let a = self.angle_deg;
        let b = self.opposite_deg.unwrap_or(0.);
        ensure!(
            a.is_finite()
                && a > 1e-6
                && a <= 360.
                && (self.opposite_deg.is_none()
                    || b > 1e-6 && b.is_finite() && a + b <= 360. + 1e-10),
            "Check positive extent angles and total <=360 degrees"
        );
        ensure!(
            (self.direction != Full || a == 360.)
                && (matches!(self.direction, Positive | Negative) || self.opposite_deg.is_none()),
            "Use full for 360 degrees. Symmetric and full have no opposite extent"
        );
        Ok(match self.direction {
            Positive => [a, b],
            Negative => [b, a],
            Symmetric | Full => [a / 2., a / 2.],
        })
    }
    fn compare(&self, next: &Self) -> Result<Value> {
        let a = self.sides()?;
        let b = next.sides()?;
        ensure!(
            self.opposite_deg.is_some() == next.opposite_deg.is_some()
                && (self.opposite_deg.is_none() || self.direction == next.direction),
            "Keep both native angle parameters and their directions"
        );
        ensure!(!self.matches(next), "Revolution is unchanged");
        let old = a[0] + a[1];
        let new = b[0] + b[1];
        let union = (a[0].max(b[0]) + a[1].max(b[1])).min(360.);
        Ok(
            json!({"before_deg":old,"after_deg":new,"retained_deg":(old+new-union).max(0.),"added_deg":(union-old).max(0.),"removed_deg":(union-new).max(0.)}),
        )
    }
    pub(super) fn matches(&self, next: &Self) -> bool {
        self.direction == next.direction
            && (self.angle_deg - next.angle_deg).abs() < 1e-7
            && (self.opposite_deg.unwrap_or(0.) - next.opposite_deg.unwrap_or(0.)).abs() < 1e-7
    }
}

fn distance(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
pub(super) fn check_centers(points: &[Center], users: &[UserParameter]) -> Result<()> {
    ensure!(
        (1..=1024).contains(&points.len()),
        "Use 1-1024 sketch centers"
    );
    linked::validate(points, users)?;
    check_positions(points)
}
pub(super) fn check_positions(points: &[Center]) -> Result<()> {
    for (i, p) in points.iter().enumerate() {
        check::coord(p.position_mm)?;
        ensure!(
            p.anchor_mm.is_some() == matches!(p.mobility, Mobility::Dimensioned | Mobility::Linked),
            "Expected an anchor only for dimensioned centers"
        );
        if let Some(base) = p.anchor_mm {
            check::coord(base)?;
            ensure!(
                (0..2).all(|j| (base[j] - p.position_mm[j]).abs() > EPS),
                "Zero dimension at center"
            );
        }
        ensure!(
            points[..i]
                .iter()
                .all(|q| distance(p.position_mm, q.position_mm) > EPS),
            "Coincident hole centers"
        );
    }
    Ok(())
}
fn relocate(points: &mut [Center], moves: &[Relocate], driven: bool) -> Result<Value> {
    ensure!(
        !moves.is_empty() && moves.len() <= points.len(),
        "Select one or more existing centers"
    );
    let mut seen = BTreeSet::new();
    let mut result = vec![];
    for m in moves {
        check::index(m.index)?;
        check::coord(m.position_mm)?;
        ensure!(seen.insert(m.index), "Duplicate center");
        let index = m.index as usize - 1;
        let old = points.get(index).context("Missing hole center")?;
        ensure!(
            !matches!(old.mobility, Mobility::Locked | Mobility::Linked),
            "Center {} is referenced, shared or constrained",
            m.index
        );
        ensure!(
            driven == (old.mobility == Mobility::Dimensioned),
            "Use dimensioned_hole only for XY dimensioned centers"
        );
        let from = old.position_mm;
        if let Some(base) = old.anchor_mm {
            ensure!(
                (0..2).all(|i| (from[i] - base[i]) * (m.position_mm[i] - base[i]) > 0.),
                "Cannot cross the fixed datum"
            );
            ensure!(
                points.iter().all(
                    |p| distance(p.position_mm, [m.position_mm[0], from[1]]) > EPS
                        || p.position_mm == from
                ),
                "Intermediate X adjustment would merge centers"
            );
        }
        let step = distance(from, m.position_mm);
        ensure!(step > EPS, "Unchanged center");
        // Execute in input order. Never allow a temporary coincidence that
        // may merge two Inventor sketch points and invalidate later indices.
        ensure!(
            points
                .iter()
                .all(|p| distance(p.position_mm, m.position_mm) > EPS),
            "Center would merge with another point. Change move order or use an intermediate position"
        );
        result.push(json!({"index":m.index,"from_mm":from,"to_mm":m.position_mm,"distance_mm":step,"restore_ground":old.mobility==Mobility::Grounded}));
        points[index].position_mm = m.position_mm;
    }
    Ok(json!({"moves":result}))
}
fn replace(
    path: &mut Vec<Leg>,
    picks: &[Pick],
    resolve: &mut impl FnMut(&[Pick], P3) -> Result<Vec<Leg>>,
) -> Result<Value> {
    ensure!((1..=128).contains(&picks.len()), "Select 1-128 path curves");
    let mut seen = BTreeSet::new();
    for p in picks {
        p.validate()?;
        ensure!(seen.insert(p), "Repeated curve");
    }
    let next = resolve(picks, path[0].from_mm)?;
    ensure!(
        next.iter().map(|l| &l.source).eq(picks.iter()),
        "Native path order changed"
    );
    curves::validate(&next)?;
    ensure!(
        select::distance(next[0].from_mm, path[0].from_mm) < EPS,
        "New path must keep the existing section anchor"
    );
    let length = |s: &[Leg]| s.iter().map(|l| l.length_mm).sum::<f64>();
    let delta = length(&next) - length(path);
    let report = json!({"before_mm":length(path),"after_mm":length(&next),"delta_mm":delta,"end_shift_mm":select::distance(path[path.len()-1].to_mm,next[next.len()-1].to_mm)});
    *path = next;
    Ok(report)
}
impl State {
    pub(super) fn validate(&self) -> Result<()> {
        check::label(&self.target.name)?;
        let mut set = BTreeSet::new();
        ensure!(!self.participants.is_empty(), "Feature has no participants");
        for p in &self.participants {
            p.validate()?;
            ensure!(set.insert(p), "Repeated participant");
        }
        let kind = match &self.definition {
            Definition::RevolvePlanes { stops } => {
                stops.validate()?;
                Family::Revolve
            }
            Definition::RevolveLimit { extent } => {
                extent.validate()?;
                Family::Revolve
            }
            Definition::Revolve { extent, frame, .. } => {
                extent.sides()?;
                if let Some(frame) = frame {
                    frame.validate()?;
                }
                Family::Revolve
            }
            Definition::Sweep { path, guide } => {
                curves::validate(path)?;
                if let Some(g) = guide {
                    curves::validate(g)?;
                    ensure!(
                        !g.iter()
                            .any(|leg| path.iter().any(|l| l.source == leg.source)),
                        "Path and guide share a curve"
                    );
                }
                Family::Sweep
            }
            Definition::Hole {
                sketch,
                centers,
                user_parameters,
            } => {
                check::label(sketch)?;
                check_centers(centers, user_parameters)?;
                Family::Hole
            }
        };
        ensure!(kind == self.target.kind, "Wrong feature kind");
        Ok(())
    }
    pub(super) fn proposal(
        &self,
        change: Option<&Change>,
        mut resolve: impl FnMut(&[Pick], P3) -> Result<Vec<Leg>>,
    ) -> Result<(State, Value)> {
        self.validate()?;
        let mut next = self.clone();
        let mut report = json!({"state":self,"can_apply":false,"scope":"Definition comparison only. Trial evaluates native constraints and material changes."});
        if let Some(request) = change {
            let effects = match (&mut next.definition, request) {
                (
                    Definition::RevolvePlanes { stops },
                    Change::RevolvePlanes {
                        geometry_version,
                        from_deg,
                        to_deg,
                    },
                ) => stops.preview(*from_deg, *to_deg, geometry_version)?,
                (
                    Definition::RevolveLimit { extent },
                    Change::RevolveLimit {
                        extent: target,
                        geometry_version,
                    },
                ) => {
                    let review = extent.preview(target, geometry_version)?;
                    extent.clone_from(target);
                    review
                }
                (
                    Definition::Revolve {
                        extent,
                        independent,
                        frame,
                    },
                    Change::RevolveSector { .. },
                ) => {
                    ensure!(*independent, "Preserve linked angle expressions");
                    sector::preview(
                        frame.as_mut().context(
                            "Inspect a revolution with an in-sketch axis on an assembly work plane",
                        )?,
                        extent,
                        request,
                    )?
                }
                (
                    Definition::Revolve {
                        extent,
                        independent,
                        ..
                    },
                    Change::Revolve { extent: to },
                ) => {
                    ensure!(
                        *independent,
                        "Edit the driving expressions instead of replacing a linked angle"
                    );
                    let metrics = extent.compare(to)?;
                    *extent = *to;
                    metrics
                }
                (Definition::Hole { centers, .. }, Change::Hole { moves }) => {
                    relocate(centers, moves, false)?
                }
                (
                    Definition::Hole {
                        centers,
                        user_parameters,
                        ..
                    },
                    Change::LinkedHole { .. }
                    | Change::HoleDimensions { .. }
                    | Change::HoleParameters { .. },
                ) => linked::preview(centers, user_parameters, request)?,
                (Definition::Hole { centers, .. }, Change::DimensionedHole { moves }) => {
                    relocate(centers, moves, true)?
                }
                (Definition::Sweep { path, guide }, Change::SweepSpline { path: p, guide: g }) => {
                    ensure!(
                        p.is_some() || g.is_some(),
                        "Specify path or guide spline edits"
                    );
                    let mut effect =
                        json!({"keeps_feature":true,"keeps_curves":true,"keeps_endpoints":true});
                    if let Some(edits) = p {
                        effect["path"] = spline::preview(path, edits)?;
                    }
                    if let Some(edits) = g {
                        effect["guide"] =
                            spline::preview(guide.as_mut().context("Missing guide")?, edits)?;
                    }
                    effect
                }
                (Definition::Sweep { path, guide }, Change::SweepRoute { path: p, guide: g }) => {
                    ensure!(p.is_some() || g.is_some(), "Provide path or guide sizes");
                    let mut effect = json!({"keeps_feature":true,"keeps_curves":true});
                    if let Some(edits) = p {
                        effect["path"] = route::preview(path, edits)?;
                    }
                    if let Some(edits) = g {
                        effect["guide"] =
                            route::preview(guide.as_mut().context("Missing guide")?, edits)?;
                    }
                    effect
                }
                (
                    Definition::Sweep { path, guide },
                    Change::SweepVertices { path: p, guide: g },
                ) => {
                    let mut effect = json!({});
                    if let Some(moves) = p {
                        effect["path"] = nodes::preview(path, moves)?;
                    }
                    if let Some(moves) = g {
                        effect["guide"] =
                            nodes::preview(guide.as_mut().context("Missing guide")?, moves)?;
                    }
                    effect
                }
                (Definition::Sweep { path, guide: None }, Change::SweepTrace { path: picks }) => {
                    rebuild::validate(path, picks, true)?;
                    let mut candidate = path.clone();
                    let mut details = replace(&mut candidate, picks, &mut resolve)?;
                    let edits = rebuild::moves(path, &candidate)?;
                    details["vertices"] = nodes::preview(path, &edits)?;
                    json!({"path":details,"candidate":candidate,"keeps_feature":true,"associative":false})
                }
                (
                    Definition::Sweep { path, guide: None },
                    Change::SweepRebuild {
                        path: picks,
                        replace_feature_key,
                    },
                ) => {
                    ensure!(
                        replace_feature_key.len() == 64
                            && replace_feature_key.bytes().all(|b| b.is_ascii_hexdigit()),
                        "Supply identities.feature to authorize replacement"
                    );
                    rebuild::validate(path, picks, false)?;
                    let details = replace(path, picks, &mut resolve)?;
                    json!({"path":details,"keeps_feature":false,"warning":"Replaces the native feature and its parameters. External references to them may break. Keeps the original profile sketch and participant list."})
                }
                (Definition::Sweep { path, guide }, Change::Sweep { path: p, guide: g }) => {
                    let mut effect = json!({});
                    if let Some(ids) = p {
                        effect["path"] = replace(path, ids, &mut resolve)?;
                    }
                    if let Some(ids) = g {
                        effect["guide"] = replace(
                            guide.as_mut().context("No existing guide on this sweep")?,
                            ids,
                            &mut resolve,
                        )?;
                    }
                    effect
                }
                _ => bail!("Change kind does not match the selected feature"),
            };
            next.validate()?;
            ensure!(
                !self.matches(&next),
                "Change would leave the definition unchanged"
            );
            report["change"] = json!(request);
            report["proposed"] = json!(next);
            report["effects"] = effects;
        }
        Ok((next, report))
    }
    pub(super) fn matches(&self, b: &Self) -> bool {
        self.target.name == b.target.name
            && self.target.kind == b.target.kind
            && self.participants == b.participants
            && match (&self.definition, &b.definition) {
                (
                    Definition::RevolvePlanes { stops: a },
                    Definition::RevolvePlanes { stops: b },
                ) => a.matches(b),
                (
                    Definition::RevolveLimit { extent: a },
                    Definition::RevolveLimit { extent: b },
                ) => a == b,
                (
                    Definition::Revolve {
                        extent: a,
                        frame: p,
                        independent: ia,
                    },
                    Definition::Revolve {
                        extent: b,
                        frame: q,
                        independent: ib,
                    },
                ) => {
                    ia == ib
                        && a.matches(b)
                        && match (p, q) {
                            (None, None) => true,
                            (Some(p), Some(q)) => p.matches(q),
                            _ => false,
                        }
                }
                (
                    Definition::Hole {
                        sketch: a,
                        centers: p,
                        user_parameters: left,
                    },
                    Definition::Hole {
                        sketch: b,
                        centers: q,
                        user_parameters: right,
                    },
                ) => {
                    a == b
                        && left.len() == right.len()
                        && left.iter().zip(right).all(|(u, v)| {
                            u.name == v.name
                                && u.expression == v.expression
                                && (u.value_mm - v.value_mm).abs() < EPS
                        })
                        && p.len() == q.len()
                        && p.iter().zip(q).all(|(l, r)| {
                            l.mobility == r.mobility
                                && l.anchor_mm == r.anchor_mm
                                && l.driver_indices == r.driver_indices
                                && l.xy_parameters == r.xy_parameters
                                && distance(l.position_mm, r.position_mm) < EPS
                        })
                }
                (
                    Definition::Sweep { path: a, guide: p },
                    Definition::Sweep { path: b, guide: q },
                ) => {
                    curves::matches(a, b)
                        && curves::matches(
                            p.as_deref().unwrap_or_default(),
                            q.as_deref().unwrap_or_default(),
                        )
                }
                _ => false,
            }
    }
}
