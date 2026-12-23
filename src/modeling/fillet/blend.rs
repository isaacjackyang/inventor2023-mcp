//! Diagnostics use the same Blend input and, for live trials, the same feature builder.
use super::*;
use std::collections::BTreeSet;

request!(BlendScreen {
    source: Source,
    blend: Blend,
    /// Inspect this solid's faces at seven positions for both control extrema. Default false.
    check_clearance:Option<bool>
});
request!(BlendProbe{
    document_id:String, geometry_version:String,blend:Blend,
    /// Additional scales applied to all radii and setbacks after the requested trial. Up to 8 factors in (0,1).
    scales:Option<Vec<f64>>,
    /// On failure retry without setbacks, without chaining and each radius group separately.
    isolate:Option<bool>
});
struct Round<'a> {
    groups: &'a [EdgeGroup],
    setbacks: &'a [Setback],
    smooth: bool,
    chain: bool,
}
impl EdgeGroup {
    fn ids(&self) -> &[i32] {
        match self {
            Self::Constant { edges, .. } | Self::Variable { edges, .. } => edges,
        }
    }
    fn range(&self) -> [f64; 2] {
        match self {
            Self::Constant { radius_mm, .. } => [*radius_mm; 2],
            Self::Variable {
                start_mm,
                end_mm,
                stations,
                ..
            } => stations.iter().flatten().fold(
                [start_mm.min(*end_mm), start_mm.max(*end_mm)],
                |[lo, hi], s| [lo.min(s.radius_mm), hi.max(s.radius_mm)],
            ),
        }
    }
    fn scaled(&self, k: f64) -> Self {
        match self {
            Self::Constant {
                radius_mm,
                edges,
                curvature,
            } => Self::Constant {
                radius_mm: radius_mm * k,
                edges: edges.clone(),
                curvature: *curvature,
            },
            Self::Variable {
                edges,
                start_mm,
                end_mm,
                stations,
                curvature,
            } => Self::Variable {
                edges: edges.clone(),
                start_mm: start_mm * k,
                end_mm: end_mm * k,
                curvature: *curvature,
                stations: stations.as_ref().map(|v| {
                    v.iter()
                        .map(|s| Station {
                            edge: s.edge,
                            fraction: s.fraction,
                            radius_mm: s.radius_mm * k,
                        })
                        .collect()
                }),
            },
        }
    }
}
impl Blend {
    fn spec(&self) -> Result<Round<'_>> {
        let mut symbols = check::Symbols::default();
        self.validate(&mut symbols)?;
        let BlendShape::Round {
            groups,
            setbacks,
            smooth,
        } = &self.shape
        else {
            bail!("Choose shape.kind=round for edge group diagnostics");
        };
        ensure!(
            symbols.budget <= 1024 && groups.iter().map(|g| g.ids().len()).sum::<usize>() <= 128,
            "Limit to 128 selected edges and 1024 edges plus stations"
        );
        let setbacks = setbacks.as_deref().unwrap_or_default();
        ensure!(setbacks.len() <= 128, "Limit to 128 setback vertices");
        Ok(Round {
            groups,
            setbacks,
            smooth: smooth.unwrap_or(true),
            chain: self.chain.unwrap_or(false),
        })
    }
}
struct Coverage {
    members: BTreeMap<i32, Vec<usize>>,
    groups: Vec<Value>,
}
fn coverage(body: &Obj, spec: &Round<'_>) -> Result<Coverage> {
    let edges = body.obj("Edges")?;
    ensure!(
        edges.int("Count")? <= 20000,
        "Select a body with at most 20000 edges"
    );
    let indices = if spec.chain {
        Some(select::by_key(&edges)?)
    } else {
        None
    };
    let mut members = BTreeMap::<i32, Vec<usize>>::new();
    let mut groups = vec![];
    for (i, g) in spec.groups.iter().enumerate() {
        let mut expanded = BTreeSet::new();
        for &id in g.ids() {
            let e = edges.item(id)?;
            if !expanded.insert(id) {
                continue;
            }
            if let Some(map) = &indices {
                let chain = e.obj("TangentiallyConnectedEdges")?;
                expanded.extend(select::translate(&chain, map)?);
            }
        }
        for &edge in &expanded {
            members.entry(edge).or_default().push(i + 1);
        }
        ensure!(members.len() <= 256, "Tangent expansion exceeds 256 edges");
        let added: Vec<_> = expanded.iter().filter(|id| !g.ids().contains(id)).collect();
        let mut row = json!({"group":i+1,"selected":g.ids(),"expanded":expanded,"added_by_chain":added,"control_range_mm":g.range()});
        if let EdgeGroup::Variable {
            start_mm,
            end_mm,
            stations,
            ..
        } = g
        {
            row["variable"] = json!({"start_mm":start_mm,"end_mm":end_mm,
                "stations":stations.iter().flatten().map(|s|json!({"edge":s.edge,"fraction":s.fraction,"radius_mm":s.radius_mm})).collect::<Vec<_>>()});
        }
        groups.push(row);
    }
    Ok(Coverage { members, groups })
}
fn corners(
    incidence: &BTreeMap<i32, Vec<i32>>,
    setbacks: &BTreeMap<i32, f64>,
) -> (Vec<Value>, Vec<i32>) {
    let mut rows = vec![];
    let mut invalid = vec![];
    let ids = incidence
        .keys()
        .chain(setbacks.keys())
        .collect::<BTreeSet<_>>();
    for &id in ids {
        let edges = incidence.get(&id).map(Vec::as_slice).unwrap_or_default();
        let value = setbacks.get(&id);
        if edges.len() < 3 && value.is_none() {
            continue;
        }
        if edges.len() < 3 {
            invalid.push(id);
        }
        rows.push(
            json!({"vertex":id,"selected_edges":edges,"incident_count":edges.len(),
            "requested_setback_mm":value,"at_least_three_edges":edges.len()>=3}),
        );
    }
    (rows, invalid)
}
pub fn blend_screen(p: BlendScreen) -> Result<Value> {
    p.source.read(|app, _, c| {
        screen_body(
            app,
            c.obj("SurfaceBodies")?.item(p.blend.body)?,
            &p.blend,
            p.check_clearance,
        )
    })
}

pub(in crate::modeling) fn screen_body(
    app: &Obj,
    body: Obj,
    blend: &Blend,
    check_clearance: Option<bool>,
) -> Result<Value> {
    let spec = blend.spec()?;
    ensure!(body.flag("IsSolid")?, "Requires a solid body");
    let coverage = coverage(&body, &spec)?;
    let vertices = body.obj("Vertices")?;
    ensure!(vertices.int("Count")? <= 20000, "Limit to 20000 vertices");
    let map = select::by_key(&vertices)?;
    let edges = body.obj("Edges")?;
    let mut requested = BTreeMap::new();
    for s in spec.setbacks {
        vertices.item(s.vertex)?;
        requested.insert(s.vertex, s.distance_mm);
    }
    let setbacks = spec
        .setbacks
        .iter()
        .map(|v| (v.vertex, v))
        .collect::<BTreeMap<_, _>>();
    let mut incidence = BTreeMap::<i32, Vec<i32>>::new();
    let mut by_key = BTreeMap::new();
    let mut profiles = Profiles::new(app, &body)?;
    let mut widths = BTreeMap::new();
    let mut candidates = BTreeMap::new();
    let mut rolling = rolling::Group::default();
    let mut conflicts = vec![];
    let mut overlap = vec![];
    let mut unresolved = vec![];
    let mut states = BTreeMap::new();
    for (&index, groups) in &coverage.members {
        let e = edges.item(index)?;
        let key = e.int("TransientKey")?;
        ensure!(by_key.insert(key, index).is_none(), "Duplicate edge key");
        if groups.len() > 1 {
            overlap.push(index);
        }
        let mut ends = vec![];
        let mut consumed = 0.;
        let mut distances = vec![];
        for name in ["StartVertex", "StopVertex"] {
            if let Some(v) = e.optional(name)? {
                let id = *map
                    .get(&v.int("TransientKey")?)
                    .context("Vertex outside selected body")?;
                let list = incidence.entry(id).or_default();
                if !list.contains(&index) {
                    list.push(index);
                }
                ends.push(id);
                let mm = setbacks.get(&id).map_or(0., |v| v.distance(index));
                distances.push(mm);
                consumed += mm;
            }
        }
        let eval = e.obj("Evaluator")?;
        let [a, b] = eval.out_numbers::<2>("GetParamExtents")?;
        let length = eval.length_mm(a, b)?;
        ensure!(length > 0., "Degenerate edge {index}");
        let remaining = length - consumed;
        if remaining <= 1e-7 {
            conflicts.push(index);
        }
        let mut row = json!({"edge":index,"groups":groups,"vertices":ends,"length_mm":length,
                "setbacks_by_end_mm":distances,"setbacks_total_mm":consumed,"remaining_length_mm":remaining});
        match if groups.len()>1{Err(anyhow::anyhow!("Overlapping radius groups"))}else{candidate(&mut profiles,&e,key,index,spec.groups[groups[0]-1].range(),&mut rolling)}{
                Ok(None)=>{},
                Ok(Some(candidate))=>{
                    let range=spec.groups[groups[0]-1].range().map(|r|candidate.factor*r);
                    candidate.report_arc(&mut row);
                    row["normal_angle_deg"]=json!(candidate.angle);
                    row["control_setback_range_mm"]=json!(range);
                    widths.insert(key,range);
                    candidates.insert(key,candidate);
                }
                other=>unresolved.push(json!({"edge":index,"reason":other.err().map_or("Overlapping radius groups".to_string(),|e|format!("{e:#}"))})),
            }
        states.insert(index, row);
    }
    for v in spec.setbacks {
        for e in v.overrides.iter().flatten() {
            ensure!(
                incidence
                    .get(&v.vertex)
                    .is_some_and(|edges| edges.contains(&e.edge)),
                "Setback edge {} does not meet vertex {}",
                e.edge,
                v.vertex
            );
        }
    }
    let clearance = if check_clearance.unwrap_or(false) {
        let ranges = coverage
            .members
            .iter()
            .map(|(&i, groups)| {
                (
                    i,
                    (groups.len() == 1).then(|| spec.groups[groups[0] - 1].range()),
                )
            })
            .collect();
        Some(support::clearance::scan(
            &profiles,
            &body,
            &ranges,
            &rolling.sampled.rows,
        )?)
    } else {
        None
    };
    let reports = rolling.reports(&candidates, Some(&widths));
    for row in &reports.sampled.rows {
        unresolved.push(json!({"edge":row["edge"],"reason":"Sampled contacts only. No whole-edge radius limit."}));
    }
    let mut risk = reports.sampled.collapsed.clone();
    for (&key, item) in &candidates {
        let mut sides = vec![];
        for side in &item.strips {
            let (row, limit) = side.report(key, &candidates, &by_key, &widths, None, &reports);
            if limit <= 1. + 1e-7 && !risk.contains(&item.index) {
                risk.push(item.index);
            }
            sides.push(row);
        }
        states.get_mut(&item.index).context("Missing edge state")?["supports"] = json!(sides);
    }
    for data in reports.rows {
        let i = data["edge"].as_i64().context("Missing rolling index")? as i32;
        if data["reaches_boundary"] == true {
            risk.push(i);
        }
        let target = states.get_mut(&i).context("Missing rolling state")?;
        target
            .as_object_mut()
            .context("Invalid edge state")?
            .extend(data.as_object().context("Invalid rolling result")?.clone());
    }
    for t in &reports.smooth {
        let i = t["edge"].as_i64().context("Missing transition index")? as i32;
        states.get_mut(&i).context("Missing tangent state")?["tangent_transition"] = t.clone();
    }
    let (mut junctions, invalid) = corners(&incidence, &requested);
    for row in &mut junctions {
        if let Some(id) = row["vertex"].as_i64().map(|v| v as i32)
            && let Some(v) = setbacks.get(&id)
        {
            row["edge_setbacks"] = json!(
                incidence
                    .get(&id)
                    .into_iter()
                    .flatten()
                    .map(|&k| json!({"edge":k,"distance_mm":v.distance(k)}))
                    .collect::<Vec<_>>()
            );
        }
    }
    let mut result = json!({"body":blend.body,"groups":coverage.groups,"corners":junctions,
            "edges":states.into_values().collect::<Vec<_>>(),"chain_overlap_edges":overlap,
            "setback_overrun_edges":conflicts,"setbacks_below_three_edges":invalid,
            "sampled_edges":reports.sampled.rows,"contact_warnings":reports.sampled.warnings,"contact_uncertain":reports.sampled.uncertain,"contact_collapsed":reports.sampled.collapsed,"support_risk_edges":risk,"tangent_edges":reports.smooth,"unchecked_peer_pairs":reports.unchecked,"zero_limit_peer_checks":reports.blocked,"unsupported_strips":unresolved,
            "scope":"Sampled edges only test contact at control extrema. Check contact_warnings, contact_uncertain and contact_collapsed separately. ! indicates collapse at a control radius. Control extrema on straight edges including plane/cylinder junctions and curved end guides, circular arcs and full rims joining planes, cylinders, cones, spheres and ring tori. Check tangent_edges and unchecked_peer_pairs separately. Length checks sum explicit vertex setbacks. Native propagation, setback eligibility, smooth transitions and nonlocal collisions require a probe."});
    if let Some(check) = clearance {
        result["clearance"] = check;
    }
    Ok(result)
}

struct Case {
    reason: &'static str,
    scale: f64,
    only: Option<usize>,
    chain: bool,
    setbacks: bool,
}
impl BlendProbe {
    fn cases(&self, spec: &Round<'_>) -> Result<Vec<Case>> {
        ensure!(
            !self.geometry_version.is_empty(),
            "Inspect the current geometry first"
        );
        let scales = self.scales.as_deref().unwrap_or_default();
        ensure!(scales.len() <= 8, "Choose up to eight additional scales");
        let mut seen = HashSet::new();
        let requested = |scale, reason| Case {
            reason,
            scale,
            only: None,
            chain: spec.chain,
            setbacks: !spec.setbacks.is_empty(),
        };
        let mut out = vec![requested(1., "requested")];
        for &k in scales {
            ensure!(
                k > 0. && k < 1. && seen.insert(k.to_bits()),
                "Scales must be distinct and between zero and one"
            );
            ensure!(
                spec.groups.iter().all(|g| g.range()[0] * k >= 0.01)
                    && spec.setbacks.iter().all(|s| s.distance_mm * k >= 0.01
                        && s.overrides
                            .iter()
                            .flatten()
                            .all(|e| e.distance_mm * k >= 0.01)),
                "Scaled dimensions must be at least 0.01 mm"
            );
            out.push(requested(k, "scaled"));
        }
        if self.isolate.unwrap_or(false) {
            ensure!(
                spec.groups.len() <= 12,
                "Use at most twelve groups with isolation"
            );
            if spec.chain {
                out.push(Case {
                    chain: false,
                    ..requested(1., "without_chain")
                });
            }
            if !spec.setbacks.is_empty() {
                out.push(Case {
                    setbacks: false,
                    ..requested(1., "without_setbacks")
                });
            }
            if spec.groups.len() > 1 {
                for i in 1..=spec.groups.len() {
                    out.push(Case {
                        only: Some(i),
                        setbacks: false,
                        ..requested(1., "group_only")
                    });
                }
            }
        }
        Ok(out)
    }
    fn make_case(&self, spec: &Round<'_>, case: &Case) -> Blend {
        let groups = spec
            .groups
            .iter()
            .enumerate()
            .filter(|(i, _)| case.only.is_none_or(|n| n == i + 1))
            .map(|(_, g)| g.scaled(case.scale))
            .collect();
        let setbacks = case.setbacks.then(|| {
            spec.setbacks
                .iter()
                .map(|s| Setback {
                    vertex: s.vertex,
                    distance_mm: s.distance_mm * case.scale,
                    overrides: s.overrides.as_ref().map(|values| {
                        values
                            .iter()
                            .map(|e| EdgeSetback {
                                edge: e.edge,
                                distance_mm: e.distance_mm * case.scale,
                            })
                            .collect()
                    }),
                })
                .collect()
        });
        Blend {
            body: self.blend.body,
            name: self.blend.name.clone(),
            shape: BlendShape::Round {
                groups,
                setbacks,
                smooth: Some(spec.smooth),
            },
            chain: Some(case.chain),
            preserve: self.blend.preserve,
        }
    }
    fn measure(
        &self,
        spec: &Round<'_>,
        cases: Vec<Case>,
        mut test: impl FnMut(Blend) -> Result<Option<String>>,
    ) -> Result<Value> {
        let mut success = false;
        let mut largest = None::<f64>;
        let mut results = vec![];
        let mut failing = vec![];
        for case in cases {
            if success && case.reason != "requested" && case.reason != "scaled" {
                continue;
            }
            let blend = self.make_case(spec, &case);
            let err = test(blend)?;
            let passed = err.is_none();
            if case.reason == "requested" {
                success = passed;
            }
            if passed && matches!(case.reason, "requested" | "scaled") {
                largest = Some(largest.unwrap_or(0.).max(case.scale));
            }
            if let Some(id) = case.only
                && !passed
            {
                failing.push(id);
            }
            results.push(
                json!({"trial":case.reason,"scale":case.scale,"group":case.only,"chain":case.chain,
                "use_setbacks":case.setbacks,"success":passed,"error":err}),
            );
        }
        Ok(
            json!({"requested_succeeded":success,"largest_tested_success_scale":largest,
            "individually_failed_groups":failing,"geometry_version":self.geometry_version,"trials":results,
            "committed":false,"scope":"Each trial is rolled back. A failure may be caused by the feature definition, kernel, or automation. Group-only trials omit setbacks. No untested scale is implied."}),
        )
    }
}
mod limit;
pub use limit::*;

fn native_check(x: &Ctx<'_>, blend: Blend) -> Result<()> {
    blend.execute(x)?;
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
        "Native update failed"
    );
    let feature = x
        .features()?
        .obj("FilletFeatures")?
        .item(blend.name.as_str())?;
    let health = feature.int("HealthStatus")?;
    ensure!(health == 11778, "Fillet health {health}");
    Ok(())
}
fn native_trial(trials: &Trials<'_>, blend: Blend) -> Result<Option<String>> {
    let trial = trials.run(|| native_check(&trials.ctx(), blend))?;
    Ok(trial.err().map(|e| format!("{e:#}")))
}
pub fn blend_probe(a: &Obj, p: BlendProbe) -> Result<Value> {
    let spec = p.blend.spec()?;
    let cases = p.cases(&spec)?;
    let mut trials = Trials::new(a, &p.document_id, &p.geometry_version, p.blend.body)?;
    let covered = coverage(&trials.ctx().body(p.blend.body)?, &spec)?;
    trials.track(
        "Edges",
        &covered.members.keys().copied().collect::<Vec<_>>(),
    )?;
    trials.track(
        "Vertices",
        &spec.setbacks.iter().map(|v| v.vertex).collect::<Vec<_>>(),
    )?;
    let mut result = p.measure(&spec, cases, |blend| native_trial(&trials, blend))?;
    result["groups"] = json!(covered.groups);
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn probe() -> BlendProbe {
        serde_json::from_value(json!({"document_id":"demo","geometry_version":"v1","isolate":true,
            "scales":[0.75,0.5],"blend":{"body":1,"name":"Corner","chain":true,"shape":{"kind":"round",
            "groups":[{"kind":"variable","edges":[1],"start_mm":4.,"end_mm":8.,"stations":[{"edge":1,"fraction":0.25,"radius_mm":10.}]},
                      {"kind":"constant","edges":[2,3],"radius_mm":6.}],
            "setbacks":[{"vertex":2,"distance_mm":12.,"overrides":[{"edge":3,"distance_mm":8.}]}]}}})).unwrap()
    }
    #[test]
    fn scale_preserves_controls_and_isolates() -> Result<()> {
        let p = probe();
        let spec = p.blend.spec()?;
        let cases = p.cases(&spec)?;
        assert_eq!(cases.len(), 7);
        let trial = p.make_case(&spec, &cases[2]);
        let half = trial.spec()?;
        assert_eq!(half.groups[0].range(), [2., 5.]);
        assert_eq!(half.groups[1].range(), [3., 3.]);
        assert_eq!(half.setbacks[0].distance_mm, 6.);
        assert_eq!(half.setbacks[0].distance(1), 6.);
        assert_eq!(half.setbacks[0].distance(3), 4.);
        let EdgeGroup::Variable {
            end_mm, stations, ..
        } = &half.groups[0]
        else {
            bail!("Variable group changed")
        };
        assert_eq!(*end_mm, 4.);
        assert_eq!(stations.as_ref().unwrap()[0].fraction, 0.25);
        let result = p.measure(&spec, cases, |blend| {
            let s = blend.spec()?;
            Ok((s.groups[0].range()[1] > 8. && s.chain).then(|| "Group failed".into()))
        })?;
        assert_eq!(result["largest_tested_success_scale"], 0.75);
        assert_eq!(result["individually_failed_groups"], json!([1]));
        assert_eq!(result["trials"][3]["success"], true);
        assert_eq!(result["trials"][4]["success"], false);
        assert_eq!(result["trials"][5]["use_setbacks"], false);
        let ok = p.measure(&spec, p.cases(&spec)?, |_| Ok(None))?;
        assert_eq!(ok["trials"].as_array().unwrap().len(), 3);
        let mut n = 0;
        assert!(
            p.measure(&spec, p.cases(&spec)?, |_| {
                n += 1;
                bail!("Rollback failed")
            })
            .is_err()
        );
        assert_eq!(n, 1);
        Ok(())
    }
    #[test]
    fn trial_limits_and_corners() -> Result<()> {
        let mut p = probe();
        for cases in [vec![0.5, 0.5], vec![0.0001], vec![1.], vec![0.], vec![2.]] {
            p.scales = Some(cases);
            assert!(p.cases(&p.blend.spec()?).is_err());
        }
        let (rows, bad) = corners(
            &BTreeMap::from([(1, vec![1, 2]), (2, vec![1, 3, 4, 5])]),
            &BTreeMap::from([(1, 1.), (4, 1.)]),
        );
        assert_eq!(bad, [1, 4]);
        assert_eq!(rows.len(), 3);
        assert_eq!(rows[1]["incident_count"], 4);
        Ok(())
    }
}
