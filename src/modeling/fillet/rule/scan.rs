use super::*;

fn map(coll: &Obj) -> Result<HashMap<i32, i32>> {
    let n = coll.int("Count")?;
    ensure!(
        n <= 20000,
        "Use a body with at most 20000 faces and 20000 edges"
    );
    let keys = select::by_key(coll)?;
    ensure!(
        keys.len() == n as usize,
        "Ambiguous topology keys on this body"
    );
    Ok(keys)
}
fn quant(v: f64) -> i64 {
    (v * 1e6).round() as i64
}
fn canonical(v: P3) -> [i64; 3] {
    let a = v.map(quant);
    a.min(a.map(|x| -x))
}
struct ContextMap {
    faces: HashMap<i32, i32>,
    edges: HashMap<i32, i32>,
    owners: bool,
    inward: bool,
    normals: bool,
}
impl ContextMap {
    fn face(&self, f: &Obj) -> Result<FaceInfo> {
        let face = *self
            .faces
            .get(&f.int("TransientKey")?)
            .context("Support outside body")?;
        let surface = inspect::surface(f.int("SurfaceType")?);
        let normal = if self.normals && surface == "plane" {
            Some(normal(f)?)
        } else {
            None
        };
        let feature = if self.owners {
            Some(f.obj("CreatedByFeature")?.text("Name")?)
        } else {
            None
        };
        let inward = if self.inward && matches!(surface, "cylinder" | "cone") {
            Some(select::radial_inward(f)?)
        } else {
            None
        };
        Ok(FaceInfo {
            face,
            surface,
            normal,
            feature,
            inward,
        })
    }
    fn edge(&self, e: &Obj, edge: i32, side: EdgeSide) -> Result<EdgeInfo> {
        let fs = e.obj("Faces")?;
        ensure!(fs.int("Count")? == 2, "Requires two incident faces");
        let adjacent = [self.face(&fs.item(1)?)?, self.face(&fs.item(2)?)?];
        ensure!(adjacent[0].face != adjacent[1].face, "Seam is not a corner");
        let curve = select::geo(e, Selection::Edges)?;
        let eval = e.obj("Evaluator")?;
        let [a, b] = eval.out_numbers::<2>("GetParamExtents")?;
        let length_mm = eval.length_mm(a, b)?;
        ensure!(length_mm.is_finite() && length_mm > 1e-7, "Degenerate edge");
        let radius_mm = select::radius(e, curve)?;
        let axis = match curve {
            "line" => Some(unit(sub(
                eval.curve_value(b, false)?,
                eval.curve_value(a, false)?,
            ))?),
            "circle" | "arc" => Some(unit(inspect::vector(&e.obj("Geometry")?.obj("Normal")?)?)?),
            _ => None,
        };
        let mut surfaces = [adjacent[0].surface, adjacent[1].surface];
        surfaces.sort();
        let (anchor_mm, points) = if curve == "circle" {
            let center = xyz(&e.obj("Geometry")?.obj("Center")?)?;
            (center, vec![center.map(quant)])
        } else {
            let n = if curve == "line" { 2 } else { 8 };
            let samples = eval.edge_samples(n)?;
            let mut pts = samples.iter().map(|p| p.map(quant)).collect::<Vec<_>>();
            let mut reverse = pts.clone();
            reverse.reverse();
            if reverse < pts {
                pts = reverse;
            }
            (samples[n / 2], pts)
        };
        let key = digest(&(
            side,
            curve,
            quant(length_mm),
            radius_mm.map(quant),
            axis.map(canonical),
            surfaces,
            points,
        ))?;
        Ok(EdgeInfo {
            edge,
            side,
            curve,
            length_mm,
            radius_mm,
            anchor_mm,
            axis,
            adjacent,
            key,
        })
    }
}

impl FilletRule {
    pub(super) fn scan(
        &self,
        x: &Ctx<'_>,
        document: Option<&str>,
        version: &str,
    ) -> Result<Review> {
        self.validate()?;
        let body = x.body(self.body)?;
        ensure!(body.flag("IsSolid")?, "Rule fillets require a solid body");
        let owners = self.owners().next().is_some();
        if owners {
            ensure!(
                document.is_some(),
                "Face creator rules require an active IPT"
            );
            let all = x.features()?;
            for name in self.owners() {
                ensure!(
                    all.item(name.as_str())?.text("Name")? == *name,
                    "Check the exact face creator name"
                );
            }
        }
        let edges = body.obj("Edges")?;
        let supports = || self.selectors().flat_map(|s| s.adjacent.iter().flatten());
        let keys = ContextMap {
            faces: map(&body.obj("Faces")?)?,
            edges: map(&edges)?,
            owners,
            inward: supports().any(|s| s.inward.is_some()),
            normals: supports().any(|s| s.normal.is_some()),
        };
        let mut sides = BTreeMap::new();
        let mut counts = vec![];
        for (side, name) in [
            (EdgeSide::Convex, "ConvexEdges"),
            (EdgeSide::Concave, "ConcaveEdges"),
        ] {
            let ids = select::translate(&body.obj(name)?, &keys.edges)?;
            counts.push(ids.len());
            for id in ids {
                ensure!(
                    sides.insert(id, side).is_none(),
                    "Duplicate or conflicting Inventor convexity at edge {id}"
                );
            }
        }
        let mut info = BTreeMap::new();
        let mut issues = vec![];
        let mut sets = vec![BTreeSet::new(); self.groups.len()];
        let mut excluded = BTreeMap::new();
        let mut exclusion_hits = vec![0_usize; self.exclude.as_ref().map_or(0, Vec::len)];
        for (&id, &side) in &sides {
            let edge = edges.item(id)?;
            let row = match keys.edge(&edge, id, side) {
                Ok(v) => v,
                Err(err) => {
                    issues.push(json!({"edge":id,"error":format!("{err:#}")}));
                    continue;
                }
            };
            for (i, rule) in self.groups.iter().enumerate() {
                if rule.include.iter().any(|s| s.accepts(&row)) {
                    sets[i].insert(id);
                }
            }
            for (i, rule) in self.exclude.iter().flatten().enumerate() {
                if rule.accepts(&row) {
                    exclusion_hits[i] += 1;
                    excluded.entry(id).or_insert_with(Vec::new).push(i + 1);
                }
            }
            info.insert(id, row);
        }
        let mut groups = vec![];
        let mut details = vec![];
        let mut members = BTreeMap::<i32, Vec<usize>>::new();
        let mut skipped = BTreeSet::new();
        for (i, seeds) in sets.into_iter().enumerate() {
            let mut expanded = seeds.clone();
            if self.expand_tangent.unwrap_or(false) {
                let mut visited = BTreeSet::new();
                for &id in &seeds {
                    if visited.contains(&id) {
                        continue;
                    }
                    let chain = edges.item(id)?.obj("TangentiallyConnectedEdges")?;
                    let linked = select::translate(&chain, &keys.edges)?;
                    ensure!(linked.contains(&id), "Invalid tangent chain for edge {id}");
                    for e in linked {
                        visited.insert(e);
                        if info.contains_key(&e) {
                            expanded.insert(e);
                        }
                    }
                }
            }
            let mut ids = vec![];
            for &id in &expanded {
                if excluded.contains_key(&id) {
                    skipped.insert(id);
                    continue;
                }
                members.entry(id).or_default().push(i + 1);
                ids.push(id);
            }
            let added = expanded.difference(&seeds).copied().collect::<Vec<_>>();
            details.push(json!({"group":i+1,"radius_mm":self.groups[i].radius_mm,"all_side":self.all_side(i),"seed_count":seeds.len(),"expanded_count":expanded.len(),"selected_count":ids.len(),"added_by_chain":&added[..added.len().min(128)],"edges":&ids[..ids.len().min(128)]}));
            groups.push(ids);
        }
        let overlapping = members
            .iter()
            .filter_map(|(&i, v)| (v.len() > 1).then_some(i))
            .collect::<Vec<_>>();
        let mut blocked = vec![];
        if (0..self.groups.len()).any(|i| self.all_side(i).is_some()) {
            if self.whole_side().is_none() {
                blocked.push("whole_side_requires_single_group");
            }
            if x.c.obj("SurfaceBodies")?.int("Count")? != 1 {
                blocked.push("whole_side_requires_single_body");
            }
            if self.smooth == Some(true) || self.groups.iter().any(|g| g.curvature == Some(true)) {
                blocked.push("whole_side_requires_constant_tangent_radius");
            }
        }
        if !issues.is_empty() {
            blocked.push("inspection_failed");
        }
        if !overlapping.is_empty() {
            blocked.push("overlapping_groups");
        }
        if groups.iter().any(Vec::is_empty) {
            blocked.push("empty_group");
        }
        if members.len() > 128 {
            blocked.push("over_128_edges");
        }
        if self.expected_edges.is_some_and(|n| n != members.len()) {
            blocked.push("edge_count_mismatch");
        }
        let mut baseline = vec![];
        let mut rows = vec![];
        for (&edge, gs) in members.iter().take(128) {
            let row = &info[&edge];
            rows.push(row);
            baseline.push(RuleStamp {
                edge,
                group: gs[0],
                key: row.key.clone(),
            });
        }
        if validate_stamps(&baseline).is_err() {
            blocked.push("ambiguous_signatures");
        }
        if members.len() > 128
            || !overlapping.is_empty()
            || !issues.is_empty()
            || blocked.contains(&"ambiguous_signatures")
        {
            baseline.clear();
        }
        let omitted = skipped
            .iter()
            .take(128)
            .map(|i| json!({"edge":i,"rules":excluded[i]}))
            .collect::<Vec<_>>();
        let mut report = json!({"rule":self,"counts":{"total":keys.edges.len(),"convex":counts[0],"concave":counts[1],"unclassified":keys.edges.len()-sides.len(),"inspection_failed":issues.len(),"selected":members.len(),"excluded":skipped.len()},
 "groups":details,"edges":rows,"exclusion_hits":exclusion_hits,"excluded":omitted,"conflicting_edges":&overlapping[..overlapping.len().min(128)],"issues":&issues[..issues.len().min(12)],
 "baseline":baseline,"eligible":blocked.is_empty(),"can_apply":blocked.is_empty()&&document.is_some(),"blocked":blocked,
 "scope":"Native convex and concave collections only. Tangency expands before exclusions. Up to 128 rows per list. Geometry signatures are sampled at 0.000001 mm, not persistent references. Changed geometry is removed and added."});
        if let Some(side) = self.whole_side() {
            report["whole_side"] = json!({"selection":side, "smooth":false,
                "scope":"Single solid and one constant tangent radius. Inventor re-evaluates the entire side on rebuild. expected_edges checks the initial selection only."});
        }
        if blocked.is_empty() {
            if let Some(id) = document {
                report["fingerprint"] = json!(digest(&(id, version, &report))?);
            }
            report["blend"] = json!({"name":self.name,"body":self.body,"shape":{"kind":"round","smooth":self.smooth,"groups":self.groups.iter().zip(&groups).map(|(r,edges)|json!({"kind":"constant","edges":edges,"radius_mm":r.radius_mm,"curvature":r.curvature})).collect::<Vec<_>>()},"chain":false,"preserve":self.preserve});
        }
        Ok(Review {
            groups,
            baseline,
            report,
        })
    }
}
