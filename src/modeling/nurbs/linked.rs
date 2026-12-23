//! User-triggered regeneration of fixed segments driven by a control or
//! fixed spline. Store the recipe on the output, never on its source.
use super::*;
use crate::modeling::sketch_guard::{key, sketch_constraints};
use serde::Serialize;
mod sync;
pub use sync::*;
pub(super) const STORE: &str = "Inventor2023McpSplineLinkV1";

#[derive(Deserialize, Serialize, JsonSchema, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum SplineBasis {
    Control,
    Fixed,
}
#[derive(Deserialize, Serialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum LinkAction {
    Create {
        basis: SplineBasis,
        /// One-based index within the corresponding source collection.
        index: i32,
        /// Fingerprint from inspect_control_spline or inspect_nurbs.
        fingerprint: String,
        rule: SegmentRule,
        /// New output only. Default true so coincident profiles stay out of extrusions.
        construction: Option<bool>,
    },
    Refresh {
        /// One-based target index in the fixed spline collection.
        index: i32,
        /// Omit to reuse the stored rule. Replacing it cannot retarget the source.
        replacement: Option<SegmentRule>,
        /// Allow movement of unshared and unconstrained ends of the target.
        move_endpoints: Option<bool>,
    },
}
request!(
    #[derive(Serialize)]
    LinkReview {
        document_id: String,
        geometry_version: String,
        sketch: String,
        spatial: bool,
        action: LinkAction
    }
);
request!(LinkApply {
    review: LinkReview,
    fingerprint: String
});
#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Stored {
    basis: SplineBasis,
    source_key: String,
    target_key: String,
    source_hash: String,
    topology: String,
    output_hash: String,
    construction: bool,
    rule: SegmentRule,
}
fn digest(data: &impl Serialize) -> Result<String> {
    Ok(references::hash(&serde_json::to_vec(data)?))
}
fn fixed_set(s: &Obj, spatial: bool) -> Result<Obj> {
    s.obj(if spatial {
        "SketchFixedSplines3D"
    } else {
        "SketchFixedSplines"
    })
}
impl SplineBasis {
    fn set(self, s: &Obj, spatial: bool) -> Result<Obj> {
        match self {
            Self::Fixed => fixed_set(s, spatial),
            Self::Control => s.obj(if spatial {
                "SketchControlPointSplines3D"
            } else {
                "SketchControlPointSplines"
            }),
        }
    }
    fn inspect(self, a: &Obj, p: &ReadNurbs) -> Result<Value> {
        match self {
            Self::Control => inspect_control_spline(
                a,
                ReadControlSpline {
                    document_id: p.document_id.clone(),
                    sketch: p.sketch.clone(),
                    spatial: p.spatial,
                    index: p.index,
                },
            ),
            Self::Fixed => inspect_nurbs(
                a,
                ReadNurbs {
                    document_id: p.document_id.clone(),
                    sketch: p.sketch.clone(),
                    spatial: p.spatial,
                    index: p.index,
                },
            ),
        }
    }
}
fn lookup(set: &Obj, wanted: &str) -> Result<i32> {
    let n = set.int("Count")?;
    ensure!((1..=4096).contains(&n), "Invalid spline collection size");
    let mut found = None;
    for i in 1..=n {
        if key(&set.item(i)?)? == wanted {
            ensure!(found.is_none(), "Ambiguous spline reference");
            found = Some(i);
        }
    }
    found.context("Spline reference missing or changed. Do not rebind by index")
}
fn output_hash(state: &Value) -> Result<String> {
    digest(&(
        &state["source"],
        &state["construction"],
        &state["closed"],
        &state["reference"],
        &state["defined_by_edge"],
    ))
}
fn topology(source: &Value) -> Result<String> {
    let c = if source["planar"].is_object() {
        &source["planar"]
    } else {
        &source["spatial"]
    };
    let knots = c["knots"].as_array().context("Missing source knots")?;
    let repeated: Vec<_> = knots.windows(2).map(|p| p[0] == p[1]).collect();
    digest(&(
        &c["order"],
        &c["periodic"],
        c["poles_mm"].as_array().map(Vec::len),
        repeated,
    ))
}
fn read(f: &Obj) -> Result<Stored> {
    let saved: Stored = serde_json::from_slice(&record::read(f, STORE)?)?;
    ensure!(
        key(f)? == saved.target_key && saved.source_key != saved.target_key,
        "Copied or invalid segment link"
    );
    saved.rule.validate()?;
    Ok(saved)
}
pub fn spline_link_status(a: &Obj, p: ReadNurbs) -> Result<Value> {
    let doc = target(a, &p.document_id, &[PART])?;
    let c = doc.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &doc, c: &c };
    let (s, f) = live::fixed(&c, &p.sketch, p.spatial, p.index)?;
    let stored = read(&f)?;
    let output = live::snapshot(&x, &s, &f, p.spatial, p.index)?;
    let intact = output_hash(&output)? == stored.output_hash;
    let query = || -> Result<Value> {
        let i = lookup(&stored.basis.set(&s, p.spatial)?, &stored.source_key)?;
        let input = stored.basis.inspect(a, &ReadNurbs { index: i, ..p })?;
        ensure!(
            input["reference_hash"] == stored.source_key && input["audit"].is_object(),
            "Source basis cannot be audited"
        );
        let changed = digest(&input["source"])? != stored.source_hash;
        let different = topology(&input["source"])? != stored.topology;
        Ok(
            json!({"resolved":true,"index":i,"source_changed":changed,"topology_changed":different,
           "needs_replacement":different && stored.rule.edits.is_some(),"source":input}),
        )
    };
    let state = query().unwrap_or_else(|err| json!({"resolved":false,"reason":format!("{err:#}")}));
    ensure!(
        output["geometry_version"] == c.text("ModelGeometryVersion")?,
        "Geometry changed during inspection"
    );
    Ok(
        json!({"record":stored,"target":output,"output_intact":intact,"input":state,"mode":"explicit_refresh"}),
    )
}

struct Plan {
    sketch: Obj,
    source: Obj,
    source_info: Value,
    old: Option<(i32, Value)>,
    basis: SplineBasis,
    construction: bool,
    rule: SegmentRule,
    proposal: Value,
    fingerprint: String,
    count: i32,
}
fn constraints(s: &Obj, spatial: bool) -> Result<Value> {
    let (list, _) = sketch_constraints(s, spatial)?;
    let pairs: Vec<_> = list.into_iter().map(|(k, (_, v))| (k, v)).collect();
    Ok(json!(pairs))
}
impl LinkReview {
    fn query(&self, index: i32) -> ReadNurbs {
        ReadNurbs {
            document_id: self.document_id.clone(),
            sketch: self.sketch.clone(),
            spatial: self.spatial,
            index,
        }
    }
    fn plan(&self, x: &Ctx<'_>) -> Result<Plan> {
        check::label(&self.sketch)?;
        ensure!(
            x.c.text("ModelGeometryVersion")? == self.geometry_version
                && !x.d.flag("RequiresUpdate")?,
            "Refresh the part and geometry version"
        );
        let sketch =
            x.c.obj(if self.spatial {
                "Sketches3D"
            } else {
                "Sketches"
            })?
            .item(self.sketch.as_str())?;
        ensure!(
            sketch.int("HealthStatus")? == 11778,
            "Source sketch is unhealthy"
        );
        let fixed = fixed_set(&sketch, self.spatial)?;
        let count = fixed.int("Count")?;
        let mut old = None;
        let mut previous = None;
        let (basis, index, rule, construction) = match &self.action {
            LinkAction::Create {
                basis,
                index,
                rule,
                construction,
                ..
            } => (*basis, *index, rule.clone(), construction.unwrap_or(true)),
            LinkAction::Refresh {
                index, replacement, ..
            } => {
                check::index(*index)?;
                let f = fixed.item(*index)?;
                let saved = read(&f)?;
                let current = live::snapshot(x, &sketch, &f, self.spatial, *index)?;
                ensure!(
                    output_hash(&current)? == saved.output_hash,
                    "Linked geometry or ownership changed outside this tool"
                );
                let pos = lookup(&saved.basis.set(&sketch, self.spatial)?, &saved.source_key)?;
                let rule = replacement.as_ref().unwrap_or(&saved.rule).clone();
                old = Some((*index, current));
                let identity = (saved.basis, pos, rule, saved.construction);
                previous = Some(saved);
                identity
            }
        };
        check::index(index)?;
        rule.validate()?;
        let source = basis.set(&sketch, self.spatial)?.item(index)?;
        ensure!(
            !record::contains(&source, STORE)?,
            "Linked outputs cannot be used as link sources"
        );
        let source_info = basis.inspect(x.a, &self.query(index))?;
        ensure!(
            source_info["audit"].is_object()
                && source_info["reference_hash"] == key(&source)?
                && source_info["geometry_version"] == self.geometry_version,
            "Invalid source geometry or identity"
        );
        if let LinkAction::Create { fingerprint, .. } = &self.action {
            ensure!(
                source_info["fingerprint"] == *fingerprint,
                "Stale source fingerprint"
            );
        }
        if let Some(saved) = &previous {
            ensure!(saved.source_key == key(&source)?, "Source identity changed");
            if rule.edits.is_some()
                && matches!(
                    self.action,
                    LinkAction::Refresh {
                        replacement: None,
                        ..
                    }
                )
            {
                ensure!(
                    saved.topology == topology(&source_info["source"])?,
                    "Changed source topology. Review all edit indices and supply a replacement rule"
                );
            }
        }
        let tg = x.a.obj("TransientGeometry")?;
        let proposal = match serde_json::from_value::<NurbsSource>(source_info["source"].clone())? {
            NurbsSource::Planar(n) => n.expand()?.segment(&tg, &rule)?.1,
            NurbsSource::Spatial(n) => n.expand()?.segment(&tg, &rule)?.1,
        };
        let fingerprint = digest(&(
            self,
            &source_info,
            &old,
            &previous,
            &proposal["result"],
            count,
            constraints(&sketch, self.spatial)?,
        ))?;
        Ok(Plan {
            sketch,
            source,
            source_info,
            old,
            basis,
            rule,
            construction,
            proposal,
            fingerprint,
            count,
        })
    }
}

impl Plan {
    fn execute(&self, x: &Ctx<'_>, request: &LinkReview) -> Result<Value> {
        match serde_json::from_value::<NurbsSource>(self.proposal["result"].clone())? {
            NurbsSource::Planar(n) => self.write(x, request, n.expand()?),
            NurbsSource::Spatial(n) => self.write(x, request, n.expand()?),
        }
    }
    fn write<const N: usize>(
        &self,
        x: &Ctx<'_>,
        request: &LinkReview,
        next: Curve<N>,
    ) -> Result<Value> {
        let spatial = N == 3;
        ensure!(request.spatial == spatial, "Dimensionality mismatch");
        let tg = x.a.obj("TransientGeometry")?;
        let g = next.geometry(&tg)?;
        let original = self.source.obj("Geometry")?;
        let before = sketch_constraints(&self.sketch, spatial)?.0;
        let mut change = Value::Null;
        let (index, f) = if let Some((i, state)) = &self.old {
            let old = fixed_set(&self.sketch, spatial)?.item(*i)?;
            let current =
                control_knots::compact::<N>(&old.obj("Geometry")?.fixed_spline_data(spatial)?)?;
            let [a, b] = current.endpoints()?;
            let [u, v] = next.endpoints()?;
            ensure!(
                (distance(a, b) <= 1e-5) == (distance(u, v) <= 1e-5),
                "Cannot change open or closed topology during refresh"
            );
            ensure!(
                matches!(
                    request.action,
                    LinkAction::Refresh {
                        move_endpoints: Some(true),
                        ..
                    }
                ) || (distance(a, u) <= 1e-6 && distance(b, v) <= 1e-6),
                "Set move_endpoints to review relocation of independent endpoints"
            );
            change = current.compare(&next)?;
            request.query(*i).replace(
                x,
                current,
                next.clone(),
                Some(
                    state["fingerprint"]
                        .as_str()
                        .context("Missing target fingerprint")?,
                ),
            )?;
            let existing = fixed_set(&self.sketch, spatial)?.item(*i)?;
            ensure!(
                old.same(&existing)? && key(&existing)? == read(&existing)?.target_key,
                "Target identity changed"
            );
            existing
                .obj("AttributeSets")?
                .item(STORE)?
                .call("Delete", vec![])?;
            (*i, existing)
        } else {
            let added = fixed_set(&self.sketch, spatial)?.make("Add", vec![g.as_arg()])?;
            added.set("Construction", self.construction)?;
            self.sketch.call("Solve", vec![])?;
            ensure!(
                bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
                "Segment rebuild failed"
            );
            let i = lookup(&fixed_set(&self.sketch, spatial)?, &key(&added)?)?;
            (i, added)
        };
        let set = fixed_set(&self.sketch, spatial)?;
        ensure!(
            set.int("Count")? == self.count + i32::from(self.old.is_none())
                && set.item(index)?.same(&f)?
                && !x.d.flag("RequiresUpdate")?
                && self.sketch.int("HealthStatus")? == 11778,
            "Unexpected sketch or fixed spline state"
        );
        let actual = f.obj("Geometry")?;
        live::verify_data(&g, &actual, spatial)?;
        let audit = next.audit(&actual, &[0., 0.25, 0.5, 0.75, 1.], false)?;
        let output = live::snapshot(x, &self.sketch, &f, spatial, index)?;
        ensure!(
            output["construction"] == self.construction
                && output["reference"] == false
                && output["defined_by_edge"] == false,
            "Unexpected output ownership or construction state"
        );
        let data = Stored {
            basis: self.basis,
            source_key: key(&self.source)?,
            target_key: key(&f)?,
            source_hash: digest(&self.source_info["source"])?,
            topology: topology(&self.source_info["source"])?,
            output_hash: output_hash(&output)?,
            construction: self.construction,
            rule: self.rule.clone(),
        };
        record::write(&f, STORE, &serde_json::to_vec(&data)?)?;
        ensure!(
            digest(&read(&f)?)? == digest(&data)?,
            "Link readback mismatch"
        );
        let sources = self.basis.set(&self.sketch, spatial)?;
        let pos = lookup(&sources, &data.source_key)?;
        ensure!(
            self.source_info["reference_hash"] == data.source_key
                && sources.item(pos)?.same(&self.source)?,
            "Source identity changed"
        );
        live::verify_data(&original, &self.source.obj("Geometry")?, spatial)?;
        let after = sketch_constraints(&self.sketch, spatial)?.0;
        for (k, (old, def)) in &before {
            let (now, current) = after.get(k).context("Missing source constraint")?;
            ensure!(
                old.same(now)? && current == def,
                "Existing constraint changed"
            );
        }
        Ok(
            json!({"target_index":index,"input_index":pos,"target_key":data.target_key,"source_key":data.source_key,
            "audit":audit,"change":change,"construction":self.construction,"preserved_constraints":before.len(),
            "source_unchanged":true,"mode":"explicit_refresh"}),
        )
    }
}
fn run(a: &Obj, request: LinkReview, fingerprint: Option<String>) -> Result<Value> {
    let d = target(a, &request.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let tm = a.obj("TransactionManager")?;
    ensure!(
        d.flag("IsModifiable")? && tm.pending_transaction()?.is_none(),
        "Use an idle active part"
    );
    let plan = request.plan(&x)?;
    if let Some(fp) = fingerprint {
        ensure!(
            plan.fingerprint == fp,
            "Stale link review. Review again before applying"
        );
        let result = transaction(a, &d, "MCP linked spline", || plan.execute(&x, &request))?;
        return Ok(
            json!({"committed":true,"geometry_version":c.text("ModelGeometryVersion")?,"result":result}),
        );
    }
    let dirty = d.flag("Dirty")?;
    let tx = tm.make(
        "StartTransaction",
        vec![d.as_arg(), "MCP spline link review".into()],
    )?;
    let result = plan.execute(&x, &request);
    tx.call("Abort", vec![])
        .context("Link trial rollback failed. Inspect the part")?;
    ensure!(
        tm.pending_transaction()?.is_none()
            && id(&active(a)?)? == request.document_id
            && dirty == d.flag("Dirty")?
            && request.plan(&x)?.fingerprint == plan.fingerprint,
        "Part failed linked spline rollback verification"
    );
    Ok(match result {
        Ok(report) => {
            json!({"committed":false,"rollback_verified":true,"fits":true,"trial":report,"proposal":plan.proposal,"fingerprint":plan.fingerprint})
        }
        Err(err) => {
            json!({"committed":false,"rollback_verified":true,"fits":false,"error":format!("{err:#}"),"proposal":plan.proposal})
        }
    })
}
pub fn spline_link_review(a: &Obj, p: LinkReview) -> Result<Value> {
    run(a, p, None)
}
pub fn spline_link_apply(a: &Obj, p: LinkApply) -> Result<Value> {
    run(a, p.review, Some(p.fingerprint))
}
