//! Snapshot the model while the trial or live transaction is still active.
//! Reference-key contexts are deliberately private to this STA call.
use super::*;
use crate::com::Dispatch;
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

const UP_TO_DATE: i32 = 11778;
const VERTEX: i32 = 67120432;
const ON_POINT: i32 = 12804;
const FIXED: i32 = 12806;
const EPS_MM: f64 = 1e-5;

fn items(o: &Obj, name: &str, max: i32) -> Result<Vec<Obj>> {
    let c = o.obj(name)?;
    let n = c.int("Count")?;
    ensure!(
        (0..=max).contains(&n),
        "Expected at most {max} {name} for a rebind"
    );
    (1..=n).map(|i| c.item(i)).collect()
}
fn position(o: &Obj) -> Result<P3> {
    let p = xyz(o)?;
    ensure!(
        p.iter().all(|v| v.is_finite()),
        "Invalid native coordinates"
    );
    Ok(p)
}
fn moved(old: P3, new: P3, delta: P3) -> bool {
    (0..3).all(|i| (old[i] + delta[i] - new[i]).abs() <= EPS_MM)
}
fn rounded(v: f64) -> f64 {
    // Avoid signing numerically insignificant mass-property drift between
    // the original and a freshly reopened private copy.
    let x = (v * 1e7).round() / 1e7;
    if x == 0. { 0. } else { x }
}
#[derive(Serialize, PartialEq, Eq)]
struct Identity {
    key: String,
    name: String,
    #[serde(rename = "type")]
    kind: i32,
    health: i32,
}
impl Identity {
    fn read(o: &Obj) -> Result<Self> {
        let name = o.text("Name")?;
        let health = o.int("HealthStatus")?;
        ensure!(
            health == UP_TO_DATE,
            "Unhealthy or inactive history item {name} ({health})"
        );
        Ok(Self {
            key: key(o)?,
            kind: o.int("Type")?,
            name,
            health,
        })
    }
}
fn history(c: &Obj, name: &str) -> Result<Vec<Identity>> {
    let mut seen = BTreeSet::new();
    let mut out = vec![];
    for item in items(c, name, 512)? {
        let id = Identity::read(&item).with_context(|| format!("Read {name} identity"))?;
        ensure!(seen.insert(id.key.clone()), "Repeated {name} key");
        out.push(id);
    }
    Ok(out)
}

#[derive(Serialize)]
struct Parameter {
    key: String,
    name: String,
    units: String,
    expression: String,
    value: f64,
}
impl Parameter {
    fn same(&self, other: &Self) -> bool {
        self.key == other.key
            && self.name == other.name
            && self.units == other.units
            && self.expression == other.expression
            && (self.value - other.value).abs() <= 1e-10 * (1. + self.value.abs())
    }
}
fn parameters(c: &Obj) -> Result<Vec<Parameter>> {
    let mut seen = BTreeSet::new();
    let mut out = vec![];
    for p in items(&c.obj("Parameters")?, "ModelParameters", 2048)? {
        let name = p.text("Name")?;
        let id = key(&p).with_context(|| format!("Read native parameter key for {name}"))?;
        let value = p.number("Value")?;
        ensure!(
            seen.insert(id.clone()) && value.is_finite(),
            "Invalid model parameter {name}"
        );
        out.push(Parameter {
            key: id,
            name,
            units: p.text("Units")?,
            expression: p.text("Expression")?,
            value,
        });
    }
    out.sort_by(|a, b| a.key.cmp(&b.key));
    Ok(out)
}

struct ContextKey<'a> {
    manager: &'a Obj,
    id: i32,
}
impl Drop for ContextKey<'_> {
    fn drop(&mut self) {
        let _ = self.manager.call("ReleaseKeyContext", vec![self.id.into()]);
    }
}
struct VertexRef {
    raw: Vec<u8>,
    context: Vec<u8>,
    entity: Obj,
}
impl VertexRef {
    fn read(manager: &Obj, entity: Obj) -> Result<Self> {
        let ctx = ContextKey {
            manager,
            id: i32::try_from(&manager.call("CreateKeyContext", vec![])?)?,
        };
        let raw = entity.read_key(ctx.id)?;
        let context = manager.save_context(ctx.id)?;
        ensure!(
            !raw.is_empty() && !context.is_empty(),
            "Missing work point vertex key or context"
        );
        Ok(Self {
            raw,
            context,
            entity,
        })
    }
    // A regenerated vertex can get a new transient ID. Bind the old key in
    // the updated document and compare two *current* entities instead.
    fn check(&self, manager: &Obj, new: &Self) -> Result<()> {
        let ctx = ContextKey {
            manager,
            id: manager.load_context(&self.context)?,
        };
        let bound = manager.bind_key(&self.raw, ctx.id)?;
        ensure!(
            bound.int("Type")? == VERTEX
                && bound.int("TransientKey")? == new.entity.int("TransientKey")?
                && bound.obj("Parent")?.same(&new.entity.obj("Parent")?)?,
            "Work point vertex reference was replaced or became ambiguous"
        );
        Ok(())
    }
}

#[derive(Serialize)]
struct WorkPoint {
    #[serde(flatten)]
    id: Identity,
    definition_type: i32,
    position_mm: P3,
    source_type: Option<i32>,
    source_key: Option<String>,
    vertex_feature_keys: Vec<String>,
    unknown_vertex_owners: usize,
    #[serde(skip)]
    vertex: Option<VertexRef>,
}
impl WorkPoint {
    fn read(o: &Obj, manager: &Obj) -> Result<Self> {
        let mut row = Self {
            id: Identity::read(o)?,
            definition_type: o.int("DefinitionType")?,
            position_mm: position(&o.obj("Point")?)?,
            source_type: None,
            source_key: None,
            vertex_feature_keys: vec![],
            unknown_vertex_owners: 0,
            vertex: None,
        };
        if row.definition_type == ON_POINT {
            let source = o
                .obj("Definition")?
                .interface(Dispatch::PointWorkPointDef)?
                .obj("Point")?;
            let kind = source.int("Type")?;
            row.source_type = Some(kind);
            if kind == VERTEX {
                ensure!(
                    moved(row.position_mm, position(&source.obj("Point")?)?, [0.; 3]),
                    "Work point {} is detached from its vertex",
                    row.id.name
                );
                let mut creators = BTreeSet::new();
                for f in items(&source, "Faces", 256)? {
                    match f.obj("CreatedByFeature").and_then(|v| key(&v)) {
                        Ok(v) => {
                            creators.insert(v);
                        }
                        Err(_) => row.unknown_vertex_owners += 1,
                    }
                }
                row.vertex_feature_keys = creators.into_iter().collect();
                row.vertex = Some(VertexRef::read(manager, source)?);
            } else {
                row.source_key =
                    Some(key(&source).context("Unsupported point source for work point")?);
            }
        }
        Ok(row)
    }
    fn check(
        &self,
        other: &Self,
        manager: &Obj,
        feature: &str,
        isolated: bool,
        delta: P3,
    ) -> Result<&'static str> {
        ensure!(
            self.id == other.id
                && self.definition_type == other.definition_type
                && self.source_type == other.source_type
                && self.source_key == other.source_key,
            "Existing work point or input changed on {}",
            self.id.name
        );
        let status = if let Some(old) = &self.vertex {
            let new = other
                .vertex
                .as_ref()
                .context("Vertex attachment disappeared")?;
            old.check(manager, new)
                .with_context(|| format!("Verify vertex of {}", self.id.name))?;
            ensure!(
                self.vertex_feature_keys == other.vertex_feature_keys
                    && self.unknown_vertex_owners == other.unknown_vertex_owners,
                "Vertex adjacency changed for {}",
                self.id.name
            );
            if isolated
                || (self.unknown_vertex_owners == 0
                    && self.vertex_feature_keys.len() == 1
                    && self.vertex_feature_keys[0] == feature)
            {
                ensure!(
                    moved(self.position_mm, other.position_mm, delta),
                    "Work point {} did not follow the translated iFeature",
                    self.id.name
                );
                "translated_vertex"
            } else {
                // A vertex at the intersection with a different feature need
                // not translate rigidly. Only assert the native attachment.
                "attached_vertex"
            }
        } else if self.definition_type == FIXED {
            ensure!(
                moved(self.position_mm, other.position_mm, [0.; 3]),
                "Unexpected fixed point movement on {}",
                self.id.name
            );
            "fixed"
        } else {
            "identity_and_health"
        };
        Ok(status)
    }
}

struct Body {
    solid: bool,
    bounds: [P3; 2],
    volume: f64,
}
impl Body {
    fn read(b: &Obj) -> Result<Self> {
        let solid = b.flag("IsSolid")?;
        let volume = if solid {
            b.precise_volume_cm3()? * 1000.
        } else {
            0.
        };
        ensure!(
            volume.is_finite() && (!solid || volume > 0.),
            "Cannot measure native body volume"
        );
        let range = b.obj("PreciseRangeBox").or_else(|_| b.obj("RangeBox"))?;
        let extent = [
            position(&range.obj("MinPoint")?)?,
            position(&range.obj("MaxPoint")?)?,
        ];
        ensure!(
            (0..3).all(|i| extent[0][i] <= extent[1][i]),
            "Invalid body bounds"
        );
        Ok(Self {
            solid,
            volume,
            bounds: extent,
        })
    }
    fn report(&self) -> Value {
        json!({"solid":self.solid,"bounds_mm":self.bounds.map(|p|p.map(rounded)),
            "volume_mm3":rounded(self.volume)})
    }
    fn verify_translation(&self, after: &Self, delta: P3) -> Result<()> {
        ensure!(
            self.solid == after.solid
                && (self.volume - after.volume).abs() <= 1e-5 + 1e-9 * self.volume,
            "Independent iFeature volume or solid type changed"
        );
        ensure!(
            (0..2).all(|i| moved(self.bounds[i], after.bounds[i], delta)),
            "Independent iFeature bounds did not follow the requested translation"
        );
        Ok(())
    }
}

pub(super) struct State {
    feature: Identity,
    sketch: Identity,
    features: Vec<Identity>,
    sketches: Vec<Identity>,
    spatial_sketches: Vec<Identity>,
    planes: Vec<Identity>,
    axes: Vec<Identity>,
    parameters: Vec<Parameter>,
    dependents: Vec<String>,
    points: BTreeMap<String, WorkPoint>,
    bodies: Vec<Body>,
    manager: Obj,
}
impl State {
    pub(super) fn read(x: &Ctx<'_>, feature: &Obj, sketch: &Obj) -> Result<Self> {
        ensure!(!x.d.flag("RequiresUpdate")?, "Model requires an update");
        let feature = Identity::read(feature)?;
        let sketch_id = Identity::read(sketch)?;
        let features = history(x.c, "Features")?;
        ensure!(
            features.iter().any(|id| id == &feature),
            "Missing selected iFeature in native history"
        );
        let mut dependents = items(sketch, "Dependents", 512)?
            .iter()
            .map(key)
            .collect::<Result<Vec<_>>>()?;
        dependents.sort();
        ensure!(
            dependents.contains(&feature.key),
            "Placed sketch is not linked to the iFeature"
        );
        let manager = x.d.obj("ReferenceKeyManager")?;
        let mut points = BTreeMap::new();
        for o in items(x.c, "WorkPoints", 512)? {
            let point =
                WorkPoint::read(&o, &manager).context("Inspect work point and attachment")?;
            ensure!(
                points.insert(point.id.key.clone(), point).is_none(),
                "Repeated work point key"
            );
        }
        let bodies = items(x.c, "SurfaceBodies", 128)?
            .iter()
            .map(Body::read)
            .collect::<Result<Vec<_>>>()?;
        ensure!(!bodies.is_empty(), "A measurable iFeature body is required");
        let state = Self {
            feature,
            sketch: sketch_id,
            features,
            sketches: history(x.c, "Sketches")?,
            spatial_sketches: history(x.c, "Sketches3D")?,
            planes: history(x.c, "WorkPlanes")?,
            axes: history(x.c, "WorkAxes")?,
            parameters: parameters(x.c)?,
            dependents,
            points,
            bodies,
            manager,
        };
        ensure!(
            !x.d.flag("RequiresUpdate")?,
            "Model changed during inspection"
        );
        Ok(state)
    }
    fn volume(&self) -> f64 {
        self.bodies.iter().map(|b| b.volume).sum()
    }
    pub(super) fn report(&self) -> Value {
        json!({"feature":self.feature,"sketch":self.sketch,"features":self.features,
            "sketch_dependent_keys":self.dependents,"sketches":self.sketches,
            "spatial_sketches":self.spatial_sketches,"work_planes":self.planes,"work_axes":self.axes,
            "model_parameters":self.parameters,"work_points":self.points.values().collect::<Vec<_>>(),
            "bodies":self.bodies.iter().map(Body::report).collect::<Vec<_>>(),
            "volume_mm3":rounded(self.volume())})
    }
    pub(super) fn check(&self, after: &Self, delta_mm: P3) -> Result<Value> {
        ensure!(
            delta_mm.iter().all(|v| v.is_finite()),
            "Invalid translation"
        );
        ensure!(
            self.feature == after.feature
                && self.sketch == after.sketch
                && self.dependents == after.dependents,
            "iFeature, placed sketch or dependent key changed"
        );
        ensure!(
            self.features == after.features
                && self.sketches == after.sketches
                && self.spatial_sketches == after.spatial_sketches
                && self.planes == after.planes
                && self.axes == after.axes,
            "Existing feature, sketch or datum history changed"
        );
        ensure!(
            self.parameters.len() == after.parameters.len(),
            "Model parameter count changed"
        );
        for (a, b) in self.parameters.iter().zip(&after.parameters) {
            ensure!(a.same(b), "Unexpected change to model parameter {}", a.name);
        }
        let isolated = self.features.len() == 1 && self.bodies.len() == 1;
        if isolated {
            ensure!(
                after.bodies.len() == 1,
                "Independent iFeature body count changed"
            );
            self.bodies[0].verify_translation(&after.bodies[0], delta_mm)?;
        } else {
            ensure!(
                !self.bodies.iter().any(|b| b.solid) || after.bodies.iter().any(|b| b.solid),
                "Rebind removed all solid bodies"
            );
        }
        let mut checks = vec![];
        for (k, point) in &self.points {
            let new = after
                .points
                .get(k)
                .with_context(|| format!("Missing work point {}", point.id.name))?;
            let status = point.check(new, &after.manager, &self.feature.key, isolated, delta_mm)?;
            checks.push(json!({"name":point.id.name,"key":k,"check":status,
                "before_mm":point.position_mm.map(rounded),"after_mm":new.position_mm.map(rounded)}));
        }
        let added: Vec<_> = after
            .points
            .iter()
            .filter(|(k, _)| !self.points.contains_key(*k))
            .map(|(_, v)| v)
            .collect();
        ensure!(
            added.len() <= 1 && added.iter().all(|v| v.definition_type == FIXED),
            "Unexpected added work point"
        );
        Ok(
            json!({"features_verified":self.features.len(),"model_parameters_verified":self.parameters.len(),
            "sketch_dependents_verified":self.dependents.len(),"work_points":checks,
            "added_fixed_point":added.first().map(|v| &v.id.name),
            "volume_before_mm3":rounded(self.volume()),"volume_after_mm3":rounded(after.volume()),
            "body_check":if isolated{"rigid_translation"}else{"measured_only"},
            "scope":"For multi-feature or multi-body models, compare the reported result to the isolated trial. Only single-body independent iFeatures require unchanged volume and a translated bounding box. Shared vertices are checked by rebinding their native key."}),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn compare_parameters_by_identity_expression_and_units() {
        let make = || Parameter {
            key: "driver".into(),
            name: "d0".into(),
            units: "deg".into(),
            expression: "45 deg".into(),
            value: std::f64::consts::FRAC_PI_4,
        };
        let p = make();
        assert!(p.same(&make()));
        assert!(!p.same(&Parameter {
            key: "replacement".into(),
            ..make()
        }));
        assert!(!p.same(&Parameter {
            units: "rad".into(),
            ..make()
        }));
        assert!(!p.same(&Parameter {
            expression: "90 deg / 2".into(),
            ..make()
        }));
        assert!(!p.same(&Parameter {
            value: 0.1,
            ..make()
        }));
    }
    #[test]
    fn reject_extra_lateral_shift_and_volume_loss() -> Result<()> {
        let part = |z: f64| Body {
            solid: true,
            volume: 46076.692252650275,
            bounds: [[-20., -30., -21.21320344 + z], [20., 15., 30. + z]],
        };
        let original = part(0.);
        let delta = [0., 0., 15.];
        original.verify_translation(&part(15.), delta)?;
        let mut altered = part(15.);
        altered.bounds[0][1] += 0.001;
        assert!(original.verify_translation(&altered, delta).is_err());
        assert!(
            original
                .verify_translation(
                    &Body {
                        volume: 46076.,
                        ..part(15.)
                    },
                    delta
                )
                .is_err()
        );
        assert!(!moved([-20., -15., 0.], [0., 0., 15.], delta));
        Ok(())
    }
}
