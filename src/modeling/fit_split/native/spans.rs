//! Inventor 3D spline handles expose a dimensionless weight. Use the measured
//! endpoint distance for the conversion and independently check the regenerated
//! handle. An attached reference dimension is a meter, never the actuator.
use super::*;
use crate::com::missing;
use serde::Serialize;

const DISTANCE_3D: i32 = 83971328;
const EPS: f64 = 1e-5;

#[derive(Serialize, PartialEq)]
struct Binding {
    key: String,
    parameter_key: String,
    name: String,
    units: String,
    reversed: bool,
    driven: bool,
    inputs: i32,
    dependents: i32,
}
#[derive(Serialize)]
struct Reading {
    #[serde(flatten)]
    binding: Binding,
    expression: String,
    value_mm: f64,
    model_mm: f64,
}

#[derive(Serialize)]
pub(super) struct Span {
    point: usize,
    length_mm: f64,
    handle_key: String,
    start_key: String,
    end_key: String,
    start_mm: P3,
    end_mm: P3,
    dimensions: Vec<Reading>,
    #[serde(skip)]
    handle: Obj,
    #[serde(skip)]
    start: Obj,
    #[serde(skip)]
    end: Obj,
}

fn distance_matches(a: f64, b: f64) -> bool {
    a.is_finite() && b.is_finite() && a > 0. && b > 0. && (a - b).abs() <= EPS.min(b * 1e-6)
}
impl Span {
    pub(super) fn measure(&self) -> HandleLength {
        HandleLength {
            point: self.point,
            length_mm: self.length_mm,
        }
    }
    fn writable(&self, add_reference: bool) -> Result<()> {
        ensure!(
            !add_reference || self.dimensions.is_empty(),
            "Handle {} already has a distance dimension",
            self.point
        );
        for d in &self.dimensions {
            ensure!(
                d.binding.driven
                    && d.binding.inputs == 0
                    && d.binding.dependents == 0
                    && distance_matches(d.value_mm, self.length_mm)
                    && distance_matches(d.model_mm, self.length_mm),
                "Only independent reference dimensions may follow a 3D handle length"
            );
        }
        Ok(())
    }
    fn same_binding(&self, other: &Self) -> Result<()> {
        ensure!(
            self.handle_key == other.handle_key
                && self.start_key == other.start_key
                && self.end_key == other.end_key
                && self.handle.same(&other.handle)?
                && self.start.same(&other.start)?
                && self.end.same(&other.end)?,
            "Changed 3D handle or endpoint identity"
        );
        Ok(())
    }
}

pub(super) fn read(
    curve: &Obj,
    points: &[Obj],
    handles: &[FitHandle],
    rules: &RuleTable,
) -> Result<Vec<Span>> {
    let mut spans = Vec::with_capacity(handles.len());
    for h in handles {
        let fit = &points[h.point - 1];
        let handle = curve.make("GetHandle", vec![fit.as_arg()])?;
        let start = handle.obj("StartSketchPoint")?;
        let end = handle.obj("EndSketchPoint")?;
        let start_mm = point(&start, true)?;
        let end_mm = point(&end, true)?;
        let length_mm = distance(start_mm, end_mm);
        ensure!(
            handle.obj("Spline")?.same(curve)?
                && handle.obj("FitPoint")?.same(fit)?
                && !start.same(&end)?
                && distance_matches(handle.number("Length")? * 10., length_mm),
            "Invalid spatial handle length or binding"
        );
        spans.push(Span {
            point: h.point,
            length_mm,
            handle_key: key(&handle)?,
            start_key: key(&start)?,
            end_key: key(&end)?,
            start_mm,
            end_mm,
            dimensions: vec![],
            handle,
            start,
            end,
        });
    }
    for (id, (raw, sig)) in rules {
        if sig["type"] != DISTANCE_3D {
            continue;
        }
        let dim = raw.interface(Dispatch::TwoPointDistanceDimConstraint3D)?;
        let a = dim.obj("PointOne")?;
        let b = dim.obj("PointTwo")?;
        for span in &mut spans {
            let reversed = a.same(&span.end)? && b.same(&span.start)?;
            if !(reversed || a.same(&span.start)? && b.same(&span.end)?) {
                continue;
            }
            let p = dim.obj("Parameter")?;
            span.dimensions.push(Reading {
                binding: Binding {
                    key: id.clone(),
                    parameter_key: key(&p)?,
                    name: p.text("Name")?,
                    units: p.text("Units")?,
                    reversed,
                    driven: dim.flag("Driven")?,
                    inputs: p.obj("DrivenBy")?.int("Count")?,
                    dependents: p.obj("Dependents")?.int("Count")?,
                },
                value_mm: p.number("Value")? * 10.,
                model_mm: p.number("ModelValue")? * 10.,
                expression: p.text("Expression")?,
            });
        }
    }
    Ok(spans)
}

fn at(snapshot: &Snapshot, point: usize) -> Result<&Span> {
    snapshot
        .spans
        .iter()
        .find(|s| s.point == point)
        .context("Missing active spatial handle")
}

pub(super) fn prepare(before: &Snapshot, changes: &HandleChange) -> Result<()> {
    for patch in &changes.changes {
        if patch.length_mm.is_some() {
            at(before, patch.point)?.writable(patch.add_reference)?;
        }
    }
    Ok(())
}

pub(super) fn add_references(
    before: &Snapshot,
    changes: &HandleChange,
) -> Result<BTreeMap<usize, Obj>> {
    let mut added = BTreeMap::new();
    for patch in changes.changes.iter().filter(|p| p.add_reference) {
        let s = at(before, patch.point)?;
        let dim = before.sketch.obj("DimensionConstraints3D")?.make(
            "AddTwoPointDistance",
            vec![s.start.as_arg(), s.end.as_arg(), missing(), true.into()],
        )?;
        ensure!(
            dim.int("Type")? == DISTANCE_3D && dim.flag("Driven")?,
            "Expected a reference-only 3D distance"
        );
        added.insert(patch.point, dim);
    }
    Ok(added)
}

// Every other signature, including unrelated reference dimensions, stays
// subject to the usual exact comparison in Snapshot::verify_rules.
fn matched_reading(old: &Value, new: &Value, mm: f64) -> Result<Value> {
    ensure!(
        old["type"] == DISTANCE_3D
            && old["driven"] == true
            && new["value"]
                .as_f64()
                .is_some_and(|v| distance_matches(v * 10., mm)),
        "Invalid reference dimension readback"
    );
    let mut expected = old.clone();
    expected["value"] = new["value"].clone();
    ensure!(expected == *new, "Reference dimension signature changed");
    Ok(expected)
}

pub(super) fn verify(
    before: &mut Snapshot,
    after: &mut Snapshot,
    changes: &HandleChange,
    added: &BTreeMap<usize, Obj>,
) -> Result<()> {
    for patch in &changes.changes {
        let Some(mm) = patch.length_mm else { continue };
        let old = at(before, patch.point)?;
        let new = at(after, patch.point)?;
        old.same_binding(new)?;
        new.writable(false)?;
        ensure!(
            distance_matches(new.length_mm, mm),
            "3D handle {} measured {} mm instead of {mm} mm",
            patch.point,
            new.length_mm
        );
        if let Some(dim) = added.get(&patch.point) {
            let [meter] = new.dimensions.as_slice() else {
                bail!("Missing new handle distance")
            };
            let id = key(dim)?;
            ensure!(
                id == meter.binding.key
                    && old.dimensions.is_empty()
                    && !before.rules.contains_key(&id),
                "New dimension does not measure the requested handle"
            );
            let (raw, _) = after
                .rules
                .remove(&id)
                .context("Missing new dimension in sketch")?;
            ensure!(raw.same(dim)?, "Added dimension was replaced");
        } else {
            ensure!(
                old.dimensions
                    .iter()
                    .map(|d| &d.binding)
                    .eq(new.dimensions.iter().map(|d| &d.binding)),
                "Handle distance bindings changed"
            );
            for meter in &new.dimensions {
                let id = &meter.binding.key;
                let old = &mut before
                    .rules
                    .get_mut(id)
                    .context("Missing original distance")?
                    .1;
                let new = &after.rules.get(id).context("Missing updated distance")?.1;
                *old = matched_reading(old, new, mm)?;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn accept_only_the_measured_reference_value() -> Result<()> {
        let a = json!({"type":DISTANCE_3D,"driven":true,"parameter":"d0","value":0.65});
        let b = json!({"value":0.8,"parameter":"d0","driven":true,"type":DISTANCE_3D});
        assert_eq!(matched_reading(&a, &b, 8.)?, b);
        for (k, v) in [
            ("value", json!(8.)),
            ("parameter", json!("d1")),
            ("driven", json!(false)),
            ("type", json!(0)),
            ("expression", json!("8 mm")),
        ] {
            let mut changed = b.clone();
            changed[k] = v;
            assert!(matched_reading(&a, &changed, 8.).is_err());
        }
        assert!(matched_reading(&b, &b, 8.1).is_err());
        assert!(!distance_matches(2e-5, 1e-5));
        assert!(!distance_matches(f64::INFINITY, 1.));
        Ok(())
    }
}
