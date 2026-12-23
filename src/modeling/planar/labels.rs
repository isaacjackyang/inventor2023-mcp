//! Reflow isolated single-text sketches on fixed work planes. In Inventor 2023
//! the plane carries the arbitrary tangent angle rather than TextBox.Rotation.
use super::*;
use crate::modeling::sketch_guard::key;
use select::{distance, sub, unit};
use std::collections::HashSet;

choices!(TextRoute {
    Line,
    Arc,
    EllipticalArc,
    FixedSpline
});
request!(PathTextReflow{
    document_id:String,geometry_version:String,
    /// Planar guide sketch, curve type and one-based index in its collection.
    sketch:String, curve:TextRoute,index:i32,
    /// Model-space point (mm) selecting which end to start from.
    from_mm:P3,
    /// One text box per isolated sketch, anchored at its fixed work plane origin.
    labels:Vec<String>,
    /// Increasing length fractions in [0,1]. Omit for equal-interval midpoints.
    fractions:Option<Vec<f64>>,
    /// Supply the identity from a successful preview to commit.
    expected_identity:Option<String>,
    #[serde(default)]
    commit:bool
});

struct Glyph {
    plane: Obj,
    sketch: Obj,
    text: Obj,
    position: P3,
    tangent: P3,
    up: P3,
}
impl Glyph {
    fn pose(&self, x: &Ctx<'_>) -> Result<(P3, P3)> {
        let p = xyz(&self.sketch.make(
            "SketchToModelSpace",
            vec![self.text.obj("Origin")?.as_arg()],
        )?)?;
        let q = world(x, &self.sketch, [10., 0.])?;
        ensure!(
            distance(p, world(x, &self.sketch, [0., 0.])?) < 1e-6
                && self.text.number("Rotation")?.abs() < 1e-8,
            "Use an unrotated text box at sketch origin"
        );
        Ok((p, unit(sub(q, p))?))
    }
    fn identity(&self) -> Result<Value> {
        Ok(
            json!({"sketch":self.sketch.text("Name")?,"text":self.text.text("Text")?,
             "plane_key":key(&self.plane)?,"sketch_key":key(&self.sketch)?,"text_key":key(&self.text)?}),
        )
    }
}
fn world(x: &Ctx<'_>, s: &Obj, p: P2) -> Result<P3> {
    xyz(&s.make("SketchToModelSpace", vec![x.p2(p)?.as_arg()])?)
}
impl PathTextReflow {
    fn stations(&self) -> Result<Vec<f64>> {
        check::label(&self.sketch)?;
        check::index(self.index)?;
        check::coord(self.from_mm)?;
        let n = self.labels.len();
        ensure!((1..=32).contains(&n), "Use 1-32 labels");
        let mut names = HashSet::new();
        for name in &self.labels {
            check::label(name)?;
            ensure!(
                name != &self.sketch && names.insert(name.to_lowercase()),
                "Repeated sketch"
            );
        }
        let fractions = self
            .fractions
            .clone()
            .unwrap_or_else(|| (0..n).map(|i| (i as f64 + 0.5) / n as f64).collect());
        ensure!(
            fractions.len() == n
                && fractions.iter().all(|t| (0.0..=1.0).contains(t))
                && fractions.windows(2).all(|pair| pair[1] > pair[0]),
            "Expected one increasing guide fraction per label"
        );
        Ok(fractions)
    }
    fn plan(&self, x: &Ctx<'_>) -> Result<(Vec<Glyph>, Value)> {
        let fractions = self.stations()?;
        let s = x.sketch(&self.sketch)?;
        ensure!(s.int("HealthStatus")? == 11778, "Unhealthy guide sketch");
        let group = match self.curve {
            TextRoute::Line => "SketchLines",
            TextRoute::Arc => "SketchArcs",
            TextRoute::EllipticalArc => "SketchEllipticalArcs",
            TextRoute::FixedSpline => "SketchFixedSplines",
        };
        let curve = s.obj(group)?.item(self.index)?;
        let eval = curve.obj("Geometry3d")?.obj("Evaluator")?;
        let [a, b] = eval.out_numbers::<2>("GetParamExtents")?;
        let length = eval.length_mm(a, b)?;
        let first = eval.curve_value(a, false)?;
        let last = eval.curve_value(b, false)?;
        ensure!(
            length > 1e-5 && distance(first, last) > 2e-5,
            "Choose an open guide"
        );
        let reverse = distance(last, self.from_mm) <= 1e-5;
        ensure!(
            reverse || distance(first, self.from_mm) <= 1e-5,
            "from_mm must select a guide endpoint"
        );
        let origin = world(x, &s, [0., 0.])?;
        let normal = unit(cage::cross(
            sub(world(x, &s, [1., 0.])?, origin),
            sub(world(x, &s, [0., 1.])?, origin),
        ))?;
        let mut glyphs = vec![];
        let mut rows = vec![];
        for (name, fraction) in self.labels.iter().zip(fractions) {
            let sketch = x.sketch(name)?;
            let plane = sketch.obj("PlanarEntity")?;
            ensure!(
                plane.int("DefinitionType")? == 12041
                    && sketch.obj("Dependents")?.int("Count")? == 0
                    && sketch.obj("TextBoxes")?.int("Count")? == 1
                    && sketch.int("HealthStatus")? == 11778,
                "Use a healthy single-label sketch on a dedicated fixed plane"
            );
            let text = sketch.obj("TextBoxes")?.item(1)?;
            // Inventor may report the TextBox itself as another dependent
            // of the plane. Compare both objects by identity, not count.
            let mut seen_sketch = false;
            let mut seen_text = false;
            for dependent in sketch_guard::group(&plane, "Dependents")? {
                if dependent.same(&sketch)? && !seen_sketch {
                    seen_sketch = true;
                } else if dependent.same(&text)? && !seen_text {
                    seen_text = true;
                } else {
                    bail!("Label plane has an unrelated or repeated dependent");
                }
            }
            ensure!(seen_sketch, "Label sketch missing from plane dependents");
            let target = length * if reverse { 1. - fraction } else { fraction };
            let t = if target == 0. {
                a
            } else if target == length {
                b
            } else {
                eval.parameter_at_mm(a, target)?
            };
            ensure!(
                (eval.length_mm(a, t)? - target).abs() < 1e-4,
                "Path station length did not converge"
            );
            let position = eval.curve_value(t, false)?;
            let mut tangent = unit(eval.curve_value(t, true)?)?;
            if reverse {
                tangent = tangent.map(|v| -v)
            }
            let up = unit(cage::cross(normal, tangent))?;
            let glyph = Glyph {
                plane,
                sketch,
                text,
                position,
                tangent,
                up,
            };
            let (old, old_direction) = glyph.pose(x)?;
            rows.push(
                json!({"identity":glyph.identity()?,"fraction":fraction,"before_mm":old,
                "before_direction":old_direction,"at_mm":position,"direction":tangent}),
            );
            glyphs.push(glyph);
        }
        Ok((
            glyphs,
            json!({"geometry_version":x.c.text("ModelGeometryVersion")?,"guide_key":key(&curve)?,
           "length_mm":length,"from_mm":self.from_mm,"labels":rows}),
        ))
    }
    fn apply(&self, x: &Ctx<'_>) -> Result<Value> {
        let (glyphs, review) = self.plan(x)?;
        for glyph in &glyphs {
            glyph.plane.call(
                "SetFixed",
                vec![
                    x.p3(glyph.position)?.as_arg(),
                    x.unit(glyph.tangent)?.as_arg(),
                    x.unit(glyph.up)?.as_arg(),
                ],
            )?;
        }
        ensure!(
            bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
            "Text update failed"
        );
        let (after, verified) = self.plan(x)?;
        ensure!(
            review["guide_key"] == verified["guide_key"],
            "Guide was replaced"
        );
        for (i, (before, now)) in glyphs.iter().zip(&after).enumerate() {
            let (p, t) = now.pose(x)?;
            ensure!(
                review["labels"][i]["identity"] == verified["labels"][i]["identity"]
                    && distance(p, before.position) < 1e-5
                    && distance(t, before.tangent) < 1e-6
                    && distance(p, now.position) < 1e-5
                    && distance(t, now.tangent) < 1e-6,
                "Text identity or station changed at label {}",
                i + 1
            );
        }
        Ok(verified)
    }
}
pub fn reflow_path_text(a: &Obj, p: PathTextReflow) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let (_, before) = p.plan(&x)?;
    ensure!(
        before["geometry_version"] == p.geometry_version,
        "Stale guide"
    );
    let digest = references::hash(&serde_json::to_vec(&before)?);
    ensure!(
        (!p.commit && p.expected_identity.is_none())
            || p.expected_identity.as_ref() == Some(&digest),
        "Preview again and provide expected_identity"
    );
    let mut result = crate::modeling::ipt_trial::edit(&x, "MCP reflow path text", p.commit, |q| {
        if q.d.same(&d)? {
            ensure!(p.plan(q)?.1 == before, "Source changed during trial")
        }
        p.apply(q)
    })?;
    if !p.commit {
        ensure!(p.plan(&x)?.1 == before, "Source changed during preview")
    }
    result["identity"] = json!(digest);
    result["reviewed"] = before;
    Ok(result)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn length_order_and_distinct_labels() -> Result<()> {
        let mut p: PathTextReflow = serde_json::from_value(
            json!({"document_id":"d","geometry_version":"v","sketch":"guide","curve":"elliptical_arc","index":1,"from_mm":[0,0,0],"labels":["A","B"]}),
        )?;
        assert_eq!(p.stations()?, vec![0.25, 0.75]);
        p.fractions = Some(vec![0.5, 0.5]);
        assert!(p.stations().is_err());
        p.fractions = None;
        p.labels[1] = "a".to_owned();
        assert!(p.stations().is_err());
        Ok(())
    }
}
