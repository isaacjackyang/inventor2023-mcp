//! Native associative model dimensions, arrangement and tolerance edits.
use super::*;
use crate::com::V;
use anyhow::Context;
use std::collections::BTreeSet;
request!(DimensionList{document_id:String,sheet:String,offset:Option<usize>});
request!(Retrieve{document_id:String,sheet:String,views:Option<Vec<i32>>,arrange:Option<bool>,preview:bool});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum DrawingTolerance {
    Default,
    Basic,
    Reference,
    Symmetric { plus_minus: f64 },
    Deviation { lower: f64, upper: f64 },
}
request!(ToleranceEdit{index:i32,expected_type:i32,expected_model_value:f64,tolerance:DrawingTolerance,precision:Option<i32>,tolerance_precision:Option<i32>});
request!(DimensionEdits{document_id:String,sheet:String,changes:Vec<ToleranceEdit>});
fn model_value(kind: i32, v: f64) -> Option<(&'static str, f64)> {
    match kind {
        117474816 => Some(("deg", v.to_degrees())),
        117474560 | 117475072 | 117475328 | 117484800 => Some(("mm", v * 10.)),
        _ => None,
    }
}
pub fn list_dimensions(a: &Obj, p: DimensionList) -> Result<Value> {
    let (_, s) = sheet(a, &p.document_id, &p.sheet)?;
    let all = s.obj("DrawingDimensions")?;
    dimension_page(&all, p.offset.unwrap_or_default(), false)
}
pub(super) fn dimension_page(all: &Obj, offset: usize, fits_only: bool) -> Result<Value> {
    let count = all.int("Count")? as usize;
    let start = offset.min(count);
    let end = (start + 100).min(count);
    let mut items = vec![];
    for i in start + 1..=end {
        let dim = all.item(i as i32)?;
        let tolerance = dim.obj("Tolerance")?;
        let fit = fits::NativeFit::read(&tolerance)?;
        let label = fit.label();
        if fits_only && label.is_none() {
            continue;
        }
        let kind = dim.int("Type")?;
        let value = dim
            .number("ModelValue")
            .ok()
            .and_then(|n| model_value(kind, n));
        let text = dim.obj("Text")?;
        let limit = |k: &str| {
            // Stacked and linear fit classes can retain numerical deviations
            // from a previous tolerance. They have no displayed limits.
            if fit.code_only() {
                return None;
            }
            tolerance
                .number(k)
                .ok()
                .and_then(|n| model_value(kind, n))
                .map(|v| v.1)
        };
        items.push(json!({"index":i,"type":kind,"model_value":value.map(|v|v.1),"unit":value.map(|v|v.0),
      "attached":dim.flag("Attached")?,"overridden":dim.flag("ModelValueOverridden")?,
      "display":text.text("Text")?,"origin_mm":xy(&text.obj("Origin")?)?,"precision":dim.int("Precision")?,
      "tolerance_type":fit.kind,"tolerance_precision":dim.int("TolerancePrecision")?,
      "fit":label,"hole":fit.hole,"shaft":fit.shaft,
      "lower":limit("Lower"),"upper":limit("Upper")}));
    }
    if fits_only {
        return Ok(
            json!({"preview":true,"items":items,"sheet_dimensions":count,
            "next_offset":(end<count).then_some(end)}),
        );
    }
    Ok(json!({"items":items,"total":count,"next_offset":(end<count).then_some(end)}))
}
fn selected(n: i32, requested: Option<Vec<i32>>) -> Result<Vec<i32>> {
    let ids = if let Some(v) = requested {
        v
    } else {
        ensure!(n <= 100, "Select up to 100 views");
        (1..=n).collect()
    };
    let mut seen = BTreeSet::new();
    ensure!(
        !ids.is_empty()
            && ids.len() <= 100
            && ids.iter().all(|i| (1..=n).contains(i) && seen.insert(*i)),
        "Choose distinct existing views"
    );
    Ok(ids)
}
pub fn retrieve(a: &Obj, p: Retrieve) -> Result<Value> {
    let (d, s) = sheet(a, &p.document_id, &p.sheet)?;
    let list = s.obj("DrawingViews")?;
    let ids = selected(list.int("Count")?, p.views)?;
    let dimensions = s.obj("DrawingDimensions")?;
    let general = dimensions.obj("GeneralDimensions")?;
    let run = || -> Result<Value> {
        let mut rows = vec![];
        let mut retrieved = 0;
        for &i in &ids {
            let v = list.item(i)?;
            ensure!(
                v.flag("IsUpdateComplete")? && v.flag("UpToDate")?,
                "View {i} is not up to date"
            );
            let available = general.make("GetRetrievableDimensions", vec![v.as_arg()])?;
            let count = available.int("Count")?;
            let mut added = 0;
            if count > 0 && !p.preview {
                ensure!(
                    retrieved + count <= 1000,
                    "Select fewer views for one transaction"
                );
                let result = general.make("Retrieve", vec![v.as_arg(), available.as_arg()])?;
                added = result.int("Count")?;
                retrieved += added;
                let collection = a
                    .obj("TransientObjects")?
                    .make("CreateObjectCollection", vec![])?;
                for j in 1..=added {
                    let dim = result.item(j)?;
                    ensure!(
                        dim.flag("Attached")?,
                        "Retrieved an unattached dimension in view {i}"
                    );
                    collection.call("Add", vec![dim.as_arg()])?;
                }
                if added > 0 && p.arrange.unwrap_or(true) {
                    dimensions.call("Arrange", vec![collection.as_arg()])?;
                }
            }
            rows.push(
                json!({"view_index":i,"name":v.text("Name")?,"available":count,"added":added}),
            );
        }
        Ok(
            json!({"preview":p.preview,"views":rows,"retrieved":retrieved,"sheet_dimensions":dimensions.int("Count")?,
   "scope":"Retrieves Inventor-exposed model and sketch dimensions. Availability may change when another view consumes a dimension."}),
        )
    };
    if p.preview {
        run()
    } else {
        transaction(a, &d, "MCP retrieve model dimensions", run)
    }
}
fn tolerance_arguments(kind: i32, t: &DrawingTolerance) -> Result<(&'static str, Vec<f64>)> {
    let (unit, _) = model_value(kind, 0.).context("Unsupported drawing dimension type")?;
    let convert = |x: f64| {
        if unit == "deg" {
            x.to_radians()
        } else {
            x / 10.
        }
    };
    let max = if unit == "deg" { 360. } else { 1e5 };
    Ok(match t {
        DrawingTolerance::Default => ("SetToDefault", vec![]),
        DrawingTolerance::Basic => ("SetToBasic", vec![]),
        DrawingTolerance::Reference => ("SetToReference", vec![]),
        DrawingTolerance::Symmetric { plus_minus: p } => {
            ensure!(*p > 0. && *p <= max, "Invalid symmetric tolerance");
            ("SetToSymmetric", vec![convert(*p)])
        }
        DrawingTolerance::Deviation { upper, lower } => {
            ensure!(
                lower < upper && lower.abs() <= max && upper.abs() <= max,
                "Invalid deviation band"
            );
            ("SetToDeviation", vec![convert(*upper), convert(*lower)])
        }
    })
}
pub fn edit_dimensions(a: &Obj, p: DimensionEdits) -> Result<Value> {
    let (d, s) = sheet(a, &p.document_id, &p.sheet)?;
    let all = s.obj("DrawingDimensions")?;
    ensure!(
        (1..=256).contains(&p.changes.len()),
        "Use 1-256 dimension edits"
    );
    let mut seen = BTreeSet::new();
    let mut prepared = vec![];
    for change in p.changes {
        ensure!(
            change.index > 0 && seen.insert(change.index),
            "Duplicate or invalid index"
        );
        ensure!(
            [change.precision, change.tolerance_precision]
                .into_iter()
                .flatten()
                .all(|n| (0..=8).contains(&n)),
            "Use 0-8 decimal places"
        );
        let dimension = all.item(change.index)?;
        ensure!(
            dimension.flag("Attached")? && !dimension.flag("ModelValueOverridden")?,
            "Dimension is detached or its value is overridden"
        );
        let kind = dimension.int("Type")?;
        let (_, value) = model_value(kind, dimension.number("ModelValue")?)
            .context("Unsupported dimension type")?;
        ensure!(
            kind == change.expected_type && (change.expected_model_value - value).abs() <= 1e-6,
            "Dimension {} changed; inspect the sheet again",
            change.index
        );
        let args = tolerance_arguments(kind, &change.tolerance)?;
        prepared.push((dimension, change, args));
    }
    transaction(a, &d, "MCP dimension tolerances", || {
        let mut out = vec![];
        for (dimension, change, (method, values)) in prepared {
            let tol = dimension.obj("Tolerance")?;
            tol.call(method, values.into_iter().map(V::from).collect())?;
            if let Some(v) = change.precision {
                dimension.set("Precision", v)?;
            }
            if let Some(v) = change.tolerance_precision {
                dimension.set("TolerancePrecision", v)?;
            }
            ensure!(
                dimension.flag("Attached")? && !dimension.flag("ModelValueOverridden")?,
                "Dimension lost association"
            );
            out.push(json!({"index":change.index,"tolerance_type":tol.int("ToleranceType")?,"precision":dimension.int("Precision")?,"tolerance_precision":dimension.int("TolerancePrecision")?}));
        }
        Ok(json!({"changes":out}))
    })
}
#[test]
fn unit_conversion() -> Result<()> {
    let (_, band) = tolerance_arguments(
        117474560,
        &DrawingTolerance::Deviation {
            lower: -0.05,
            upper: 0.15,
        },
    )?;
    assert!((band[0] - 0.015).abs() < 1e-12 && (band[1] + 0.005).abs() < 1e-12);
    let (_, tol) = tolerance_arguments(117474816, &DrawingTolerance::Symmetric { plus_minus: 1. })?;
    assert!((tol[0] - 1f64.to_radians()).abs() < 1e-12);
    assert!(selected(3, Some(vec![2, 2])).is_err());
    assert!(selected(0, None).is_err());
    assert!(
        tolerance_arguments(
            117475328,
            &DrawingTolerance::Deviation {
                upper: 0.,
                lower: 0.1
            }
        )
        .is_err()
    );
    Ok(())
}
