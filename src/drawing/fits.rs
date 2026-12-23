//! Native limits/fits on associative drawing dimensions. The case of the
//! tolerance class distinguishes hole from shaft, including single-sided fits.
use super::*;
use anyhow::Context;
use std::collections::BTreeSet;

const LINEAR_DIM: i32 = 117474560;
const DIAMETER_DIM: i32 = 117475328;
const STACKED: i32 = 31241;
const LINEAR: i32 = 31242;
const SHOW_TOLERANCE: i32 = 31244;

#[derive(Deserialize, JsonSchema, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum FitStyle {
    Linear,
    Stacked,
}
request!(FitChange {
    /// One-based drawing dimension index from inventor_drawing_dimensions.
    index: i32,
    /// Linear or diametric general dimension type from the same row.
    expected_type: i32,
    /// Nominal model size in mm, regardless of displayed units.
    expected_model_value: f64,
    /// Hole H7, shaft g6, or ordered pair H7/g6. Case sensitive.
    fit: String,
    /// Defaults to linear. Stacked displays the hole over the shaft.
    style: Option<FitStyle>,
    /// Optional guard against replacement of a different tolerance.
    expected_tolerance_type: Option<i32>,
    /// Optional guard against changes to the existing hole/shaft classes.
    expected_fit: Option<String>
});
request!(DimensionFits {
    document_id: String,
    sheet: String,
    /// Preview never edits. With changes omitted it reads existing fits.
    preview: bool,
    /// One to 256 distinct dimension edits per transaction.
    changes: Option<Vec<FitChange>>,
    /// Read mode only. Skip this many sheet dimensions before filtering fits.
    offset: Option<usize>
});

fn class(code: &str, hole: bool) -> bool {
    const ZONES: &[&str] = &[
        "A", "B", "C", "CD", "D", "E", "EF", "F", "FG", "G", "H", "J", "JS", "K", "M", "N", "P",
        "R", "S", "T", "U", "V", "X", "Y", "Z", "ZA", "ZB", "ZC",
    ];
    let Some(i) = code.find(|c: char| c.is_ascii_digit()) else {
        return false;
    };
    let (zone, grade) = code.split_at(i);
    zone.bytes().all(|b| {
        if hole {
            b.is_ascii_uppercase()
        } else {
            b.is_ascii_lowercase()
        }
    }) && ZONES.contains(&zone.to_ascii_uppercase().as_str())
        && matches!(grade.as_bytes(), [b'1'..=b'9'] | [b'1', b'0'..=b'8'])
}

fn split_fit(code: &str) -> Result<(&str, &str)> {
    ensure!(code.len() <= 9, "Fit code too long");
    match code.split_once('/') {
        Some((h, s)) if class(h, true) && class(s, false) => Ok((h, s)),
        None if class(code, true) => Ok((code, "")),
        None if class(code, false) => Ok(("", code)),
        _ => anyhow::bail!(
            "Use a hole, shaft or hole/shaft pair such as H7, g6, H7/g6 (grades 1-18)"
        ),
    }
}

fn join_fit(hole: &str, shaft: &str) -> Option<String> {
    match (hole, shaft) {
        ("", "") => None,
        ("", s) => Some(s.into()),
        (h, "") => Some(h.into()),
        (h, s) => Some(format!("{h}/{s}")),
    }
}

struct Plan<'a> {
    change: &'a FitChange,
    hole: &'a str,
    shaft: &'a str,
    kind: i32,
}
fn plan(changes: &[FitChange]) -> Result<Vec<Plan<'_>>> {
    ensure!((1..=256).contains(&changes.len()), "Use 1-256 fit edits");
    let mut seen = BTreeSet::new();
    let mut edits = Vec::with_capacity(changes.len());
    for c in changes {
        ensure!(
            c.index > 0 && seen.insert(c.index),
            "Duplicate or invalid dimension index"
        );
        ensure!(
            matches!(c.expected_type, LINEAR_DIM | DIAMETER_DIM)
                && c.expected_model_value.is_finite()
                && c.expected_model_value > 0.,
            "Choose a positive linear or diameter dimension"
        );
        let (hole, shaft) = split_fit(&c.fit).with_context(|| format!("Dimension {}", c.index))?;
        let kind = match c.style.unwrap_or(FitStyle::Linear) {
            FitStyle::Linear => LINEAR,
            FitStyle::Stacked => STACKED,
        };
        edits.push(Plan {
            change: c,
            hole,
            shaft,
            kind,
        });
    }
    Ok(edits)
}

pub(super) struct NativeFit {
    pub(super) kind: i32,
    pub(super) hole: String,
    pub(super) shaft: String,
}
impl NativeFit {
    pub(super) fn read(tol: &Obj) -> Result<Self> {
        let kind = tol.int("ToleranceType")?;
        // Show size and show tolerance are also native fits when inspecting
        // dimensions previously created in the editor.
        let (hole, shaft) = if (STACKED..=SHOW_TOLERANCE).contains(&kind) {
            (tol.text("HoleTolerance")?, tol.text("ShaftTolerance")?)
        } else {
            (String::new(), String::new())
        };
        Ok(Self { kind, hole, shaft })
    }
    pub(super) fn code_only(&self) -> bool {
        matches!(self.kind, STACKED | LINEAR)
    }
    pub(super) fn label(&self) -> Option<String> {
        join_fit(&self.hole, &self.shaft)
    }
    fn row(&self, dim: &Obj, i: i32) -> Result<Value> {
        Ok(json!({"index":i, "tolerance_type":self.kind,
            "fit":self.label(), "hole":self.hole, "shaft":self.shaft,
            "display":dim.obj("Text")?.text("Text")?}))
    }
    fn verify(&self, edit: &Plan<'_>, applied: bool) -> Result<()> {
        let c = edit.change;
        if applied {
            ensure!(
                self.kind == edit.kind && self.hole == edit.hole && self.shaft == edit.shaft,
                "Dimension {} native fit readback differs from {}",
                c.index,
                c.fit
            );
        } else {
            ensure!(
                c.expected_tolerance_type.is_none_or(|v| v == self.kind)
                    && c.expected_fit
                        .as_ref()
                        .is_none_or(|v| self.label().as_ref() == Some(v)),
                "Dimension {} tolerance changed, inspect the sheet again",
                c.index
            );
        }
        Ok(())
    }
}

fn check_dim(dim: &Obj, c: &FitChange) -> Result<()> {
    ensure!(
        dim.int("Type")? == c.expected_type
            && dim.flag("Attached")?
            && !dim.flag("ModelValueOverridden")?
            && !dim.flag("HideValue")?
            && (dim.number("ModelValue")? * 10. - c.expected_model_value).abs() <= 1e-6,
        "Dimension {} changed, detached, hidden or overridden. Inspect the sheet again",
        c.index
    );
    Ok(())
}

pub fn dimension_fits(a: &Obj, p: DimensionFits) -> Result<Value> {
    let (d, s) = sheet(a, &p.document_id, &p.sheet)?;
    let dims = s.obj("DrawingDimensions")?;
    let Some(changes) = &p.changes else {
        ensure!(p.preview, "Supply changes to apply fits");
        return dimensions::dimension_page(&dims, p.offset.unwrap_or_default(), true);
    };
    ensure!(p.offset.is_none(), "Use offset only when listing fits");
    let edits = plan(changes)?;
    let mut rows = Vec::new();
    for edit in &edits {
        let c = edit.change;
        let dim = dims.item(c.index)?;
        check_dim(&dim, c)?;
        let current = NativeFit::read(&dim.obj("Tolerance")?)?;
        current.verify(edit, false)?;
        if p.preview {
            let mut row = current.row(&dim, c.index)?;
            row["requested_fit"] = json!(c.fit);
            row["requested_tolerance_type"] = json!(edit.kind);
            rows.push(row);
        }
    }
    if p.preview {
        return Ok(json!({"preview":true,"changes":rows}));
    }
    transaction(a, &d, "MCP drawing dimension fits", || {
        for edit in &edits {
            let c = edit.change;
            let tol = dims.item(c.index)?.obj("Tolerance")?;
            // Linear/stacked fits otherwise retain stale Upper/Lower from a
            // preceding numerical tolerance in Inventor 2023.
            tol.call("SetToDefault", vec![])?;
            tol.call(
                "SetToFits",
                vec![edit.kind.into(), edit.hole.into(), edit.shaft.into()],
            )
            .with_context(|| format!("Inventor rejected fit {} on dimension {}", c.fit, c.index))?;
        }
        ensure!(
            bool::try_from(&d.call("Update2", vec![false.into()])?)?,
            "Cannot update drawing fits"
        );
        for edit in &edits {
            let c = edit.change;
            let dim = dims.item(c.index)?;
            check_dim(&dim, c)?;
            let actual = NativeFit::read(&dim.obj("Tolerance")?)?;
            actual.verify(edit, true)?;
            rows.push(actual.row(&dim, c.index)?);
        }
        Ok(json!({"preview":false,"changes":rows}))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn change(index: i32) -> FitChange {
        FitChange {
            index,
            expected_type: LINEAR_DIM,
            expected_model_value: 80.,
            fit: "H7/g6".into(),
            style: None,
            expected_tolerance_type: None,
            expected_fit: None,
        }
    }
    #[test]
    fn ordered_classes() -> Result<()> {
        for (s, hole, shaft) in [
            ("H7", "H7", ""),
            ("g6", "", "g6"),
            ("H7/g6", "H7", "g6"),
            ("JS7/h6", "JS7", "h6"),
            ("ZC18/js10", "ZC18", "js10"),
        ] {
            assert_eq!(split_fit(s)?, (hole, shaft));
            assert_eq!(join_fit(hole, shaft).as_deref(), Some(s));
        }
        for s in [
            "", "/", "H7/", "/g6", "g6/H7", "H7/G6", "h7/g6", "Js7", "H07", "H0", "H19", "I7",
            "H7/g6/k5", " H7", "H7\0", "Ｈ7", "A+1", "H7/g",
        ] {
            assert!(split_fit(s).is_err(), "{s:?}");
        }
        Ok(())
    }
    #[test]
    fn guard_batch_before_edit() {
        assert!(plan(&[]).is_err());
        assert!(plan(&[change(0)]).is_err());
        assert!(plan(&[change(1), change(1)]).is_err());
        assert!(plan(&(1..=257).map(change).collect::<Vec<_>>()).is_err());
        for t in [117474816, 117475072, 117484800] {
            assert!(
                plan(&[FitChange {
                    expected_type: t,
                    ..change(1)
                }])
                .is_err()
            );
        }
        for x in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(
                plan(&[FitChange {
                    expected_model_value: x,
                    ..change(1)
                }])
                .is_err()
            );
        }
    }
    #[test]
    fn guard_previous_fit_and_exact_native_readback() -> Result<()> {
        let changes = [FitChange {
            expected_type: DIAMETER_DIM,
            expected_tolerance_type: Some(LINEAR),
            expected_fit: Some("H7".into()),
            style: Some(FitStyle::Stacked),
            ..change(1)
        }];
        let edits = plan(&changes)?;
        let p = &edits[0];
        let mut actual = NativeFit {
            kind: LINEAR,
            hole: "H7".into(),
            shaft: String::new(),
        };
        actual.verify(p, false)?;
        assert!(actual.verify(p, true).is_err());
        actual.shaft = "g6".into();
        assert!(actual.verify(p, false).is_err());
        assert!(actual.verify(p, true).is_err());
        actual.kind = STACKED;
        actual.verify(p, true)?;
        actual.hole.clear();
        assert!(actual.verify(p, true).is_err());
        Ok(())
    }
}
