use super::*;
mod sync;
use check::{expression, label};
use std::collections::{BTreeMap, BTreeSet};
pub use sync::*;

request!(Formula {
    name: String,
    expression: String
});
request!(Graph{parameters:Vec<Formula>});
fn dependencies(rows: &[Formula]) -> Result<BTreeMap<String, BTreeSet<String>>> {
    ensure!(
        (1..=4096).contains(&rows.len()),
        "Supply 1-4096 named parameters"
    );
    let mut names = BTreeMap::new();
    for r in rows {
        label(&r.name)?;
        ensure!(
            names
                .insert(r.name.to_lowercase(), r.name.clone())
                .is_none(),
            "Repeated name {}",
            r.name
        );
    }
    let mut graph = BTreeMap::new();
    for r in rows {
        let mut inputs = BTreeSet::new();
        for token in r
            .expression
            .split(|c: char| !(c.is_alphanumeric() || c == '_'))
        {
            if let Some(n) = names.get(&token.to_lowercase()) {
                inputs.insert(n.clone());
            }
        }
        graph.insert(r.name.clone(), inputs);
    }
    Ok(graph)
}
fn order(graph: &BTreeMap<String, BTreeSet<String>>) -> (Vec<String>, Vec<String>) {
    let mut pending = graph.clone();
    let mut ready: BTreeSet<String> = pending
        .iter()
        .filter(|(_, v)| v.is_empty())
        .map(|(n, _)| n.clone())
        .collect();
    let mut reverse: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
    for (n, refs) in graph {
        for dep in refs {
            reverse.entry(dep).or_default().push(n);
        }
    }
    let mut done = vec![];
    while let Some(n) = ready.pop_first() {
        pending.remove(&n);
        for &child in reverse.get(n.as_str()).into_iter().flatten() {
            if let Some(v) = pending.get_mut(child) {
                v.remove(&n);
                if v.is_empty() {
                    ready.insert(child.to_owned());
                }
            }
        }
        done.push(n);
    }
    let Some(mut at) = pending.keys().next() else {
        return (done, vec![]);
    };
    let mut cycle: Vec<String> = vec![];
    loop {
        if let Some(i) = cycle.iter().position(|n| n == at) {
            cycle.drain(..i);
            cycle.push(at.clone());
            break;
        }
        cycle.push(at.clone());
        at = pending[at].first().expect("Unresolved input");
    }
    (done, cycle)
}
pub fn analyze(p: Graph) -> Result<Value> {
    let g = dependencies(&p.parameters)?;
    let (ready, cycle) = order(&g);
    Ok(
        json!({"dependencies":g,"order":ready,"acyclic":cycle.is_empty(),"cycle":cycle,"scope":"Recognizes supplied parameter names in numeric expressions. Inventor validates units and functions."}),
    )
}
request!(#[derive(serde::Serialize)] Assignment{name:String,expected:String,expression:String,min_mm:Option<f64>,max_mm:Option<f64>});
request!(BatchParameters{document_id:String,changes:Vec<Assignment>});
pub(super) fn parameters(d: &Obj) -> Result<Obj> {
    d.obj("ComponentDefinition")?.obj("Parameters")
}
pub(super) fn editable(p: &Obj) -> Result<()> {
    ensure!(
        matches!(p.int("ParameterType")?, 11521 | 11524),
        "Only model or user parameters can be edited"
    );
    Ok(())
}
pub(super) fn set_batch(d: &Obj, changes: &[Assignment]) -> Result<Value> {
    ensure!(
        (1..=256).contains(&changes.len()),
        "Choose 1-256 parameters"
    );
    let params = parameters(d)?;
    let n = params.int("Count")?;
    ensure!(n <= 4096, "Model too large for expression scan");
    let mut map = BTreeMap::new();
    for ch in changes {
        label(&ch.name)?;
        expression(&ch.expression)?;
        ensure!(
            map.insert(ch.name.clone(), ch).is_none(),
            "Duplicate change {}",
            ch.name
        );
        let p = params.item(ch.name.as_str())?;
        editable(&p)?;
        ensure!(
            p.text("Name")? == ch.name && p.text("Expression")? == ch.expected,
            "Parameter {} changed or name differs",
            ch.name
        );
        if let (Some(lo), Some(hi)) = (ch.min_mm, ch.max_mm) {
            ensure!(lo <= hi, "Min exceeds max");
        }
    }
    let mut rows = vec![];
    for i in 1..=n {
        let p = params.item(i)?;
        let name = p.text("Name")?;
        let value = if let Some(ch) = map.get(&name) {
            ch.expression.clone()
        } else {
            p.text("Expression")?
        };
        rows.push(Formula {
            name,
            expression: value,
        });
    }
    let (names, cycle) = order(&dependencies(&rows)?);
    ensure!(
        cycle.is_empty(),
        "Potential formula cycle: {}",
        cycle.join(" -> ")
    );
    for name in &names {
        if let Some(ch) = map.get(name) {
            params
                .item(name.as_str())?
                .set("Expression", ch.expression.as_str())?;
        }
    }
    ensure!(
        bool::try_from(&d.call("Update2", vec![false.into()])?)?,
        "Rebuild failed"
    );
    let mut result = vec![];
    for ch in changes {
        let p = params.item(ch.name.as_str())?;
        if ch.min_mm.is_some() || ch.max_mm.is_some() {
            d.obj("UnitsOfMeasure")?
                .call(
                    "ConvertUnits",
                    vec![1.0.into(), p.get("Units")?, "mm".into()],
                )
                .context("Limits require lengths")?;
            let mm = p.number("ModelValue")? * 10.;
            ensure!(
                ch.min_mm.is_none_or(|v| mm >= v) && ch.max_mm.is_none_or(|v| mm <= v),
                "{} is outside the requested range at {mm} mm",
                ch.name
            );
        }
        result.push(
            json!({"name":ch.name,"expression":p.text("Expression")?,"previous":ch.expected}),
        );
    }
    Ok(json!({"updated":result}))
}
pub fn batch_parameters(a: &Obj, p: BatchParameters) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    transaction(a, &d, "MCP design changes", || set_batch(&d, &p.changes))
}

choices!(ValueBasis {
    Nominal,
    Lower,
    Upper,
    Median
});
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Tolerance {
    Default,
    Symmetric { plus_minus_mm: f64 },
    Deviation { lower_mm: f64, upper_mm: f64 },
    Fit { hole: String, shaft: String },
}
request!(ParameterOptions{
    document_id:String,name:String,expected:String,tolerance:Option<Tolerance>,basis:Option<ValueBasis>,
    /// Optional list of valid expressions. Empty clears it.
    choices:Option<Vec<String>>,allow_custom:Option<bool>
});
pub fn options(a: &Obj, p: ParameterOptions) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    let par = parameters(&d)?.item(p.name.as_str())?;
    editable(&par)?;
    ensure!(
        par.text("Expression")? == p.expected,
        "Stale parameter expression"
    );
    ensure!(
        p.tolerance.is_some()
            || p.basis.is_some()
            || p.choices.is_some()
            || p.allow_custom.is_some(),
        "No edit requested"
    );
    transaction(a, &d, "MCP parameter options", || {
        if let Some(t) = p.tolerance {
            d.obj("UnitsOfMeasure")?
                .call(
                    "ConvertUnits",
                    vec![1.0.into(), par.get("Units")?, "mm".into()],
                )
                .context("Use length parameters")?;
            let tol = par.obj("Tolerance")?;
            match t {
                Tolerance::Default => {
                    tol.call("SetToDefault", vec![])?;
                }
                Tolerance::Symmetric { plus_minus_mm: v } => {
                    ensure!(v > 0. && v <= 1e5, "Check tolerance");
                    tol.call("SetToSymmetric", vec![(v / 10.).into()])?;
                }
                Tolerance::Deviation {
                    lower_mm: l,
                    upper_mm: h,
                } => {
                    ensure!(
                        l < h && l.abs() <= 1e5 && h.abs() <= 1e5,
                        "Invalid tolerance band"
                    );
                    tol.call("SetToDeviation", vec![(h / 10.).into(), (l / 10.).into()])?;
                }
                Tolerance::Fit { hole, shaft } => {
                    label(&hole)?;
                    label(&shaft)?;
                    tol.call(
                        "SetToFits",
                        vec![31242.into(), hole.as_str().into(), shaft.as_str().into()],
                    )?;
                }
            }
        }
        if let Some(b) = p.basis {
            par.set(
                "ModelValueType",
                match b {
                    ValueBasis::Nominal => 31489,
                    ValueBasis::Lower => 31490,
                    ValueBasis::Upper => 31491,
                    ValueBasis::Median => 31492,
                },
            )?;
        }
        if let Some(values) = p.choices {
            ensure!(values.len() <= 256, "Use up to 256 values");
            let l = par.obj("ExpressionList")?;
            if values.is_empty() {
                l.call("ClearAll", vec![])?;
            } else {
                for v in &values {
                    expression(v)?;
                }
                l.set_choices(&values)?;
                ensure!(
                    l.int("Count")? == values.len() as i32,
                    "Expression count mismatch"
                );
            }
        }
        if let Some(v) = p.allow_custom {
            par.obj("ExpressionList")?.set("AllowCustomValues", v)?;
        }
        Ok(
            json!({"name":p.name,"expression":par.text("Expression")?,"basis":par.int("ModelValueType").ok(),"choices":par.obj("ExpressionList").and_then(|l|l.int("Count")).ok(),"tolerance":par.text("ToleranceInfo").ok()}),
        )
    })
}
request!(DesignExport{document_id:String,name:String,names:Option<Vec<String>>});
request!(DesignRead {
    path: String,
    variant: String
});
request!(DesignApply {
    document_id: String,
    path: String,
    variant: String,
    expected_sha256: String
});
request!(ExcelLink {
    document_id: String,
    path: String,
    start_cell: String,
    linked: bool
});
#[derive(Debug, Clone)]
struct Row {
    name: String,
    expr: String,
    units: String,
    proposed: String,
}
fn xlsx(path: &std::path::Path, rows: &[Row]) -> Result<()> {
    std::fs::write(path, sync::Table::from_rows(rows).write()?)?;
    Ok(())
}
fn read_rows(path: &str, variant: &str) -> Result<(String, Vec<Row>)> {
    let data = sync::bytes(std::fs::File::open(local(path, &["xlsx"])?)?)?;
    Ok((
        references::hash(&data),
        sync::Table::parse(&data, variant, false)?.rows(),
    ))
}
pub fn excel_export(a: &Obj, p: DesignExport) -> Result<Value> {
    use crate::model::{Export, Format};
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    Export {
        document_id: p.document_id,
        name: p.name.clone(),
        format: Format::Ipt,
    }
    .filename()?;
    let params = parameters(&d)?;
    let mut rows = vec![];
    let mut selected = HashSet::new();
    if let Some(names) = &p.names {
        ensure!((1..=256).contains(&names.len()), "Choose 1-256 names");
        for n in names {
            label(n)?;
            ensure!(selected.insert(n.clone()), "Duplicate name");
        }
    }
    for i in 1..=params.int("Count")? {
        let par = params.item(i)?;
        let name = par.text("Name")?;
        if p.names.is_some() {
            if !selected.remove(&name) {
                continue;
            }
            editable(&par)?;
        } else if editable(&par).is_err() {
            continue;
        }
        let expr = par.text("Expression")?;
        if expression(&expr).is_err() && p.names.is_none() {
            continue;
        }
        expression(&expr)?;
        rows.push(Row {
            name,
            expr: expr.clone(),
            units: par.text("Units")?,
            proposed: expr,
        });
    }
    ensure!(
        selected.is_empty() && (1..=256).contains(&rows.len()),
        "Missing names or too many parameters. Select up to 256 numeric parameters."
    );
    let file = tempfile::Builder::new()
        .prefix("design-")
        .tempdir_in(output_dir()?)?
        .keep()
        .join(format!("{}.xlsx", p.name));
    xlsx(&file, &rows)?;
    Ok(json!({"path":file,"count":rows.len(),"variant":"Variant A",
        "baseline_sha256":sync::baseline(&id(&d)?,&rows)}))
}
pub fn design_preview(p: DesignRead) -> Result<Value> {
    let (hash, rows) = read_rows(&p.path, &p.variant)?;
    let graph = analyze(Graph {
        parameters: rows
            .iter()
            .map(|r| Formula {
                name: r.name.clone(),
                expression: r.proposed.clone(),
            })
            .collect(),
    })?;
    let changes = rows
        .iter()
        .filter(|r| r.expr != r.proposed)
        .map(|r| json!({"name":r.name,"expected":r.expr,"expression":r.proposed,"units":r.units}))
        .collect::<Vec<_>>();
    Ok(json!({"sha256":hash,"count":rows.len(),"changes":changes,"analysis":graph}))
}
pub fn design_apply(a: &Obj, p: DesignApply) -> Result<Value> {
    let (hash, rows) = read_rows(&p.path, &p.variant)?;
    ensure!(
        hash == p.expected_sha256,
        "Workbook changed. Preview it again."
    );
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    let params = parameters(&d)?;
    let mut changes = vec![];
    for r in rows {
        let par = params.item(r.name.as_str())?;
        ensure!(
            par.text("Units")? == r.units && par.text("Expression")? == r.expr,
            "Parameter {} differs from design baseline",
            r.name
        );
        if r.expr != r.proposed {
            changes.push(Assignment {
                name: r.name,
                expected: r.expr,
                expression: r.proposed,
                min_mm: None,
                max_mm: None,
            });
        }
    }
    if changes.is_empty() {
        return Ok(json!({"unchanged":true}));
    }
    transaction(a, &d, "MCP apply design table", || set_batch(&d, &changes))
}
pub fn link_excel(a: &Obj, p: ExcelLink) -> Result<Value> {
    let d = target(a, &p.document_id, &[PART, ASSEMBLY])?;
    let path = local(&p.path, &["xls", "xlsx"])?;
    let cell = p.start_cell.to_ascii_uppercase();
    let i = cell.bytes().take_while(u8::is_ascii_uppercase).count();
    ensure!(
        (1..=3).contains(&i)
            && cell[i..]
                .parse::<u32>()
                .is_ok_and(|v| (1..=1048576).contains(&v)),
        "Start cell must be A1 notation"
    );
    transaction(a, &d, "MCP Excel parameter table", || {
        let t = parameters(&d)?.obj("ParameterTables")?.make(
            "AddExcelTable",
            vec![path.as_str().into(), cell.as_str().into(), p.linked.into()],
        )?;
        Ok(json!({"linked":t.flag("Linked")?,"source":path}))
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn xlsx_roundtrip() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let path = dir.path().join("dims.xlsx");
        let row = Row {
            name: "長度".into(),
            expr: "10 mm".into(),
            units: "mm".into(),
            proposed: "20 mm".into(),
        };
        xlsx(&path, &[row])?;
        let p = path.to_str().unwrap();
        let r = design_preview(DesignRead {
            path: p.into(),
            variant: "Variant A".into(),
        })?;
        assert_eq!(r["changes"][0]["expected"], "10 mm");
        assert_eq!(r["changes"][0]["name"], "長度");
        assert_eq!(r["changes"][0]["expression"], "20 mm");
        assert!(read_rows(p, "unknown").is_err());
        Ok(())
    }
}
