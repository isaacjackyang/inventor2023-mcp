//! Sample along a native trimmed edge by arc length. Classify each interval
//! by overlap with a pool of other free edges. The nearest-distance function
//! is 1-Lipschitz in source arc length. Refuse to promote samples to proof.
use super::*;
use std::time::{Duration, Instant};

request!(SeamCoverage {
    source: Source,
    first: BridgeEdge,
    /// Unordered candidate boundary edges, indexed from 1 in this list.
    candidates: Vec<BridgeEdge>,
    tolerance_mm:f64,
    /// Number of equal arc-length bins on the first edge, 8 to 256.
    intervals:Option<usize>,
    /// Optionally resolve a branch by providing candidate indices in traversal order.
    route:Option<Vec<i32>>
});

#[derive(Debug, PartialEq)]
struct Run {
    from: usize,
    to: usize,
    candidates: Vec<i32>,
    bounded: bool,
    nearest: f64,
}
fn combine(rows: &[Vec<f64>], tol: f64, span: f64, route: Option<&[i32]>) -> Vec<Run> {
    let mut runs: Vec<Run> = vec![];
    for (i, row) in rows.iter().enumerate() {
        let mut selected = Vec::new();
        let mut nearest = f64::INFINITY;
        let mut bounded = true;
        for (j, &gap) in row.iter().enumerate() {
            let id = j as i32 + 1;
            if route.is_some_and(|v| !v.contains(&id)) {
                continue;
            }
            nearest = nearest.min(gap);
            if gap <= tol {
                selected.push(id);
            }
            bounded &= (gap - tol).abs() > span * 0.5;
        }
        if let Some(prev) = runs.last_mut()
            && prev.candidates == selected
        {
            prev.to = i + 1;
            prev.bounded &= bounded;
            prev.nearest = prev.nearest.max(nearest);
        } else {
            runs.push(Run {
                from: i,
                to: i + 1,
                candidates: selected,
                bounded,
                nearest,
            });
        }
    }
    runs
}
fn sequence(rows: &[Run], route: Option<&[i32]>) -> Option<Vec<i32>> {
    let mut used = HashSet::new();
    let mut order = vec![];
    for row in rows {
        if row.candidates.len() != 1 || !used.insert(row.candidates[0]) {
            return None;
        }
        order.push(row.candidates[0]);
    }
    if route.is_some_and(|v| v != order) {
        return None;
    }
    Some(order)
}
fn report(rows: &[Run], span: f64) -> Vec<Value> {
    rows.iter().map(|r|json!({"interval_mm":[span*r.from as f64,span*r.to as f64],
        "state":match r.candidates.len(){0=>"free",1=>"covered",_=>"ambiguous"},
        "candidates":r.candidates,"classification_bounded":r.bounded,"max_sample_nearest_mm":r.nearest})).collect()
}
fn address(e: &BridgeEdge) -> Value {
    json!({"target":{"work_surface":e.target.work_surface,"body":e.target.body},"edge":e.edge})
}
fn load(c: &Obj, input: &BridgeEdge) -> Result<Obj> {
    let edge = input.target.get(c)?.obj("Edges")?.item(input.edge)?;
    ensure!(
        edge.obj("Faces")?.int("Count")? == 1,
        "Only free sheet edges are eligible"
    );
    Ok(edge)
}
pub fn seam_coverage(p: SeamCoverage) -> Result<Value> {
    let count = p.intervals.unwrap_or(64);
    ensure!(
        (8..=256).contains(&count)
            && (1..=32).contains(&p.candidates.len())
            && count * p.candidates.len() <= 4096,
        "Use 8..256 intervals, 1..32 candidates and up to 4096 projections"
    );
    ensure!(
        (1e-6..=10.).contains(&p.tolerance_mm),
        "Use 0.000001..10 mm tolerance"
    );
    if let Some(route) = &p.route {
        indices(route)?;
        ensure!(
            route.iter().all(|&i| i as usize <= p.candidates.len()),
            "Route index outside candidate list"
        );
    }
    let mut used = HashSet::new();
    for edge in std::iter::once(&p.first).chain(&p.candidates) {
        edge.target.validate()?;
        index(edge.edge)?;
        ensure!(
            used.insert((edge.target.work_surface, edge.target.body, edge.edge)),
            "Repeated boundary edge"
        );
    }
    p.source.read(|a,_,c|{
        let deadline=Instant::now()+Duration::from_secs(60);
        let edge=load(c,&p.first)?;
        let eval=edge.obj("Evaluator")?;
        let [lo,hi]=eval.out_numbers::<2>("GetParamExtents")?;
        let length=eval.length_mm(lo,hi)?;
        ensure!(length>1e-6,"Degenerate source edge");
        let span=length/count as f64;
        let items=p.candidates.iter().map(|e|load(c,e)).collect::<Result<Vec<_>>>()?;
        let mut keys=HashSet::new();
        for e in std::iter::once(&edge).chain(&items){
            ensure!(keys.insert(e.int("TransientKey")?),"Repeated native edge");
        }
        let mut samples=vec![];
        for i in 0..count{
            ensure!(Instant::now()<deadline,"Time limit. Select fewer edges or bins");
            let t=eval.parameter_at_mm(lo,span*(i as f64+0.5))?;
            ensure!(t>=lo && t<=hi,"Arc-length inversion outside the trim");
            let point=eval.curve_value(t,false)?;
            let origin=quality::model_point(a,point)?;
            let mut row=vec![];
            for f in &items{
                let q=xyz(&f.make("GetClosestPointTo",vec![origin.as_arg()])?)?;
                let d=distance(point,q);
                ensure!(d.is_finite(),"Non-finite distance");
                row.push(d);
            }
            samples.push(row);
        }
        let route=p.route.as_deref();
        let all=combine(&samples,p.tolerance_mm,span,None);
        let active=combine(&samples,p.tolerance_mm,span,route);
        let order=sequence(&active,route);
        let gap_input=order.as_ref().filter(|v|v.len()<=16).map(|v|{
            let second=&p.candidates[v[0] as usize-1];
            json!({"first":address(&p.first)["target"],"first_edge":p.first.edge,
                "second":address(second)["target"],"second_edge":v.iter().map(|&i|address(&p.candidates[i as usize-1])).collect::<Vec<_>>(),
                "tolerance_mm":p.tolerance_mm,"max_error_mm":(p.tolerance_mm*0.25).max(1e-6)})
        });
        Ok(json!({"start_mm":eval.curve_value(lo,false)?,"end_mm":eval.curve_value(hi,false)?,
            "length_mm":length,"bin_mm":span,"raw_intervals":report(&all,span),"selected_intervals":report(&active,span),
            "sample_route":order,"edge_gap_input":gap_input,
            "scope":"One-way midpoint samples on the native 3D trim. A bounded interval's complete candidate set follows from the arc-length distance bound. Other bin boundaries are approximate. Verify connectivity, reverse coverage and the whole seam via inventor_edge_gap before stitching."}))
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn partial_curve_and_branch_need_explicit_selection() {
        let rows = [
            vec![0., 2., 3.],
            vec![0., 0., 3.],
            vec![2., 0., 0.],
            vec![2., 0., 0.],
        ];
        let raw = combine(&rows, 0.01, 0.1, None);
        assert_eq!(raw[1].candidates, [1, 2]);
        assert_eq!(sequence(&raw, None), None);
        let chosen = combine(&rows, 0.01, 0.1, Some(&[1, 3]));
        assert_eq!(sequence(&chosen, Some(&[1, 3])), Some(vec![1, 3]));
        assert_eq!(sequence(&chosen, Some(&[3, 1])), None);
        assert!(!chosen[0].bounded);
        let free = combine(&rows, 0.01, 0.001, Some(&[3]));
        assert!(free[0].bounded && free[0].candidates.is_empty());
        assert_eq!(sequence(&free, None), None);
    }
}
