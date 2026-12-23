//! Endpoint-based one-to-many suggestions, never a substitute for edge_gap.
use super::super::gap::chain::{JOIN, directions};
use super::*;

request!(ChainSearch {
    /// Search ordered connected paths of 2 through max_edges (up to 16).
    max_edges: usize,
    /// Include additional sheets on the second side for the chain search only.
    additional_second: Option<Vec<BodyRef>>
});
impl ChainSearch {
    pub(super) fn validate(&self, first: &BodyRef, second: Option<&BodyRef>) -> Result<()> {
        ensure!(
            (2..=16).contains(&self.max_edges),
            "Use 2..16 edges for chain search"
        );
        let other = second.context("Chain search requires a second body")?;
        let mut ids = HashSet::from([(first.work_surface, first.body)]);
        let extra = self.additional_second.as_deref().unwrap_or_default();
        ensure!(extra.len() <= 15, "Select up to 15 additional bodies");
        for b in std::iter::once(other).chain(extra) {
            b.validate()?;
            ensure!(
                ids.insert((b.work_surface, b.body)),
                "Choose distinct bodies for chain search"
            );
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
struct Item {
    group: usize,
    id: i32,
    pts: [P3; 2],
}
fn items(group: usize, edges: &[OpenEdge]) -> Vec<Item> {
    edges
        .iter()
        .map(|&(id, a, b)| Item {
            group,
            id,
            pts: [a, b],
        })
        .collect()
}
struct Search<'a> {
    targets: Vec<&'a BodyRef>,
    tol: f64,
    max: usize,
    budget: usize,
    results: Vec<Value>,
}
impl Search<'_> {
    fn key(&self, e: Item) -> Value {
        let b = self.targets[e.group];
        if e.group <= 1 {
            json!(e.id)
        } else {
            json!({"target":{"work_surface":b.work_surface,"body":b.body},"edge":e.id})
        }
    }
    fn found(&mut self, single: Item, path: &[Item], gap: f64) {
        let ends: Vec<_> = path.iter().map(|e| e.pts).collect();
        if directions(&ends).is_err() {
            return;
        }
        let mut side = [
            if single.group > 1 {
                json!([self.key(single)])
            } else {
                self.key(single)
            },
            json!(path.iter().map(|e| self.key(*e)).collect::<Vec<_>>()),
        ];
        let surface = |e: Item| {
            let b = self.targets[e.group];
            b.work_surface.filter(|_| b.body == 1).map(|w| [w, e.id])
        };
        let mut seam = [
            json!(surface(single)),
            json!(path.iter().map(|e| surface(*e)).collect::<Option<Vec<_>>>()),
        ];
        if single.group != 0 {
            side.swap(0, 1);
            seam.swap(0, 1)
        }
        let fit = seam.iter().all(|v| !v.is_null()).then_some(seam);
        self.results.push(json!({"first_edge":side[0],"second_edge":side[1],"max_endpoint_gap_mm":gap,"fit_seam":fit}));
    }
    fn walk(
        &mut self,
        entries: &[(P3, P3, Item)],
        single: Item,
        path: &mut Vec<Item>,
        current: P3,
        start_gap: f64,
    ) {
        let radius = if path.is_empty() { self.tol } else { JOIN };
        let i = entries.partition_point(|e| e.0[0] < current[0] - radius);
        for &(a, b, edge) in &entries[i..] {
            if self.budget == 0 || self.results.len() >= 100 || a[0] > current[0] + radius {
                break;
            }
            self.budget -= 1;
            let delta = distance(current, a);
            if delta > radius
                || path
                    .iter()
                    .any(|e| e.group == edge.group && e.id == edge.id)
            {
                continue;
            }
            let start = if path.is_empty() { delta } else { start_gap };
            path.push(edge);
            let end = distance(single.pts[1], b);
            if path.len() >= 2 && end <= self.tol {
                self.found(single, path, start.max(end));
            }
            if path.len() < self.max && end > JOIN.min(self.tol) {
                self.walk(entries, single, path, b, start);
            }
            path.pop();
        }
    }
    fn scan(&mut self, singles: &[Item], candidates: &[Item]) {
        let mut entries = Vec::new();
        for &e in candidates {
            let [a, b] = e.pts;
            if distance(a, b) > JOIN {
                entries.push((a, b, e));
                entries.push((b, a, e));
            }
        }
        entries.sort_by(|a, b| a.0[0].total_cmp(&b.0[0]));
        for &single in singles {
            if self.budget == 0 || self.results.len() >= 100 {
                break;
            }
            if distance(single.pts[0], single.pts[1]) > JOIN {
                self.walk(&entries, single, &mut vec![], single.pts[0], 0.);
            }
        }
    }
}

pub(super) fn screen(
    c: &Obj,
    p: &GapRequest,
    a: &[OpenEdge],
    b: &[OpenEdge],
    opt: &ChainSearch,
) -> Result<Value> {
    let mut targets = vec![&p.first, p.second.as_ref().context("Missing second body")?];
    let first = items(0, a);
    let mut second = items(1, b);
    for body in opt.additional_second.as_deref().unwrap_or_default() {
        let (_, edges) = ends(&body.get(c)?)?;
        second.extend(items(targets.len(), &edges));
        targets.push(body);
        ensure!(
            second.len() <= 5000,
            "Limit combined second-side chain search to 5000 open edges"
        );
    }
    let mut search = Search {
        targets,
        tol: p.tolerance_mm,
        max: opt.max_edges,
        budget: 500_000,
        results: vec![],
    };
    search.scan(&first, &second);
    search.scan(&second, &first);
    let truncated = search.budget == 0 || search.results.len() >= 100;
    Ok(
        json!({"candidates":search.results,"truncated":truncated,"join_tolerance_mm":JOIN,
        "scope":"One edge versus ordered chains in either direction. Only distinct endpoints checked. Reuse first_edge and second_edge with edge_gap and inspect bounds before stitching."}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn split_seam_across_two_sheets_and_reverse() {
        let body = |w| BodyRef {
            work_surface: Some(w),
            body: 1,
        };
        let (a, b, c) = (body(1), body(2), body(3));
        let mut s = Search {
            targets: vec![&a, &b, &c],
            tol: 0.01,
            max: 4,
            budget: 1000,
            results: vec![],
        };
        let pt = |x| [x, 0., 0.];
        let long = items(0, &[(4, pt(0.), pt(20.))]);
        let mut split = items(1, &[(8, pt(6.), pt(0.)), (9, pt(6.), pt(14.))]);
        split.extend(items(2, &[(3, pt(20.005), pt(6.))]));
        s.scan(&long, &split);
        assert_eq!(s.results.len(), 1);
        let v = &s.results[0];
        assert_eq!(v["fit_seam"], json!([[1, 4], [[2, 8], [3, 3]]]));
        assert_eq!(
            v["second_edge"],
            json!([8,{"target":{"work_surface":3,"body":1},"edge":3}])
        );
        let first = items(0, &[(5, pt(6.), pt(0.)), (6, pt(6.), pt(20.))]);
        let second = items(2, &[(7, pt(20.), pt(0.))]);
        s.scan(&second, &first);
        assert_eq!(s.results.len(), 2);
        let v = &s.results[1];
        assert_eq!(v["fit_seam"], json!([[[1, 6], [1, 5]], [3, 7]]));
        for key in ["first_edge", "second_edge"] {
            serde_json::from_value::<EdgeSelection>(v[key].clone()).unwrap();
        }
    }
    #[test]
    fn respect_join_tolerance_and_budget() {
        let a = BodyRef {
            work_surface: None,
            body: 1,
        };
        let b = BodyRef {
            work_surface: None,
            body: 2,
        };
        let mut s = Search {
            targets: vec![&a, &b],
            tol: 0.1,
            max: 2,
            budget: 1000,
            results: vec![],
        };
        let pt = |x| [x, 0., 0.];
        let long = items(0, &[(1, pt(0.), pt(10.))]);
        let segments = |gap: f64| items(1, &[(1, pt(0.), pt(5.)), (2, pt(5. + gap), pt(10.))]);
        s.scan(&long, &segments(0.0001));
        assert!(s.results.is_empty());
        s.scan(&long, &segments(0.000001));
        assert_eq!(s.results.len(), 1);
        assert!(s.results[0]["fit_seam"].is_null());
        s.budget = 1;
        s.scan(&long, &segments(0.));
        assert_eq!(s.budget, 0);
        assert_eq!(s.results.len(), 1);
    }
}
