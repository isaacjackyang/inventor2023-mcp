//! Find mating paths from unordered edge pools. Endpoint proximity is
//! only a filter. The existing two-sided distance bounds decide acceptance.
use super::*;
use std::collections::BTreeSet;

request!(SeamPool{
    target:BodyRef,
    /// Omit to collect all single-face boundary edges. Explicit indices may include solid edges for inspection.
    edges:Option<Vec<i32>>
});
request!(MatchSeams{
    source:Source,
    /// Unordered pools. A side may span up to 16 bodies and 64 edges.
    first:Vec<SeamPool>,second:Vec<SeamPool>,
    /// Maximum length of each candidate in edges. 1..16, default 16.
    max_edges:Option<usize>,
    /// Hard tolerance cap, including margin. Millimetres.
    tolerance_mm:f64,
    /// Required uncertainty in the maximum gap. 1e-6 to tolerance_mm.
    max_error_mm:f64,
    /// Nonnegative reserve under the tolerance cap. A positive reserve of at least 1e-6 mm is needed for stitch_input.
    margin_mm:Option<f64>,
    /// Optional proposed stitch feature name. Defaults to MatchedSeams.
    stitch_name:Option<String>
});

const EDGES: usize = 64;
const PATHS: usize = 4096;
const PAIRS: usize = 500_000;
const CHECKS: usize = 128;
const RESULTS: usize = 48;

impl MatchSeams {
    fn validate(&self) -> Result<()> {
        ensure!(
            (1..=MAX).contains(&self.max_edges.unwrap_or(MAX)),
            "Use 1..16 members per path"
        );
        ensure!(
            (1e-6..=100.).contains(&self.tolerance_mm),
            "Use tolerance_mm from 0.000001 to 100"
        );
        ensure!(
            (1e-6..=self.tolerance_mm).contains(&self.max_error_mm),
            "Invalid gap precision"
        );
        ensure!(
            (0.0..=self.tolerance_mm).contains(&self.margin_mm.unwrap_or(0.)),
            "Invalid gap margin"
        );
        if let Some(name) = &self.stitch_name {
            check::label(name)?
        }
        let mut used = HashSet::new();
        let mut all = HashSet::new();
        for pools in [&self.first, &self.second] {
            ensure!(
                (1..=16).contains(&pools.len()),
                "Select 1..16 bodies per side"
            );
            let mut local = HashSet::new();
            let mut count = 0;
            for p in pools {
                p.target.validate()?;
                let key = (p.target.work_surface, p.target.body);
                ensure!(local.insert(key), "Specify a body only once on each side");
                if let Some(ids) = &p.edges {
                    check::indices(ids)?;
                    count += ids.len();
                    ensure!(
                        !all.contains(&key),
                        "Use disjoint explicit selections for a shared body"
                    );
                    for &id in ids {
                        ensure!(
                            used.insert((key, id)),
                            "Repeated seam edge {id} across the two sides"
                        )
                    }
                } else {
                    ensure!(
                        !used.iter().any(|(k, _)| *k == key) && all.insert(key),
                        "Use disjoint explicit selections for a shared body"
                    );
                }
            }
            ensure!(count <= EDGES, "Use up to {EDGES} edges per side");
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialOrd, PartialEq)]
struct Address {
    work: Option<i32>,
    body: i32,
    edge: i32,
}
struct Part<'a> {
    address: Address,
    link: Link<'a>,
    boundary: bool,
}

fn load_side<'a>(
    app: &'a Obj,
    c: &Obj,
    pools: &[SeamPool],
    deadline: Instant,
) -> Result<Vec<Part<'a>>> {
    let mut parts = vec![];
    for pool in pools {
        let target = &pool.target;
        let body = target.get(c)?;
        let edges = body.obj("Edges")?;
        let total = edges.int("Count")?;
        let eligible = if let Some(w) = target.work_surface {
            target.body == 1
                && c.obj("WorkSurfaces")?
                    .item(w)?
                    .obj("SurfaceBodies")?
                    .int("Count")?
                    == 1
        } else {
            false
        };
        let ids = match &pool.edges {
            Some(ids) => ids.clone(),
            None => {
                ensure!(
                    total <= 5000,
                    "Supply explicit indices on bodies above 5000 edges"
                );
                (1..=total).collect()
            }
        };
        for id in ids {
            ensure!(
                Instant::now() < deadline,
                "Time limit loading edge pools. Narrow the selection"
            );
            ensure!(id <= total, "Edge {id} outside body with {total} edges");
            let e = edges.item(id)?;
            let boundary = e.obj("Faces")?.int("Count")? == 1;
            if pool.edges.is_none() && !boundary {
                continue;
            }
            ensure!(
                parts.len() < EDGES,
                "More than {EDGES} edges on a side. Supply explicit indices"
            );
            let address = Address {
                work: target.work_surface,
                body: target.body,
                edge: id,
            };
            let link = Link::new(Native::new(app, e)?, parts.len() + 1)
                .with_context(|| format!("Cannot load {address:?}"))?;
            parts.push(Part {
                address,
                link,
                boundary: boundary && eligible,
            });
        }
    }
    parts.sort_by_key(|p| p.address);
    Ok(parts)
}

struct Path {
    order: Vec<usize>,
    mask: u64,
    endpoints: [P3; 2],
    closed: bool,
    length: f64,
}
impl Path {
    fn make<'a>(&self, parts: &[Part<'a>]) -> Result<Chain<'a>> {
        let links = self
            .order
            .iter()
            .enumerate()
            .map(|(i, &k)| {
                let mut l = parts[k].link.clone();
                l.id = i + 1;
                l
            })
            .collect();
        Chain::orient(links)
    }
    fn members(&self, parts: &[Part<'_>]) -> Value {
        json!(
            self.order
                .iter()
                .map(|&k| {
                    let e = parts[k].address;
                    json!({"target":{"body":e.body,"work_surface":e.work},"edge":e.edge})
                })
                .collect::<Vec<_>>()
        )
    }
    fn seam(&self, parts: &[Part<'_>]) -> Option<Vec<[i32; 2]>> {
        self.order
            .iter()
            .map(|&k| {
                let p = &parts[k];
                p.boundary.then_some([p.address.work?, p.address.edge])
            })
            .collect()
    }
    fn aligns(&self, other: &Path, cap: f64) -> bool {
        if self.closed != other.closed {
            return false;
        }
        if self.closed {
            return true;
        }
        let [a, b] = self.endpoints;
        let [c, d] = other.endpoints;
        (distance(a, c) <= cap && distance(b, d) <= cap)
            || (distance(a, d) <= cap && distance(b, c) <= cap)
    }
}

// If even one witness is outside every possible opposing member,
// this edge cannot participate. Never use these probes to accept a fit.
fn witnesses(
    parts: &[Part<'_>],
    other: &[Part<'_>],
    cap: f64,
    deadline: Instant,
) -> Result<Vec<[u64; 3]>> {
    let mut out = vec![];
    for p in parts {
        let mut targets = [0; 3];
        for (k, t) in [0., 0.5, 1.].into_iter().enumerate() {
            ensure!(
                Instant::now() < deadline,
                "Time limit screening pools. Narrow the selection"
            );
            let x = p.link.point(t)?;
            for (j, q) in other.iter().enumerate() {
                if q.link.project(x)?.gap <= cap + 1e-8 {
                    targets[k] |= 1u64 << j
                }
            }
            if targets[k] == 0 {
                break;
            }
        }
        out.push(targets);
    }
    Ok(out)
}

struct Walk<'a> {
    ends: Vec<[P3; 2]>,
    lengths: Vec<f64>,
    valid: &'a [[u64; 3]],
    seen: HashSet<u64>,
    paths: Vec<Path>,
    max: usize,
    remaining: usize,
}
impl Walk<'_> {
    fn extend(&mut self, path: &mut Vec<usize>, mask: u64, vertices: &mut Vec<P3>, length: f64) {
        let prev = vertices.last().copied();
        for i in 0..self.ends.len() {
            let bit = 1u64 << i;
            if mask & bit != 0 || self.valid[i].contains(&0) {
                continue;
            }
            let [a, b] = self.ends[i];
            let loop_edge = distance(a, b) <= JOIN;
            if prev.is_some() && loop_edge {
                continue;
            }
            for [start, end] in [[a, b], [b, a]] {
                if self.remaining == 0 || self.paths.len() >= PATHS {
                    return;
                }
                self.remaining -= 1;
                if prev.is_some_and(|x| distance(x, start) > JOIN) {
                    continue;
                }
                if vertices.iter().skip(1).any(|v| distance(*v, end) <= JOIN) {
                    continue;
                }
                let first = vertices.first().copied().unwrap_or(start);
                let closed = distance(first, end) <= JOIN;
                let next = mask | bit;
                let len = length + self.lengths[i];
                path.push(i);
                if !self.seen.contains(&next) {
                    let endpoints = path.iter().map(|&j| self.ends[j]).collect::<Vec<_>>();
                    if directions(&endpoints).is_ok() {
                        self.seen.insert(next);
                        self.paths.push(Path {
                            order: path.clone(),
                            mask: next,
                            endpoints: [first, end],
                            closed,
                            length: len,
                        });
                    }
                }
                if !closed && path.len() < self.max {
                    if prev.is_none() {
                        vertices.push(start)
                    }
                    vertices.push(end);
                    self.extend(path, next, vertices, len);
                    vertices.pop();
                    if prev.is_none() {
                        vertices.pop();
                    }
                }
                path.pop();
                if loop_edge {
                    break;
                }
            }
        }
    }
}
fn paths(parts: &[Part<'_>], valid: &[[u64; 3]], max: usize) -> (Vec<Path>, bool) {
    let mut w = Walk {
        ends: parts.iter().map(|p| p.link.ends).collect(),
        lengths: parts.iter().map(|p| p.link.length).collect(),
        valid,
        seen: HashSet::new(),
        paths: vec![],
        max,
        remaining: 2_000_000,
    };
    w.extend(&mut vec![], 0, &mut vec![], 0.);
    w.paths
        .sort_by(|a, b| b.length.total_cmp(&a.length).then(a.mask.cmp(&b.mask)));
    let truncated = w.remaining == 0 || w.paths.len() >= PATHS;
    (w.paths, truncated)
}

struct Found {
    masks: [u64; 2],
    row: Value,
    needed: f64,
}
impl Found {
    fn contains(&self, ids: [u64; 2]) -> bool {
        self.masks
            .iter()
            .zip(ids)
            .all(|(&m, k)| m != k && m & k == k)
    }
    fn conflicts(&self, other: &Self) -> bool {
        self.masks.iter().zip(other.masks).any(|(&a, b)| a & b != 0)
    }
}

#[derive(Default)]
struct Review {
    matches: Vec<Found>,
    excluded: usize,
    unresolved: usize,
    measured: usize,
    compared: usize,
    errors: Vec<String>,
    stopped: Option<&'static str>,
}

fn covered(a: &Path, masks: &[[u64; 3]], b: &Path) -> bool {
    a.order
        .iter()
        .all(|&i| masks[i].iter().all(|&m| m & b.mask != 0))
}

impl MatchSeams {
    fn compare(&self, first: &[Part<'_>], second: &[Part<'_>], deadline: Instant) -> Result<Value> {
        let margin = self.margin_mm.unwrap_or(0.);
        let cap = self.tolerance_mm - margin;
        let max = self.max_edges.unwrap_or(MAX);
        let wa = witnesses(first, second, cap, deadline)?;
        let wb = witnesses(second, first, cap, deadline)?;
        let (left, cut_a) = paths(first, &wa, max);
        let (right, cut_b) = paths(second, &wb, max);
        let mut r = Review::default();
        if cut_a || cut_b {
            r.stopped = Some("path_limit")
        }
        'outer: for a in &left {
            for b in &right {
                if r.compared >= PAIRS || Instant::now() >= deadline {
                    r.stopped = Some(if r.compared >= PAIRS {
                        "pair_limit"
                    } else {
                        "time_limit"
                    });
                    break 'outer;
                }
                r.compared += 1;
                let masks = [a.mask, b.mask];
                if !a.aligns(b, cap)
                    || !covered(a, &wa, b)
                    || !covered(b, &wb, a)
                    || r.matches.iter().any(|m| m.contains(masks))
                {
                    continue;
                }
                if r.measured >= CHECKS || r.matches.len() >= RESULTS {
                    r.stopped = Some(if r.measured >= CHECKS {
                        "measurement_limit"
                    } else {
                        "result_limit"
                    });
                    break 'outer;
                }
                let x = a.make(first)?;
                let y = b.make(second)?;
                let joint = x.max_join.max(y.max_join);
                if x.closed != y.closed || joint > cap {
                    r.excluded += 1;
                    continue;
                }
                r.measured += 1;
                let result = measure_chains(
                    x,
                    y,
                    8,
                    cap,
                    Settings {
                        deadline,
                        limit: 1025,
                        error: self.max_error_mm,
                    },
                );
                let gap = match result {
                    Ok(v) => v,
                    Err(err) => {
                        r.unresolved += 1;
                        if r.errors.len() < 3 {
                            r.errors.push(format!("{err:#}"))
                        }
                        continue;
                    }
                };
                let (lo, hi) = gap.interval.context("Missing seam interval")?;
                if lo > cap {
                    r.excluded += 1;
                    continue;
                }
                let needed = hi.max(joint) + margin;
                if hi > cap || hi - lo > self.max_error_mm || needed > self.tolerance_mm {
                    r.unresolved += 1;
                    continue;
                }
                let seam = a.seam(first).zip(b.seam(second)).and_then(|(u, v)| {
                    (!u.iter().any(|e| v.iter().any(|f| e[0] == f[0]))).then_some([u, v])
                });
                let row = json!({"first_edge":a.members(first),"second_edge":b.members(second),
                    "fit_seam":seam,"bounds_mm":[lo,hi],"required_tolerance_mm":needed,"max_joint_gap_mm":joint,
                    "closed":a.closed,"lengths_mm":[a.length,b.length],
                    "samples":gap.data["first_to_second"]["samples"],
                    "first_to_second":gap.data["first_to_second"],"second_to_first":gap.data["second_to_first"]});
                r.matches.push(Found { masks, row, needed });
            }
        }
        // A strict subpath on both sides only repeats a more complete match.
        // A different partner for the same path is a genuine conflict.
        let masks: Vec<_> = r.matches.iter().map(|m| m.masks).collect();
        r.matches.retain(|m| {
            !masks
                .iter()
                .any(|sup| sup.iter().zip(m.masks).all(|(&s, k)| s != k && s & k == k))
        });
        let mut result = self.report(&r)?;
        result["edge_counts"] = json!([first.len(), second.len()]);
        result["path_counts"] = json!([left.len(), right.len()]);
        Ok(result)
    }

    fn report(&self, r: &Review) -> Result<Value> {
        let mut rows = vec![];
        let mut ambiguous = false;
        for (i, m) in r.matches.iter().enumerate() {
            let conflicts: Vec<_> = r
                .matches
                .iter()
                .enumerate()
                .filter_map(|(j, n)| (i != j && m.conflicts(n)).then_some(j + 1))
                .collect();
            ambiguous |= !conflicts.is_empty();
            let mut row = m.row.clone();
            row["index"] = json!(i + 1);
            row["conflicts_with"] = json!(conflicts);
            rows.push(row);
        }
        let mut blockers = vec![];
        if r.stopped.is_some() {
            blockers.push("Incomplete search".to_owned())
        }
        if r.unresolved > 0 {
            blockers.push("Unresolved distance bounds".to_owned())
        }
        if ambiguous {
            blockers.push("Competing matches share edges".to_owned())
        }
        if rows.is_empty() {
            blockers.push("No verified match".to_owned())
        }
        if rows.len() > 12 {
            blockers.push("Select at most 12 seams".to_owned())
        }
        let margin = self.margin_mm.unwrap_or(0.);
        if margin < 1e-6 {
            blockers.push("Stitching requires margin_mm of at least 0.000001".to_owned())
        }
        let surfaces: BTreeSet<_> = self
            .first
            .iter()
            .chain(&self.second)
            .filter_map(|p| p.target.work_surface)
            .collect();
        if surfaces.len() != self.first.len() + self.second.len()
            || rows.iter().any(|e| e["fit_seam"].is_null())
        {
            blockers.push(
                "Stitching requires boundary edges on distinct single-body work surfaces"
                    .to_owned(),
            );
        }
        let mut proposal = Value::Null;
        if blockers.is_empty() {
            let ids = surfaces.into_iter().collect::<Vec<_>>();
            let seams = rows.iter().map(|v| &v["fit_seam"]).collect::<Vec<_>>();
            let input = json!({"seams":seams,"margin_mm":margin,"max_error_mm":self.max_error_mm,"require_solid":false});
            let fit: StitchFit = serde_json::from_value(input.clone())?;
            match fit.validate(&ids, self.tolerance_mm, false) {
                Ok(()) => {
                    proposal = json!({"edit":{"action":"stitch","name":self.stitch_name.as_deref().unwrap_or("MatchedSeams"),
                    "work_surfaces":ids,"keep_surface":false,"tolerance_mm":self.tolerance_mm,"fit":input}})
                }
                Err(err) => blockers.push(format!("{err:#}")),
            }
        }
        let peak = r.matches.iter().map(|m| m.needed).reduce(f64::max);
        Ok(
            json!({"matches":rows,"ambiguous":ambiguous,"stitch_input":proposal,"stitch_blockers":blockers,
            "compared":r.compared,"measured":r.measured,"excluded_after_screen":r.excluded,
            "unresolved":r.unresolved,"measurement_errors":r.errors,"truncated":r.stopped.is_some(),"stopped_by":r.stopped,
            "max_required_tolerance_mm":peak,"max_edges":self.max_edges.unwrap_or(MAX),"join_tolerance_mm":JOIN,
            "scope":"Maximal verified simple paths within the selected pools and edge limit. Open endpoints must correspond. Bounds rely on native curve accuracy. Review matches and other nearby edges before stitching. No document changes."}),
        )
    }
}
pub fn match_seams(p: MatchSeams) -> Result<Value> {
    p.validate()?;
    let deadline = Instant::now() + Duration::from_secs(35);
    p.source.read(|app, _, c| {
        let a = load_side(app, c, &p.first, deadline)?;
        let b = load_side(app, c, &p.second, deadline)?;
        p.compare(&a, &b, deadline)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn request(n: usize, m: usize) -> MatchSeams {
        let body = |i: usize| SeamPool {
            target: BodyRef {
                work_surface: Some(i as i32),
                body: 1,
            },
            edges: None,
        };
        MatchSeams {
            source: Source {
                document_id: Some("test".into()),
                geometry_version: None,
                path: None,
            },
            first: (1..=n).map(body).collect(),
            second: (n + 1..=n + m).map(body).collect(),
            tolerance_mm: 0.01,
            max_error_mm: 0.0001,
            margin_mm: Some(0.001),
            stitch_name: None,
            max_edges: None,
        }
    }
    fn segment(w: i32, id: i32, a: P3, b: P3) -> Part<'static> {
        Part {
            address: Address {
                work: Some(w),
                body: 1,
                edge: id,
            },
            boundary: true,
            link: Link {
                id: 1,
                native: None,
                ends: [a, b],
                length: distance(a, b),
                reversed: false,
            },
        }
    }
    fn compare(req: &MatchSeams, a: &[Part<'_>], b: &[Part<'_>]) -> Value {
        req.validate().unwrap();
        req.compare(a, b, Instant::now() + Duration::from_secs(5))
            .unwrap()
    }
    #[test]
    fn mismatched_subdivisions_with_reversed_edges() {
        for n in 2..=16 {
            for m in 2..=16 {
                let mut sides = vec![];
                for (count, base, y) in [(n, 1, 0.), (m, n + 1, 0.002)] {
                    let point = |i: usize| [120. * (i * i) as f64 / (count * count) as f64, y, 0.];
                    let mut v: Vec<_> = (0..count)
                        .map(|i| {
                            let j = i % 2;
                            segment((base + i) as i32, 2, point(i + j), point(i + 1 - j))
                        })
                        .collect();
                    v.rotate_left(count / 2);
                    sides.push(v);
                }
                let r = compare(&request(n, m), &sides[0], &sides[1]);
                assert_eq!(r["matches"].as_array().unwrap().len(), 1, "{n}/{m}: {r}");
                assert_eq!(r["stitch_blockers"], json!([]), "{r}");
                assert_eq!(
                    r["stitch_input"]["edit"]["work_surfaces"]
                        .as_array()
                        .unwrap()
                        .len(),
                    n + m
                );
                assert_eq!(r["matches"][0]["first_edge"].as_array().unwrap().len(), n);
                assert_eq!(r["matches"][0]["second_edge"].as_array().unwrap().len(), m);
                assert!((r["max_required_tolerance_mm"].as_f64().unwrap() - 0.003).abs() < 1e-8);
            }
        }
    }
    #[test]
    fn same_endpoints_different_interiors_and_ambiguity() {
        let p = |x, y| [x, y, 0.];
        let a = [
            segment(1, 1, p(0., 0.), p(10., 0.)),
            segment(1, 2, p(20., 0.), p(10., 0.)),
        ];
        let mut b = vec![
            segment(2, 1, p(0., 0.), p(6., 1.)),
            segment(2, 2, p(6., 1.), p(20., 0.)),
        ];
        let mut req = request(1, 1);
        assert!(
            compare(&req, &a, &b)["matches"]
                .as_array()
                .unwrap()
                .is_empty()
        );
        b.push(segment(2, 3, p(20., 0.002), p(0., 0.002)));
        let ok = compare(&req, &a, &b);
        assert!(!ok["stitch_input"].is_null(), "{ok}");
        b.push(segment(2, 4, p(20., 0.003), p(0., 0.003)));
        let conflict = compare(&req, &a, &b);
        assert_eq!(conflict["ambiguous"], true);
        assert_eq!(conflict["matches"][0]["conflicts_with"], json!([2]));
        assert_eq!(conflict["matches"][1]["conflicts_with"], json!([1]));
        assert!(conflict["stitch_input"].is_null());
        req.margin_mm = Some(0.009);
        assert!(
            compare(&req, &a, &b)["matches"]
                .as_array()
                .unwrap()
                .is_empty()
        );
    }
    #[test]
    fn closed_candidates_and_automatic_proposal_guards() {
        let ring = |w: i32, pts: &[P3]| {
            pts.windows(2)
                .enumerate()
                .map(|(i, p)| segment(w, i as i32 + 1, p[0], p[1]))
                .collect::<Vec<_>>()
        };
        let a = [0., 0., 0.];
        let b = [10., 0., 0.];
        let c = [10., 10., 0.];
        let d = [0., 10., 0.];
        let left = ring(1, &[a, b, c, d, a]);
        let mut right = ring(2, &[c, b, [4., 0., 0.], a, d, c]);
        let r = compare(&request(1, 1), &left, &right);
        assert_eq!(r["matches"].as_array().unwrap().len(), 1);
        assert_eq!(r["matches"][0]["closed"], true);
        assert!(!r["stitch_input"].is_null());
        right[1].boundary = false;
        let r = compare(&request(1, 1), &left, &right);
        assert!(r["stitch_input"].is_null());
        assert!(r["matches"][0]["fit_seam"].is_null());
        right[1].boundary = true;
        let mut req = request(1, 2);
        let r = compare(&req, &left, &right);
        assert!(r["stitch_input"].is_null());
        assert!(r["stitch_blockers"].to_string().contains("connect all"));
        req.second.pop();
        req.margin_mm = None;
        assert!(compare(&req, &left, &right)["stitch_input"].is_null());
    }
    #[test]
    fn bounded_search_never_recommends_incomplete_or_uncertain_results() {
        let p = |x| [x, 0., 0.];
        let a = [segment(1, 1, p(0.), p(20.))];
        let b: Vec<_> = (1..=64).map(|i| segment(2, i, p(0.), p(20.))).collect();
        let req = request(1, 1);
        let r = compare(&req, &a, &b);
        assert_eq!(r["truncated"], true);
        assert_eq!(r["stopped_by"], "result_limit");
        assert!(r["stitch_input"].is_null());
        let review = Review {
            unresolved: 1,
            matches: vec![Found {
                masks: [1, 1],
                row: json!({"fit_seam":[[[1,1]],[[2,1]]]}),
                needed: 0.001,
            }],
            ..Review::default()
        };
        let out = req.report(&review).unwrap();
        assert!(out["stitch_input"].is_null());
        assert_eq!(
            out["stitch_blockers"],
            json!(["Unresolved distance bounds"])
        );
    }
    #[test]
    fn simultaneous_seams_share_sheets_but_not_edges() {
        let p = |x, y| [x, y, 0.];
        let a = [
            segment(1, 1, p(0., 0.), p(10., 0.)),
            segment(1, 2, p(0., 4.), p(10., 4.)),
        ];
        let b = [
            segment(2, 1, p(10., 0.), p(0., 0.)),
            segment(3, 1, p(10., 4.), p(0., 4.)),
        ];
        let r = compare(&request(1, 2), &a, &b);
        assert_eq!(r["matches"].as_array().unwrap().len(), 2);
        assert_eq!(r["ambiguous"], false);
        assert_eq!(
            r["stitch_input"]["edit"]["fit"]["seams"]
                .as_array()
                .unwrap()
                .len(),
            2
        );
    }
}
