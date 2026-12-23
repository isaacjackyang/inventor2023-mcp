//! Enumerate simple cycles without privileging one continuation of a branch.
//! The starting edge has fixed direction. Without a seed, only the smallest
//! edge may start a given cycle. Parallel edges and one-edge circles are valid.
use super::*;
use std::collections::BTreeMap;

request!(PatchPool{target:BodyRef,edges:Option<Vec<i32>>});
request!(PatchPaths{
    source:Source,target:BodyRef,
    /// Unordered unique edge indices. Omit for all free edges on one sheet body.
    edges:Option<Vec<i32>>,
    /// Only report cycles that pass through this edge.
    seed_edge:Option<Member>,
    /// Up to 31 other bodies. Omit each edges list to scan its free edges.
    additional:Option<Vec<PatchPool>>,
    /// Optional shortest simple loop around a probe in the requested plane.
    route:Option<PatchRoute>,
    /// Exclude coincident straight and curved seams between different bodies, default true.
    exclude_seams:Option<bool>,
    /// Maximum edges per path. Default 32, range 1..64.
    max_edges:Option<usize>,
    /// Maximum number of paths to return, range 1..128.
    limit:Option<usize>
});

struct Search<'a> {
    graph: &'a Graph,
    adj: BTreeMap<i32, Vec<i32>>,
    seed: Option<i32>,
    max: usize,
    limit: usize,
    paths: Vec<Vec<i32>>,
    visits: usize,
    stopped: Option<&'static str>,
    cut: bool,
}
impl<'a> Search<'a> {
    fn run(graph: &'a Graph, seed: Option<i32>, max: usize, limit: usize) -> Self {
        let mut adj = BTreeMap::<i32, Vec<i32>>::new();
        for (&edge, &[a, b]) in graph {
            adj.entry(a).or_default().push(edge);
            if a != b {
                adj.entry(b).or_default().push(edge)
            }
        }
        let mut search = Self {
            graph,
            adj,
            seed,
            max,
            limit,
            paths: vec![],
            visits: 0,
            stopped: None,
            cut: false,
        };
        for (&edge, &[a, b]) in graph {
            if seed.is_some_and(|s| s != edge) {
                continue;
            }
            search.walk(&mut vec![edge], &mut vec![a], b);
            if search.stopped.is_some() {
                break;
            }
        }
        search
    }
    fn walk(&mut self, path: &mut Vec<i32>, vertices: &mut Vec<i32>, v: i32) {
        if v == vertices[0] {
            if self.paths.len() == self.limit {
                self.stopped = Some("limit")
            } else {
                self.paths.push(path.clone())
            }
            return;
        }
        if vertices.contains(&v) {
            return;
        }
        vertices.push(v);
        for k in 0..self.adj[&v].len() {
            self.visits += 1;
            if self.visits > 200_000 {
                self.stopped = Some("search_budget");
                break;
            }
            let e = self.adj[&v][k];
            if (self.seed.is_none() && e < path[0]) || path.contains(&e) {
                continue;
            }
            let [a, b] = self.graph[&e];
            let next = if a == v { b } else { a };
            if next != vertices[0] && vertices.contains(&next) {
                continue;
            }
            if path.len() >= self.max {
                self.cut = true;
                continue;
            }
            path.push(e);
            self.walk(path, vertices, next);
            path.pop();
            if self.stopped.is_some() {
                break;
            }
        }
        vertices.pop();
    }
}
fn collect(
    c: &Obj,
    target: &BodyRef,
    edges: Option<&[i32]>,
    pool: &mut BTreeSet<Key>,
    deadline: Instant,
) -> Result<()> {
    let owner = Owner::of(target);
    if let Some(ids) = edges {
        pool.extend(ids.iter().map(|i| Key(owner, *i)));
    } else {
        let all = target.get(c)?.obj("Edges")?;
        let count = all.int("Count")?;
        ensure!(count <= 5000, "Specify edges on larger bodies");
        for i in 1..=count {
            ensure!(Instant::now() < deadline, "Path scan timed out");
            if caps::free(&all.item(i)?)? {
                pool.insert(Key(owner, i));
            }
        }
    }
    ensure!(pool.len() <= 512, "Specify at most 512 edges");
    Ok(())
}

pub fn patch_paths(p: PatchPaths) -> Result<Value> {
    p.target.validate()?;
    let max = p.max_edges.unwrap_or(32);
    let limit = p.limit.unwrap_or(64);
    ensure!(
        (1..=64).contains(&max) && (1..=128).contains(&limit),
        "Use max_edges 1..64 and limit 1..128"
    );
    if let Some(ids) = &p.edges {
        check::indices(ids)?
    }
    let also = p.additional.as_deref().unwrap_or_default();
    ensure!(also.len() <= 31, "Use at most 32 bodies");
    let mut owners = BTreeSet::from([Owner::of(&p.target)]);
    for group in also {
        group.target.validate()?;
        ensure!(
            owners.insert(Owner::of(&group.target)),
            "Duplicate patch body"
        );
        if let Some(ids) = &group.edges {
            check::indices(ids)?
        }
    }
    let seed = p
        .seed_edge
        .as_ref()
        .map(|s| Key::resolve(&p.target, s))
        .transpose()?;
    let exclude = p.exclude_seams.unwrap_or(true);
    let plane = p.route.as_ref().map(PatchRoute::plane).transpose()?;
    p.source.read(|app,_,c|{
        let deadline=Instant::now()+Duration::from_secs(30);
        let mut requested=BTreeSet::new();
        collect(c,&p.target,p.edges.as_deref(),&mut requested,deadline)?;
        for group in also{collect(c,&group.target,group.edges.as_deref(),&mut requested,deadline)?}
        let net=Network::read(c,&requested,deadline)?;
        let mut graph=net.graph.clone();
        if exclude{
            for id in net.duplicates.iter().chain(&net.curves.groups).flatten(){graph.remove(id);}
        }
        let seed=seed.map(|k|graph.keys().copied().find(|i|net.keys[i]==k).context("seed_edge outside selection or on an excluded seam")).transpose()?;
        let mut off_plane=vec![];
        if let Some(pick)=&plane{
            graph.retain(|i,_|{
                let keep=net.endpoints.get(i).is_none_or(|ends|pick.accepts(ends));
                if !keep{off_plane.push(*i)}
                keep
            });
        }
        let found=Search::run(&graph,seed,max,limit);
        let describe=|ids:&[i32]|ids.iter().map(|i|net.keys[i].value(&p.target)).collect::<Vec<_>>();
        let mut occupied=HashSet::new();
        let items=found.paths.iter().enumerate().map(|(i,path)|{
            occupied.extend(path.iter().copied());
            let conflicts:Vec<_>=found.paths.iter().enumerate().filter(|(j,other)|*j!=i && path.iter().any(|e|other.contains(e))).map(|(j,_)|j+1).collect();
            let bodies=path.iter().map(|i|net.keys[i].0).collect::<BTreeSet<_>>();
            json!({"index":i+1,"ring":{"target":address(&p.target),"edges":describe(path)},
                "body_count":bodies.len(),"free_boundary":path.iter().all(|e|net.free.contains(e)),"shares_edges_with":conflicts})
        }).collect::<Vec<_>>();
        let truncated=found.stopped.is_some()||found.cut;
        let mut route=Value::Null;
        if let Some(pick)=plane{
            route=pick.choose(app,&net,&found.paths,truncated,deadline)?;
            route["off_plane_edges"]=json!(describe(&off_plane));
            route["ring"]=route["selected_index"].as_u64().map(|i|items[i as usize-1]["ring"].clone()).unwrap_or(Value::Null);
        }
        let unused:Vec<_>=graph.keys().filter(|e|!occupied.contains(*e)).map(|i|net.keys[i].value(&p.target)).collect();
        let branches:Vec<_>=found.adj.iter().filter(|(v,es)|es.iter().map(|e|if graph[e]==[**v,**v]{2}else{1}).sum::<usize>()>2).map(|(_,es)|describe(es)).collect();
        let seams=net.duplicates.iter().map(|g|describe(g)).collect::<Vec<_>>();
        let curves=net.curves.groups.iter().map(|g|describe(g)).collect::<Vec<_>>();
        let unresolved=net.curves.unresolved.iter().map(|id|net.keys[id].value(&p.target)).collect::<Vec<_>>();
        Ok(json!({"route":route,"coincident_curve_groups":curves,"curve_gap_bounds_mm":net.curves.bounds,
            "unresolved_curve_edges":unresolved,"curve_pairs_checked":net.curves.checked,"stroke_tolerance_mm":seams::SAG,"items":items,"total":items.len(),"branch_edge_groups":branches,"unused_edges":unused,
            "coincident_line_groups":seams,"exclude_seams":exclude,"cross_body_joints":net.joints,"max_cross_body_gap_mm":net.max_gap,
            "join_tolerance_mm":JOIN,"truncated":truncated,"stopped_by":found.stopped,
            "depth_limited":found.cut,"scope":"May include exterior boundaries or partial overlaps. Route selects only among the requested edges. Review the ring with inventor_patch_plan before editing."}))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn loops_parallel_and_dangling_edges() {
        let graph = Graph::from([
            (1, [1, 2]),
            (2, [2, 1]),
            (3, [2, 1]),
            (4, [2, 3]),
            (5, [3, 3]),
        ]);
        let all = Search::run(&graph, None, 64, 128);
        assert_eq!(all.paths, vec![vec![1, 2], vec![1, 3], vec![2, 3], vec![5]]);
        assert!(!all.cut && all.stopped.is_none());
        assert_eq!(
            Search::run(&graph, Some(2), 64, 128).paths,
            vec![vec![2, 1], vec![2, 3]]
        );
        assert!(Search::run(&graph, Some(4), 64, 128).paths.is_empty());
        assert_eq!(Search::run(&graph, None, 64, 2).stopped, Some("limit"));
        assert!(Search::run(&graph, None, 1, 128).cut);
    }
    #[test]
    fn cycles_agree_with_edge_subsets() {
        // Independently test all subgraphs of K5 with the degree/connectivity test.
        let mut edges = Graph::new();
        for i in 0..5 {
            for j in 0..i {
                edges.insert(edges.len() as i32, [i, j]);
            }
        }
        let sub = |mask: u32| {
            edges
                .iter()
                .filter(|(k, _)| mask & (1 << **k) != 0)
                .map(|(k, v)| (*k, *v))
                .collect::<Graph>()
        };
        let cycles: Vec<u32> = (1..1024)
            .filter(|m| caps::cycles(&sub(*m)).is_ok_and(|c| c.len() == 1))
            .collect();
        assert_eq!(cycles.len(), 37);
        for mask in 0..1024 {
            let graph = sub(mask);
            for seed in [None, Some(0), Some(7)] {
                let s = Search::run(&graph, seed, 64, 128);
                let mut got: Vec<u32> = s
                    .paths
                    .iter()
                    .map(|p| p.iter().fold(0, |a, i| a | (1 << i)))
                    .collect();
                got.sort();
                let expected: Vec<_> = cycles
                    .iter()
                    .copied()
                    .filter(|m| m & mask == *m && seed.is_none_or(|i| m & (1 << i) != 0))
                    .collect();
                assert_eq!(got, expected);
            }
        }
    }
}
