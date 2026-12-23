//! Iterative graph walks. Node IDs in the wire format are one-based.
use std::collections::VecDeque;
pub(super) type Links = Vec<Vec<usize>>;
pub(super) fn reverse(g: &Links) -> Links {
    let mut rev = vec![vec![]; g.len()];
    for (u, links) in g.iter().enumerate() {
        for &v in links {
            rev[v].push(u);
        }
    }
    rev
}
#[derive(Clone, Copy)]
pub(super) struct Visit {
    pub distance: usize,
    pub previous: Option<usize>,
}
pub(super) fn bfs(g: &Links, start: usize) -> Vec<Option<Visit>> {
    let mut trace = vec![None; g.len()];
    trace[start] = Some(Visit {
        distance: 0,
        previous: None,
    });
    let mut q = VecDeque::from([(start, 0)]);
    while let Some((u, d)) = q.pop_front() {
        for &v in &g[u] {
            if trace[v].is_none() {
                trace[v] = Some(Visit {
                    distance: d + 1,
                    previous: Some(u),
                });
                q.push_back((v, d + 1));
            }
        }
    }
    trace
}
pub(super) fn path(trace: &[Option<Visit>], end: usize) -> Option<Vec<usize>> {
    let mut v = end;
    let mut result = vec![v];
    while let Some(p) = trace[v]?.previous {
        result.push(p);
        v = p;
    }
    result.reverse();
    Some(result)
}
pub(super) struct Cycles {
    pub membership: Vec<Option<usize>>,
    pub witnesses: Vec<Vec<usize>>,
}
// Two iterative passes to avoid recursion on deep assemblies. Each cyclic
// component gets a stable representative ID and an actual closed chain.
pub(super) fn cycles(g: &Links) -> Cycles {
    let mut seen = vec![false; g.len()];
    let mut order = Vec::new();
    for start in 0..g.len() {
        if seen[start] {
            continue;
        }
        seen[start] = true;
        let mut stack = vec![(start, 0)];
        while let Some((u, i)) = stack.pop() {
            if let Some(&v) = g[u].get(i) {
                stack.push((u, i + 1));
                if !seen[v] {
                    seen[v] = true;
                    stack.push((v, 0));
                }
            } else {
                order.push(u);
            }
        }
    }
    let rev = reverse(g);
    seen.fill(false);
    let mut membership = vec![None; g.len()];
    let mut witnesses = Vec::new();
    let mut next = vec![None; g.len()];
    for u in order.into_iter().rev() {
        if seen[u] {
            continue;
        }
        seen[u] = true;
        let mut members = vec![u];
        let mut q = VecDeque::from([u]);
        while let Some(v) = q.pop_front() {
            for &w in &rev[v] {
                if !seen[w] {
                    seen[w] = true;
                    next[w] = Some(v);
                    members.push(w);
                    q.push_back(w);
                }
            }
        }
        if members.len() == 1 && !g[u].contains(&u) {
            continue;
        }
        for &v in &members {
            membership[v] = Some(u);
        }
        if let Some(&v) = g[u].iter().find(|&&v| membership[v] == Some(u)) {
            let mut witness = vec![u, v];
            let mut current = v;
            while let Some(w) = next[current] {
                witness.push(w);
                current = w;
            }
            witnesses.push(witness);
        }
    }
    Cycles {
        membership,
        witnesses,
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn deep_graph_and_components() {
        let mut graph: Links = (1..=4096).map(|i| vec![i]).collect();
        graph.push(vec![]);
        assert!(cycles(&graph).witnesses.is_empty());
        assert_eq!(path(&bfs(&graph, 0), 4096).unwrap().len(), 4097);
        graph[4050].push(100);
        graph[4096].push(4096);
        let c = cycles(&graph);
        assert_eq!(c.witnesses.len(), 2);
        assert_eq!(c.membership[100], c.membership[4050]);
        assert_eq!(c.membership[4051], None);
        for w in c.witnesses {
            assert_eq!(w.first(), w.last());
            assert!(w.windows(2).all(|v| graph[v[0]].contains(&v[1])));
        }
    }
    #[test]
    fn components_match_exhaustive_reachability() {
        for bits in 0..512 {
            let g: Links = (0..3)
                .map(|i| (0..3).filter(|&j| bits & (1 << (3 * i + j)) != 0).collect())
                .collect();
            let c = cycles(&g);
            let mut reach = [[false; 3]; 3];
            for i in 0..3 {
                for &j in &g[i] {
                    reach[i][j] = true;
                }
            }
            for k in 0..3 {
                for i in 0..3 {
                    for j in 0..3 {
                        reach[i][j] |= reach[i][k] && reach[k][j];
                    }
                }
            }
            for (i, row) in reach.iter().enumerate() {
                for (j, other) in reach.iter().enumerate() {
                    assert_eq!(
                        c.membership[i].is_some() && c.membership[i] == c.membership[j],
                        row[j] && other[i]
                    );
                }
            }
            for w in c.witnesses {
                assert_eq!(w.first(), w.last());
                assert!(w.windows(2).all(|v| g[v[0]].contains(&v[1])));
            }
        }
    }
}
