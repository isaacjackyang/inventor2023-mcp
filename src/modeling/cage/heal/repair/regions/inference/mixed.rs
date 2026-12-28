//! Components and edges are undirected here. Each boundary cycle must be
//! fixed before testing any prospective cap or comparing shell interiors.
use super::*;

#[derive(Default)]
pub(super) struct Junctions {
    pub touching: usize,
    pub multiple: usize,
}

type Ray = (usize, usize); // neighbouring vertex, source sheet

// A simple boundary of a manifold region has two ends at a vertex. At
// higher valence, all topologically possible branch assignments must
// pair exactly the same rays. Neither angles nor a failed triangulation
// are evidence for choosing one continuation over another.
fn partners(edges: &[Ray], assignments: &[Vec<usize>]) -> Result<Vec<usize>> {
    if edges.len() == 2 {
        return Ok(vec![1, 0]);
    }
    ensure!(
        edges.len() >= 4 && edges.len().is_multiple_of(2) && !assignments.is_empty(),
        "Broken or branching rim"
    );
    let mut result = vec![usize::MAX; edges.len()];
    for ids in assignments {
        let mut groups = BTreeMap::<usize, Vec<usize>>::new();
        for (i, &(_, sheet)) in edges.iter().enumerate() {
            groups.entry(ids[sheet]).or_default().push(i);
        }
        for group in groups.into_values() {
            let [a, b] = group[..] else {
                bail!("A region lacks a unique rim pair at the shared vertex")
            };
            for (i, j) in [(a, b), (b, a)] {
                ensure!(
                    result[i] == usize::MAX || result[i] == j,
                    "Different branch assignments pair the touching rims differently"
                );
                result[i] = j;
            }
        }
    }
    Ok(result)
}

pub(super) fn cycles(
    soup: &Soup,
    components: &[usize],
    assignments: &[Vec<usize>],
    junctions: &mut Junctions,
) -> Result<Vec<(Vec<usize>, Polygon)>> {
    let mut boundary = BTreeMap::<usize, Vec<Ray>>::new();
    for ((a, b), faces) in incidence(&soup.tris) {
        if let [(face, _)] = faces[..] {
            boundary.entry(a).or_default().push((b, components[face]));
            boundary.entry(b).or_default().push((a, components[face]));
        }
    }
    let links = soup.vertex_links();
    let mut turns = BTreeMap::new();
    for (v, edges) in boundary {
        let graph = &links[v];
        let branches = graph.values().filter(|row| row.len() > 2).count();
        if branches == 0 {
            ensure!(
                !bad_link(graph) && edges.len() == 2 && edges[0].1 == edges[1].1,
                "An isolated rim touches a shared vertex"
            );
        } else {
            // A separate fan or a closed shell pinched at the vertex
            // cannot be attached by pairing the open boundary edges.
            let mut seen = BTreeSet::new();
            let mut stack = vec![edges[0].0];
            while let Some(i) = stack.pop() {
                if seen.insert(i) {
                    stack.extend(&graph[&i]);
                }
            }
            ensure!(seen.len() == graph.len(), "Disconnected link at mixed rim");
            junctions.touching += usize::from(edges.len() > 2);
            junctions.multiple += usize::from(branches > 1);
        }
        for (i, other) in partners(&edges, assignments)?.into_iter().enumerate() {
            turns.insert((v, edges[i].0), edges[other]);
        }
    }

    let mut rims = vec![];
    while let Some((&start, _)) = turns.first_key_value() {
        let mut ring = vec![];
        let mut visited = BTreeSet::new();
        let mut owners = BTreeSet::new();
        let (mut v, mut prev) = start;
        loop {
            ensure!(visited.insert(v), "Self-touching rim");
            let (next, sheet) = turns.remove(&(v, prev)).context("Broken rim")?;
            turns
                .remove(&(v, next))
                .context("Missing reverse rim turn")?;
            ring.push(v);
            owners.insert(sheet);
            (v, prev) = (next, v);
            if (v, prev) == start {
                break;
            }
        }
        ensure!(ring.len() >= 3, "Empty mixed rim");
        rims.push((owners.into_iter().collect(), ring));
    }
    Ok(rims)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn touching_rims_require_the_same_matching_in_every_assignment() {
        let rays = [(5, 0), (6, 1), (7, 2), (8, 3)];
        let a = vec![1, 0, 0, 1];
        let b = vec![0, 1, 1, 0];
        assert_eq!(partners(&rays, &[a.clone(), b]).unwrap(), [3, 2, 1, 0]);
        for other in [vec![0, 1, 0, 1], vec![1, 1, 1, 1], vec![0, 0, 1, 2]] {
            assert!(partners(&rays, &[a.clone(), other]).is_err());
        }
        assert!(partners(&rays, &[]).is_err());
        assert!(partners(&rays[..3], &[a]).is_err());
    }
}
