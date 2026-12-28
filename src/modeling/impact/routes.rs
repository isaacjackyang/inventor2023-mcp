//! Enumerate indirect paths, including those hidden by a direct material edge.
//! A paged graph can have exponentially many paths. Keep shortest paths in
//! items even if the bounded enumeration hits its work or output limit.
use super::*;

fn walk(
    links: &Links,
    root: usize,
    page: &BTreeSet<usize>,
    upstream: bool,
    context: &mut BTreeSet<usize>,
) -> Value {
    let mut next = BTreeMap::<usize, Vec<usize>>::new();
    let mut prior = BTreeMap::<usize, Vec<usize>>::new();
    for &(u, v) in links.keys() {
        let (from, to) = if upstream { (v, u) } else { (u, v) };
        next.entry(from).or_default().push(to);
        prior.entry(to).or_default().push(from);
    }
    // Skip branches which cannot reach a requested endpoint without revisiting the root.
    let mut useful = page.clone();
    let mut queue = VecDeque::from_iter(page.iter().copied());
    while let Some(id) = queue.pop_front() {
        for &pred in prior.get(&id).into_iter().flatten() {
            if pred != root && useful.insert(pred) {
                queue.push_back(pred);
            }
        }
    }
    let mut stack = vec![(root, 0)];
    let mut active = BTreeSet::from([root]);
    let mut rows = Vec::<Vec<usize>>::new();
    let mut visits = 0;
    let mut ids = 0;
    let mut loops = 0;
    while let Some((id, slot)) = stack.last_mut() {
        let Some(&child) = next.get(id).and_then(|n| n.get(*slot)) else {
            active.remove(id);
            stack.pop();
            continue;
        };
        *slot += 1;
        visits += 1;
        if visits > 32768 {
            break;
        }
        if active.contains(&child) {
            loops += 1;
            continue;
        }
        if !useful.contains(&child) {
            continue;
        }
        active.insert(child);
        stack.push((child, 0));
        if stack.len() >= 3 && page.contains(&child) {
            ids += stack.len();
            if rows.len() >= 256 || ids > 4096 {
                break;
            }
            context.extend(stack.iter().map(|(id, _)| *id));
            let mut row: Vec<_> = stack.iter().map(|(id, _)| id + 1).collect();
            if upstream {
                row.reverse();
            }
            rows.push(row);
        }
    }
    json!({"paths":rows,"truncated":!stack.is_empty(),"cycle_edges_skipped":loops})
}

pub(super) fn alternatives(
    links: &Links,
    root: usize,
    page: &[usize],
    context: &mut BTreeSet<usize>,
) -> Value {
    let ids = BTreeSet::from_iter(page.iter().copied());
    json!({"upstream":walk(links,root,&ids,true,context),"downstream":walk(links,root,&ids,false,context)})
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn all_paths_survive_shortcuts_pagination_and_cycles() {
        let mut links = Links::new();
        for (a, b) in [(0, 1), (1, 3), (0, 2), (2, 3), (0, 3), (3, 0), (2, 4)] {
            connect_nodes(&mut links, a, b, "fixture");
        }
        let mut context = BTreeSet::new();
        let a = alternatives(&links, 0, &[3], &mut context);
        assert_eq!(a["downstream"]["paths"], json!([[1, 2, 4], [1, 3, 4]]));
        assert_eq!(a["downstream"]["truncated"], false);
        assert_eq!(context, BTreeSet::from([0, 1, 2, 3]));
        let b = alternatives(&links, 3, &[0], &mut context);
        assert_eq!(b["upstream"]["paths"], a["downstream"]["paths"]);
        assert_eq!(b["upstream"]["cycle_edges_skipped"], 3);
        assert_eq!(b["downstream"]["paths"], json!([]));
    }

    #[test]
    fn stop_exponential_walk_but_keep_shortest_and_all_emitted_labels() {
        let mut links = Links::new();
        for a in 0..15 {
            for b in a + 1..=15 {
                connect_nodes(&mut links, a, b, "fixture");
            }
        }
        let mut context = BTreeSet::new();
        let report = alternatives(&links, 0, &[15], &mut context);
        assert_eq!(report["downstream"]["truncated"], true);
        assert_eq!(paths(&links, 0, false)[&15], vec![0, 15]);
        let rows = report["downstream"]["paths"].as_array().unwrap();
        assert_eq!(rows.len(), 256);
        for row in rows {
            assert!(
                row.as_array()
                    .unwrap()
                    .iter()
                    .all(|id| context.contains(&(id.as_u64().unwrap() as usize - 1)))
            );
        }
    }
}
