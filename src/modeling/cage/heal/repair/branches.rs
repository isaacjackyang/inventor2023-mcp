//! Determine whether branch incidences imply a *unique* orientable
//! partition of the sheets. Neither face order, geometry nor prospective
//! caps choose between candidate assignments. Independent geometric and
//! vertex-link checks are still required for each resulting component.
use std::collections::BTreeMap;

type Side = (usize, bool);
const LIMIT: usize = 12_000_000;
const DEPTH: usize = 48;
const AMBIGUOUS: &str = "Ambiguous branch: multiple consistent sheet pairings";
const IMPOSSIBLE: &str = "Ambiguous branch: no consistent two-sided assignment";
const EXHAUSTED: &str = "Branch search limit reached before uniqueness was proved";

#[derive(Clone)]
struct Sheets {
    // Reverse traversal of a sheet iff the xor along its path to the
    // representative is true. When joining two sheets their directions
    // around this particular edge must become opposites.
    parent: Vec<Side>,
}
impl Sheets {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).map(|i| (i, false)).collect(),
        }
    }
    fn normalize(&mut self, (i, sense): Side) -> Side {
        let mut root = i;
        let mut reverse = false;
        while self.parent[root].0 != root {
            reverse ^= self.parent[root].1;
            root = self.parent[root].0;
        }
        let mut j = i;
        let mut remaining = reverse;
        while j != root {
            let (next, edge) = self.parent[j];
            self.parent[j] = (root, remaining);
            j = next;
            remaining ^= edge;
        }
        (root, sense ^ reverse)
    }
    fn join(&mut self, (a, x): Side, (b, y): Side) {
        // Both inputs are distinct representatives from the current row.
        self.parent[a.max(b)] = (a.min(b), x == y);
    }
    fn labels(&mut self) -> Vec<usize> {
        let mut dense = BTreeMap::new();
        (0..self.parent.len())
            .map(|i| {
                let rep = self.normalize((i, false)).0;
                let next = dense.len();
                *dense.entry(rep).or_insert(next)
            })
            .collect()
    }
    // A region touching an edge twice is complete at that edge, even if
    // other edges could otherwise connect it to another incident region.
    fn singletons(&mut self, row: &[Side]) -> Option<Vec<Side>> {
        let mut active = BTreeMap::new();
        for &side in row {
            let (i, sense) = self.normalize(side);
            if let Some(first) = active.insert(i, Some(sense)) {
                if first? == sense {
                    return None;
                }
                active.insert(i, None);
            }
        }
        Some(
            active
                .into_iter()
                .filter_map(|(i, s)| s.map(|v| (i, v)))
                .collect(),
        )
    }
}
struct Search<'a> {
    rows: &'a [Vec<Side>],
    budget: usize,
    answers: Vec<Vec<usize>>,
    cap: usize,
}
impl Search<'_> {
    fn charge(&mut self, n: usize) -> Result<(), &'static str> {
        self.budget = self.budget.checked_sub(n).ok_or(EXHAUSTED)?;
        Ok(())
    }
    // The same two representatives must require the same relative flip
    // wherever they meet. A completed pair on another edge contributes
    // both senses, ruling out any additional partner there.
    fn prune(&mut self, sheets: &mut Sheets, options: &mut Vec<Side>) -> Result<(), &'static str> {
        let (pivot, sense) = options[0];
        let mut partners = BTreeMap::from_iter(options.drain(1..));
        for row in self.rows {
            self.charge(row.len())?;
            let sides: Vec<_> = row.iter().map(|&s| sheets.normalize(s)).collect();
            for &(_, x) in sides.iter().filter(|s| s.0 == pivot) {
                self.charge(sides.len())?;
                for &(id, y) in &sides {
                    if partners.get(&id).is_some_and(|&d| (sense ^ d) != (x ^ y)) {
                        partners.remove(&id);
                    }
                }
            }
        }
        options.extend(partners);
        Ok(())
    }
    fn visit(&mut self, mut sheets: Sheets, depth: usize) -> Result<(), &'static str> {
        if depth > DEPTH {
            return Err(EXHAUSTED);
        }
        let choices = loop {
            let mut changed = false;
            let mut smallest: Option<Vec<Side>> = None;
            for row in self.rows {
                self.charge(row.len())?;
                let Some(left) = sheets.singletons(row) else {
                    return Ok(());
                };
                match left.as_slice() {
                    [] => {}
                    [a, b] => {
                        sheets.join(*a, *b);
                        changed = true;
                    }
                    _ if smallest.as_ref().is_none_or(|s| left.len() < s.len()) => {
                        smallest = Some(left)
                    }
                    _ => {}
                }
            }
            // A forced join can invalidate decisions made for any other
            // branch. Only branch recursively after a stable full sweep.
            if changed {
                continue;
            }
            let Some(mut options) = smallest else {
                break None;
            };
            if self.rows.len() > 1 {
                self.prune(&mut sheets, &mut options)?;
            }
            match options.as_slice() {
                [_] => return Ok(()),
                [a, b] => sheets.join(*a, *b),
                _ => break Some(options),
            }
        };
        if let Some(options) = choices {
            for &other in &options[1..] {
                self.charge(sheets.parent.len())?;
                let mut next = sheets.clone();
                next.join(options[0], other);
                self.visit(next, depth + 1)?;
            }
        } else {
            let labels = sheets.labels();
            if !self.answers.contains(&labels) {
                if self.answers.len() == self.cap {
                    return Err(if self.cap == 1 {
                        AMBIGUOUS
                    } else {
                        "More than 256 branch assignments. Supply region_faces"
                    });
                }
                self.answers.push(labels);
            }
        }
        Ok(())
    }
}
fn enumerate(
    count: usize,
    rows: &[Vec<Side>],
    cap: usize,
) -> Result<Vec<Vec<usize>>, &'static str> {
    if count == 0
        || count > 8192
        || rows.len() > 6144
        || rows.iter().any(|row| {
            !(4..=128).contains(&row.len())
                || !row.len().is_multiple_of(2)
                || row.iter().any(|&(owner, _)| owner >= count)
        })
    {
        return Err(IMPOSSIBLE);
    }
    let mut search = Search {
        rows,
        budget: LIMIT,
        answers: Vec::new(),
        cap,
    };
    search.visit(Sheets::new(count), 0)?;
    if search.answers.is_empty() {
        return Err(IMPOSSIBLE);
    }
    Ok(search.answers)
}
pub(super) fn resolve(count: usize, rows: &[Vec<Side>]) -> Result<Vec<usize>, &'static str> {
    enumerate(count, rows, 1)?.pop().ok_or(IMPOSSIBLE)
}

// Exhaust the same parity search before considering the geometry of
// any solution. Truncating at the budget is never proof of uniqueness.
pub(super) fn alternatives(
    count: usize,
    rows: &[Vec<Side>],
) -> Result<Vec<Vec<usize>>, &'static str> {
    enumerate(count, rows, 256)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn unique_chains_join_only_sheets_missing_a_partner() {
        let first = vec![(0, true), (1, false), (2, false), (2, true)];
        let second = vec![(0, true), (1, false), (3, true), (4, true)];
        for rows in [vec![first.clone(), second.clone()], vec![second, first]] {
            assert_eq!(resolve(6, &rows).unwrap(), [0, 0, 1, 2, 2, 3]);
        }
    }
    #[test]
    fn global_parity_can_prove_a_unique_assignment_without_single_edge_forcing() {
        let lo = vec![(0, false), (1, false), (2, false), (3, false)];
        let hi = vec![(0, false), (1, false), (2, true), (3, true)];
        assert_eq!(resolve(4, std::slice::from_ref(&lo)), Err(AMBIGUOUS));
        assert_eq!(resolve(4, &[lo.clone(), hi.clone()]).unwrap(), [0, 0, 1, 1]);
        let conflict = vec![(0, true), (1, false), (2, true), (3, false)];
        assert_eq!(resolve(4, &[lo, hi, conflict]), Err(IMPOSSIBLE));
    }
    #[test]
    fn cross_edge_parity_forces_49_joins_without_spending_branch_depth() {
        let mut rows = Vec::new();
        let mut labels = vec![0];
        for i in 0..49 {
            let a = 3 * i + 1;
            for sense in [false, true] {
                rows.push(vec![(0, false), (a, false), (a + 1, sense), (a + 2, sense)]);
            }
            labels.extend([0, i + 1, i + 1]);
        }
        assert_eq!(resolve(148, &rows).unwrap(), labels);
        rows.reverse();
        assert_eq!(resolve(148, &rows).unwrap(), labels);
        rows.pop();
        assert_eq!(resolve(148, &rows), Err(AMBIGUOUS));
    }
    #[test]
    fn no_pairing_by_angle_order_or_failure_of_the_search_budget() {
        assert!(resolve(3, &[vec![(0, true), (1, false), (2, true)]]).is_err());
        assert!(resolve(4, &[vec![(0, true), (0, false), (0, true), (1, true)]]).is_err());
        assert!(resolve(2, &[vec![(0, true), (0, false), (1, true), (1, true)]]).is_err());
        assert!(resolve(2, &[vec![(0, true), (0, false), (1, true), (2, true)]]).is_err());
        assert!(resolve(0, &[]).is_err());
        assert!(resolve(8193, &[]).is_err());
        assert!(resolve(129, &[vec![(0, true); 130]]).is_err());
        let rows = vec![vec![(0, false), (1, false), (2, false), (3, false)]];
        // First possible assignment is not proof of uniqueness.
        let mut search = Search {
            rows: &rows,
            budget: 16,
            answers: Vec::new(),
            cap: 1,
        };
        assert_eq!(search.visit(Sheets::new(4), 0), Err(EXHAUSTED));
        assert_eq!(search.answers.len(), 1);
        // Even a forced cross-edge assignment must pay for its parity checks.
        let rows = [
            rows[0].clone(),
            vec![(0, false), (1, false), (2, true), (3, true)],
        ];
        let mut search = Search {
            rows: &rows,
            budget: 24, // Enough for the three ordinary sweeps alone.
            answers: Vec::new(),
            cap: 1,
        };
        assert_eq!(search.visit(Sheets::new(4), 0), Err(EXHAUSTED));
        assert!(search.answers.is_empty());
    }
    #[test]
    fn all_pairings_or_fail_without_a_partial_result() {
        for (n, total) in [(4, 3), (6, 15), (8, 105)] {
            let row = (0..n).map(|k| (k, k % 2 == 0)).collect::<Vec<_>>();
            let all = alternatives(n, &[row]).unwrap();
            assert_eq!(all.len(), total);
            for v in all {
                assert!(v.iter().all(|k| v.iter().filter(|&j| j == k).count() == 2));
            }
        }
        let row = (0..10).map(|k| (k, false)).collect::<Vec<_>>();
        assert!(alternatives(10, &[row]).is_err());
    }
    // Independent oracle: enumerate dense set partitions and all possible
    // winding assignments. Reject any union unsupported by branch adjacency.
    fn valid(labels: &[usize], rows: &[Vec<Side>]) -> bool {
        let mut links = vec![vec![]; labels.len()];
        let mut pairs = vec![];
        for row in rows {
            let mut bins = vec![vec![]; labels.len()];
            for &(id, d) in row {
                bins[labels[id]].push((id, d));
            }
            for group in bins {
                if group.is_empty() {
                    continue;
                }
                let &[(a, d), (b, t)] = group.as_slice() else {
                    return false;
                };
                links[a].push(b);
                links[b].push(a);
                pairs.push((a, d, b, t));
            }
        }
        for (root, &part) in labels.iter().enumerate() {
            let mut seen = vec![false; labels.len()];
            let mut stack = vec![root];
            while let Some(i) = stack.pop() {
                if !seen[i] {
                    seen[i] = true;
                    stack.extend(links[i].iter().copied());
                }
            }
            if labels
                .iter()
                .enumerate()
                .any(|(i, &v)| seen[i] != (v == part))
            {
                return false;
            }
        }
        (0usize..1 << labels.len()).any(|bits| {
            pairs
                .iter()
                .all(|&(i, d, j, t)| (d ^ (bits >> i & 1 == 1)) != (t ^ (bits >> j & 1 == 1)))
        })
    }
    fn list(labels: &mut Vec<usize>, n: usize, into: &mut Vec<Vec<usize>>) {
        if labels.len() == n {
            into.push(labels.clone());
            return;
        }
        for i in 0..=*labels.iter().max().unwrap() + 1 {
            labels.push(i);
            list(labels, n, into);
            labels.pop();
        }
    }
    #[test]
    fn agrees_with_exhaustive_set_partitions_and_orientation_oracle() {
        let mut x = 0x32d4_a945_u32;
        let mut next = || {
            x = x.wrapping_mul(1664525).wrapping_add(1013904223);
            (x >> 5) as usize
        };
        let mut counts = [0; 3];
        for n in 3..=6 {
            let mut groups = vec![];
            list(&mut vec![0], n, &mut groups);
            for _ in 0..256 {
                let rows = (0..=next() % 3)
                    .map(|_| {
                        (0..4 + 2 * (next() % 2))
                            .map(|_| (next() % n, next() % 2 == 1))
                            .collect::<Vec<_>>()
                    })
                    .collect::<Vec<_>>();
                let possible: Vec<_> = groups
                    .iter()
                    .filter(|labels| valid(labels, &rows))
                    .take(2)
                    .collect();
                counts[possible.len()] += 1;
                let expected = match possible.as_slice() {
                    [] => Err(IMPOSSIBLE),
                    [v] => Ok((*v).clone()),
                    _ => Err(AMBIGUOUS),
                };
                assert_eq!(resolve(n, &rows), expected, "{rows:?}");
            }
        }
        assert!(counts.iter().all(|&c| c > 0), "{counts:?}");
    }
}
