//! Join only entire, coincident free edges belonging to different bases.
//! IDs are one-based so the same numbering can be used in a review.
use std::collections::BTreeSet;

#[derive(Clone, Debug, Eq, PartialEq)]
pub(super) struct Pairing {
    pub seams: Vec<[i32; 2]>,
    pub remaining: Vec<i32>,
}

/// Input is the complete set of free edges, in network ID order. The caller
/// must reject unresolved comparisons before passing the coincidence groups.
/// A shared point without a paired curve is not an adjacency.
pub(super) fn pairing<'a>(
    bases: usize,
    owners: &[usize],
    groups: impl IntoIterator<Item = &'a [i32]>,
) -> Result<Pairing, &'static str> {
    if !(2..=64).contains(&bases) || owners.len() > 512 {
        return Err("Use 2 to 64 sheets with at most 512 free edges");
    }
    if owners.iter().any(|&id| !(1..=bases).contains(&id)) {
        return Err("Unknown source sheet");
    }
    let mut used = BTreeSet::new();
    let mut contact = vec![BTreeSet::<usize>::new(); bases];
    let mut seams = Vec::new();
    for group in groups {
        let &[a, b] = group else {
            return Err("A seam must involve exactly two edges");
        };
        for id in [a, b] {
            if id < 1 || id as usize > owners.len() || !used.insert(id) {
                return Err("Unknown or repeated seam edge");
            }
        }
        let u = owners[a as usize - 1] - 1;
        let v = owners[b as usize - 1] - 1;
        if u == v {
            return Err("Cannot join a sheet to itself");
        }
        contact[u].insert(v);
        contact[v].insert(u);
        seams.push([a.min(b), a.max(b)]);
    }
    let mut stack = vec![0];
    let mut visited = BTreeSet::new();
    while let Some(u) = stack.pop() {
        if visited.insert(u) {
            stack.extend(contact[u].iter().copied());
        }
    }
    if visited.len() != bases {
        return Err("Every sheet must belong to one connected seam network");
    }
    seams.sort_unstable();
    let remaining = (1..=owners.len() as i32)
        .filter(|i| !used.contains(i))
        .collect();
    Ok(Pairing { seams, remaining })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn paired(bases: usize, owners: &[usize], groups: &[&[i32]]) -> Result<Pairing, &'static str> {
        pairing(bases, owners, groups.iter().copied())
    }
    #[test]
    fn side_walls_then_closed_box() {
        let mut owners = Vec::new();
        for i in 1..=6 {
            owners.extend([i; 4]);
        }
        let mut seams: Vec<&[i32]> = vec![&[8, 9], &[12, 13], &[1, 16], &[5, 4]];
        let walls = paired(4, &owners[..16], &seams).unwrap();
        assert_eq!(walls.seams, [[1, 16], [4, 5], [8, 9], [12, 13]]);
        assert_eq!(walls.remaining, [2, 3, 6, 7, 10, 11, 14, 15]);
        for (k, &i) in walls.remaining.iter().enumerate() {
            assert_eq!(owners[i as usize - 1], k / 2 + 1);
        }
        seams.extend([
            &[2, 17][..],
            &[6, 18],
            &[10, 19],
            &[14, 20],
            &[3, 21],
            &[7, 22],
            &[11, 23],
            &[15, 24],
        ]);
        let closed = paired(6, &owners, &seams).unwrap();
        assert!(closed.remaining.is_empty());
        assert_eq!(closed.seams.len(), 12);
        seams.reverse();
        assert_eq!(paired(6, &owners, &seams).unwrap(), closed);
    }
    #[test]
    fn disconnected_and_branch_are_not_caps() {
        assert!(paired(4, &[1, 2, 3, 4], &[&[1, 2], &[3, 4]]).is_err());
        assert!(paired(3, &[1, 2, 3], &[&[1, 2, 3]]).is_err());
        assert!(paired(3, &[1, 2], &[&[1, 2]]).is_err());
        assert!(paired(2, &[1, 1, 2, 2], &[&[1, 2], &[3, 4]]).is_err());
        assert!(paired(2, &[1, 1, 2, 2], &[&[1, 4], &[1, 3]]).is_err());
    }
    #[test]
    fn circular_side_and_annular_bottom() {
        let ring = paired(3, &[1, 1, 2, 2, 3, 3], &[&[1, 5], &[6, 4]]).unwrap();
        assert_eq!(ring.remaining, [2, 3]);
        let cap = paired(2, &[1, 1, 2], &[&[1, 3]]).unwrap();
        assert_eq!(cap.remaining, [2]);
    }
    #[test]
    fn bad_addresses_fail_before_indexing() {
        for bad in [i32::MIN, -1, 0, 3, i32::MAX] {
            assert!(paired(2, &[1, 2], &[&[bad, 2]]).is_err());
        }
        for bad in [0, 3, usize::MAX] {
            assert!(paired(2, &[1, bad], &[&[1, 2]]).is_err());
        }
        for bad in [0, 1, 65, usize::MAX] {
            assert!(paired(bad, &[], &[]).is_err());
        }
        assert!(paired(2, &[1; 513], &[]).is_err());
        assert!(paired(2, &[1, 2], &[&[1, 1]]).is_err());
    }
}
