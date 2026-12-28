//! Find a uniform intermediate basis whose surviving point objects can
//! carry every grounded vertex through the requested cubic refinement.
use super::*;

pub(super) struct Plan {
    // One-based indices, highest first, valid at the time of each delete.
    pub deletes: Vec<usize>,
    pub insertions: Vec<f64>,
}

// A single cubic insertion replaces the blended controls. Track only
// indices copied unchanged into the new polygon. COM identity is checked
// independently after each actual edit, even for these copies.
fn survivors(count: usize, mut knots: Vec<f64>, insert: &[f64]) -> Option<Vec<Option<usize>>> {
    let mut ids: Vec<Option<usize>> = (0..count).map(Some).collect();
    for &v in insert {
        let end = knots.partition_point(|t| *t <= v);
        let start = knots.partition_point(|t| *t < v);
        if end - start >= 3 {
            return None;
        }
        let first = end - 3;
        let next = start - 1;
        // Span k=end-1, multiplicity s=end-start. Keep through k-3
        // on the left and from k-s on the right.
        ids.splice(first..next, std::iter::repeat_n(None, next + 1 - first));
        knots.insert(end, v);
    }
    let mut slots = vec![None; count];
    for (pos, id) in ids.into_iter().enumerate() {
        if let Some(i) = id {
            slots[i] = Some(pos);
        }
    }
    Some(slots)
}

// Prefix reachability. An original free control may be dropped or retained.
// A protected control must survive in order at its original coordinates.
// A greedy match is insufficient when nonadjacent controls coincide.
fn align<const N: usize>(
    source: &[[f64; N]],
    target: &[[f64; N]],
    held: &[bool],
    slots: &[Option<usize>],
) -> Option<Vec<usize>> {
    let (n, m) = (source.len(), slots.len());
    let mut reach = vec![vec![false; m + 1]; n + 1];
    reach[0][0] = true;
    let allowed = |i: usize, j: usize| {
        !held[i]
            || slots[j].is_some_and(|k| {
                source[i]
                    .iter()
                    .zip(target[k])
                    .map(|(a, b)| (a - b).powi(2))
                    .sum::<f64>()
                    <= 1e-16
            })
    };
    for i in 0..n {
        for j in 0..=i.min(m) {
            if !reach[i][j] {
                continue;
            }
            if !held[i] {
                reach[i + 1][j] = true;
            }
            if j < m && allowed(i, j) {
                reach[i + 1][j + 1] = true;
            }
        }
    }
    if !reach[n][m] {
        return None;
    }
    let mut j = m;
    let mut deletes = Vec::new();
    for i in (0..n).rev() {
        if j > 0 && reach[i][j - 1] && allowed(i, j - 1) {
            j -= 1;
        } else {
            deletes.push(i + 1);
        }
    }
    Some(deletes)
}

fn normalized<const N: usize>(c: &Curve<N>) -> Vec<f64> {
    let (a, b) = c.domain();
    c.knots.iter().map(|u| (u - a) / (b - a)).collect()
}
pub(super) fn plan<const N: usize>(
    src: &Curve<N>,
    to: &Curve<N>,
    held: &[bool],
    reset: bool,
) -> Result<Plan> {
    ensure!(
        src.order == 4
            && to.order == 4
            && held.len() == src.count()
            && held[0]
            && held[src.count() - 1],
        "Invalid cubic point inventory"
    );
    let target = normalized(to);
    let max = if reset {
        to.count().min(src.count() - 1)
    } else {
        src.count()
    };
    let min = if reset {
        4.max(src.count().saturating_sub(32))
    } else {
        max
    };
    // Prefer the largest feasible retained net. When the knot set grows
    // without removal, no reset occurs and only the original basis is legal.
    for m in (min..=max).rev() {
        let base = if reset {
            let mut uniform = vec![0.; 4];
            uniform.extend((1..m - 3).map(|i| i as f64 / (m - 3) as f64));
            uniform.extend([1.; 4]);
            uniform
        } else {
            normalized(src)
        };
        let mut insert = vec![];
        let mut matched = 0;
        for &t in &target[4..to.count()] {
            if matched < m - 4 && (t - base[4 + matched]).abs() < 1e-12 {
                matched += 1;
            } else {
                insert.push(t);
            }
        }
        if matched != m - 4 || insert.len() > 32 {
            continue;
        }
        if let Some(slots) = survivors(m, base, &insert)
            && let Some(deletes) = align(&src.poles, &to.poles, held, &slots)
        {
            return Ok(Plan {
                deletes,
                insertions: insert,
            });
        }
    }
    bail!("No compatible knot sequence preserves every grounded control at its original position")
}

pub(super) fn check_state(s: &State, spatial: bool) -> Result<()> {
    let expected = if spatial { 83965952 } else { 83901952 };
    for id in s.protected.keys() {
        let p = &s.vertices[id];
        if p.links["endpoint"] == true {
            continue;
        }
        let bindings = p.links["constraints"]
            .as_array()
            .context("Missing control bindings")?;
        ensure!(
            p.links["reference"] == false
                && p.links["attached"] == json!([])
                && bindings.len() == 1,
            "Interior controls may only have one ground constraint and no shared geometry"
        );
        let (rule, _) = s
            .constraints
            .get(bindings[0].as_str().context("Invalid ground key")?)
            .context("Missing ground")?;
        ensure!(
            rule.int("Type")? == expected && rule.obj("Entity")?.same(&p.point)?,
            "Only direct control point grounds are supported"
        );
    }
    Ok(())
}
pub(super) fn verify(before: &State, after: &State) -> Result<()> {
    ensure!(
        before.protected.keys().eq(after.protected.keys())
            && before.constraints.keys().eq(after.constraints.keys()),
        "Protected controls or constraints changed"
    );
    for (id, (rule, signature)) in &before.constraints {
        let (other, now) = &after.constraints[id];
        ensure!(
            rule.same(other)? && signature == now,
            "Ground or attachment replaced"
        );
    }
    for id in before.protected.keys() {
        let (a, b) = (&before.vertices[id], &after.vertices[id]);
        ensure!(
            a.point.same(&b.point)?
                && a.links == b.links
                && distance(a.location, b.location) < 1e-6,
            "Protected control moved or was rebound"
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn preserve_across_uniform_reduction_and_reinsertion() -> Result<()> {
        let base = Curve::expand(
            4,
            &[[0., 0.], [0., 20.], [40., 20.], [40., 0.]],
            &[1., 1., 1., 1., 2., 2., 2., 2.],
            None,
            false,
        )?
        .inserted(1.5)?;
        let curve = base.inserted(1.75)?;
        let held = [true, true, false, false, false, true];
        let reduced = plan(&curve, &base, &held, true)?;
        assert_eq!(reduced.deletes.len(), 1);
        assert!((3..=5).contains(&reduced.deletes[0]));
        assert!(reduced.insertions.is_empty());
        let mut target = curve.clone();
        target.knots[5] = 1.625;
        let moved = plan(&curve, &target, &held, true)?;
        assert_eq!(moved.insertions, [0.625]);
        assert_eq!(moved.deletes, reduced.deletes);
        assert!(
            plan(
                &curve,
                &target,
                &[true, false, true, false, false, true],
                true
            )
            .is_err()
        );
        target.poles[1][1] += 0.01;
        assert!(plan(&curve, &target, &held, true).is_err());
        assert!(
            plan(
                &base,
                &base.inserted(1.25)?,
                &[true, true, false, false, true],
                false
            )
            .is_err()
        );
        Ok(())
    }
    #[test]
    fn long_uniform_net_needs_only_one_deletion() -> Result<()> {
        let poles = (0..36)
            .map(|i| [i as f64, (i % 2) as f64])
            .collect::<Vec<_>>();
        let mut knots = vec![0.; 4];
        knots.extend((1..33).map(|i| i as f64 / 33.));
        knots.extend([1.; 4]);
        let target = Curve::expand(4, &poles, &knots, None, false)?;
        let source = target.inserted(0.99)?;
        let mut held = [false; 37];
        for i in [0, 1, 36] {
            held[i] = true;
        }
        let step = plan(&source, &target, &held, true)?;
        assert_eq!(step.deletes.len(), 1);
        assert!(step.insertions.is_empty());
        Ok(())
    }
    #[test]
    fn keep_two_interior_anchors() {
        let p = [
            [0., 0.],
            [0., 1.],
            [1., 2.],
            [0., 1.],
            [1., 3.],
            [4., 2.],
            [5., 0.],
        ];
        let t = [p[0], p[1], p[4], p[5], p[6]];
        let slots = [Some(0), Some(1), Some(2), Some(3), Some(4)];
        assert_eq!(
            align(
                &p,
                &t,
                &[true, false, false, true, true, false, true],
                &slots
            ),
            Some(vec![3, 2])
        );
    }
}
