//! Reviewed ownership never guesses which two faces should meet at a
//! singular edge. Native solids remain single-shell operands.
use super::*;

pub(super) fn assign(
    soup: &Soup,
    components: &[usize],
    groups: &[Vec<usize>],
) -> Result<Vec<usize>> {
    let mut owner = BTreeMap::new();
    for (id, group) in groups.iter().enumerate() {
        for &face in group {
            ensure!(
                owner.insert(face, id).is_none(),
                "Repeated source face {face}"
            );
        }
    }
    ensure!(
        owner.len() == soup.originals.len(),
        "Assign every surviving source face exactly once"
    );
    let mut sheets = BTreeMap::new();
    soup.originals
        .iter()
        .zip(components)
        .map(|(&face, &sheet)| {
            let id = *owner
                .get(&face)
                .with_context(|| format!("Missing surviving source face {face}"))?;
            ensure!(
                *sheets.entry(sheet).or_insert(id) == id,
                "Cannot split a sheet across a regular edge"
            );
            Ok(id)
        })
        .collect()
}

// Contact at a single point, or along a shared edge, is legal for
// independent regions. It cannot define a regular interior cavity.
fn separated(a: &Mesh, b: &Mesh, budget: &mut usize) -> Result<()> {
    const CLEARANCE: f64 = 8. * EPS;
    if (0..3).any(|i| a.max[i] + CLEARANCE < b.min[i] || b.max[i] + CLEARANCE < a.min[i]) {
        return Ok(());
    }
    *budget = budget
        .checked_sub(a.triangles.len() * b.triangles.len())
        .context("Too many cavity separation tests")?;
    for t in &a.triangles {
        let p = t.map(|k| a.cage.v[k]);
        let ranges = [0, 1, 2].map(|i| bounds(&p, i));
        for other in &b.triangles {
            let q = other.map(|k| b.cage.v[k]);
            if (0..3).any(|i| {
                let (lo, hi) = bounds(&q, i);
                hi + CLEARANCE < ranges[i].0 || lo > ranges[i].1 + CLEARANCE
            }) {
                continue;
            }
            let gap = Closest::find(p, q).d;
            ensure!(
                gap.is_finite() && gap > CLEARANCE,
                "Void interpretation requires strictly separated boundaries"
            );
        }
    }
    Ok(())
}

// Classify every facet in both directions. A closed shell cannot
// straddle another shell without contact. Keep repeated winding checks
// to catch inconsistent orientations or near-singular data.
fn contains(outer: &Mesh, inner: &Mesh) -> Result<bool> {
    if (0..3).any(|i| outer.max[i] < inner.min[i] || inner.max[i] < outer.min[i]) {
        return Ok(false);
    }
    let mut state = None;
    for face in &inner.triangles {
        let p = avg(face.iter().map(|&k| inner.cage.v[k]));
        let mut angle = 0.;
        for t in &outer.triangles {
            let [u, v, w] = t.map(|k| sub(outer.cage.v[k], p));
            let (x, y, z) = (norm(u), norm(v), norm(w));
            angle += dot(u, cross(v, w))
                .atan2(x * y * z + dot(u, v) * z + dot(u, w) * y + dot(v, w) * x);
        }
        let n = (angle / TAU).abs();
        ensure!(
            n < 1e-5 || (n - 1.).abs() < 1e-5,
            "Uncertain cavity winding"
        );
        let inside = n > 0.5;
        ensure!(
            *state.get_or_insert(inside) == inside,
            "Inconsistent shell containment"
        );
    }
    let inside = state.context("Empty shell")?;
    if inside {
        ensure!(
            outer.volume > inner.volume
                && (0..3).all(|i| outer.min[i] < inner.min[i] && inner.max[i] < outer.max[i]),
            "Inconsistent cavity bounds or volume"
        );
    }
    Ok(inside)
}

pub(super) fn material(shells: &[Mesh], branch_roots: &BTreeSet<usize>) -> Result<Value> {
    let mut parents = vec![BTreeSet::new(); shells.len()];
    let mut budget = 4_000_000;
    for (i, a) in shells.iter().enumerate() {
        for (j, b) in shells.iter().enumerate().take(i) {
            // Only pairs independently proved disjoint in the branch
            // search and again on the reconstructed shells may touch.
            // A second pass checks that touching solids share a parent chain.
            if branch_roots.contains(&i) && branch_roots.contains(&j) {
                continue;
            }
            separated(a, b, &mut budget)?;
            if contains(a, b)? {
                parents[j].insert(i);
            }
            if contains(b, a)? {
                parents[i].insert(j);
            }
        }
    }
    // An inferred branch may be a material island in an isolated void.
    // Never treat it as a touching cutter. Contacts are permissible only
    // between material siblings whose entire containment chains agree.
    let mut islands = Vec::new();
    for &i in branch_roots {
        ensure!(
            parents[i].len().is_multiple_of(2),
            "Touching branch shells must be material, never cavity boundaries"
        );
        if !parents[i].is_empty() {
            islands.push(i + 1);
        }
        for &j in branch_roots.range(..i) {
            if parents[i] != parents[j] {
                separated(&shells[i], &shells[j], &mut budget)
                    .context("Branches in different enclosures must remain separate")?;
            }
        }
    }
    ensure!(
        branch_roots.is_empty()
            || !islands.is_empty()
            || parents.iter().any(|set| !set.is_disjoint(branch_roots)),
        "Expected a strictly enclosed cavity inside or surrounding a branch solid"
    );
    let mut tree = vec![];
    let mut children = vec![vec![]; shells.len()];
    for (i, ancestors) in parents.iter().enumerate() {
        let depth = ancestors.len();
        let direct = ancestors.iter().copied().max_by_key(|&k| parents[k].len());
        if let Some(parent) = direct {
            ensure!(
                parents[parent].len() + 1 == depth && parents[parent].is_subset(ancestors),
                "Non-laminar shells"
            );
            children[parent].push(i + 1);
        }
        tree.push(json!({"region":i+1,"parent":direct.map(|k|k+1),"depth":depth,"role":if depth.is_multiple_of(2){"material"}else{"void"}}));
    }
    let mut bodies = vec![];
    let mut total = 0.;
    for (i, shell) in shells.iter().enumerate() {
        if !parents[i].len().is_multiple_of(2) {
            continue;
        }
        let cuts = &children[i];
        let volume = shell.volume - cuts.iter().map(|&j| shells[j - 1].volume).sum::<f64>();
        let area = shell.area + cuts.iter().map(|&j| shells[j - 1].area).sum::<f64>();
        ensure!(
            volume.is_finite() && volume > shell.volume * 1e-10 && area.is_finite(),
            "Indeterminate net material volume"
        );
        total += volume;
        bodies.push(json!({"outer":i+1,"subtract":cuts,"volume_mm3":volume,"area_mm2":area}));
    }
    let mut plan = json!({"containment":tree,"bodies":bodies,"net_volume_mm3":total,"rule":"even_depth_material"});
    if !islands.is_empty() {
        plan["branch_islands"] = json!(islands);
    }
    Ok(plan)
}
