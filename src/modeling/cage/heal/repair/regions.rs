//! Independent solids must account for *all* surviving facets. Split only
//! across singular vertices and branch edges; never choose a pairing by angle.
use super::*;
mod inference;
mod ownership;

pub(super) fn closed_mesh(facets: &[Facet]) -> Result<Mesh> {
    let (v, tri) = index_soup(facets)?;
    let m = exchange::shape(Cage {
        v,
        f: tri.iter().map(|t| t.to_vec()).collect(),
    })
    .build()?;
    m.check_intersections()?;
    Ok(m)
}

fn groups(component: &[usize], count: usize) -> Result<Vec<Vec<usize>>> {
    ensure!(
        (2..=64).contains(&count),
        "Expected 2 to 64 separate surface regions"
    );
    let mut groups = vec![vec![]; count];
    for (i, &id) in component.iter().enumerate() {
        groups[id].push(i);
    }
    Ok(groups)
}

fn checked_shell(facets: &[Facet]) -> Result<Mesh> {
    let m = closed_mesh(facets)?;
    let check = audit(facets.to_vec(), 0., 0, false)?;
    ensure!(
        check["edge_defects"] == 0 && check["intersections"] == 0,
        "Region is open, folded or self-intersecting"
    );
    Ok(m)
}

pub(super) fn validate_capped(
    facets: &[Facet],
    component: &[usize],
    caps: &[usize],
    report: &mut Cleanup,
) -> Result<()> {
    for (id, indices) in groups(component, report.components)?
        .into_iter()
        .enumerate()
    {
        let shell = indices.iter().map(|&i| facets[i]).collect::<Vec<_>>();
        let local = indices.iter().map(|&i| caps[i]).collect::<Vec<_>>();
        // A neighbouring solid must not mask a negative pocket or an
        // invalid cap in this shell. Verify its own material first.
        let check = audit(shell.clone(), 0., 0, false)?;
        if check["intersections"] == 0 {
            closed_mesh(&shell).with_context(|| format!("Invalid capped shell {}", id + 1))?;
        } else {
            inspect_soup(shell, 0., 0, true, Some(&local))
                .with_context(|| format!("Invalid capped shell {}", id + 1))?;
        }
        report.verified_components += 1;
    }
    Ok(())
}

// After resolving all branch constraints, recheck the original incidence
// independently. A cap must never provide a missing partner.
fn check_branches(soup: &Soup, component: &[usize]) -> Result<()> {
    for ((a, b), uses) in incidence(&soup.tris) {
        if uses.len() <= 2 {
            continue;
        }
        let mut by_region = BTreeMap::new();
        for (i, _) in uses {
            *by_region.entry(component[i]).or_insert(0usize) += 1;
        }
        ensure!(
            by_region.values().all(|&v| v == 2),
            "Ambiguous branch from {:?} to {:?} mm. Each incident region must supply exactly two faces",
            soup.points[a],
            soup.points[b]
        );
    }
    Ok(())
}

impl Plan {
    pub(super) fn partition(
        &mut self,
        soup: Soup,
        limits: &Limits,
        assignment: Option<&[Vec<usize>]>,
        nested: bool,
    ) -> Result<Candidate> {
        ensure!(
            soup.tris.len() <= 8192,
            "Use at most 8192 faces after cleanup and capping"
        );
        let (mut component, flip) = soup.components(&mut self.cleanup);
        ensure!(
            self.cleanup.boundary_edges <= 4096,
            "Too many open edges to review (4096 maximum)"
        );
        if self.infer_regions {
            ensure!(
                self.cleanup.nonmanifold_edges > 0,
                "infer_regions requires a branch edge"
            );
        }
        if let Some(groups) = assignment {
            let count = self.cleanup.components;
            ensure!(
                self.cleanup.nonmanifold_edges > 0,
                "Explicit region_faces requires a branch edge"
            );
            component = ownership::assign(&soup, &component, groups)?;
            self.cleanup.components = groups.len();
            self.branch_resolution = Some(
                json!({"source_components":count,"regions":groups.len(),"assignment":"region_faces"}),
            );
            self.warnings.push("Explicit branch ownership. Review every original face ID, volume and opening before confirmation.");
        } else if self.cleanup.nonmanifold_edges > 0 {
            let source_components = self.cleanup.components;
            let rows = incidence(&soup.tris)
                .into_values()
                .filter(|uses| uses.len() > 2)
                .map(|uses| {
                    uses.into_iter()
                        .map(|(face, forward)| (component[face], flip[face] ^ forward))
                        .collect::<Vec<_>>()
                })
                .collect::<Vec<_>>();
            let ids = if self.infer_regions {
                self.disjoint_assignment(&soup, &component, &rows, nested, &flip, limits)?
            } else {
                branches::resolve(source_components, &rows).map_err(anyhow::Error::msg)?
            };
            let count = ids.iter().max().context("No branch regions")? + 1;
            if count < source_components {
                for id in &mut component {
                    *id = ids[*id];
                }
                self.cleanup.components = count;
                if !self.infer_regions {
                    self.branch_resolution = Some(json!({
                        "source_components":source_components,"regions":count,
                        "forced_joins":source_components-count,"branch_edges":rows.len()
                    }));
                    self.warnings.push("A unique two-sided branch assignment joins open sheets. Review source face membership in every region.");
                }
            }
        }
        let groups = groups(&component, self.cleanup.components)?;
        for (id, group) in groups.iter().enumerate() {
            let source_faces = group.iter().map(|&i| soup.originals[i]).collect::<Vec<_>>();
            self.regions
                .push(json!({"id":id+1,"source_faces":source_faces}));
        }
        check_branches(&soup, &component)?;
        self.warnings.push("Review every region. Shared vertices and edges remain in place on each independent solid.");
        let mut shells = Vec::with_capacity(groups.len());
        let mut combined = Vec::new();
        let mut cap_faces = BTreeSet::new();
        for (id, group) in groups.into_iter().enumerate() {
            let raw = group
                .iter()
                .map(|&i| soup.tris[i].map(|v| soup.points[v]))
                .collect::<Vec<_>>();
            let (points, tris) = index_soup(&raw)?;
            let originals = group.into_iter().map(|i| soup.originals[i]).collect();
            let start = self.loops.len();
            let closed = self.close(
                Soup {
                    points,
                    tris,
                    originals,
                },
                limits,
                Some(id),
            );
            self.regions[id]["loop_ids"] =
                json!(((start + 1)..=self.loops.len()).collect::<Vec<_>>());
            let Closed { facets, caps, .. } =
                closed.with_context(|| format!("Cannot close region {}", id + 1))?;
            ensure!(
                combined.len() + facets.len() <= 8192,
                "Use at most 8192 faces after cleanup and capping"
            );
            let m = checked_shell(&facets).with_context(|| format!("Invalid region {}", id + 1))?;
            self.cleanup.verified_components += 1;
            self.regions[id]["metrics"] = m.summary();
            self.regions[id]["triangles_within_native_limit"] = json!(m.triangles.len() <= 1024);
            cap_faces.extend(
                caps.iter()
                    .enumerate()
                    .filter_map(|(i, &id)| (id != 0).then_some(combined.len() + i)),
            );
            combined.extend(facets);
            shells.push(m);
        }
        self.cleanup.flipped_faces.sort_unstable();
        // A cap diagonal can coincide with an existing branch and increase
        // its incidence from four to six without changing the defect count.
        if !cap_faces.is_empty() {
            let (_, tris) = index_soup(&combined)?;
            for uses in incidence(&tris).values().filter(|v| v.len() > 2) {
                ensure!(
                    uses.iter().all(|(face, _)| !cap_faces.contains(face)),
                    "Capping would create or enlarge a branch edge"
                );
            }
        }
        let all = audit(combined, 0., 0, false)?;
        self.cleanup.intersections = all["intersections"].as_u64().map(|v| v as usize);
        ensure!(
            self.cleanup.intersections == Some(0),
            "Region boundaries intersect or overlap beyond shared vertices or edges"
        );
        ensure!(
            all["edge_defects"] == self.cleanup.nonmanifold_edges,
            "Capping introduced a new branch edge"
        );
        if nested {
            if !self.branch_roots.is_empty() {
                ensure!(
                    interior_overlap(&shells, Some(&self.branch_roots))?.is_none(),
                    "Rebuilt branch exteriors overlap"
                );
            }
            self.material_plan = Some(ownership::material(&shells, &self.branch_roots)?);
            self.warnings.push("Each odd-depth shell is a void, not a separate solid. Subtract only the direct voids listed for each material body.");
        } else {
            separate_interiors(&shells)?;
        }
        Ok(Candidate::Separate(
            shells
                .into_iter()
                .map(|m| exchange::shape(m.cage))
                .collect(),
        ))
    }
}

fn on_triangle(p: P3, t: Facet) -> bool {
    if (0..3).any(|k| {
        let (lo, hi) = bounds(&t, k);
        p[k] < lo - EPS || p[k] > hi + EPS
    }) {
        return false;
    }
    let n = unit(normal(t));
    let h = dot(sub(p, t[0]), n);
    h.abs() <= EPS
        && (inside(sub(p, mul(n, h)), t, n)
            || sides(t)
                .into_iter()
                .any(|(a, b)| distance(p, project(p, a, b)) <= EPS))
}

// A boundary intersection test alone misses shells nested inside others.
// Once every cross-shell contact is confined to shared vertices or edges,
// winding is constant in the relative interior of each triangular facet.
// Check every such cell in *both* directions, even around pinched contacts.
fn separate_interiors(shells: &[Mesh]) -> Result<()> {
    if let Some([a, b]) = interior_overlap(shells, None)? {
        bail!("Nested or overlapping interiors in regions {a} and {b}")
    }
    Ok(())
}

// Only an unambiguous interior winding can rule out a competing
// assignment. Numerical uncertainty or cost exhaustion aborts inference.
fn interior_overlap(
    shells: &[Mesh],
    subset: Option<&BTreeSet<usize>>,
) -> Result<Option<[usize; 2]>> {
    let mut cost = 0usize;
    for (i, a) in shells.iter().enumerate() {
        for (j, b) in shells.iter().enumerate() {
            if i == j
                || subset.is_some_and(|ids| !ids.contains(&i) || !ids.contains(&j))
                || (0..3).any(|k| a.max[k] <= b.min[k] || b.max[k] <= a.min[k])
            {
                continue;
            }
            for t in &a.triangles {
                let p = avg(t.iter().map(|&k| a.cage.v[k]));
                if (0..3).any(|k| p[k] < b.min[k] - EPS || p[k] > b.max[k] + EPS) {
                    continue;
                }
                cost += b.triangles.len();
                ensure!(cost <= 8_000_000, "Too many region containment tests");
                let mut angle = 0.;
                for tri in &b.triangles {
                    let f = tri.map(|k| b.cage.v[k]);
                    ensure!(
                        !on_triangle(p, f),
                        "Ambiguous contact between regions {} and {}",
                        i + 1,
                        j + 1
                    );
                    let [u, v, w] = f.map(|q| sub(q, p));
                    let (x, y, z) = (norm(u), norm(v), norm(w));
                    angle += dot(u, cross(v, w))
                        .atan2(x * y * z + dot(u, v) * z + dot(u, w) * y + dot(v, w) * x);
                }
                let winding = (angle / TAU).abs();
                if (winding - 1.).abs() < 1e-4 {
                    return Ok(Some([i + 1, j + 1]));
                }
                ensure!(
                    winding < 1e-4,
                    "Uncertain winding in regions {} and {}",
                    i + 1,
                    j + 1
                );
            }
        }
    }
    Ok(None)
}

// A connected contact graph can still contain a hidden tangent shell.
// Require a witness on the final exterior attributable to each component
// alone. Coplanar pieces covered by two input shells are not witnesses.
pub(super) fn verify_contributions(
    facets: &[Facet],
    component: &[usize],
    count: usize,
    result: &Value,
) -> Result<()> {
    let shape: Shape = serde_json::from_value(result["shape"].clone())?;
    let mesh = shape.build()?;
    let mut found = BTreeSet::new();
    for t in &mesh.triangles {
        let f = t.map(|k| mesh.cage.v[k]);
        let p = avg(f.iter().copied());
        let n = unit(normal(f));
        let mut owner = None;
        for (s, &id) in facets.iter().zip(component) {
            if on_triangle(p, *s) {
                if owner.is_some_and(|prior| prior != id) || dot(n, unit(normal(*s))) < 1. - 1e-7 {
                    owner = None;
                    break;
                }
                owner = Some(id);
            }
        }
        if let Some(id) = owner {
            found.insert(id);
            if found.len() == count {
                return Ok(());
            }
        }
    }
    bail!(
        "Not every input shell contributes a distinct exterior surface. Check for hidden or nested material"
    )
}
