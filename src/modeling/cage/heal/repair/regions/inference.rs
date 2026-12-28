//! Use the same admissible caps for all topological branch assignments.
//! No candidate can win by exhausting the search, failing to cap a rim
//! or encountering a numerical error.
use super::*;

mod mixed;

struct Proof {
    soup: Soup,
    labels: Vec<usize>,
    count: usize,
    mixed: Vec<Vec<usize>>,
    junctions: mixed::Junctions,
}

// No assignment may use a cap to invent a partner on a branch edge.
// Mixed rims have to be provable simple cycles in the source boundary
// graph before assignment. Their sheet IDs become equality constraints.
fn capped_source(
    source: &Soup,
    components: &[usize],
    rows: &[Vec<(usize, bool)>],
    flip: &[bool],
    limits: &Limits,
    mixed_assignments: Option<&[Vec<usize>]>,
) -> Result<Proof> {
    let mut proof = Soup {
        points: source.points.clone(),
        tris: source.tris.clone(),
        originals: vec![],
    };
    for (t, &reverse) in proof.tris.iter_mut().zip(flip) {
        if reverse {
            t.swap(1, 2);
        }
    }
    let mut labels = components.to_vec();
    let branch_sheets = rows
        .iter()
        .flatten()
        .map(|&(sheet, _)| sheet)
        .collect::<BTreeSet<_>>();
    let mut junctions = mixed::Junctions::default();
    let rims = if let Some(assignments) = mixed_assignments {
        mixed::cycles(&proof, components, assignments, &mut junctions)?
    } else {
        let links = proof.vertex_links();
        proof
            .rims(components)?
            .into_iter()
            .map(|(sheet, ring)| {
                ensure!(
                    ring.iter().all(|&v| !bad_link(&links[v])),
                    "A rim meets a shared vertex or branch"
                );
                Ok((vec![sheet], ring))
            })
            .collect::<Result<Vec<_>>>()?
    };
    let mut mixed = Vec::new();
    for (i, (sheets, rim)) in rims.iter().enumerate() {
        ensure!(
            sheets.iter().all(|s| branch_sheets.contains(s)),
            "Detached shells must be closed"
        );
        let sheet = sheets[0];
        let (_, patch) = cap::inferred(i + 1, sheet, rim, &proof.points, limits);
        let patch = patch.context("Invalid planar rim on a branch sheet")?;
        labels.extend(std::iter::repeat_n(sheet, patch.len()));
        proof.tris.extend(patch);
        if sheets.len() > 1 {
            mixed.push(sheets.clone());
        }
    }
    for uses in incidence(&proof.tris).values() {
        ensure!(
            uses.len() == 2
                || (uses.len() > 2 && uses.iter().all(|&(face, _)| face < components.len())),
            "An inference cap must close its own rim without adding a branch"
        );
    }
    Ok(Proof {
        soup: proof,
        labels,
        count: rims.len(),
        mixed,
        junctions,
    })
}

// Each candidate is already consistent on all branch edges. Its vertex
// links must also be single cycles. A bad fan is a proof of invalidity,
// while an indeterminate volume or geometric test is a hard failure.
fn oriented_solids(soup: &Soup, component: &[usize], count: usize) -> Result<Option<Vec<Mesh>>> {
    check_branches(soup, component)?;
    let mut solids = Vec::with_capacity(count);
    for set in groups(component, count)? {
        let faces = set
            .iter()
            .map(|&i| soup.tris[i].map(|v| soup.points[v]))
            .collect::<Vec<_>>();
        let (points, tris) = index_soup(&faces)?;
        let mut shell = Soup {
            points,
            tris,
            originals: set,
        };
        let mut audit = Cleanup::default();
        let Ok(labels) = shell.orient(&mut audit) else {
            return Ok(None);
        };
        if audit.components != 1 || audit.boundary_edges != 0 {
            return Ok(None);
        }
        shell.outward(&labels, 1)?;
        let facets = shell
            .tris
            .iter()
            .map(|t| t.map(|i| shell.points[i]))
            .collect::<Vec<_>>();
        solids.push(checked_shell(&facets)?);
    }
    Ok(Some(solids))
}

impl Plan {
    pub(super) fn disjoint_assignment(
        &mut self,
        soup: &Soup,
        components: &[usize],
        rows: &[Vec<(usize, bool)>],
        nested: bool,
        flip: &[bool],
        limits: &Limits,
    ) -> Result<Vec<usize>> {
        let source = self.cleanup.components;
        ensure!(
            soup.tris.len() <= 1024 && source <= 256,
            "Region inference is limited to 1024 triangles and 256 sheets. Supply region_faces"
        );
        // Only mixed rims need topology up front. In the default mode
        // diagnose damaged source boundaries before the branch search.
        let alternatives = || branches::alternatives(source, rows).map_err(anyhow::Error::msg);
        let early = (self.infer_mixed_rims && self.cleanup.boundary_edges > 0)
            .then(alternatives)
            .transpose()?;
        let proof = if self.cleanup.boundary_edges > 0 {
            Some(capped_source(
                soup, components, rows, flip, limits, early.as_deref(),
            ).context(
                "Inference requires closed source sheets or certified planar rims on branch sheets",
            )?)
        } else {
            None
        };
        let (soup, components, mixed) = if let Some(p) = &proof {
            (&p.soup, p.labels.as_slice(), p.mixed.as_slice())
        } else {
            (soup, components, &[] as &[Vec<usize>])
        };
        let n = soup.tris.len();
        ensure!(
            n <= 1024,
            "Inference is limited to 1024 triangles including caps"
        );
        let raw = soup
            .tris
            .iter()
            .map(|t| t.map(|i| soup.points[i]))
            .collect::<Vec<_>>();
        ensure!(
            audit(raw, 0., 0, false)?["intersections"] == 0,
            "Cannot infer ownership across intersecting or overlapping faces"
        );

        let assignments = early.map_or_else(alternatives, Ok)?;
        let total = assignments.len();
        ensure!(
            total * n * n <= 8_000_000,
            "Region inference work limit exceeded. Supply region_faces"
        );
        let mut bad_fan = 0;
        let mut overlap = 0;
        let mut survivors = 0;
        let mut selected = None;
        let mut split_rims = 0;
        for ids in assignments {
            // A simple cycle must have a single owner, including when
            // it passes through a vertex with several forced pairs.
            if mixed
                .iter()
                .any(|group| group.iter().any(|&id| ids[id] != ids[group[0]]))
            {
                split_rims += 1;
                continue;
            }
            let count = ids.iter().max().context("Empty assignment")? + 1;
            let labels = components.iter().map(|&i| ids[i]).collect::<Vec<_>>();
            // The pairing of sheets at a branch must be unique *before*
            // interpreting any other shell as a cavity or island. A hidden
            // component never resolves a tie or legitimizes a nested pair
            // of shells touching along the branch itself.
            let roots = nested.then(|| {
                rows.iter()
                    .flatten()
                    .map(|&(sheet, _)| ids[sheet])
                    .collect::<BTreeSet<_>>()
            });
            match oriented_solids(soup, &labels, count).context("Cannot certify every candidate")? {
                None => bad_fan += 1,
                Some(shells) if interior_overlap(&shells, roots.as_ref())?.is_some() => {
                    overlap += 1
                }
                Some(_) => {
                    survivors += 1;
                    selected = Some((ids, count, roots));
                }
            }
        }
        self.branch_resolution = Some(json!({
            "assignment":"infer_regions","source_components":source,"branch_edges":rows.len(),
            "topological_candidates":total,"invalid_shell_links":bad_fan,"overlapping_interiors":overlap,
            "disjoint_candidates":survivors,"search_complete":true,
            "regions":selected.as_ref().filter(|_|survivors==1).map(|(_,n,_)|*n)
        }));
        ensure!(survivors > 0, "No partition into independent closed solids");
        ensure!(
            survivors == 1,
            "Ambiguous branch: multiple disjoint assignments. Supply region_faces"
        );
        let (ids, _, roots) = selected.context("No certified assignment")?;
        if let Some(proof) = &proof {
            let detail = self
                .branch_resolution
                .as_mut()
                .context("Missing branch proof")?;
            detail["source_planar_rims"] = json!(proof.count);
            if proof.junctions.touching + proof.junctions.multiple > 0 {
                detail["touching_rim_vertices"] = json!(proof.junctions.touching);
                detail["multi_branch_rim_vertices"] = json!(proof.junctions.multiple);
                self.warnings.push("Check the openings at shared vertices. Every touching rim pair was fixed by all topological assignments before capping.");
            }
            detail["max_rim_deviation_mm"] = json!(limits.planarity_mm.min(EPS));
            if !mixed.is_empty() {
                detail["mixed_planar_rims"] = json!(mixed.len());
                detail["candidates_splitting_rims"] = json!(split_rims);
                detail["mixed_source_sheets"] = json!(
                    mixed
                        .iter()
                        .map(|g| g.iter().map(|&id| id + 1).collect::<Vec<_>>())
                        .collect::<Vec<_>>()
                );
                self.warnings.push("Each mixed boundary cycle is treated as one planar opening. Verify the source sheets, region membership and every proposed cap before filling.");
            } else {
                self.warnings.push("The same planar caps on individual source sheets were used for every pairing. Review all loop IDs and region membership before filling.");
            }
        }
        if let Some(roots) = roots {
            let detail = self
                .branch_resolution
                .as_mut()
                .context("Missing branch proof")?;
            detail["branch_exteriors"] = json!(roots.iter().map(|i| i + 1).collect::<Vec<_>>());
            detail["disjoint_scope"] = json!("branch_exteriors");
            self.branch_roots = roots;
            self.warnings.push("Only branch solids were paired by disjoint interiors. Review material_plan for detached cavities and all material islands.");
        } else {
            self.warnings.push("Only one assignment forms closed solids with disjoint interiors. Review every source face and volume before confirming.");
        }
        Ok(ids)
    }
}
