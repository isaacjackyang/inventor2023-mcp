//! Compare rolling spheres with the trimmed faces of the original solid.
//! This extra pass has its own completion state, separate from strip limits.
use super::{Instant, Obj, P2, P3, Profiles, distance, offset, select, xyz};
use anyhow::{Context, Result, ensure};
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};
const TOL: f64 = 1e-6;

struct Face {
    index: i32,
    obj: Obj,
    bounds: Option<[P3; 2]>,
}
fn lower_bound(bounds: Option<[P3; 2]>, p: P3) -> f64 {
    let Some([lo, hi]) = bounds else { return 0. };
    if !(0..3).all(|i| lo[i].is_finite() && hi[i].is_finite() && lo[i] <= hi[i]) {
        return 0.;
    }
    distance(p, std::array::from_fn(|i| p[i].clamp(lo[i], hi[i])))
}
#[derive(Clone, Copy)]
struct Hit {
    index: i32,
    point: P3,
    distance: f64,
}
impl Hit {
    fn record(self, r: f64) -> Value {
        json!({"face":self.index,"point_mm":self.point,"distance_mm":self.distance,
            "gap_mm":self.distance-r,"penetration_mm":(r-self.distance).max(0.)})
    }
}
pub(super) struct Scan<'a> {
    profiles: &'a Profiles,
    faces: Vec<Face>,
    queries: usize,
}
impl<'a> Scan<'a> {
    pub(super) fn new(profiles: &'a Profiles, body: &Obj) -> Result<Self> {
        let all = body.obj("Faces")?;
        let count = all.int("Count")?;
        ensure!(
            (2..=20000).contains(&count) && profiles.face_map.len() == count as usize,
            "Clearance requires 2..20000 indexed faces"
        );
        let mut scan = Scan {
            profiles,
            faces: vec![],
            queries: 0,
        };
        for index in 1..=count {
            ensure!(
                Instant::now() < profiles.deadline,
                "Clearance face indexing timed out"
            );
            let obj = all.item(index)?;
            let bounds = select::selection_bounds(&obj).ok();
            scan.faces.push(Face { index, obj, bounds });
        }

        Ok(scan)
    }
    pub(super) fn query_count(&self) -> usize {
        self.queries
    }
    pub(super) fn ends(&self, edge: &Obj, support: [i32; 2]) -> Result<BTreeSet<i32>> {
        let mut ends = BTreeSet::new();
        for name in ["StartVertex", "StopVertex"] {
            if let Some(vertex) = edge.optional(name)? {
                let faces = vertex.obj("Faces")?;
                for i in 1..=faces.int("Count")? {
                    let key = faces.item(i)?.int("TransientKey")?;
                    let id = *self
                        .profiles
                        .face_map
                        .get(&key)
                        .context("Vertex face outside this body")?;
                    if !support.contains(&id) {
                        ends.insert(id);
                    }
                }
            }
        }
        Ok(ends)
    }
    pub(super) fn station(
        &mut self,
        c: P3,
        r: f64,
        support: [i32; 2],
        ends: &BTreeSet<i32>,
    ) -> Result<(Value, bool, bool)> {
        ensure!(c.iter().all(|x| x.is_finite()), "Invalid ball center");
        let point = self
            .profiles
            .geo
            .make("CreatePoint", c.map(|x| (x / 10.).into()).to_vec())?;
        let mut order = self
            .faces
            .iter()
            .map(|face| {
                let is_support = support.contains(&face.index);
                let bound = if is_support {
                    -1.
                } else {
                    lower_bound(face.bounds, c)
                };
                (face, is_support, bound)
            })
            .collect::<Vec<_>>();
        order.sort_by(|a, b| a.2.total_cmp(&b.2).then(a.0.index.cmp(&b.0.index)));
        let mut nearest: Option<Hit> = None;
        let mut remote: Option<Hit> = None;
        let mut end_faces = vec![];
        let mut nearest_end = None::<Hit>;
        let mut adjacent = [None, None];
        let mut failed = vec![];
        let mut intrusions = vec![];
        let mut touching = vec![];
        let start = self.queries;
        for (face, is_support, bound) in order {
            // Even after finding an intrusion, keep every other box that
            // could touch this sphere. Missing or invalid boxes never prune.
            let end = ends.contains(&face.index);
            let current = if end { nearest_end } else { remote };
            if !is_support && current.is_some_and(|q| bound > q.distance.max(r) + TOL) {
                continue;
            }
            ensure!(
                Instant::now() < self.profiles.deadline && self.queries < 50000,
                "Clearance scan budget reached"
            );
            self.queries += 1;
            let witness = face
                .obj
                .make("GetClosestPointTo", vec![point.as_arg()])
                .and_then(|obj| xyz(&obj));
            let Ok(p) = witness else {
                failed.push(face.index);
                continue;
            };
            let d = distance(c, p);
            if !d.is_finite() {
                failed.push(face.index);
                continue;
            }
            let hit = Hit {
                index: face.index,
                point: p,
                distance: d,
            };
            if is_support {
                adjacent[usize::from(face.index == support[1])] = Some(hit.record(r));
            } else if nearest
                .is_none_or(|old| d < old.distance || (d == old.distance && face.index < old.index))
            {
                nearest = Some(hit)
            }
            if !is_support
                && !end
                && remote.is_none_or(|old| {
                    d < old.distance || (d == old.distance && face.index < old.index)
                })
            {
                remote = Some(hit);
            }
            if end && nearest_end.is_none_or(|old| d < old.distance) {
                nearest_end = Some(hit);
            }
            if end && d < r - TOL {
                end_faces.push(face.index)
            } else if d < r - TOL {
                intrusions.push(face.index)
            } else if !is_support && d <= r + TOL {
                touching.push(face.index)
            }
        }
        let complete = failed.is_empty() && adjacent.iter().all(Option::is_some);
        let interference = !intrusions.is_empty();
        Ok((
            json!({"center_mm":c,"support_witnesses":adjacent,"nearest_other":nearest.map(|h|h.record(r)),
            "nearest_remote":remote.map(|h|h.record(r)),"nearest_end":nearest_end.map(|h|h.record(r)),"inside_end_faces":end_faces,"inside_faces":intrusions,"touching_other_faces":touching,"failed_faces":failed,
            "face_queries":self.queries-start,"complete":complete}),
            interference,
            complete,
        ))
    }

    fn edge(&mut self, edge: &Obj, row: &Value) -> Result<(Value, bool, bool)> {
        let ids: [i32; 2] = serde_json::from_value(row["faces"].clone())?;
        ensure!(ids[0] != ids[1], "No distinct support pair");
        let ends = self.ends(edge, ids)?;
        let mut cases = vec![];
        let mut any = false;
        let mut all = true;
        for case in row["cases"].as_array().context("Missing contact cases")? {
            let r = case["radius_mm"].as_f64().context("No radius")?;
            let mut samples = vec![];
            let mut complete = case["samples"].as_array().is_some_and(|pts| pts.len() == 7);
            for sample in case["samples"].as_array().context("Missing contacts")? {
                let c: P3 = serde_json::from_value(sample["center_mm"].clone())?;
                let (mut entry, interference, ok) = self.station(c, r, ids, &ends)?;
                entry["fraction"] = sample["fraction"].clone();
                entry["edge_seeded"] = sample["edge_seeded"].clone();
                samples.push(entry);
                any |= interference;
                complete &= ok;
            }
            all &= complete;
            cases.push(json!({"radius_mm":r,"stations":case["stations"],"contact_status":case["status"],
                "complete":complete,"samples":samples,"unknown":case["unknown"],"collapsed_sides":case["collapsed_sides"]}));
        }
        Ok((
            json!({"edge":row["edge"],"faces":ids,"end_faces":ends,"cases":cases}),
            any,
            all,
        ))
    }
}

pub(in crate::modeling::fillet) fn scan(
    profiles: &Profiles,
    body: &Obj,
    selected: &BTreeMap<i32, Option<P2>>,
    sampled: &[Value],
) -> Result<Value> {
    let mut scan = Scan::new(profiles, body)?;
    let count = scan.faces.len();
    let edges = body.obj("Edges")?;
    let mut incomplete = BTreeSet::new();
    let mut conflicts = BTreeSet::new();
    let mut results = vec![];
    let mut skipped = vec![];
    for (&i, &range) in selected {
        let examine = |scanner: &mut Scan<'_>| -> Result<(Value, bool, bool)> {
            ensure!(
                Instant::now() < profiles.deadline && scanner.queries < 50000,
                "Clearance scan budget reached"
            );
            let radii = range.context("Overlapping radius groups")?;
            let edge = edges.item(i)?;
            if let Some(row) = sampled.iter().find(|row| row["edge"] == i) {
                return scanner.edge(&edge, row);
            }
            let adjacent = edge.obj("Faces")?;
            ensure!(adjacent.int("Count")? == 2, "Need two adjacent faces");
            let mut contacts = offset::Samples::default();
            contacts.sample(
                profiles,
                &edge,
                [&adjacent.item(1)?, &adjacent.item(2)?],
                i,
                radii,
            )?;
            scanner.edge(&edge, contacts.rows.first().context("No contacts")?)
        };
        match examine(&mut scan) {
            Ok((entry, interference, complete)) => {
                if interference {
                    conflicts.insert(i);
                }
                if !complete {
                    incomplete.insert(i);
                }
                results.push(entry);
            }
            Err(e) => {
                incomplete.insert(i);
                skipped.push(json!({"edge":i,"reason":format!("{e:#}")}));
            }
        }
    }
    Ok(
        json!({"complete":incomplete.is_empty(),"incomplete_edges":incomplete,"intrusion_edges":conflicts,
        "edges":results,"skipped":skipped,"body_faces":count,"face_queries":scan.queries,"tolerance_mm":TOL,
        "scope":"Seven parameter stations at each control radius on the selected original solid. A face inside the ball is a risk witness, not a native blend failure. intrusion_edges includes supports and remote faces. Faces incident to either endpoint are reported separately in inside_end_faces. No coverage between samples, other bodies, interpolation or generated blend faces."}),
    )
}

#[test]
fn box_bound_never_prunes_uncertain_input() {
    assert_eq!(lower_bound(None, [5.; 3]), 0.);
    assert_eq!(lower_bound(Some([[2.; 3], [1.; 3]]), [5.; 3]), 0.);
    assert_eq!(lower_bound(Some([[0.; 3], [1.; 3]]), [4., 5., 1.]), 5.);
    assert_eq!(lower_bound(Some([[0.; 3], [1.; 3]]), [0.5, 0.2, 0.7]), 0.);
}
