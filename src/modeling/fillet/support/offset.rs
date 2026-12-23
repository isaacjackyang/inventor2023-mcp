//! Finite contact checks for general intersections. Sampling is deliberately
//! separate from the solved strip limits used for the group radius.
use super::*;
use cage::{add, mul};
use std::collections::BTreeSet;
mod boundary;
mod solve;
mod surface;
pub(in crate::modeling::fillet) mod trace;
use solve::Station;
use surface::Side;
const TOL: f64 = 1e-6;
const POS: [f64; 7] = [0., 0.05, 0.2, 0.5, 0.8, 0.95, 1.];

struct Edge<'a> {
    sides: [Side<'a>; 2],
    keys: &'a HashMap<i32, i32>,
    eval: Obj,
    range: P2,
    deadline: Instant,
}
impl Edge<'_> {
    fn station(&self, f: f64) -> Result<Station> {
        ensure!(Instant::now() < self.deadline, "Support scan time limit");
        let [a, b] = self.range;
        let t = a + (b - a) * f;
        let p = self.eval.curve_value(t, false)?;
        let tangent = unit(self.eval.curve_value(t, true)?)?;
        let normals = [self.sides[0].on_edge(p)?, self.sides[1].on_edge(p)?];
        Ok(Station {
            p,
            t: tangent,
            normals,
        })
    }
    fn run(&self, stations: &[Result<Station>], signs: &[Result<f64>], r: f64) -> Value {
        let mut mask = String::new();
        let mut points = vec![];
        let mut contacts = [None; 7];
        let mut reasons = vec![];
        let sign = consensus(signs.iter().filter_map(|v| v.as_ref().ok().copied()));
        let limits = self
            .sides
            .each_ref()
            .map(|s| sign.and_then(|v| s.collapse_radius(v)));
        let collapsed = collapse_sides(limits, r);
        if !collapsed.is_empty() && signs.iter().all(Result::is_ok) {
            return json!({"radius_mm":r,"status":"offset_collapse","signed_offset_mm":sign.map(|v|v*r),
                "stations":"!".repeat(POS.len()),"samples":[],"unknown":[],"trim_brackets":[],
                "collapse_limits_mm":limits,"collapsed_sides":collapsed});
        }
        for (idx, st) in stations.iter().enumerate() {
            let f = POS[idx];
            let test = || -> Result<(char, Value, solve::Contact)> {
                let st = *st.as_ref().map_err(|e| anyhow::anyhow!("{e:#}"))?;
                let branch = sign.context("No consistent interior material side")?;
                if (2..=4).contains(&idx) {
                    signs[idx - 2]
                        .as_ref()
                        .map_err(|e| anyhow::anyhow!("{e:#}"))?;
                }
                let q = st.solve(branch * r, &self.sides, self.deadline)?;
                let flag = match (q.trim[0] < TOL, q.trim[1] < TOL) {
                    (true, true) => '+',
                    (false, true) => 'A',
                    (true, false) => 'B',
                    _ => 'X',
                };
                let pts = q.feet.map(|side| side.point);
                Ok((
                    flag,
                    json!({"fraction":f,"point_mm":st.p,"center_mm":q.center,"contacts_mm":pts,
                    "edge_seeded":q.edge_seeded,"carrier_uv":q.feet.map(|v|v.carrier.map(|x|x.0)),
                    "projection_shift_mm":q.feet.map(|v|v.carrier.map(|x|x.1)),
                    "chords_mm":pts.map(|p|distance(st.p,p)),"residual_mm":q.error,"trim_errors_mm":q.trim}),
                    q,
                ))
            };
            match test() {
                Ok((flag, point, contact)) => {
                    contacts[idx] = Some(contact);
                    mask.push(flag);
                    points.push(point)
                }
                Err(e) => {
                    mask.push('?');
                    reasons.push(json!({"fraction":f,"reason":format!("{e:#}")}));
                }
            }
        }
        let status = classify(&mask);
        let mut transitions = vec![];
        if let Some(branch) = sign {
            for (j, pair) in mask.as_bytes().windows(2).enumerate() {
                if pair.contains(&b'?') || (pair[0] == b'+') == (pair[1] == b'+') {
                    continue;
                }
                let (i, k) = if pair[0] == b'+' {
                    (j, j + 1)
                } else {
                    (j + 1, j)
                };
                let (mut inside, mut outside) = (POS[i], POS[k]);
                let (Some(a), Some(b)) = (contacts[i], contacts[k]) else {
                    continue;
                };
                let mut ends = [a, b];
                let mut stopped = None;
                for _ in 0..6 {
                    let mid = inside.midpoint(outside);
                    match self
                        .station(mid)
                        .and_then(|s| s.solve(branch * r, &self.sides, self.deadline))
                    {
                        Ok(q) if q.valid() => {
                            inside = mid;
                            ends[0] = q
                        }
                        Ok(q) => {
                            outside = mid;
                            ends[1] = q
                        }
                        Err(e) => {
                            stopped = Some(format!("{e:#}"));
                            break;
                        }
                    }
                }
                let mut entry =
                    json!({"inside_fraction":inside,"outside_fraction":outside,"stopped":stopped});
                match self.crossing([inside, outside], ends, branch * r) {
                    Ok(q) => {
                        entry["boundary_contact"] = json!({
                            "fraction":q.fraction,"within_bracket":q.within,"side":(["A","B"][q.side]),
                            "boundary_edge":self.keys.get(&q.key),
                            "boundary_fraction":q.parameter,"center_mm":q.center,
                            "contacts_mm":q.points,"residual_mm":q.residual
                        });
                    }
                    Err(e) => entry["boundary_error"] = json!(format!("{e:#}")),
                }
                transitions.push(entry);
            }
        }
        json!({"radius_mm":r,"status":status,"signed_offset_mm":sign.map(|v|v*r),"stations":mask,"samples":points,
            "unknown":reasons,"trim_brackets":transitions,"collapse_limits_mm":limits,"collapsed_sides":[]})
    }
}
fn collapse_sides(limits: [Option<f64>; 2], radius: f64) -> Vec<&'static str> {
    ["A", "B"]
        .into_iter()
        .zip(limits)
        .filter_map(|(side, r)| r.filter(|limit| radius >= limit - EPS).map(|_| side))
        .collect()
}
#[cfg(test)]
#[test]
fn collapse_includes_equality_and_checks_both_sides() {
    let pair = [Some(0.1), Some(0.2)];
    assert!(collapse_sides(pair, 0.09999).is_empty());
    assert_eq!(collapse_sides(pair, 0.1), ["A"]);
    assert_eq!(collapse_sides(pair, 0.21), ["A", "B"]);
    assert_eq!(collapse_sides([None, Some(0.1)], 0.15), ["B"]);
}
fn consensus(mut signs: impl Iterator<Item = f64>) -> Option<f64> {
    let head = signs.next()?;
    signs.all(|v| v == head).then_some(head)
}
fn classify(mask: &str) -> &'static str {
    if mask.bytes().all(|v| v == b'+') {
        "sampled_contact"
    } else if mask.contains(['A', 'B', 'X']) {
        "trim_warning"
    } else {
        "indeterminate"
    }
}

#[derive(Default)]
pub(in crate::modeling::fillet) struct Samples {
    pub rows: Vec<Value>,
    pub warnings: Vec<i32>,
    pub uncertain: Vec<i32>,
    pub collapsed: Vec<i32>,
    owners: BTreeMap<i32, Vec<i32>>,
    ids: BTreeSet<i32>,
}
impl Samples {
    pub(in crate::modeling::fillet) fn record(
        &mut self,
        index: i32,
        a: &Obj,
        b: &Obj,
    ) -> Result<()> {
        for face in [a, b] {
            self.owners
                .entry(face.int("TransientKey")?)
                .or_default()
                .push(index)
        }
        Ok(())
    }
    pub(super) fn peers(&self, pairs: &mut BTreeSet<[i32; 2]>) {
        for ids in self.owners.values() {
            for &a in ids.iter().filter(|id| self.ids.contains(*id)) {
                for &b in ids {
                    if a != b {
                        pairs.insert([a.min(b), a.max(b)]);
                    }
                }
            }
        }
    }
    pub(in crate::modeling::fillet) fn sample(
        &mut self,
        p: &Profiles,
        e: &Obj,
        faces: [&Obj; 2],
        index: i32,
        radii: P2,
    ) -> Result<()> {
        self.ids.insert(index);
        let eval = e.obj("Evaluator")?;
        let range = eval.out_numbers::<2>("GetParamExtents")?;
        let [lo, hi] = range;
        ensure!(hi > lo, "Degenerate parameter interval");
        let mid = eval.curve_value(lo.midpoint(hi), false)?;
        let sides = [
            Side::read(&p.geo, faces[0], mid)?,
            Side::read(&p.geo, faces[1], mid)?,
        ];
        let edge = Edge {
            keys: &p.edge_map,
            sides,
            eval,
            range,
            deadline: p.deadline,
        };
        let stations = POS.map(|f| edge.station(f));
        let signs = stations[2..=4]
            .iter()
            .map(|v| {
                v.as_ref()
                    .map_err(|e| anyhow::anyhow!("{e:#}"))?
                    .branch(&edge.sides)
            })
            .collect::<Vec<_>>();
        ensure!(Instant::now() < p.deadline, "Support scan time limit");
        let mut cases = vec![edge.run(&stations, &signs, radii[0])];
        if radii[1] != radii[0] {
            cases.push(edge.run(&stations, &signs, radii[1]))
        }
        let face_ids = [faces[0].int("TransientKey")?, faces[1].int("TransientKey")?];
        let kinds = [faces[0].int("SurfaceType")?, faces[1].int("SurfaceType")?];
        let angles = stations.each_ref().map(|st| {
            st.as_ref().ok().map(|s| {
                let [u, v] = s.normals;
                norm(cross(u, v)).atan2(dot(u, v)).to_degrees()
            })
        });
        let kind = select::geo(e, Selection::Edges)?;
        if cases.iter().any(|q| q["status"] == "offset_collapse") {
            self.collapsed.push(index)
        }
        if cases.iter().any(|q| q["status"] == "trim_warning") {
            self.warnings.push(index)
        }
        if cases
            .iter()
            .any(|q| q["unknown"].as_array().is_some_and(|x| !x.is_empty()))
        {
            self.uncertain.push(index)
        }
        self.rows.push(json!({"edge":index,"edge_kind":kind,"faces":face_ids.map(|key|p.face_map.get(&key).copied()),
            "surfaces":kinds.map(inspect::surface),"parameter_fractions":POS,"normal_angles_deg":angles,
            "material_signs":signs.iter().map(|v|v.as_ref().ok()).collect::<Vec<_>>(),
            "tolerance_mm":TOL,"cases":cases}));
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn incomplete_results_stay_visible() {
        assert_eq!(classify("++?++++"), "indeterminate");
        assert_eq!(classify("+X?++++"), "trim_warning");
        assert_eq!(classify("+++++++"), "sampled_contact");
        assert!(consensus([1., -1., 1.].into_iter()).is_none());
        assert!(consensus([].into_iter()).is_none());
    }
    #[test]
    fn pairs_need_a_shared_face_and_a_sampled_edge() {
        let s = Samples {
            owners: BTreeMap::from([(1, vec![8, 7, 5]), (2, vec![5, 7, 9]), (3, vec![3, 4])]),
            ids: BTreeSet::from([5]),
            ..Default::default()
        };
        let mut pairs = BTreeSet::new();
        s.peers(&mut pairs);
        assert_eq!(
            pairs.into_iter().collect::<Vec<_>>(),
            [[5, 7], [5, 8], [5, 9]]
        )
    }
}
