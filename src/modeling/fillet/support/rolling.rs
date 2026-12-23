//! Rolling-ball checks for circular edges on spheres and ring tori.
//! Contact is solved in a meridian plane, then clipped to face trims.
use super::*;
use cage::{add, mul};
use std::f64::consts::{PI, TAU};
use window::{ANG, Window, free};
mod generator;
mod mixed;
pub(super) use mixed::Mixed;
use mixed::Reverse;
mod section;
mod sphere;
use section::{Meridian, Pair, Solution};
mod trim;
use trim::Trim;

#[derive(Clone, Copy)]
struct FrameOfArc {
    w: Window,
    o: P3,
    r: f64,
}
impl FrameOfArc {
    fn local(self, p: P3) -> P3 {
        let d = sub(p, self.o);
        [
            norm(cross(d, self.w.normal)) - self.r,
            dot(d, self.w.normal),
            0.,
        ]
    }
    fn world(self, p: P3, ray: P3) -> P3 {
        add(
            self.o,
            add(mul(ray, self.r + p[0]), mul(self.w.normal, p[1])),
        )
    }
    fn ring(self, p: P3) -> Value {
        json!({"center_mm":add(self.o,mul(self.w.normal,p[1])),"radius_mm":self.r+p[0]})
    }
    fn read(edge: &Obj) -> Result<Self> {
        let g = edge.obj("Geometry")?;
        let o = xyz(&g.obj("Center")?)?;
        let r = g.number("Radius")? * 10.;
        ensure!(r.is_finite() && r > EPS, "Invalid rolling edge radius");
        Ok(Self {
            w: Window::read(edge, o, r)?,
            o,
            r,
        })
    }
    fn normal(self, face: &Obj) -> Result<P3> {
        let mut local = [0.; 3];
        for t in [0.5, 0.2, 0.8] {
            let u = self.w.ray(t * self.w.span);
            let n = middle::face_normal(face, self.world([0.; 3], u))?;
            let v = [dot(n, u), dot(n, self.w.normal), 0.];
            ensure!(
                dot(n, cross(self.w.normal, u)).abs() < 1e-6,
                "Non-meridional normal"
            );
            if t == 0.5 {
                local = unit(v)?;
            } else {
                ensure!(distance(local, v) < 1e-6, "Varying meridian normal");
            }
        }
        Ok(local)
    }
    fn side(self, face: &Obj, n: P3, positive: bool) -> Result<Meridian> {
        let g = face.obj("Geometry")?;
        let kind = face.int("SurfaceType")?;
        let coaxial = |name| -> Result<()> {
            let axis = unit(inspect::vector(&g.obj("AxisVector")?)?)?;
            ensure!(
                norm(cross(axis, self.w.normal)) < EPS
                    && norm(cross(sub(xyz(&g.obj(name)?)?, self.o), axis)) < 1e-5,
                "Rotation axes do not coincide"
            );
            Ok(())
        };
        let k = match kind {
            5890 => {
                ensure!(n[0].abs() < EPS, "Plane not perpendicular to edge axis");
                0.
            }
            5891 | 5893 => {
                coaxial("BasePoint")?;
                0.
            }
            5895 | 5896 => {
                let (major, minor) = if kind == 5895 {
                    coaxial("CenterPoint")?;
                    let major = g.number("MajorRadius")? * 10.;
                    let minor = g.number("MinorRadius")? * 10.;
                    ensure!(major > minor + EPS, "Expected a ring torus");
                    (major, minor)
                } else {
                    (0., g.number("Radius")? * 10.)
                };
                let d = sub(self.o, xyz(&g.obj("CenterPoint")?)?);
                let v = [self.r - major, dot(d, self.w.normal), 0.];
                ensure!(
                    norm(cross(d, self.w.normal)) < 1e-5
                        && minor > EPS
                        && (norm(v) - minor).abs() < 1e-5
                        && norm(cross(unit(v)?, n)) < 1e-6,
                    "Circle does not lie on the analytic meridian"
                );
                dot(v, n).signum() / minor
            }
            _ => bail!("Unsupported rolling surface"),
        };
        let tangent = mul([-n[1], n[0], 0.], if positive { 1. } else { -1. });
        Ok(Meridian {
            normal: n,
            tangent,
            curvature: k,
        })
    }
    fn aligned(self, e: &Obj, a: i32, b: i32) -> Result<bool> {
        let uses = e.obj("EdgeUses")?;
        ensure!(uses.int("Count")? == 2, "Expected two edge uses");
        let mut dirs = [None; 2];
        for j in 1..=2 {
            let side = uses.item(j)?;
            let owner = side.obj("EdgeLoop")?.obj("Face")?.int("TransientKey")?;
            ensure!(owner == a || owner == b, "Unknown face loop");
            dirs[usize::from(owner == b)] = Some(side.flag("IsOpposedToEdge")?);
        }
        ensure!(
            dirs[0].is_some() && dirs[1].is_some() && dirs[0] != dirs[1],
            "Ambiguous edge use directions"
        );
        let forward = if self.w.span < TAU - ANG {
            let start = xyz(&e.obj("StartVertex")?.obj("Point")?)?;
            let d0 = distance(start, self.world([0.; 3], self.w.start));
            let d1 = distance(start, self.world([0.; 3], self.w.ray(self.w.span)));
            ensure!(
                d0.min(d1) < 1e-5 && (d0 - d1).abs() > EPS,
                "Ambiguous arc direction"
            );
            d0 < d1
        } else {
            let normal = unit(inspect::vector(&e.obj("Geometry")?.obj("Normal")?)?)?;
            (dot(normal, self.w.normal) > 0.) != e.flag("IsParamReversed")?
        };
        Ok(dirs[0] == Some(!forward))
    }
}
struct Check {
    index: i32,
    frame: FrameOfArc,
    radii: P2,
    angle: f64,
    faces: [i32; 2],
    indices: [Option<i32>; 2],
    kinds: [i32; 2],
    pair: Pair,
    trims: [Trim; 2],
    limit: Option<f64>,
}
#[derive(Default)]
pub(in crate::modeling::fillet) struct Group {
    checks: Vec<Check>,
    generators: Vec<generator::Generator>,
    pub(in crate::modeling::fillet) sampled: offset::Samples,
    smooth: Vec<Value>,
}
impl Group {
    // Check the face pair before building either support strip. A seam can
    // have curved end legs or no usable width, even on two coplanar faces.
    pub(in crate::modeling::fillet) fn straight_transition(
        &mut self,
        profiles: &mut Profiles,
        faces: [&Obj; 2],
        index: i32,
        ends: [P3; 2],
    ) -> Result<bool> {
        let [a, b] = faces;
        let kinds = [a.int("SurfaceType")?, b.int("SurfaceType")?];
        let planar = kinds == [5890, 5890];
        let mut angles = vec![];
        let angle = |u, v| norm(cross(u, v)).atan2(dot(u, v)).to_degrees();
        if planar {
            let u = profiles.profile(a)?.normal;
            let v = profiles.profile(b)?.normal;
            angles.push(angle(u, v));
        } else {
            let d = sub(ends[1], ends[0]);
            ensure!(norm(d) > EPS, "Degenerate straight edge");
            for t in [0.05, 0.2, 0.5, 0.8, 0.95] {
                let p = add(ends[0], mul(d, t));
                let value = angle(middle::face_normal(a, p)?, middle::face_normal(b, p)?);
                if value >= 1e-5 {
                    return Ok(false);
                }
                angles.push(value);
            }
        }
        let max = angles.iter().copied().fold(0., f64::max);
        if max >= 1e-5 {
            return Ok(false);
        }
        let chain = a.obj("TangentiallyConnectedFaces")?;
        ensure!(chain.int("Count")? <= 4096, "Too many tangent faces");
        let ids = [a.int("TransientKey")?, b.int("TransientKey")?];
        let indices = ids.map(|key| profiles.face_map.get(&key).copied());
        let connected = select::translate(&chain, &profiles.face_map)?;
        ensure!(
            indices[1].is_some_and(|i| connected.contains(&i)),
            "Nearly parallel normals without a confirmed tangent chain"
        );
        self.smooth.push(json!({"edge":index,"faces":indices,"surfaces":kinds.map(inspect::surface),
            "edge_kind":"line","normal_angle_deg":max,"normal_angles_deg":angles,
            "fractions":if planar{Value::Null}else{json!([0.05,0.2,0.5,0.8,0.95])},
            "tangent_faces":connected,"opposite_in_chain":true,
            "status":"tangent_transition","reason":"No independent sharp edge. Tangent face chain confirmed. Nonplanar support normals are sampled."}));
        Ok(true)
    }
    pub(in crate::modeling::fillet) fn insert(
        &mut self,
        profiles: &mut Profiles,
        e: &Obj,
        faces: [&Obj; 2],
        index: i32,
        radii: P2,
    ) -> Result<()> {
        let key = e.int("TransientKey")?;
        let [a, b] = faces;
        let ids = [a.int("TransientKey")?, b.int("TransientKey")?];
        let indices = ids.map(|k| profiles.face_map.get(&k).copied());
        let kinds = [a.int("SurfaceType")?, b.int("SurfaceType")?];
        let f = FrameOfArc::read(e)?;
        let (n, m) = (f.normal(a)?, f.normal(b)?);
        let angle = norm(cross(n, m)).atan2(dot(n, m)).to_degrees();
        if angle < 1e-5 {
            let linked = |face: &Obj| -> Result<Vec<i32>> {
                let chain = face.obj("TangentiallyConnectedFaces")?;
                ensure!(chain.int("Count")? <= 4096, "Too many tangent faces");
                select::translate(&chain, &profiles.face_map)
            };
            let chain = linked(a).ok();
            let verified = indices[1].and_then(|id| chain.as_ref().map(|v| v.contains(&id)));
            self.smooth.push(json!({"edge":index,"faces":indices,"surfaces":kinds.map(inspect::surface),
                "normal_angle_deg":angle,"tangent_faces":chain,"opposite_in_chain":verified,
                "status":"tangent_transition","reason":"Already smooth at the sampled stations. No sharp edge for an independent round."}));
            return Ok(());
        }
        let aligned = f.aligned(e, ids[0], ids[1])?;
        let sides = [f.side(a, n, aligned)?, f.side(b, m, !aligned)?];
        let pair = Pair::new(sides, f.r)?;
        let trims = [
            Trim::read(profiles, a, key, f, sides[0])?,
            Trim::read(profiles, b, key, f, sides[1])?,
        ];
        let limit = pair.limit([trims[0].width, trims[1].width]);
        self.checks.push(Check {
            index,
            frame: f,
            radii,
            angle,
            faces: ids,
            indices,
            kinds,
            pair,
            trims,
            limit,
        });
        Ok(())
    }
}

impl Check {
    fn case(&self, r: f64) -> Value {
        let Some(Solution {
            center,
            contacts,
            travels,
        }) = self.pair.solve(r)
        else {
            return json!({"radius_mm":r,"status":"outside_rolling_branch","span_count":0,"supported_deg":0.,"supported_fraction":0.,"spans":[]});
        };
        let f = self.frame;
        let w = f.w;
        let mut blocked = vec![];
        for (i, t) in self.trims.iter().enumerate() {
            t.mask(travels[i], w.span, &mut blocked);
            if matches!(t.kind, "axis" | "pole") && t.width <= travels[i] + EPS {
                blocked.push([0., w.span]);
            }
        }
        let ranges = free(w.span, blocked);
        let length = ranges.iter().map(|v| v[1] - v[0]).sum::<f64>();
        let spans=ranges.iter().take(32).map(|&v|{
            let ends=|p|v.map(|t|f.world(p,w.ray(t)));
            json!({"angles_deg":v.map(f64::to_degrees),"first_ends_mm":ends(contacts[0]),"second_ends_mm":ends(contacts[1]),"center_ends_mm":ends(center)})
        }).collect::<Vec<_>>();
        let remaining = [0, 1].map(|i| self.trims[i].width - travels[i]);
        json!({"radius_mm":r,"status":if remaining.iter().any(|&x|x<=EPS){"at_or_beyond_trim"}else{"inside_trims"},
            "rolling_center":f.ring(center),"tangent_circles":contacts.map(|p|f.ring(p)),
            "setbacks_mm":travels,"remaining_mm":remaining,"supported_deg":length.to_degrees(),
            "supported_fraction":(length/w.span).clamp(0.,1.),"span_count":ranges.len(),"truncated":ranges.len()>32,"spans":spans})
    }
    fn row(&self) -> Value {
        let f = self.frame;
        let supports=[0,1].map(|i|{
            let t=&self.trims[i];
            let side=self.pair.sides[i];
            json!({"face_key":self.faces[i],"face":self.indices[i],"support_kind":inspect::surface(self.kinds[i]),
                "width_mm":t.width,"boundary_kind":t.kind,"boundary_edge":t.edge,"boundary_point_mm":t.point,
                "meridian_curvature_per_mm":side.curvature,"radial_axial_normal":&side.normal[..2],"radial_axial_tangent":&side.tangent[..2]})
        });
        let cases = (0..=usize::from(self.radii[1] != self.radii[0]))
            .map(|i| self.case(self.radii[i]))
            .collect::<Vec<_>>();
        json!({"edge":self.index,"normal_angle_deg":self.angle,"supports":supports,
            "rolling_support":{"center_mm":f.o,"radius_mm":f.r,"start_radial":f.w.start,"sweep_normal":f.w.normal,"sweep_deg":f.w.span.to_degrees(),
            "convex":self.pair.sign<0.,"cases":cases,"trim_tolerance_mm":SAG,"trim_limit_mm":self.limit,
            "scope":"Analytic meridian contact. Projected trim spans estimated before peer competition. End blends, propagation and remote interference need a native probe."}})
    }
    fn compete(&self, i: usize, other: &Check, j: usize, k: usize) -> Result<Option<(f64, Value)>> {
        if self.kinds[i] == 5896 {
            return self.spherical_contact(i, other, j, k);
        }
        let (a, b) = (self.frame, other.frame);
        if self.kinds[i] == 5890 && norm(cross(sub(a.o, b.o), a.w.normal)) >= 1e-6 {
            return self.planar_compete(i, other, j, k);
        }
        ensure!(
            norm(cross(a.w.normal, b.w.normal)) < EPS
                && norm(cross(sub(a.o, b.o), a.w.normal)) < 1e-5,
            "Noncoaxial rolling pair"
        );
        let Some(ray) = a.w.common(b.w) else {
            return Ok(None);
        };
        let x = self.pair.sides[i];
        let y = other.pair.sides[j];
        let p = a.local(b.world([0.; 3], ray));
        let q = b.local(a.world([0.; 3], ray));
        let (distance_a, distance_b) = (x.forward(p), y.forward(q));
        if distance_a.min(distance_b) <= EPS || (distance_a - distance_b).abs() > 1e-5 {
            return Ok(None);
        }
        let d = distance_a;
        let (ra, rb) = (self.radii[k], other.radii[k]);
        let hi = (self.limit.unwrap_or(1e10) / ra).min(other.limit.unwrap_or(1e10) / rb);
        if hi <= 0. {
            return Ok(None);
        }
        let travel = |s: f64| -> Option<P2> {
            Some([
                self.pair.solve(s * ra)?.travels[i],
                other.pair.solve(s * rb)?.travels[j],
            ])
        };
        let (mut lo, mut hi) = (0f64, hi);
        for _ in 0..60 {
            let m = lo.midpoint(hi);
            if travel(m).is_some_and(|[u, v]| u + v < d) {
                lo = m
            } else {
                hi = m
            }
        }
        let Some([u, v]) = travel(lo) else {
            return Ok(None);
        };
        if (u + v - d).abs() > 1e-6 {
            return Ok(None);
        }
        let point = a.world(x.point(u), ray);
        ensure!(
            distance(point, b.world(y.point(v), ray)) < 1e-5,
            "Contact mismatch"
        );
        Ok(Some((
            hi,
            json!({"edge":other.index,"face":self.indices[i],"point_mm":point,"scale":hi,"radii_mm":[ra*hi,rb*hi],"travel_mm":[u,v],"available_mm":d}),
        )))
    }
}

pub(in crate::modeling::fillet) struct Reports {
    pub rows: Vec<Value>,
    pub sampled: offset::Samples,
    pub smooth: Vec<Value>,
    pub unchecked: Vec<[i32; 2]>,
    pub blocked: usize,
    pub(super) mixed: Mixed,
}
impl Group {
    pub(in crate::modeling::fillet) fn reports(
        self,
        linear: &BTreeMap<i32, Candidate>,
        widths: Option<&BTreeMap<i32, P2>>,
    ) -> Reports {
        let mut rows = vec![];
        let mut blocked = 0;
        let mut mixed = Mixed::default();
        let mut unchecked = std::collections::BTreeSet::new();
        self.sampled.peers(&mut unchecked);
        self.generator_reports(
            linear,
            widths,
            &mut mixed,
            &mut unchecked,
            &mut blocked,
            &mut rows,
        );
        for a in &self.checks {
            mixed.resolved.insert(a.index);
            let mut row = a.row();
            let mut scales = a.radii.map(|r| a.limit.unwrap_or(f64::INFINITY) / r);
            let mut events = [Value::Null, Value::Null];
            for (i, &face) in a.faces.iter().enumerate() {
                for k in 0..2 {
                    if let Some(event) = mixed.events.get(&(a.index, face, k))
                        && event.limit <= scales[k]
                    {
                        scales[k] = event.limit;
                        events[k] = event.detail.clone();
                    }
                }
                for b in &self.checks {
                    if a.index == b.index {
                        continue;
                    }
                    let Some(j) = b.faces.iter().position(|&f| f == face) else {
                        continue;
                    };
                    if a.limit == Some(0.) || b.limit == Some(0.) {
                        if a.index < b.index {
                            blocked += 1;
                        }
                        continue;
                    }
                    for k in 0..2 {
                        match a.compete(i, b, j, k) {
                            Ok(Some((s, event))) if s <= scales[k] => {
                                scales[k] = s;
                                events[k] = event;
                            }
                            Err(_) => {
                                unchecked.insert([a.index.min(b.index), a.index.max(b.index)]);
                            }
                            _ => {}
                        }
                    }
                }
                for (&key, b) in linear {
                    let Some(side) = b.strips.iter().find(|s| s.face_id() == face) else {
                        continue;
                    };
                    if a.limit == Some(0.) || b.strips.iter().any(|s| s.width() == 0.) {
                        blocked += 1;
                        continue;
                    }
                    let rates = widths.map_or([b.factor * a.radii[0]; 2], |w| w[&key]);
                    let Ok(matches) = a.mixed(i, b, side, rates) else {
                        unchecked.insert([a.index.min(b.index), a.index.max(b.index)]);
                        continue;
                    };
                    for (k, event) in matches.into_iter().enumerate() {
                        let Some(event) = event else {
                            continue;
                        };
                        if event.scale <= scales[k] {
                            scales[k] = event.scale;
                            events[k] = event.info(b.index, a.indices[i], false);
                        }
                        let limit = if widths.is_none() {
                            event.scale * a.radii[k]
                        } else {
                            event.scale
                        };
                        let id = (b.index, face, k);
                        if mixed.events.get(&id).is_none_or(|v| limit < v.limit) {
                            mixed.events.insert(
                                id,
                                Reverse {
                                    limit,
                                    detail: event.info(a.index, a.indices[i], true),
                                    remaining: event.remaining,
                                },
                            );
                        }
                    }
                }
            }
            row["local_limit_mm"] = json!(scales[1] * a.radii[1]);
            row["control_scale_limits"] = json!([scales[1], scales[0]]);
            row["reaches_boundary"] = json!(
                scales[1] <= 1. + EPS
                    || row["rolling_support"]["cases"]
                        .as_array()
                        .is_some_and(|cases| cases.iter().any(|c| c["status"] != "inside_trims"))
            );
            row["first_peer_contact"] = events[1].take();
            row["min_control_peer_contact"] = events[0].take();
            rows.push(row);
        }
        Reports {
            rows,
            smooth: self.smooth,
            sampled: self.sampled,
            unchecked: unchecked.into_iter().collect(),
            blocked,
            mixed,
        }
    }
}
