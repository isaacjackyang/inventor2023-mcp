//! Intersections of circular cylinders and planar faces, including oblique
//! ellipses and slots interrupting an otherwise continuous cylindrical wall.
//! The incidence table drives both cap subdivision and wall reconstruction.
use super::*;
mod clip;
mod slope;
pub(super) use clip::Clip;
use clip::Height;
pub(super) use slope::Slope;
type Id = u32;
#[derive(Clone)]
pub(in crate::modeling::reconstruction) struct Trace {
    pub key: Id,
    pub pts: Vec<P3>,
    pub curved: bool,
}
pub(in crate::modeling::reconstruction) struct Surface {
    pub origin: P3,
    pub axis: P3,
    pub radius: Option<f64>,
    pub wires: Vec<Vec<Trace>>,
    pub area: Option<f64>,
}
impl Surface {
    fn edges(&self) -> impl Iterator<Item = &Trace> {
        self.wires.iter().flatten()
    }
    fn check_area(&self, a: f64) -> Result<()> {
        if let Some(v) = self.area {
            ensure!(
                (a - v).abs() < 0.0001 + v * 1e-5,
                "Inconsistent trimmed face area {a} vs {v}"
            )
        }
        Ok(())
    }
}
pub(in crate::modeling::reconstruction) fn native(b: &Obj, p: &Reconstruct) -> Result<Value> {
    ensure!(
        b.flag("IsSolid")? && b.obj("FaceShells")?.int("Count")? == 1,
        "Expected one closed shell"
    );
    let fs = b.obj("Faces")?;
    let count = fs.int("Count")?;
    ensure!((3..=256).contains(&count), "Too many inclined faces");
    let mut list = vec![];
    let mut total = 0;
    for i in 1..=count {
        let face = fs.item(i)?;
        let (origin, axis, radius) = match face.int("SurfaceType")? {
            5890 => (
                xyz(&face.obj("PointOnFace")?)?,
                select::normal(&face)?,
                None,
            ),
            5891 => {
                ensure!(
                    select::radial_inward(&face)?,
                    "Expected inward cylindrical cuts"
                );
                let g = face.obj("Geometry")?;
                (
                    xyz(&g.obj("BasePoint")?)?,
                    unit(inspect::vector(&g.obj("AxisVector")?)?)?,
                    Some(g.number("Radius")? * 10.),
                )
            }
            _ => bail!("Require planes and inward cylinders"),
        };
        let loops = face.obj("EdgeLoops")?;
        ensure!(
            (1..=64).contains(&loops.int("Count")?),
            "Unsupported loop count"
        );
        let mut wires = vec![];
        for j in 1..=loops.int("Count")? {
            let edges = loops.item(j)?.obj("Edges")?;
            let n = edges.int("Count")?;
            total += n;
            ensure!(
                (1..=256).contains(&n) && total <= 4096,
                "Inclined input too large"
            );
            let mut wire = vec![];
            for k in 1..=n {
                let e = edges.item(k)?;
                let key = e.int("TransientKey")? as Id;
                let pts = match e.int("GeometryType")? {
                    5122 | 5123 => vec![
                        xyz(&e.obj("StartVertex")?.obj("Point")?)?,
                        xyz(&e.obj("StopVertex")?.obj("Point")?)?,
                    ],
                    5124..=5127 => e.obj("Evaluator")?.edge_samples(16)?,
                    _ => bail!("Unsupported conic trim"),
                };
                wire.push(Trace {
                    key,
                    curved: pts.len() > 2,
                    pts,
                });
            }
            wires.push(wire)
        }
        list.push(Surface {
            origin,
            axis,
            radius,
            wires,
            area: Some(face.obj("Evaluator")?.number("Area")? * 100.),
        })
    }
    plan(&list, Some(b.precise_volume_cm3()? * 1000.), p)
}
#[derive(Clone, Copy)]
struct Strip {
    key: Id,
    start: f64,
    span: f64,
    height: Height,
    cosine: f64,
}
#[derive(Clone, Copy)]
struct Chord {
    a: P3,
    b: P3,
    extra: f64,
}
#[derive(Default)]
struct Reconstruction {
    core: Core,
    // Areas are signed in the ordering a -> b, relative to the panel normal.
    chords: BTreeMap<Id, Vec<Chord>>,
    round: BTreeMap<Id, (P3, f64)>,
    drills: Vec<Wall>,
    oblique: usize,
    mouths: BTreeMap<Id, slope::Mouth>,
}
fn theta(f: Frame, p: P3) -> f64 {
    let [x, y] = f.xy(p);
    y.atan2(x).rem_euclid(TAU)
}
fn radial(f: Frame, r: f64, t: f64) -> P3 {
    f.world([r * t.cos(), r * t.sin()], 0.)
}
fn arc_span(frame: Frame, base: P3, e: &Trace) -> Result<(f64, f64)> {
    let mut angles = e.pts.iter().map(|&pt| theta(frame, sub(pt, base)));
    let start = angles.next().context("Empty arc")?;
    let mut prev = start;
    let mut span = 0.;
    for a in angles {
        let dt = (a - prev + PI).rem_euclid(TAU) - PI;
        ensure!(
            dt.abs() > 1e-10 && dt.abs() < PI - 1e-8 && span * dt >= 0.,
            "Non-monotone angular trim"
        );
        span += dt;
        prev = a
    }
    ensure!(
        span.abs() > 1e-7 && span.abs() <= TAU + 1e-7,
        "Invalid arc length"
    );
    Ok((if span < 0. { prev } else { start }, span.abs()))
}
impl Reconstruction {
    fn cylinder(
        &mut self,
        s: &Surface,
        owners: &BTreeMap<Id, &Surface>,
        vertices: &[P3],
    ) -> Result<()> {
        let f = Frame::new(s.axis, None)?;
        let r = s.radius.context("Missing radius")?;
        positive(r)?;
        let z = f.z;
        let base = s.origin;
        let mut strips = vec![];
        let mut ticks = vec![];
        let mut generators = vec![];
        for e in s.edges() {
            for &v in &e.pts {
                ensure!(
                    (select::norm(cross(z, sub(v, base))) - r).abs() < EPS,
                    "Trim leaves cylinder"
                )
            }
            if !e.curved {
                ensure!(
                    parallel(unit(sub(e.pts[0], e.pts[1]))?, z),
                    "Invalid cylinder generator"
                );
                generators.extend_from_slice(&e.pts);
                // An internal seam need not be a split on a circular cap.
                if owners.contains_key(&e.key) {
                    ticks.push(theta(f, sub(e.pts[0], base)))
                }
                continue;
            }
            let panel = owners.get(&e.key).context("Unknown cap edge")?;
            let n = panel.axis;
            let cosine = dot(n, z);
            ensure!(cosine.abs() > 1e-5, "Axially parallel rim plane");
            let height = Height {
                offset: dot(n, sub(panel.origin, base)) / cosine,
                gradient: sub(z, mul(n, 1. / cosine)),
            };
            let (start, span) = arc_span(f, base, e)?;
            if !parallel(n, z) {
                self.oblique += 1;
                ensure!(
                    vertices.iter().all(|&p| dot(n, sub(p, panel.origin)) < EPS),
                    "Oblique rim must be on an exterior support plane"
                )
            }
            if span < TAU - 1e-7 {
                ticks.extend([start, (start + span).rem_euclid(TAU)])
            }
            strips.push(Strip {
                key: e.key,
                start,
                span,
                height,
                cosine,
            })
        }
        ensure!(
            (2..=128).contains(&strips.len()),
            "Missing cylinder boundaries"
        );
        if strips.len() == 2
            && strips
                .iter()
                .all(|a| a.span > TAU - 1e-7 && select::norm(a.height.gradient) < 1e-8)
        {
            let [a, b] = [strips[0], strips[1]].map(|t| add(base, mul(z, t.height.offset)));
            let h = distance(a, b);
            ensure!(h > EPS, "Zero length drill");
            for (e, c) in strips.iter().zip([a, b]) {
                self.round.insert(e.key, (c, r));
            }
            self.drills.push(Wall {
                a,
                b,
                r,
                end_r: r,
                inward: true,
                sweep: TAU,
                moment: [0.; 3],
            });
            let area = TAU * r * h;
            self.core.area += area;
            self.core.volume -= area * r / 3.;
            return s.check_area(area);
        }
        if strips.len() == 2 && strips.iter().all(|a| a.span > TAU - 1e-7) {
            return self.complete_bore(s, [strips[0], strips[1]], owners);
        }
        if ticks.is_empty() {
            ticks.push(0.)
        }
        ticks.sort_by(f64::total_cmp);
        ticks.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
        if ticks.len() > 1 && ticks[0] + TAU - ticks[ticks.len() - 1] < 1e-7 {
            ticks.pop();
        }
        ticks.push(ticks[0] + TAU);
        let mut area = 0.;
        for pair in ticks.windows(2) {
            let span = pair[1] - pair[0];
            let count = ((span / (PI / 2.) - 1e-8).ceil() as usize).max(1);
            let step = span / count as f64;
            for i in 0..count {
                let t = pair[0] + step * (i as f64 + 0.5);
                let x = radial(f, 1., t);
                let mut active = strips
                    .iter()
                    .filter(|s| (t - s.start).rem_euclid(TAU) < s.span)
                    .copied()
                    .collect::<Vec<_>>();
                active.sort_by(|a, b| {
                    a.height
                        .value(mul(x, r))
                        .total_cmp(&b.height.value(mul(x, r)))
                });
                ensure!(active.len() % 2 == 0, "Odd number of trims at a station");
                for ends in active.as_chunks::<2>().0 {
                    area += self.band(
                        Band {
                            base,
                            f,
                            r,
                            t,
                            d: step / 2.,
                            ends: [ends[0], ends[1]],
                        },
                        &generators,
                    )?;
                }
            }
        }
        ensure!(area > EPS, "Empty cylinder");
        s.check_area(area)
    }
    fn band(&mut self, section: Band, generators: &[P3]) -> Result<f64> {
        let Band {
            base,
            f,
            r,
            t,
            d,
            ends: [lo, hi],
        } = section;
        let x = radial(f, 1., t);
        let y = cross(f.z, x);
        let limits = |e: Strip| e.height.range(x, r, d);
        let a = limits(lo)[0];
        let b = limits(hi)[1];
        let h = hi.height.diff(lo.height);
        ensure!(
            b - a > EPS && h.range(x, r, d)[0] >= -EPS,
            "Crossed axial limits"
        );
        let u = radial(f, r, t - d);
        let v = radial(f, r, t + d);
        let (sn, cs) = d.sin_cos();
        let segment = r * r * (d - sn * cs);
        let mut side = |s: Strip| {
            let lift = |v| add(add(base, v), mul(f.z, s.height.value(v)));
            let (p, q) = (lift(u), lift(v));
            self.chords.entry(s.key).or_default().push(Chord {
                a: p,
                b: q,
                extra: segment / s.cosine,
            });
            [p, q]
        };
        let [p, q] = side(lo);
        let [s, t] = side(hi);
        let mut ring = vec![];
        for (start, end) in [(q, t), (s, p)] {
            ring.push(start);
            if close(start, end) {
                continue;
            }
            let dir = unit(sub(end, start))?;
            let mut split = generators
                .iter()
                .filter(|&&v| {
                    dot(sub(v, start), dir) > EPS
                        && dot(sub(end, v), dir) > EPS
                        && select::norm(cross(sub(v, start), dir)) < EPS
                })
                .copied()
                .collect::<Vec<_>>();
            split.sort_by(|a, b| dot(dir, *a).total_cmp(&dot(dir, *b)));
            split.dedup_by(|a, b| close(*a, *b));
            ring.extend(split);
            ring.push(end)
        }
        ensure!(
            ring.len() >= 3 && self.core.patches.len() < 192,
            "Degenerate or excessive chord faces"
        );
        self.core.base.planes.push(Plane {
            n: mul(x, -1.),
            loops: vec![Boundary3::Polygon(ring)],
        });
        let c = add(base, mul(f.z, a));
        let shift = |s: Strip| Height {
            offset: s.height.offset - a,
            ..s.height
        };
        let clip = Clip {
            lower: shift(lo),
            upper: shift(hi),
        };
        self.core.patches.push(Patch {
            rim: Rim {
                c,
                p: add(c, u),
                q: add(c, v),
                mid: add(c, mul(x, r)),
                r,
                sweep: 2. * d,
            },
            end: add(base, mul(f.z, b)),
            cut: true,
            clip: Some(clip),
        });
        // Integral over the original inward cylindrical wall. The unit
        // radius at angle phi is x*cos(phi)+y*sin(phi), -d <= phi <= d.
        let (hx, hy) = (r * dot(x, h.gradient), r * dot(y, h.gradient));
        let area = r * (2. * d * h.offset + 2. * sn * hx);
        let normal = add(
            mul(x, 2. * sn * h.offset + (d + sn * cs) * hx),
            mul(y, (d - sn * cs) * hy),
        );
        self.core.volume -= r * (area + dot(base, normal)) / 3.;
        self.core.area += area;
        Ok(area)
    }
    fn panel(&mut self, s: &Surface) -> Result<()> {
        let n = s.axis;
        let mut loops = vec![];
        let mut details = vec![];
        let mut correction = 0.;
        for wire in &s.wires {
            if wire.len() == 1
                && let Some(m) = self.mouths.remove(&wire[0].key)
            {
                if m.opening {
                    self.core
                        .slopes
                        .get_mut(&m.drill)
                        .context("Missing slope")?
                        .panels[m.end] = Some(self.core.base.planes.len());
                    correction -= m.area;
                    continue;
                }
                ensure!(s.wires.len() == 1, "Invalid blind floor");
                self.core.area += m.area;
                self.core.volume += m.area * dot(s.origin, n) / 3.;
                return s.check_area(m.area);
            }
            if wire.len() == 1
                && let Some(&(c, r)) = self.round.get(&wire[0].key)
            {
                loops.push(Boundary3::Circle(c, r));
                details.push((PI * r * r, 0.));
                continue;
            }
            let mut pieces = vec![];
            for e in wire {
                if e.curved {
                    pieces.extend(self.chords.remove(&e.key).context("Unpaired curved trim")?);
                } else {
                    pieces.push(Chord {
                        a: e.pts[0],
                        b: e.pts[1],
                        extra: 0.,
                    })
                }
            }
            ensure!((3..=256).contains(&pieces.len()), "Bad chord count");
            let mut e = pieces.pop().context("Empty boundary")?;
            let mut ring = vec![];
            let start = e.a;
            let mut area = 0.;
            let mut extra = 0.;
            loop {
                ring.push(e.a);
                area += dot(n, cross(sub(e.a, start), sub(e.b, start))) / 2.;
                extra += e.extra;
                if pieces.is_empty() {
                    ensure!(close(e.b, start), "Open chord loop");
                    break;
                }
                ensure!(!close(e.b, start), "Premature closure");
                let i = pieces
                    .iter()
                    .position(|p| close(p.a, e.b) || close(p.b, e.b))
                    .context("Disconnected chord loop")?;
                let mut next = pieces.swap_remove(i);
                if !close(next.a, e.b) {
                    std::mem::swap(&mut next.a, &mut next.b);
                    next.extra = -next.extra
                }
                e = next;
            }
            ensure!(
                area.abs() > EPS && area.signum() == (area + extra).signum(),
                "Collapsed chord loop"
            );
            loops.push(Boundary3::Polygon(ring));
            details.push((area.abs(), extra * area.signum()))
        }
        let largest = |real: bool| {
            details
                .iter()
                .enumerate()
                .max_by(|(_, a), (_, b)| {
                    let size = |v: &(f64, f64)| if real { v.0 + v.1 } else { v.0 };
                    size(a).total_cmp(&size(b))
                })
                .map(|(i, _)| i)
        };
        let outer = largest(false).context("Missing inclined panel")?;
        ensure!(largest(true) == Some(outer), "Chord changes loop nesting");
        let delta = correction + 2. * details[outer].1 - details.iter().map(|a| a.1).sum::<f64>();
        let area = self.core.area;
        self.core.cap(&Plane { n, loops }, [0.; 3], &[])?;
        self.core.area += delta;
        ensure!(self.core.area > area + EPS, "Invalid trimmed panel area");
        self.core.volume += dot(s.origin, n) * delta / 3.;
        s.check_area(self.core.area - area)
    }
}
struct Band {
    base: P3,
    f: Frame,
    r: f64,
    t: f64,
    d: f64,
    ends: [Strip; 2],
}
pub(in crate::modeling::reconstruction) fn plan(
    faces: &[Surface],
    measured: Option<f64>,
    p: &Reconstruct,
) -> Result<Value> {
    ensure!(
        matches!(
            p.mode,
            None | Some(RecoveryMode::Auto | RecoveryMode::Hybrid)
        ) && p.bore_stages.as_ref().is_none_or(Vec::is_empty)
            && p.turn_diameters.as_ref().is_none_or(Vec::is_empty),
        "Use hybrid mode for inclined cuts"
    );
    let mut owners = BTreeMap::new();
    let mut vertices = vec![];
    for s in faces.iter().filter(|s| s.radius.is_none()) {
        for e in s.edges() {
            ensure!(
                e.pts
                    .iter()
                    .all(|&v| dot(s.axis, sub(v, s.origin)).abs() < EPS),
                "Off-plane trim"
            );
            vertices.extend_from_slice(&e.pts);
            if e.curved {
                ensure!(
                    owners.insert(e.key, s).is_none(),
                    "Conic shared between planes"
                )
            }
        }
    }
    let mut result = Reconstruction::default();
    let mut seen = HashSet::new();
    for (i, s) in faces.iter().enumerate().filter(|(_, s)| s.radius.is_some()) {
        for e in s.edges().filter(|e| e.curved) {
            ensure!(seen.insert(e.key), "Shared cylinder boundary")
        }
        result
            .cylinder(s, &owners, &vertices)
            .with_context(|| format!("Cylinder {}", i + 1))?;
    }
    ensure!(
        result.oblique > 0 && owners.len() == seen.len(),
        "Missing oblique intersection"
    );
    for (i, s) in faces.iter().enumerate().filter(|(_, s)| s.radius.is_none()) {
        result
            .panel(s)
            .with_context(|| format!("Panel {}", i + 1))?
    }
    let core = &mut result.core;
    for w in result.drills {
        core.bore(w, unit(sub(w.b, w.a))?)?
    }
    ensure!(
        core.ends.is_empty()
            && result.chords.is_empty()
            && result.mouths.is_empty()
            && core.volume > EPS,
        "Unmatched inclined caps"
    );
    if let Some(v) = measured {
        ensure!(
            (core.volume - v).abs() < 0.001 + 1e-6 * v,
            "Different source volumes {} vs {v}",
            core.volume
        )
    }
    let mut plan = write::recipe(core, measured, p)?;
    plan["model"]["oblique_edges"] = json!(result.oblique);
    Ok(plan)
}
