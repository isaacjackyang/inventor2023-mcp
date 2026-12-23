//! Reconstruct a coaxial analytic profile, including minor ring fillets.
//! Non-circular trims must also agree with a longitudinal cut and the exact
//! meridian. The spline intersection itself is never used as a polyline.
use super::*;
use infer::{Disk, Frame, gap};
use outline::{Arc, Segment};
mod measure;
mod recipe;

#[derive(Clone, Copy)]
pub(super) enum Kind {
    Plane,
    Line { r: f64, slope: f64, inward: bool },
    Ring { major: f64, minor: f64 },
}
pub(super) struct Face {
    pub base: P3,
    pub axis: P3,
    pub reversed: bool,
    pub kind: Kind,
    pub rims: Vec<(P3, f64, P3, f64)>,
    pub samples: Vec<P3>,
}
pub(super) fn has_torus(b: &Obj) -> Result<bool> {
    let fs = b.obj("Faces")?;
    let count = fs.int("Count")?;
    if count > 160 {
        return Ok(false);
    }
    for i in 1..=count {
        if fs.item(i)?.int("SurfaceType")? == 5895 {
            return Ok(true);
        }
    }
    Ok(false)
}
// Re-integrate a single planar milling boundary from the actual trim curves.
// Use two resolutions on the same closed walk. Do not substitute an analytic
// area inferred from the proposed replacement part.
fn planar_integral(mut edges: Vec<Vec<P3>>, n: P3) -> Result<f64> {
    let mut chain = edges.pop().context("Missing boundary")?;
    let start = chain[0];
    while !edges.is_empty() {
        let last = *chain.last().unwrap();
        ensure!(!close(last, start), "Multiple or closed milling loops");
        let i = edges
            .iter()
            .position(|e| close(e[0], last) || close(e[e.len() - 1], last))
            .context("Open milling loop")?;
        let mut e = edges.swap_remove(i);
        if !close(e[0], last) {
            e.reverse()
        }
        chain.extend(e.into_iter().skip(1));
    }
    ensure!(
        close(*chain.last().unwrap(), start),
        "Missing boundary closure"
    );
    let mut areas = [0., 0.];
    // Curved edges have 256 intervals. Every second point on each curved
    // edge is used in the coarser pass, without skipping a corner.
    for (i, step) in [1, 2].into_iter().enumerate() {
        let mut sum = 0.;
        let mut j = 0;
        while j + 1 < chain.len() {
            let a = sub(chain[j], start);
            let k = (j + step).min(chain.len() - 1);
            sum += dot(cross(a, sub(chain[k], start)), n);
            j = k;
        }
        areas[i] = sum.abs() * 0.5;
    }
    ensure!(
        (areas[0] - areas[1]).abs() < 0.0005 + areas[0] * 1e-6,
        "Planar trim area failed to converge"
    );
    Ok(areas[0])
}

#[derive(Clone, Copy)]
pub(super) struct Readings {
    volume: f64,
    area: f64,
    correction: f64,
    side: f64,
}
pub(super) fn native(b: &Obj, p: &Reconstruct) -> Result<Value> {
    ensure!(
        b.flag("IsSolid")? && b.obj("FaceShells")?.int("Count")? == 1,
        "Expected one closed solid"
    );
    let faces = b.obj("Faces")?;
    let count = faces.int("Count")?;
    ensure!((3..=160).contains(&count), "Invalid lathe face count");
    let mut inputs = vec![];
    let mut area = 0.;
    let mut correction = 0.;
    let mut side = 0.;
    let mut budget = 0;
    for i in 1..=count {
        let f = faces.item(i)?;
        let g = f.obj("Geometry")?;
        let axis = || unit(inspect::vector(&g.obj("AxisVector")?)?);
        let (kind, base, axis) = match f.int("SurfaceType")? {
            5890 => (
                Kind::Plane,
                xyz(&f.obj("PointOnFace")?)?,
                select::normal(&f)?,
            ),
            ty @ (5891 | 5893) => {
                let slope = if ty == 5891 {
                    0.
                } else {
                    g.number("HalfAngle")?.abs().tan()
                        * if g.flag("IsExpanding")? { 1. } else { -1. }
                };
                (
                    Kind::Line {
                        r: g.number("Radius")? * 10.,
                        slope,
                        inward: select::radial_inward(&f)?,
                    },
                    xyz(&g.obj("BasePoint")?)?,
                    axis()?,
                )
            }
            5895 => (
                Kind::Ring {
                    major: g.number("MajorRadius")? * 10.,
                    minor: g.number("MinorRadius")? * 10.,
                },
                xyz(&g.obj("CenterPoint")?)?,
                axis()?,
            ),
            _ => bail!("Use planes, cylinders, cones and ring tori"),
        };
        let reversed = if let Kind::Ring { major, .. } = kind {
            let pt = xyz(&f.obj("PointOnFace")?)?;
            let v = sub(pt, base);
            let u = unit(sub(v, mul(axis, dot(axis, v))))?;
            let n = unit(sub(v, mul(u, major)))?;
            dot(middle::face_normal(&f, pt)?, n) < 0.
        } else {
            false
        };
        let mut face = Face {
            kind,
            base,
            axis,
            reversed,
            rims: vec![],
            samples: vec![],
        };
        let face_area = f.obj("Evaluator")?.number("Area")? * 100.;
        area += face_area;
        let mut trims = vec![];
        let planar = matches!(kind, Kind::Plane);
        let edges = f.obj("Edges")?;
        budget += edges.int("Count")?;
        ensure!(budget <= 1024, "Too many lathe edges");
        for j in 1..=edges.int("Count")? {
            let e = edges.item(j)?;
            let ev = e.obj("Evaluator")?;
            let start = face.samples.len();
            match e.int("GeometryType")? {
                5122 | 5123 => {
                    face.samples
                        .push(xyz(&e.obj("StartVertex")?.obj("Point")?)?);
                    face.samples.push(xyz(&e.obj("StopVertex")?.obj("Point")?)?);
                }
                5124 | 5125 => {
                    let g = e.obj("Geometry")?;
                    let c = xyz(&g.obj("Center")?)?;
                    let r = g.number("Radius")? * 10.;
                    let n = unit(inspect::vector(&g.obj("Normal")?)?)?;
                    let [lo, hi] = ev.out_numbers::<2>("GetParamExtents")?;
                    face.rims.push((c, r, n, ev.length_mm(lo, hi)? / r));
                    face.samples.extend(ev.edge_samples(8)?);
                }
                5126..=5128 => {
                    face.samples
                        .extend(ev.edge_samples(if planar { 256 } else { 64 })?)
                }
                _ => bail!("Unsupported lathe edge"),
            }
            if planar {
                let pts = &face.samples[start..];
                if let &[a, b] = pts {
                    trims.push(vec![a, mul(add(a, b), 0.5), b]);
                } else {
                    trims.push(pts.to_vec());
                }
            }
        }
        if planar && face.rims.is_empty() {
            let a = planar_integral(trims, axis)?;
            ensure!(
                (a - face_area).abs() < 0.001 + face_area * 2e-4,
                "Inconsistent plane area {a} vs {face_area}"
            );
            correction += a - face_area;
            side += a;
        }
        inputs.push(face);
    }
    plan(
        inputs,
        Some(Readings {
            volume: b.precise_volume_cm3()? * 1000.,
            area,
            correction,
            side,
        }),
        p,
    )
}

#[derive(Clone, Copy, Debug, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Cut {
    None,
    Flat {
        offset_mm: f64,
        normal: P3,
    },
    Slot {
        width_mm: f64,
        depth_mm: f64,
        normal: P3,
        end_mm: f64,
        floor_mm: f64,
    },
}
impl Cut {
    fn edited(self, edit: Option<&RoundEdit>) -> Result<Self> {
        Ok(match (self, edit) {
            (c, None) => c,
            (
                Self::Flat {
                    offset_mm: old,
                    normal,
                },
                Some(RoundEdit::Flat {
                    expected_offset_mm,
                    offset_mm,
                }),
            ) => {
                ensure!((old - expected_offset_mm).abs() < EPS, "Stale flat offset");
                positive(*offset_mm)?;
                Cut::Flat {
                    offset_mm: *offset_mm,
                    normal,
                }
            }
            (
                Self::Slot {
                    width_mm: w,
                    depth_mm: d,
                    normal,
                    end_mm,
                    floor_mm,
                },
                Some(RoundEdit::Slot {
                    expected_width_mm,
                    expected_depth_mm,
                    width_mm,
                    depth_mm,
                }),
            ) => {
                ensure!(
                    (w - expected_width_mm).abs() < EPS && (d - expected_depth_mm).abs() < EPS,
                    "Stale slot dimensions"
                );
                positive(*width_mm)?;
                positive(*depth_mm)?;
                Cut::Slot {
                    width_mm: *width_mm,
                    depth_mm: *depth_mm,
                    normal,
                    end_mm,
                    floor_mm: end_mm + (floor_mm - end_mm).signum() * depth_mm,
                }
            }
            _ => bail!("Cut type does not match the recovered part"),
        })
    }
    fn normal(self, default: P3) -> P3 {
        match self {
            Self::None => default,
            Self::Slot { normal, .. } | Self::Flat { normal, .. } => normal,
        }
    }
    fn active(self, z: f64) -> bool {
        match self {
            Self::None => false,
            Self::Flat { .. } => true,
            Self::Slot {
                floor_mm, end_mm, ..
            } => (z - floor_mm) * (end_mm - floor_mm) > 0.,
        }
    }
    fn span(self) -> f64 {
        match self {
            Self::None => 0.,
            Self::Flat { offset_mm, .. } => offset_mm,
            Self::Slot { width_mm, .. } => width_mm / 2.,
        }
    }
}
struct Profile {
    frame: Frame,
    origin: P3,
    path: Vec<Segment>,
    cut: Cut,
    samples: usize,
    deviation: f64,
}
struct WallArc {
    a: P2,
    b: P2,
    disk: Disk,
}
impl WallArc {
    fn arc(&self, a: P2, b: P2) -> Result<Arc> {
        let [z, r] = self.disk.center;
        let angle = |v: P2| (v[1] - r).atan2(v[0] - z);
        let start_rad = angle(a);
        let sweep_rad = (angle(b) - start_rad + PI).rem_euclid(TAU) - PI;
        ensure!(
            sweep_rad.abs() > 1e-7 && sweep_rad.abs() <= PI / 2. + 1e-6,
            "Use a monotone round up to 90 degrees"
        );
        let arc = Arc {
            disk: self.disk,
            start_rad,
            sweep_rad,
        };
        for i in 0..4 {
            let t = i as f64 * PI / 2.;
            ensure!(
                !arc.covers(t) || gap(a, arc.point(t)).min(gap(b, arc.point(t))) < EPS,
                "Round has an interior extremum"
            )
        }
        Ok(arc)
    }
}
impl Profile {
    fn read(faces: &[Face], p: &Reconstruct) -> Result<Self> {
        let first = faces
            .iter()
            .find(|f| matches!(f.kind, Kind::Ring { .. }))
            .context("No ring blend")?;
        let mut z = first.axis;
        if let Some(v) = p.axis {
            z = unit(v)?
        } else {
            let i = (0..3)
                .max_by(|&i, &j| z[i].abs().total_cmp(&z[j].abs()))
                .unwrap();
            if z[i] < 0. {
                z = mul(z, -1.)
            }
        }
        let frame = Frame::new(z, p.x_direction)?;
        let center = p.center_mm.unwrap_or_default();
        check::coord(center)?;
        let origin = sub(first.base, mul(z, dot(z, sub(first.base, center))));
        let axial = |point| dot(z, sub(point, origin));
        let section = |point| [axial(point), select::norm(cross(sub(point, origin), z))];
        let at = |s| add(origin, mul(z, s));
        let mut core = Body::default();
        let mut blends: Vec<WallArc> = vec![];
        let mut cuts = vec![];
        let mut caps = vec![];
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for f in faces {
            ensure!(!f.samples.is_empty(), "Missing face boundary");
            if matches!(f.kind, Kind::Plane) && !parallel(z, f.axis) {
                ensure!(
                    dot(z, f.axis).abs() < 1e-7 && f.rims.is_empty(),
                    "Cut must be parallel to the turning axis"
                );
                let d = dot(sub(f.base, origin), f.axis);
                let mut limits = [f64::INFINITY, f64::NEG_INFINITY];
                for &q in &f.samples {
                    ensure!(
                        (dot(sub(q, origin), f.axis) - d).abs() < 0.001,
                        "Off-plane cut boundary"
                    );
                    limits[0] = limits[0].min(axial(q));
                    limits[1] = limits[1].max(axial(q))
                }
                cuts.push((f.axis, d, limits));
                continue;
            }
            ensure!(parallel(z, f.axis), "Noncoaxial flank");
            let mut rims = vec![];
            for &(c, r, n, sweep) in &f.rims {
                ensure!(
                    parallel(z, n)
                        && section(c)[1] < EPS
                        && r > EPS
                        && sweep > 0.
                        && sweep <= TAU + EPS,
                    "Invalid circular rim"
                );
                let q = [axial(c), r];
                if !rims.iter().any(|&v| gap(v, q) < EPS) {
                    rims.push(q)
                }
            }
            ensure!(!rims.is_empty(), "Missing lathe rim");
            if matches!(f.kind, Kind::Plane) {
                ensure!(
                    rims.len() <= 2 && rims.iter().all(|q| (axial(f.base) - q[0]).abs() < EPS),
                    "Invalid lathe cap"
                );
                rims.sort_by(|a, b| a[1].total_cmp(&b[1]));
                if !caps.iter().any(|(n, pts): &(P3, Vec<P2>)| {
                    close(*n, f.axis)
                        && pts.len() == rims.len()
                        && pts.iter().zip(&rims).all(|(a, b)| gap(*a, *b) < EPS)
                }) {
                    caps.push((f.axis, rims))
                }
                continue;
            }
            ensure!(
                section(f.base)[1] < EPS && rims.len() >= 2,
                "Missing or eccentric profile"
            );
            rims.sort_by(|a, b| a[0].total_cmp(&b[0]));
            let a = rims[0];
            let b = rims[rims.len() - 1];
            ensure!(b[0] - a[0] > EPS, "Empty axial span");
            lo = lo.min(a[0]);
            hi = hi.max(b[0]);
            let inward = match f.kind {
                Kind::Line { r, slope, inward } => {
                    ensure!(
                        rims.iter().all(|q| (q[1]
                            - r
                            - slope * dot(f.axis, sub(at(q[0]), f.base)))
                        .abs()
                            < EPS),
                        "Rim leaves cylinder or cone"
                    );
                    inward
                }
                Kind::Ring { major, minor } => {
                    let c = [axial(f.base), major];
                    ensure!(
                        major > minor + EPS
                            && minor > EPS
                            && rims.iter().all(|q| (gap(*q, c) - minor).abs() < EPS),
                        "Torus rim mismatch"
                    );
                    let edge = WallArc {
                        a,
                        b,
                        disk: Disk {
                            center: c,
                            radius: minor,
                        },
                    };
                    let arc = edge.arc(a, b)?;
                    let below = arc.mid()[1] < major;
                    // Convex or concave exterior rounds and rounds on bore walls
                    // are distinguished by the oriented surface normal.
                    let inward = below ^ f.reversed;
                    if !blends
                        .iter()
                        .any(|v| gap(v.a, a) < EPS && gap(v.b, b) < EPS)
                    {
                        blends.push(edge)
                    }
                    inward
                }
                Kind::Plane => unreachable!(),
            };
            if core.walls.iter().any(|w| {
                close(w.a, at(a[0]))
                    && close(w.b, at(b[0]))
                    && (w.r - a[1]).abs() < EPS
                    && (w.end_r - b[1]).abs() < EPS
                    && w.inward == inward
            }) {
                continue;
            }
            core.walls.push(Wall {
                a: at(a[0]),
                b: at(b[0]),
                r: a[1],
                end_r: b[1],
                sweep: TAU,
                inward,
                moment: [0.; 3],
            });
        }
        let cut = match cuts.as_slice() {
            [] => Cut::None,
            &[(normal, d, [a, b])] => {
                ensure!(
                    d > EPS && (lo - a).abs() < EPS && (hi - b).abs() < EPS,
                    "Expected a full length flat"
                );
                Cut::Flat {
                    normal,
                    offset_mm: d,
                }
            }
            &[(normal, d, [a, b]), (other, e, [c, h])] => {
                ensure!(
                    dot(normal, other) < -0.99999999
                        && d < -EPS
                        && (d - e).abs() < EPS
                        && (a - c).abs() < EPS
                        && (b - h).abs() < EPS
                        && b - a > EPS,
                    "Slot must be centered with matched parallel sides"
                );
                let (end_mm, floor_mm) = if (a - lo).abs() < EPS {
                    (lo, b)
                } else {
                    ensure!((b - hi).abs() < EPS, "Slot does not start at an end");
                    (hi, a)
                };
                ensure!(
                    floor_mm > lo + EPS && floor_mm < hi - EPS,
                    "Slot crosses entire blank"
                );
                Cut::Slot {
                    normal,
                    width_mm: -2. * d,
                    end_mm,
                    floor_mm,
                    depth_mm: (end_mm - floor_mm).abs(),
                }
            }
            _ => bail!("Unsupported side machining"),
        };
        let mut floor = false;
        for (n, rims) in caps {
            if let Cut::Slot {
                floor_mm, end_mm, ..
            } = cut
                && (rims[0][0] - floor_mm).abs() < EPS
            {
                ensure!(
                    !floor && dot(n, z) * (end_mm - floor_mm) > 0. && rims.len() == 1,
                    "Incorrect slot floor"
                );
                floor = true;
                continue;
            }
            core.planes.push(Plane {
                n,
                loops: rims
                    .into_iter()
                    .map(|[h, r]| Boundary3::Circle(at(h), r))
                    .collect(),
            });
        }
        ensure!(
            floor == matches!(cut, Cut::Slot { .. }),
            "Missing slot floor"
        );
        let points = turned::meridian(&core, frame, origin)?;
        let mut path: Vec<Segment> = vec![];
        for (&start, &end) in points.iter().zip(points.iter().cycle().skip(1)) {
            let arc = if let Some(i) = blends.iter().position(|s| {
                (gap(s.a, start) < EPS && gap(s.b, end) < EPS)
                    || (gap(s.a, end) < EPS && gap(s.b, start) < EPS)
            }) {
                Some(blends.swap_remove(i).arc(start, end)?)
            } else {
                None
            };
            let edge = Segment { start, end, arc };
            for (i, &v) in path.iter().enumerate() {
                ensure!(
                    edge.separate(
                        v,
                        i + 1 == path.len() || (i == 0 && path.len() + 1 == points.len())
                    ),
                    "Self-intersecting rounded section"
                );
            }
            path.push(edge);
        }
        ensure!(blends.is_empty(), "Missing profile fillet");
        let mut samples = 0;
        let mut deviation = 0_f64;
        let dir = cut.normal(frame.x);
        for f in faces {
            for &pt in &f.samples {
                let q = section(pt);
                let x = dot(dir, sub(pt, origin));
                let mut d = path
                    .iter()
                    .map(|s| s.distance(q))
                    .fold(f64::INFINITY, f64::min);
                match cut {
                    Cut::Slot {
                        floor_mm, width_mm, ..
                    } => {
                        if (q[0] - floor_mm).abs() < EPS
                            && x.abs() <= width_mm / 2. + EPS
                            && matches!(f.kind, Kind::Plane)
                        {
                            d = 0.
                        }
                        if cut.active(q[0]) && (q[0] - floor_mm).abs() > EPS {
                            d = d.max(width_mm / 2. - x.abs())
                        }
                    }
                    Cut::Flat { offset_mm, .. } => d = d.max(x - offset_mm),
                    Cut::None => (),
                }
                samples += 1;
                deviation = deviation.max(d)
            }
        }
        ensure!(
            deviation < 0.001,
            "Boundary departs from the rounded profile by {deviation} mm"
        );
        Ok(Self {
            frame,
            origin,
            path,
            cut,
            samples,
            deviation,
        })
    }
}

pub(super) fn plan(faces: Vec<Face>, measured: Option<Readings>, p: &Reconstruct) -> Result<Value> {
    ensure!(
        matches!(
            p.mode.unwrap_or(RecoveryMode::Auto),
            RecoveryMode::Auto | RecoveryMode::Rounded
        ) && p.bores.as_ref().is_none_or(Vec::is_empty)
            && p.bore_stages.as_ref().is_none_or(Vec::is_empty)
            && p.turn_diameters.as_ref().is_none_or(Vec::is_empty),
        "Rounded profiles support round_cut edits only"
    );
    let factors = p.factors.unwrap_or([1.; 3]);
    let [sx, sy, sz] = factors;
    ensure!(
        sx == sy && factors.iter().all(|v| (1e-5..=1e4).contains(v)),
        "Use equal radial factors and a positive axial scale"
    );
    let profile = Profile::read(&faces, p)?;
    let center = p.center_mm.unwrap_or_default();
    let origin = add(center, mul(sub(profile.origin, center), sx));
    let source = measure::compute(&profile, profile.cut, profile.origin, 1., 1.)?;
    if let Some(Readings {
        volume: vol,
        area,
        correction,
        side,
    }) = measured
    {
        ensure!(
            (source.volume - vol).abs() < 0.001 + vol * 1e-5,
            "Lathe volume mismatch {} vs {vol}",
            source.volume
        );
        ensure!(
            (source.side_area - side).abs() < 0.001 + side * 1e-6,
            "Trimmed side area mismatch {} vs {side}",
            source.side_area
        );
        ensure!(
            (source.area - area).abs() < 0.001 + area * 1e-4
                && (source.area - area - correction).abs() < 0.001 + area * 1e-5,
            "Lathe area mismatch {} vs {area}",
            source.area
        )
    }
    let cut = profile.cut.edited(p.round_cut.as_ref())?;
    let scaled = measure::compute(&profile, cut, origin, sx, sz)?;
    let (recipe, features) = recipe::steps(&profile, cut, origin, sx, sz)?;
    Ok(
        json!({"method":"rounded","body_count":1,"recipe":recipe,"features":features,
        "model":{"frame":profile.frame,"origin_mm":profile.origin,"scaled_origin_mm":origin,"section":profile.path,"cut":profile.cut,"edited_cut":cut,
        "boundary_samples":profile.samples,"max_trim_deviation_mm":profile.deviation,"removed_volume_mm3":scaled.removed},
        "source_volume_mm3":source.volume,"source_area_mm2":source.area,"measured_source_volume_mm3":measured.map(|s|s.volume),
        "measured_source_area_mm2":measured.map(|s|s.area),"verified_source_area_mm2":measured.map(|s|s.area+s.correction),"trimmed_side_area_mm2":source.side_area,"measured_side_area_mm2":measured.map(|s|s.side),"volume_mm3":scaled.volume,"edited_volume_mm3":scaled.volume/(sx*sx*sz),
        "area_mm2":scaled.area,"bounds_mm":scaled.bounds,"centroid_mm":scaled.centroid,"elliptical_cuts":false,
        "factors":factors,"center_mm":center,"scope":"Coaxial lathe section with circular ring blends and optional flat or centered end slot. Cut sizes before scaling. The resulting meridian is elliptical when axial and radial factors differ. Thread metadata is not reconstructed."}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn milling_trim_must_close() -> Result<()> {
        let (a, b, c, d) = ([0.; 3], [3., 0., 0.], [3., 4., 0.], [0., 4., 0.]);
        let mut e = vec![];
        for (x, y) in [(a, b), (d, c), (c, b), (a, d)] {
            e.push(vec![x, mul(add(x, y), 0.5), y])
        }
        let n = [0., 0., 1.];
        assert_eq!(planar_integral(e.clone(), n)?, 12.);
        e.pop();
        assert!(planar_integral(e, n).is_err());
        Ok(())
    }
}
