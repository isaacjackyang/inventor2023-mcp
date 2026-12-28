//! A small, bounded Part 21 reader for analytic, single-product B-reps.
//! Strings, comments, presentation and pcurves are not executed or resolved externally.
use super::*;
mod inclined;
use polyhedron::hybrid::inclined as bevel;
use std::io::Read;
type Id = u32;
fn reference(s: &str) -> Result<Id> {
    let id = s
        .strip_prefix('#')
        .context("Expected STEP reference")?
        .parse()?;
    ensure!(id != 0, "Invalid reference");
    Ok(id)
}
fn nested(s: &str) -> Result<&str> {
    s.strip_prefix('(')
        .and_then(|v| v.strip_suffix(')'))
        .context("Expected STEP list")
}
fn ids(s: &str) -> Result<Vec<Id>> {
    let items = nested(s)?;
    ensure!(items.len() <= 16000, "STEP list too large");
    items.split(',').map(reference).collect()
}
fn number(s: &str) -> Result<f64> {
    let x: f64 = s.parse()?;
    ensure!(x.is_finite() && x.abs() <= 1e9, "STEP number outside range");
    Ok(x)
}
fn flag(s: &str) -> Result<bool> {
    match s {
        ".T." => Ok(true),
        ".F." => Ok(false),
        _ => bail!("Expected STEP logical"),
    }
}
fn clean(raw: &[u8]) -> Result<String> {
    let mut text = String::with_capacity(raw.len());
    let mut i = 0;
    while i < raw.len() {
        let c = raw[i];
        i += 1;
        match c {
            b'\'' => {
                text.push('$');
                loop {
                    let c = *raw.get(i).context("Unterminated STEP string")?;
                    i += 1;
                    if c == b'\'' {
                        if raw.get(i) != Some(&b'\'') {
                            break;
                        }
                        i += 1;
                    }
                }
            }
            b'/' if raw.get(i) == Some(&b'*') => {
                i += 1;
                let end = raw[i..]
                    .windows(2)
                    .position(|q| q == b"*/")
                    .context("Unterminated STEP comment")?;
                i += end + 2;
            }
            c if c.is_ascii_whitespace() => {}
            c if c.is_ascii_graphic() => text.push(char::from(c.to_ascii_uppercase())),
            _ => bail!("Non-ASCII STEP syntax"),
        }
    }
    Ok(text)
}
struct Record<'a> {
    name: &'a str,
    fields: Vec<&'a str>,
}
impl<'a> Record<'a> {
    fn parse(raw: &'a str) -> Result<Self> {
        let pos = raw.find('(').context("Malformed STEP record")?;
        let name = &raw[..pos];
        let s = nested(&raw[pos..])?;
        let mut start = 0;
        let mut depth = 0i32;
        let mut fields = vec![];
        for (i, c) in s.bytes().enumerate() {
            match c {
                b'(' => depth += 1,
                b')' => depth -= 1,
                b',' if depth == 0 => {
                    fields.push(&s[start..i]);
                    start = i + 1;
                }
                _ => {}
            }
            ensure!(
                (0..=32).contains(&depth) && fields.len() <= 32,
                "Excessive STEP nesting or fields"
            );
        }
        ensure!(depth == 0, "Unclosed STEP list");
        fields.push(&s[start..]);
        Ok(Self { name, fields })
    }
    fn at(&self, i: usize) -> Result<&'a str> {
        self.fields
            .get(i)
            .copied()
            .context("Missing STEP attribute")
    }
    fn link(&self, i: usize) -> Result<Id> {
        reference(self.at(i)?)
    }
}
struct Reader<'a> {
    records: BTreeMap<Id, &'a str>,
    scale: f64,
}
impl<'a> Reader<'a> {
    fn parse(s: &'a str) -> Result<(Self, Id)> {
        ensure!(
            s.starts_with("ISO-10303-21;HEADER;") && s.ends_with("ENDSEC;END-ISO-10303-21;"),
            "Expected STEP Part 21 file"
        );
        let (_, s) = s
            .split_once(";DATA;")
            .context("Expected STEP data section")?;
        let s = s
            .strip_suffix("ENDSEC;END-ISO-10303-21;")
            .context("Missing STEP end")?;
        let mut records = BTreeMap::new();
        let mut solid = None;
        let mut scale = None;
        for row in s.split_terminator(';') {
            let (lhs, rhs) = row.split_once('=').context("Malformed STEP assignment")?;
            let id = reference(lhs)?;
            ensure!(
                records.len() < 400000 && records.insert(id, rhs).is_none(),
                "Duplicate STEP ID or entity budget exceeded"
            );
            if rhs.starts_with("MANIFOLD_SOLID_BREP(") {
                ensure!(
                    solid.replace(id).is_none(),
                    "Multiple STEP solids. Select a part in Inventor instead"
                );
            }
            ensure!(
                ![
                    "MAPPED_ITEM(",
                    "NEXT_ASSEMBLY_USAGE_OCCURRENCE(",
                    "BREP_WITH_VOIDS(",
                    "SHELL_BASED_SURFACE_MODEL(",
                    "FACETED_BREP(",
                    "BOOLEAN_RESULT(",
                    "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION("
                ]
                .iter()
                .any(|t| rhs.contains(t)),
                "Unsupported STEP assembly, transform or mixed geometry"
            );
            if rhs.contains("LENGTH_UNIT()") {
                let factor = if rhs.contains("SI_UNIT(.MILLI.,.METRE.)") {
                    1.
                } else if rhs.contains("SI_UNIT(.CENTI.,.METRE.)") {
                    10.
                } else if rhs.contains("SI_UNIT($,.METRE.)") {
                    1000.
                } else if rhs.contains("SI_UNIT(.MICRO.,.METRE.)") {
                    0.001
                } else {
                    bail!("Unsupported STEP length unit. Export a metric part")
                };
                ensure!(
                    scale.replace(factor).is_none_or(|v| v == factor),
                    "Conflicting STEP length units"
                );
            }
        }
        Ok((
            Self {
                records,
                scale: scale.context("Missing STEP length units")?,
            },
            solid.context("Expected a manifold solid")?,
        ))
    }
    fn get(&self, id: Id, types: &[&str]) -> Result<Record<'a>> {
        let r = Record::parse(
            self.records
                .get(&id)
                .with_context(|| format!("Missing STEP #{id}"))?,
        )?;
        ensure!(
            types.contains(&r.name),
            "Unsupported STEP entity #{} {}. Expected {:?}",
            id,
            r.name,
            types
        );
        Ok(r)
    }
    fn triple(&self, id: Id, kind: &str) -> Result<P3> {
        let r = self.get(id, &[kind])?;
        let numbers = nested(r.at(1)?)?;
        ensure!(numbers.len() <= 256, "Triple too long");
        let values = numbers.split(',').map(number).collect::<Result<Vec<_>>>()?;
        values
            .try_into()
            .map_err(|_| anyhow::anyhow!("Expected three coordinates"))
    }
    fn point(&self, id: Id) -> Result<P3> {
        Ok(mul(self.triple(id, "CARTESIAN_POINT")?, self.scale))
    }
    fn vertex(&self, id: Id) -> Result<P3> {
        self.point(self.get(id, &["VERTEX_POINT"])?.link(1)?)
    }
    fn direction(&self, id: Id) -> Result<P3> {
        unit(self.triple(id, "DIRECTION")?)
    }
    fn frame(&self, id: Id) -> Result<(P3, P3)> {
        let r = self.get(id, &["AXIS2_PLACEMENT_3D"])?;
        let z = if r.at(2)? == "$" {
            [0., 0., 1.]
        } else {
            self.direction(r.link(2)?)?
        };
        Ok((self.point(r.link(1)?)?, z))
    }
    fn edge(&self, r: &Record<'a>) -> Result<Edge> {
        let a = self.vertex(r.link(1)?)?;
        let b = self.vertex(r.link(2)?)?;
        let mut g = self.get(
            r.link(3)?,
            &["SURFACE_CURVE", "SEAM_CURVE", "LINE", "CIRCLE"],
        )?;
        if matches!(g.name, "SURFACE_CURVE" | "SEAM_CURVE") {
            g = self.get(g.link(1)?, &["LINE", "CIRCLE"])?;
        }
        if g.name == "LINE" {
            let base = self.point(g.link(1)?)?;
            let dir = self.direction(self.get(g.link(2)?, &["VECTOR"])?.link(1)?)?;
            ensure!(
                !close(a, b)
                    && [a, b]
                        .iter()
                        .all(|p| select::norm(cross(sub(*p, base), dir)) < EPS),
                "Invalid straight edge"
            );
            return Ok(Edge::Line(a, b));
        }
        let (center, axis) = self.frame(g.link(1)?)?;
        let radius = number(g.at(2)?)? * self.scale;
        let [u, v] = [a, b].map(|p| sub(p, center));
        ensure!(
            [u, v]
                .iter()
                .all(|p| dot(*p, axis).abs() < EPS && (select::norm(*p) - radius).abs() < EPS),
            "Invalid circular edge"
        );
        let sense = if flag(r.at(4)?)? { 1. } else { -1. };
        let sweep = if r.link(1)? == r.link(2)? {
            TAU
        } else {
            (sense * dot(axis, cross(u, v)))
                .atan2(dot(u, v))
                .rem_euclid(TAU)
        };
        ensure!(sweep > 1e-9, "Empty arc");
        let (sn, cs) = (sweep / 2.).sin_cos();
        Ok(Edge::Arc {
            start: a,
            end: b,
            mid: add(center, add(mul(u, cs), mul(cross(axis, u), sense * sn))),
            center,
            axis,
            r: radius,
            sweep,
        })
    }
    fn body(&self, id: Id, drilled: Option<&mut RadialShell>) -> Result<Body> {
        self.shell(id, drilled, None, None)
    }
    fn shell(
        &self,
        id: Id,
        mut drilled: Option<&mut RadialShell>,
        mut lathe: Option<&mut Vec<rounded::Face>>,
        mut slanted: Option<&mut Vec<bevel::Surface>>,
    ) -> Result<Body> {
        let mut traces = RadialShell {
            cylinders: BTreeMap::new(),
            transverse: HashSet::new(),
            curves: BTreeMap::new(),
            samples: 0,
            rims: radial::Rims::default(),
            shoulder_lines: HashSet::new(),
        };
        let shell = self.get(
            self.get(id, &["MANIFOLD_SOLID_BREP"])?.link(1)?,
            &["CLOSED_SHELL"],
        )?;
        let faces = ids(shell.at(1)?)?;
        ensure!(
            (2..=1024).contains(&faces.len()),
            "Unsupported STEP face count"
        );
        ensure!(
            lathe.is_none() || faces.len() <= 160,
            "Too many lathe faces"
        );
        let mut b = Body::default();
        let checked = slanted.is_some() || lathe.is_some();
        ensure!(
            slanted.is_none() || faces.len() <= 256,
            "Too many inclined faces"
        );
        let angle_units = self
            .records
            .values()
            .filter(|s| s.contains("PLANE_ANGLE_UNIT()"))
            .collect::<Vec<_>>();
        let radians = !angle_units.is_empty()
            && angle_units
                .iter()
                .all(|s| s.contains("SI_UNIT($,.RADIAN.)"));
        let mut uses: BTreeMap<Id, Vec<(Id, bool)>> = BTreeMap::new();
        let mut seen = HashSet::new();
        let mut count = 0;
        for face in faces {
            ensure!(seen.insert(face), "Duplicate STEP face");
            let f = self.get(face, &["ADVANCED_FACE"])?;
            let surface = self.get(
                f.link(2)?,
                if lathe.is_some() {
                    &[
                        "PLANE",
                        "CYLINDRICAL_SURFACE",
                        "CONICAL_SURFACE",
                        "TOROIDAL_SURFACE",
                    ]
                } else {
                    &["PLANE", "CYLINDRICAL_SURFACE", "CONICAL_SURFACE"]
                },
            )?;
            let same = flag(f.at(3)?)?;
            let (base, z) = self.frame(surface.link(1)?)?;
            let mut loops = vec![];
            let mut witnesses = vec![];
            let mut wires = vec![];
            for bound in ids(f.at(1)?)? {
                let bound = self.get(bound, &["FACE_BOUND", "FACE_OUTER_BOUND"])?;
                let wire = self.get(bound.link(1)?, &["EDGE_LOOP"])?;
                let mut edges = vec![];
                let mut conics = vec![];
                let mut first = None;
                let mut last = None;
                for oriented in ids(wire.at(1)?)? {
                    count += 1;
                    ensure!(
                        count <= 16384 && edges.len() < 256,
                        "STEP edge budget exceeded"
                    );
                    let oe = self.get(oriented, &["ORIENTED_EDGE"])?;
                    let key = oe.link(3)?;
                    let forward = flag(oe.at(4)?)?;
                    let entry = uses.entry(key).or_default();
                    ensure!(entry.len() < 2, "Non-manifold edge #{key}");
                    entry.push((face, forward == flag(bound.at(2)?)?));
                    let original = self.get(key, &["EDGE_CURVE"])?;
                    let (a, b) = if forward {
                        (original.link(1)?, original.link(2)?)
                    } else {
                        (original.link(2)?, original.link(1)?)
                    };
                    first.get_or_insert(a);
                    ensure!(
                        last.is_none_or(|p| p == a),
                        "Disconnected wire in STEP face #{face}"
                    );
                    last = Some(b);
                    if slanted.is_some() {
                        ensure!(
                            count <= 4096 && conics.len() < 256,
                            "Too many inclined edges"
                        );
                        conics.push(self.conic(key, &original)?);
                        continue;
                    }
                    if lathe.is_some() && self.spline_trim(&original, key, &mut traces)? {
                        witnesses.extend_from_slice(
                            traces.curves.get(&key).context("Missing lathe trim")?,
                        );
                        continue;
                    }
                    if let Some(group) = drilled.as_deref_mut()
                        && self.spline_trim(&original, key, group)?
                    {
                        continue;
                    }
                    let e = self
                        .edge(&original)
                        .with_context(|| format!("STEP edge #{key}"))?;
                    if surface.name == "PLANE" {
                        let point = match e {
                            Edge::Line(p, _) => p,
                            Edge::Arc { center, .. } => center,
                        };
                        ensure!(
                            dot(sub(point, base), z).abs() < EPS,
                            "Edge not on STEP plane #{face}"
                        );
                    }
                    if surface.name == "PLANE"
                        && matches!(e, Edge::Line(..))
                        && let Some(g) = drilled.as_deref_mut()
                    {
                        g.shoulder_lines.insert(key);
                    }
                    edges.push(e);
                }
                ensure!(first == last, "Open STEP wire");
                loops.push(edges);
                if slanted.is_some() {
                    wires.push(conics)
                }
            }
            if let Some(data) = slanted.as_deref_mut() {
                let (axis, radius) = match surface.name {
                    "PLANE" => (if same { z } else { mul(z, -1.) }, None),
                    "CYLINDRICAL_SURFACE" if !same => {
                        (z, Some(number(surface.at(2)?)? * self.scale))
                    }
                    _ => bail!("Inclined reconstruction requires planes and inward cylinders"),
                };
                data.push(bevel::Surface {
                    origin: base,
                    axis,
                    radius,
                    wires,
                    area: None,
                });
                continue;
            }
            if let Some(data) = lathe.as_deref_mut() {
                let kind = match surface.name {
                    "PLANE" => rounded::Kind::Plane,
                    "TOROIDAL_SURFACE" => rounded::Kind::Ring {
                        major: number(surface.at(2)?)? * self.scale,
                        minor: number(surface.at(3)?)? * self.scale,
                    },
                    _ => {
                        let slope = if surface.name == "CONICAL_SURFACE" {
                            let half = number(surface.at(3)?)?;
                            ensure!(
                                radians && half > 0. && half < PI / 2.,
                                "Use a positive STEP cone angle in radians"
                            );
                            half.tan()
                        } else {
                            0.
                        };
                        rounded::Kind::Line {
                            r: number(surface.at(2)?)? * self.scale,
                            slope,
                            inward: !same,
                        }
                    }
                };
                let n = if matches!(kind, rounded::Kind::Plane) && !same {
                    mul(z, -1.)
                } else {
                    z
                };
                let mut rims = vec![];
                for edge in loops.into_iter().flatten() {
                    match edge {
                        Edge::Line(a, b) => witnesses.extend([a, b]),
                        Edge::Arc {
                            start,
                            mid,
                            end,
                            axis,
                            center,
                            r,
                            sweep,
                        } => {
                            if parallel(z, axis) {
                                rims.push((center, r, axis, sweep));
                            } else {
                                ensure!(
                                    matches!(kind, rounded::Kind::Ring { .. })
                                        && dot(axis, z).abs() < 1e-7,
                                    "Unsupported circumferential trim"
                                );
                            }
                            witnesses.extend([start, mid, end])
                        }
                    }
                }
                data.push(rounded::Face {
                    base,
                    axis: n,
                    reversed: !same,
                    kind,
                    rims,
                    samples: witnesses,
                });
                continue;
            }
            if drilled
                .as_ref()
                .is_some_and(|g| g.transverse.contains(&face))
            {
                for edge in loops.into_iter().flatten() {
                    let Edge::Line(a, b) = edge else {
                        bail!("Expected a generator seam")
                    };
                    ensure!(
                        parallel(unit(sub(a, b))?, z)
                            && (select::norm(cross(sub(a, base), z))
                                - number(surface.at(2)?)? * self.scale)
                                .abs()
                                < EPS,
                        "Invalid transverse seam"
                    );
                }
                continue;
            }
            if surface.name == "PLANE" {
                b.plane(if same { z } else { mul(z, -1.) }, loops)
            } else {
                let edges = loops.into_iter().flatten().collect();
                if let Some(g) = drilled.as_deref_mut() {
                    ensure!(
                        surface.name == "CYLINDRICAL_SURFACE",
                        "Expected a drilled cylinder"
                    );
                    g.rims
                        .wall(base, z, number(surface.at(2)?)? * self.scale, !same, edges)?;
                    continue;
                }
                b.wall(
                    base,
                    z,
                    number(surface.at(2)?)? * self.scale,
                    if surface.name == "CONICAL_SURFACE" {
                        let half = number(surface.at(3)?)?;
                        ensure!(
                            radians && half > 0. && half < PI / 2.,
                            "Use a positive STEP cone angle in radians"
                        );
                        half.tan()
                    } else {
                        0.
                    },
                    !same,
                    edges,
                )
            }
            .with_context(|| format!("STEP face #{face}"))?;
        }
        // A full circle has no distinct start and end. Some STEP writers
        // reverse a whole periodic face bound. Only accept this on closed
        // rims, and require a consistent orientation across the entire shell.
        let mut adjacent = BTreeMap::<Id, Vec<(Id, bool)>>::new();
        for (key, sides) in uses {
            ensure!(
                sides.len() == 2,
                "Unpaired or inconsistent STEP edge #{key}"
            );
            let [(a, u), (b, v)] = [sides[0], sides[1]];
            if u == v {
                let edge = self.get(key, &["EDGE_CURVE"])?;
                ensure!(
                    checked
                        && a != b
                        && edge.link(1)? == edge.link(2)?
                        && self.conic(key, &edge)?.curved,
                    "Inconsistent STEP edge #{key}"
                );
            }
            if checked {
                adjacent.entry(a).or_default().push((b, u == v));
                adjacent.entry(b).or_default().push((a, u == v));
            }
            if let Some(g) = drilled.as_ref() {
                g.validate(key, &sides)?;
            }
        }
        if checked {
            let mut stack = vec![(*seen.iter().next().context("Empty STEP shell")?, false)];
            let mut signs = BTreeMap::new();
            while let Some((face, sign)) = stack.pop() {
                if let Some(prev) = signs.insert(face, sign) {
                    ensure!(sign == prev, "Nonorientable STEP shell");
                } else {
                    for &(next, flip) in adjacent.get(&face).context("Missing face boundary")? {
                        stack.push((next, sign ^ flip));
                    }
                }
            }
            ensure!(signs.len() == seen.len(), "Disconnected STEP shell");
        }
        Ok(b)
    }
}
pub(super) fn read(path: &str, p: &Reconstruct) -> Result<(Value, String)> {
    const MAX: u64 = 32 * 1024 * 1024;
    let mut raw = Vec::new();
    std::fs::File::open(path)?
        .take(MAX + 1)
        .read_to_end(&mut raw)?;
    ensure!(raw.len() as u64 <= MAX, "STEP larger than 32 MiB");
    let text = clean(&raw)?;
    let (reader, solid) = Reader::parse(&text)?;
    if p.mode == Some(RecoveryMode::Machined) {
        ensure!(
            ![
                "EXTERNAL_",
                "EXTERNALLY_",
                "DOCUMENT_FILE(",
                "APPLIED_DOCUMENT_REFERENCE("
            ]
            .iter()
            .any(|name| text.contains(name)),
            "Machined mode requires a self-contained STEP solid"
        );
        return Ok((machined::plan(&raw, p)?, references::hash(&raw)));
    }
    if p.mode == Some(RecoveryMode::Rounded) || text.contains("TOROIDAL_SURFACE(") {
        let mut lathe = vec![];
        reader.shell(solid, None, Some(&mut lathe), None)?;
        return Ok((rounded::plan(lathe, None, p)?, references::hash(&raw)));
    }
    let plan = match reader.body(solid, None) {
        Err(_)
            if text.contains("ELLIPSE(")
                && matches!(
                    p.mode,
                    None | Some(RecoveryMode::Auto | RecoveryMode::Hybrid)
                ) =>
        {
            // A clipped cylinder may have spline pcurves on a surface
            // while every 3D edge is conic. Let the shell reader resolve
            // the real edges before trying a mixed spline/ellipse drilling.
            let mut surfaces = vec![];
            match reader.shell(solid, None, None, Some(&mut surfaces)) {
                Ok(_) => bevel::plan(&surfaces, None, p)?,
                Err(_)
                    if p.mode != Some(RecoveryMode::Hybrid)
                        && text.contains("B_SPLINE_CURVE_WITH_KNOTS(") =>
                {
                    reader.drilled(solid)?.plan(p)?
                }
                Err(e) => return Err(e),
            }
        }
        Ok(body) => recover(vec![(1, body)], p)?,
        Err(e) if text.contains("B_SPLINE_CURVE_WITH_KNOTS(") => {
            let input = reader
                .drilled(solid)
                .with_context(|| format!("Unsupported STEP solid ({e})"))?;
            input.plan(p)?
        }
        Err(e) => return Err(e),
    };
    Ok((plan, references::hash(&raw)))
}
// Read only explicit 3D, non-rational intersection curves. Associated
// pcurves do not replace the edge loop or the cylinder incidence checks.
struct RadialShell {
    cylinders: BTreeMap<Id, radial::Drill>,
    transverse: HashSet<Id>,
    curves: BTreeMap<Id, Vec<P3>>,
    samples: usize,
    rims: radial::Rims,
    shoulder_lines: HashSet<Id>,
}
impl RadialShell {
    fn validate(&self, key: Id, sides: &[(Id, bool)]) -> Result<()> {
        let Some(points) = self.curves.get(&key) else {
            if self.transverse.contains(&sides[0].0) || self.transverse.contains(&sides[1].0) {
                ensure!(
                    sides[0].0 == sides[1].0 || self.shoulder_lines.contains(&key),
                    "Non-seam edge on drilled wall"
                );
            }
            return Ok(());
        };
        ensure!(
            self.transverse.contains(&sides[0].0) || self.transverse.contains(&sides[1].0),
            "Expected a transverse cylinder"
        );
        let [first, second] = [sides[0].0, sides[1].0].map(|id| self.cylinders.get(&id));
        let (Some(first), Some(second)) = (first, second) else {
            bail!("Non-cylindrical trim")
        };
        ensure!(
            !parallel(first.direction, second.direction),
            "Duplicated cylinder intersection"
        );
        for s in [first, second] {
            ensure!(
                points
                    .iter()
                    .all(
                        |&pt| (select::norm(cross(sub(pt, s.center), s.direction)) - s.radius)
                            .abs()
                            < 0.001
                    ),
                "STEP intersection leaves its support"
            );
        }
        Ok(())
    }
}
impl<'a> Reader<'a> {
    fn drilled(&self, id: Id) -> Result<radial::Input> {
        let shell = self.get(
            self.get(id, &["MANIFOLD_SOLID_BREP"])?.link(1)?,
            &["CLOSED_SHELL"],
        )?;
        let mut group = RadialShell {
            cylinders: BTreeMap::new(),
            transverse: HashSet::new(),
            curves: BTreeMap::new(),
            samples: 0,
            rims: radial::Rims::default(),
            shoulder_lines: HashSet::new(),
        };
        let mut axis = None;
        let mut inside = HashSet::new();
        let faces = ids(shell.at(1)?)?;
        ensure!(
            (4..=256).contains(&faces.len()),
            "Unsupported turned face count"
        );
        for face in faces {
            let f = self.get(face, &["ADVANCED_FACE"])?;
            let surface = self.get(f.link(2)?, &["PLANE", "CYLINDRICAL_SURFACE"])?;
            let (center, direction) = self.frame(surface.link(1)?)?;
            if surface.name == "PLANE" {
                ensure!(
                    axis.is_none_or(|v| parallel(direction, v)),
                    "Nonparallel end faces"
                );
                axis = Some(direction);
            } else {
                let radius = number(surface.at(2)?)? * self.scale;
                positive(radius)?;
                group.cylinders.insert(
                    face,
                    radial::Drill {
                        direction,
                        center,
                        radius,
                    },
                );
                if !flag(f.at(3)?)? {
                    inside.insert(face);
                }
            }
        }
        let axis = axis.context("No end planes")?;
        let mut drills = vec![];
        for (&id, &s) in &group.cylinders {
            if !parallel(axis, s.direction) {
                ensure!(inside.contains(&id), "Expected inward transverse cylinder");
                group.transverse.insert(id);
                drills.push(s);
            }
        }
        ensure!(!drills.is_empty(), "No radial cylinders");
        let mut blank = self.body(id, Some(&mut group))?;
        let (interrupted, generators) = group.rims.finish(&mut blank, &drills, axis)?;
        ensure!(
            group.shoulder_lines.len() == generators,
            "Unexpected shoulder generators"
        );
        ensure!(!group.curves.is_empty(), "Missing intersection curves");
        Ok(
            radial::Input::from_step(blank, drills, group.curves.into_values().collect())
                .interrupted(interrupted),
        )
    }
    fn spline_trim(&self, edge: &Record<'a>, key: Id, group: &mut RadialShell) -> Result<bool> {
        if group.curves.contains_key(&key) {
            return Ok(true);
        }
        let mut curve = self.get(
            edge.link(3)?,
            &[
                "SURFACE_CURVE",
                "SEAM_CURVE",
                "LINE",
                "CIRCLE",
                "ELLIPSE",
                "B_SPLINE_CURVE_WITH_KNOTS",
            ],
        )?;
        if matches!(curve.name, "SURFACE_CURVE" | "SEAM_CURVE") {
            curve = self.get(
                curve.link(1)?,
                &["LINE", "CIRCLE", "ELLIPSE", "B_SPLINE_CURVE_WITH_KNOTS"],
            )?;
        }
        if curve.name == "ELLIPSE" && !group.transverse.is_empty() {
            // Equal-radius crossings meet in two planar ellipses. Preserve
            // the actual bounded 3D arc, not its surface pcurves.
            let trace = self.conic(key, edge)?;
            group.samples += trace.pts.len();
            ensure!(
                group.samples <= 131072,
                "Intersection sample budget exceeded"
            );
            group.curves.insert(key, trace.pts);
            return Ok(true);
        }
        if curve.name != "B_SPLINE_CURVE_WITH_KNOTS" {
            return Ok(false);
        }
        let degree: usize = curve.at(1)?.parse()?;
        ensure!(
            (2..=15).contains(&degree) && curve.fields.len() == 9 && curve.at(5)? == ".F.",
            "Unsupported spline"
        );
        let controls = ids(curve.at(2)?)?;
        ensure!(
            (degree + 1..=256).contains(&controls.len()),
            "Spline control count"
        );
        let poles = controls
            .into_iter()
            .map(|id| self.point(id))
            .collect::<Result<Vec<_>>>()?;
        let mult = nested(curve.at(6)?)?
            .split(',')
            .map(str::parse::<usize>)
            .collect::<std::result::Result<Vec<_>, _>>()?;
        let knots = nested(curve.at(7)?)?
            .split(',')
            .map(number)
            .collect::<Result<Vec<_>>>()?;
        ensure!(
            knots.len() == mult.len()
                && (2..=256).contains(&knots.len())
                && knots.windows(2).all(|w| w[0] < w[1]),
            "Invalid knot sequence"
        );
        let mut expanded = vec![];
        for (&k, &n) in knots.iter().zip(&mult) {
            ensure!((1..=degree + 1).contains(&n), "Invalid knot multiplicity");
            expanded.extend(std::iter::repeat_n(k, n));
        }
        let intervals = 2 * degree + 4;
        group.samples += (knots.len() - 1) * intervals + 1;
        ensure!(
            group.samples <= 131072,
            "Intersection sample budget exceeded"
        );
        let path = super::super::nurbs::sample_trim(degree, &poles, &expanded, &knots, intervals)?;
        let a = self.vertex(edge.link(1)?)?;
        let b = self.vertex(edge.link(2)?)?;
        let (first, last) = if flag(edge.at(4)?)? { (a, b) } else { (b, a) };
        ensure!(
            close(path[0], first) && close(path[path.len() - 1], last),
            "Spline endpoints do not match the edge"
        );
        ensure!(
            flag(curve.at(4)?)? == (edge.link(1)? == edge.link(2)?),
            "Spline closure flag mismatch"
        );
        group.curves.insert(key, path);
        Ok(true)
    }
}
