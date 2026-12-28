//! Single closed solid in ISO 10303-21 (AP214, millimetres).
//! No paths, author fields, clock or external references come from the source.
use anyhow::{Context, Result, ensure};
use std::fmt::Write;

type Point = [f64; 3];

pub struct Body {
    pub vertices: Vec<Point>,
    pub edges: Vec<Edge>,
    pub shells: Vec<Shell>,
}
pub struct Shell {
    pub void: bool,
    pub faces: Vec<Face>,
}
pub struct Face {
    pub surface: Surface,
    pub reversed: bool,
    pub loops: Vec<Loop>,
}
pub struct Loop {
    pub outer: bool,
    pub uses: Vec<EdgeUse>,
}
pub struct EdgeUse {
    pub edge: usize,
    pub opposed: bool,
}
pub struct Edge {
    pub start: usize,
    pub stop: usize,
    pub reversed: bool,
    pub curve: Curve,
}
pub struct Curve {
    pub order: usize,
    pub points_mm: Vec<Point>,
    pub weights: Vec<f64>,
    pub knots: Vec<f64>,
    pub closed: bool,
}
pub struct Surface {
    pub order: [usize; 2],
    pub dims: [usize; 2],
    /// Control points and weights at u*nv + v, using Cartesian XYZ.
    pub points_mm: Vec<Point>,
    pub weights: Vec<f64>,
    pub knots: [Vec<f64>; 2],
    pub closed: [bool; 2],
}

// All entity numbers are allocated in traversal order. Both spline dimensions
// use a fully expanded Inventor knot vector, never a deduplicated list.
struct Basis {
    degree: usize,
    multiplicities: String,
    distinct: String,
}
fn basis(order: usize, n: usize, knots: &[f64]) -> Result<Basis> {
    let k = knots.len().checked_sub(n).context("Short knot vector")?;
    ensure!(
        (2..=n.min(32)).contains(&k) && (order == k || order == k - 1),
        "Spline order, pole count and knot count disagree"
    );
    ensure!(
        knots.iter().all(|x| x.is_finite())
            && knots.windows(2).all(|w| w[0] <= w[1])
            && knots[k - 1] < knots[n],
        "Empty or invalid spline parameter interval"
    );
    let mut distinct = Vec::new();
    let mut multiplicities = Vec::new();
    for group in knots.chunk_by(|a, b| a == b) {
        let end = group[0] == knots[0] || group[0] == knots[knots.len() - 1];
        ensure!(
            group.len() < k || (end && group.len() == k),
            "Invalid knot multiplicity"
        );
        distinct.push(real(group[0]));
        multiplicities.push(group.len().to_string());
    }
    Ok(Basis {
        degree: k - 1,
        multiplicities: list(multiplicities),
        distinct: list(distinct),
    })
}
fn real(x: f64) -> String {
    if x == 0. {
        return "0.".into();
    }
    // A STEP real must contain a decimal point even with an exponent.
    let s = format!("{x:?}");
    let (mantissa, exponent) = s.split_once('e').unwrap_or((&s, ""));
    let mut out = mantissa.to_owned();
    if !out.contains('.') {
        out.push('.');
    }
    if !exponent.is_empty() {
        out.push('E');
        out.push_str(exponent);
    }
    out
}
fn logical(b: bool) -> &'static str {
    if b { ".T." } else { ".F." }
}
fn list(items: impl IntoIterator<Item = String>) -> String {
    let mut out = String::from("(");
    for (i, item) in items.into_iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&item);
    }
    out.push(')');
    out
}
fn refs(items: &[usize]) -> String {
    list(items.iter().map(|i| format!("#{i}")))
}
fn grid([nu, nv]: [usize; 2], at: impl Fn(usize) -> String) -> String {
    // AlternateBody in Inventor 2023 supplies consecutive V rows per U.
    list((0..nu).map(|u| list((0..nv).map(|v| at(u * nv + v)))))
}
fn rational(w: &[f64], n: usize) -> Result<bool> {
    ensure!(
        w.is_empty() || (w.len() == n && w.iter().all(|x| x.is_finite() && *x > 0.)),
        "Invalid spline weight array"
    );
    Ok(w.iter().any(|v| *v != 1.))
}

const PREAMBLE:&str="ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Affine solid'),'2;1');
FILE_NAME('','2000-01-01T00:00:00',(''),(''),'MCP','MCP','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));
ENDSEC;
DATA;
#1=APPLICATION_CONTEXT('mechanical design');
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);
#3=PRODUCT_CONTEXT('',#1,'mechanical');
#4=PRODUCT('Solid','Solid','',(#3));
#5=PRODUCT_DEFINITION_FORMATION('','',#4);
#6=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#7=PRODUCT_DEFINITION('design','',#5,#6);
#8=PRODUCT_DEFINITION_SHAPE('','',#7);
#9=PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#4));
#10=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#11=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));
#12=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());
#13=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-7),#10,'distance_accuracy_value','');
#14=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#13)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#10,#11,#12)) REPRESENTATION_CONTEXT('','3D'));
#15=CARTESIAN_POINT('',(0.,0.,0.));
#16=DIRECTION('',(0.,0.,1.));
#17=DIRECTION('',(1.,0.,0.));
#18=AXIS2_PLACEMENT_3D('',#15,#16,#17);
";
struct Writer {
    s: String,
    id: usize,
    uv: Option<usize>,
}
impl Writer {
    fn add(&mut self, entity: String) -> usize {
        self.id += 1;
        writeln!(self.s, "#{}={entity};", self.id).expect("Write to string");
        self.id
    }
    fn point<const N: usize>(&mut self, p: [f64; N]) -> Result<usize> {
        ensure!(p.iter().all(|v| v.is_finite()), "Non-finite control point");
        Ok(self.add(format!("CARTESIAN_POINT('',{})", list(p.map(real)))))
    }
    fn poles(&mut self, pts: &[Point]) -> Result<Vec<usize>> {
        pts.iter().map(|p| self.point(*p)).collect()
    }
    fn curve(&mut self, c: &Curve) -> Result<usize> {
        let n = c.points_mm.len();
        let k = basis(c.order, n, &c.knots)?;
        let poles = self.poles(&c.points_mm)?;
        let shape = format!(
            "{},{},.UNSPECIFIED.,{},.F.",
            k.degree,
            refs(&poles),
            logical(c.closed)
        );
        let knots = format!("{},{},.UNSPECIFIED.", k.multiplicities, k.distinct);
        let entity = if rational(&c.weights, n)? {
            let w = list(c.weights.iter().copied().map(real));
            format!(
                "(BOUNDED_CURVE() B_SPLINE_CURVE({shape}) B_SPLINE_CURVE_WITH_KNOTS({knots}) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE({w}) REPRESENTATION_ITEM(''))"
            )
        } else {
            format!("B_SPLINE_CURVE_WITH_KNOTS('',{shape},{knots})")
        };
        Ok(self.add(entity))
    }
    fn surface(&mut self, s: &Surface) -> Result<usize> {
        let [nu, nv] = s.dims;
        ensure!(
            nu.checked_mul(nv) == Some(s.points_mm.len()),
            "Invalid U/V control net size"
        );
        let u = basis(s.order[0], nu, &s.knots[0])?;
        let v = basis(s.order[1], nv, &s.knots[1])?;
        let poles = self.poles(&s.points_mm)?;
        let pts = grid(s.dims, |i| format!("#{}", poles[i]));
        let shape = format!(
            "{},{},{pts},.UNSPECIFIED.,{},{},.F.",
            u.degree,
            v.degree,
            logical(s.closed[0]),
            logical(s.closed[1])
        );
        let knots = format!(
            "{},{},{},{},.UNSPECIFIED.",
            u.multiplicities, v.multiplicities, u.distinct, v.distinct
        );
        let entity = if rational(&s.weights, poles.len())? {
            let w = grid(s.dims, |i| real(s.weights[i]));
            format!(
                "(BOUNDED_SURFACE() B_SPLINE_SURFACE({shape}) B_SPLINE_SURFACE_WITH_KNOTS({knots}) GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE({w}) REPRESENTATION_ITEM('') SURFACE())"
            )
        } else {
            format!("B_SPLINE_SURFACE_WITH_KNOTS('',{shape},{knots})")
        };
        Ok(self.add(entity))
    }
    // Explicit twin parameter curves avoid projecting a seam twice onto the
    // same end of a closed parametric direction. The model curve is primary.
    fn pcurve(&mut self, surface: usize, range: [f64; 2], uv: [[f64; 2]; 2]) -> Result<usize> {
        let context = if let Some(id) = self.uv {
            id
        } else {
            let id=self.add("(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('','2D'))".to_owned());
            self.uv = Some(id);
            id
        };
        let a = self.point(uv[0])?;
        let b = self.point(uv[1])?;
        let knots = list(range.map(real));
        let line=self.add(format!("B_SPLINE_CURVE_WITH_KNOTS('',1,(#{a},#{b}),.UNSPECIFIED.,.F.,.F.,(2,2),{knots},.UNSPECIFIED.)"));
        let rep = self.add(format!(
            "DEFINITIONAL_REPRESENTATION('',(#{line}),#{context})"
        ));
        Ok(self.add(format!("PCURVE('',#{surface},#{rep})")))
    }
    fn edge(
        &mut self,
        e: &Edge,
        vertices: &[usize],
        seam: Option<(usize, &Surface)>,
    ) -> Result<usize> {
        let mut curve = self.curve(&e.curve)?;
        if let Some((id, s)) = seam
            && let Some([lo, hi]) = seam_spans(s, &e.curve)
        {
            let range = domain(&e.curve.knots, e.curve.points_mm.len());
            let a = self.pcurve(id, range, lo)?;
            let b = self.pcurve(id, range, hi)?;
            curve = self.add(format!("SEAM_CURVE('',#{curve},(#{a},#{b}),.CURVE_3D.)"));
        }
        Ok(self.add(format!(
            "EDGE_CURVE('',#{},#{},#{curve},{})",
            vertices[e.start],
            vertices[e.stop],
            logical(!e.reversed)
        )))
    }
    fn shell(&mut self, s: &Shell, surfaces: &[usize], edges: &[usize]) -> usize {
        let mut faces = Vec::new();
        for (face, geom) in s.faces.iter().zip(surfaces) {
            let mut bounds = Vec::new();
            for ring in &face.loops {
                let mut uses = Vec::new();
                for u in &ring.uses {
                    uses.push(self.add(format!(
                        "ORIENTED_EDGE('',*,*,#{},{})",
                        edges[u.edge],
                        logical(!u.opposed)
                    )));
                }
                let path = self.add(format!("EDGE_LOOP('',{})", refs(&uses)));
                let tag = if ring.outer {
                    "FACE_OUTER_BOUND"
                } else {
                    "FACE_BOUND"
                };
                bounds.push(self.add(format!("{tag}('',#{path},{})", logical(!s.void))));
            }
            // Input is oriented away from material. STEP represents a void as
            // a positive shell plus an orientation inversion at the solid.
            let same = logical(face.reversed == s.void);
            faces.push(self.add(format!(
                "ADVANCED_FACE('',{},#{geom},{same})",
                refs(&bounds)
            )));
        }
        self.add(format!("CLOSED_SHELL('',{})", refs(&faces)))
    }
}

// basis() has already checked lengths, knot order and a nonempty domain.
// For non-clamped splines, the knots outside this interval extend the basis.
fn domain(t: &[f64], n: usize) -> [f64; 2] {
    [t[t.len() - n - 1], t[n]]
}

fn same_basis(c: &Curve, along: &[f64], reverse: bool) -> bool {
    // Equal pole and knot counts imply equal mathematical degrees, even
    // when Inventor reports degree instead of order. Keep multiplicities.
    let n = c.points_mm.len();
    if c.knots.len() != along.len() {
        return false;
    }
    let [a, b] = domain(&c.knots, n);
    let [lo, hi] = domain(along, n);
    if !(b - a).is_finite() || !(hi - lo).is_finite() {
        return false;
    }
    c.knots.iter().enumerate().all(|(i, t)| {
        let j = if reverse { along.len() - 1 - i } else { i };
        let expected = if reverse {
            hi - along[j]
        } else {
            along[j] - lo
        };
        let previous = if reverse { j + 1 } else { j.saturating_sub(1) };
        (i == 0 || (*t == c.knots[i - 1]) == (along[j] == along[previous]))
            && ((t - a) / (b - a) - expected / (hi - lo)).abs() <= 1e-11
    })
}

// An affine UV line is valid only for the same rational boundary basis
// on both sides. Otherwise retain the shared model-space curve alone.
fn seam_spans(s: &Surface, c: &Curve) -> Option<[[[f64; 2]; 2]; 2]> {
    let weight = |w: &[f64], i: usize| w.get(i).copied().unwrap_or(1.);
    for axis in 0..2 {
        let along = 1 - axis;
        let n = s.dims[along];
        if !s.closed[axis] || c.points_mm.len() != n {
            continue;
        }
        // A boundary is the first/last control row only if the fixed
        // parameter direction is clamped at both ends.
        let cross = &s.knots[axis];
        let sides = domain(cross, s.dims[axis]);
        if sides != [cross[0], cross[cross.len() - 1]] {
            continue;
        }
        let [a, b] = domain(&s.knots[along], n);
        for reverse in [false, true] {
            if !same_basis(c, &s.knots[along], reverse) {
                continue;
            }
            let limits = if reverse { [b, a] } else { [a, b] };
            if [0, s.dims[axis] - 1].iter().all(|&side| {
                let index = |i: usize| {
                    let j = if reverse { n - 1 - i } else { i };
                    if axis == 0 {
                        side * s.dims[1] + j
                    } else {
                        j * s.dims[1] + side
                    }
                };
                let w0 = weight(&s.weights, index(0));
                let c0 = weight(&c.weights, 0);
                (0..n).all(|i| {
                    let idx = index(i);
                    let u = weight(&s.weights, idx) / w0;
                    let v = weight(&c.weights, i) / c0;
                    u.is_finite()
                        && v.is_finite()
                        && u > 0.
                        && v > 0.
                        && (u - v).abs() <= 1e-11 * u.max(v)
                        && c.points_mm[i]
                            .iter()
                            .zip(s.points_mm[idx])
                            .all(|(x, y)| (x - y).abs() <= 1e-7 + 1e-12 * x.abs().max(y.abs()))
                })
            }) {
                return Some(sides.map(|side| {
                    limits.map(|pos| if axis == 0 { [side, pos] } else { [pos, side] })
                }));
            }
        }
    }
    None
}
#[derive(Clone, Copy)]
struct Incidence {
    shell: usize,
    face: usize,
    opposed: bool,
}
fn topology(b: &Body) -> Result<Vec<Option<usize>>> {
    ensure!(
        (1..=32_768).contains(&b.vertices.len()) && (1..=32_768).contains(&b.edges.len()),
        "Invalid vertex or edge count"
    );
    ensure!(
        (1..=256).contains(&b.shells.len()) && b.shells.iter().filter(|s| !s.void).count() == 1,
        "Expected one outer shell"
    );
    let mut left = 1_000_000usize;
    for e in &b.edges {
        ensure!(
            e.start < b.vertices.len() && e.stop < b.vertices.len(),
            "Invalid edge endpoint"
        );
        let n = e.curve.points_mm.len();
        ensure!(
            (2..=4096).contains(&n) && e.curve.knots.len() <= 8192,
            "Invalid edge data size"
        );
        left = left.checked_sub(n).context("Excessive spline data")?;
    }
    let mut seam = vec![None; b.edges.len()];
    let mut incidence = vec![None::<Incidence>; b.edges.len()];
    let mut done = vec![false; b.edges.len()];
    let mut v_shell = vec![None; b.vertices.len()];
    let mut face = 0;
    for (shell, s) in b.shells.iter().enumerate() {
        ensure!(
            !s.faces.is_empty() && s.faces.len() <= 16_384 - face,
            "Invalid shell face count"
        );
        let first = face;
        let mut neighbors = vec![Vec::new(); s.faces.len()];
        for f in &s.faces {
            let n = f.surface.points_mm.len();
            ensure!(
                (4..=65_536).contains(&n) && f.surface.knots.iter().all(|t| t.len() <= 8192),
                "Invalid face data size"
            );
            left = left.checked_sub(n).context("Excessive spline data")?;
            ensure!(
                !f.loops.is_empty() && f.loops.iter().filter(|r| r.outer).count() <= 1,
                "Invalid outer loop count"
            );
            for ring in &f.loops {
                let mut previous = None;
                let mut initial = None;
                for u in &ring.uses {
                    let e = b.edges.get(u.edge).context("Invalid coedge index")?;
                    let (from, to) = if u.opposed {
                        (e.stop, e.start)
                    } else {
                        (e.start, e.stop)
                    };
                    ensure!(
                        previous.is_none_or(|p| p == from),
                        "Discontinuous trim loop on face {face}"
                    );
                    initial.get_or_insert(from);
                    previous = Some(to);
                    ensure!(
                        *v_shell[from].get_or_insert(shell) == shell,
                        "Shells share a vertex"
                    );
                    if let Some(other) = incidence[u.edge] {
                        ensure!(
                            !done[u.edge] && other.shell == shell && u.opposed != other.opposed,
                            "Each edge needs two opposite uses in a single shell"
                        );
                        done[u.edge] = true;
                        if other.face == face {
                            seam[u.edge] = Some(face);
                        } else {
                            neighbors[face - first].push(other.face - first);
                            neighbors[other.face - first].push(face - first);
                        }
                    } else {
                        incidence[u.edge] = Some(Incidence {
                            shell,
                            face,
                            opposed: u.opposed,
                        });
                    }
                }
                ensure!(
                    previous.is_some() && previous == initial,
                    "Open or empty trim loop"
                );
            }
            face += 1;
        }
        let mut seen = vec![false; s.faces.len()];
        let mut pending = vec![0];
        while let Some(i) = pending.pop() {
            if !seen[i] {
                seen[i] = true;
                pending.extend(neighbors[i].iter().copied());
            }
        }
        ensure!(seen.into_iter().all(|v| v), "Disconnected shell");
    }
    ensure!(
        done.into_iter().all(|v| v) && v_shell.iter().all(Option::is_some),
        "Unpaired edge or unused vertex"
    );
    Ok(seam)
}

pub fn step(body: &Body) -> Result<String> {
    let seam = topology(body)?;
    let mut writer = Writer {
        s: PREAMBLE.to_owned(),
        id: 18,
        uv: None,
    };
    let mut vertices = Vec::new();
    for p in &body.vertices {
        let point = writer.point(*p)?;
        vertices.push(writer.add(format!("VERTEX_POINT('',#{point})")));
    }
    let mut surfaces = Vec::new();
    let mut carriers = Vec::new();
    for (i, f) in body.shells.iter().flat_map(|s| &s.faces).enumerate() {
        let id = writer
            .surface(&f.surface)
            .with_context(|| format!("Write surface {i}"))?;
        surfaces.push(id);
        carriers.push((id, &f.surface));
    }
    let mut edges = Vec::new();
    for (i, e) in body.edges.iter().enumerate() {
        let id = writer
            .edge(e, &vertices, seam[i].map(|f| carriers[f]))
            .with_context(|| format!("Write edge {i}"))?;
        edges.push(id);
    }
    let mut outer = None;
    let mut voids = Vec::new();
    let mut start = 0;
    for shell in &body.shells {
        let end = start + shell.faces.len();
        let id = writer.shell(shell, &surfaces[start..end], &edges);
        if shell.void {
            voids.push(writer.add(format!("ORIENTED_CLOSED_SHELL('',*,#{id},.F.)")));
        } else {
            outer = Some(id);
        }
        start = end;
    }
    let outer = outer.context("Missing outer shell")?;
    let solid = if voids.is_empty() {
        writer.add(format!("MANIFOLD_SOLID_BREP('',#{outer})"))
    } else {
        writer.add(format!("BREP_WITH_VOIDS('',#{outer},{})", refs(&voids)))
    };
    let shape = writer.add(format!(
        "ADVANCED_BREP_SHAPE_REPRESENTATION('',(#18,#{solid}),#14)"
    ));
    writer.add(format!("SHAPE_DEFINITION_REPRESENTATION(#8,#{shape})"));
    writer.s.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    Ok(writer.s)
}
#[cfg(test)]
mod tests {
    use super::*;

    fn knots(segments: usize) -> Vec<f64> {
        let mut values = vec![0.];
        for i in 0..=segments {
            values.extend([i as f64; 2]);
        }
        values.push(segments as f64);
        values
    }

    // One rational ellipsoid. U follows a meridian from south to north,
    // V makes a full turn. Each run of 9 input poles has the same height.
    fn ellipsoid(b: &mut Body, r: f64, void: bool) {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let ring = [
            (1., 0.),
            (1., 1.),
            (0., 1.),
            (-1., 1.),
            (-1., 0.),
            (-1., -1.),
            (0., -1.),
            (1., -1.),
            (1., 0.),
        ];
        let mut points_mm = Vec::new();
        let mut weights = Vec::new();
        for (i, (radius, z)) in [(0., -1.), (1., -1.), (1., 0.), (1., 1.), (0., 1.)]
            .into_iter()
            .enumerate()
        {
            for (j, (x, y)) in ring.into_iter().enumerate() {
                points_mm.push([r * radius * x, 2. * r * radius * y, 3. * r * z]);
                weights.push(w.powi(((i % 2) + (j % 2)) as i32));
            }
        }
        let start = b.vertices.len();
        b.vertices.extend([points_mm[0], points_mm[36]]);
        let edge = b.edges.len();
        let curve = Curve {
            order: 3,
            points_mm: points_mm.iter().step_by(9).copied().collect(),
            weights: vec![1., w, 1., w, 1.],
            knots: knots(2),
            closed: false,
        };
        b.edges.push(Edge {
            start,
            stop: start + 1,
            reversed: false,
            curve,
        });
        let surface = Surface {
            order: [3, 3],
            dims: [5, 9],
            points_mm,
            weights,
            knots: [knots(2), knots(4)],
            closed: [false, true],
        };
        let uses = [void, !void]
            .map(|opposed| EdgeUse { edge, opposed })
            .into();
        let face = Face {
            surface,
            reversed: !void,
            loops: vec![Loop { outer: true, uses }],
        };
        b.shells.push(Shell {
            void,
            faces: vec![face],
        });
    }

    fn solid() -> Body {
        let mut b = Body {
            vertices: vec![],
            edges: vec![],
            shells: vec![],
        };
        ellipsoid(&mut b, 2., false);
        b
    }

    #[test]
    fn v_fast_surface_and_twinned_seam() -> Result<()> {
        let b = solid();
        assert_eq!(grid([2, 3], |i| i.to_string()), "((0,1,2),(3,4,5))");
        let text = step(&b)?;
        assert_eq!(text, step(&b)?);
        assert!(text.contains("B_SPLINE_SURFACE(2,2,((#23,#24,#25,#26,#27,#28,#29,#30,#31),(#32,"));
        assert!(text.contains("RATIONAL_B_SPLINE_SURFACE(((1.0,0.7071067811865476,1.0,"));
        assert_eq!(text.matches("=PCURVE(").count(), 2);
        assert_eq!(text.matches("=SEAM_CURVE(").count(), 1);
        assert_eq!(text.matches("=EDGE_CURVE(").count(), 1);
        assert_eq!(text.matches("=ORIENTED_EDGE(").count(), 2);
        assert!(text.contains("MANIFOLD_SOLID_BREP("));
        Ok(())
    }

    #[test]
    fn separate_cavity_and_invalid_trim() -> Result<()> {
        let mut b = solid();
        ellipsoid(&mut b, 1., true);
        let text = step(&b)?;
        assert_eq!(text.matches("=CLOSED_SHELL(").count(), 2);
        assert_eq!(text.matches("=ORIENTED_CLOSED_SHELL(").count(), 1);
        assert!(text.contains("BREP_WITH_VOIDS("));
        b.shells[1].faces[0].loops[0].uses[0].opposed = false;
        assert!(step(&b).is_err());
        Ok(())
    }

    #[test]
    fn reject_bad_basis_before_exchanging_shape() {
        let mut b = solid();
        let f = &mut b.shells[0].faces[0].surface;
        f.knots[1][3] = f64::NAN;
        assert!(step(&b).is_err());
        let mut b = solid();
        b.edges[0].curve.weights[1] = 0.;
        assert!(step(&b).is_err());
        assert!(basis(3, 3, &[0., 0., 0., 0., 1., 1.]).is_err());
        assert_eq!(real(1e-20), "1.E-20");
    }
    #[test]
    fn same_poles_do_not_prove_a_seam() -> Result<()> {
        let mut b = solid();
        b.edges[0].curve.weights[1] = 0.75;
        let text = step(&b)?;
        assert!(!text.contains("=PCURVE(") && text.contains("=EDGE_CURVE("));
        let mut b = solid();
        // A discrepancy on just the second side is also disqualifying.
        b.shells[0].faces[0].surface.weights[17] = 0.75;
        assert!(!step(&b)?.contains("=SEAM_CURVE("));
        let mut b = solid();
        b.edges[0].curve.knots[3..5].fill(0.75);
        assert!(!step(&b)?.contains("=PCURVE("));
        b.edges[0].curve.order = 2;
        b.edges[0].curve.knots = vec![0., 0., 0.5, 1., 1.5, 2., 2.];
        assert!(!step(&b)?.contains("=PCURVE("));
        let mut b = solid();
        b.shells[0].faces[0].surface.knots[1][0] = -1.;
        assert!(!step(&b)?.contains("=PCURVE("));
        Ok(())
    }

    #[test]
    fn reversed_rescaled_seam_uses_active_domain() -> Result<()> {
        let mut b = solid();
        let c = &mut b.edges[0].curve;
        c.points_mm.reverse();
        c.weights.reverse();
        for w in &mut c.weights {
            *w *= 5.;
        }
        // Surface domain [0,2], curve domain [10,14], with unequal spans
        // and extension knots outside the active interval.
        let s = &mut b.shells[0].faces[0].surface;
        s.knots[0] = vec![-1., 0., 0., 0.5, 0.5, 2., 2., 3.];
        c.knots = vec![8., 10., 10., 13., 13., 14., 14., 16.];
        b.edges[0].reversed = true;
        let text = step(&b)?;
        assert_eq!(text.matches("=PCURVE(").count(), 2);
        assert_eq!(text.matches("(2,2),(10.0,14.0),.UNSPECIFIED.").count(), 2);
        b.edges[0].curve.knots[3..5].fill(11.);
        assert!(!step(&b)?.contains("=PCURVE("));
        Ok(())
    }
}
