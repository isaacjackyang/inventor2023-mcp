//! One planar cubic in a transported frame. Bounds use derivative control
//! hulls on each de Casteljau subinterval, including inflections.
use super::*;
use select::norm;

#[derive(Clone, Copy)]
pub(super) struct Cubic(pub [P3; 4]);
impl Cubic {
    pub fn split(self) -> [Self; 2] {
        let [a, b, c, d] = self.0;
        let mid = |a, b| mul(add(a, b), 0.5);
        let (u, v, w) = (mid(a, b), mid(b, c), mid(c, d));
        let (s, t) = (mid(u, v), mid(v, w));
        let p = mid(s, t);
        [Self([a, u, s, p]), Self([p, t, w, d])]
    }
    pub fn derivatives(self) -> ([P3; 3], [P3; 2]) {
        let v = std::array::from_fn(|i| mul(sub(self.0[i + 1], self.0[i]), 3.));
        (v, [mul(sub(v[1], v[0]), 2.), mul(sub(v[2], v[1]), 2.)])
    }
    // Arc length lies between endpoint distance and control polygon length.
    pub fn length(self) -> Result<P2> {
        fn visit(c: Cubic, depth: u32, work: &mut usize) -> Result<P2> {
            *work += 1;
            ensure!(*work <= 131072, "Bezier length subdivision limit");
            let low = select::distance(c.0[0], c.0[3]);
            let high =
                c.0.windows(2)
                    .map(|w| select::distance(w[0], w[1]))
                    .sum::<f64>()
                    .max(low);
            if high - low <= high * 2e-8 + 1e-13 {
                return Ok([(high + low) / 2., (high - low) / 2. + 1e-14]);
            }
            ensure!(depth < 30, "Bezier arc length did not converge");
            let [a, b] = c.split();
            let l = visit(a, depth + 1, work)?;
            let r = visit(b, depth + 1, work)?;
            Ok([l[0] + r[0], l[1] + r[1]])
        }
        visit(self, 0, &mut 0)
    }
    pub fn leg(self, f: &Frame, normal: P3, length: f64, turn: f64) -> Result<Leg3> {
        self.as_leg(f, normal, length, turn, false, None)
    }
    pub fn as_leg(
        self,
        f: &Frame,
        normal: P3,
        length: f64,
        turn: f64,
        spatial: bool,
        source: Option<&SplineRef>,
    ) -> Result<Leg3> {
        if let Some(s) = source {
            ensure!(spatial, "source_3d requires a 3D span");
            s.validate()?;
        }
        let dir = |[x, y, z]: P3| add(add(mul(f.x, x), mul(f.y, y)), mul(f.z, z));
        let world = self.0.map(|p| add(f.origin, dir(p)));
        for p in world {
            check::coord(p)?;
        }
        let tangent = unit(sub(self.0[1], self.0[0]))?;
        let plane = unit(cross(tangent, normal))?;
        ensure!(
            spatial
                || self
                    .0
                    .iter()
                    .all(|&p| dot(sub(p, self.0[0]), plane).abs() < 1e-7),
            "Each Bezier span must be planar"
        );
        Ok(Leg3 {
            spatial,
            source_3d: source.cloned(),
            start_world_mm: world[0],
            end_world_mm: world[3],
            poles_world_mm: Some(world),
            mid_world_mm: Some(Cubic(world).split()[0].0[3]),
            tangent: dir(tangent),
            normal: dir(unit(cross(plane, tangent))?),
            length_mm: length,
            turn_deg: turn.to_degrees(),
        })
    }
}

pub(super) struct Sweep<'a> {
    pub motion: &'a mut Motion3,
    pub cells: &'a mut Vec<Cell>,
    pub frame: &'a Frame,
    pub span: f64,
    pub tol: f64,
}
impl Sweep<'_> {
    pub fn append(
        &mut self,
        start: Basis,
        control: [P2; 3],
        angle: f64,
        guide: Option<&Guide>,
    ) -> Result<Basis> {
        ensure!(
            angle.abs() <= 360. && control[0][0] > 1e-6 && control[0][1] == 0.,
            "Bezier starts along the tangent. Use [positive,0] for the first pole"
        );
        let (x, y) = angle.to_radians().sin_cos();
        let n = [x, y];
        let normal = start.axis(n);
        let map = |[u, v]: P2| add(start.c, add(mul(start.t, u), mul(normal, v)));
        let [b, c, d] = control.map(map);
        let curve = Cubic([start.c, b, c, d]);
        for p in curve.0 {
            check::coord(p)?;
        }
        ensure!(
            select::distance(c, d) > 1e-6 && select::distance(start.c, d) > 1e-6,
            "Collapsed Bezier endpoint"
        );
        let mut turn = 0.;
        self.refine(curve, n, 0, &mut turn)?;
        let [length, error] = curve.length()?;
        let m = &mut self.motion;
        m.length += length;
        m.length_error += error;
        m.weight += length;
        m.bend[0] -= turn * x;
        m.bend[1] -= turn * y;
        m.path.push(curve.leg(self.frame, normal, length, turn)?);
        if let (Some(g), Some(rail)) = (guide, &mut m.rail) {
            ensure!(
                dot2(n, g.offset_mm).abs() <= 1e-8,
                "Offset rails on Bezier spans must follow the binormal"
            );
            let offset = start.axis(g.offset_mm);
            rail.push(
                Cubic(curve.0.map(|p| add(p, offset))).leg(self.frame, normal, length, turn)?,
            );
        }
        Ok(*m.stations.last().context("Missing end frame")?)
    }

    fn refine(&mut self, curve: Cubic, n: P2, depth: u32, total: &mut f64) -> Result<()> {
        ensure!(
            depth <= 22 && self.motion.stations.len() <= 2048,
            "Bezier cusp, too tight a bend or more than 2048 intervals"
        );
        let a = *self.motion.stations.last().context("Missing curve start")?;
        let (v, acc) = curve.derivatives();
        let min = v.iter().map(|&p| dot(p, a.t)).fold(f64::INFINITY, f64::min);
        let max = v.map(norm).into_iter().fold(0., f64::max);
        let accel = norm(acc[0]).max(norm(acc[1]));
        let cross_max = v
            .iter()
            .flat_map(|&p| acc.map(|q| norm(cross(p, q))))
            .fold(0., f64::max);
        let lower = min.max(1e-15);
        let omega = cross_max / lower.powi(2);
        let alpha = (max * norm(sub(acc[1], acc[0])) / lower.powi(2)) + 2. * omega * accel / lower;
        // A path at signed distance d has velocity (speed - d*turn_rate) T.
        // Its deviation from the chord is bounded by max |P''| / 8.
        let second = accel + self.span * (alpha + omega * omega);
        let pad = second / 8.;
        let progress = min - self.span * omega;
        if min <= 1e-10 || omega > 0.1 || progress <= 0. || pad > self.tol || pad > 0.08 * progress
        {
            for part in curve.split() {
                self.refine(part, n, depth + 1, total)?;
            }
            return Ok(());
        }
        let end = unit(v[2])?;
        let turn = dot(end, a.axis(n)).atan2(dot(end, a.t));
        let mut b = a.bend(n, 0., turn);
        b.c = curve.0[3];
        let mut cell = Cell::new(a, b, n, self.span, 0., 0.);
        cell.pad = pad;
        cell.bounds = Box3::from_points(&cell.pts, pad);
        ensure!(
            self.cells.iter().rev().skip(1).all(|c| cell.separate(c)),
            "Bezier sweep envelopes may intersect"
        );
        self.cells.push(cell);
        *total += turn;
        let m = &mut self.motion;
        m.sag = m.sag.max(pad);
        // Integrate the displacement bound t(1-t) max |P''| / 2
        // times the path speed at any fixed binormal coordinate.
        m.deviations.push(Deviation {
            index: m.stations.len() - 1,
            axis: Some([n[1], -n[0]]),
            area_per_width: second * (max + self.span * omega) / 12.,
        });
        m.stations.push(b);
        Ok(())
    }
}
