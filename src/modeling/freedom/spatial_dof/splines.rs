//! Open and closed control splines share point variables with the rest of the sketch.
//! At either clamped end, the tangent is parallel to the terminal polygon edge.
pub(super) use super::super::spline_spec::handle;
use super::*;

fn ends(ids: &[usize]) -> [usize; 2] {
    [ids[0], ids[ids.len() - 1]]
}

impl SpatialNetwork {
    pub(super) fn splines(&self) -> &[ControlSpec] {
        self.control_splines.as_deref().unwrap_or_default()
    }
    pub(super) fn open_controls(&self, id: usize) -> Result<&[usize]> {
        let s = index(self.splines(), id)?;
        ensure!(
            !s.closed(),
            "Closed control spline {id} has no endpoint for tangency"
        );
        Ok(s.points())
    }
    pub(super) fn parallel_rows(&self, a: [usize; 2], b: [usize; 2]) -> Result<Vec<Row>> {
        let (u, v) = (self.delta(a)?, self.delta(b)?);
        ensure!(
            length(cross(unit(u)?, unit(v)?)) <= 1e-8,
            "Directions are not parallel"
        );
        // Differentiate v = k*u perpendicular to u. k is a free signed scale.
        Ok(transverse(u)?
            .into_iter()
            .map(|w| {
                diff(
                    self.vector_row(b, w),
                    self.vector_row(a, mul(w, dot(u, v) / dot(u, u))),
                )
            })
            .collect())
    }
    pub(super) fn spline_rows(&self, rule: SpatialRule) -> Result<Vec<Row>> {
        let get = |id| self.open_controls(id);
        let contact = |a: &[usize], b: &[usize]| {
            let p = curves::common(ends(a), ends(b))?;
            self.parallel_rows(handle(a, p), handle(b, p))
        };
        match rule {
            GroundFitSpline { spline } => self.handles().ground(spline, None),
            GroundSpline { spline } => Ok(index(self.splines(), spline)?
                .points()
                .iter()
                .flat_map(|&i| AXES.map(|w| self.row(&[(i, w)])))
                .collect()),
            TangentSpline { line, spline } => contact(&self.ends(line)?, get(spline)?),
            TangentSplineArc { spline, curve } => self.tangent_arc(curve, get(spline)?),
            TangentSplines { splines: [a, b] } => contact(get(a)?, get(b)?),
            _ => unreachable!(),
        }
    }
    pub(super) fn spline_mobility(&self, basis: &Basis) -> Result<Vec<Value>> {
        let direction = |pair| -> Result<(P3, bool)> {
            let d = self.delta(pair)?;
            let mobile = transverse(d)?
                .into_iter()
                .any(|w| norm(&basis.remainder(self.vector_row(pair, w))) > RANK);
            Ok((unit(d)?, mobile))
        };
        let mut report = vec![];
        for (i, spec) in self.splines().iter().enumerate() {
            let ids = spec.points();
            let mut edges = vec![];
            let mut polygon_mm = 0.;
            for points in spec.edges() {
                let d = self.delta(points)?;
                let mm = length(d);
                let mobile = norm(&basis.remainder(self.vector_row(points, unit(d)?))) > RANK;
                let (axis, turn) = direction(points)?;
                polygon_mm += mm;
                edges.push(json!({"points":points,"mm":mm,"length_mobile":mobile,"direction":axis,"direction_mobile":turn}));
            }
            let controls = ids
                .iter()
                .map(|&id| {
                    let [x, y, z] =
                        AXES.map(|w| norm(&basis.remainder(self.row(&[(id, w)]))) > RANK);
                    json!({"point":id,"x":x,"y":y,"z":z})
                })
                .collect::<Vec<_>>();
            let terminal = |i: usize, key: &str| (!spec.closed()).then(|| &edges[i][key]);
            let last = edges.len() - 1;
            report.push(json!({"spline":i+1,"controls":controls,"control_polygon_mm":polygon_mm,
                "closed":spec.closed(),"construction":spec.construction(),"polygon_edges":edges,
                "start_direction":terminal(0,"direction"),"end_direction":terminal(last,"direction"),
                "start_direction_mobile":terminal(0,"direction_mobile"),"end_direction_mobile":terminal(last,"direction_mobile")}));
        }
        Ok(report)
    }
}

impl SpatialNetwork {
    pub(in crate::modeling::freedom) fn fits(&self) -> &[FitSpline] {
        self.fit_splines.as_deref().unwrap_or_default()
    }
    pub(super) fn fit_mobility(&self, basis: &Basis) -> Result<Vec<Value>> {
        self.fits().iter().enumerate().map(|(i,f)|{
            let mut sum=0.;
            let mut chords=Vec::new();
            for points in f.chords(){
                let d=self.delta(points)?;
                let mm=length(d);
                let mobile=norm(&basis.remainder(self.vector_row(points,unit(d)?)))>RANK;
                sum+=mm;
                chords.push(json!({"points":points,"mm":mm,"length_mobile":mobile}));
            }
            let fit_points=f.points.iter().map(|&id|{
                let [x,y,z]=AXES.map(|w|norm(&basis.remainder(self.row(&[(id,w)])))>RANK);
                json!({"point":id,"x":x,"y":y,"z":z})
            }).collect::<Vec<_>>();
            Ok(json!({"spline":i+1,"closed":f.closed,"construction":f.construction,"method":f.method,
                "handles":self.handles().mobility(i+1,basis)?,"fit_points":fit_points,"chords":chords,"length_lower_bound_mm":sum}))
        }).collect()
    }
}
