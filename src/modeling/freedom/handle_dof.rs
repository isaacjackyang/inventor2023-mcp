//! Local coordinates for an independent fit handle. If u is the current unit
//! tangent, the D components of q encode du + u * dw. Thus the longitudinal
//! component changes only the weight, and the transverse components rotate u.
//! Fit-point motion stays in the existing point columns, even at shared joins.
use super::*;
use cage::{cross, mul};
use select::{dot as inner, norm as magnitude, sub, unit as normalized};

#[derive(Clone, Copy, Debug, Serialize, Deserialize, JsonSchema, PartialEq, Eq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum FitAxis {
    /// 1-based line in the network.
    Line { line: usize },
    /// 1-based spline and local fit slot (not the shared vertex ID).
    Handle { spline: usize, point: usize },
}

#[derive(Clone, Copy)]
enum Driver {
    Slot(usize),
    Chord([usize; 2], f64),
}

pub(super) struct Layout<'a> {
    fits: &'a [FitSpline],
    dim: usize,
    n: usize,
}
pub(super) fn count(fits: &[FitSpline]) -> usize {
    fits.iter().map(|f| f.handles.len()).sum()
}
fn axis(v: &[f64]) -> Result<P3> {
    ensure!(matches!(v.len(), 2 | 3), "Invalid handle axis");
    normalized([v[0], v[1], v.get(2).copied().unwrap_or_default()])
}
fn project(u: P3, v: P3) -> P3 {
    sub(v, mul(u, inner(u, v)))
}

impl SketchNetwork {
    pub(super) fn handles(&self) -> Layout<'_> {
        Layout {
            fits: self.fits(),
            dim: 2,
            n: self.n(),
        }
    }
}
impl SpatialNetwork {
    pub(super) fn handles(&self) -> Layout<'_> {
        Layout {
            fits: self.fits(),
            dim: 3,
            n: self.n(),
        }
    }
}
impl Layout<'_> {
    fn offset(&self, spline: usize) -> Result<usize> {
        index(self.fits, spline)?;
        Ok(self.n - count(&self.fits[spline - 1..]) * self.dim)
    }
    fn slot(&self, spline: usize, point: usize) -> Result<(usize, P3)> {
        let f = index(self.fits, spline)?;
        let j = f
            .handles
            .iter()
            .position(|h| h.point == point)
            .context("A handle relation needs an active handle at this fit slot")?;
        Ok((
            self.offset(spline)? + j * self.dim,
            axis(&f.handles[j].tangent)?,
        ))
    }
    pub(super) fn planar_ray(&self, spline: usize, point: usize) -> Result<(usize, P2)> {
        let (_, u) = self.slot(spline, point)?;
        let vertex = *index(&index(self.fits, spline)?.points, point)?;
        Ok((vertex, [u[0], u[1]]))
    }
    pub(super) fn span(&self, spline: usize, point: usize) -> Result<Row> {
        let (offset, u) = self.slot(spline, point)?;
        Ok(self.row(offset, u))
    }
    pub(super) fn rotation(&self, spline: usize, point: usize) -> Result<Row> {
        let (offset, u) = self.slot(spline, point)?;
        Ok(self.row(offset, [-u[1], u[0], 0.]))
    }
    fn row(&self, offset: usize, v: P3) -> Row {
        let mut row = vec![0.; self.n];
        row[offset..offset + self.dim].copy_from_slice(&v[..self.dim]);
        row
    }
    fn lock(&self, offset: usize, n: usize) -> Vec<Row> {
        (offset..offset + n)
            .map(|i| {
                let mut r = vec![0.; self.n];
                r[i] = 1.;
                r
            })
            .collect()
    }
    pub(super) fn ground(&self, spline: usize, point: Option<usize>) -> Result<Vec<Row>> {
        let f = index(self.fits, spline)?;
        if let Some(p) = point {
            let (offset, _) = self.slot(spline, p)?;
            // A native 3D handle ground fixes its vector only. Its pivot
            // remains free until a separate point constraint anchors it.
            if self.dim == 3 {
                return Ok(self.lock(offset, self.dim));
            }
            let id = *index(&f.points, p)?;
            let mut rows = self.lock(self.dim * (id - 1), self.dim);
            rows.extend(self.lock(offset, self.dim));
            return Ok(rows);
        }
        let mut rows = Vec::new();
        for &id in &f.points {
            rows.extend(self.lock(self.dim * (id - 1), self.dim));
        }
        rows.extend(self.lock(self.offset(spline)?, self.dim * f.handles.len()));
        Ok(rows)
    }
    pub(super) fn relation<const D: usize>(
        &self,
        axes: [FitAxis; 2],
        perpendicular: bool,
        lines: &[[usize; 2]],
        points: &[[f64; D]],
    ) -> Result<Vec<Row>> {
        ensure!(
            axes[0] != axes[1] && axes.iter().any(|a| matches!(a, FitAxis::Handle { .. })),
            "Use two distinct axes with at least one fit handle"
        );
        // The two terms below are the differentials of unit directions, not
        // of the raw chord vectors. Reversing either axis preserves rank.
        let frame = |a| -> Result<(P3, Driver)> {
            match a {
                FitAxis::Handle { spline, point } => {
                    let (i, u) = self.slot(spline, point)?;
                    Ok((u, Driver::Slot(i)))
                }
                FitAxis::Line { line } => {
                    let ids @ [a, b] = *index(lines, line)?;
                    let x = index(points, a)?;
                    let y = index(points, b)?;
                    let d = std::array::from_fn(|k| if k < D { y[k] - x[k] } else { 0. });
                    Ok((normalized(d)?, Driver::Chord(ids, magnitude(d))))
                }
            }
        };
        let a = frame(axes[0])?;
        let b = frame(axes[1])?;
        let (u, v) = (a.0, b.0);
        let row = |(d, driver), w| -> Row {
            let p = project(d, w);
            match driver {
                Driver::Slot(i) => self.row(i, p),
                Driver::Chord([i, j], mm) => {
                    let g = mul(p, 1. / mm);
                    diff(
                        self.row((j - 1) * self.dim, g),
                        self.row((i - 1) * self.dim, g),
                    )
                }
            }
        };
        if perpendicular {
            ensure!(
                inner(u, v).abs() <= 1e-8,
                "Handle directions are not perpendicular"
            );
            Ok(vec![diff(row(a, v), row(b, mul(u, -1.)))])
        } else {
            ensure!(
                magnitude(cross(u, v)) <= 1e-8,
                "Handle directions are not parallel"
            );
            let normals = if self.dim == 2 {
                vec![[-u[1], u[0], 0.]]
            } else {
                spatial_dof::transverse(u)?.to_vec()
            };
            Ok(normals
                .into_iter()
                .map(|w| diff(row(a, w), row(b, mul(w, inner(u, v).signum()))))
                .collect())
        }
    }
    pub(super) fn mobility(&self, spline: usize, basis: &Basis) -> Result<Vec<Value>> {
        let f = index(self.fits, spline)?;
        f.handles.iter().map(|h|{
            let (base,u)=self.slot(spline,h.point)?;
            let mut rotations=Basis::default();
            let normals=if self.dim==2{vec![[-u[1],u[0],0.]]}else{spatial_dof::transverse(u)?.to_vec()};
            for g in normals {
                let r=basis.remainder(self.row(base,g));
                if norm(&r)>RANK{rotations.insert(vec![r]);}
            }
            let weight=norm(&basis.remainder(self.row(base,u)))>RANK;
            Ok(json!({"point":h.point,"vertex":f.points[h.point-1],"tangent":&u[..self.dim],"weight":h.weight,
            "direction_dof":rotations.0.len(),"direction_mobile":!rotations.0.is_empty(),"weight_mobile":weight}))
        }).collect()
    }
    pub(super) fn motion(&self, basis: &Basis, example: &mut Option<Row>) -> Result<Vec<Value>> {
        let mut rows = vec![];
        for (i, f) in self.fits.iter().enumerate() {
            for h in &f.handles {
                let (base, u) = self.slot(i + 1, h.point)?;
                if example.is_none() {
                    for r in self.lock(base, self.dim) {
                        let v = basis.remainder(r);
                        let m = norm(&v);
                        if m > RANK {
                            *example = Some(v.iter().map(|x| x / m).collect());
                            break;
                        }
                    }
                }
                rows.push((i + 1, h.point, base, u));
            }
        }
        let Some(v) = example else { return Ok(vec![]) };
        Ok(rows.into_iter().map(|(spline,point,base,u)|{
            let d=std::array::from_fn(|k|if k<self.dim{v[base+k]}else{0.});
            json!({"spline":spline,"point":point,"tangent_rate":&project(u,d)[..self.dim],"weight_rate":inner(u,d)})
        }).collect())
    }
}

impl FitAxis {
    pub(super) fn object(self, lines: &[Obj], fits: &[Obj]) -> Result<Obj> {
        match self {
            Self::Line { line } => Ok(index(lines, line)?.clone()),
            Self::Handle { spline, point } => {
                let f = index(fits, spline)?;
                let p = f.indexed("FitPoint", i32::try_from(point)?)?;
                let h = f.make("GetHandle", vec![p.as_arg()])?;
                ensure!(
                    h.obj("Spline")?.same(f)? && h.obj("FitPoint")?.same(&p)?,
                    "Wrong handle attachment"
                );
                Ok(h)
            }
        }
    }
    pub(super) fn read(obj: &Obj, lines: &[Obj], fits: &[Obj]) -> Result<Self> {
        for (i, line) in lines.iter().enumerate() {
            if line.same(obj)? {
                return Ok(Self::Line { line: i + 1 });
            }
        }
        for (i, f) in fits.iter().enumerate() {
            for j in 1..=spline_spec::fit_count(f)? {
                let p = f.indexed("FitPoint", j)?;
                if bool::try_from(&f.call("GetHandleStatus", vec![p.as_arg()])?)? {
                    let axis = Self::Handle {
                        spline: i + 1,
                        point: j as usize,
                    };
                    if axis.object(lines, fits)?.same(obj)? {
                        return Ok(axis);
                    }
                }
            }
        }
        bail!("Expected a known active spline handle or sketch line")
    }
    pub(super) fn read_ground(obj: &Obj, fits: &[Obj]) -> Result<(usize, usize)> {
        let Self::Handle { spline, point } = Self::read(obj, &[], fits)? else {
            bail!("Expected a grounded fit handle")
        };
        Ok((spline, point))
    }
}
// The sketch collections may include owned handle lines and endpoints.
// Filter only actual COM identities. Never infer ownership by position.
pub(super) struct Owned {
    handles: Vec<windows::core::IUnknown>,
    endpoints: Vec<windows::core::IUnknown>,
}
impl Owned {
    pub(super) fn collect(fits: &[Obj]) -> Result<Self> {
        let mut out = Self {
            handles: vec![],
            endpoints: vec![],
        };
        let mut vertices = vec![];
        for (i, f) in fits.iter().enumerate() {
            for j in 1..=spline_spec::fit_count(f)? {
                let p = f.indexed("FitPoint", j)?;
                vertices.push(p.identity()?);
                if !bool::try_from(&f.call("GetHandleStatus", vec![p.as_arg()])?)? {
                    continue;
                }
                let h = FitAxis::Handle {
                    spline: i + 1,
                    point: j as usize,
                }
                .object(&[], fits)?;
                ensure!(
                    !h.flag("Reference")? && matches!(h.int("ConstraintStatus")?, 51713 | 51714),
                    "Unsupported tangent handle status"
                );
                if !out.handles.contains(&h.identity()?) {
                    out.handles.push(h.identity()?);
                    for end in ["StartSketchPoint", "EndSketchPoint"] {
                        out.endpoints.push(h.obj(end)?.identity()?);
                    }
                }
            }
        }
        out.endpoints.retain(|id| !vertices.contains(id));
        Ok(out)
    }
    pub(super) fn check(&self, o: &Obj) -> Result<()> {
        ensure!(
            self.handles.contains(&o.identity()?),
            "Unmatched tangent handle in native sketch"
        );
        Ok(())
    }
    pub(super) fn is_handle(&self, o: &Obj) -> Result<bool> {
        Ok(self.handles.contains(&o.identity()?))
    }
    pub(super) fn filter(&self, points: Vec<Obj>, limit: usize) -> Result<Vec<Obj>> {
        let mut result = Vec::new();
        for p in points {
            if !self.endpoints.contains(&p.identity()?) {
                result.push(p);
            }
        }
        ensure!(result.len() <= limit, "Too many independent sketch points");
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn shared_vertex_has_independent_handles() -> Result<()> {
        let mut net: SketchNetwork = serde_json::from_value(json!({
            "points_mm":[[0,0],[1,1],[2,0],[3,-1],[4,0]],
            "fit_splines":[{"points":[1,2,3],"handles":[{"point":3,"tangent":[1,-1]}]},
                {"points":[3,4,5],"handles":[{"point":1,"tangent":[-2,2]}]}],
            "constraints":[{"kind":"ground_fit_spline","spline":1},
                {"kind":"fit_handle_relation","axes":[{"kind":"handle","spline":1,"point":3},{"kind":"handle","spline":2,"point":1}]}]
        }))?;
        let result = net.analyze()?;
        assert_eq!(result["variables"], 14);
        assert_eq!(result["rank"], 9);
        assert_eq!(result["remaining_after_suggestions"], 1);
        let a = &result["fit_spline_mobile"][0]["handles"][0];
        let b = &result["fit_spline_mobile"][1]["handles"][0];
        assert_eq!(a["vertex"], 3);
        assert_eq!(b["vertex"], 3);
        assert_eq!(a["weight_mobile"], false);
        assert_eq!(b["weight_mobile"], true);
        assert_eq!(b["direction_dof"], 0);
        net.constraints.as_mut().unwrap().push(GroundFitHandle {
            spline: 2,
            point: 1,
        });
        assert_eq!(net.analyze()?["dependent_constraints"], json!([3]));
        Ok(())
    }
    #[test]
    fn fixed_vertices_still_admit_direction_and_weight_motion() -> Result<()> {
        let net: SpatialNetwork = serde_json::from_value(json!({
            "points_mm":[[0,0,0],[1,0,0],[2,1,1]],"lines":[[1,2]],
            "fit_splines":[{"points":[1,2,3],"handles":[{"point":2,"tangent":[0,2,2]}]}],
            "constraints":[{"kind":"ground_line","line":1},{"kind":"ground","point":3},
            {"kind":"fit_handle_relation","axes":[{"kind":"handle","spline":1,"point":2},{"kind":"line","line":1}],"perpendicular":true}]
        }))?;
        let v = net.analyze()?;
        assert_eq!(v["variables"], 12);
        assert_eq!(v["rank_gains"], json!([6, 3, 1]));
        assert_eq!(v["degrees_of_freedom"], 2);
        assert_eq!(v["fit_spline_mobile"][0]["handles"][0]["direction_dof"], 1);
        assert_eq!(v["mobile"], json!([]));
        assert_eq!(v["handle_unit_motion"][0]["tangent_rate"][0], 0.);
        assert!(
            v["handle_unit_motion"][0]["weight_rate"]
                .as_f64()
                .unwrap()
                .abs()
                > 0.6
        );
        Ok(())
    }
}
