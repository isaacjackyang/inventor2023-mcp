//! Read and map Inventor's NURBS representation without relying on persistent
//! edge indices. AlternateBody may split seams and analytic faces.
use super::{Context, Matrix, Obj, P3, Result, ensure, exchange::*, xyz};
use std::collections::HashMap;
use windows::core::{IUnknown, Interface};
const ALL_NURBS: i32 = 4 | 16;

// TransientKey fails for alternate solids. Hold IUnknowns until every edge
// use is resolved, so keys cannot be recycled while this map is in scope.
#[derive(Default)]
struct Entities(HashMap<usize, (IUnknown, usize)>);
impl Entities {
    fn insert(&mut self, obj: &Obj, index: usize) -> Result<()> {
        let id = obj.identity()?;
        ensure!(
            self.0.insert(id.as_raw() as usize, (id, index)).is_none(),
            "Duplicate B-rep entity"
        );
        Ok(())
    }
    fn find(&self, obj: &Obj) -> Result<usize> {
        self.0
            .get(&(obj.identity()?.as_raw() as usize))
            .map(|v| v.1)
            .context("Missing topology identity in alternate body")
    }
}

fn count(coll: &Obj, limit: i32) -> Result<usize> {
    let n = coll.int("Count")?;
    ensure!(
        (1..=limit).contains(&n),
        "Invalid topology count {n} (limit {limit})"
    );
    Ok(n as usize)
}

fn mapped(m: &Matrix, p: P3) -> Result<P3> {
    let transformed = m.point(p);
    ensure!(
        transformed.iter().all(|n| n.is_finite()),
        "Non-finite mapped control point"
    );
    Ok(transformed)
}

fn surface(g: &Obj, m: &Matrix, left: &mut usize) -> Result<Surface> {
    let (net, closed) = g.exchange_surface()?;
    let count = net.dims[0] * net.dims[1];
    *left = left.checked_sub(count).context("Too many surface poles")?;
    let points_mm = net
        .points_cm
        .as_chunks::<3>()
        .0
        .iter()
        .map(|p| mapped(m, p.map(|v| v * 10.)))
        .collect::<Result<_>>()?;
    Ok(Surface {
        order: net.order,
        dims: net.dims,
        weights: net.weights,
        points_mm,
        knots: net.knots,
        closed,
    })
}

fn curve(g: &Obj, m: &Matrix, left: &mut usize) -> Result<Curve> {
    let data = g.spline_data()?;
    *left = left
        .checked_sub(data.poles_mm.len())
        .context("Too many curve poles")?;
    let points_mm = data
        .poles_mm
        .into_iter()
        .map(|p| mapped(m, p))
        .collect::<Result<_>>()?;
    Ok(Curve {
        order: data.order.try_into()?,
        points_mm,
        weights: data.weights.unwrap_or_default(),
        knots: data.knots,
        closed: data.closed,
    })
}

pub(super) fn capture(solid: &Obj, m: &Matrix, left: &mut usize) -> Result<Body> {
    let alt = solid
        .indexed("AlternateBody", ALL_NURBS)
        .context("Convert analytic surfaces and trim curves to NURBS")?;
    ensure!(alt.flag("IsSolid")?, "Expected a closed alternate body");
    let mut vertex_ids = Entities::default();
    let mut vertices = vec![];
    let list = alt.obj("Vertices")?;
    for i in 1..=count(&list, 32768)? {
        let v = list.item(i as i32)?;
        vertex_ids.insert(&v, vertices.len())?;
        vertices.push(mapped(m, xyz(&v.obj("Point")?)?)?);
    }
    let mut edges = vec![];
    let mut edge_ids = Entities::default();
    let list = alt.obj("Edges")?;
    for i in 1..=count(&list, 32768)? {
        let e = list.item(i as i32)?;
        ensure!(
            e.int("GeometryType")? == 5128,
            "Edge {i} has no NURBS curve"
        );
        edge_ids.insert(&e, edges.len())?;
        edges.push(Edge {
            start: vertex_ids.find(&e.obj("StartVertex")?)?,
            stop: vertex_ids.find(&e.obj("StopVertex")?)?,
            reversed: e.flag("IsParamReversed")?,
            curve: curve(&e.obj("Geometry")?, m, left)
                .with_context(|| format!("Read curve {i}"))?,
        });
    }
    let list = alt.obj("FaceShells")?;
    let mut shells = vec![];
    let mut uses_left = 2 * edges.len() as i32;
    let mut faces_left = 16384;
    for i in 1..=count(&list, 256)? {
        let shell = list.item(i as i32)?;
        ensure!(shell.flag("IsClosed")?, "Open alternate shell");
        let mut faces = vec![];
        let list = shell.obj("Faces")?;
        let n = count(&list, faces_left)?;
        faces_left -= n as i32;
        for j in 1..=n {
            let face = list.item(j as i32)?;
            ensure!(
                face.int("SurfaceType")? == 5897,
                "Face {j} has no NURBS surface"
            );
            let surface = surface(&face.obj("Geometry")?, m, left)
                .with_context(|| format!("Read surface {j}"))?;
            let mut loops = vec![];
            let list = face.obj("EdgeLoops")?;
            for k in 1..=count(&list, uses_left)? {
                let ring = list.item(k as i32)?;
                let list = ring.obj("EdgeUses")?;
                let mut uses = vec![];
                let n = count(&list, uses_left)?;
                uses_left -= n as i32;
                for t in 1..=n {
                    let u = list.item(t as i32)?;
                    uses.push(EdgeUse {
                        edge: edge_ids.find(&u.obj("Edge")?)?,
                        opposed: u.flag("IsOpposedToEdge")?,
                    });
                }
                loops.push(Loop {
                    outer: ring.flag("IsOuterEdgeLoop")?,
                    uses,
                });
            }
            faces.push(Face {
                surface,
                reversed: face.flag("IsParamReversed")?,
                loops,
            });
        }
        shells.push(Shell {
            void: shell.flag("IsVoid")?,
            faces,
        });
    }
    ensure!(uses_left == 0, "Invalid edge use count");
    Ok(Body {
        vertices,
        edges,
        shells,
    })
}
