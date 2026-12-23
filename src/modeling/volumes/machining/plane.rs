//! Native WorkPlanes are not exposed by Apprentice. For saved assemblies
//! reconstruct only the three coordinate planes, using the occurrence's
//! assembly-context transform. Live previews always read the native plane.
use super::*;
use crate::com::Dispatch;
use face::{Termination, local_plane};

request!(AssemblyCutPlanes {
    source:AssemblySource,
    /// Exact part or subassembly path. Omit for the root IAM.
    occurrence:Option<OccPath>,
    offset:Option<u32>
});

#[derive(Serialize, Deserialize, JsonSchema, Clone, Copy)]
#[serde(rename_all = "lowercase")]
pub(super) enum Base {
    Yz,
    Xz,
    Xy,
}
const BASES: [Base; 3] = [Base::Yz, Base::Xz, Base::Xy];

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum PlaneLimit {
    /// Coordinate plane of the root IAM, part or subassembly.
    Origin {
        plane: Base,
        occurrence: Option<OccPath>,
    },
    /// Existing work plane from assembly_cut_planes. Live IAM only.
    Named {
        occurrence: Option<OccPath>,
        name: String,
        geometry_version: String,
    },
    /// Create a hidden fixed work plane in the same transaction as the cut.
    Fixed { point_mm: P3, normal: P3 },
}

struct Owner {
    occ: Option<Obj>,
}
impl Owner {
    fn new(c: Option<&Obj>, path: &Option<OccPath>) -> Result<Self> {
        Ok(Self {
            occ: path
                .as_ref()
                .map(|p| p.component(c.context("Occurrence planes require an IAM")?))
                .transpose()?,
        })
    }
    fn collection(&self, c: &Obj) -> Result<Obj> {
        match &self.occ {
            Some(o) => o
                .obj("Definition")?
                .interface(if o.int("DefinitionDocumentType")? == PART {
                    Dispatch::PartDefinition
                } else {
                    Dispatch::AssemblyDefinition
                })?
                .obj("WorkPlanes"),
            None => c.obj("WorkPlanes"),
        }
    }
    fn proxy(&self, w: Obj) -> Result<Obj> {
        match &self.occ {
            Some(o) => o.proxy(&w),
            None => Ok(w),
        }
    }
    fn basis(&self, plane: Base) -> Result<(P3, P3)> {
        let axis = plane as usize;
        if let Some(o) = &self.occ {
            let transform = o.obj("Transformation")?;
            let rows = iam::rotation(&transform)?;
            Ok((
                xyz(&transform.obj("Translation")?)?,
                unit(rows.map(|r| r[axis]))?,
            ))
        } else {
            let mut normal = [0.; 3];
            normal[axis] = 1.;
            Ok(([0.; 3], normal))
        }
    }
}
pub(super) fn geometry(w: &Obj) -> Result<(P3, P3)> {
    let p = w.obj("Plane")?;
    Ok((
        xyz(&p.obj("RootPoint")?)?,
        unit(inspect::vector(&p.obj("Normal")?)?)?,
    ))
}
fn same_plane(expected: (P3, P3), actual: (P3, P3)) -> Result<()> {
    ensure!(
        dot(expected.1, actual.1).abs() > 1. - 1e-10
            && dot(sub(actual.0, expected.0), expected.1).abs() < 1e-5,
        "Work plane differs from the reviewed coordinate system"
    );
    Ok(())
}

pub fn assembly_cut_planes(p: AssemblyCutPlanes) -> Result<Value> {
    p.source.read(|c|{
        let version=c.text("ModelGeometryVersion")?;
        let live=p.source.document_id.is_some();
        let owner=Owner::new(Some(c),&p.occurrence)?;
        let planes=live.then(||owner.collection(c)).transpose()?;
        let count=if let Some(list)=&planes{list.int("Count")?}else{3};
        ensure!(count>=3,"Origin planes unavailable");
        let start=p.offset.unwrap_or_default().min(count as u32) as i32;
        let end=start.saturating_add(50).min(count);
        let mut items=vec![];
        for i in start+1..=end{
            let base=BASES.get(i as usize-1).copied();
            let mut entry=json!({"index":i,"eligible":false});
            let result=(||->Result<_>{
                let (point,normal,reference)=if let Some(list)=&planes{
                    let w=list.item(i)?;
                    let name=w.text("Name")?;
                    entry["name"]=json!(name);
                    let health=w.int("HealthStatus")?;
                    entry["health"]=json!(health);
                    ensure!(health==11778,"Unhealthy work plane");
                    let proxy=owner.proxy(w)?;
                    let (pt,n)=geometry(&proxy)?;
                    let reference=if let Some(plane)=base{
                        same_plane(owner.basis(plane)?,(pt,n))?;
                        PlaneLimit::Origin{plane,occurrence:p.occurrence.clone()}
                    }else{
                        check::label(&name)?;
                        PlaneLimit::Named{occurrence:p.occurrence.clone(),name,geometry_version:version.clone()}
                    };
                    (pt,n,reference)
                }else{
                    let plane=base.context("No saved named work planes")?;
                    let (pt,n)=owner.basis(plane)?;
                    (pt,n,PlaneLimit::Origin{plane,occurrence:p.occurrence.clone()})
                };
                Ok((point,normal,reference))
            })();
            match result{
                Ok((point,n,r))=>{
                    entry["eligible"]=json!(true);
                    entry["plane_point_mm"]=json!(point);
                    entry["normal"]=json!(n);
                    entry["to_plane"]=json!(r);
                }
                Err(e)=>entry["error"]=json!(format!("{e:#}"))
            }
            items.push(entry);
        }
        ensure!(c.text("ModelGeometryVersion")?==version,"Assembly changed while reading work planes");
        Ok(json!({"geometry_version":version,"occurrence":p.occurrence,"items":items,"total":count,"next_offset":(end<count).then_some(end),
            "source":if live{"native_work_planes"}else{"computed_origins"},"named_available":live}))
    })
}

impl PlaneLimit {
    pub fn resolve(&self, c: Option<&Obj>, active: bool, frame: &Frame) -> Result<Termination> {
        let (pt, n, entity, source) = match self {
            Self::Fixed { point_mm, normal } => {
                check::coord(*point_mm)?;
                check::vector(*normal)?;
                (*point_mm, unit(*normal)?, None, "new_fixed")
            }
            Self::Origin { plane, occurrence } => {
                let owner = Owner::new(c, occurrence)?;
                let expected = owner.basis(*plane)?;
                if active {
                    let native = owner
                        .collection(c.context("Expected active assembly")?)?
                        .item(*plane as i32 + 1)?;
                    ensure!(
                        native.int("HealthStatus")? == 11778,
                        "Unhealthy origin plane"
                    );
                    let proxy = owner.proxy(native)?;
                    let actual = geometry(&proxy)?;
                    same_plane(expected, actual)?;
                    (actual.0, actual.1, Some(proxy), "native_origin")
                } else {
                    (expected.0, expected.1, None, "computed_origin")
                }
            }
            Self::Named {
                occurrence,
                name,
                geometry_version,
            } => {
                ensure!(
                    active,
                    "Named work planes require an active assembly. Read assembly_cut_planes with document_id"
                );
                let c = c.context("Expected active assembly")?;
                check::label(name)?;
                ensure!(
                    c.text("ModelGeometryVersion")? == *geometry_version,
                    "Stale work plane. Read assembly_cut_planes again"
                );
                let owner = Owner::new(Some(c), occurrence)?;
                let native = owner.collection(c)?.item(name.as_str())?;
                ensure!(
                    native.text("Name")? == *name && native.int("HealthStatus")? == 11778,
                    "Work plane mismatch or unhealthy plane"
                );
                let proxy = owner.proxy(native)?;
                let (point, n) = geometry(&proxy)?;
                (point, n, Some(proxy), "native_named")
            }
        };
        let cap = local_plane(frame, pt, n)?;
        Ok(Termination {
            entity,
            work: Some((pt, n)),
            cap: Some(cap),
            curved: None,
            extend: false,
            covered: true,
            report: json!({
                "to_plane":self,"plane_point_mm":pt,"normal":n,"source":source,"unbounded":true
            }),
        })
    }
}
impl Termination {
    pub fn native(&self) -> Result<&Obj> {
        self.entity
            .as_ref()
            .context("Missing native end plane or face")
    }
    pub fn materialize(&mut self, x: &Ctx<'_>) -> Result<()> {
        if self.entity.is_some() {
            return Ok(());
        }
        ensure!(
            self.report["source"] == "new_fixed",
            "An offline plane cannot be applied"
        );
        let (pt, n) = self.work.context("Missing work plane geometry")?;
        let reference = if n[0].abs() < 0.8 {
            [1., 0., 0.]
        } else {
            [0., 1., 0.]
        };
        let first = unit(cross(reference, n))?;
        let second = unit(cross(n, first))?;
        let plane = x.c.obj("WorkPlanes")?.make(
            "AddFixed",
            vec![
                x.p3(pt)?.as_arg(),
                x.unit(first)?.as_arg(),
                x.unit(second)?.as_arg(),
                false.into(),
            ],
        )?;
        plane.set("Visible", false)?;
        same_plane((pt, n), geometry(&plane)?)?;
        self.entity = Some(plane);
        Ok(())
    }
    pub fn verify_work(&self, actual: &Obj, expected: (P3, P3)) -> Result<()> {
        same_plane(expected, geometry(actual)?)?;
        let reviewed = self.native()?;
        let path = &self.report["to_plane"]["occurrence"];
        if !path.is_null() {
            ensure!(
                json!(OccPath::native(&actual.obj("ContainingOccurrence")?)?) == *path
                    && actual
                        .obj("NativeObject")?
                        .same(&reviewed.obj("NativeObject")?)?,
                "Work plane proxy changed"
            );
        } else {
            ensure!(
                reviewed.same(actual)?,
                "Native work plane reference changed"
            );
        }
        Ok(())
    }
}
