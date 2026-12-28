use super::check::{Symbols, angle, coord, index, indices, vector};
use super::select::{dot, norm, normal, sub, unit};
use super::*;
request!(Direct { edit: DirectAction });
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum DirectAction {
    Translate {
        name: String,
        body: i32,
        faces: Vec<i32>,
        delta_mm: P3,
        blend: Option<bool>,
    },
    Rotate {
        name: String,
        body: i32,
        faces: Vec<i32>,
        origin_mm: P3,
        axis: P3,
        angle_deg: f64,
        blend: Option<bool>,
    },
    Offset {
        name: String,
        body: i32,
        faces: Vec<i32>,
        signed_mm: f64,
        chain: Option<bool>,
    },
    CylinderRadius {
        name: String,
        body: i32,
        face: i32,
        radius_mm: f64,
    },
    FilletRadius {
        feature: String,
        group: i32,
        radius_mm: f64,
    },
    MatchPlane {
        name: String,
        body: i32,
        face: i32,
        target: Boundary,
    },
    /// New independent base feature. Keep the source body. Abort if scaling is unsupported.
    ScaleCopy {
        name: String,
        body: i32,
        factors: P3,
        center_mm: P3,
    },
}
fn radius_offset(old: f64, new: f64, inward: bool) -> Result<f64> {
    positive(new)?;
    let delta = if inward { old - new } else { new - old };
    ensure!(delta.abs() > 1e-6, "Radius unchanged");
    Ok(delta)
}
impl Direct {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        use DirectAction::*;
        let name = match &self.edit {
            Translate {
                name,
                body,
                faces,
                delta_mm,
                ..
            } => {
                index(*body)?;
                indices(faces)?;
                vector(*delta_mm)?;
                name
            }
            Rotate {
                name,
                body,
                faces,
                axis,
                origin_mm,
                angle_deg,
                ..
            } => {
                index(*body)?;
                indices(faces)?;
                vector(*axis)?;
                coord(*origin_mm)?;
                angle(*angle_deg)?;
                name
            }
            Offset {
                name,
                body,
                faces,
                signed_mm,
                ..
            } => {
                index(*body)?;
                indices(faces)?;
                positive(signed_mm.abs())?;
                name
            }
            CylinderRadius {
                name,
                body,
                face,
                radius_mm,
            } => {
                index(*body)?;
                index(*face)?;
                positive(*radius_mm)?;
                name
            }
            FilletRadius {
                feature,
                group,
                radius_mm,
            } => {
                index(*group)?;
                positive(*radius_mm)?;
                return s.needs("feature", feature);
            }
            MatchPlane {
                name,
                body,
                face,
                target,
            } => {
                index(*body)?;
                index(*face)?;
                s.boundary(target)?;
                name
            }
            ScaleCopy {
                name,
                body,
                factors,
                center_mm,
            } => {
                index(*body)?;
                coord(*center_mm)?;
                ensure!(
                    factors.iter().all(|&v| (1e-5..=1e4).contains(&v))
                        && factors.iter().any(|v| (*v - 1.).abs() > 1e-8),
                    "Invalid scale factors"
                );
                name
            }
        };
        s.add("feature", name)
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        use DirectAction::*;
        let f = x.features()?;
        let tg = x.a.obj("TransientGeometry")?;
        let move_faces = |body: i32, ids: &[i32], matrix: &Obj, blend: bool| -> Result<Obj> {
            let moves = f.obj("MoveFaceFeatures")?;
            let def = moves.make("CreateDefinition", vec![x.faces(body, ids)?.as_arg()])?;
            def.call("SetFreeMoveType", vec![matrix.as_arg()])?;
            def.set("AutomaticBlending", blend)?;
            moves.make("Add", vec![def.as_arg()])
        };
        let translation = |delta: P3| -> Result<Obj> {
            let matrix = tg.make("CreateMatrix", vec![])?;
            let v = tg.make("CreateVector", delta.map(|d| (d / 10.).into()).to_vec())?;
            matrix.call("SetTranslation", vec![v.as_arg(), false.into()])?;
            Ok(matrix)
        };
        let offset = |body: i32, ids: &[i32], delta: f64, chain: bool| -> Result<Obj> {
            let (dir, op) = if delta > 0. {
                (Direction::Positive, Operation::Join)
            } else {
                (Direction::Negative, Operation::Cut)
            };
            let o = f.obj("ThickenFeatures")?.make(
                "Add",
                vec![
                    x.faces(body, ids)?.as_arg(),
                    (delta.abs() / 10.).into(),
                    dir.code(),
                    op.code(),
                    chain.into(),
                ],
            )?;
            if x.c.obj("SurfaceBodies")?.int("Count")? > 1 {
                o.call("SetAffectedBodies", vec![x.bodies(&[body])?.as_arg()])?;
            }
            Ok(o)
        };
        let (feature, name) = match &self.edit {
            Translate {
                name,
                body,
                faces,
                delta_mm,
                blend,
            } => (
                move_faces(
                    *body,
                    faces,
                    &translation(*delta_mm)?,
                    blend.unwrap_or(false),
                )?,
                name,
            ),
            Rotate {
                name,
                body,
                faces,
                axis,
                origin_mm,
                angle_deg,
                blend,
            } => {
                let m = tg.make("CreateMatrix", vec![])?;
                let v = tg.make("CreateVector", unit(*axis)?.map(V::from).to_vec())?;
                m.call(
                    "SetToRotation",
                    vec![
                        angle_deg.to_radians().into(),
                        v.as_arg(),
                        x.p3(*origin_mm)?.as_arg(),
                    ],
                )?;
                (move_faces(*body, faces, &m, blend.unwrap_or(false))?, name)
            }
            MatchPlane {
                name,
                body,
                face,
                target,
            } => {
                let base = x.body(*body)?.obj("Faces")?.item(*face)?;
                ensure!(base.int("SurfaceType")? == 5890, "Select a planar face");
                let n = normal(&base)?;
                let (other, _) = x.boundary(target)?;
                let d = match target {
                    Boundary::Plane { .. } => {
                        let plane = other.obj("Plane")?;
                        ensure!(
                            dot(n, inspect::vector(&plane.obj("Normal")?)?).abs() > 1. - 1e-9,
                            "Parallel target required"
                        );
                        dot(
                            n,
                            sub(
                                xyz(&plane.obj("RootPoint")?)?,
                                xyz(&base.obj("PointOnFace")?)?,
                            ),
                        )
                    }
                    Boundary::Face { .. } => surfaces::plane_distance(&base, &other)?,
                };
                ensure!(d.abs() > 1e-6, "Already coincident");
                (
                    move_faces(*body, &[*face], &translation(n.map(|v| d * v))?, false)?,
                    name,
                )
            }
            Offset {
                name,
                body,
                faces,
                signed_mm,
                chain,
            } => (
                offset(*body, faces, *signed_mm, chain.unwrap_or(false))?,
                name,
            ),
            CylinderRadius {
                name,
                body,
                face,
                radius_mm,
            } => {
                let cylinder = x.body(*body)?.obj("Faces")?.item(*face)?;
                ensure!(
                    cylinder.int("SurfaceType")? == 5891,
                    "Select a cylindrical surface"
                );
                let old = cylinder.obj("Geometry")?.number("Radius")? * 10.;
                let delta = radius_offset(old, *radius_mm, select::radial_inward(&cylinder)?)?;
                (offset(*body, &[*face], delta, false)?, name)
            }
            FilletRadius {
                feature,
                group,
                radius_mm,
            } => {
                let fillet = f.obj("FilletFeatures")?.item(feature.as_str())?;
                let par = fillet
                    .obj("FilletDefinition")?
                    .indexed("EdgeSetItem", *group)?
                    .obj("Radius")
                    .context("Choose a constant-radius edge group")?;
                par.set("Expression", format!("{radius_mm} mm").as_str())?;
                return Ok(
                    json!({"feature":feature,"group":group,"parameter":par.text("Name")?,"expression":par.text("Expression")?}),
                );
            }
            ScaleCopy {
                name,
                body,
                factors,
                center_mm,
            } => {
                let source = x.body(*body)?;
                ensure!(source.flag("IsSolid")?, "Scale copy requires a solid");
                let brep = x.a.obj("TransientBRep")?;
                let copy = brep.make("Copy", vec![source.as_arg()])?;
                let matrix = tg.make("CreateMatrix", vec![])?;
                for i in 0..3 {
                    let k = i as i32 + 1;
                    matrix.matrix_cell(k, k, factors[i])?;
                    matrix.matrix_cell(k, 4, center_mm[i] * (1. - factors[i]) / 10.)?;
                }
                brep.call("Transform", vec![copy.as_arg(), matrix.as_arg()])
                    .context("Kernel rejected affine scale")?;
                for key in ["MinPoint", "MaxPoint"] {
                    let start = xyz(&source.obj("PreciseRangeBox")?.obj(key)?)?;
                    let end = xyz(&copy.obj("PreciseRangeBox")?.obj(key)?)?;
                    for i in 0..3 {
                        let expected = center_mm[i] + factors[i] * (start[i] - center_mm[i]);
                        ensure!(
                            (end[i] - expected).abs() < 0.001 + expected.abs() * 1e-7,
                            "Scaled bounds do not match requested factors"
                        );
                    }
                }
                (
                    f.obj("NonParametricBaseFeatures")?
                        .make("Add", vec![copy.as_arg()])?,
                    name,
                )
            }
        };
        finish_feature(feature, name)
    }
}
request!(StepImport{path:String,linked:Option<bool>,include_surfaces:Option<bool>});
impl StepImport {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        local(&self.path, &["step", "stp"])?;
        s.budget += 1;
        Ok(())
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        let path = local(&self.path, &["step", "stp"])?;
        let coll = x.c.obj("ReferenceComponents")?.obj("ImportedComponents")?;
        let base = coll.make("CreateDefinition", vec![path.as_str().into()])?;
        let def = base
            .interface(crate::com::Dispatch::ImportedGeneric)
            .context("STEP translator did not provide an ImportedGenericComponentDefinition")?;
        def.set("ReferenceModel", self.linked.unwrap_or(true))?;
        def.set("ImportedAssemblyOrganizationType", 108546)?;
        def.set(
            "ImportedModelGeometryTypes",
            if self.include_surfaces.unwrap_or(true) {
                3
            } else {
                1
            },
        )?;
        // With ReferenceModel=false the 2023 translator can return Nothing and
        // append one healthy non-parametric base feature per imported solid.
        if self.linked == Some(false) {
            let bases = x.features()?.obj("NonParametricBaseFeatures")?;
            let before = bases.int("Count")?;
            let old_imports = coll.int("Count")?;
            let old_refs = x.d.obj("ReferencedDocuments")?.int("Count")?;
            ensure!(
                active(x.a)?.same(x.d)?,
                "STEP importer requires the target IPT to be active"
            );
            coll.call("Add", vec![base.as_arg()])?;
            isolation::files::update(x.d)?;
            let after = bases.int("Count")?;
            ensure!(
                x.d.obj("ReferencedDocuments")?.int("Count")? == old_refs,
                "Unexpected STEP link"
            );
            if coll.int("Count")? == old_imports {
                ensure!(after > before, "No STEP base features were created");
                let mut names = Vec::new();
                for i in before + 1..=after {
                    let f = bases.item(i)?;
                    ensure!(
                        f.int("HealthStatus")? == 11778,
                        "Unhealthy imported STEP body"
                    );
                    names.push(f.text("Name")?);
                }
                return Ok(
                    json!({"name":names[0],"health":11778,"linked":false,"base_features":names}),
                );
            }
            ensure!(
                coll.int("Count")? == old_imports + 1,
                "Unexpected import count"
            );
            let imported = coll.item(old_imports + 1)?;
            ensure!(
                !imported.flag("LinkedToFile")? && imported.int("HealthStatus")? == 11778,
                "Expected a healthy, unlinked STEP import"
            );
            return Ok(json!({"name":imported.text("Name")?,"health":11778,"linked":false}));
        }
        ensure!(
            active(x.a)?.same(x.d)?,
            "STEP importer requires the target IPT to be active"
        );
        let imported = coll.make("Add", vec![base.as_arg()])?;
        let health = imported.int("HealthStatus")?;
        ensure!(
            !matches!(health, 11780..=11783 | 11786 | 11789),
            "STEP import health {health}"
        );
        Ok(
            json!({"name":imported.text("Name")?,"health":health,"linked":imported.flag("LinkedToFile")?}),
        )
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cylinder_offsets() {
        assert_eq!(radius_offset(8., 10., true).unwrap(), -2.);
        assert_eq!(radius_offset(8., 10., false).unwrap(), 2.);
        assert!(radius_offset(10., 10., false).is_err());
    }
}

request!(Recognition{source:Source,body:i32,offset:Option<u32>});
pub fn recognize(p: Recognition) -> Result<Value> {
    p.source.read(|_,_,c|{
        let b=c.obj("SurfaceBodies")?.item(p.body)?;
        let mut report=inspect::page(&b.obj("Faces")?,p.offset,|f|{
            let ty=f.int("SurfaceType")?;
            let reversed=f.flag("IsParamReversed")?;
            let geom=f.obj("Geometry")?;
            let mut r=json!({"geometry":inspect::surface(ty),"area_mm2":f.obj("Evaluator")?.number("Area")?*100.,"loops":f.obj("EdgeLoops")?.int("Count")?,"reversed":reversed,"name":f.obj("CreatedByFeature").and_then(|v|v.text("Name")).ok()});
            let candidate=match ty{
                5890=>{
                    r["normal"]=json!(normal(f)?);
                    if r["loops"].as_i64().unwrap_or(0)>1{"perforated_plane"}else{"planar_region"}
                }
                5891=>{
                    let edges=f.obj("Edges")?;let mut rings=0;
                    for i in 1..=edges.int("Count")?{if edges.item(i)?.int("GeometryType")?==5124{rings+=1;}}
                    r["circular_edges"]=json!(rings);r["radius_mm"]=json!(geom.number("Radius")?*10.);
                    r["axis"]=json!(inspect::vector(&geom.obj("AxisVector")?)?);
                    r["axis_point_mm"]=json!(xyz(&geom.obj("BasePoint")?)?);
                    let inward=select::radial_inward(f)?;
                    r["inward"]=json!(inward);
                    match (rings>=2,inward){(true,true)=>"bore",(true,false)=>"shaft_or_boss",(false,true)=>"concave_cylinder_or_blend",(false,false)=>"convex_cylinder_or_round"}
                }
                5893=>{r["half_angle_deg"]=json!(geom.number("HalfAngle")?.to_degrees());let inward=select::radial_inward(f)?;r["inward"]=json!(inward);if inward{"tapered_bore_or_countersink"}else{"taper_or_chamfer"}}
                5895=>{r["minor_radius_mm"]=json!(geom.number("MinorRadius")?*10.);r["major_radius_mm"]=json!(geom.number("MajorRadius")?*10.);"toroidal_blend_or_groove"}
                5896=>{r["radius_mm"]=json!(geom.number("Radius")?*10.);"spherical_region"}
                _=>"unclassified"
            };
            r["candidate"]=json!(candidate);Ok(r)
        })?;
        report["scope"]=json!("Geometric candidates, not a recovered feature history");
        Ok(report)
    })
}
request!(Metrics{source:Source,body:i32,small_area_mm2:Option<f64>,edge_tolerance_mm:Option<f64>});
fn oriented(b: &Obj) -> Result<Value> {
    let ob = b.obj("OrientedMinimumRangeBox")?;
    let mut axes = vec![];
    let mut lengths = vec![];
    for key in ["DirectionOne", "DirectionTwo", "DirectionThree"] {
        let v = xyz(&ob.obj(key)?)?;
        lengths.push(norm(v));
        axes.push(v);
    }
    Ok(
        json!({"corner_mm":xyz(&ob.obj("CornerPoint")?)?,"vectors_mm":axes,"lengths_mm":lengths,"volume_mm3":lengths.iter().product::<f64>()}),
    )
}
fn agrees_with_geometry(live: f64, reported: f64) -> bool {
    live.is_finite()
        && reported.is_finite()
        && (live - reported).abs() <= 1e-6 * live.abs().max(1e-6)
}

fn physical(b: &Obj, solid: bool, area_mm2: f64) -> Result<Value> {
    // After editing CoreCavity, SurfaceBodyMassProperties can still describe
    // the previous split. Read current geometry independently of that object.
    let m = b.obj("MassProperties")?;
    let volume = if solid {
        b.precise_volume_cm3().or_else(|_| b.volume_cm3())
    } else {
        m.number("Volume")
    };
    let consistent = !solid
        || (volume
            .as_ref()
            .is_ok_and(|&v| m.number("Volume").is_ok_and(|r| agrees_with_geometry(v, r)))
            && m.number("Area")
                .is_ok_and(|a| agrees_with_geometry(area_mm2, a * 100.)));
    let inertia = consistent
        .then(|| m.out_numbers::<3>("PrincipalMomentsOfInertia").ok())
        .flatten()
        .map(|v| v.map(|x| x * 100.));
    let mass = if consistent {
        m.number("Mass")
    } else {
        Err(anyhow::anyhow!(
            "Cannot verify mass properties against current solid geometry"
        ))
    };
    let center = consistent
        .then(|| m.obj("CenterOfMass").and_then(|o| xyz(&o)).ok())
        .flatten();
    Ok(
        json!({"mass_kg":mass.as_ref().ok(),"mass_error":mass.err().map(|e|format!("{e:#}")),
        "area_mm2":area_mm2, "volume_mm3":volume.as_ref().ok().map(|v|v*1000.),
        "volume_error":volume.err().map(|e|format!("{e:#}")),"center_mm":center,
        "principal_inertia_kg_mm2":inertia,"mass_properties_consistent":solid.then_some(consistent)}),
    )
}

#[test]
fn mold_edit_rejects_stale_mass_properties() {
    assert!(agrees_with_geometry(78., 78.0000001));
    assert!(!agrees_with_geometry(69.2, 78.));
    assert!(!agrees_with_geometry(86.8, 78.));
    assert!(!agrees_with_geometry(0.00001, 0.000011));
    assert!(!agrees_with_geometry(f64::INFINITY, 78.));
}
pub fn metrics(p: Metrics) -> Result<Value> {
    let area_limit = p.small_area_mm2.unwrap_or(0.01);
    let edge_limit = p.edge_tolerance_mm.unwrap_or(0.001);
    ensure!(
        area_limit >= 0. && edge_limit >= 0.,
        "Use nonnegative thresholds"
    );
    p.source.read(|_,_,c|{
        let b=c.obj("SurfaceBodies")?.item(p.body)?;
        let shells=b.obj("FaceShells")?;let faces=b.obj("Faces")?;let edges=b.obj("Edges")?;
        let ns=shells.int("Count")?;let nf=faces.int("Count")?;let ne=edges.int("Count")?;
        ensure!(nf+ne<=25000,"Use smaller bodies for a complete scan");
        let mut open=0;let mut voids=0;let mut tiny=vec![];let mut large=vec![];let mut area=0.;
        let mut kinds=std::collections::BTreeMap::new();
        let mut min_area=f64::INFINITY;
        for i in 1..=ns{
            let shell=shells.item(i)?;
            if !shell.flag("IsClosed")?{open+=1;}
            if shell.flag("IsVoid")?{voids+=1;}
        }
        for i in 1..=nf{
            let face=faces.item(i)?;
            let a=face.obj("Evaluator")?.number("Area")?*100.;
            area+=a;min_area=min_area.min(a);
            if a<area_limit{tiny.push(i);}
            *kinds.entry(inspect::surface(face.int("SurfaceType")?)).or_insert(0)+=1;
        }
        let mut tolerant=0;
        for i in 1..=ne{
            let e=edges.item(i)?;
            if e.flag("IsTolerant")?{
                tolerant+=1;
                if e.number("Tolerance")?*10.>edge_limit{large.push(i);}
            }
        }
        let solid=b.flag("IsSolid")?;
        let phys=physical(&b,solid,area);let oriented=oriented(&b);
        Ok(json!({"solid":solid,"faces":nf,"face_types":kinds,"edges":ne,"vertices":b.obj("Vertices")?.int("Count")?,
            "area_mm2":area,"smallest_area_mm2":min_area,"tiny_count":tiny.len(),"tiny_face_indices":&tiny[..tiny.len().min(100)],
            "shells":ns,"open_shells":open,"voids":voids,"closed_solid":solid&&ns>0&&open==0,
            "tolerant_edges":tolerant,"above_tolerance_count":large.len(),"above_tolerance_edges":&large[..large.len().min(100)],
            "bounds_mm":inspect::bounds(&b.obj("PreciseRangeBox").or_else(|_|b.obj("RangeBox"))?)?,
            "oriented_box":oriented.as_ref().ok(),"oriented_box_error":oriented.as_ref().err().map(ToString::to_string),
            "physical":phys.as_ref().ok(),"physical_error":phys.as_ref().err().map(ToString::to_string)}))
    })
}
