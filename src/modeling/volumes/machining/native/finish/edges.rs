use super::*;
request!(AssemblyCutEdges{source:AssemblySource,occurrence:OccPath,body:i32,offset:Option<u32>});
fn keys(all: &Obj) -> Result<HashMap<i32, i32>> {
    let n = all.int("Count")?;
    ensure!(n <= 20000, "Limit to 20000 items per collection");
    let map = select::by_key(all)?;
    ensure!(map.len() == n as usize, "Ambiguous body-local topology");
    Ok(map)
}
struct Topology {
    faces: HashMap<i32, i32>,
    vertices: HashMap<i32, i32>,
}
impl Topology {
    fn read(body: &Obj) -> Result<Self> {
        Ok(Self {
            faces: keys(&body.obj("Faces")?)?,
            vertices: keys(&body.obj("Vertices")?)?,
        })
    }
    fn describe(&self, e: &Obj) -> Result<Value> {
        let curve = e.int("GeometryType")?;
        let adjacent = e.obj("Faces")?;
        let faces = select::translate(&adjacent, &self.faces)?;
        let mut row = json!({"curve_type":curve,"faces":faces,"eligible":false});
        if curve == 5121 || faces.len() != 2 || faces[0] == faces[1] {
            return Ok(row);
        }
        let eval = e.obj("Evaluator")?;
        let [a, b] = eval.out_numbers::<2>("GetParamExtents")?;
        let length = eval.length_mm(a, b)?;
        ensure!(length.is_finite() && length > 1e-7, "Degenerate edge");
        let mut vertices = vec![];
        for end in ["StartVertex", "StopVertex"] {
            if let Some(v) = e.optional(end)? {
                let i = self
                    .vertices
                    .get(&v.int("TransientKey")?)
                    .context("Missing body vertex")?;
                vertices.push(json!({"index":i,"point_mm":xyz(&v.obj("Point")?)?}));
            }
        }
        row["vertices"] = json!(vertices);
        row["point_mm"] = json!(e.obj("PointOnEdge").and_then(|p| xyz(&p)).ok());
        row["length_mm"] = json!(length);
        if matches!(curve, 5124 | 5125) {
            let g = e.obj("Geometry")?;
            row["center_mm"] = json!(xyz(&g.obj("Center")?)?);
            row["radius_mm"] = json!(10. * g.number("Radius")?);
        }
        let f = adjacent.item(1)?;
        let g = adjacent.item(2)?;
        if f.int("SurfaceType")? == 5890 && g.int("SurfaceType")? == 5890 {
            let normals = [select::normal(&f)?, select::normal(&g)?];
            let angle = dot(normals[0], normals[1]).clamp(-1., 1.).acos();
            row["normals"] = json!(normals);
            row["section_deg"] = json!(180. - angle.to_degrees());
            if angle.sin().abs() < 1e-8 {
                return Ok(row);
            }
        }
        row["eligible"] = json!(true);
        Ok(row)
    }
}
pub fn assembly_cut_edges(p: AssemblyCutEdges) -> Result<Value> {
    let t = Solid {
        occurrence: p.occurrence,
        body: p.body,
    };
    p.source.read(|c|{
 let version=c.text("ModelGeometryVersion")?;
 let b=t.read(c)?;
 let topo=Topology::read(&b)?;
 let rows=inspect::page(&b.obj("Edges")?,p.offset,|e|topo.describe(e))?;
 ensure!(version==c.text("ModelGeometryVersion")?,"Assembly changed");
 Ok(json!({"target":t,"geometry_version":version,"edges":rows,"scope":"Body-local one-based indices, assembly world mm. Eligibility means measurable two-face edge only."}))
 })
}
#[derive(Deserialize, Serialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(super) struct Bevel {
    edges: Vec<i32>,
    distance_mm: f64,
    second_mm: Option<f64>,
    angle_deg: Option<f64>,
    reference_face: Option<i32>,
    corner_setback: Option<bool>,
    chain: Option<bool>,
    preserve: Option<bool>,
}
impl Bevel {
    fn validate(&self) -> Result<()> {
        check::indices(&self.edges)?;
        ensure!(self.edges.len() <= 128, "Select at most 128 edges");
        for d in [Some(self.distance_mm), self.second_mm]
            .into_iter()
            .flatten()
        {
            ensure!(d > 0. && d <= 1e6, "Invalid chamfer distance");
        }
        if let Some(a) = self.angle_deg {
            ensure!(a > 0. && a < 90., "Angle must be in (0,90) degrees");
        }
        if let Some(face) = self.reference_face {
            check::index(face)?;
            ensure!(
                self.second_mm.is_some() != self.angle_deg.is_some()
                    && self.corner_setback.is_none(),
                "Specify either second_mm or angle_deg. Corner setback only applies to equal distances"
            );
        } else {
            ensure!(
                self.second_mm.is_none() && self.angle_deg.is_none(),
                "Specify an adjacent reference_face for asymmetric chamfers"
            );
        }
        Ok(())
    }
    fn section(&self, deg: f64) -> Result<(f64, f64)> {
        let beta = deg.to_radians();
        ensure!(beta.sin() > 1e-8, "Degenerate plane pair");
        let other = if let Some(angle) = self.angle_deg {
            let alpha = angle.to_radians();
            let gamma = std::f64::consts::PI - beta - alpha;
            ensure!(
                gamma > 1e-8,
                "Chamfer angle cannot intersect the opposite support"
            );
            self.distance_mm * alpha.sin() / gamma.sin()
        } else {
            self.second_mm.unwrap_or(self.distance_mm)
        };
        Ok((other, 0.5 * self.distance_mm * other * beta.sin()))
    }
    pub(super) fn screen(&self, body: &Obj) -> Result<Value> {
        self.validate()?;
        let topo = Topology::read(body)?;
        let edges = body.obj("Edges")?;
        let mut ids = self.edges.iter().copied().collect::<BTreeSet<_>>();
        let chain = self.chain.unwrap_or(false);
        if chain || (self.reference_face.is_some() && ids.len() > 1) {
            let map = keys(&edges)?;
            for &id in &self.edges {
                let connected = edges.item(id)?.obj("TangentiallyConnectedEdges")?;
                let tangent = select::translate(&connected, &map)?;
                if self.reference_face.is_some() && id == self.edges[0] {
                    ensure!(
                        self.edges.iter().all(|i| *i == id || tangent.contains(i)),
                        "Asymmetric chamfer requires one tangent chain"
                    );
                }
                if chain {
                    ids.extend(tangent);
                    ensure!(ids.len() <= 256, "Chain exceeds 256 edges");
                }
            }
        }
        let mut rows = vec![];
        for index in ids {
            let mut row = topo.describe(&edges.item(index)?)?;
            ensure!(
                row["eligible"] == true,
                "Edge {index} needs two distinct support faces"
            );
            if index == self.edges[0]
                && let Some(reference) = self.reference_face
            {
                ensure!(
                    row["faces"]
                        .as_array()
                        .is_some_and(|v| v.contains(&json!(reference))),
                    "Reference must touch first edge"
                );
            }
            row["index"] = json!(index);
            if row["curve_type"] == 5123
                && let Some(deg) = row["section_deg"].as_f64()
            {
                let (second, area) = self.section(deg)?;
                row["second_mm"] = json!(second);
                row["section_mm2"] = json!(area);
                row["nominal_prism_mm3"] =
                    json!(area * row["length_mm"].as_f64().context("Missing edge length")?);
            }
            rows.push(row);
        }
        Ok(
            json!({"edges":rows,"scope":"Straight planar supports only for unsigned section and prism estimates. Excludes trimming, corner intersections, wall limits and curved supports."}),
        )
    }
    pub(super) fn create(&self, x: &Ctx<'_>, body: i32, all: &Obj) -> Result<Obj> {
        let mut args = vec![x.edges(body, &self.edges)?.as_arg()];
        let d = (self.distance_mm / 10.).into();
        let chain = self.chain.unwrap_or(false).into();
        let method = if let Some(face) = self.reference_face {
            args.push(x.body(body)?.obj("Faces")?.item(face)?.as_arg());
            if let Some(second) = self.second_mm {
                args.extend([d, (second / 10.).into(), chain]);
                "AddUsingTwoDistances"
            } else {
                args.extend([
                    d,
                    self.angle_deg.context("Missing angle")?.to_radians().into(),
                    chain,
                ]);
                "AddUsingDistanceAndAngle"
            }
        } else {
            args.extend([d, chain, self.corner_setback.unwrap_or(false).into()]);
            "AddUsingDistance"
        };
        args.push(self.preserve.unwrap_or(false).into());
        all.make(method, args)
    }
    pub(super) fn verify(&self, f: &Obj) -> Result<()> {
        ensure!(
            f.flag("AutomaticEdgeChain")? == self.chain.unwrap_or(false)
                && f.flag("PreserveAllFeatures")? == self.preserve.unwrap_or(false),
            "Chamfer options changed"
        );
        let d = f.obj("Definition")?;
        let code = f.int("DefinitionType")?;
        if let Some(second) = self.second_mm {
            ensure!(code == 26883, "Expected two distances");
            parameter(&d, "DistanceOne", self.distance_mm / 10.)?;
            parameter(&d, "DistanceTwo", second / 10.)
        } else {
            parameter(&d, "Distance", self.distance_mm / 10.)?;
            if let Some(a) = self.angle_deg {
                ensure!(code == 26882, "Expected distance and angle");
                parameter(&d, "Angle", a.to_radians())?;
            } else {
                ensure!(
                    code == 26881
                        && d.flag("CornerSetback")? == self.corner_setback.unwrap_or(false),
                    "Equal chamfer definition changed"
                );
            }
            Ok(())
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn section_and_modes() -> Result<()> {
        let mut b: Bevel = serde_json::from_value(json!({"edges":[1],"distance_mm":2.}))?;
        b.validate()?;
        assert_eq!(b.section(90.)?, (2., 2.));
        b.second_mm = Some(3.);
        assert!(b.validate().is_err());
        b.reference_face = Some(2);
        b.validate()?;
        assert_eq!(b.section(90.)?, (3., 3.));
        b.angle_deg = Some(30.);
        assert!(b.validate().is_err());
        b.second_mm = None;
        b.validate()?;
        assert!((b.section(90.)?.0 - 2. / 3f64.sqrt()).abs() < 1e-8);
        assert!(b.section(150.).is_err());
        b.edges.push(1);
        assert!(b.validate().is_err());
        Ok(())
    }
}
