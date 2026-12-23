use super::check::{Symbols, indices};
use super::*;
use std::{fs::File, io::Read};
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "format", rename_all = "snake_case", deny_unknown_fields)]
pub enum SketchFile {
    /// ASCII model space. Explicit mm per DXF unit. Reject unsupported geometry.
    Dxf {
        path: String,
        mm_per_unit: f64,
        layer: Option<String>,
    },
    /// Associative DWG reference. Select model-space indices or all.
    Dwg {
        path: String,
        origin_point: Option<String>,
        entities: Option<Vec<i32>>,
    },
}
request!(ImportSketch {
    name: String,
    plane: String,
    file: SketchFile
});
type Pair<'a> = (i32, &'a str);
fn field<'a>(pairs: &[Pair<'a>], code: i32) -> Option<&'a str> {
    pairs.iter().find(|p| p.0 == code).map(|p| p.1)
}
fn num(pairs: &[Pair], code: i32) -> Result<f64> {
    let v = field(pairs, code)
        .with_context(|| format!("Missing group {code}"))?
        .parse::<f64>()?;
    ensure!(v.is_finite(), "Nonfinite DXF value");
    Ok(v)
}
// A DXF bulge is tan(sweep/4) at the starting vertex. The offset of
// the circular midpoint from the chord is bulge times half its length,
// to the right of the chord for a positive (counterclockwise) sweep.
fn polyline(v: &[Pair], scale: f64) -> Result<Vec<Entity>> {
    let mut points = vec![];
    let mut bulges: Vec<Option<f64>> = vec![];
    let mut x = None;
    for &(code, val) in v {
        match code {
            10 => {
                ensure!(x.is_none(), "Missing DXF Y");
                x = Some(val.parse::<f64>()? * scale);
                bulges.push(None);
            }
            20 => points.push([
                x.take().context("Missing DXF X")?,
                val.parse::<f64>()? * scale,
            ]),
            42 => {
                let b = val.parse::<f64>()?;
                let slot = bulges.last_mut().context("DXF bulge before vertex")?;
                ensure!(
                    b.is_finite() && slot.replace(b).is_none(),
                    "Invalid or repeated vertex bulge"
                );
            }
            40 | 41 | 43 => ensure!(val.parse::<f64>()? == 0., "Polyline width not supported"),
            _ => {}
        }
    }
    ensure!(
        x.is_none() && num(v, 90)? == points.len() as f64 && points.len() >= 2,
        "Vertex count mismatch"
    );
    let closed = field(v, 70).unwrap_or("0").parse::<i32>()? & 1 == 1;
    if closed && points.len() > 2 && points.first() == points.last() {
        ensure!(
            bulges.last().copied().flatten().unwrap_or_default() == 0.,
            "Bulge on duplicate closure"
        );
        points.pop();
        bulges.pop();
    }
    if bulges.iter().all(|b| b.unwrap_or_default() == 0.) {
        return Ok(vec![if closed {
            Entity::Polygon { points }
        } else {
            Entity::Polyline { points }
        }]);
    }
    let n = points.len();
    let count = if closed { n } else { n - 1 };
    ensure!(count <= 256, "Use at most 256 segments per bulged polyline");
    ensure!(
        closed || bulges[n - 1].unwrap_or_default() == 0.,
        "Bulge after last segment"
    );
    let mut entities = vec![];
    for i in 0..count {
        let (start, end) = (points[i], points[(i + 1) % n]);
        let b = bulges[i].unwrap_or_default();
        let [dx, dy] = [end[0] - start[0], end[1] - start[1]];
        ensure!(dx.hypot(dy) > 1e-7, "Zero length DXF chord");
        if b == 0. {
            entities.push(Entity::Line {
                start,
                end,
                construction: None,
            });
        } else {
            let mid = [
                (start[0] + end[0] + dy * b) / 2.,
                (start[1] + end[1] - dx * b) / 2.,
            ];
            ensure!(
                dx.hypot(dy) * b.abs() > 2e-7,
                "DXF arc sagitta below tolerance"
            );
            entities.push(Entity::Arc { start, mid, end });
        }
    }
    Ok(entities)
}
fn decode(text: &str, scale: f64, layer: Option<&str>) -> Result<Vec<Entity>> {
    ensure!((1e-6..=1e6).contains(&scale), "Invalid mm_per_unit");
    let mut lines = text.trim_start_matches('\u{feff}').lines();
    let mut pairs = vec![];
    while let Some(code) = lines.next() {
        ensure!(pairs.len() < 250000, "DXF exceeds group budget");
        pairs.push((
            code.trim().parse::<i32>()?,
            lines.next().context("Incomplete DXF pair")?.trim(),
        ));
    }
    let mut entities = vec![];
    let mut inside = false;
    let mut finished = false;
    let mut i = 0;
    while i < pairs.len() {
        if pairs[i].0 != 0 {
            i += 1;
            continue;
        }
        let kind = pairs[i].1;
        let start = i + 1;
        i += 1;
        while i < pairs.len() && pairs[i].0 != 0 {
            i += 1;
        }
        let v = &pairs[start..i];
        if kind == "SECTION" {
            inside = field(v, 2) == Some("ENTITIES");
            continue;
        }
        if !inside {
            continue;
        }
        if kind == "ENDSEC" {
            finished = true;
            break;
        }
        if field(v, 67) == Some("1") || layer.is_some_and(|l| field(v, 8) != Some(l)) {
            continue;
        }
        for (id, expected) in [
            (30, 0.),
            (31, 0.),
            (38, 0.),
            (39, 0.),
            (210, 0.),
            (220, 0.),
            (230, 1.),
        ] {
            if field(v, id).is_some() {
                ensure!(
                    (num(v, id)? - expected).abs() < 1e-9,
                    "Only XY geometry supported"
                );
            }
        }
        let p = |base| -> Result<P2> { Ok([num(v, base)? * scale, num(v, base + 10)? * scale]) };
        let entity = match kind {
            "POINT" => Entity::Point { at: p(10)? },
            "LINE" => Entity::Line {
                start: p(10)?,
                end: p(11)?,
                construction: None,
            },
            "CIRCLE" => Entity::Circle {
                center: p(10)?,
                diameter_mm: 2. * scale * num(v, 40)?,
            },
            "ARC" => {
                let [x, y] = p(10)?;
                let r = num(v, 40)? * scale;
                positive(r)?;
                let a = num(v, 50)?;
                let sweep = (num(v, 51)? - a).rem_euclid(360.);
                let pt = |f: f64| {
                    let (s, c) = (a + f * sweep).to_radians().sin_cos();
                    [x + r * c, y + r * s]
                };
                Entity::Arc {
                    start: pt(0.),
                    mid: pt(0.5),
                    end: pt(1.),
                }
            }
            "LWPOLYLINE" => {
                let polyline = polyline(v, scale)?;
                for segment in polyline {
                    segment.check()?;
                    entities.push(segment);
                }
                ensure!(entities.len() <= 256, "Use up to 256 entities per layer");
                continue;
            }
            _ => bail!("Unsupported DXF entity {kind}. Filter by layer or explode it first."),
        };
        entity.check()?;
        entities.push(entity);
        ensure!(entities.len() <= 256, "Use up to 256 entities per layer");
    }
    ensure!(
        finished && !entities.is_empty(),
        "Missing or empty DXF ENTITIES section"
    );
    Ok(entities)
}
fn read_dxf(path: &str, scale: f64, layer: Option<&str>) -> Result<Vec<Entity>> {
    let file = File::open(local(path, &["dxf"])?)?;
    let mut data = Vec::new();
    file.take(8_388_609).read_to_end(&mut data)?;
    ensure!(
        data.len() <= 8_388_608 && !data.contains(&0),
        "Expected text DXF up to 8 MiB"
    );
    let v = decode(std::str::from_utf8(&data)?, scale, layer)?;
    ensure!(
        v.iter().map(Entity::check).sum::<Result<usize>>()? <= 4096,
        "Too many DXF segments"
    );
    Ok(v)
}
impl ImportSketch {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        s.needs("plane", &self.plane)?;
        match &self.file {
            SketchFile::Dxf {
                path,
                mm_per_unit,
                layer,
            } => {
                let v = read_dxf(path, *mm_per_unit, layer.as_deref())?;
                s.budget += v.iter().map(Entity::check).sum::<Result<usize>>()?;
            }
            SketchFile::Dwg {
                path,
                origin_point,
                entities,
            } => {
                local(path, &["dwg"])?;
                if let Some(n) = origin_point {
                    s.needs("point", n)?;
                }
                if let Some(ids) = entities {
                    indices(ids)?;
                }
                s.budget += entities.as_ref().map_or(512, Vec::len);
            }
        }
        s.add("sketch", &self.name)
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        match &self.file {
            SketchFile::Dxf {
                path,
                mm_per_unit,
                layer,
            } => x.draw(&Sketch {
                name: self.name.clone(),
                plane: Some(self.plane.clone()),
                face: None,
                entities: read_dxf(path, *mm_per_unit, layer.as_deref())?,
            }),
            SketchFile::Dwg {
                path,
                origin_point,
                entities,
            } => {
                let file = local(path, &["dwg"])?;
                let imports = x.c.obj("ReferenceComponents")?.obj("ImportedComponents")?;
                let def = imports.make("CreateDefinition", vec![file.as_str().into()])?;
                let points = x.c.obj("WorkPoints")?;
                let origin = if let Some(n) = origin_point {
                    points.item(n.as_str())?
                } else {
                    points.item(1)?
                };
                def.call(
                    "SetLocation",
                    vec![x.plane(&self.plane)?.as_arg(), origin.as_arg()],
                )?;
                let dwg = imports.make("Add", vec![def.as_arg()])?;
                let model = dwg.obj("ModelSpaceDefinition")?.obj("Entities")?;
                let n = model.int("Count")?;
                let ids = if let Some(ids) = entities {
                    ids.clone()
                } else {
                    ensure!(
                        (1..=512).contains(&n),
                        "Specify DWG entity indices for {n} objects"
                    );
                    (1..=n).collect()
                };
                let s = x.start_sketch(&Some(self.plane.clone()), &None)?;
                s.set("Name", self.name.as_str())?;
                for &i in &ids {
                    s.call("AddByProjectingEntity", vec![model.item(i)?.as_arg()])
                        .with_context(|| format!("DWG entity {i}"))?;
                }
                s.call("Solve", vec![])?;
                Ok(
                    json!({"sketch":self.name,"imported":dwg.text("Name")?,"total":n,"projected":ids.len()}),
                )
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn dxf_bulges_cover_closing_major_and_negative_arcs() -> Result<()> {
        let d = "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n90\n3\n70\n1\n10\n0\n20\n0\n42\n-1\n10\n2\n20\n0\n10\n0\n20\n2\n42\n2\n0\nENDSEC\n0\nEOF";
        let items = decode(d, 2., None)?;
        assert_eq!(items.len(), 3);
        let Entity::Arc { mid, .. } = items[0] else {
            panic!()
        };
        assert_eq!(mid, [2., 2.]);
        let Entity::Arc { mid, .. } = items[2] else {
            panic!()
        };
        assert_eq!(mid, [-4., 2.]);
        for invalid in ["NaN", "1\n42\n1", "1\n43\n2"] {
            assert!(decode(&d.replace("-1", invalid), 1., None).is_err());
        }
        assert!(decode(&d.replace("70\n1", "70\n0"), 1., None).is_err());
        Ok(())
    }
    #[test]
    fn dxf_geometry() {
        let doc = "0\nSECTION\n2\nENTITIES\n0\nLINE\n8\nA\n10\n0\n20\n1\n11\n2\n21\n3\n0\nARC\n8\nB\n10\n1\n20\n1\n40\n2\n50\n350\n51\n10\n0\nENDSEC\n0\nEOF";
        let v = decode(doc, 25.4, None).unwrap();
        assert_eq!(v.len(), 2);
        let Entity::Line { end, .. } = v[0] else {
            panic!()
        };
        assert_eq!(end, [50.8, 3. * 25.4]);
        let Entity::Arc { mid, .. } = v[1] else {
            panic!()
        };
        assert!((mid[0] - 76.2).abs() < 1e-8);
        assert_eq!(decode(doc, 1., Some("B")).unwrap().len(), 1);
        assert!(decode(&doc.replace("ARC", "INSERT"), 1., None).is_err());
        assert!(decode(&doc.replace("ENDSEC", "EOF"), 1., None).is_err());
    }
}
