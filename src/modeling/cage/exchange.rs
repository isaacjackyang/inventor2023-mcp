//! Bounded, purely geometric exchange. No external materials, textures or URLs are resolved.
use super::*;
use std::{fmt::Write, io::Read};

request!(ControlFrame {
    shape: Shape,
    /// Optional guard from a previous inspection, before applying edits.
    expected_frame_sha256: Option<String>,
    edits: Option<Vec<CageEdit>>,
    /// Write the edited polygon frame to a fresh output directory.
    export_obj: Option<bool>
});
request!(FrameImport {
    path: String,
    scale_mm: Option<f64>,
    expected_sha256: Option<String>
});

pub(super) fn shape(c: Cage) -> Shape {
    Shape {
        seed: Seed::Custom {
            vertices_mm: c.v,
            faces: c
                .f
                .into_iter()
                .map(|p| p.into_iter().map(|i| i + 1).collect())
                .collect(),
        },
        origin_mm: None,
        edits: None,
    }
}
fn obj_bytes(c: &Cage) -> Result<Vec<u8>> {
    let mut s = String::from("# Inventor MCP control frame, millimetres\n");
    for [x, y, z] in &c.v {
        writeln!(s, "v {x} {y} {z}")?
    }
    for face in &c.f {
        s.push('f');
        for i in face {
            write!(s, " {}", i + 1)?
        }
        s.push('\n');
    }
    Ok(s.into_bytes())
}
pub fn control_frame(p: ControlFrame) -> Result<Value> {
    let m = p.shape.build()?;
    m.check_intersections()?;
    let initial = references::hash(&obj_bytes(&m.cage)?);
    ensure!(
        p.expected_frame_sha256
            .as_ref()
            .is_none_or(|x| x == &initial),
        "Control frame changed"
    );
    let mut edited = shape(m.cage);
    edited.edits = p.edits;
    let m = edited.build()?;
    m.check_intersections()?;
    let bytes = obj_bytes(&m.cage)?;
    let mut out = json!({"before_sha256":initial,"frame_sha256":references::hash(&bytes),"metrics":m.summary(),
        "shape":shape(m.cage),"representation":"Polygon control frame in mm. No T-spline weights or native Freeform identity."});
    if p.export_obj.unwrap_or(false) {
        let folder = tempfile::Builder::new()
            .prefix("frame-")
            .tempdir_in(output_dir()?)?;
        let path = folder.path().join("Frame.obj");
        std::fs::write(&path, bytes)?;
        let _ = folder.keep();
        out["file"] = json!(path);
    }
    Ok(out)
}
fn point<'a>(fields: impl Iterator<Item = &'a str>, scale: f64) -> Result<P3> {
    let mut p = [0.; 3];
    let mut fields = fields;
    for v in &mut p {
        *v = fields
            .next()
            .context("Missing coordinate")?
            .parse::<f64>()?
            * scale
    }
    ensure!(
        fields.next().is_none(),
        "Expected exactly three coordinates"
    );
    coord(p)?;
    Ok(p)
}
fn obj(bytes: &[u8], scale: f64) -> Result<Cage> {
    let mut v = Vec::new();
    let mut f = Vec::new();
    let mut corners = 0;
    for line in std::str::from_utf8(bytes)?
        .trim_start_matches('\u{feff}')
        .lines()
    {
        let mut words = line
            .split('#')
            .next()
            .unwrap_or("")
            .split_ascii_whitespace();
        match words.next() {
            Some("v") => v.push(point(words, scale)?),
            Some("f") => {
                let mut face = vec![];
                for field in words {
                    let n = field.split('/').next().unwrap_or("").parse::<i32>()?;
                    let i = if n < 0 {
                        v.len() as i32 + n
                    } else {
                        n.checked_sub(1).context("Invalid index")?
                    };
                    ensure!(
                        i >= 0 && (i as usize) < v.len() && face.len() < 128,
                        "Invalid OBJ face"
                    );
                    face.push(i as usize);
                }
                count(face.len())?;
                corners += face.len();
                f.push(face);
            }
            None | Some("vt" | "vn" | "o" | "g" | "mtllib" | "s" | "usemtl") => (),
            _ => bail!("Only polygon OBJ files are supported"),
        }
        ensure!(
            v.len() <= 8192 && f.len() <= 8192 && corners <= 32768,
            "OBJ exceeds frame limits"
        );
    }
    Ok(Cage { v, f })
}
pub(super) fn triangles(c: &Cage) -> Vec<[P3; 3]> {
    c.triangles()
        .into_iter()
        .map(|t| t.map(|i| c.v[i]))
        .collect()
}
fn stl(bytes: &[u8], scale: f64) -> Result<Vec<[P3; 3]>> {
    let mut result = vec![];
    if bytes.len() >= 84
        && bytes.len() == 84 + 50 * u32::from_le_bytes(bytes[80..84].try_into()?) as usize
    {
        for record in bytes[84..].as_chunks::<50>().0 {
            ensure!(result.len() < 16384, "Too many STL facets");
            let mut t = [[0.; 3]; 3];
            for (x, b) in t
                .iter_mut()
                .flatten()
                .zip(record[12..48].as_chunks::<4>().0)
            {
                *x = f32::from_le_bytes(*b) as f64 * scale;
            }
            result.push(t);
        }
        return Ok(result);
    }
    let mut state = 0;
    let mut t = [[0.; 3]; 3];
    for line in std::str::from_utf8(bytes)?.lines() {
        let mut words = line.split_ascii_whitespace();
        let Some(key) = words.next() else { continue };
        state = match (state, key) {
            (0, "solid") => 1,
            (1, "facet") if words.next() == Some("normal") => 2,
            (2, "outer") if words.next() == Some("loop") => 3,
            (3..=5, "vertex") => {
                t[state - 3] = point(words, scale)?;
                state + 1
            }
            (6, "endloop") => 7,
            (7, "endfacet") => {
                ensure!(result.len() < 16384, "Too many STL facets");
                result.push(t);
                1
            }
            (1, "endsolid") => 0,
            _ => bail!("Invalid ASCII STL facet"),
        };
    }
    ensure!(state == 0 && !result.is_empty(), "Incomplete STL");
    Ok(result)
}
impl FrameImport {
    pub(super) fn file(&self, allow_stl: bool) -> Result<(Vec<u8>, f64, String, bool)> {
        let types: &[&str] = if allow_stl { &["obj", "stl"] } else { &["obj"] };
        let path = crate::cad::local(&self.path, types)?;
        let scale = self.scale_mm.unwrap_or(1.);
        ensure!(scale > 0. && scale.is_finite(), "Expected a positive scale");
        let mut bytes = vec![];
        const MAX: usize = 8 * 1024 * 1024;
        std::fs::File::open(&path)?
            .take(MAX as u64 + 1)
            .read_to_end(&mut bytes)?;
        ensure!(bytes.len() <= MAX, "File over 8 MiB");
        let hash = references::hash(&bytes);
        ensure!(
            self.expected_sha256.as_ref().is_none_or(|x| x == &hash),
            "File changed"
        );
        Ok((bytes, scale, hash, path.to_lowercase().ends_with(".obj")))
    }
    pub(super) fn facets(&self) -> Result<(Vec<[P3; 3]>, String)> {
        let (bytes, scale, hash, is_obj) = self.file(true)?;
        let t = if is_obj {
            triangles(&obj(&bytes, scale)?)
        } else {
            stl(&bytes, scale)?
        };
        Ok((t, hash))
    }
}
pub fn import_frame(p: FrameImport) -> Result<Value> {
    let (bytes, scale, hash, _) = p.file(false)?;
    let m = shape(obj(&bytes, scale)?).build()?;
    m.check_intersections()?;
    Ok(
        json!({"file_sha256":hash,"scale_mm":scale,"frame_sha256":references::hash(&obj_bytes(&m.cage)?),
        "metrics":m.summary(),"shape":shape(m.cage)}),
    )
}
