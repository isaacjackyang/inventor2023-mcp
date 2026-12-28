//! Optional OpenCascade solid construction. A review binds the input
//! and the selected actual material cells. Never patch the source file.
use super::*;
use std::io::{Read, Write};

#[derive(Deserialize, JsonSchema, Clone, Copy, serde::Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Rule {
    Positive,
    Nonzero,
    Odd,
    Sew,
}
request!(Solidify {
    /// Select closed triangle material by winding. Sew is for local STEP sheets only.
    rule:Rule,
    /// Optional directed planar rims for ambiguous triangle openings. Omit the closing vertex. Each edge must cancel an actual boundary edge. Requires a positive total area budget.
    closing_loops_mm:Option<Vec<Vec<P3>>>,
    /// OCC working tolerance in mm, from 1e-7 to 1e-3. Default 1e-6.
    tolerance_mm:Option<f64>,
    /// Maximum total area for planar caps. Zero (default) disallows capping.
    max_cap_area_mm2:Option<f64>,
    /// Submit the preview fingerprint to publish a separately verified STEP file.
    confirm_copy:Option<String>
});
fn shape_file(path: &std::path::Path) -> Result<Vec<u8>> {
    let size = std::fs::symlink_metadata(path)?;
    ensure!(
        size.is_file() && size.len() <= 32 * 1024 * 1024,
        "Use a regular STEP up to 32 MiB"
    );
    let mut bytes = vec![];
    std::fs::File::open(path)?
        .take(size.len() + 1)
        .read_to_end(&mut bytes)?;
    ensure!(
        size.len() == bytes.len() as u64 && bytes.starts_with(b"ISO-10303-21;"),
        "Invalid STEP file"
    );
    let text = String::from_utf8_lossy(&bytes).to_ascii_uppercase();
    ensure!(
        ![
            "DOCUMENT_FILE(",
            "EXTERNAL_SOURCE(",
            "EXTERNALLY_DEFINED_",
            "APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT(",
            "REFERENCE;",
            "ANCHOR;"
        ]
        .iter()
        .any(|x| text.contains(x)),
        "External links are not supported"
    );
    Ok(bytes)
}

impl Solidify {
    pub(super) fn make(self, input: MeshInput) -> Result<Value> {
        let t = self.tolerance_mm.unwrap_or(1e-6);
        let cap = self.max_cap_area_mm2.unwrap_or(0.);
        ensure!(
            (1e-7..=1e-3).contains(&t) && (0.0..=1e12).contains(&cap),
            "Invalid tolerance or cap budget"
        );
        let dir = tempfile::tempdir()?;
        let mut args = json!({"rule":self.rule,"tolerance":t,"cap_limit":cap});
        if self.rule == Rule::Sew {
            ensure!(
                self.closing_loops_mm.is_none(),
                "Rims apply to triangles only"
            );
            let MeshInput::File { file } = input else {
                bail!("Sew requires STEP input.kind=file")
            };
            let raw = shape_file(std::path::Path::new(&local(&file.path, &["step", "stp"])?))?;
            let hash = references::hash(&raw);
            ensure!(
                file.scale_mm.is_none() && file.expected_sha256.as_ref().is_none_or(|x| x == &hash),
                "Use original STEP units and the current file hash"
            );
            args["source_sha256"] = json!(hash);
            std::fs::write(dir.path().join("source.step"), raw)?;
        } else {
            let MeshInput::Triangles { triangles_mm } = input else {
                bail!("Use oriented triangles for material cell extraction")
            };
            ensure!(
                (4..=1024).contains(&triangles_mm.len()),
                "Use 4..1024 triangles"
            );
            if let Some(rims) = self.closing_loops_mm {
                ensure!(
                    cap > 0.
                        && (1..=64).contains(&rims.len())
                        && rims.iter().map(Vec::len).sum::<usize>() <= 1024,
                    "Use up to 64 rims, 1024 vertices and a positive area budget"
                );
                for rim in &rims {
                    ensure!(rim.len() >= 3, "Need at least three vertices");
                    for &p in rim {
                        coord(p)?;
                    }
                }
                args["rims"] = json!(rims);
            } else {
                ensure!(
                    self.max_cap_area_mm2.is_none(),
                    "A triangle cap budget requires closing_loops_mm"
                );
            }
            for tri in &triangles_mm {
                for &p in tri {
                    coord(p)?;
                }
                ensure!(norm(normal(*tri)) > t * t, "Degenerate triangle");
            }
            args["triangles"] = json!(triangles_mm);
        }
        let data = serde_json::to_vec(&args)?;
        std::fs::write(dir.path().join("request.json"), &data)?;
        let mut result = crate::modeling::occ::run(dir.path(), include_str!("regions.py"))?;
        ensure!(
            result["volume_mm3"]
                .as_f64()
                .is_some_and(|v| v.is_finite() && v > 0.)
                && result["solid_count"] == result["readback"]["solid_count"]
                && result["rule"] == args["rule"],
            "Failed to verify regenerated solid"
        );
        let key = references::hash(&serde_json::to_vec(&(
            "solidify-1",
            references::hash(&data),
            &result,
        ))?);
        result["source_sha256"] = args["source_sha256"].clone();
        result["fingerprint"] = json!(key);
        result["saved_copy"] = json!(false);
        if let Some(confirm) = self.confirm_copy {
            ensure!(
                key == confirm,
                "Stale material selection. Preview this input and the resulting solids again"
            );
            let output = shape_file(&dir.path().join("fixed.step"))?;
            let job = tempfile::Builder::new()
                .prefix("solid-")
                .tempdir_in(output_dir()?)?;
            let file = job.path().join("Repaired.step");
            std::fs::File::create_new(&file)?.write_all(&output)?;
            ensure!(std::fs::read(&file)? == output, "Export changed");
            let _ = job.keep();
            result["file"] = json!(file);
            result["sha256"] = json!(references::hash(&output));
            result["saved_copy"] = json!(true);
        }
        Ok(result)
    }
}
