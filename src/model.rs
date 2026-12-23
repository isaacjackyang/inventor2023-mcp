use anyhow::{Result, ensure};
use rmcp::schemars::{self, JsonSchema};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::f64::consts::PI;

#[derive(Deserialize, Serialize, JsonSchema, Clone, Debug)]
#[serde(deny_unknown_fields)]
pub struct Plate {
    pub length_mm: f64,
    pub width_mm: f64,
    pub thickness_mm: f64,
    /// Through-hole diameter. Supply together with edge_mm for four holes.
    pub hole_diameter_mm: Option<f64>,
    /// Distance from each hole center to both neighboring edges.
    pub edge_mm: Option<f64>,
    /// Outside vertical corner radius. Omit for square corners.
    pub corner_radius_mm: Option<f64>,
}
pub fn positive(n: f64) -> Result<()> {
    ensure!(
        n.is_finite() && (0.01..=100000.).contains(&n),
        "Dimensions must be 0.01 to 100000 mm"
    );
    Ok(())
}
impl Plate {
    pub fn centers(&self) -> Result<Vec<[f64; 2]>> {
        let (l, w) = (self.length_mm, self.width_mm);
        for n in [l, w, self.thickness_mm] {
            positive(n)?;
        }
        let r = self.corner_radius_mm.unwrap_or(0.);
        if self.corner_radius_mm.is_some() {
            positive(r)?;
        }
        ensure!(
            2. * r < l.min(w),
            "Corner radius must be smaller than half the shorter side"
        );
        ensure!(
            self.edge_mm.is_some() == self.hole_diameter_mm.is_some(),
            "Supply edge_mm and hole_diameter_mm together"
        );
        if let (Some(e), Some(d)) = (self.edge_mm, self.hole_diameter_mm) {
            positive(d)?;
            positive(e)?;
            ensure!(
                e > d / 2. && 2. * e + d < l.min(w),
                "Holes touch an edge or overlap"
            );
            if e < r {
                ensure!(
                    2f64.sqrt() * (r - e) + d / 2. < r,
                    "Hole intersects a rounded corner"
                );
            }
            return Ok(vec![[e, e], [l - e, e], [l - e, w - e], [e, w - e]]);
        }
        Ok(vec![])
    }
    pub fn plan(&self) -> Result<Value> {
        let centers = self.centers()?;
        let area = self.length_mm * self.width_mm
            - (4. - PI) * self.corner_radius_mm.unwrap_or(0.).powi(2)
            - PI * self.hole_diameter_mm.unwrap_or(0.).powi(2);
        Ok(
            json!({"dimensions":self,"origin":"lower-left, XY","hole_centers_mm":centers,
            "nominal_volume_mm3":area*self.thickness_mm}),
        )
    }
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Cylinder {
    pub diameter_mm: f64,
    pub height_mm: f64,
    /// Optional concentric through bore.
    pub bore_mm: Option<f64>,
}
impl Cylinder {
    pub fn validate(&self) -> Result<()> {
        positive(self.diameter_mm)?;
        positive(self.height_mm)?;
        if let Some(b) = self.bore_mm {
            positive(b)?;
            ensure!(b < self.diameter_mm, "Bore must be smaller than diameter");
        }
        Ok(())
    }
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Target {
    /// Exact document_id from inventor_inspect or a create tool.
    pub document_id: String,
}
#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Change {
    pub document_id: String,
    pub name: String,
    /// Current expression returned by inventor_parameters. Prevents a stale edit.
    pub expected_expression: String,
    /// New numeric length in mm. Replaces the previous expression.
    pub value_mm: f64,
}
#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Page {
    pub document_id: String,
    /// Zero-based offset, default 0. Up to 100 parameters per call.
    pub offset: Option<u32>,
}
#[derive(Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Format {
    Ipt,
    Iam,
    Idw,
    Dwg,
    Pdf,
    Step,
    Png,
    Dxf,
    Stl,
}
impl Format {
    pub fn ext(&self) -> &'static str {
        match self {
            Self::Ipt => "ipt",
            Self::Iam => "iam",
            Self::Idw => "idw",
            Self::Dwg => "dwg",
            Self::Pdf => "pdf",
            Self::Step => "step",
            Self::Png => "png",
            Self::Dxf => "dxf",
            Self::Stl => "stl",
        }
    }
}
#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Export {
    pub document_id: String,
    /// Base file name without extension, folders or drive.
    pub name: String,
    pub format: Format,
}
impl Export {
    pub fn filename(&self) -> Result<String> {
        let n = &self.name;
        ensure!(
            !n.is_empty()
                && n.len() <= 120
                && n.chars()
                    .all(|c| c.is_alphanumeric() || matches!(c, '-' | '_')),
            "Use only letters, numbers, hyphens and underscores for name"
        );
        let upper = n.to_ascii_uppercase();
        ensure!(
            !matches!(upper.as_str(), "CON" | "NUL" | "PRN" | "AUX")
                && !["COM", "LPT"].iter().any(|p| {
                    upper
                        .strip_prefix(p)
                        .is_some_and(|s| s.chars().count() == 1 && s.chars().all(char::is_numeric))
                }),
            "Reserved Windows device name"
        );
        Ok(format!("{n}.{}", self.format.ext()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn plate() -> Plate {
        Plate {
            length_mm: 150.,
            width_mm: 100.,
            thickness_mm: 10.,
            edge_mm: Some(15.),
            hole_diameter_mm: Some(6.5),
            corner_radius_mm: Some(3.),
        }
    }
    #[test]
    fn layout() {
        let p = plate();
        assert_eq!(
            p.centers().unwrap(),
            vec![[15., 15.], [135., 15.], [135., 85.], [15., 85.]]
        );
        assert!((p.plan().unwrap()["nominal_volume_mm3"].as_f64().unwrap() - 148595.44).abs() < 1.);
    }
    #[test]
    fn invalid_holes() {
        let mut p = plate();
        for e in [0., 3.25, 47., 100., f64::NAN] {
            p.edge_mm = Some(e);
            assert!(p.centers().is_err());
        }
        p.edge_mm = None;
        assert!(p.centers().is_err());
        p.edge_mm = Some(4.);
        p.corner_radius_mm = Some(20.);
        assert!(p.centers().is_err());
    }
    #[test]
    fn tube() {
        let mut c = Cylinder {
            diameter_mm: 30.,
            height_mm: 20.,
            bore_mm: Some(30.),
        };
        assert!(c.validate().is_err());
        c.bore_mm = Some(20.);
        assert!(c.validate().is_ok());
    }
    #[test]
    fn names() {
        for n in [
            "", "..", "../x", "Z:\\x", "foo:bar", "NUL", "com1", "LPT²", "a.ipt",
        ] {
            assert!(
                Export {
                    document_id: "".into(),
                    name: n.into(),
                    format: Format::Ipt
                }
                .filename()
                .is_err()
            );
        }
        assert_eq!(
            Export {
                document_id: "".into(),
                name: "底板_1".into(),
                format: Format::Step
            }
            .filename()
            .unwrap(),
            "底板_1.step"
        );
    }
}
macro_rules! request {
    ($(#[$attr:meta])* $id:ident { $($(#[$m:meta])* $field:ident : $t:ty),* $(,)? }) => {
        $(#[$attr])*
        #[derive(serde::Deserialize,rmcp::schemars::JsonSchema)]
        #[serde(deny_unknown_fields)]
        pub struct $id { $($(#[$m])* pub $field:$t),* }
    };
}
pub(crate) use request;
request!(Open { path: String });
request!(PropertyEdit {
    document_id: String,
    field: Property,
    expected: String,
    value: String
});
#[derive(Deserialize, JsonSchema, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum Property {
    PartNumber,
    Description,
    StockNumber,
    Project,
    Designer,
}
request!(Feature {
    document_id: String,
    /// Center on the origin XY work plane.
    x_mm: f64,
    y_mm: f64,
    diameter_mm: f64,
    /// Signed extrusion in Z, negative for reverse direction.
    depth_mm: f64,
    operation: Operation
});
#[derive(Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum Operation {
    Join,
    Cut,
}
request!(Formula {
    name: String,
    expected_expression: String,
    expression: String
});
request!(Formulas { document_id:String, edits:Vec<Formula> });
