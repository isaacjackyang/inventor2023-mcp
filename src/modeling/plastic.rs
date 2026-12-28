//! Parametric plastic details using constrained sketches and distance extrusions.
//! The same expression graph drives offline geometry, native build and resize checks.
use super::*;
use serde::Serialize;
use std::collections::BTreeMap;
mod curved;
mod mount;
mod native;
mod polygon;
mod rest;
mod shapes;
mod snap;
pub use snap::{SnapCheck, SnapPath, snap_fit_check, snap_fit_path};
mod view;
pub use view::{PlasticView, plastic_view};

request!(
    #[derive(Serialize)]
    Plastic {
        /// ASCII parameter prefix, e.g. Enclosure. Up to 32 characters.
        name: String,
        shape: PlasticShape,
        /// Optional fixed local datum on an existing solid, for projected grilles and two-tier rests.
        #[serde(skip_serializing_if = "Option::is_none")]
        mount: Option<Box<mount::SurfaceMount>>
    }
);
request!(PlasticBuild{document_id:Option<String>,geometry_version:Option<String>,input:Plastic});
request!(PlasticChange {
    current: Plastic,
    replacement: Plastic
});
request!(PlasticResize {
    document_id: String,
    geometry_version: String,
    current: Plastic,
    replacement: Plastic
});
request!(
    #[derive(Serialize)]
    Panel {
        width_mm: f64,
        height_mm: f64,
        thickness_mm: f64
    }
);
request!(
    #[derive(Serialize)]
    Ribs {
        width_mm: f64,
        span_mm: f64,
        rise_mm: f64
    }
);

#[derive(Deserialize, Serialize, JsonSchema, Clone, Copy, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum LipSide {
    Tongue,
    Socket,
}
#[derive(Deserialize, Serialize, JsonSchema, Clone, Copy, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum SnapSide {
    Hook,
    Keeper,
}
#[derive(Deserialize, Serialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Vent {
    /// Simple counterclockwise polygon in panel XY coordinates. Omit repeated closing vertex.
    Polygon {
        points_mm: Vec<P2>,
    },
    Circle {
        center_mm: P2,
        diameter_mm: f64,
    },
}
#[derive(Deserialize, Serialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum PlasticShape {
    Boss {
        panel: Panel,
        center_mm: P2,
        outer_diameter_mm: f64,
        bore_mm: f64,
        /// Flat bottom depth measured from top of boss. Omit for a through bore. Leave at least 0.01 mm at the base.
        #[serde(skip_serializing_if = "Option::is_none")]
        bore_depth_mm: Option<f64>,
        rise_mm: f64,
        ribs: Option<Ribs>,
    },
    /// Quarter cylinder in XY, axis Z. Each window is bounded by radial planes,
    /// the inner and outer cylinders and constant Z levels. Arc widths use degrees.
    CylindricalGrill {
        inner_radius_mm: f64,
        thickness_mm: f64,
        height_mm: f64,
        columns: u32,
        rows: u32,
        window_deg: f64,
        window_height_mm: f64,
        web_deg: f64,
        web_height_mm: f64,
    },
    /// Two coaxial circular tiers. Diameters are measured at each tier's root.
    /// Positive draft narrows upward. Both draft fields are required (zero is valid).
    CircularRest {
        panel: Panel,
        center_mm: P2,
        foot_diameter_mm: f64,
        seat_diameter_mm: f64,
        foot_rise_mm: f64,
        seat_rise_mm: f64,
        foot_draft_deg: f64,
        seat_draft_deg: f64,
    },
    /// Regular rectangular through-windows. At most 64 cells.
    Grill {
        panel: Panel,
        columns: u32,
        rows: u32,
        window_mm: P2,
        web_mm: P2,
    },
    /// One of a matched pair. inset is measured to the outer tongue wall.
    Lip {
        panel: Panel,
        side: LipSide,
        inset_mm: f64,
        wall_mm: f64,
        rise_mm: f64,
        side_gap_mm: f64,
        end_gap_mm: f64,
        /// Optional 45-degree corner leg on the outer tongue boundary. The inner edge and socket are parallel offsets.
        #[serde(skip_serializing_if = "Option::is_none")]
        corner_chamfer_mm: Option<f64>,
        /// Outer tongue radius. Mutually exclusive with chamfer. Must exceed wall plus side gap by at least 0.01 mm.
        #[serde(skip_serializing_if = "Option::is_none")]
        corner_radius_mm: Option<f64>,
    },
    Rest {
        panel: Panel,
        center_mm: P2,
        foot_mm: P2,
        seat_mm: P2,
        foot_rise_mm: f64,
        seat_rise_mm: f64,
        /// Signed angle from vertical. Positive narrows the foot upward, negative widens. foot_mm is measured on the panel.
        #[serde(skip_serializing_if = "Option::is_none")]
        foot_draft_deg: Option<f64>,
        /// Independent signed angle. seat_mm is measured on the shoulder. Keep the same optional fields for a resize.
        #[serde(skip_serializing_if = "Option::is_none")]
        seat_draft_deg: Option<f64>,
    },
    /// Two independent simple counterclockwise XY footprints on the panel, 3..64 vertices each. Do not repeat the starting vertex. Positive drafts narrow upward.
    PolygonRest {
        panel: Panel,
        foot_mm: Vec<P2>,
        seat_mm: Vec<P2>,
        foot_rise_mm: f64,
        seat_rise_mm: f64,
        #[serde(skip_serializing_if = "Option::is_none")]
        foot_draft_deg: Option<f64>,
        #[serde(skip_serializing_if = "Option::is_none")]
        seat_draft_deg: Option<f64>,
    },
    /// Planar grille with 1..64 individually driven through openings. At least 0.01 mm between windows and at the frame.
    ProfileGrill {
        panel: Panel,
        /// Optional round outer corners, in the panel XY plane.
        #[serde(skip_serializing_if = "Option::is_none")]
        corner_radius_mm: Option<f64>,
        openings: Vec<Vent>,
    },
    /// Rectangular cantilever and matching window. Use snap_fit_check for prescribed displacement screening.
    SnapFit {
        side: SnapSide,
        arm_mm: f64,
        width_mm: f64,
        length_mm: f64,
        tooth_mm: f64,
        land_mm: f64,
        ramp_mm: f64,
        engagement_mm: f64,
        gap_mm: f64,
        keeper_mm: f64,
    },
    /// Mounted only. Two nested, head-to-tail closed rational spline loops in local XY. The top tier is contained by the foot.
    NurbsRest {
        foot: Vec<mount::MountCurve>,
        seat: Vec<mount::MountCurve>,
        foot_rise_mm: f64,
        seat_rise_mm: f64,
    },
    /// Mounted only. A reference frame and 1..31 disjoint interior windows. Each loop consists of ordered, head-to-tail rational splines. Only the windows are cut.
    NurbsGrill {
        boundary: Vec<mount::MountCurve>,
        openings: Vec<Vec<mount::MountCurve>>,
    },
}

#[derive(Clone, Serialize)]
struct D {
    mm: f64,
    expr: String,
}
impl D {
    fn zero() -> Self {
        Self {
            mm: 0.,
            expr: "0 mm".into(),
        }
    }
    fn plus(&self, b: &Self) -> Self {
        Self {
            mm: self.mm + b.mm,
            expr: format!("({} + {})", self.expr, b.expr),
        }
    }
    fn less(&self, b: &Self) -> Self {
        Self {
            mm: self.mm - b.mm,
            expr: format!("({} - {})", self.expr, b.expr),
        }
    }
    fn times(&self, n: u32) -> Self {
        match n {
            0 => Self::zero(),
            1 => self.clone(),
            _ => Self {
                mm: self.mm * n as f64,
                expr: format!("({} * {n})", self.expr),
            },
        }
    }
    fn half(&self) -> Self {
        Self {
            mm: self.mm / 2.,
            expr: format!("({} / 2)", self.expr),
        }
    }
}

#[derive(Serialize)]
struct Quarter {
    center: [D; 2],
    start: [D; 2],
    end: [D; 2],
}
impl Quarter {
    // A counter-clockwise quarter turn from the start radius.
    fn at(&self, fraction: f64) -> P2 {
        let [x, y] = self.center.each_ref().map(|d| d.mm);
        let u = self.start[0].mm - x;
        let v = self.start[1].mm - y;
        let (s, c) = (fraction * std::f64::consts::FRAC_PI_2).sin_cos();
        [x + c * u - s * v, y + s * u + c * v]
    }
}
#[derive(Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum Outline {
    Rounded { corners: Box<[Quarter; 4]> },
    Sector { profile: Box<curved::Sector> },
    Polygon { points: Vec<[D; 2]> },
    Circle { center: [D; 2], diameter: D },
}
impl Outline {
    fn rect(x: &D, y: &D, w: &D, h: &D) -> Self {
        let u = x.plus(w);
        let v = y.plus(h);
        Self::Polygon {
            points: vec![
                [x.clone(), y.clone()],
                [u.clone(), y.clone()],
                [u, v.clone()],
                [x.clone(), v],
            ],
        }
    }
    fn frame(w: &D, h: &D, i: &D) -> Self {
        Self::rect(i, i, &w.less(&i.times(2)), &h.less(&i.times(2)))
    }
    fn centered(x: &D, y: &D, w: &D, h: &D) -> Self {
        Self::rect(&x.less(&w.half()), &y.less(&h.half()), w, h)
    }
    fn count(&self) -> usize {
        match self {
            Self::Rounded { .. } => 28,
            Self::Sector { .. } => 14,
            Self::Polygon { points } => 2 * points.len(),
            Self::Circle { .. } => 3,
        }
    }
    fn numeric(&self) -> Vec<Value> {
        vec![match self {
            Self::Sector { profile } => return profile.numeric(),
            Self::Rounded { corners } => {
                let point = |a: &[D; 2]| a.each_ref().map(|d| d.mm);
                let mut entities = Vec::with_capacity(8);
                for (q, next) in corners.iter().zip(corners.iter().cycle().skip(1)) {
                    entities.push(json!({"kind":"arc","start":point(&q.start),"mid":q.at(0.5),"end":point(&q.end)}));
                    entities.push(
                        json!({"kind":"line","start":point(&q.end),"end":point(&next.start)}),
                    );
                }
                return entities;
            }
            Self::Polygon { points } => {
                json!({"kind":"polygon","points":points.iter().map(|[x,y]|[x.mm,y.mm]).collect::<Vec<_>>()})
            }
            Self::Circle {
                center: [x, y],
                diameter,
            } => json!({"kind":"circle","center":[x.mm,y.mm],"diameter_mm":diameter.mm}),
        }]
    }
}
#[derive(Serialize)]
struct Pad {
    sketch: String,
    name: String,
    cut: bool,
    depth: D,
    #[serde(skip_serializing_if = "Option::is_none")]
    station: Option<rest::Station>,
    outlines: Vec<Outline>,
}
#[derive(Serialize)]
struct Plan {
    prefix: String,
    parameters_mm: BTreeMap<String, f64>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    parameters_deg: BTreeMap<String, f64>,
    pads: Vec<Pad>,
    size_mm: P3,
    volume_mm3: f64,
    metrics: Value,
}
impl Plan {
    fn param(&mut self, s: &str, mm: f64) -> D {
        let expr = format!("{}_{}", self.prefix, s);
        self.parameters_mm.insert(expr.clone(), mm);
        D { mm, expr }
    }
    fn pad(&mut self, s: &str, depth: &D, cut: bool, outlines: Vec<Outline>) {
        let name = format!("{}_{}", self.prefix, s);
        self.pads.push(Pad {
            sketch: format!("{name}Profile"),
            name,
            depth: depth.clone(),
            station: None,
            cut,
            outlines,
        });
    }
    fn snapshot(&self) -> Result<Value> {
        let mut steps = vec![];
        for p in &self.pads {
            let mut plane = "XY";
            if let Some(base) = &p.station {
                steps.push(json!({"op":"work_geometry","input":{"kind":"offset_plane","name":base.plane,"plane":"XY","offset_mm":base.base_z.mm}}));
                plane = &base.plane;
            }
            steps.push(json!({"op":"sketch","input":{"plane":plane,"name":p.sketch,"entities":p.outlines.iter().flat_map(Outline::numeric).collect::<Vec<_>>()}}));
            let mut input = json!({"name":p.name,"sketch":p.sketch,"operation":if p.cut{"cut"}else{"join"},"direction":"positive","distance_mm":p.depth.mm});
            if let Some(d) = p.station.as_ref().and_then(|b| b.draft.as_ref()) {
                input["taper_deg"] = json!(-d.deg);
            }
            steps.push(json!({"op":"extrude","input":input}));
        }
        let v = json!({"steps":steps});
        Job::parse(serde_json::from_value(v.clone())?)?.check()?;
        Ok(v)
    }
    fn symbols(&self, s: &mut check::Symbols) -> Result<()> {
        for k in self.parameters_mm.keys().chain(self.parameters_deg.keys()) {
            s.add("parameter", k)?;
        }
        for p in &self.pads {
            if let Some(base) = &p.station {
                s.add("plane", &base.plane)?;
                s.budget += 1;
            }
            s.add("sketch", &p.sketch)?;
            s.add("feature", &p.name)?;
            s.budget += p.outlines.iter().map(Outline::count).sum::<usize>() + 2;
        }
        Ok(())
    }
}
impl Plastic {
    fn plan(&self) -> Result<Plan> {
        ensure!(
            self.mount.is_none(),
            "Use plastic_plan or inventor_plastic for mounted profiles"
        );
        self.nominal()
    }
    fn check_name(&self) -> Result<()> {
        let name = &self.name;
        ensure!(
            name.len() <= 32
                && name.as_bytes().first().is_some_and(u8::is_ascii_alphabetic)
                && name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_'),
            "Use an ASCII letter followed by up to 31 letters, digits or underscores"
        );
        Ok(())
    }
    fn nominal(&self) -> Result<Plan> {
        self.check_name()?;
        let name = &self.name;
        let mut p = Plan {
            prefix: name.clone(),
            parameters_mm: BTreeMap::new(),
            parameters_deg: BTreeMap::new(),
            pads: vec![],
            size_mm: [0.; 3],
            volume_mm3: 0.,
            metrics: Value::Null,
        };
        self.shape.generate(&mut p)?;
        for (k, v) in &p.parameters_mm {
            ensure!((0.01..=10000.).contains(v), "{k} must be 0.01 to 10000 mm");
        }
        ensure!(
            p.volume_mm3.is_finite()
                && p.volume_mm3 > 1e-6
                && p.size_mm
                    .iter()
                    .all(|v| v.is_finite() && *v > 0. && *v <= 1e5),
            "Invalid dimensions or volume"
        );
        Ok(p)
    }
    pub(super) fn validate(&self, s: &mut check::Symbols) -> Result<()> {
        if let Some(m) = &self.mount {
            return m.plan(self)?.symbols(s);
        }
        self.plan()?.symbols(s)
    }
    pub(super) fn execute(&self, x: &Ctx<'_>) -> Result<Value> {
        if let Some(m) = &self.mount {
            return m.plan(self)?.execute(x);
        }
        self.plan()?.build(x)
    }
}
pub fn plastic_plan(input: Plastic) -> Result<Value> {
    if let Some(m) = &input.mount {
        return Ok(m.plan(&input)?.preview(&input));
    }
    let p = input.plan()?;
    let snapshot = p.snapshot()?;
    Ok(
        json!({"model":p,"snapshot":snapshot,"parametric_job":{"steps":[{"op":"plastic","input":input}]},"scope":"Nominal design geometry in mm. Use parametric_job for named drivers. snapshot has numeric profiles only. No strength, molding or insertion-force analysis."}),
    )
}
impl Job {
    pub fn plastic(b: PlasticBuild) -> Self {
        Self {
            key: b
                .document_id
                .or_else(|| b.input.mount.as_ref().map(|m| m.document_id.clone())),
            version: b
                .geometry_version
                .or_else(|| b.input.mount.as_ref().map(|m| m.geometry_version.clone())),
            steps: vec![Step::Plastic(b.input)],
        }
    }
}

struct Change {
    old: Plan,
    new: Plan,
    delta: Value,
}
fn changes(current: &Plastic, replacement: &Plastic) -> Result<Change> {
    let old = current.plan()?;
    let new = replacement.plan()?;
    let mut a = serde_json::to_value(current)?;
    let mut b = serde_json::to_value(replacement)?;
    fn topology(v: &mut Value) {
        match v {
            Value::Object(map) => {
                for (k, val) in map {
                    if k.ends_with("_mm") || k.ends_with("_deg") {
                        *val = Value::Null
                    } else {
                        topology(val)
                    }
                }
            }
            Value::Array(v) => v.iter_mut().for_each(topology),
            _ => (),
        }
    }
    topology(&mut a);
    topology(&mut b);
    ensure!(
        a == b
            && old.parameters_mm.keys().eq(new.parameters_mm.keys())
            && old.parameters_deg.keys().eq(new.parameters_deg.keys()),
        "Keep the same name, family, side, rib presence, blind/through bore, lip corner style, draft fields, opening types and vertex counts"
    );
    let mut changes = vec![];
    for (name, &mm) in &old.parameters_mm {
        let after = new.parameters_mm[name];
        if after != mm {
            changes.push(json!({"name":name,"before_mm":mm,"after_mm":after}));
        }
    }
    for (name, &deg) in &old.parameters_deg {
        let after = new.parameters_deg[name];
        if deg != after {
            changes.push(json!({"name":name,"before_deg":deg,"after_deg":after}));
        }
    }
    ensure!(!changes.is_empty(), "No parameter changed");
    let delta = json!({"changes":changes,"before_mm3":old.volume_mm3,"after_mm3":new.volume_mm3,"delta_mm3":new.volume_mm3-old.volume_mm3,"before_size_mm":old.size_mm,"after_size_mm":new.size_mm,"metrics":new.metrics});
    Ok(Change { old, new, delta })
}
pub fn plastic_resize_plan(p: PlasticChange) -> Result<Value> {
    Ok(changes(&p.current, &p.replacement)?.delta)
}
pub fn plastic_resize(a: &Obj, p: PlasticResize) -> Result<Value> {
    let change = changes(&p.current, &p.replacement)?;
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    transaction(a, &d, "MCP resize plastic part", || {
        ensure!(
            !d.flag("RequiresUpdate")? && c.text("ModelGeometryVersion")? == p.geometry_version,
            "Refresh the part before resizing"
        );
        change.resize(&Ctx { a, d: &d, c: &c })
    })
}
