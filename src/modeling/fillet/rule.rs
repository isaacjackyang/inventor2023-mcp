//! Rule-selected constant-radius fillets. Indices are never reused across
//! topology changes. Only whole convex/concave sets use native propagation.
use super::*;
use serde::Serialize;
use std::collections::{BTreeSet, HashMap};
mod native;
mod scan;
pub use native::*;

request!(RulePlan{
 source:Source,rule:FilletRule,
 /// Copy baseline from a previous plan to compare geometry, ignoring enumeration order.
 baseline:Option<Vec<RuleStamp>>,
 /// Add the full support and clearance screen for an eligible selection.
 diagnostics:Option<bool>
});
request!(#[derive(Serialize)] RuleInput{rule:FilletRule,fingerprint:Option<String>});
request!(#[derive(Serialize)] FilletRule{
 name:String,body:i32,groups:Vec<RadiusRule>,
 /// Applied after tangent expansion. Exclusion wins over every group.
 exclude:Option<Vec<EdgeRule>>,
 expand_tangent:Option<bool>,expected_edges:Option<usize>,
 smooth:Option<bool>,preserve:Option<bool>
});
request!(#[derive(Serialize)] RadiusRule{
 radius_mm:f64,
 /// OR across selectors. Each selector combines all of its tests.
 include:Vec<EdgeRule>,
 curvature:Option<bool>
});
#[derive(Clone, Copy, Debug, Deserialize, Serialize, JsonSchema, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum EdgeSide {
    Convex,
    Concave,
    Either,
}
impl EdgeSide {
    fn collection(self) -> Option<&'static str> {
        match self {
            Self::Convex => Some("ConvexEdges"),
            Self::Concave => Some("ConcaveEdges"),
            Self::Either => None,
        }
    }
}
request!(#[derive(Serialize)] EdgeRule{
 side:EdgeSide,
 /// line, circle, arc, ellipse, bspline or other
 curve:Option<String>,
 /// Inclusive interval [min,max].
 length_mm:Option<P2>,radius_mm:Option<P2>,
 /// Unoriented line direction or circle/arc axis.
 parallel:Option<P3>,
 /// One support face, or two distinct faces in either order.
 adjacent:Option<Vec<SupportRule>>,
 /// Box around the mid-parameter point, or center for a full circle.
 anchor_box_mm:Option<[P3;2]>,
 angle_tolerance_deg:Option<f64>
});
request!(#[derive(Serialize)] SupportRule{
 /// As in inventor_geometry, for example plane, cylinder or cone.
 surface:Option<String>,
 /// Oriented outward planar normal.
 normal:Option<P3>,
 /// Exact name of the face creator, live parts only.
 feature:Option<String>,
 /// True selects the inside of a cylinder or cone.
 inward:Option<bool>
});
request!(
    #[derive(Serialize, Clone, Debug, PartialEq)]
    RuleStamp {
        edge: i32,
        group: usize,
        key: String
    }
);
#[derive(Serialize)]
struct FaceInfo {
    face: i32,
    surface: &'static str,
    normal: Option<P3>,
    feature: Option<String>,
    inward: Option<bool>,
}
#[derive(Serialize)]
struct EdgeInfo {
    edge: i32,
    side: EdgeSide,
    curve: &'static str,
    length_mm: f64,
    radius_mm: Option<f64>,
    anchor_mm: P3,
    axis: Option<P3>,
    adjacent: [FaceInfo; 2],
    key: String,
}
impl SupportRule {
    fn validate(&self) -> Result<()> {
        ensure!(
            self.surface.is_some()
                || self.normal.is_some()
                || self.inward.is_some()
                || self.feature.is_some(),
            "Specify at least one support test"
        );
        if let Some(s) = &self.surface {
            ensure!(
                matches!(
                    s.as_str(),
                    "plane"
                        | "cylinder"
                        | "elliptical_cylinder"
                        | "cone"
                        | "elliptical_cone"
                        | "torus"
                        | "sphere"
                        | "bspline"
                        | "other"
                ),
                "Unknown face surface"
            );
        }
        if let Some(v) = self.normal {
            check::vector(v)?;
            ensure!(
                self.surface.as_deref().is_none_or(|s| s == "plane") && self.inward.is_none(),
                "Normals require planes"
            );
        }
        if self.inward.is_some() {
            ensure!(
                self.surface
                    .as_deref()
                    .is_none_or(|s| matches!(s, "cylinder" | "cone")),
                "inward needs cylinder or cone"
            );
        }
        if let Some(name) = &self.feature {
            check::label(name)?;
        }
        Ok(())
    }
    fn accepts(&self, f: &FaceInfo, cos: f64) -> bool {
        self.surface.as_ref().is_none_or(|s| s == f.surface)
            && self
                .feature
                .as_ref()
                .is_none_or(|s| Some(s) == f.feature.as_ref())
            && self.inward.is_none_or(|v| Some(v) == f.inward)
            && self
                .normal
                .is_none_or(|v| f.normal.is_some_and(|n| dot(v, n) / norm(v) >= cos - 1e-12))
    }
}
fn interval(test: Option<P2>, v: Option<f64>) -> bool {
    test.is_none_or(|[lo, hi]| v.is_some_and(|n| n >= lo - 1e-7 && n <= hi + 1e-7))
}
impl EdgeRule {
    fn simple(&self) -> bool {
        self.curve.is_none()
            && self.length_mm.is_none()
            && self.radius_mm.is_none()
            && self.parallel.is_none()
            && self.adjacent.is_none()
            && self.anchor_box_mm.is_none()
    }
    fn validate(&self) -> Result<()> {
        if let Some(c) = &self.curve {
            ensure!(
                matches!(
                    c.as_str(),
                    "line" | "circle" | "arc" | "ellipse" | "bspline" | "other"
                ),
                "Unknown edge curve"
            );
            ensure!(
                self.radius_mm.is_none() || matches!(c.as_str(), "circle" | "arc"),
                "radius_mm applies to circles and arcs"
            );
            ensure!(
                self.parallel.is_none() || matches!(c.as_str(), "line" | "circle" | "arc"),
                "parallel applies to lines, circles or arcs"
            );
        }
        for [a, b] in [self.length_mm, self.radius_mm].into_iter().flatten() {
            ensure!(
                a >= 0. && a <= b && b <= 1e8,
                "Invalid length or radius interval"
            );
        }
        if let Some(d) = self.parallel {
            check::vector(d)?;
        }
        if let Some([a, b]) = self.anchor_box_mm {
            check::coord(a)?;
            check::coord(b)?;
            ensure!(
                a.into_iter().zip(b).all(|(x, y)| x <= y),
                "Invalid anchor box"
            );
        }
        if let Some(s) = &self.adjacent {
            ensure!(
                (1..=2).contains(&s.len()),
                "Supply one or two adjacent face tests"
            );
            for f in s {
                f.validate()?;
            }
        }
        if let Some(a) = self.angle_tolerance_deg {
            ensure!(
                (0.0..=90.).contains(&a)
                    && (self.parallel.is_some()
                        || self.adjacent.iter().flatten().any(|f| f.normal.is_some())),
                "Angular tolerance requires direction or normal, within 0-90 degrees"
            );
        }
        Ok(())
    }
    fn accepts(&self, e: &EdgeInfo) -> bool {
        let cos = self.angle_tolerance_deg.unwrap_or(0.1).to_radians().cos();
        if self.side != EdgeSide::Either && self.side != e.side {
            return false;
        }
        if self.curve.as_ref().is_some_and(|s| s != e.curve)
            || !interval(self.length_mm, Some(e.length_mm))
            || !interval(self.radius_mm, e.radius_mm)
        {
            return false;
        }
        if let Some(d) = self.parallel
            && !e
                .axis
                .is_some_and(|v| dot(v, d).abs() / norm(d) >= cos - 1e-12)
        {
            return false;
        }
        if let Some([lo, hi]) = self.anchor_box_mm
            && !(0..3).all(|i| interval(Some([lo[i], hi[i]]), Some(e.anchor_mm[i])))
        {
            return false;
        }
        self.adjacent.as_ref().is_none_or(|s| {
            (0..2).any(|i| {
                s[0].accepts(&e.adjacent[i], cos)
                    && s.get(1).is_none_or(|r| r.accepts(&e.adjacent[1 - i], cos))
            })
        })
    }
}

impl FilletRule {
    fn selectors(&self) -> impl Iterator<Item = &EdgeRule> {
        self.groups
            .iter()
            .flat_map(|g| &g.include)
            .chain(self.exclude.iter().flatten())
    }
    fn owners(&self) -> impl Iterator<Item = &String> {
        self.selectors()
            .flat_map(|r| r.adjacent.iter().flatten())
            .filter_map(|f| f.feature.as_ref())
    }
    fn whole_side(&self) -> Option<EdgeSide> {
        if self.groups.len() == 1 {
            self.all_side(0)
        } else {
            None
        }
    }
    fn all_side(&self, i: usize) -> Option<EdgeSide> {
        let group = &self.groups[i];
        if self.expand_tangent.unwrap_or(false)
            || self.exclude.as_ref().is_some_and(|v| !v.is_empty())
        {
            return None;
        }
        if let [s] = group.include.as_slice()
            && s.simple()
            && s.side != EdgeSide::Either
        {
            Some(s.side)
        } else {
            None
        }
    }
    fn validate(&self) -> Result<()> {
        check::label(&self.name)?;
        check::index(self.body)?;
        ensure!(
            (1..=16).contains(&self.groups.len()) && self.selectors().count() <= 64,
            "Use 1-16 groups and at most 64 selectors"
        );
        ensure!(
            self.expected_edges.is_none_or(|v| (1..=128).contains(&v)),
            "Expected count must be 1-128"
        );
        for g in &self.groups {
            positive(g.radius_mm)?;
            ensure!(!g.include.is_empty(), "Missing inclusion rule");
        }
        for s in self.selectors() {
            s.validate()?;
        }
        ensure!(
            self.owners()
                .all(|name| !name.eq_ignore_ascii_case(&self.name)),
            "Rule cannot consume its own faces"
        );
        Ok(())
    }
    fn blend(&self, groups: &[Vec<i32>]) -> Blend {
        let groups = self
            .groups
            .iter()
            .zip(groups)
            .map(|(r, ids)| EdgeGroup::Constant {
                edges: ids.clone(),
                radius_mm: r.radius_mm,
                curvature: r.curvature,
            })
            .collect();
        Blend {
            body: self.body,
            name: self.name.clone(),
            shape: BlendShape::Round {
                groups,
                setbacks: None,
                smooth: self.smooth,
            },
            chain: Some(false),
            preserve: self.preserve,
        }
    }
}
fn validate_stamps(items: &[RuleStamp]) -> Result<()> {
    let mut keys = HashSet::new();
    let mut ids = HashSet::new();
    ensure!(
        items.len() <= 128
            && items.iter().all(|r| r.edge > 0
                && (1..=16).contains(&r.group)
                && r.key.len() == 64
                && r.key.bytes().all(|v| v.is_ascii_hexdigit())
                && keys.insert(&r.key)
                && ids.insert(r.edge)),
        "Invalid or ambiguous rule baseline"
    );
    Ok(())
}
fn compare(old: &[RuleStamp], new: &[RuleStamp]) -> Result<Value> {
    validate_stamps(old)?;
    validate_stamps(new)?;
    let mut added = vec![];
    let mut removed = vec![];
    let mut renumbered = vec![];
    let mut regrouped = vec![];
    for row in new {
        if let Some(prev) = old.iter().find(|p| p.key == row.key) {
            if prev.edge != row.edge {
                renumbered.push(json!({"from":prev.edge,"to":row.edge}));
            }
            if prev.group != row.group {
                regrouped.push(json!({"edge":row.edge,"from":prev.group,"to":row.group}));
            }
        } else {
            added.push(row.edge);
        }
    }
    for row in old {
        if !new.iter().any(|n| n.key == row.key) {
            removed.push(row.edge);
        }
    }
    Ok(json!({"added":added,"removed":removed,"renumbered":renumbered,"regrouped":regrouped}))
}
struct Review {
    groups: Vec<Vec<i32>>,
    baseline: Vec<RuleStamp>,
    report: Value,
}
fn digest(v: &impl Serialize) -> Result<String> {
    Ok(references::hash(&serde_json::to_vec(v)?))
}
pub fn rule_fillet_plan(p: RulePlan) -> Result<Value> {
    p.rule.validate()?;
    if let Some(b) = &p.baseline {
        validate_stamps(b)?;
    }
    p.source.read(|a, d, c| {
        let version = c.text("ModelGeometryVersion")?;
        let active = p.source.document_id.as_deref();
        if active.is_some() {
            ensure!(!d.flag("RequiresUpdate")?, "Update the part first");
        }
        let ctx = Ctx { a, d, c };
        let mut r = p.rule.scan(&ctx, active, &version)?;
        if let Some(b) = &p.baseline {
            r.report["changes"] = if r.baseline.is_empty()
                && (r.report["counts"]["selected"] != 0
                    || r.report["counts"]["inspection_failed"] != 0)
            {
                Value::Null
            } else {
                compare(b, &r.baseline)?
            };
        }
        if p.diagnostics.unwrap_or(false) && r.report["eligible"] == true {
            r.report["diagnostics"] = screen_body(
                a,
                ctx.body(p.rule.body)?,
                &p.rule.blend(&r.groups),
                Some(true),
            )?;
        }
        Ok(r.report)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn signature_comparison_is_order_independent() -> Result<()> {
        let row = |edge, group, k: &str| RuleStamp {
            edge,
            group,
            key: k.repeat(64),
        };
        let a = vec![row(1, 1, "a"), row(2, 2, "b"), row(4, 1, "c")];
        let b = vec![row(2, 1, "b"), row(1, 1, "c"), row(4, 1, "d")];
        assert_eq!(
            compare(&a, &b)?,
            json!({"added":[4],"removed":[1],"renumbered":[{"from":4,"to":1}],"regrouped":[{"edge":2,"from":2,"to":1}]})
        );
        assert!(compare(&a, &[row(2, 1, "a"), row(2, 1, "b")]).is_err());
        assert!(compare(&a, &[row(1, 1, "a"), row(2, 1, "a")]).is_err());
        Ok(())
    }
    #[test]
    fn face_matching_requires_distinct_supports() -> Result<()> {
        let mut e = EdgeInfo {
            edge: 3,
            side: EdgeSide::Concave,
            curve: "circle",
            length_mm: 31.,
            radius_mm: Some(5.),
            anchor_mm: [2., 3., 4.],
            axis: Some([0., 0., -1.]),
            key: "test".into(),
            adjacent: [
                FaceInfo {
                    face: 1,
                    surface: "plane",
                    normal: Some([0., 0., 1.]),
                    feature: Some("Base".into()),
                    inward: None,
                },
                FaceInfo {
                    face: 2,
                    surface: "cylinder",
                    normal: None,
                    feature: Some("Bore".into()),
                    inward: Some(true),
                },
            ],
        };
        let mut s: EdgeRule = serde_json::from_value(
            json!({"side":"either","curve":"circle","parallel":[0,0,5],"radius_mm":[5,5],"adjacent":[{"feature":"Bore","inward":true},{"normal":[0,0,3]}]}),
        )?;
        s.validate()?;
        assert!(s.accepts(&e));
        e.adjacent.reverse();
        assert!(s.accepts(&e));
        s.adjacent.as_mut().unwrap()[1].normal = Some([0., 0., -1.]);
        assert!(!s.accepts(&e));
        s.adjacent.as_mut().unwrap()[1] = serde_json::from_value(json!({"surface":"cylinder"}))?;
        assert!(!s.accepts(&e));
        Ok(())
    }
}
