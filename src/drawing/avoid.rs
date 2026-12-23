//! Active sheet annotation layout. Geometry is measured in paper mm.
//! Never replace dimensions or move a leader's attached leaf.
use super::*;
use anyhow::Context;
use serde::Serialize;
use sha2::{Digest, Sha256};

type Pt = [f64; 2];
request!(ArrangeAnnotations {
    document_id:String,
    sheet:String,
    /// Preview computes moves without starting a transaction.
    preview:bool,
    /// Roll back on residual conflicts (default true).
    strict:Option<bool>,
    /// Default 1.5 mm.
    clearance_mm:Option<f64>,
    /// Default 5 mm from sheet edges.
    margin_mm:Option<f64>,
    /// Maximum movement from initial position, default 60 mm.
    max_shift_mm:Option<f64>,
    /// Rectangles in sheet mm, measured from bottom left.
    keep_out:Option<Vec<Rect>>,
    /// When supplied, only these 1-based annotations may move.
    targets:Option<Vec<Annotation>>,
    /// Optional scene fingerprint returned by preview.
    expected_layout:Option<String>
});
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum AnnotationKind {
    Dimension,
    Note,
    Leader,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Annotation {
    kind: AnnotationKind,
    index: i32,
}

#[derive(Clone, Copy, Debug, Serialize)]
struct Stroke {
    a: Pt,
    b: Pt,
    // Which coordinates of the first and second endpoint follow the label.
    follow: [[bool; 2]; 2],
    leader: bool,
}
fn shift(p: Pt, delta: Pt) -> Pt {
    [p[0] + delta[0], p[1] + delta[1]]
}
fn diff(a: Pt, b: Pt) -> Pt {
    [a[0] - b[0], a[1] - b[1]]
}
fn length(v: Pt) -> f64 {
    v[0].hypot(v[1])
}
impl Stroke {
    fn moved(self, d: Pt) -> Self {
        let offset = |i: usize| std::array::from_fn(|k| if self.follow[i][k] { d[k] } else { 0. });
        Self {
            a: shift(self.a, offset(0)),
            b: shift(self.b, offset(1)),
            ..self
        }
    }
    fn hits(self, rect: Rect) -> bool {
        let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
        for k in 0..2 {
            let delta = self.b[k] - self.a[k];
            if delta.abs() < 1e-9 {
                if self.a[k] < rect.min[k] || self.a[k] > rect.max[k] {
                    return false;
                }
            } else {
                let x = (rect.min[k] - self.a[k]) / delta;
                let y = (rect.max[k] - self.a[k]) / delta;
                lo = lo.max(x.min(y));
                hi = hi.min(x.max(y));
            }
        }
        lo <= hi
    }
    fn crosses(self, other: Self) -> bool {
        let cross = |v: Pt, w: Pt| v[0] * w[1] - v[1] * w[0];
        let r = diff(self.b, self.a);
        let s = diff(other.b, other.a);
        let q = diff(other.a, self.a);
        let det = cross(r, s);
        if det.abs() < 1e-7 {
            let rr = r[0] * r[0] + r[1] * r[1];
            if rr <= 1e-8 || cross(q, r).abs() > 1e-6 {
                return false;
            }
            let dot = |v: Pt| (r[0] * v[0] + r[1] * v[1]) / rr;
            let u = dot(q);
            let v = dot(diff(other.b, self.a));
            return v.max(u).min(1.) - v.min(u).max(0.) > 1e-6;
        }
        let inside = |t: f64| t > 1e-6 && t < 1. - 1e-6;
        inside(cross(q, s) / det) && inside(cross(q, r) / det)
    }
}

#[derive(Clone, Debug, Serialize)]
struct Shape {
    bounds: Rect,
    strokes: Vec<Stroke>,
}
impl Shape {
    fn moved(&self, delta: Pt) -> Self {
        Self {
            bounds: Rect {
                min: shift(self.bounds.min, delta),
                max: shift(self.bounds.max, delta),
            },
            strokes: self.strokes.iter().map(|s| s.moved(delta)).collect(),
        }
    }
    fn conflict(&self, other: &Self, gap: f64) -> bool {
        self.bounds.pad(gap).overlaps(other.bounds)
            || self.strokes.iter().any(|s| {
                s.hits(other.bounds.pad(gap * 0.5)) || other.strokes.iter().any(|o| s.crosses(*o))
            })
            || other
                .strokes
                .iter()
                .any(|s| s.hits(self.bounds.pad(gap * 0.5)))
    }
}
#[derive(Serialize)]
struct Block {
    name: String,
    rect: Rect,
    view: bool,
}
#[derive(Serialize)]
struct Item {
    key: Option<Annotation>,
    name: String,
    origin: Pt,
    shape: Shape,
    movable: bool,
    #[serde(skip)]
    native: Option<Obj>,
}
#[derive(Serialize)]
struct Scene {
    paper: Rect,
    gap: f64,
    limit: f64,
    blocks: Vec<Block>,
    items: Vec<Item>,
}
impl Scene {
    fn fingerprint(&self) -> Result<String> {
        let mut key = String::with_capacity(64);
        use std::fmt::Write;
        for byte in Sha256::digest(serde_json::to_vec(self)?) {
            write!(&mut key, "{byte:02x}")?;
        }
        Ok(key)
    }
    fn conflict(&self, i: usize, shape: &Shape) -> Option<&str> {
        if !shape.bounds.inside(self.paper) {
            return Some("sheet margin");
        }
        for b in &self.blocks {
            // A leader may terminate in its own model view.
            if shape.bounds.pad(self.gap).overlaps(b.rect)
                || shape.strokes.iter().any(|s| {
                    s.hits(b.rect)
                        && !(b.view && s.leader && (inside(s.a, b.rect) || inside(s.b, b.rect)))
                })
            {
                return Some(&b.name);
            }
        }
        for (j, other) in self.items.iter().enumerate() {
            if i != j && shape.conflict(&other.shape, self.gap) {
                return Some(&other.name);
            }
        }
        None
    }
    fn conflicts(&self) -> Vec<Value> {
        self.items
            .iter()
            .enumerate()
            .filter(|(_, it)| it.movable)
            .filter_map(|(i, it)| {
                self.conflict(i, &it.shape)
                    .map(|with| json!({"target":it.key,"with":with,"origin_mm":it.origin}))
            })
            .collect()
    }
    fn solve(&mut self) -> Vec<(usize, Pt)> {
        let mut moves = Vec::new();
        // Leave clear labels in place. Preserve attached leader tips and prefer nearby lanes.
        for i in 0..self.items.len() {
            let it = &self.items[i];
            if !it.movable || self.conflict(i, &it.shape).is_none() {
                continue;
            }
            let old = it.origin;
            let step = (self.gap
                + it.shape
                    .bounds
                    .size()
                    .into_iter()
                    .fold(f64::INFINITY, f64::min))
            .clamp(2., 9.);
            let mut candidates = vec![];
            let n = (self.limit / step).ceil().clamp(1., 32.) as i32;
            for ring in 1..=n {
                let r = (step * f64::from(ring)).min(self.limit);
                for k in -ring..ring {
                    let t = r * f64::from(k) / f64::from(ring);
                    for delta in [[r, t], [-t, r], [-r, -t], [t, -r]] {
                        if length(delta) <= self.limit + 1e-7 {
                            candidates.push(delta);
                        }
                    }
                }
            }
            // Exact edge offsets avoid missing narrow lanes or distant view boundaries.
            let r = it.shape.bounds;
            for block in self
                .blocks
                .iter()
                .map(|b| b.rect)
                .chain(self.items.iter().map(|x| x.shape.bounds))
            {
                for k in 0..2 {
                    for offset in [
                        block.min[k] - r.max[k] - self.gap - 0.05,
                        block.max[k] - r.min[k] + self.gap + 0.05,
                    ] {
                        if offset.abs() <= self.limit {
                            let mut d = [0.; 2];
                            d[k] = offset;
                            candidates.push(d);
                        }
                    }
                }
            }
            candidates.sort_by(|a, b| length(*a).total_cmp(&length(*b)));
            for delta in candidates {
                let next = shift(old, delta);
                if !inside(next, self.paper) {
                    continue;
                }
                let shape = self.items[i].shape.moved(delta);
                if self.conflict(i, &shape).is_none() {
                    self.items[i].shape = shape;
                    self.items[i].origin = next;
                    moves.push((i, old));
                    break;
                }
            }
        }
        moves
    }
}
fn inside(p: Pt, b: Rect) -> bool {
    (0..2).all(|k| p[k] >= b.min[k] - 1e-5 && p[k] <= b.max[k] + 1e-5)
}
fn leader_segments(obj: &Obj) -> Result<Vec<Stroke>> {
    let Some(l) = obj.optional("Leader")? else {
        return Ok(vec![]);
    };
    if !l.flag("HasRootNode")? {
        return Ok(vec![]);
    }
    let mut stack = vec![(l.obj("RootNode")?, true)];
    let mut result = vec![];
    while let Some((node, root)) = stack.pop() {
        let children = node.obj("ChildNodes")?;
        let a = xy(&node.obj("Position")?)?;
        for j in 1..=children.int("Count")? {
            ensure!(result.len() < 256, "Leader tree exceeds 256 segments");
            let child = children.item(j)?;
            let b = xy(&child.obj("Position")?)?;
            result.push(Stroke {
                a,
                b,
                follow: [[root; 2], [false; 2]],
                leader: true,
            });
            stack.push((child, false));
        }
    }
    Ok(result)
}
fn dim_line(dim: &Obj, origin: Pt) -> Result<Stroke> {
    let line = dim.obj("DimensionLine")?;
    let a = xy(&line.obj("StartPoint")?)?;
    let b = xy(&line.obj("EndPoint")?)?;
    let leader = matches!(dim.int("Type")?, 117475072 | 117475328);
    let follow = if leader {
        let first = length(diff(a, origin)) < length(diff(b, origin));
        [[first; 2], [!first; 2]]
    } else {
        [[(a[1] - b[1]).abs() > 1e-6, (a[0] - b[0]).abs() > 1e-6]; 2]
    };
    Ok(Stroke {
        a,
        b,
        follow,
        leader,
    })
}

#[derive(Default)]
struct Settings<'a> {
    targets: Option<&'a [Annotation]>,
    new_dimensions: Option<&'a [Obj]>,
    keep_out: &'a [Rect],
    margin: Option<f64>,
    gap: Option<f64>,
    limit: Option<f64>,
}
fn collect(s: &Obj, opt: &Settings<'_>) -> Result<Scene> {
    let paper = Rect::new(
        [0., 0.],
        [s.number("Width")? * 10., s.number("Height")? * 10.],
    );
    let margin = opt.margin.unwrap_or(5.);
    let gap = opt.gap.unwrap_or(1.5);
    let limit = opt.limit.unwrap_or(60.);
    ensure!(
        (0.0..=50.).contains(&margin)
            && paper.pad(-margin).valid()
            && (0.0..=25.).contains(&gap)
            && (0.1..=500.).contains(&limit),
        "Use a printable margin 0-50, clearance 0-25 and max_shift 0.1-500 mm"
    );
    let mut blocks = vec![];
    ensure!(
        opt.keep_out.len() <= 256,
        "Use at most 256 keep-out rectangles"
    );
    for (i, r) in opt.keep_out.iter().enumerate() {
        ensure!(
            r.valid() && r.inside(paper),
            "Invalid keep-out rectangle {}",
            i + 1
        );
        blocks.push(Block {
            name: format!("keep_out {}", i + 1),
            rect: *r,
            view: false,
        });
    }
    if let Some(title) = s.optional("TitleBlock")? {
        blocks.push(Block {
            name: "title block".into(),
            rect: Rect::native(&title.obj("RangeBox")?)?,
            view: false,
        });
    }
    for name in [
        "DrawingViews",
        "PartsLists",
        "CustomTables",
        "RevisionTables",
        "HoleTables",
    ] {
        let list = s.obj(name)?;
        let view = name == "DrawingViews";
        ensure!(list.int("Count")? <= 512, "Too many {name}");
        for i in 1..=list.int("Count")? {
            let obj = list.item(i)?;
            let rect = if view {
                ensure!(
                    obj.flag("IsUpdateComplete")? && obj.flag("UpToDate")?,
                    "Stale view {i}"
                );
                if obj.flag("ShowLabel")? {
                    blocks.push(Block {
                        name: format!("view label {i}"),
                        rect: Rect::native(&obj.obj("Label")?.obj("RangeBox")?)?,
                        view: false,
                    });
                }
                Rect::view(&obj)?
            } else {
                Rect::native(&obj.obj("RangeBox")?)?
            };
            blocks.push(Block {
                name: format!("{name} {i}"),
                rect,
                view,
            });
        }
    }
    let mut items = vec![];
    let notes = s.obj("DrawingNotes")?;
    let mut new_count = 0;
    for (kind, list) in [
        (AnnotationKind::Dimension, s.obj("DrawingDimensions")?),
        (AnnotationKind::Note, notes.obj("GeneralNotes")?),
        (AnnotationKind::Leader, notes.obj("LeaderNotes")?),
    ] {
        let count = list.int("Count")?;
        ensure!(
            items.len() + count as usize <= 1000,
            "At most 1000 sheet annotations"
        );
        for index in 1..=count {
            let key = Annotation { kind, index };
            let obj = list.item(index)?;
            let dim = kind == AnnotationKind::Dimension;
            let native = if dim { obj.obj("Text")? } else { obj.clone() };
            let origin = xy(&native.obj(if dim { "Origin" } else { "Position" })?)?;
            let bounds = Rect::native(&native.obj("RangeBox")?)?;
            let strokes = match kind {
                AnnotationKind::Dimension => dim_line(&obj, origin).into_iter().collect(),
                AnnotationKind::Leader => leader_segments(&obj)?,
                AnnotationKind::Note => vec![],
            };
            let movable = if let Some(new) = opt.new_dimensions {
                let mut found = false;
                if dim {
                    for other in new {
                        if obj.same(other)? {
                            found = true;
                            new_count += 1;
                            break;
                        }
                    }
                }
                found
            } else {
                opt.targets.is_none_or(|v| v.contains(&key))
            };
            let editable = !dim || (obj.flag("Attached")? && !obj.flag("ModelValueOverridden")?);
            items.push(Item {
                key: Some(key),
                name: format!("{kind:?} {index}"),
                native: Some(native),
                origin,
                shape: Shape { bounds, strokes },
                movable: movable && editable,
            });
        }
    }
    if let Some(new) = opt.new_dimensions {
        ensure!(
            new.len() == new_count,
            "Cannot identify new dimensions on active sheet"
        );
    }
    if let Some(targets) = opt.targets {
        ensure!(
            !targets.is_empty()
                && targets.len() <= 512
                && targets
                    .iter()
                    .enumerate()
                    .all(|(i, k)| !targets[..i].contains(k)
                        && items.iter().any(|it| it.movable && it.key == Some(*k))),
            "Use distinct existing movable targets. Detached or overridden dimensions cannot move"
        );
    }
    // Symbols have no RangeBox in this API. Reserve conservative envelopes around the
    // attachment positions and follow the actual leader tree, including branches.
    for (name, list) in [
        ("frame", s.obj("FeatureControlFrames")?),
        ("balloon", s.obj("Balloons")?),
        ("chamfer", notes.obj("ChamferNotes")?),
        ("bend", notes.obj("BendNotes")?),
        ("punch", notes.obj("PunchNotes")?),
    ] {
        let count = list.int("Count")?;
        ensure!(
            items.len() + count as usize <= 1500,
            "Too many sheet annotations"
        );
        for i in 1..=count {
            let obj = list.item(i)?;
            let origin = xy(&obj.obj("Position")?)?;
            let bounds = match name {
                "frame" => {
                    let h = (obj.obj("Style")?.number("Size")? * 10.).max(5.);
                    let rows = f64::from(obj.obj("FeatureControlFrameRows")?.int("Count")?);
                    let half = [h * 5., h * (rows + 1.)];
                    Rect {
                        min: diff(origin, half),
                        max: shift(origin, half),
                    }
                }
                "balloon" => Rect::new(diff(origin, [10.; 2]), [20.; 2]),
                _ => Rect::native(&obj.obj("RangeBox")?)?,
            };
            let strokes = leader_segments(&obj)?;
            items.push(Item {
                key: None,
                name: format!("{name} {i}"),
                native: None,
                origin,
                shape: Shape { bounds, strokes },
                movable: false,
            });
        }
    }
    Ok(Scene {
        paper: paper.pad(-margin),
        gap,
        limit,
        blocks,
        items,
    })
}
fn arrange(
    a: &Obj,
    s: &Obj,
    opt: Settings<'_>,
    preview: bool,
    strict: bool,
    expected: Option<&str>,
) -> Result<Value> {
    let mut scene = collect(s, &opt)?;
    let layout = scene.fingerprint()?;
    ensure!(
        expected.is_none_or(|e| e == layout),
        "Sheet, targets or settings changed. Preview again"
    );
    let before = scene.conflicts();
    let mut planned = vec![];
    // Inventor can snap dimension text and change the leader angle when
    // placing a radius. Re-plan only new dimensions against the actual
    // updated sheet, without touching the user's existing annotations.
    let passes = if opt.new_dimensions.is_some() { 3 } else { 1 };
    let mut previous_count = before.len();
    for pass in 1..=passes {
        let moves = scene.solve();
        let start = planned.len();
        for &(i, old) in &moves {
            let it = &scene.items[i];
            planned.push(json!({"target":it.key,"from_mm":old,"to_mm":it.origin,"pass":pass}));
            if !preview {
                let obj = it.native.as_ref().context("Missing annotation")?;
                let field = if it.key.is_some_and(|k| k.kind == AnnotationKind::Dimension) {
                    "Origin"
                } else {
                    "Position"
                };
                obj.set_ref(field, &point(a, it.origin[0], it.origin[1])?)
                    .with_context(|| format!("Cannot move {}", it.name))?;
            }
        }
        if !preview && !moves.is_empty() {
            s.call("Update", vec![])?;
            let actual = collect(s, &opt)?;
            ensure!(
                actual.items.len() == scene.items.len(),
                "Sheet annotation count changed"
            );
            for (i, row) in moves.iter().map(|(i, _)| *i).zip(&mut planned[start..]) {
                let current = &actual.items[i];
                ensure!(
                    current.movable && current.key == scene.items[i].key,
                    "Annotation detached or changed"
                );
                row["actual_mm"] = json!(current.origin);
            }
            scene = actual;
        }
        let unresolved = scene.conflicts().len();
        if moves.is_empty() || unresolved == 0 || unresolved >= previous_count {
            break;
        }
        previous_count = unresolved;
    }
    let remaining = scene.conflicts();
    ensure!(
        preview || !strict || remaining.is_empty(),
        "Unresolved annotation conflicts ({}). Preview, increase max_shift_mm or use strict=false. First: {}",
        remaining.len(),
        remaining.first().unwrap_or(&Value::Null)
    );
    let inventory:Vec<_>=scene.items.iter().filter(|it|it.key.is_some()).map(|it|json!({
        "target":it.key,"movable":it.movable,"origin_mm":it.origin,"bounds_mm":it.shape.bounds,
        "segments":it.shape.strokes.len()
    })).collect();
    Ok(
        json!({"preview":preview,"layout":layout,"conflicts_before":before,"moves":planned,
        "unresolved":remaining,"clear":remaining.is_empty(),"annotations":inventory,
        "scope":"Text bounds, available straight dimension lines and leader trees. Frame and balloon envelopes are estimated. Only movable annotations are checked against other objects."}),
    )
}

pub fn arrange_annotations(a: &Obj, p: ArrangeAnnotations) -> Result<Value> {
    let (d, s) = sheet(a, &p.document_id, &p.sheet)?;
    let run = || {
        arrange(
            a,
            &s,
            Settings {
                targets: p.targets.as_deref(),
                new_dimensions: None,
                keep_out: p.keep_out.as_deref().unwrap_or_default(),
                margin: p.margin_mm,
                gap: p.clearance_mm,
                limit: p.max_shift_mm,
            },
            p.preview,
            p.strict.unwrap_or(true),
            p.expected_layout.as_deref(),
        )
    };
    if p.preview {
        run()
    } else {
        transaction(a, &d, "MCP arrange annotations", run)
    }
}
pub(super) fn arrange_new(a: &Obj, s: &Obj, dims: &[Obj]) -> Result<Value> {
    arrange(
        a,
        s,
        Settings {
            new_dimensions: Some(dims),
            ..Default::default()
        },
        false,
        false,
        None,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    fn label(index: i32, origin: Pt) -> Item {
        Item {
            key: Some(Annotation {
                kind: AnnotationKind::Note,
                index,
            }),
            name: format!("Note {index}"),
            native: None,
            origin,
            shape: Shape {
                bounds: Rect::new(origin, [10., 5.]),
                strokes: vec![],
            },
            movable: true,
        }
    }
    fn sample() -> Scene {
        Scene {
            paper: Rect::new([0.; 2], [100.; 2]),
            gap: 1.,
            limit: 30.,
            blocks: vec![],
            items: vec![label(1, [30., 25.]), label(2, [30., 25.])],
        }
    }
    fn line(a: Pt, b: Pt) -> Stroke {
        Stroke {
            a,
            b,
            follow: [[true; 2], [false; 2]],
            leader: true,
        }
    }
    #[test]
    fn overlap_then_idempotence() -> Result<()> {
        let mut s = sample();
        let key = s.fingerprint()?;
        assert_eq!(s.conflicts().len(), 2);
        assert_eq!(s.solve().len(), 1);
        assert_ne!(key, s.fingerprint()?);
        assert!(s.conflicts().is_empty() && s.solve().is_empty());
        Ok(())
    }
    #[test]
    fn preserve_locked_and_report_no_room() {
        let mut s = sample();
        s.items[0].movable = false;
        s.limit = 1.;
        assert!(s.solve().is_empty());
        assert_eq!(s.conflicts().len(), 1);
        s.limit = 20.;
        assert_eq!(s.solve()[0].0, 1);
        assert_eq!(s.items[0].origin, [30., 25.]);
    }
    #[test]
    fn leader_crossings_and_shared_tip() {
        let l = line([0., 0.], [8., 8.]);
        assert!(l.crosses(line([0., 8.], [8., 0.])));
        assert!(l.crosses(line([2., 2.], [10., 10.])));
        assert!(!l.crosses(line([8., 8.], [9., 0.])));
        assert!(l.hits(Rect::new([2., 2.], [1.; 2])));
        assert!(!l.hits(Rect::new([9., 9.], [1.; 2])));
        assert_eq!(l.moved([0., 3.]).b, l.b);
    }
    #[test]
    fn reroute_note_around_fixed_leader_and_view() {
        let mut s = sample();
        s.items[1] = label(2, [12., 27.]);
        s.items[1].movable = false;
        s.items[1].shape.strokes.push(line([21., 27.], [58., 27.]));
        s.blocks.push(Block {
            name: "view".into(),
            rect: Rect::new([26., 30.], [20., 10.]),
            view: true,
        });
        assert_eq!(s.conflicts().len(), 1);
        assert_eq!(s.solve().len(), 1);
        assert!(s.items[0].origin[1] < 25. && s.conflicts().is_empty());
    }
}
