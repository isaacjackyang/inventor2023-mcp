//! Remove the span under a pick, using finite boundaries. The original
//! geometry remains a dimensioned construction driver for the retained spans.
use super::*;
mod ellipse;
request!(TrimPlan{
    curve: Guide,
    /// Finite geometry in the same sketch. Boundary numbers are one-based.
    boundaries: Vec<Guide>,
    /// Point on the portion to remove, in sketch coordinates (mm).
    pick_mm:P2
});
request!(TrimSpan{
    entity:EntityRef,
    /// Live references in the same order as expected.boundaries.
    boundaries:Vec<EntityRef>,
    /// Mandatory geometry guard, identical to the trim_plan request.
    expected:TrimPlan
});
request!(TrimProbe {
    document_id: String,
    geometry_version: String,
    sketch: String,
    edit: TrimSpan
});

#[derive(Clone, Copy)]
struct Hit {
    point: P2,
    station: f64,
    boundary: usize,
    endpoint: Option<End>,
}
#[derive(Clone, Copy)]
struct Piece {
    curve: Guide,
    ends: [Option<Hit>; 2],
}
struct Layout {
    kept: Vec<Piece>,
    report: Value,
}
fn endpoint(g: Guide, p: P2) -> Option<End> {
    let [a, b] = g.ends().ok()?;
    if dist(a, p) <= EPS {
        Some(End::Start)
    } else if dist(b, p) <= EPS {
        Some(End::End)
    } else {
        None
    }
}
fn station(g: Guide, p: P2) -> Result<f64> {
    ensure!(g.contains(p), "Point outside the finite curve");
    match g {
        Guide::Ellipse(o) => o.station(p),
        Guide::Line { start, .. } => Ok(dist(start, p)),
        Guide::Arc {
            center, start, ccw, ..
        } => {
            let r = dist(start, center);
            ensure!(
                (dist(center, p) - r).abs() <= EPS,
                "Pick must lie on the arc"
            );
            Ok(sweep(center, start, p, ccw) * r)
        }
        Guide::Circle {
            center,
            radius_mm: r,
        } => {
            let [x, y] = sub(p, center);
            ensure!((x.hypot(y) - r).abs() <= EPS, "Pick must lie on the circle");
            Ok(y.atan2(x).rem_euclid(TAU) * r)
        }
    }
}
fn tangent(g: Guide, p: P2) -> P2 {
    let v = match g {
        Guide::Ellipse(o) => o.tangent(p),
        Guide::Line { start, end } => sub(end, start),
        Guide::Circle { center, .. } | Guide::Arc { center, .. } => {
            let [x, y] = sub(p, center);
            [-y, x]
        }
    };
    let n = v[0].hypot(v[1]);
    [v[0] / n, v[1] / n]
}
fn intersections(curve: Guide, b: Guide) -> Result<Vec<P2>> {
    // Disjoint finite cutters are harmless. Coincident supports have no
    // isolated crossing and cannot define a stable associative trim.
    match (curve, b) {
        (Guide::Line { start: p, end: q }, Guide::Line { start: r, end: s }) => {
            let (a, b) = (tangent(curve, p), tangent(b, r));
            if cross(a, b).abs() <= 1e-12 {
                let range = [dot(sub(r, p), a), dot(sub(s, p), a)];
                ensure!(
                    cross(a, sub(r, p)).abs() > EPS
                        || range[0].max(range[1]) < -EPS
                        || range[0].min(range[1]) > dist(p, q) + EPS,
                    "Overlapping line boundary"
                );
                return Ok(vec![]);
            }
        }
        (Guide::Ellipse(_), _)
        | (_, Guide::Ellipse(_))
        | (Guide::Line { .. }, _)
        | (_, Guide::Line { .. }) => {}
        _ => {
            let ((p, r), (q, s)) = (curve.circle()?, b.circle()?);
            ensure!(
                dist(p, q) > EPS || (r - s).abs() > EPS,
                "Coincident circular supports"
            )
        }
    }
    crossings(curve, b)
}
impl TrimPlan {
    fn layout(&self) -> Result<Layout> {
        let curve = self.curve;
        curve.check()?;
        coord(self.pick_mm)?;
        ensure!(
            (1..=64).contains(&self.boundaries.len()),
            "Select 1..64 trim boundaries"
        );
        ensure!(
            endpoint(curve, self.pick_mm).is_none(),
            "Pick inside the span, away from its ends"
        );
        let pick = station(curve, self.pick_mm)?;
        let mut cuts = Vec::<Hit>::new();
        let mut tangencies = vec![];
        for (i, &b) in self.boundaries.iter().enumerate() {
            b.check()?;
            for point in intersections(curve, b)? {
                if !curve.contains(point) || !b.contains(point) || endpoint(curve, point).is_some()
                {
                    continue;
                }
                if cross(tangent(curve, point), tangent(b, point)).abs() < 1e-7 {
                    if !tangencies.contains(&(i + 1)) {
                        tangencies.push(i + 1)
                    }
                    continue;
                }
                ensure!(
                    dist(self.pick_mm, point) > EPS,
                    "Pick lies on a trim boundary"
                );
                ensure!(
                    cuts.iter().all(|cut| dist(cut.point, point) > EPS),
                    "Ambiguous trim crossing. Select one boundary per intersection"
                );
                cuts.push(Hit {
                    point,
                    station: station(curve, point)?,
                    boundary: i,
                    endpoint: endpoint(b, point),
                });
            }
        }
        cuts.sort_by(|a, b| a.station.total_cmp(&b.station));
        ensure!(
            !cuts.is_empty(),
            "No transverse crossings inside the selected curve"
        );
        let pivot = cuts.partition_point(|h| h.station < pick);
        let mut kept = vec![];
        let removed = if matches!(
            curve,
            Guide::Circle { .. } | Guide::Ellipse(Oval { arc: None, .. })
        ) {
            let n = cuts.len();
            ensure!(
                n >= 2,
                "A closed curve needs at least two distinct crossings"
            );
            let (a, b) = (cuts[(pivot + n - 1) % n], cuts[pivot % n]);
            let arc = |start, end| curve.piece(start, end);
            kept.push(Piece {
                curve: arc(b.point, a.point),
                ends: [Some(b), Some(a)],
            });
            arc(a.point, b.point)
        } else {
            let [start, end] = curve.ends()?;
            let mut span = [start, end];
            if pivot > 0 {
                let h = cuts[pivot - 1];
                span[0] = h.point;
                kept.push(Piece {
                    curve: curve.piece(start, h.point),
                    ends: [None, Some(h)],
                });
            }
            if let Some(&h) = cuts.get(pivot) {
                span[1] = h.point;
                kept.push(Piece {
                    curve: curve.piece(h.point, end),
                    ends: [Some(h), None],
                });
            }
            curve.piece(span[0], span[1])
        };
        removed.check()?;
        let mut retained_length = 0.;
        let mut rows = vec![];
        for p in &kept {
            p.curve.check()?;
            retained_length += p.curve.length();
            rows.push(json!({"curve":p.curve,"length_mm":p.curve.length(),
                "boundary_by_end":p.ends.map(|h|h.map(|c|c.boundary+1)),
                "shared_boundary_end":p.ends.map(|h|h.and_then(|c|c.endpoint).map(key))}));
        }
        ensure!(
            (retained_length + removed.length() - curve.length()).abs() < 1e-5,
            "Unstable trim length"
        );
        let crossings = cuts
            .iter()
            .map(|h| json!({"point_mm":h.point,"station_mm":h.station,"boundary":h.boundary+1}))
            .collect::<Vec<_>>();
        let report = json!({"pick_station_mm":pick,"crossings":crossings,"ignored_tangent_boundaries":tangencies,
            "original_length_mm":curve.length(),"removed":removed,"removed_length_mm":removed.length(),
            "retained":rows,"retained_length_mm":retained_length,"original_as_construction":true});
        Ok(Layout { kept, report })
    }
}
pub fn trim_plan(p: TrimPlan) -> Result<Value> {
    Ok(p.layout()?.report)
}
fn key(end: End) -> &'static str {
    if end == End::Start {
        "StartSketchPoint"
    } else {
        "EndSketchPoint"
    }
}

fn element(curve: Guide) -> Element {
    match curve {
        Guide::Line { .. } => Element::Line,
        Guide::Arc { .. } => Element::Arc,
        Guide::Circle { .. } => Element::Circle,
        Guide::Ellipse(o) => {
            if o.arc.is_some() {
                Element::EllipticalArc
            } else {
                Element::Ellipse
            }
        }
    }
}
struct Binding {
    rule: Obj,
    first: Obj,
    second: Obj,
    method: &'static str,
}
impl Binding {
    fn add(rules: &Obj, method: &'static str, first: &Obj, second: &Obj) -> Result<Self> {
        let mut args = vec![first.as_arg(), second.as_arg()];
        if method == "AddParallel" {
            args.extend([true.into(), true.into()]);
        }
        let rule = rules.make(method, args)?;
        Ok(Self {
            rule,
            first: first.clone(),
            second: second.clone(),
            method,
        })
    }
    fn verify(&self) -> Result<()> {
        if self.method == "AddParallel" {
            ensure!(
                self.rule.flag("UseEllipseOneMajorAxis")?
                    && self.rule.flag("UseEllipseTwoMajorAxis")?,
                "Incorrect ellipse axis selection"
            );
        }
        let a = self.rule.obj("EntityOne")?;
        let b = self.rule.obj("EntityTwo")?;
        ensure!(
            (a.same(&self.first)? && b.same(&self.second)?)
                || (b.same(&self.first)? && a.same(&self.second)?),
            "Unexpected {} binding",
            self.method
        );
        Ok(())
    }
}
fn shared(source: &Obj, cutters: &[Obj], end: End, hit: Option<Hit>) -> Result<Option<Obj>> {
    match hit {
        None => Ok(Some(source.obj(key(end))?)),
        Some(h) => h
            .endpoint
            .map(|which| cutters[h.boundary].obj(key(which)))
            .transpose(),
    }
}
impl TrimSpan {
    pub(in crate::modeling::planar) fn check(&self) -> Result<usize> {
        ensure!(
            self.boundaries.len() == self.expected.boundaries.len(),
            "Match each live boundary with expected geometry"
        );
        self.expected.layout()?;
        let mut seen = HashSet::new();
        for (item, g) in std::iter::once((&self.entity, self.expected.curve)).chain(
            self.boundaries
                .iter()
                .zip(self.expected.boundaries.iter().copied()),
        ) {
            index(item.index)?;
            ensure!(element(g) == item.kind, "Unexpected trim entity type");
            ensure!(
                seen.insert((item.kind.collection(), item.index)),
                "Duplicate trim selection"
            );
        }
        Ok(6 + self.boundaries.len())
    }
    pub(in crate::modeling::planar) fn run(&self, x: &Ctx<'_>, s: &Obj) -> Result<Value> {
        self.check()?;
        ensure!(
            !s.flag("DeferUpdates")?,
            "Finish deferred sketch changes first"
        );
        let get = |item: &EntityRef| s.obj(item.kind.collection())?.item(item.index);
        let original = get(&self.entity)?;
        ensure!(
            !original.flag("Reference")? && !original.flag("Construction")?,
            "Choose an editable non-construction source"
        );
        let cutters = self
            .boundaries
            .iter()
            .map(get)
            .collect::<Result<Vec<_>>>()?;
        let geometry = || -> Result<TrimPlan> {
            let curve = read(&original, self.entity.kind)?;
            curve.matches(self.expected.curve)?;
            let boundaries = cutters
                .iter()
                .zip(&self.expected.boundaries)
                .map(|(o, &expected)| {
                    let g = read(o, element(expected))?;
                    g.matches(expected)?;
                    Ok(g)
                })
                .collect::<Result<Vec<_>>>()?;
            Ok(TrimPlan {
                curve,
                boundaries,
                pick_mm: self.expected.pick_mm,
            })
        };
        let Layout { kept, mut report } = geometry()?.layout()?;
        let wanted = self.expected.layout()?;
        ensure!(wanted.kept.len() == kept.len(), "Trim span count changed");
        for (a, b) in kept.iter().zip(wanted.kept) {
            a.curve.matches(b.curve)?;
            ensure!(
                a.ends.map(|h| h.map(|c| (c.boundary, c.endpoint)))
                    == b.ends.map(|h| h.map(|c| (c.boundary, c.endpoint))),
                "Trim attachment changed"
            );
        }
        let before = State::capture(s)?;
        let source = object_id(&original)?;
        let rules = s.obj("GeometricConstraints")?;
        let mut reused = 0;
        let mut created = vec![];
        let mut links = vec![];
        let mut drivers = ellipse::Drivers::default();
        original.set("Construction", true)?;
        if let Guide::Ellipse(o) = self.expected.curve {
            drivers.prepare(x, s, &original, o)?;
        }
        for p in &kept {
            let ends = p.curve.ends()?;
            let arg = |i: usize, end: End| -> Result<V> {
                Ok(match shared(&original, &cutters, end, p.ends[i])? {
                    Some(pt) => pt.as_arg(),
                    None => x.p2(ends[i])?.as_arg(),
                })
            };
            let (_, reverse) = ellipse::native(p.curve);
            let new = if let Guide::Ellipse(o) = p.curve {
                let arc = ellipse::create(x, s, &original, &cutters, p)?;
                links.push(Binding::add(&rules, "AddParallel", &arc, &original)?);
                drivers.attach(x, s, &arc, o)?;
                arc
            } else {
                let a = arg(0, End::Start)?;
                let b = arg(1, End::End)?;
                if let Guide::Arc { ccw, .. } = p.curve {
                    let center = original.obj("CenterSketchPoint")?;
                    s.obj("SketchArcs")?.make(
                        "AddByCenterStartEndPoint",
                        vec![center.as_arg(), a, b, ccw.into()],
                    )?
                } else {
                    s.obj("SketchLines")?.make("AddByTwoPoints", vec![a, b])?
                }
            };
            // Inventor can create a separate center even when passed the
            // original SketchPoint. Merge the generated point into the
            // original so driving dimensions keep their original reference.
            if matches!(p.curve, Guide::Arc { .. } | Guide::Ellipse(_)) {
                let center = original.obj("CenterSketchPoint")?;
                let generated = new.obj("CenterSketchPoint")?;
                if !generated.same(&center)? {
                    ensure!(
                        !before.points.contains_key(&object_id(&generated)?)
                            && dist(xy(&generated)?, xy(&center)?) < EPS,
                        "Unexpected generated arc center"
                    );
                    generated.call("Merge", vec![center.as_arg()])?;
                    ensure!(
                        new.obj("CenterSketchPoint")?.same(&center)?,
                        "Failed to merge arc center"
                    );
                }
            }
            // An arc with a shared center and an original endpoint already
            // has the right radius. A trimmed full circle needs an equal radius.
            if self.entity.kind == Element::Circle {
                let a = object_id(&new.obj("StartSketchPoint")?)?;
                let b = object_id(&new.obj("EndSketchPoint")?)?;
                if before.has_coincidence(source, a) || before.has_coincidence(source, b) {
                    reused += 1;
                } else {
                    links.push(Binding::add(&rules, "AddEqualRadius", &new, &original)?);
                }
            }
            for (h, end) in p.ends.iter().zip([End::Start, End::End]) {
                let Some(h) = h else { continue };
                let pt = new.obj(ellipse::end_key(end, reverse))?;
                if self.entity.kind == Element::Line {
                    if before.has_coincidence(source, object_id(&pt)?) {
                        reused += 1;
                    } else {
                        links.push(Binding::add(&rules, "AddCoincident", &pt, &original)?);
                    }
                }
                if h.endpoint.is_none() {
                    links.push(Binding::add(
                        &rules,
                        "AddCoincident",
                        &pt,
                        &cutters[h.boundary],
                    )?);
                }
            }
            created.push(new);
        }
        s.call("Solve", vec![])?;
        if x.d.flag("RequiresUpdate")? {
            ensure!(
                bool::try_from(&x.d.call("Update2", vec![false.into()])?)?,
                "Downstream update failed"
            )
        }
        let status = s.int("ConstraintStatus")?;
        ensure!(
            matches!(status, 51713 | 51714),
            "Unexpected trim constraint status {status}"
        );
        geometry()?;
        let mut after = State::capture(s)?;
        report["ellipse_dimensions"] = json!(drivers.verify(&mut after)?);
        ensure!(
            before.construction.get(&source) == Some(&false)
                && after.construction.insert(source, false) == Some(true),
            "Source did not become construction geometry"
        );
        for binding in &links {
            binding.verify()?;
            let id = object_id(&binding.rule)?;
            after.coincident.remove(&id);
            ensure!(
                !before.constraints.contains_key(&id) && after.constraints.remove(&id).is_some(),
                "Missing trim relation"
            );
        }
        let kind = element(kept[0].curve);
        let catalog = items(s, kind.collection())?;
        for (i, (piece, entity)) in kept.iter().zip(&created).enumerate() {
            let (native, reverse) = ellipse::native(piece.curve);
            read(entity, kind)?.matches(native)?;
            report["retained"][i]["native_reversed"] = json!(reverse);
            let id = object_id(entity)?;
            ensure!(
                !before.geometry.contains_key(&id)
                    && after.geometry.remove(&id).is_some()
                    && after.construction.remove(&id) == Some(false),
                "Invalid retained geometry"
            );
            if matches!(kind, Element::Arc | Element::EllipticalArc) {
                ensure!(
                    original
                        .obj("CenterSketchPoint")?
                        .same(&entity.obj("CenterSketchPoint")?)?,
                    "Lost shared arc center"
                );
            }
            let mut ordinal = None;
            for (j, item) in catalog.iter().enumerate() {
                if item.same(entity)? {
                    ordinal = Some(j + 1);
                    break;
                }
            }
            report["retained"][i]["index"] =
                json!(ordinal.context("New segment missing from sketch")?);
            for (h, end) in piece.ends.iter().zip([End::Start, End::End]) {
                let pt = entity.obj(ellipse::end_key(end, reverse))?;
                if let Some(expected) = shared(&original, &cutters, end, *h)? {
                    ensure!(pt.same(&expected)?, "Shared endpoint not preserved");
                } else {
                    let pid = object_id(&pt)?;
                    ensure!(
                        !before.points.contains_key(&pid) && after.points.remove(&pid).is_some(),
                        "Unexpected merged trim point"
                    );
                    after.geometry.remove(&pid);
                }
            }
        }
        // Native segment endpoint and center constraints are part of the
        // generated entity. Exclude only these exact pairs from the delta.
        let mut inherent = 0usize;
        for rule in items(s, "GeometricConstraints")? {
            let id = object_id(&rule)?;
            if before.constraints.contains_key(&id) || !after.constraints.contains_key(&id) {
                continue;
            }
            let concentric = match rule.int("Type")? {
                83900160 => false,
                83900672 => true,
                _ => continue,
            };
            let dispatch = if concentric {
                crate::com::Dispatch::ConcentricConstraint
            } else {
                crate::com::Dispatch::CoincidentConstraint
            };
            let c = rule.interface(dispatch)?;
            let (mut curve, mut point) = (c.obj("EntityOne")?, c.obj("EntityTwo")?);
            if curve.int("Type")? == 83896576 {
                std::mem::swap(&mut curve, &mut point);
            }
            if point.int("Type")? != 83896576 {
                continue;
            }
            for entity in &created {
                if !entity.same(&curve)? {
                    continue;
                }
                let valid = if concentric {
                    matches!(kind, Element::Arc | Element::EllipticalArc)
                        && point.same(&entity.obj("CenterSketchPoint")?)?
                } else {
                    point.same(&entity.obj("StartSketchPoint")?)?
                        || point.same(&entity.obj("EndSketchPoint")?)?
                };
                if valid {
                    after.coincident.remove(&id);
                    after.constraints.remove(&id);
                    inherent += 1;
                    break;
                }
            }
        }
        report["native_bindings"] = json!(inherent);
        before.verify(&after, None, false)?;
        report["coincidences_reused"] = json!(reused);
        report["constraints_preserved"] = json!(before.constraints.len());
        report["dimensions_preserved"] = json!(before.dimensions.len());
        report["relations_added"] = json!(links.iter().map(|b| b.method).collect::<Vec<_>>());
        Ok(
            json!({"sketch":s.text("Name")?,"constraint_status":status,"trim":report,"entities":s.obj("SketchEntities")?.int("Count")?}),
        )
    }
}
pub fn probe_trim(a: &Obj, p: TrimProbe) -> Result<Value> {
    p.edit.check()?;
    trial(
        a,
        &p.document_id,
        Some(&p.geometry_version),
        &p.sketch,
        |x, s| p.edit.run(x, s),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    fn circle(center: P2, radius_mm: f64) -> Guide {
        Guide::Circle { center, radius_mm }
    }
    fn line(start: P2, end: P2) -> Guide {
        Guide::Line { start, end }
    }
    fn near(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-6, "{a} vs {b}")
    }
    #[test]
    fn seam_and_circle_cutters() -> Result<()> {
        let curve = circle([0.; 2], 10.);
        for i in 0..120 {
            let angle = 0.079 * i as f64;
            let at = |a| rotate([0.; 2], [10., 0.], a);
            let other = circle(at(angle), 10.);
            for (p, len) in [(angle, TAU * 10. / 3.), (angle + TAU / 2., TAU * 20. / 3.)] {
                let out = TrimPlan {
                    curve,
                    boundaries: vec![other],
                    pick_mm: at(p),
                }
                .layout()?;
                near(out.report["removed_length_mm"].as_f64().unwrap(), len);
                near(out.kept[0].curve.length(), 10. * TAU - len);
                assert!(out.kept[0].ends.iter().all(Option::is_some));
            }
        }
        Ok(())
    }
    #[test]
    fn major_arc_in_both_directions() -> Result<()> {
        for ccw in [true, false] {
            let (start, end) = if ccw {
                ([10., 0.], [0., -10.])
            } else {
                ([0., -10.], [10., 0.])
            };
            let curve = Guide::Arc {
                center: [0.; 2],
                start,
                end,
                ccw,
            };
            let b = line([-5., -12.], [-5., 12.]);
            let out = TrimPlan {
                curve,
                boundaries: vec![b],
                pick_mm: [-10., 0.],
            }
            .layout()?;
            assert_eq!(out.kept.len(), 2);
            near(out.kept[usize::from(!ccw)].curve.length(), 10. * TAU / 3.);
            near(out.kept[usize::from(ccw)].curve.length(), 10. * TAU / 12.);
            near(
                out.report["removed_length_mm"].as_f64().unwrap(),
                10. * TAU / 3.,
            );
            for piece in out.kept {
                assert!(matches!(piece.curve,Guide::Arc{ccw:dir,..} if dir==ccw));
            }
        }
        Ok(())
    }
    #[test]
    fn clips_arc_and_keeps_outer_point() -> Result<()> {
        let cutter = Guide::Arc {
            center: [0.; 2],
            start: [0., -5.],
            end: [0., 5.],
            ccw: true,
        };
        let out = TrimPlan {
            curve: line([-10., 0.], [10., 0.]),
            boundaries: vec![cutter],
            pick_mm: [0., 0.],
        }
        .layout()?;
        assert_eq!(out.kept.len(), 1);
        let p = out.kept[0];
        near(p.curve.length(), 5.);
        assert!(p.ends[0].is_some() && p.ends[1].is_none());
        Ok(())
    }
    #[test]
    fn rejects_unstable_spans() {
        let c = circle([0.; 2], 10.);
        for b in [
            line([10., -1.], [10., 2.]),
            line([0., 0.], [20., 0.]),
            c,
            circle([0., 0.], 5.),
            circle([20., 0.], 10.),
        ] {
            assert!(
                TrimPlan {
                    curve: c,
                    boundaries: vec![b],
                    pick_mm: [0., 10.]
                }
                .layout()
                .is_err()
            );
        }
        for n in [0, 1, 65] {
            assert!(
                TrimPlan {
                    curve: line([0.; 2], [30., 0.]),
                    boundaries: vec![line([5., 0.], [8., 0.]); n],
                    pick_mm: [15., 0.]
                }
                .layout()
                .is_err()
            );
        }
    }
}
