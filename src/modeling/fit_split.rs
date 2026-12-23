//! Split and trim open or closed fitted sketch splines. Keep the complete original as
//! construction geometry and reuse its point objects, including at joins.
use super::*;
mod bounds;
mod contacts;
pub use contacts::*;
pub use native::driver::*;
pub use native::pivot::*;
pub use native::refresh::*;
mod handles;
pub(super) use handles::normalize as normalize_handles;
pub use handles::*;
pub(super) use native::{read_handles, verify_handles, write_handle};
mod native;
mod rebind;
pub use rebind::*;
mod stations;
use bounds::Basis;
pub use native::{inspect_fit_spline, probe_fit_handles, probe_fit_insert, probe_fit_split};
use select::{distance, dot, norm};
pub use stations::*;
use stations::{Expansion, check_stations};

request!(FitSource{
    spatial:bool,
    /// Close the loop without repeating the first point in points_mm.
    #[serde(default)]
    closed:bool,
    /// Ordered distinct fit points in sketch coordinates (2D) or part coordinates (3D), mm.
    points_mm:Vec<Vec<f64>>,
    #[serde(default)]
    method:FitMethod,
    #[serde(default)]
    handles:Vec<FitHandle>
});
request!(#[derive(serde::Serialize)] Division{
    /// Increasing 1-based fit point indices. Open: 1-32 interior cuts. Closed: 2-32 cuts including optional seam, first piece starts at the first cut.
    #[serde(default)]
    cuts:Vec<usize>,
    /// Optional new cut points inside original fit intervals. Ordered by curve position before numbering pieces.
    #[serde(default)]
    stations:Vec<FitStation>,
    /// Retain these 1-based pieces in curve order. Omit to retain every piece.
    keep:Option<Vec<i32>>,
    /// Maximum permitted distance under piecewise linear correspondence of fit parameters, mm.
    max_deviation_mm:f64,
    /// Optional limit on the angle between tangents at a retained join.
    max_turn_deg:Option<f64>
});
request!(FitSplitPlan {
    source: FitSource,
    division: Division
});
request!(ReadFitSpline {
    document_id: String,
    sketch: String,
    spatial: bool,
    index: i32
});
request!(FitSplit{
    sketch:String,spatial:bool,index:i32,
    /// Must match the inspected source. Defaults to open.
    #[serde(default)]
    closed:bool,
    division:Division,
    /// Required for a curve not created earlier in this build.
    fingerprint:Option<String>
});
request!(ProbeFitSplit{document_id:String,geometry_version:Option<String>,edit:FitSplit});

#[derive(Clone, Copy)]
struct Piece {
    id: i32,
    first: usize,
    last: usize,
    keep: bool,
}
/// A segment can cross the seam once. Store its end unwrapped for
/// indexing parameter intervals, and map to actual point IDs only on access.
impl Piece {
    fn indices(self, n: usize) -> impl Iterator<Item = usize> {
        (self.first..=self.last).map(move |i| i % n)
    }
    fn select<T: Clone>(self, points: &[T]) -> Vec<T> {
        self.indices(points.len())
            .map(|i| points[i].clone())
            .collect()
    }
}
#[derive(Clone, Copy)]
pub(super) struct FitLayout {
    pub(super) count: usize,
    pub(super) closed: bool,
}
impl Division {
    fn parts(&self, n: usize, closed: bool) -> Result<Vec<Piece>> {
        ensure!(
            (if closed { 3 } else { 2 }..=64).contains(&n),
            "Use 2-64 fit points, at least 3 on a loop"
        );
        check_stations(&self.stations, n, closed)?;
        let total = self.cuts.len() + self.stations.len();
        let (min, range) = if closed { (2, 1..=n) } else { (1, 2..=n - 1) };
        ensure!(
            (min..=32).contains(&total)
                && self.cuts.iter().all(|i| range.contains(i))
                && self.cuts.windows(2).all(|w| w[0] < w[1]),
            "Use increasing fit indices. Closed: 2-32 cuts. Open: 1-32 interior cuts"
        );
        let mut limits = Vec::new();
        if !closed {
            limits.push(0)
        }
        let mut next = 0;
        for i in 1..=n {
            if self.cuts.contains(&i) {
                limits.push(next);
            }
            next += 1;
            for _ in self.stations.iter().filter(|s| s.after == i) {
                limits.push(next);
                next += 1;
            }
        }
        limits.push(if closed { next + limits[0] } else { next - 1 });
        ensure!(
            (1e-7..=1e6).contains(&self.max_deviation_mm)
                && self.max_turn_deg.is_none_or(|v| (0.0..=180.).contains(&v)),
            "Use a positive deviation limit of at least 1e-7 mm and an angle in [0,180]"
        );
        if let Some(ids) = &self.keep {
            check::indices(ids)?;
            ensure!(
                ids.iter().all(|&i| (i as usize) < limits.len()),
                "Unknown fit piece"
            );
        }
        Ok(limits
            .windows(2)
            .enumerate()
            .map(|(k, w)| {
                let id = k as i32 + 1;
                Piece {
                    id,
                    first: w[0],
                    last: w[1],
                    keep: self.keep.as_ref().is_none_or(|ids| ids.contains(&id)),
                }
            })
            .collect())
    }
}
type LayoutSlot<'a> = (FitLayout, &'a mut Vec<Option<FitLayout>>);
fn target_slot<'a>(
    s: &'a mut check::Symbols,
    group: &'static str,
    name: &str,
    index: i32,
    closed: bool,
    fingerprint: &Option<String>,
) -> Result<Option<LayoutSlot<'a>>> {
    check::index(index)?;
    s.needs(group, name)?;
    if let Some(fp) = fingerprint {
        ensure!(
            fp.len() == 64 && fp.bytes().all(|b| b.is_ascii_hexdigit()),
            "Invalid fit spline fingerprint"
        );
    }
    if let Some(counts) = s.fit_counts.get_mut(&(group, name.to_lowercase())) {
        let layout = counts
            .get(index as usize - 1)
            .context("No fit spline at this index")?
            .context("Cannot edit a construction fit spline")?;
        ensure!(layout.closed == closed, "Fit spline closure mismatch");
        Ok(Some((layout, counts)))
    } else {
        ensure!(
            fingerprint.is_some(),
            "Inspect the existing fit spline and provide its fingerprint"
        );
        Ok(None)
    }
}
impl FitSplit {
    pub(super) fn group(&self) -> &'static str {
        if self.spatial { "path" } else { "sketch" }
    }
    pub(super) fn validate(&self, s: &mut check::Symbols) -> Result<()> {
        if let Some((layout, counts)) = target_slot(
            s,
            self.group(),
            &self.sketch,
            self.index,
            self.closed,
            &self.fingerprint,
        )? {
            counts[self.index as usize - 1] = None;
            let parts = self.division.parts(layout.count, self.closed)?;
            ensure!(
                parts
                    .iter()
                    .filter(|p| p.keep)
                    .all(|p| p.last - p.first < 64),
                "Retained segment exceeds 64 fit points"
            );
            counts.extend(parts.iter().filter(|p| p.keep).map(|p| {
                Some(FitLayout {
                    count: p.last + 1 - p.first,
                    closed: false,
                })
            }));
        } else {
            self.division.parts(64, self.closed)?;
        }
        s.budget += 64 + 4 * (self.division.cuts.len() + self.division.stations.len());
        Ok(())
    }
}

fn validate_points(points: &[P3], closed: bool) -> Result<()> {
    ensure!(
        (if closed { 3 } else { 2 }..=64).contains(&points.len()),
        "Use 2-64 fit points, at least 3 on a loop"
    );
    for (i, &p) in points.iter().enumerate() {
        check::coord(p)?;
        ensure!(
            points[..i].iter().all(|&q| distance(p, q) > 1e-5),
            "Repeated or indistinguishable fit point {}",
            i + 1
        );
    }
    Ok(())
}

struct Measured {
    handles: Vec<FitHandle>,
    tangent_check: Value,
    basis: Basis,
    length: bounds::ArcBounds,
    intervals: Vec<bounds::ArcBounds>,
    native_length: f64,
    closed: bool,
}
impl Measured {
    fn read(
        g: &Obj,
        spatial: bool,
        points: &[P3],
        closed: bool,
        handles: Vec<FitHandle>,
    ) -> Result<Self> {
        let mut interpolation = points.to_vec();
        if closed {
            interpolation.push(points[0])
        }
        let basis = Basis::read(g, spatial, &interpolation, closed)?;
        let eval = g.obj("Evaluator")?;
        let range = eval.out_numbers::<2>("GetParamExtents")?;
        let native_length = eval.length_mm(range[0], range[1])?;
        ensure!(
            native_length.is_finite() && native_length > 0.,
            "Invalid native length"
        );
        let intervals = basis.lengths()?;
        let length = intervals.iter().copied().sum::<bounds::ArcBounds>();
        ensure!(
            length.lower > 1e-6 && length.upper.is_finite(),
            "Degenerate fit curve"
        );
        let tangent_check = basis.verify_handles(&handles, closed)?;
        Ok(Self {
            handles,
            tangent_check,
            basis,
            length,
            intervals,
            native_length,
            closed,
        })
    }
    fn interval(&self, p: Piece) -> Result<bounds::ArcBounds> {
        let n = self.intervals.len();
        ensure!(self.closed || p.last <= n, "Unexpected wrap on open curve");
        let len = (p.first..p.last)
            .map(|i| self.intervals[i % n])
            .sum::<bounds::ArcBounds>();
        ensure!(len.lower > 1e-6, "Degenerate fit interval");
        Ok(len)
    }
    fn describe(&self) -> Value {
        json!({"closed":self.closed,"handles":self.handles,"tangent_check":self.tangent_check,"length_mm":self.length.value(),
        "length_lower_mm":self.length.lower,"length_upper_mm":self.length.upper,
        "native_length_mm":self.native_length,"native_length_delta_mm":self.native_length-self.length.value(),
        "basis":self.basis.data,"fit_fractions":self.basis.parameters})
    }
}
fn analyze(
    source: &Measured,
    division: &Division,
    expansion: &Expansion,
    mut make: impl FnMut(Piece) -> Result<Measured>,
) -> Result<Value> {
    let n = source.basis.parameters.len() - usize::from(source.closed);
    let parts = division.parts(n - division.stations.len(), source.closed)?;
    let first_index = parts[0].first + 1;
    let mut segments = vec![];
    let mut joins = vec![];
    let mut last: Option<P3> = None;
    let mut original = 0.;
    let mut retained = 0.;
    let mut removed = 0.;
    let mut upper = 0f64;
    let mut turn = 0f64;
    let mut first_tangent = None;
    let mut join = |u: P3, v: P3, point: usize, ids: [i32; 2]| {
        let angle = norm(cage::cross(u, v)).atan2(dot(u, v)).to_degrees();
        turn = turn.max(angle);
        joins.push(json!({"fit_point":point,"pieces":ids,"turn_deg":angle}));
    };
    for part in parts {
        let len = source.interval(part)?;
        let mut row = json!({"piece":part.id,"retained":part.keep,"fit_points":[part.first+1,part.last%n+1],"point_indices":part.indices(n).map(|i|i+1).collect::<Vec<_>>(),"crosses_seam":part.last>=n,"original_length_mm":len.value(),"original_length_lower_mm":len.lower,"original_length_upper_mm":len.upper});
        if part.keep {
            let result = make(part).with_context(|| format!("Retained fit piece {}", part.id))?;
            let deviation =
                source
                    .basis
                    .compare(&result.basis, part.first, division.max_deviation_mm)?;
            upper = upper.max(deviation.upper);
            row["deviation_lower_mm"] = json!(deviation.lower);
            row["deviation_upper_mm"] = json!(deviation.upper);
            row["result"] = result.describe();
            if source.closed && part.id == 1 {
                first_tangent = Some(result.basis.tangent(false)?);
            }
            if let Some(u) = last {
                join(
                    u,
                    result.basis.tangent(false)?,
                    part.first + 1,
                    [part.id - 1, part.id],
                );
            }
            last = Some(result.basis.tangent(true)?);
            original += len.value();
            retained += result.length.value();
        } else {
            removed += len.value();
            last = None;
        }
        segments.push(row);
    }
    if let (Some(end), Some(start)) = (last, first_tangent) {
        join(end, start, first_index, [segments.len() as i32, 1]);
    }
    Ok(
        json!({"original":expansion.original,"expanded":expansion.describe(source),"pieces":segments,"joins":joins,"kept_original_mm":original,
        "removed_original_mm":removed,"retained_length_mm":retained,"length_delta_mm":retained-original,
        "max_deviation_upper_mm":upper,"max_turn_deg":turn,"within_limits":upper<=division.max_deviation_mm && division.max_turn_deg.is_none_or(|v|turn<=v),
        "scope":"Bezier bounds on matched fit-point intervals. Refit can change curvature. Only retained neighbors contribute to turn."}),
    )
}

impl FitSource {
    fn points(&self) -> Result<Vec<P3>> {
        let spatial = self.spatial;
        let points = self
            .points_mm
            .iter()
            .map(|p| -> Result<P3> {
                ensure!(
                    p.len() == if spatial { 3 } else { 2 },
                    "Wrong fit point dimension"
                );
                Ok([p[0], p[1], if spatial { p[2] } else { 0. }])
            })
            .collect::<Result<Vec<_>>>()?;
        validate_points(&points, self.closed)?;
        Ok(points)
    }
    fn fit(
        &self,
        tg: &Obj,
        points: &[P3],
        closed: bool,
        handles: Vec<FitHandle>,
    ) -> Result<Measured> {
        let spatial = self.spatial;
        let handles = handles::normalize(handles, points.len(), spatial, self.method)?;
        let def = tg.make(
            if spatial {
                "CreateBSplineCurveDefinition"
            } else {
                "CreateBSplineCurve2dDefinition"
            },
            vec![],
        )?;
        def.set("FitMethod", self.method.code())?;
        for (i, &[x, y, z]) in points
            .iter()
            .chain(closed.then_some(&points[0]))
            .enumerate()
        {
            let mut args = vec![(x / 10.).into(), (y / 10.).into()];
            if spatial {
                args.push((z / 10.).into())
            }
            let pt = tg.make(
                if spatial {
                    "CreatePoint"
                } else {
                    "CreatePoint2d"
                },
                args,
            )?;
            let (weight, tangent) =
                if let Some(h) = handles.iter().find(|h| h.point == i % points.len() + 1) {
                    (h.weight, h.vector(tg)?.as_arg())
                } else {
                    (1., crate::com::missing())
                };
            def.call("AddPoint", vec![pt.as_arg(), weight.into(), tangent])?;
        }
        let g = tg.make(
            if spatial {
                "CreateFittedBSplineCurve"
            } else {
                "CreateFittedBSplineCurve2d"
            },
            vec![def.as_arg()],
        )?;
        Measured::read(&g, spatial, points, closed, handles)
    }
}

pub fn fit_split_plan(p: FitSplitPlan) -> Result<Value> {
    let points = p.source.points()?;
    let parts = p.division.parts(points.len(), p.source.closed)?;
    ensure!(
        parts
            .iter()
            .filter(|p| p.keep)
            .all(|p| p.last - p.first < 64),
        "Retained segment exceeds 64 fit points"
    );
    let app = Obj::apprentice()?;
    let tg = app.obj("TransientGeometry")?;
    let mut source = p
        .source
        .fit(&tg, &points, p.source.closed, p.source.handles.clone())?;
    let expansion =
        Expansion::resolve(&mut source, &points, p.source.spatial, &p.division.stations)?;
    analyze(&source, &p.division, &expansion, |r| {
        p.source.fit(
            &tg,
            &r.select(&expansion.points),
            false,
            r.handles(&source, &expansion),
        )
    })
}

pub(super) fn check_handle_geometry(
    curve: &Obj,
    points: &[Obj],
    spatial: bool,
    closed: bool,
    handles: &[FitHandle],
) -> Result<()> {
    let mut coords = points
        .iter()
        .map(|p| sketch_guard::point(p, spatial))
        .collect::<Result<Vec<_>>>()?;
    if closed {
        coords.push(coords[0]);
    }
    let basis = Basis::read(&curve.obj("Geometry")?, spatial, &coords, closed)?;
    basis.verify_handles(handles, closed)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn every_loop_edge_is_tiled_once() {
        for n in 3..=64 {
            for first in 1..n {
                for last in first + 1..=n {
                    let division = Division {
                        cuts: vec![first, last],
                        stations: vec![],
                        keep: None,
                        max_deviation_mm: 1.,
                        max_turn_deg: None,
                    };
                    let parts = division.parts(n, true).unwrap();
                    let mut edges = vec![0; n];
                    for p in parts {
                        let ids = p.indices(n).collect::<Vec<_>>();
                        assert!(ids.len() >= 2 && ids.len() <= n);
                        for pair in ids.windows(2) {
                            assert_eq!((pair[0] + 1) % n, pair[1]);
                            edges[pair[0]] += 1;
                        }
                    }
                    assert_eq!(edges, vec![1; n]);
                }
            }
        }
    }
}
