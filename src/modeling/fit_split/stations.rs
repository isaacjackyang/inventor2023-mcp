//! Evaluate every new point against the same unedited basis. Expanded indices
//! are independent of the caller's order and may include the closing interval.
use super::bounds::ArcBounds;
use super::*;

request!(#[derive(serde::Serialize)] FitStation {
    /// 1-based original point preceding the new point. On a loop the final point precedes point 1.
    after:usize,
    /// Specify exactly one of parameter_fraction, length_fraction or distance_mm.
    parameter_fraction:Option<f64>,
    /// Fraction of the original arc length from after to its successor.
    length_fraction:Option<f64>,
    /// Millimeters along the original curve from after, strictly inside that interval.
    distance_mm:Option<f64>
});
request!(Insertion {
    stations:Vec<FitStation>,
    max_deviation_mm:f64
});
request!(FitInsertPlan {
    source: FitSource,
    insertion: Insertion
});
request!(FitInsert{
    sketch:String,spatial:bool,index:i32,
    #[serde(default)]
    closed:bool,
    insertion:Insertion,
    /// Required except for a source tracked within the same recipe.
    fingerprint:Option<String>
});
request!(ProbeFitInsert{document_id:String,geometry_version:Option<String>,edit:FitInsert});

pub(super) fn check_stations(stations: &[FitStation], n: usize, closed: bool) -> Result<()> {
    ensure!(stations.len() <= 32, "Use at most 32 stations");
    for (i, s) in stations.iter().enumerate() {
        ensure!(
            s.after > 0 && (s.after < n || closed && s.after == n),
            "No interval after fit point {}",
            s.after
        );
        let valid = match (s.parameter_fraction, s.length_fraction, s.distance_mm) {
            (Some(f), None, None) | (None, Some(f), None) => f > 0. && f < 1.,
            (None, None, Some(d)) => d.is_finite() && d > 0.,
            _ => false,
        };
        ensure!(
            valid,
            "Station {} requires one interior parameter_fraction, length_fraction or positive distance_mm",
            i + 1
        );
        ensure!(
            !stations[..i].iter().any(|t| t.after == s.after
                && t.parameter_fraction == s.parameter_fraction
                && t.distance_mm == s.distance_mm
                && t.length_fraction == s.length_fraction),
            "Repeated station"
        );
    }
    Ok(())
}

pub(super) struct Placed {
    pub(super) after: usize,
    pub(super) index: usize,
    pub(super) input: usize,
    parameter: f64,
    length: ArcBounds,
}
pub(super) struct Expansion {
    pub(super) original: Value,
    pub(super) points: Vec<P3>,
    pub(super) origins: Vec<Option<usize>>,
    pub(super) placed: Vec<Placed>,
    spatial: bool,
}
impl Expansion {
    pub(super) fn resolve(
        source: &mut Measured,
        points: &[P3],
        spatial: bool,
        stations: &[FitStation],
    ) -> Result<Self> {
        let n = points.len();
        check_stations(stations, n, source.closed)?;
        let mut plan = Self {
            original: source.describe(),
            points: Vec::new(),
            origins: Vec::new(),
            placed: Vec::new(),
            spatial,
        };
        let mut parameters = Vec::new();
        let mut budget = 8_000_000;
        for (i, &p) in points.iter().enumerate() {
            plan.points.push(p);
            plan.origins.push(Some(i));
            parameters.push(source.basis.parameters[i]);
            let mut group = Vec::new();
            for (j, s) in stations
                .iter()
                .enumerate()
                .filter(|(_, s)| s.after == i + 1)
            {
                let (parameter, length) = source
                    .basis
                    .station(s, source.intervals[i], &mut budget)
                    .with_context(|| format!("Station {}", j + 1))?;
                group.push(Placed {
                    after: i + 1,
                    index: 0,
                    input: j + 1,
                    parameter,
                    length,
                });
            }
            group.sort_by(|a, b| a.parameter.total_cmp(&b.parameter));
            for mut slot in group {
                let q = source.basis.at(slot.parameter);
                check::coord(q)?;
                ensure!(
                    points
                        .iter()
                        .chain(&plan.points)
                        .all(|&r| distance(r, q) > 1e-5),
                    "Station {} coincides with an existing or new point",
                    slot.input
                );
                slot.index = plan.points.len();
                parameters.push(slot.parameter);
                plan.points.push(q);
                plan.origins.push(None);
                plan.placed.push(slot);
            }
        }
        if source.closed {
            parameters.push(1.)
        }
        ensure!(
            parameters.windows(2).all(|p| p[0] < p[1]),
            "Indistinguishable station parameters"
        );
        if !stations.is_empty() {
            source.basis.parameters = parameters;
            source.intervals = source.basis.lengths()?;
        }
        Ok(plan)
    }
    pub(super) fn describe(&self, source: &Measured) -> Value {
        let dim = if self.spatial { 3 } else { 2 };
        json!({"points_mm":self.points.iter().map(|p|&p[..dim]).collect::<Vec<_>>(),
        "source_indices":self.origins.iter().map(|i|i.map(|k|k+1)).collect::<Vec<_>>(),
        "fit_fractions":source.basis.parameters,
        "stations":self.placed.iter().map(|p|json!({"input_index":p.input,"after":p.after,"index":p.index+1,
        "fraction":p.parameter,"distance_mm":p.length.value(),"distance_lower_mm":p.length.lower,"distance_upper_mm":p.length.upper,
        "point_mm":&self.points[p.index][..dim]})).collect::<Vec<_>>()})
    }
    pub(super) fn insertion(
        &self,
        source: &Measured,
        result: &Measured,
        limit: f64,
    ) -> Result<Value> {
        ensure!(
            source.closed == result.closed
                && source.basis.parameters.len() == result.basis.parameters.len(),
            "Unexpected insertion topology"
        );
        let d = source.basis.compare(&result.basis, 0, limit)?;
        Ok(
            json!({"original":self.original,"expanded":self.describe(source),"result":result.describe(),
        "length_delta_mm":result.length.value()-source.length.value(),"deviation_lower_mm":d.lower,"max_deviation_upper_mm":d.upper,
        "within_limits":d.upper<=limit}),
        )
    }
}
impl Insertion {
    pub(super) fn check(&self, n: Option<usize>, closed: bool) -> Result<()> {
        ensure!(
            !self.stations.is_empty() && n.is_none_or(|count| count + self.stations.len() <= 64),
            "Insert 1-32 points, at most 64 fit points after insertion"
        );
        ensure!(
            (1e-7..=1e6).contains(&self.max_deviation_mm),
            "Invalid insertion deviation limit"
        );
        check_stations(
            &self.stations,
            n.unwrap_or(64 - self.stations.len().min(32)),
            closed,
        )
    }
}
impl FitInsert {
    pub(in crate::modeling) fn group(&self) -> &'static str {
        if self.spatial { "path" } else { "sketch" }
    }
    pub(in crate::modeling) fn validate(&self, s: &mut check::Symbols) -> Result<()> {
        let slot = target_slot(
            s,
            self.group(),
            &self.sketch,
            self.index,
            self.closed,
            &self.fingerprint,
        )?;
        self.insertion
            .check(slot.as_ref().map(|(layout, _)| layout.count), self.closed)?;
        if let Some((layout, counts)) = slot {
            counts[self.index as usize - 1] = Some(FitLayout {
                count: layout.count + self.insertion.stations.len(),
                closed: self.closed,
            });
        }
        s.budget += 64 + 4 * self.insertion.stations.len();
        Ok(())
    }
}

pub fn fit_insert_plan(p: FitInsertPlan) -> Result<Value> {
    let points = p.source.points()?;
    p.insertion.check(Some(points.len()), p.source.closed)?;
    let app = Obj::apprentice()?;
    let tg = app.obj("TransientGeometry")?;
    let mut source = p
        .source
        .fit(&tg, &points, p.source.closed, p.source.handles.clone())?;
    let plan = Expansion::resolve(
        &mut source,
        &points,
        p.source.spatial,
        &p.insertion.stations,
    )?;
    let result = p.source.fit(
        &tg,
        &plan.points,
        p.source.closed,
        handles::remap(&source.handles, plan.origins.iter().copied()),
    )?;
    plan.insertion(&source, &result, p.insertion.max_deviation_mm)
}
