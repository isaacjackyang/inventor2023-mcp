//! Predict the edge inventory of each original face after a partial knit.
//! Transient keys are used only within one unchanged native source body.
use super::*;

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Cut {
    base: usize,
    edge: i32,
    points_mm: Vec<P3>,
    midpoints_mm: Option<Vec<P3>>,
}

type Plan = BTreeMap<i32, (Vec<P3>, Option<Vec<P3>>)>;

pub(super) fn by_base(cuts: &Value, count: usize) -> Result<Vec<Plan>> {
    ensure!(
        (1..=64).contains(&count),
        "Missing or excessive source sheets"
    );
    ensure!(
        cuts.as_array().is_some_and(|a| a.len() <= 512
            && a.iter()
                .all(|row| row.is_object() && row.get("midpoints_mm").is_none_or(Value::is_array))),
        "Expected at most 512 split source edges"
    );
    let rows: Vec<Cut> = serde::Deserialize::deserialize(cuts)?;
    let mut by_base = vec![Plan::new(); count];
    let mut budget = 512;
    for row in rows {
        ensure!(
            (1..=count).contains(&row.base) && (1..=20000).contains(&row.edge),
            "Invalid split source address"
        );
        let n = row.points_mm.len();
        ensure!(
            (3..=budget + 1).contains(&n),
            "Invalid total number of split edge pieces"
        );
        budget -= n - 1;
        if let Some(mids) = &row.midpoints_mm {
            ensure!(mids.len() == n - 1, "Each arc piece needs one midpoint");
        }
        ensure!(
            by_base[row.base - 1]
                .insert(row.edge, (row.points_mm, row.midpoints_mm))
                .is_none(),
            "Repeated split source edge"
        );
    }
    Ok(by_base)
}

// A native LineSegment's edge_samples(2) evaluates its two parameter
// endpoints and midpoint. Share the native stamp's grid and reversal rule.
pub(super) fn line_stamp([a, b]: [P3; 2], grid: fn(f64) -> i64) -> Result<EdgeStamp> {
    check::coord(a)?;
    check::coord(b)?;
    ensure!(distance(a, b) > EPS, "Collapsed split segment");
    let middle = std::array::from_fn(|i| (a[i] + b[i]) * 0.5);
    Ok(sample_stamp(5123, [a, middle, b], grid))
}

fn subdivision([a, b]: [P3; 2], points: &[P3]) -> Result<Vec<EdgeStamp>> {
    check::coord(a)?;
    check::coord(b)?;
    ensure!(points.len() >= 3, "A split must have an interior point");
    ensure!(
        distance(a, points[0]) <= EPS && distance(b, points[points.len() - 1]) <= EPS,
        "Split endpoints differ from the source edge"
    );
    let axis = unit(sub(b, a))?;
    let mut previous = a;
    let mut offset = 0.;
    let mut result = Vec::with_capacity(points.len() - 1);
    for &p in &points[1..points.len() - 1] {
        check::coord(p)?;
        let along = dot(sub(p, a), axis);
        let projected = std::array::from_fn(|i| a[i] + axis[i] * along);
        ensure!(
            along - offset > EPS && distance(projected, p) <= EPS,
            "Split points must progress along the original straight edge"
        );
        result.push(line_stamp([previous, p], quantize)?);
        previous = p;
        offset = along;
    }
    ensure!(
        distance(a, b) - offset > EPS,
        "Split reaches or passes the end of the source edge"
    );
    result.push(line_stamp([previous, b], quantize)?);
    Ok(result)
}

#[derive(Default)]
pub(super) struct Cuts(BTreeMap<i32, Option<Vec<EdgeStamp>>>);

impl Cuts {
    pub(super) fn read(body: &Obj, planned: Plan) -> Result<Self> {
        let mut cuts = Self::default();
        if planned.is_empty() {
            return Ok(cuts);
        }
        let edges = body.obj("Edges")?;
        let count = edges.int("Count")?;
        for (index, (points, midpoints)) in planned {
            ensure!(index <= count, "Missing split edge");
            let edge = edges.item(index)?;
            ensure!(
                edge.obj("EdgeUses")?.int("Count")? == 1 && edge.obj("Faces")?.int("Count")? == 1,
                "Only free sheet edges can be split"
            );
            let stamps = match (edge.int("GeometryType")?, midpoints) {
                (5122 | 5123, None) => {
                    let endpoint = |name| xyz(&edge.obj(name)?.obj("Point")?);
                    subdivision([endpoint("StartVertex")?, endpoint("StopVertex")?], &points)?
                }
                (kind @ (5124 | 5125), Some(mids)) => arcs::subdivide(&edge, kind, &points, &mids)?,
                _ => bail!("Split geometry must match the original line, circle or arc"),
            };
            let key = edge.int("TransientKey")?;
            ensure!(
                cuts.0.insert(key, Some(stamps)).is_none(),
                "Ambiguous split edge key"
            );
        }
        Ok(cuts)
    }

    // Retain consumed keys to catch a source edge appearing on a second face.
    fn take(&mut self, key: i32) -> Result<Option<Vec<EdgeStamp>>> {
        match self.0.get_mut(&key) {
            Some(slot) => Ok(Some(
                slot.take().context("Repeated split edge on source faces")?,
            )),
            None => Ok(None),
        }
    }

    pub(super) fn stamps(&mut self, edges: &Obj) -> Result<Vec<EdgeStamp>> {
        let mut out = Vec::new();
        for i in 1..=edges.int("Count")? {
            let edge = edges.item(i)?;
            if !self.0.is_empty()
                && let Some(pieces) = self.take(edge.int("TransientKey")?)?
            {
                out.extend(pieces);
            } else {
                out.push(edge_stamp(&edge, quantize)?);
            }
        }
        Ok(out)
    }

    pub(super) fn finish(self) -> Result<()> {
        ensure!(
            self.0.values().all(Option::is_none),
            "A split edge was not found on its source face"
        );
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn directed_oblique_line_expands_to_native_endpoint_and_midpoint_samples() -> Result<()> {
        let [a, p, q, b] = [[6., -3., 7.], [4., -2., 4.], [0., 0., -2.], [-2., 1., -5.]];
        let predicted = subdivision([a, b], &[a, p, q, b])?;
        let actual = vec![
            sample_stamp(5123, [p, [5., -2.5, 5.5], a], quantize),
            sample_stamp(5123, [q, [2., -1., 1.], p], quantize),
            sample_stamp(5123, [b, [-1., 0.5, -3.5], q], quantize),
        ];
        assert_eq!(predicted, actual);
        let mut reversed = subdivision([b, a], &[b, q, p, a])?;
        reversed.reverse();
        assert_eq!(predicted, reversed);
        Ok(())
    }

    #[test]
    fn reject_missing_swapped_off_line_or_collapsed_vertices() {
        let [a, p, q, b] = [[0., 0., 0.], [3., 0., 0.], [7., 0., 0.], [10., 0., 0.]];
        for invalid in [
            vec![],
            vec![a, b],
            vec![b, p, a],
            vec![p, q, b],
            vec![a, p, q],
            vec![a, q, p, b],
            vec![a, p, p, b],
            vec![a, [EPS, 0., 0.], b],
            vec![a, [10. - EPS / 2., 0., 0.], b],
            vec![a, [11., 0., 0.], b],
            vec![a, [3., 2. * EPS, 0.], b],
            vec![a, [f64::NAN, 0., 0.], b],
        ] {
            assert!(subdivision([a, b], &invalid).is_err(), "{invalid:?}");
        }
        assert!(line_stamp([a, a], quantize).is_err());
        assert!(line_stamp([a, [f64::INFINITY, 0., 0.]], quantize).is_err());
    }

    #[test]
    fn split_addresses_are_one_based_and_unique_within_each_base() -> Result<()> {
        let cut =
            |base, edge| json!({"base":base,"edge":edge,"points_mm":[[1,2,3],[2,3,4],[3,4,5]]});
        let rows = by_base(&json!([cut(2, 1), cut(1, 1), cut(1, 3)]), 2)?;
        assert_eq!(rows[0].len(), 2);
        assert_eq!(rows[1].len(), 1);
        for bad in [
            json!([cut(0, 1)]),
            json!([cut(3, 1)]),
            json!([cut(1, 0)]),
            json!([cut(1, -1)]),
            json!([cut(1, 1), cut(1, 1)]),
            json!([{"base":1,"points_mm":[]}]),
            json!([cut(1, 1), null]),
        ] {
            assert!(by_base(&bad, 2).is_err());
        }
        Ok(())
    }

    #[test]
    fn arc_cut_requires_one_midpoint_for_every_segment() -> Result<()> {
        let mut cut = json!({"base":1,"edge":1,"points_mm":[[1,0,0],[-1,0,0],[1,0,0]],
            "midpoints_mm":[[0,1,0],[0,-1,0]]});
        let plan = by_base(&json!([cut]), 1)?;
        assert_eq!(plan[0][&1].1.as_ref().unwrap().len(), 2);
        for invalid in [
            json!(null),
            json!([]),
            json!([[0, 1, 0]]),
            json!([[0, 1, 0], [0, -1, 0], [0, 0, 0]]),
        ] {
            cut["midpoints_mm"] = invalid;
            assert!(by_base(&json!([cut]), 1).is_err());
        }
        Ok(())
    }

    #[test]
    fn consume_each_requested_transient_key_on_exactly_one_face() -> Result<()> {
        let plan = || Cuts(BTreeMap::from([(42, Some(vec![])), (97, Some(vec![]))]));
        let mut cuts = plan();
        assert!(cuts.take(5)?.is_none());
        assert!(cuts.take(42)?.is_some());
        assert!(cuts.take(42).is_err());
        assert!(cuts.finish().is_err());
        let mut complete = plan();
        assert!(complete.take(97)?.is_some());
        assert!(complete.take(42)?.is_some());
        complete.finish()
    }

    #[test]
    fn fine_free_piece_digest_catches_shift_loss_and_multiplicity() -> Result<()> {
        let [a, p, b] = [[0., 0., 0.], [4., 0., 0.], [10., 0., 0.]];
        let moved = [4. + EPS / 2., 0., 0.];
        let roundoff = [4. + 1e-9, 0., 0.];
        assert_eq!(
            line_stamp([a, p], quantize)?,
            line_stamp([a, moved], quantize)?
        );
        let expected = split_boundary(&[], &[[a, p], [p, b]], &[])?;
        assert_eq!(
            expected,
            split_boundary(&[], &[[b, roundoff], [roundoff, a]], &[])?
        );
        for wrong in [
            vec![[a, b]],
            vec![[a, p]],
            vec![[a, p], [a, p]],
            vec![[a, moved], [moved, b]],
        ] {
            assert_ne!(expected, split_boundary(&[], &wrong, &[])?);
        }
        assert_eq!(
            split_boundary(&[], &[], &[])?,
            unpaired(std::iter::empty())?
        );
        Ok(())
    }
}
