//! Group planar loops without inferring that a through hole is a missing disk.
use super::*;

pub(super) fn validate(
    expected: i32,
    groups: &[Vec<i32>],
    perimeter: f64,
    net_area: f64,
) -> Result<()> {
    ensure!(
        perimeter > 0. && perimeter <= 1e6,
        "Invalid perimeter bound"
    );
    ensure!(net_area > 0. && net_area <= 1e12, "Invalid area bound");
    ensure!(
        (1..=32).contains(&expected) && (1..=expected as usize).contains(&groups.len()),
        "Expected 1 to 32 loops and at least one patch"
    );
    let mut used = [false; 32];
    for group in groups {
        ensure!(!group.is_empty(), "Every patch needs an outer loop");
        for &id in group {
            ensure!(
                (1..=expected).contains(&id)
                    && !std::mem::replace(&mut used[id as usize - 1], true),
                "patch_loops must use each opening ID exactly once"
            );
        }
    }
    ensure!(
        used[..expected as usize].iter().all(|v| *v),
        "Missing opening in patch_loops"
    );
    Ok(())
}

pub(super) fn classify(rims: &[rim::Opening], report: &mut Value) -> Result<Vec<Vec<usize>>> {
    let groups = rim::regions(rims)?;
    let mut rows = Vec::with_capacity(groups.len());
    let mut ids = Vec::with_capacity(groups.len());
    let mut total = 0.;
    let area = |i: usize| -> Result<f64> {
        let a = rims.get(i).context("Unknown opening")?.report["area_mm2"]
            .as_f64()
            .context("Missing loop area")?;
        ensure!(a.is_finite() && a > 0., "Invalid loop area");
        Ok(a)
    };
    for (i, group) in groups.iter().enumerate() {
        let (&outer, holes) = group.split_first().context("Missing outer loop")?;
        let mut net = area(outer)?;
        for &hole in holes {
            net -= area(hole)?;
        }
        ensure!(net.is_finite() && net > 0., "Degenerate patch region");
        let members = group
            .iter()
            .map(|&id| i32::try_from(id + 1))
            .collect::<Result<Vec<_>, _>>()?;
        rows.push(json!({"id":i+1,"outer_id":members[0],"hole_ids":&members[1..],"area_mm2":net}));
        ids.push(members);
        total += net;
    }
    validate(i32::try_from(rims.len())?, &ids, 1e6, total)?;
    report["region_count"] = json!(rows.len());
    report["regions"] = Value::Array(rows);
    report["patch_loops"] = json!(ids);
    report["total_area_mm2"] = json!(total);
    Ok(groups)
}

pub(super) fn confirm(
    report: &Value,
    expected: i32,
    reviewed: &[Vec<i32>],
    max_area: f64,
) -> Result<()> {
    ensure!(
        report["opening_count"] == expected,
        "Opening count differs from expected_openings"
    );
    ensure!(
        report["patch_loops"] == json!(reviewed),
        "patch_loops differs from inventor_import_patch_regions. Review outer loops and holes again"
    );
    let total = report["total_area_mm2"]
        .as_f64()
        .context("Missing net area")?;
    ensure!(
        total <= max_area,
        "Net patch area {total} exceeds max_total_area_mm2"
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn disk(x: f64, r: f64) -> rim::Opening {
        rim::Opening {
            report: json!({"kind":"circle","normal":[0,0,1],"radius_mm":r,"center_mm":[x,0,5],"area_mm2":r*r*std::f64::consts::PI}),
            edges: vec![],
        }
    }
    #[test]
    fn subtract_only_direct_holes_and_keep_islands() -> Result<()> {
        let mut report = json!({"opening_count":5});
        let input = [
            disk(-5., 2.),
            disk(0., 10.),
            disk(-5., 1.),
            disk(5., 3.),
            disk(25., 5.),
        ];
        let result = classify(&input, &mut report)?;
        assert_eq!(result, vec![vec![1, 0, 3], vec![2], vec![4]]);
        assert_eq!(report["patch_loops"], json!([[2, 1, 4], [3], [5]]));
        assert_eq!(report["regions"][0]["hole_ids"], json!([1, 4]));
        let area = 113. * std::f64::consts::PI;
        assert!(close(report["total_area_mm2"].as_f64().unwrap(), area));
        let ids = [vec![2, 1, 4], vec![3], vec![5]];
        confirm(&report, 5, &ids, area + 0.001)?;
        assert!(confirm(&report, 4, &ids, area + 0.001).is_err());
        assert!(confirm(&report, 5, &ids, area - 0.001).is_err());
        for wrong in [
            [vec![1, 2, 4], vec![3], vec![5]],
            [vec![2, 1], vec![3], vec![5, 4]],
        ] {
            validate(5, &wrong, 100., 500.)?;
            assert!(confirm(&report, 5, &wrong, 500.).is_err());
        }
        Ok(())
    }
    #[test]
    fn exact_coverage_and_bounded_inputs() -> Result<()> {
        let valid = [vec![2, 1], vec![3]];
        validate(3, &valid, 40., 200.)?;
        validate(32, &[(1..=32).collect()], 1e6, 1e12)?;
        for groups in [
            vec![],
            vec![vec![1, 2, 3], vec![]],
            vec![vec![1], vec![2, 1]],
            vec![vec![1, 3]],
            vec![vec![0, 2, 3]],
            vec![vec![i32::MIN, 1, 2]],
            vec![vec![1, 2, 4]],
        ] {
            assert!(validate(3, &groups, 40., 200.).is_err());
        }
        for n in [-1, 0, 33, i32::MAX] {
            assert!(validate(n, &valid, 40., 200.).is_err());
        }
        for bad in [0., -1., 1e14, f64::NAN, f64::INFINITY] {
            assert!(validate(3, &valid, bad, 200.).is_err());
            assert!(validate(3, &valid, 40., bad).is_err());
        }
        Ok(())
    }
}
