//! Adjacent quarter arcs lose one independent line tangency. An explicit
//! horizontal/vertical alignment across the radial line replaces that
//! degree of freedom. Preserve exactly which points the alignment drives.
use super::*;

fn axis(points: [P2; 3], along: usize) -> Result<[bool; 3]> {
    let [a, p, b] = points;
    let across = 1 - along;
    let gaps = [
        p[along] - a[along],
        b[along] - p[along],
        b[along] - a[along],
    ];
    ensure!(
        (a[across] - p[across]).abs() < EPS
            && (b[across] - p[across]).abs() < EPS
            && gaps.iter().all(|v| v.is_finite() && v.abs() > EPS),
        "Tangent bends need distinct aligned centers and a shared radial joint"
    );
    Ok(gaps.map(|v| v > 0.))
}

fn check(old: [P2; 3], target: [P2; 3], along: usize) -> Result<()> {
    // Preserve the center ordering even for internally tangent circles.
    ensure!(
        axis(old, along)? == axis(target, along)?,
        "Resizing tangent neighbors would cross centers or flip the joint"
    );
    Ok(())
}

pub(super) fn inspect(left: &mut Vertex, joint: &mut Vertex, right: &mut Vertex) -> Result<Value> {
    let points = [left, joint, right];
    let mut found = None;
    for (u, p) in points[..2].iter().enumerate() {
        let cs = p.point.obj("Constraints")?;
        for i in 1..=cs.int("Count")? {
            let item = cs.item(i)?;
            let (along, kind) = match item.int("Type")? {
                83902464 => (0, Dispatch::HorizontalAlignConstraint),
                83904256 => (1, Dispatch::VerticalAlignConstraint),
                _ => continue,
            };
            let rule = item.interface(kind)?;
            let a = rule.obj("PointOne")?;
            let b = rule.obj("PointTwo")?;
            let other = if a.same(&p.point)? {
                b
            } else {
                ensure!(
                    b.same(&p.point)?,
                    "Unrelated alignment in tangent bend chain"
                );
                a
            };
            // Check a pair once, from its lower index. Links to earlier
            // or later seams still need to match both vertex incidences.
            for (v, q) in points.iter().enumerate().skip(u + 1) {
                if other.same(&q.point)? {
                    ensure!(
                        found.is_none(),
                        "More than one alignment on a shared radial joint"
                    );
                    found = Some((along, u, v, rule.clone()));
                }
            }
        }
    }
    let (along, u, v, rule) = found
        .context("Align a shared arc endpoint with an adjacent center or align the two centers")?;
    let read = |i: usize| xy_mm(&points[i].point.obj("Geometry")?);
    check(
        [read(0)?, read(1)?, read(2)?],
        [
            xy_mm(&points[0].target)?,
            xy_mm(&points[1].target)?,
            xy_mm(&points[2].target)?,
        ],
        along,
    )?;
    for (i, point) in points.into_iter().enumerate() {
        if i == u || i == v {
            point.alignments.push(rule.clone());
        }
    }
    let link = match (u, v) {
        (0, 1) => "entry",
        (1, 2) => "exit",
        _ => "centers",
    };
    Ok(json!({"axis":if along==0 {"horizontal"} else {"vertical"},"link":link,"key":key(&rule)?}))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn tangent_join_preserves_orientation_and_center_order() {
        let along = |a, b, c| [[a, 1.], [b, 1.], [c, 1.]];
        let initial = along(0., 4., 8.);
        assert!(check(initial, along(-1., 6., 8.), 0).is_ok());
        for invalid in [
            along(0., 4., 4.),
            along(0., 4., 2.),
            along(2., 4., 2.),
            along(8., 4., 0.),
        ] {
            assert!(check(initial, invalid, 0).is_err());
        }
        let inside = along(-3., 0., -2.);
        assert!(check(inside, along(-4., 1., -3.), 0).is_ok());
        assert!(check(inside, along(-1., 0., -2.), 0).is_err());
        let down = [[3., 7.], [3., 5.], [3., 4.]];
        assert!(check(down, [[8., 7.], [8., 4.], [8., 1.]], 1).is_ok());
        assert!(check(down, [[8., 7.], [8., 4.], [8.1, 1.]], 1).is_err());
    }
}
