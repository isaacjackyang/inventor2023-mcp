//! Join clamped 3D NURBS into a single fixed sketch spline. Work in
//! homogeneous coordinates at each seam, never fit a sampled polyline.
use super::*;

fn velocity(curve: &Curve<3>, start: bool) -> P3 {
    let n = curve.poles.len();
    let k = curve.order;
    let (i, j, dt, w) = if start {
        (
            0,
            1,
            curve.knots[k] - curve.knots[k - 1],
            curve.weights[1] / curve.weights[0],
        )
    } else {
        (
            n - 2,
            n - 1,
            curve.knots[n] - curve.knots[n - 1],
            curve.weights[n - 2] / curve.weights[n - 1],
        )
    };
    std::array::from_fn(|d| (curve.poles[j][d] - curve.poles[i][d]) * w * (k - 1) as f64 / dt)
}

fn merge(parts: &[Curve<3>]) -> Result<(Curve<3>, Vec<f64>)> {
    ensure!((2..=64).contains(&parts.len()), "Join 2-64 spatial splines");
    let k = parts[0].order;
    let mut pts = Vec::<P3>::new();
    let mut weights = Vec::<f64>::new();
    let mut knots = vec![0.; k];
    let mut breaks = vec![0.];
    let mut end = 0.;
    let mut prev = [0.; 3];
    for (i, part) in parts.iter().enumerate() {
        ensure!(
            !part.periodic && part.order == k && part.poles.len() + pts.len() <= 4096,
            "Use open splines of the same order within 4096 poles"
        );
        let (lo, hi) = part.domain();
        let mut scale = 1. / (hi - lo);
        let mut w = 1.;
        if i > 0 {
            ensure!(
                distance(*pts.last().unwrap(), part.poles[0]) <= 1e-8,
                "Gap before spline {}",
                i + 1
            );
            let next = velocity(part, true);
            ensure!(norm(next) > 0. && norm(prev) > 0., "Zero tangent at seam");
            scale = norm(next) / norm(prev);
            ensure!(
                scale.is_finite()
                    && scale > 0.
                    && distance(prev.map(|v| v / norm(prev)), next.map(|v| v / norm(next))) <= 1e-7,
                "Non-tangent or reversed spline {}",
                i + 1
            );
            w = weights.last().unwrap() / part.weights[0];
            knots.extend(std::iter::repeat_n(end, k - 1));
        }
        let skip = usize::from(i != 0);
        pts.extend_from_slice(&part.poles[skip..]);
        weights.extend(part.weights[skip..].iter().map(|v| v * w));
        knots.extend(
            part.knots[k..part.poles.len()]
                .iter()
                .map(|t| end + (t - lo) * scale),
        );
        let width = (hi - lo) * scale;
        ensure!(
            width.is_finite() && width > 1e-10 && end + width > end,
            "Unstable spline intervals"
        );
        end += width;
        breaks.push(end);
        prev = velocity(part, false).map(|v| v / scale);
    }
    knots.extend(std::iter::repeat_n(end, k));
    let mut joined = Curve::expand(k as i32, &pts, &knots, Some(&weights), false)?;
    // Remove a seam knot only when re-insertion bounds displacement.
    // This recovers one cubic from two exact de Casteljau subdivisions.
    for &t in &breaks[1..parts.len()] {
        while let Some(index) = joined.knots.iter().position(|v| *v == t) {
            let Ok((smaller, _)) = joined.reduced(index + 1, 1e-9) else {
                break;
            };
            joined = smaller;
        }
    }
    for (i, part) in parts.iter().enumerate() {
        let (lo, hi) = part.domain();
        for j in 0..=16 {
            let f = j as f64 / 16.;
            let a = part.value(lo + (hi - lo) * f)?;
            let b = joined.value(breaks[i] + (breaks[i + 1] - breaks[i]) * f)?;
            ensure!(
                distance(a, b) <= 1e-6,
                "Joined spline differs at source {}",
                i + 1
            );
        }
    }
    Ok((joined, breaks))
}

pub(in crate::modeling) fn join_splines(sources: &[Obj]) -> Result<(Nurbs3d, Value)> {
    let mut curves = vec![];
    let mut length = 0.;
    for entity in sources {
        let g = entity.obj("Geometry")?;
        let data = g.spline_data()?;
        ensure!(!data.closed && !data.periodic, "Select open 3D splines");
        let source = control_knots::compact::<3>(&data)?;
        let checked = source.audit(&g, &[], false)?;
        length += checked["length_mm"]
            .as_f64()
            .context("Missing spline length")?;
        curves.push(source);
    }
    let (result, breaks) = merge(&curves)?;
    let count = result.poles.len();
    let weights = result
        .weights
        .iter()
        .any(|v| *v != 1.)
        .then_some(result.weights);
    let n = Nurbs3d {
        order: result.order as i32,
        poles_mm: result.poles,
        knots: result.knots,
        weights,
        periodic: Some(false),
        require_native_periodic: None,
    };
    Ok((
        n,
        json!({"segments":curves.len(),"source_length_mm":length,"parameters":breaks,
        "poles":count,"associative":false}),
    ))
}

/// Keep each polynomial or rational Bezier exact in a single cubic spline.
pub(in crate::modeling) fn combine_beziers(parts: &[([P3; 4], [f64; 4])]) -> Result<Nurbs3d> {
    let curves = parts
        .iter()
        .map(|(points, weights)| {
            Curve::expand(
                4,
                points,
                &[0., 0., 0., 0., 1., 1., 1., 1.],
                Some(weights),
                false,
            )
        })
        .collect::<Result<Vec<_>>>()?;
    let c = if curves.len() == 1 {
        curves.into_iter().next().unwrap()
    } else {
        merge(&curves)?.0
    };
    // Knot removal on a polynomial span can leave a few ULPs of
    // roundoff in the homogeneous coordinate. Preserve the input class.
    let rational = parts.iter().any(|(_, w)| w.iter().any(|&v| v != 1.));
    ensure!(
        rational || c.weights.iter().all(|w| (w - 1.).abs() < 1e-10),
        "Polynomial span acquired non-unit weights"
    );
    Ok(Nurbs3d {
        order: 4,
        poles_mm: c.poles,
        knots: c.knots,
        weights: rational.then_some(c.weights),
        periodic: Some(false),
        require_native_periodic: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn cubic(p: &[P3; 4], w: Option<&[f64]>) -> Curve<3> {
        Curve::expand(4, p, &[2., 2., 2., 2., 5., 5., 5., 5.], w, false).unwrap()
    }
    #[test]
    fn subdivision_rejoins_one_space_cubic() -> Result<()> {
        let a = cubic(
            &[[0., 0., 0.], [0., 0., 2.], [1., 0., 4.], [3., 1., 6.]],
            None,
        );
        let b = cubic(
            &[[3., 1., 6.], [5., 2., 8.], [8., 4., 10.], [12., 8., 12.]],
            None,
        );
        let (joined, u) = merge(&[a.clone(), b.clone()])?;
        assert_eq!(joined.poles.len(), 4);
        assert_eq!(u, vec![0., 1., 2.]);
        assert!(distance(joined.poles[2], [4., 0., 8.]) < 1e-8);
        let mut bad = b.clone();
        bad.poles[1][0] += 0.01;
        assert!(merge(&[a.clone(), bad]).is_err());
        let mut gap = b;
        gap.poles[0][0] += 1e-4;
        assert!(merge(&[a, gap]).is_err());
        Ok(())
    }
    #[test]
    fn rational_unequal_domains_preserve_shape() -> Result<()> {
        let a = cubic(
            &[[0., 0., 0.], [0., 0., 2.], [1., 0., 4.], [3., 1., 6.]],
            Some(&[1., 0.7, 1., 2.]),
        );
        let b = cubic(
            &[[3., 1., 6.], [7., 3., 10.], [9., -1., 11.], [13., 8., 13.]],
            Some(&[3., 2., 1., 2.]),
        );
        let (j, u) = merge(&[a.clone(), b.clone()])?;
        for n in 0..=200 {
            let f = n as f64 / 200.;
            for (i, c) in [&a, &b].iter().enumerate() {
                assert!(
                    distance(
                        j.value(u[i] + f * (u[i + 1] - u[i]))?,
                        c.value(2. + 3. * f)?
                    ) < 1e-7
                );
            }
        }
        Ok(())
    }
}
