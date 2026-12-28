//! Split intersecting triangles into convex cells. Keep only cells across
//! which oriented material occupancy changes. Reject an ambiguous or open result.
use super::*;
mod review;

fn bisect(cells: &mut Vec<Vec<P3>>, p: P3, n: P3) -> Result<()> {
    let signed = |q: P3| dot(sub(q, p), n);
    let mut next = vec![];
    for cell in cells.drain(..) {
        if !cell.iter().any(|&q| signed(q) > EPS) || !cell.iter().any(|&q| signed(q) < -EPS) {
            next.push(cell);
            continue;
        }
        let mut plus = vec![];
        let mut minus = vec![];
        for (&a, &b) in cell.iter().zip(cell.iter().cycle().skip(1)) {
            let (x, y) = (signed(a), signed(b));
            if x >= -EPS {
                plus.push(a)
            }
            if x <= EPS {
                minus.push(a)
            }
            if (x > EPS && y < -EPS) || (x < -EPS && y > EPS) {
                let hit = add(a, mul(sub(b, a), x / (x - y)));
                plus.push(hit);
                minus.push(hit);
            }
        }
        ensure!(plus.len() >= 3 && minus.len() >= 3, "Unresolved split");
        next.extend([plus, minus]);
    }
    ensure!(next.len() <= 256, "Too many cells on one facet");
    *cells = next;
    Ok(())
}
fn winding(t: &[Facet], p: P3, sign: f64) -> Result<i32> {
    let mut angle = 0.;
    for tri in t {
        let [a, b, c] = tri.map(|q| sub(q, p));
        let (x, y, z) = (norm(a), norm(b), norm(c));
        let num = dot(a, cross(b, c));
        let den = x * y * z + dot(a, b) * z + dot(a, c) * y + dot(b, c) * x;
        angle += num.atan2(den);
    }
    let w = sign * angle / TAU;
    ensure!(
        (w - w.round()).abs() < 1e-4,
        "Ambiguous winding near contact"
    );
    // A negative component in otherwise empty space must not disappear
    // during extraction. Reversed cavity walls inside material still yield 0.
    ensure!(
        w.round() >= 0.,
        "Negative winding. Check individual shell orientations"
    );
    Ok(w.round() as i32)
}
fn stitch(faces: Vec<Vec<P3>>) -> Result<Mesh> {
    let mut v = vec![];
    let mut loops = vec![];
    let mut cost = 0;
    for face in faces {
        let mut ids = vec![];
        for p in face {
            cost += v.len();
            ensure!(cost <= 25_000_000, "Repair exceeds point budget");
            let i = if let Some(i) = v.iter().position(|&q| distance(p, q) <= EPS) {
                i
            } else {
                v.push(p);
                v.len() - 1
            };
            ids.push(i);
        }
        loops.push(ids);
    }
    // Split each surviving edge at all collinear vertices first. This welds
    // T-junctions where only one side of a shared edge needed a plane cut.
    let mut unique = BTreeSet::new();
    let mut f = vec![];
    let n = v.len();
    for ids in loops {
        let mut ring = vec![];
        for (i, j) in edges(&ids) {
            let (a, b) = (v[i], v[j]);
            let e = sub(b, a);
            ensure!(norm(e) > EPS, "Collapsed repair edge");
            cost += n;
            ensure!(cost <= 50_000_000, "Repair exceeds stitch budget");
            let mut extra = vec![];
            for (k, &p) in v[..n].iter().enumerate() {
                if k != i && k != j && distance(p, project(p, a, b)) <= EPS {
                    extra.push(k);
                }
            }
            extra.sort_by(|&x, &y| dot(sub(v[x], a), e).total_cmp(&dot(sub(v[y], a), e)));
            ring.push(i);
            ring.extend(extra);
        }
        let mut key = ring.clone();
        key.sort_unstable();
        if !unique.insert(key) {
            continue;
        }
        if ring.len() == 3 {
            f.push(ring)
        } else {
            let center = avg(ring.iter().map(|&i| v[i]));
            let m = v.len();
            v.push(center);
            for (a, b) in edges(&ring) {
                f.push(vec![m, a, b])
            }
        }
        ensure!(f.len() <= 8192, "Too many repaired facets");
    }
    let m = exchange::shape(Cage { v, f })
        .build()
        .context("Material boundary is not a single closed manifold")?;
    m.check_intersections()
        .context("Residual contact after splitting")?;
    Ok(m)
}
pub(super) fn extract(
    t: &[Facet],
    split: &[Vec<usize>],
    caps: Option<&[usize]>,
) -> Result<(Mesh, Option<Value>)> {
    ensure!(
        t.len() <= 2048,
        "Use at most 2048 facets for winding repair"
    );
    let origin = t[0][0];
    let signed = t
        .iter()
        .map(|s| dot(sub(s[0], origin), normal(*s)))
        .sum::<f64>();
    ensure!(signed.abs() > 6e-8, "Undefined material orientation");
    let mut faces = vec![];
    let mut review = caps
        .map(|owners| review::Review::new(t, owners))
        .transpose()?;
    let mut cost = 0;
    for (i, &tri) in t.iter().enumerate() {
        let n = unit(normal(tri));
        let mut cells = vec![tri.to_vec()];
        for &j in &split[i] {
            let other = t[j];
            let m = unit(normal(other));
            if norm(cross(n, m)) < 1e-10 {
                // A shallow transverse cut across a long facet can have a
                // significant height even at a tiny angle. Splitting only
                // along the projected triangle edges would miss that cut.
                ensure!(
                    review::same_plane(tri, n, other, m),
                    "Unresolved near-parallel intersection on facets {} and {}",
                    i + 1,
                    j + 1
                );
                for (a, b) in sides(other) {
                    bisect(&mut cells, a, unit(cross(n, sub(b, a))))?;
                }
            } else {
                bisect(&mut cells, other[0], m)?;
            }
        }
        for mut cell in cells {
            cost += 4 * t.len();
            ensure!(cost <= 30_000_000, "Repair exceeds winding budget");
            let center = avg(cell.iter().copied());
            let room = cell
                .iter()
                .zip(cell.iter().cycle().skip(1))
                .map(|(&a, &b)| distance(center, project(center, a, b)))
                .fold(f64::INFINITY, f64::min);
            ensure!(room > 8. * EPS, "Narrow cell below repair tolerance");
            let sample = |h: f64| winding(t, add(center, mul(n, h)), signed.signum());
            let mut h = (room * 0.01).clamp(2. * EPS, 16. * EPS);
            let multiplicity = if let Some(r) = &review {
                r.clearance(i, center, &mut h)?
            } else {
                1
            };
            let (outside, inside) = (sample(h)?, sample(-h)?);
            if let Some(r) = &mut review {
                ensure!(
                    outside == sample(h / 2.)?
                        && inside == sample(-h / 2.)?
                        && inside - outside == multiplicity,
                    "Unstable or inconsistent winding jump on facet {}",
                    i + 1
                );
                r.record(i, &cell, outside, inside)?;
            } else {
                ensure!(
                    (outside > 0) == (sample(h / 2.)? > 0)
                        && (inside > 0) == (sample(-h / 2.)? > 0),
                    "Unstable occupancy across a sliver"
                );
            }
            let (plus, minus) = (outside > 0, inside > 0);
            if plus == minus {
                continue;
            }
            if plus {
                cell.reverse()
            }
            faces.push(cell);
        }
    }
    let mesh = stitch(faces)?;
    let evidence = review.map(|r| r.finish(&mesh)).transpose()?;
    Ok((mesh, evidence))
}
#[cfg(test)]
mod tests {
    use super::*;
    fn cubes(delta: P3) -> Result<Vec<Facet>> {
        let a = Seed::Box { size_mm: [10.; 3] }.generate()?;
        let mut b = a.clone();
        for p in &mut b.v {
            *p = add(*p, delta)
        }
        let mut t = exchange::triangles(&a);
        t.extend(exchange::triangles(&b));
        Ok(t)
    }
    #[test]
    fn intersecting_and_coplanar_boxes() -> Result<()> {
        for (d, vol) in [([5., 4., 3.], 1790.), ([5., 0., 0.], 1500.)] {
            let mut t = cubes(d)?;
            for _ in 0..2 {
                let v = audit(t.clone(), 0., 0, true)?;
                let got = v["repair"]["metrics"]["volume_mm3"].as_f64().unwrap();
                assert!((got - vol).abs() < 1e-6, "{got}");
                t.iter_mut().for_each(|s| s.swap(0, 1));
            }
        }
        Ok(())
    }
    #[test]
    fn inverted_separate_component_must_not_disappear() -> Result<()> {
        let mut t = cubes([20.; 3])?;
        for facet in &mut t[12..] {
            facet.swap(0, 1);
            for p in facet {
                *p = mul(*p, 0.5);
            }
        }
        assert!(
            audit(t, 0., 0, true)
                .unwrap_err()
                .to_string()
                .contains("Negative winding")
        );
        Ok(())
    }
    #[test]
    fn separated_solids_are_never_bridged() -> Result<()> {
        let t = cubes([10.0001, 0., 0.])?;
        let v = audit(t.clone(), 0.001, 0, false)?;
        assert_eq!(v["intersections"], 0);
        assert!(v["near_pairs"].as_u64().unwrap() > 0);
        assert!(audit(t, 0.001, 0, true).is_err());
        Ok(())
    }
}
