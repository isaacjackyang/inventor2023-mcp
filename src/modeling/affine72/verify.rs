//! Compare against the original source, rather than comparing only the
//! converted interchange data with the imported features.
use super::*;
use select::{distance, dot};
const TOL_MM: f64 = 0.001;

pub(in crate::modeling) struct Metrics {
    pub volume: f64,
    pub center: P3,
    pub faces: i32,
    pub edges: i32,
    pub shells: i32,
}
impl Metrics {
    pub fn read(b: &Obj) -> Result<Self> {
        ensure!(b.flag("IsSolid")?, "A selected body is not solid");
        ensure!(
            bool::try_from(&b.call("IsEntityValid", vec![crate::com::missing(), 7.into()])?)?,
            "Native solid validation failed at level 7"
        );
        let shells = b.obj("FaceShells")?;
        let n = shells.int("Count")?;
        ensure!((1..=256).contains(&n), "Invalid shell count");
        for i in 1..=n {
            ensure!(shells.item(i)?.flag("IsClosed")?, "Open solid shell");
        }
        let volume = b.precise_volume_cm3()? * 1000.;
        let mp = b.obj("MassProperties")?;
        ensure!(
            volume.is_finite()
                && volume > 0.
                && (mp.number("Volume")? * 1000. - volume).abs() <= 1e-4 + 2e-5 * volume,
            "Unreliable volume or mass properties"
        );
        let center = xyz(&mp.obj("CenterOfMass")?)?;
        check::coord(center)?;
        let faces = b.obj("Faces")?.int("Count")?;
        let edges = b.obj("Edges")?.int("Count")?;
        ensure!(
            (1..=8192).contains(&faces) && (0..=32768).contains(&edges),
            "Expected a bounded solid"
        );
        Ok(Self {
            volume,
            center,
            faces,
            edges,
            shells: n,
        })
    }
}

struct Face {
    native: Obj,
    low: P3,
    high: P3,
    probe: P3,
}
impl Face {
    fn read_all(body: &Obj) -> Result<Vec<Self>> {
        let list = body.obj("Faces")?;
        (1..=list.int("Count")?)
            .map(|i| {
                let face = list.item(i)?;
                let range = face.obj("Evaluator")?.obj("RangeBox")?;
                Ok(Self {
                    low: xyz(&range.obj("MinPoint")?)?,
                    high: xyz(&range.obj("MaxPoint")?)?,
                    probe: xyz(&face.obj("PointOnFace")?)?,
                    native: face,
                })
            })
            .collect()
    }
    fn near(&self, p: P3) -> bool {
        (0..3).all(|i| p[i] >= self.low[i] - TOL_MM && p[i] <= self.high[i] + TOL_MM)
    }
}

fn deviation(
    x: &Ctx<'_>,
    original: &[Face],
    mapped: &[Face],
    m: &Matrix,
    inverse: bool,
) -> Result<f64> {
    let (from, to) = if inverse {
        (mapped, original)
    } else {
        (original, mapped)
    };
    let mut worst = 0.0f64;
    for (i, src) in from.iter().enumerate() {
        let p = src.probe;
        let q = if inverse { m.unmap(p) } else { m.point(p) };
        let point = x.p3(q)?;
        let normal = middle::face_normal(&src.native, p)?;
        let mut best = f64::INFINITY;
        for dst in to.iter().filter(|f| f.near(q)) {
            let hit = xyz(&dst.native.make("GetClosestPointTo", vec![point.as_arg()])?)?;
            let error = distance(q, hit);
            if error > TOL_MM || error >= best {
                continue;
            }
            let other = middle::face_normal(&dst.native, hit)?;
            let agreement = if inverse {
                dot(normal, m.normal(other)?)
            } else {
                dot(m.normal(normal)?, other)
            };
            if agreement > 1.0 - 1e-5 {
                best = error;
            }
        }
        ensure!(
            best <= TOL_MM,
            "Surface sample {} has no matching oriented face (inverse={inverse})",
            i + 1
        );
        worst = worst.max(best);
    }
    Ok(worst)
}

pub(super) fn reopen(x: &Ctx<'_>, r: &Review) -> Result<Value> {
    clean(x.d)?;
    ensure!(
        x.d.obj("ReferencedDocuments")?.int("Count")? == 0
            && x.d
                .obj("File")?
                .obj("ReferencedFileDescriptors")?
                .int("Count")?
                == 0,
        "Transformed part still has an external dependency"
    );
    let list = x.c.obj("SurfaceBodies")?;
    let n = list.int("Count")?;
    ensure!(
        n == r.selected.len() as i32,
        "Unexpected number of reopened bodies"
    );
    let mut outputs = BTreeMap::new();
    for j in 1..=n {
        let b = list.item(j)?;
        ensure!(
            outputs.insert(b.text("Name")?, (j, b)).is_none(),
            "Ambiguous solid names"
        );
    }
    let mut rows = vec![];
    let mut old_sum = [0.; 3];
    let mut new_sum = [0.; 3];
    let mut old_volume = 0.;
    let mut new_volume = 0.;
    let mut paired = vec![];
    let mut max_relative = 0.0f64;
    for s in &r.selected {
        let name = format!("Affine-{:03}", s.body);
        let (index, b) = outputs
            .remove(&name)
            .context("Reopened body name differs")?;
        let actual = Metrics::read(&b).with_context(|| format!("Validate {name}"))?;
        let expected = s.before.volume * r.matrix.determinant;
        let predicted = r.matrix.point(s.before.center);
        let offset = distance(predicted, actual.center);
        ensure!(
            s.before.shells == actual.shells,
            "Changed shell count on {name}"
        );
        ensure!(
            (actual.volume - expected).abs() <= 1e-4 + expected * 2e-5,
            "Volume mismatch for {name}: expected {expected}, got {}",
            actual.volume
        );
        ensure!(
            offset <= TOL_MM,
            "Centroid mismatch for {name}: {offset} mm"
        );
        let original = Face::read_all(&s.solid)?;
        let mapped = Face::read_all(&b)?;
        let forward = deviation(x, &original, &mapped, &r.matrix, false)
            .with_context(|| format!("Map {name}"))?;
        let back = deviation(x, &original, &mapped, &r.matrix, true)
            .with_context(|| format!("Inverse map {name}"))?;
        for &(from, to) in &paired {
            let delta = select::sub(actual.center, to);
            let desired = r.matrix.vector(select::sub(s.before.center, from));
            max_relative = max_relative.max(distance(delta, desired));
        }
        paired.push((s.before.center, actual.center));
        for k in 0..3 {
            old_sum[k] += s.before.center[k] * s.before.volume;
            new_sum[k] += actual.center[k] * actual.volume;
        }
        old_volume += s.before.volume;
        new_volume += actual.volume;
        rows.push(json!({"body":s.body,"output_body":index,"name":name,"valid":true,
            "source_volume_mm3":s.before.volume,"expected_volume_mm3":expected,"volume_mm3":actual.volume,
            "center_mm":actual.center,"expected_center_mm":predicted,"centroid_error_mm":offset,
            "shells":actual.shells,"faces":actual.faces,"edges":actual.edges,
            "forward_samples":original.len(),"inverse_samples":mapped.len(),
            "max_forward_sample_mm":forward,"max_inverse_sample_mm":back}));
    }
    let center = new_sum.map(|v| v / new_volume);
    let predicted = r.matrix.point(old_sum.map(|v| v / old_volume));
    ensure!(
        max_relative <= TOL_MM && distance(center, predicted) <= TOL_MM,
        "Unexpected relative placement or combined centroid"
    );
    Ok(
        json!({"matrix":r.matrix,"bodies":rows,"volume_mm3":new_volume,"center_mm":center,
        "expected_center_mm":predicted,"max_relative_displacement_error_mm":max_relative,
        "validation_level":7,"external_references":0,
        "scope":"Equal-density volume centroids and one oriented point per face in both directions. Sampled errors are not global bounds."}),
    )
}
