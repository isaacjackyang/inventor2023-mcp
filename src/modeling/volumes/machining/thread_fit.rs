//! Axial overlap of paired cylindrical walls in assembly coordinates.
//! The B-rep supplies the real placement and span of a selected wall.
//! Cosmetic thread runs and incomplete ends are explicit caller inputs.
use super::*;

request!(ThreadEngagement {
    source:AssemblySource,
    /// Use the current ModelGeometryVersion from assembly_cut_faces.
    geometry_version:String,
    /// Direction from screw head toward tip in root IAM coordinates.
    direction:P3,
    pitch_mm:f64,
    /// One or more shaft and bore pairs. The two members may be nested.
    pairs:Vec<MatingPair>
});
#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub(crate) struct MatingPair {
    external: Member,
    internal: Member,
    /// Optional required axial overlap after subtracting end allowances.
    minimum_mm: Option<f64>,
}
#[derive(Deserialize, JsonSchema, Serialize)]
#[serde(deny_unknown_fields)]
struct Member {
    occurrence: OccPath,
    body: i32,
    face: i32,
    /// Unthreaded length, incomplete threads and runout to exclude at
    /// the near and far ends in the supplied direction. Defaults to [0,0].
    exclude_mm: Option<[f64; 2]>,
}

#[derive(Serialize, Debug)]
pub(super) struct Band {
    pub(super) inward: bool,
    pub(super) diameter_mm: f64,
    pub(super) ends_mm: [P3; 2],
    axis: P3,
    pub(super) length_mm: f64,
}
const TOL: f64 = 1e-5;

impl Band {
    pub fn read(f: &Obj) -> Result<Self> {
        ensure!(f.int("SurfaceType")? == 5891, "Select a cylindrical face");
        let g = f.obj("Geometry")?;
        let diameter_mm = g.number("Radius")? * 20.;
        positive(diameter_mm)?;
        let axis = unit(inspect::vector(&g.obj("AxisVector")?)?)?;
        let base = xyz(&g.obj("BasePoint")?)?;
        let edges = f.obj("Edges")?;
        ensure!(
            edges.int("Count")? == 2,
            "Expected exactly two circular boundaries"
        );
        let end = |i: i32| -> Result<P3> {
            let edge = edges.item(i)?;
            ensure!(
                edge.int("GeometryType")? == 5124,
                "Partial or interrupted cylindrical face"
            );
            let circle = edge.obj("Geometry")?;
            let center = xyz(&circle.obj("Center")?)?;
            ensure!(
                select::norm(cross(sub(center, base), axis)) < TOL
                    && (circle.number("Radius")? * 20. - diameter_mm).abs() < TOL,
                "Circular edge is not coaxial with the selected face"
            );
            Ok(center)
        };
        let ends_mm = [end(1)?, end(2)?];
        let length_mm = select::distance(ends_mm[0], ends_mm[1]);
        positive(length_mm)?;
        let area = f.obj("Evaluator")?.number("Area")? * 100.;
        let expected = std::f64::consts::PI * diameter_mm * length_mm;
        ensure!(
            (area - expected).abs() < 1e-6 * expected.max(1.),
            "Cylinder does not cover the full axial interval"
        );
        Ok(Self {
            inward: select::radial_inward(f)?,
            diameter_mm,
            ends_mm,
            axis,
            length_mm,
        })
    }
    fn ordered(&self, direction: P3) -> [P3; 2] {
        let [a, b] = self.ends_mm;
        if dot(sub(b, a), direction) > 0. {
            [a, b]
        } else {
            [b, a]
        }
    }
}

impl Member {
    fn read(&self, c: &Obj) -> Result<Band> {
        check::index(self.face)?;
        let f = face::faces(c, &self.occurrence, self.body)?.item(self.face)?;
        Band::read(&f)
            .with_context(|| format!("{} body {} face {}", self.occurrence, self.body, self.face))
    }
}

pub(super) fn trimmed(interval: [f64; 2], exclude: Option<[f64; 2]>) -> Result<[f64; 2]> {
    let [a, b] = exclude.unwrap_or_default();
    ensure!(
        a >= 0. && b >= 0. && interval[1] - interval[0] > a + b + 1e-9,
        "End allowances must be nonnegative and leave some thread length"
    );
    Ok([interval[0] + a, interval[1] - b])
}

fn overlap(a: [f64; 2], b: [f64; 2]) -> ([f64; 2], f64) {
    let span = [a[0].max(b[0]), a[1].min(b[1])];
    (span, (span[1] - span[0]).max(0.))
}

impl MatingPair {
    fn measure(&self, shaft: &Band, bore: &Band, direction: P3, pitch: f64) -> Result<Value> {
        ensure!(
            !shaft.inward && bore.inward,
            "Expected the external shaft and the internal bore in that order"
        );
        ensure!(
            self.external.occurrence != self.internal.occurrence,
            "Select two distinct occurrences"
        );
        if let Some(v) = self.minimum_mm {
            positive(v)?;
        }
        let [entry, exit] = bore.ordered(direction);
        let axis = unit(sub(exit, entry))?;
        ensure!(
            dot(axis, direction) > 1. - 1e-9,
            "Direction must follow the selected bore axis"
        );
        let [head, tip] = shaft.ordered(axis);
        let lateral = |p| select::norm(cross(sub(p, entry), axis));
        let misalignment = lateral(head).max(lateral(tip));
        ensure!(
            misalignment <= TOL && dot(shaft.axis, axis).abs() > 1. - 1e-9,
            "Selected cylinders are not coaxial (maximum radial offset {misalignment} mm)"
        );
        let external = [dot(sub(head, entry), axis), dot(sub(tip, entry), axis)];
        let internal = [0., bore.length_mm];
        let shaft_usable = trimmed(external, self.external.exclude_mm)?;
        let bore_usable = trimmed(internal, self.internal.exclude_mm)?;
        let (span, engaged) = overlap(shaft_usable, bore_usable);
        let (_, gross) = overlap(external, internal);
        let endpoints = (engaged > 0.).then(|| span.map(|v| add(entry, mul(axis, v))));
        Ok(json!({
            "external":self.external,"internal":self.internal,
            "shaft_diameter_mm":shaft.diameter_mm,"bore_diameter_mm":bore.diameter_mm,
            "axis":axis,"entry_mm":entry,"max_axis_offset_mm":misalignment,
            "external_interval_mm":external,"internal_interval_mm":internal,
            "external_usable_mm":shaft_usable,"internal_usable_mm":bore_usable,
            "shaft_end_from_entry_mm":external[1],"shaft_end_beyond_exit_mm":external[1]-internal[1],
            "gross_overlap_mm":gross,"deducted_mm":gross-engaged,
            "engagement_mm":engaged,"engagement_pitches":engaged/pitch,
            "engaged_endpoints_mm":endpoints,"minimum_mm":self.minimum_mm,
            "meets_minimum":self.minimum_mm.map(|m|engaged+1e-9>=m)
        }))
    }
}
pub fn thread_engagement(p: ThreadEngagement) -> Result<Value> {
    positive(p.pitch_mm)?;
    check::vector(p.direction)?;
    let direction = unit(p.direction)?;
    ensure!(
        (1..=64).contains(&p.pairs.len()),
        "Use 1 to 64 mating pairs"
    );
    p.source.read(|c|{
        ensure!(c.text("ModelGeometryVersion")?==p.geometry_version,"Stale face references. Refresh assembly_cut_faces");
        let mut rows=vec![];
        let mut short=vec![];
        let mut clear=vec![];
        for (i,pair) in p.pairs.iter().enumerate(){
            let row=(||->Result<Value>{
                pair.measure(&pair.external.read(c)?,&pair.internal.read(c)?,direction,p.pitch_mm)
            })().with_context(||format!("Thread pair {}",i+1))?;
            if row["meets_minimum"]==false{short.push(i+1);}
            if row["engagement_mm"]==0.{clear.push(i+1);}
            rows.push(row);
        }
        ensure!(c.text("ModelGeometryVersion")?==p.geometry_version,"Assembly changed during engagement measurement");
        Ok(json!({"geometry_version":p.geometry_version,"pitch_mm":p.pitch_mm,"pairs":rows,
            "below_minimum":short,"no_overlap":clear,
            "scope":"Axial overlap of complete cylindrical faces in root IAM coordinates, reduced by supplied end exclusions. Ends describe the selected cylinders only. Pitch and unthreaded lengths are supplied, not recovered from cosmetic threads. No thread fit, handedness, load capacity or strength check."}))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn band(inward: bool, lo: f64, hi: f64) -> Band {
        let axis = [0., 0.6, 0.8];
        let at = |v| add([100., 21., -36.], mul(axis, v));
        Band {
            inward,
            diameter_mm: if inward { 4.2 } else { 5. },
            axis,
            ends_mm: [at(hi), at(lo)],
            length_mm: hi - lo,
        }
    }
    fn member(name: &str, exclude_mm: [f64; 2]) -> Member {
        Member {
            occurrence: OccPath(vec![name.to_owned()]),
            face: 1,
            body: 1,
            exclude_mm: Some(exclude_mm),
        }
    }
    #[test]
    fn directed_overlap_and_allowances() -> Result<()> {
        let a = band(false, -4., 9.);
        let b = band(true, 0., 8.);
        let mut pair = MatingPair {
            external: member("Bolt:1", [5., 2.]),
            internal: member("Nut:1", [0.5, 2.]),
            minimum_mm: Some(5.),
        };
        let out = pair.measure(&a, &b, a.axis, 0.8)?;
        let near = |name: &str, want: f64| {
            assert!((out[name].as_f64().unwrap() - want).abs() < 1e-9, "{out}")
        };
        near("gross_overlap_mm", 8.);
        near("engagement_mm", 5.);
        near("deducted_mm", 3.);
        near("engagement_pitches", 6.25);
        near("shaft_end_beyond_exit_mm", 1.);
        assert_eq!(out["meets_minimum"], true);
        pair.external.exclude_mm = Some([2., 5.]);
        pair.internal.exclude_mm = Some([2., 0.5]);
        let reverse = pair.measure(&a, &b, mul(a.axis, -1.), 0.8)?;
        assert!((reverse["engagement_mm"].as_f64().unwrap() - 5.).abs() < 1e-9);
        Ok(())
    }
    #[test]
    fn separation_and_invalid_selections() -> Result<()> {
        let mut a = band(false, -10., -1.);
        let b = band(true, 0., 8.);
        let pair = MatingPair {
            external: member("Shaft:2", [0., 0.]),
            internal: member("Thread:4", [0., 0.]),
            minimum_mm: Some(1.),
        };
        let out = pair.measure(&a, &b, a.axis, 1.)?;
        assert_eq!(out["engagement_mm"], 0.);
        assert_eq!(out["meets_minimum"], false);
        assert!(out["engaged_endpoints_mm"].is_null());
        assert!(pair.measure(&b, &a, a.axis, 1.).is_err());
        assert!(pair.measure(&a, &b, [1., 0., 0.], 1.).is_err());
        a.ends_mm[0][0] += 0.01;
        assert!(pair.measure(&a, &b, a.axis, 1.).is_err());
        for margins in [[-1., 0.], [4., 4.], [9., 0.]] {
            assert!(trimmed([0., 8.], Some(margins)).is_err());
        }
        Ok(())
    }
}
