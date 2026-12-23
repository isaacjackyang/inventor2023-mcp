//! An entire oblique opening is a single editable bore, without chords.
//! Coordinates on a cap are center + v + z * dot(gradient, v).
use super::*;
#[derive(Clone, Copy, Serialize)]
pub(in crate::modeling::reconstruction::polyhedron::hybrid) struct Slope {
    pub gradients: [P3; 2],
    #[serde(skip)]
    pub panels: [Option<usize>; 2],
}
impl Slope {
    pub(in crate::modeling::reconstruction::polyhedron::hybrid) fn tool(
        self,
        w: Wall,
        r: f64,
    ) -> Result<Wall> {
        let z = unit(sub(w.b, w.a))?;
        let [a, b] = self.gradients;
        ensure!(
            distance(w.a, w.b) > r * distance(a, b) + EPS,
            "Oblique mouths would intersect"
        );
        Ok(Wall {
            a: sub(w.a, mul(z, r * select::norm(a))),
            b: add(w.b, mul(z, r * select::norm(b))),
            ..w
        })
    }
    pub(in crate::modeling::reconstruction::polyhedron::hybrid) fn centroid(
        self,
        w: Wall,
        r: f64,
    ) -> Result<P3> {
        let h = distance(w.a, w.b);
        let z = unit(sub(w.b, w.a))?;
        let [a, b] = self.gradients;
        let off = add(sub(b, a), mul(z, (dot(b, b) - dot(a, a)) * 0.5));
        Ok(add(mul(add(w.a, w.b), 0.5), mul(off, r * r / (4. * h))))
    }
    pub(in crate::modeling::reconstruction::polyhedron::hybrid) fn opening(
        self,
        index: usize,
        panel: &Panel,
        w: Wall,
        r: f64,
    ) -> Result<bool> {
        let Some(i) = self.panels.iter().position(|&v| v == Some(index)) else {
            return Ok(false);
        };
        let center = [w.a, w.b][i];
        let f = Frame::new(sub(w.b, w.a), None)?;
        ensure!(
            !panel.clear(panel.frame.xy(sub(center, panel.origin))),
            "Oblique mouth outside panel"
        );
        for edge in &panel.segments {
            let [a, b] = [edge.start, edge.end]
                .map(|pt| f.xy(sub(add(panel.origin, panel.frame.world(pt, 0.)), center)));
            ensure!(
                infer::gap(a, b) > 1e-10 && infer::seg_dist([0.; 2], a, b) > r + EPS,
                "Oblique bore crosses a mouth boundary"
            );
        }
        Ok(true)
    }
}
pub(super) struct Mouth {
    pub drill: usize,
    pub end: usize,
    pub opening: bool,
    pub area: f64,
}
impl Reconstruction {
    pub(super) fn complete_bore(
        &mut self,
        s: &Surface,
        mut ends: [Strip; 2],
        owners: &BTreeMap<Id, &Surface>,
    ) -> Result<()> {
        ends.sort_by(|a, b| a.height.offset.total_cmp(&b.height.offset));
        let [first, last] = ends;
        let z = s.axis;
        let r = s.radius.context("Missing drill radius")?;
        let h = last.height.offset - first.height.offset;
        let slope = Slope {
            gradients: ends.map(|e| e.height.gradient),
            panels: [None; 2],
        };
        let [a, b] = ends.map(|e| add(s.origin, mul(z, e.height.offset)));
        let wall = Wall {
            a,
            b,
            r,
            end_r: r,
            inward: true,
            sweep: TAU,
            moment: [0.; 3],
        };
        slope.tool(wall, r)?;
        let drill = self.core.drills.len();
        let mut mouths = 0;
        for (end, e) in ends.into_iter().enumerate() {
            let opening = (e.cosine > 0.) == (end == 1);
            if opening {
                mouths += 1
            }
            let panel = owners[&e.key];
            ensure!(
                panel
                    .wires
                    .iter()
                    .any(|w| w.len() == 1 && w[0].key == e.key)
                    && (panel.wires.len() > 1) == opening
                    && (opening || select::norm(e.height.gradient) < 1e-8),
                "Expected an enclosed rim or normal blind floor"
            );
            self.mouths.insert(
                e.key,
                Mouth {
                    drill,
                    end,
                    opening,
                    area: PI * r * r / e.cosine.abs(),
                },
            );
        }
        ensure!(mouths > 0, "Missing drill opening");
        self.core.slopes.insert(drill, slope);
        self.core.drills.push(wall);
        let area = TAU * r * h;
        let [u, v] = slope.gradients;
        self.core.area += area;
        self.core.volume -= (area * r + PI * r * r * dot(s.origin, sub(v, u))) / 3.;
        s.check_area(area)
    }
}
