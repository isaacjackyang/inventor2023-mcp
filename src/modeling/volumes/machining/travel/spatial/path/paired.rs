//! Independent guide on a tangent chain. Use native analytic legs on both
//! sides and intersect each normal plane with the guide in the cut frame.
use super::*;
mod bounds;
mod matchup;
mod transport;
use bounds::*;
use matchup::{Curve, Pair};
use transport::{Field, Transport};

struct Builder<'a> {
    motion: &'a mut Motion3,
    cells: Vec<Cell>,
    frame: &'a Frame,
    span: f64,
    tol: f64,
    law: Transport,
}
impl Builder<'_> {
    fn world(&self, p: P3) -> P3 {
        add(self.frame.world([p[0], p[1]]), mul(self.frame.z, p[2]))
    }
    fn append(&mut self, pair: Pair, depth: usize) -> Result<()> {
        ensure!(
            depth <= 22 && self.cells.len() < 2048,
            "Guide fold, singular correspondence or over 2048 intervals. Check geometry and chord_mm"
        );
        let a = *self.motion.stations.last().context("Missing sweep frame")?;
        let end = self.law.at(pair, pair.t.1, pair.u.1)?;
        let b = end.basis()?;
        if let Some(field) = self.law.field(pair, pair.t, pair.u)
            && self.accept(pair, &field, a, b)?
        {
            let p = self.world(values(end.rail));
            self.motion.pairing.points.push(p);
            return Ok(());
        }
        for part in pair.split() {
            self.append(part, depth + 1)?;
        }
        Ok(())
    }

    fn accept(&mut self, pair: Pair, f: &Field, a: Basis, b: Basis) -> Result<bool> {
        let h = pair.t.1 - pair.t.0;
        let span = self.span;
        let scale = f.scale.0.1;
        let diameter = f.derivative_bound(2, span) * h * h / 8.;
        let speed = f.derivative_bound(1, span);
        let advance = f.forward(a.t, span).min(f.forward(b.t, span));
        // Positive Jacobian over the enclosing disk, plus strict separation
        // of adjacent intervals by their common tangent-normal plane.
        let min = f.weights[0].0.0 - span * f.weights[1].0.size().hypot(f.weights[2].0.size());
        if !(min > 0.
            && advance > 0.
            && scale <= 1000.
            && diameter <= self.tol
            && diameter <= 0.05 * advance * h
            && dot(a.x, b.x) > 0.99
            && dot(a.t, b.t) > 0.99)
        {
            return Ok(false);
        }
        let mut cell = Cell::new(a, b, [0., 1.], span, 0., 0.);
        cell.pad = diameter;
        cell.bounds = Box3::from_points(&cell.pts, diameter);
        if !self
            .cells
            .iter()
            .rev()
            .skip(1)
            .all(|old| cell.separate(old))
        {
            bail!("Curved rail sweep envelopes may intersect");
        }
        let mid = val(pair.t);
        let center = self.law.at(pair, mid, pair.solve(mid))?;
        let integral = self.law.integral(pair)?;
        let error: P3 = std::array::from_fn(|k| {
            let estimate = center.weights[k].0 * I::at(h);
            (estimate - I::at(integral[k])).size() + f.weights[k].2.size() * h.powi(3) / 24.
        });
        let uncertainty = error[0] + span * error[1].hypot(error[2]);
        if !uncertainty.is_finite() || uncertainty > integral[0] * 0.001 {
            return Ok(false);
        }
        let m = &mut self.motion;
        m.weight += integral[0];
        m.bend[0] += integral[1];
        m.bend[1] += integral[2];
        m.pairing.error += uncertainty;
        m.pairing.peak = m.pairing.peak.max(scale);
        m.sag = m.sag.max(diameter);
        // Homotopy between each exact side strip and its bilinear chord.
        // Integrate the parabolic interpolation error over the interval.
        m.deviations.push(Deviation {
            index: m.stations.len() - 1,
            axis: None,
            area_per_width: 2. / 3. * diameter * scale * speed * h,
        });
        m.stations.push(b);
        self.cells.push(cell);
        Ok(true)
    }
}
pub(super) fn guided(
    mut m: Motion3,
    g: &Guide,
    rail: &[RailSpan],
    segments: &[Segment],
    frame: &Frame,
    span: f64,
    tol: f64,
) -> Result<Motion3> {
    let primary = Motion3::new(segments, None, 0., tol, frame)?;
    m.path = primary.path;
    m.length = primary.length;
    m.length_error = primary.length_error;
    let path = m
        .path
        .iter()
        .map(|leg| Curve::from_leg(leg, frame))
        .collect::<Vec<_>>();
    let [x, y] = g.offset_mm;
    let mut prev = [x, y, 0.];
    let mut last = None;
    let mut guides = vec![];
    let mut native = vec![];
    for s in rail {
        let [b, c, d] = s.control_mm;
        let curve = Cubic([prev, b, c, d]);
        let normal = rail::plane(curve, &mut last)?;
        let [length, _] = curve.length()?;
        guides.push(Curve::cubic(curve));
        native.push(curve.as_leg(
            frame,
            normal,
            length,
            0.,
            s.spatial == Some(true),
            s.source_3d.as_ref(),
        )?);
        prev = d;
    }
    m.pairing.checks = 0;
    let spans = matchup::align(&path, &guides, &mut m.pairing.checks)?;
    m.pairing.spans = spans.len();
    m.pairing.points.push(frame.world([x, y]));
    m.rail = Some(native);
    let mut builder = Builder {
        motion: &mut m,
        cells: vec![],
        frame,
        span,
        tol,
        law: Transport {
            offset: [x, y],
            radius: x.hypot(y),
            resize: g.scaling != Some(RailScaling::None),
        },
    };
    for pair in spans {
        builder.append(pair, 0)?;
    }
    m.max_rate = m.weight + span * m.bend[0].hypot(m.bend[1]) + m.pairing.error;
    Ok(m)
}
