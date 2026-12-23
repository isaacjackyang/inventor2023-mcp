//! A fit handle's physical span is measured between its owned endpoints.
//! Inventor chooses the weight-to-span scale. It is not available offline.
use super::*;

impl SketchNetwork {
    pub(super) fn dimensioned_handles(&self) -> bool {
        self.rules()
            .iter()
            .any(|r| matches!(r, FitHandleLength { .. } | FitHandleAngle { .. }))
    }

    // Ground the requested fit vertices before adding the spline. Otherwise
    // solving the first ground can move a neighbouring free fit point.
    pub(super) fn early_ground(&self, rule: SketchRule) -> bool {
        matches!(rule, Ground { point } if self.dimensioned_handles() &&
            self.fits().iter().any(|s| s.points.contains(&point)))
    }

    pub(super) fn handle_span_row(&self, spline: usize, point: usize) -> Result<Row> {
        let f = index(self.fits(), spline)?;
        ensure!(
            f.points.iter().all(|id| self
                .rules()
                .iter()
                .any(|r| matches!(r, Ground { point } if point == id))),
            "Ground all fit points before dimensioning a handle span"
        );
        self.handles().span(spline, point)
    }
}

impl NativeSketch {
    pub(super) fn measured_dimension(
        &self,
        net: &SketchNetwork,
        rule: SketchRule,
    ) -> Result<(f64, &'static str)> {
        let FitHandleLength { spline, point } = rule else {
            return net.dimension_value(rule);
        };
        let h = FitAxis::Handle { spline, point }.object(&[], &self.fits)?;
        let a = xy(&h.obj("StartSketchPoint")?)?;
        let b = xy(&h.obj("EndSketchPoint")?)?;
        let mm = len(minus(b, a));
        ensure!(
            mm.is_finite() && mm > 1e-6 && (mm - h.number("Length")? * 10.).abs() < 1e-5,
            "Invalid handle endpoint distance"
        );
        Ok((mm, "mm"))
    }

    pub(super) fn span_rule(&self, net: &SketchNetwork, a: Obj, b: Obj) -> Result<SketchRule> {
        let mut found = None;
        for (i, f) in net.fits().iter().enumerate() {
            for local in &f.handles {
                let (spline, point) = (i + 1, local.point);
                let h = FitAxis::Handle { spline, point }.object(&[], &self.fits)?;
                let (u, v) = (h.obj("StartSketchPoint")?, h.obj("EndSketchPoint")?);
                if (a.same(&u)? && b.same(&v)?) || (a.same(&v)? && b.same(&u)?) {
                    ensure!(found.is_none(), "Ambiguous native handle dimension");
                    found = Some(FitHandleLength { spline, point });
                }
            }
        }
        found.context("Expected one complete native handle endpoint pair")
    }

    // A hidden curvature helper arc can retain free points even when all
    // user geometry is locked. Match the internal graph before admitting
    // this narrow case. Auto-complete still requires full native status.
    pub(super) fn confirmed_handle_profile(&self, net: &SketchNetwork) -> Result<bool> {
        if !net.dimensioned_handles()
            || self.fits.len() != 1
            || self.lines.is_empty()
            || !self.ellipses.is_empty()
            || !self.controls.is_empty()
            || !self.arcs.is_empty()
            || !self.circles.is_empty()
        {
            return Ok(false);
        }
        let checked = Self::read(self.sketch.clone())?;
        if checked.fits.len() != 1
            || !checked.arcs.is_empty()
            || checked.points.len() != self.points.len()
            || checked.lines.len() != self.lines.len()
            || checked.internal.is_empty()
            || group(&self.sketch, "SketchArcs", 128)?.is_empty()
        {
            return Ok(false);
        }
        for item in self.points.iter().chain(&self.fits).chain(&self.lines) {
            if item.int("ConstraintStatus")? != 51713 {
                return Ok(false);
            }
        }
        for h in &net.fits()[0].handles {
            let axis = FitAxis::Handle {
                spline: 1,
                point: h.point,
            };
            if axis.object(&[], &self.fits)?.int("ConstraintStatus")? != 51713 {
                return Ok(false);
            }
        }
        Ok(true)
    }
}
