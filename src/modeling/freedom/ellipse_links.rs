//! An arc retained by trim_span is not an independent ellipse. Its center
//! is shared, its axis is parallel and both radius parameters refer to the
//! corresponding parent dimensions. Coordinates alone never authorize overlap.
use super::*;
use std::f64::consts::{PI, TAU};

// Inventor 2023 expands a reference into its upstream model parameters
// in DrivenBy. This list is empty on a free source. After completion both
// the reference and each child can list the same four sketch dimensions.
// Reject duplicates, missing objects and unrelated extra drivers.
fn identical_drivers<T: Eq>(a: &[T], b: &[T]) -> bool {
    a.len() == b.len()
        && a.iter()
            .enumerate()
            .all(|(i, x)| !a[..i].contains(x) && b.contains(x))
}

#[test]
fn reference_driver_sets() {
    assert!(identical_drivers::<i32>(&[], &[]));
    assert!(identical_drivers(&[9, 8, 7, 6], &[6, 7, 8, 9]));
    assert!(!identical_drivers(&[9, 8], &[9, 7]));
    assert!(!identical_drivers(&[9, 8], &[9]));
    assert!(!identical_drivers(&[9, 9], &[9, 9]));
    assert!(!identical_drivers(&[9, 8], &[9, 9]));
}

pub(in crate::modeling) fn verify_radius_source(child: &Obj, src: &Obj) -> Result<&'static str> {
    let name = src.text("Name")?;
    ensure!(
        child.text("Expression")?.trim() == name,
        "Radius must reference {name} directly"
    );
    let refs = native::group(child, "DrivenBy", 256)?;
    if refs.len() == 1 && refs[0].same(src)? {
        return Ok("DrivenBy");
    }
    if src.int("Type")? == 50348800 {
        let upstream = native::group(src, "DrivenBy", 256)?;
        let ids = |group: &[Obj]| group.iter().map(Obj::identity).collect::<Result<Vec<_>>>();
        ensure!(
            identical_drivers(&ids(&refs)?, &ids(&upstream)?),
            "Unexpected upstream drivers for reference radius {name}"
        );
        let mut hits = 0;
        for dep in native::group(src, "Dependents", 8192)? {
            if dep.same(child)? {
                hits += 1;
            }
        }
        if hits == 1 {
            return Ok("ReferenceParameter.Dependents");
        }
    }
    bail!("Radius expression and parameter identity disagree for {name}")
}

#[derive(Default)]
pub(super) struct Families {
    // One-based, zero terminates a chain.
    parent: Vec<usize>,
    pub(super) shared: Vec<Value>,
}
impl Families {
    pub(super) fn read(net: &SketchNetwork) -> Result<Self> {
        let mut slots = vec![[0; 2]; net.ellipses().len() + 1];
        for &rule in net.rules() {
            if let LinkedEllipseRadius {
                source,
                ellipse,
                major,
            } = rule
            {
                let a = net.ellipse(source)?;
                let b = net.ellipse(ellipse)?;
                ensure!(
                    source != ellipse
                        && a.construction == Some(true)
                        && b.arc.is_some()
                        && a.center == b.center,
                    "Linked radius needs a construction parent and a distinct arc sharing its center"
                );
                let slot = &mut slots[ellipse][usize::from(!major)];
                ensure!(*slot == 0, "Duplicate ellipse radius link");
                *slot = source;
            }
        }
        let mut parent = vec![0; slots.len()];
        for (i, [a, b]) in slots.into_iter().enumerate() {
            ensure!(a == b, "Both arc radii must link to the same source");
            if a == 0 {
                continue;
            }
            let src = net.ellipse(a)?;
            let child = net.ellipse(i)?;
            ensure!(
                net.rules().iter().any(|rule| matches!(*rule,
                EllipseAxes{ellipses:[u,v],major:[true,true],perpendicular:false}
                if [u,v]==[i,a] || [u,v]==[a,i])),
                "Linked arc needs parallel major axes to the source"
            );
            ensure!(
                same_support(src, child),
                "Linked arc does not match the source ellipse"
            );
            if let Some(outer) = src.span(net)? {
                let inner = aligned_span(src, child, net)?.context("Expected trimmed arc")?;
                let (_, start, sweep) = outer.native();
                let (_, other, part) = inner.native();
                ensure!(
                    part < sweep - 1e-10
                        && [-TAU, 0., TAU]
                            .into_iter()
                            .any(|d| other + d >= start - 1e-10
                                && other + d + part <= start + sweep + 1e-10),
                    "Arc must be strictly trimmed within the source sweep"
                );
            }
            parent[i] = a;
        }
        // Every edge strictly reduces sweep, so no chain can be cyclic.
        // A child already has a driver on each radius. An additional
        // literal is not a valid way of constraining a free parent.
        for &rule in net.rules() {
            if let EllipseRadius { ellipse, .. } = rule {
                net.ellipse(ellipse)?;
                ensure!(
                    parent[ellipse] == 0,
                    "Dimension the source ellipse, not a linked child radius"
                );
            }
        }
        Ok(Self {
            parent,
            ..Default::default()
        })
    }
    pub(super) fn child(&self, i: usize) -> bool {
        self.parent[i] != 0
    }
    pub(super) fn root(&self, mut i: usize) -> usize {
        while self.child(i) {
            i = self.parent[i]
        }
        i
    }
    fn ancestor(&self, elder: usize, mut child: usize) -> bool {
        while self.child(child) {
            child = self.parent[child];
            if child == elder {
                return true;
            }
        }
        false
    }
    pub(super) fn check_pair(&self, net: &SketchNetwork, i: usize, j: usize) -> Result<()> {
        let a = net.ellipse(i)?;
        let b = net.ellipse(j)?;
        if !same_support(a, b) || self.ancestor(i, j) || self.ancestor(j, i) {
            return Ok(());
        }
        ensure!(
            matches!((a.span(net)?,aligned_span(a,b,net)?),(Some(x),Some(y)) if !x.overlaps(y)),
            "Duplicate ellipse or overlapping elliptical arcs"
        );
        Ok(())
    }
    pub(super) fn report(&self) -> Vec<Value> {
        (1..self.parent.len())
            .filter(|&i| self.child(i))
            .map(|i| json!({"ellipse":i,"source":self.parent[i],"root":self.root(i)}))
            .collect()
    }
}
fn same_support(a: &IndexedEllipse, b: &IndexedEllipse) -> bool {
    a.center == b.center
        && (a.major_radius_mm - b.major_radius_mm).abs() <= FIT
        && (a.minor_radius_mm - b.minor_radius_mm).abs() <= FIT
        && dot(a.axis(true), b.axis(false)).abs() <= RANK
}
// Equivalent major axes just across the 0/180 seam can point in opposite
// directions. Compare intervals in one parameter frame.
fn aligned_span(
    a: &IndexedEllipse,
    b: &IndexedEllipse,
    net: &SketchNetwork,
) -> Result<Option<elliptical_arc::Span>> {
    let mut span = b.span(net)?;
    if let Some(s) = &mut span
        && dot(a.axis(true), b.axis(true)) < 0.
    {
        s.start = (s.start + PI).rem_euclid(TAU);
    }
    Ok(span)
}

struct Radius {
    index: usize,
    ellipse: usize,
    major: bool,
    driven: bool,
    name: String,
    par: Obj,
    dim: Obj,
}

pub(super) struct Radii(Vec<Radius>);
impl Radii {
    pub(super) fn read(native: &NativeSketch) -> Result<Self> {
        let mut entries = Vec::new();
        if !native.ellipses.is_empty() {
            for (i, c) in native::group(&native.sketch, "DimensionConstraints", 256)?
                .iter()
                .enumerate()
            {
                if c.int("Type")? != 83924224 {
                    continue;
                }
                let d = c.interface(crate::com::Dispatch::EllipseRadiusDimConstraint)?;
                let ellipse = native::locate(&native.ellipses, &d.obj("Entity")?)?;
                let par = d.obj("Parameter")?;
                entries.push(Radius {
                    index: i + 1,
                    ellipse,
                    major: d.flag("MajorRadius")?,
                    driven: d.flag("Driven")?,
                    name: par.text("Name")?,
                    par,
                    dim: d,
                });
            }
        }
        Ok(Self(entries))
    }
    // Completing a trimmed ellipse must convert its existing reference
    // dimension in place. Adding another radius would overconstrain it.
    pub(super) fn promote_source(
        &mut self,
        net: &SketchNetwork,
        ellipse: usize,
        major: bool,
    ) -> Result<Option<Obj>> {
        let mut children = Vec::new();
        for &rule in net.rules() {
            if let LinkedEllipseRadius {
                source,
                ellipse: child,
                major: axis,
            } = rule
                && source == ellipse
                && axis == major
            {
                children.push(self.driver(child, major)?);
            }
        }
        if children.is_empty() {
            return Ok(None);
        }
        let mut sources = self
            .0
            .iter()
            .enumerate()
            .filter(|(_, r)| r.ellipse == ellipse && r.major == major);
        let (idx, src) = sources.next().context("Missing linked radius source")?;
        ensure!(
            sources.next().is_none()
                && src.driven
                && src.dim.flag("Driven")?
                && src.dim.obj("Parameter")?.same(&src.par)?,
            "Expected one reviewed reference radius"
        );
        let users = native::group(&src.par, "Dependents", 8192)?;
        ensure!(
            users.len() == children.len(),
            "Radius source has other dependents"
        );
        for child in children {
            let mut hits = 0;
            for user in &users {
                if user.same(&child.par)? {
                    hits += 1;
                }
            }
            ensure!(
                hits == 1 && child.par.text("Expression")?.trim() == src.name,
                "Unexpected dependent on reference radius {}",
                src.name
            );
        }
        let dim = src.dim.clone();
        let entity = dim.obj("Entity")?;
        dim.set("Driven", false)?;
        // Inventor replaces ReferenceParameter with a new ModelParameter.
        // Only accept that single identity change on the original dimension.
        let par = dim.obj("Parameter")?;
        ensure!(
            !dim.flag("Driven")?
                && dim.flag("MajorRadius")? == major
                && dim.obj("Entity")?.same(&entity)?
                && par.text("Name")? == src.name,
            "Radius promotion changed the dimension binding"
        );
        self.0[idx].par = par;
        self.0[idx].driven = false;
        Ok(Some(dim))
    }
    fn driver(&self, ellipse: usize, major: bool) -> Result<&Radius> {
        let mut found = self
            .0
            .iter()
            .filter(|r| r.ellipse == ellipse && r.major == major && !r.driven);
        let dim = found.next().context("Missing arc radius driver")?;
        ensure!(
            found.next().is_none(),
            "Multiple drivers on the same arc radius"
        );
        Ok(dim)
    }
    // A single dependency is insufficient: e.g. 2*d1-20 mm can have the
    // same current value as d1 but a different derivative.
    fn direct(&self, child: &Radius) -> Result<Option<&Radius>> {
        let expr = child.par.text("Expression")?;
        let Some(src) = self.0.iter().find(|r| {
            r.major == child.major && r.ellipse != child.ellipse && r.name == expr.trim()
        }) else {
            return Ok(None);
        };
        verify_radius_source(&child.par, &src.par)?;
        Ok(Some(src))
    }
    pub(super) fn decode(
        &self,
        net: &SketchNetwork,
        rule: &mut SketchRule,
        origin: &mut Value,
    ) -> Result<()> {
        let EllipseRadius { ellipse, major } = *rule else {
            return Ok(());
        };
        let b = net.ellipse(ellipse)?;
        if b.arc.is_none() {
            return Ok(());
        }
        let child = self.driver(ellipse, major)?;
        if let Some(src) = self.direct(child)? {
            let a = net.ellipse(src.ellipse)?;
            if a.construction == Some(true) && same_support(a, b) {
                *rule = LinkedEllipseRadius {
                    source: src.ellipse,
                    ellipse,
                    major,
                };
                origin["radius_source"] = json!({"dimension":src.index,"ellipse":src.ellipse,
                    "parameter":src.name,"reference":src.driven});
            }
        }
        Ok(())
    }
    fn source(&self, source: usize, major: bool) -> Option<&Radius> {
        self.0
            .iter()
            .filter(|r| r.ellipse == source && r.major == major)
            .min_by_key(|r| r.driven)
    }
}
impl NativeSketch {
    pub(super) fn bind_radii(
        &self,
        x: &Ctx<'_>,
        net: &SketchNetwork,
        params: &mut [Value],
    ) -> Result<()> {
        // Parameter names can change while creating the sketch. Resolve
        // all references only after every driving dimension has its name.
        let mut table = Radii::read(self)?;
        for &rule in net.rules() {
            let LinkedEllipseRadius {
                ellipse,
                source,
                major,
            } = rule
            else {
                continue;
            };
            if table.source(source, major).is_none() {
                let a = net.ellipse(source)?;
                let pos = minus(
                    net.point(a.center)?,
                    scale(a.axis(major), -a.radius(major) - 12.),
                );
                let d = self.sketch.obj("DimensionConstraints")?.make(
                    "AddEllipseRadius",
                    vec![
                        index(&self.ellipses, source)?.as_arg(),
                        major.into(),
                        x.p2(pos)?.as_arg(),
                        true.into(),
                        true.into(),
                    ],
                )?;
                ensure!(d.flag("Driven")?, "Expected a source reference dimension");
                table = Radii::read(self)?;
            }
            let src = table
                .source(source, major)
                .context("Missing source radius")?;
            let child = table.driver(ellipse, major)?;
            child.par.set("Expression", src.name.as_str())?;
            let data = params
                .iter_mut()
                .find(|d| d["name"] == child.name)
                .context("Unknown linked dimension")?;
            data["expression"] = json!(child.par.text("Expression")?);
            data["source_parameter"] = json!(src.name);
            data["source_reference"] = json!(src.driven);
        }
        Ok(())
    }
    pub(super) fn verify_radii(&self, net: &SketchNetwork, original: Option<&Radii>) -> Result<()> {
        let after = Radii::read(self)?;
        for &rule in net.rules() {
            let LinkedEllipseRadius {
                ellipse,
                source,
                major,
            } = rule
            else {
                continue;
            };
            let p = after.driver(ellipse, major)?;
            let src = after.direct(p)?.context("Lost ellipse radius link")?;
            ensure!(
                src.ellipse == source
                    && (src.par.number("Value")? - p.par.number("Value")?).abs() <= 1e-6,
                "Wrong source or value after solving linked arc"
            );
            if let Some(before) = original {
                let old = before.driver(ellipse, major)?;
                let from = before
                    .0
                    .iter()
                    .find(|r| r.name == src.name)
                    .context("Changed ellipse source parameter")?;
                ensure!(
                    p.par.same(&old.par)? && src.par.same(&from.par)? && src.driven == from.driven,
                    "Completion rebound an existing ellipse dimension"
                );
            }
        }
        Ok(())
    }
}
