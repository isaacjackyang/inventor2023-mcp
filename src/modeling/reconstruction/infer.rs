use super::outline::{Segment, inside, signed_area};
use super::transverse::{CrossHole, Opening};
use super::*;
#[derive(Clone, Copy, Serialize)]
pub(super) struct Frame {
    pub x: P3,
    pub y: P3,
    pub z: P3,
}
impl Frame {
    pub(super) fn new(axis: P3, x: Option<P3>) -> Result<Self> {
        let z = unit(axis)?;
        let x = x.unwrap_or(if z[0].abs() < 0.999999 {
            [1., 0., 0.]
        } else {
            [0., 1., 0.]
        });
        let y = unit(cross(z, unit(x)?)).context("X direction parallel to axis")?;
        Ok(Self {
            x: cross(y, z),
            y,
            z,
        })
    }
    pub fn world(self, p: P2, z: f64) -> P3 {
        add(add(mul(self.x, p[0]), mul(self.y, p[1])), mul(self.z, z))
    }
    pub fn xy(self, p: P3) -> P2 {
        [dot(p, self.x), dot(p, self.y)]
    }
}
pub(super) fn gap(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
pub(super) fn side(a: P2, b: P2, c: P2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}
fn lines(points: &[P2]) -> impl Iterator<Item = (P2, P2)> + '_ {
    points
        .iter()
        .copied()
        .zip(points.iter().copied().cycle().skip(1))
}
pub(super) fn seg_dist(p: P2, a: P2, b: P2) -> f64 {
    let (x, y) = (b[0] - a[0], b[1] - a[1]);
    let k = (((p[0] - a[0]) * x + (p[1] - a[1]) * y) / (x * x + y * y)).clamp(0., 1.);
    gap(p, [a[0] + k * x, a[1] + k * y])
}
pub(super) fn area(p: &[P2]) -> Result<f64> {
    for (i, (a, b)) in lines(p).enumerate() {
        ensure!(gap(a, b) > EPS, "Zero-length side");
        for (j, (c, d)) in lines(p).enumerate().skip(i + 2) {
            if i == 0 && j == p.len() - 1 {
                continue;
            }
            ensure!(
                (side(a, b, c) * side(a, b, d) >= 0. || side(c, d, a) * side(c, d, b) >= 0.)
                    && seg_dist(c, a, b)
                        .min(seg_dist(d, a, b))
                        .min(seg_dist(a, c, d))
                        .min(seg_dist(b, c, d))
                        > EPS,
                "Intersecting polygon"
            );
        }
    }
    let v = lines(p).map(|(a, b)| side(p[0], a, b)).sum::<f64>().abs() * 0.5;
    ensure!(v > EPS, "Degenerate outline");
    Ok(v)
}
#[derive(Clone, Copy, Debug, Serialize)]
pub(in crate::modeling) struct Disk {
    pub center: P2,
    pub radius: f64,
}
impl Disk {
    pub fn area(self) -> f64 {
        PI * self.radius.powi(2)
    }
    fn inside(self, other: Self) -> bool {
        gap(self.center, other.center) + self.radius < other.radius - EPS
    }
    fn apart(self, other: Self) -> bool {
        gap(self.center, other.center) > self.radius + other.radius + EPS
    }
    pub(super) fn same(self, other: Self) -> bool {
        gap(self.center, other.center) < EPS && (self.radius - other.radius).abs() < EPS
    }
}
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum Profile {
    Polygon(Vec<P2>),
    Mixed(Vec<Segment>),
    Round(Disk),
}
impl Profile {
    fn segments(&self) -> Vec<Segment> {
        match self {
            Self::Polygon(p) => lines(p)
                .map(|(start, end)| Segment {
                    start,
                    end,
                    arc: None,
                })
                .collect(),
            Self::Mixed(s) => s.clone(),
            Self::Round(_) => vec![],
        }
    }
    fn surrounds(&self, d: Disk) -> bool {
        if let Self::Round(o) = self {
            return d.inside(*o);
        }
        let s = self.segments();
        inside(&s, d.center) && s.iter().all(|e| e.distance(d.center) > d.radius + EPS)
    }
    pub fn area(&self) -> Result<f64> {
        match self {
            Self::Polygon(p) => area(p),
            Self::Mixed(s) => Ok(signed_area(s).abs()),
            Self::Round(d) => Ok(d.area()),
        }
    }
}
#[derive(Clone, Debug, Serialize)]
pub(super) struct Layer {
    pub section: Profile,
    pub bottom: f64,
    pub top: f64,
}
impl Layer {
    pub fn volume(&self) -> Result<f64> {
        Ok((self.top - self.bottom) * self.section.area()?)
    }
}
#[derive(Clone, Copy, Debug, Serialize)]
pub(super) struct Taper {
    pub narrow_radius: f64,
    pub entry_high: bool,
    pub angle_deg: f64,
}
#[derive(Clone, Copy, Debug, Serialize)]
pub(super) struct Band {
    pub disk: Disk,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub taper: Option<Taper>,
    pub lo: f64,
    pub hi: f64,
}
impl Band {
    fn volume(self) -> f64 {
        let area = if let Some(t) = self.taper {
            let (a, b) = (t.narrow_radius, self.disk.radius);
            PI * (a * a + a * b + b * b) / 3.
        } else {
            self.disk.area()
        };
        (self.hi - self.lo) * area
    }
    fn same_axis(self, other: Self) -> bool {
        gap(self.disk.center, other.disk.center) < EPS
    }
}
#[derive(Clone, Debug, Serialize)]
pub(super) struct Bore {
    pub feature: String,
    pub shaft: Band,
    pub recess: Option<Band>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub steps: Vec<Band>,
    /// Additional stages from the throat towards the second opening or the blind end.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub opposite: Vec<Band>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tip: Option<Band>,
    pub from_top: bool,
    pub through: bool,
}
impl Bore {
    pub fn bands(&self) -> impl Iterator<Item = Band> {
        std::iter::once(self.shaft)
            .chain(self.steps.iter().copied())
            .chain(self.recess)
            .chain(self.tip)
            .chain(self.opposite.iter().copied())
    }
    pub fn span(&self) -> [f64; 2] {
        self.bands()
            .fold([self.shaft.lo, self.shaft.hi], |[a, b], s| {
                [a.min(s.lo), b.max(s.hi)]
            })
    }
}
#[derive(Serialize)]
pub(super) struct Model {
    pub frame: Frame,
    pub stock: Layer,
    pub bosses: Vec<Layer>,
    pub pockets: Vec<Layer>,
    pub holes: Vec<Bore>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub cross_holes: Vec<CrossHole>,
}
impl Model {
    fn solids(&self) -> impl Iterator<Item = &Layer> {
        std::iter::once(&self.stock).chain(&self.bosses)
    }
    pub fn volume(&self) -> Result<f64> {
        let mut volume = -self.cross_holes.iter().map(CrossHole::volume).sum::<f64>();
        for cut in &self.pockets {
            volume -= cut.volume()?;
        }
        for s in self.solids() {
            volume += s.volume()?
        }
        Ok(volume
            - self
                .holes
                .iter()
                .flat_map(Bore::bands)
                .map(Band::volume)
                .sum::<f64>())
    }
    fn open(&self, z: f64, d: Disk, up: bool) -> bool {
        let probe = z + if up { EPS } else { -EPS };
        !self
            .solids()
            .any(|s| s.bottom < probe && probe < s.top && s.section.surrounds(d))
    }
    fn check_pockets(&self) -> Result<()> {
        if self.pockets.is_empty() {
            return Ok(());
        }
        let border = self.stock.section.segments();
        let mut prior: Vec<Vec<Segment>> = vec![];
        let mut edge_count = border.len();
        for layer in &self.pockets {
            ensure!(
                layer.bottom >= self.stock.bottom - EPS
                    && layer.top <= self.stock.top + EPS
                    && ((layer.bottom - self.stock.bottom).abs() < EPS
                        || (layer.top - self.stock.top).abs() < EPS),
                "Pocket must open on a stock end"
            );
            let p = layer.section.segments();
            edge_count += p.len();
            ensure!(edge_count <= 4096, "Pocket edge budget exceeded");
            ensure!(!p.is_empty(), "Missing pocket profile");
            if let Profile::Round(d) = self.stock.section {
                ensure!(
                    p.iter().all(|s| s.farthest(d.center) < d.radius - EPS),
                    "Pocket crosses round stock"
                );
            }
            let bosses = self.bosses.iter().filter_map(|b| match b.section {
                Profile::Round(d) => Some(d),
                _ => None,
            });
            let holes = self.holes.iter().flat_map(Bore::bands).map(|h| h.disk);
            for disk in bosses.chain(holes) {
                ensure!(
                    !layer.section.surrounds(disk)
                        && p.iter()
                            .all(|s| s.distance(disk.center) > disk.radius + EPS),
                    "Pocket intersects a bore or boss in projection"
                );
            }
            let separate =
                |s: &[Segment]| s.iter().all(|e| p.iter().all(|q| e.separate(*q, false)));
            ensure!(
                border.is_empty() || (inside(&border, p[0].start) && separate(&border)),
                "Pocket crosses stock"
            );
            for q in &prior {
                ensure!(
                    separate(q) && !inside(q, p[0].start) && !inside(&p, q[0].start),
                    "Pockets must be separate and internal"
                );
            }
            prior.push(p);
        }
        Ok(())
    }
    fn check_holes(&self) -> Result<()> {
        let bands = self.holes.iter().flat_map(Bore::bands).collect::<Vec<_>>();
        for (i, h) in bands.iter().enumerate() {
            ensure!(h.lo + EPS < h.hi, "Invalid hole interval");
            let mut covered = 0.;
            for s in self.solids() {
                let depth = s.top.min(h.hi) - s.bottom.max(h.lo);
                if depth <= EPS {
                    continue;
                }
                if let Profile::Round(b) = s.section
                    && b.apart(h.disk)
                {
                    continue;
                }
                ensure!(
                    s.section.surrounds(h.disk),
                    "Bore breaks through a side or boss"
                );
                covered += depth;
            }
            ensure!(
                (covered - (h.hi - h.lo)).abs() < EPS,
                "Bore extends outside stock"
            );
            for other in &bands[..i] {
                let overlap = other.hi.min(h.hi) - other.lo.max(h.lo);
                ensure!(
                    overlap < -EPS
                        || h.disk.apart(other.disk)
                        || (overlap.abs() < EPS && h.same_axis(*other)),
                    "Holes overlap or touch"
                );
            }
        }
        for hole in &self.holes {
            ensure!(
                hole.shaft.taper.is_none(),
                "Taper requires a cylindrical bore"
            );
            if let Some(tip) = hole.tip {
                let t = tip.taper.context("Missing drill point")?;
                ensure!(
                    !hole.through
                        && t.narrow_radius == 0.
                        && t.entry_high == hole.from_top
                        && tip.disk.same(hole.shaft.disk),
                    "Invalid drill point"
                );
            }
            for (path, positive) in [
                (
                    hole.steps
                        .iter()
                        .copied()
                        .chain(hole.recess)
                        .collect::<Vec<_>>(),
                    hole.from_top,
                ),
                (hole.opposite.clone(), !hole.from_top),
            ] {
                let mut prior = hole.shaft;
                for (i, step) in path.iter().enumerate() {
                    let gap = if positive {
                        step.lo - prior.hi
                    } else {
                        prior.lo - step.hi
                    };
                    ensure!(
                        gap.abs() < EPS && step.disk.radius + EPS >= hole.shaft.disk.radius,
                        "Invalid throat or shoulder"
                    );
                    if let Some(t) = step.taper {
                        let expanding = t.entry_high == positive;
                        let (start, end) = if expanding {
                            (t.narrow_radius, step.disk.radius)
                        } else {
                            (step.disk.radius, t.narrow_radius)
                        };
                        ensure!(
                            prior.taper.is_none()
                                && t.narrow_radius > EPS
                                && step.disk.radius > t.narrow_radius + EPS
                                && (start - prior.disk.radius).abs() < EPS,
                            "Taper must start on a matching cylinder"
                        );
                        if let Some(next) = path.get(i + 1) {
                            ensure!(
                                next.taper.is_none() && (end - next.disk.radius).abs() < EPS,
                                "Internal taper must end on a matching cylinder"
                            );
                        } else {
                            ensure!(expanding, "Countersink must expand at the opening");
                        }
                    } else if prior.taper.is_none() {
                        ensure!(
                            (step.disk.radius - prior.disk.radius).abs() > EPS,
                            "Merged bore step"
                        );
                    }
                    prior = *step;
                }
            }
            let [low, high] = hole.span();
            let inlet = hole.recess.unwrap_or(hole.shaft).disk;
            ensure!(
                self.open(if hole.from_top { high } else { low }, inlet, hole.from_top),
                "Inaccessible hole entry"
            );
            let exit = self.open(
                if hole.from_top { low } else { high },
                hole.opposite.last().copied().unwrap_or(hole.shaft).disk,
                !hole.from_top,
            );
            ensure!(hole.through == exit, "Inconsistent bore exit");
        }
        Ok(())
    }
    pub(super) fn add_bores(&mut self, mut inner: Vec<Band>) -> Result<()> {
        inner.sort_by(|a, b| {
            a.lo.total_cmp(&b.lo)
                .then(a.disk.center[0].total_cmp(&b.disk.center[0]))
                .then(a.disk.center[1].total_cmp(&b.disk.center[1]))
        });
        while !inner.is_empty() {
            let b = inner.remove(0);
            let mut group = vec![b];
            let mut high = b.hi;
            while let Some(i) = inner
                .iter()
                .position(|r| b.same_axis(*r) && (r.lo - high).abs() < EPS)
            {
                let next = inner.remove(i);
                group.push(next);
                high = next.hi;
            }
            ensure!(group.len() <= 32, "Use at most 32 coaxial bore stages");
            let top = self.open(high, group.last().context("Empty bore")?.disk, true);
            let bottom = self.open(b.lo, b.disk, false);
            ensure!(top || bottom, "Enclosed cavity");
            let from_top = top
                && (!bottom
                    || group.len() == 1
                    || b.disk.radius < group.last().context("Missing opening")?.disk.radius);
            if !from_top {
                group.reverse();
            }
            let tip = group[0]
                .taper
                .is_some_and(|t| t.narrow_radius == 0.)
                .then(|| group.remove(0));
            ensure!(
                !group.is_empty(),
                "A drill point must join a cylindrical shaft"
            );
            let narrowest = group
                .iter()
                .filter(|s| s.taper.is_none())
                .map(|s| s.disk.radius)
                .min_by(f64::total_cmp)
                .context("Profile requires a cylindrical throat")?;
            let neck = group
                .iter()
                .position(|s| s.taper.is_none() && (s.disk.radius - narrowest).abs() < EPS)
                .context("Missing throat")?;
            ensure!(
                tip.is_none() || neck == 0,
                "Pointed groove requires the smallest diameter at depth"
            );
            let opposite = group.drain(..neck).rev().collect::<Vec<_>>();
            let shaft = group.remove(0);
            let recess = group.pop();
            self.holes.push(Bore {
                feature: format!("Bore{:03}", self.holes.len() + 1),
                shaft,
                steps: group,
                opposite,
                tip,
                recess,
                from_top,
                through: top && bottom,
            });
        }
        self.check_holes()
    }
    pub(super) fn resize(
        &mut self,
        edits: &[ResizeBore],
        stages: &[ResizeStage],
    ) -> Result<Vec<Value>> {
        let mut throats = BTreeMap::new();
        for edit in edits {
            ensure!(
                throats.insert(edit.feature.as_str(), edit).is_none(),
                "Duplicate bore edit"
            );
        }
        let mut requested = BTreeMap::new();
        for edit in stages {
            ensure!(
                requested.insert(edit.stage.as_str(), edit).is_none(),
                "Duplicate stage edit"
            );
        }
        for (i, h) in self.cross_holes.iter_mut().enumerate() {
            if let Some(ch) = throats.remove(format!("CrossBore{:03}", i + 1).as_str()) {
                ensure!(
                    (ch.expected_diameter_mm - 2. * h.radius).abs() < EPS,
                    "Stale bore diameter"
                );
                positive(ch.diameter_mm)?;
                h.radius = ch.diameter_mm / 2.;
            }
        }
        let mut report = vec![];
        for bore in &mut self.holes {
            bore.adjust(
                throats.remove(bore.feature.as_str()),
                &mut requested,
                &mut report,
            )?;
        }
        ensure!(
            requested.is_empty() && throats.is_empty(),
            "Unknown bore or stage"
        );
        self.check_holes()?;
        Ok(report)
    }
}

// A stage ID refers to the original order along local Z, independent of the
// direction of drilling. Do not resort edited stages to hide a crossed shoulder.
impl Bore {
    fn adjust(
        &mut self,
        throat: Option<&ResizeBore>,
        edits: &mut BTreeMap<&str, &ResizeStage>,
        out: &mut Vec<Value>,
    ) -> Result<()> {
        let old = self.shaft.disk.radius;
        let new = if let Some(change) = throat {
            ensure!(
                (change.expected_diameter_mm - 2. * old).abs() < EPS,
                "Stale bore diameter"
            );
            positive(change.diameter_mm)?;
            change.diameter_mm / 2.
        } else {
            old
        };
        let mut bands: Vec<_> = std::iter::once(&mut self.shaft)
            .chain(self.steps.iter_mut())
            .chain(self.recess.iter_mut())
            .chain(self.tip.iter_mut())
            .chain(self.opposite.iter_mut())
            .collect();
        bands.sort_by(|a, b| a.lo.total_cmp(&b.lo));
        let before: Vec<Band> = bands.iter().map(|v| **v).collect();
        let mut report = vec![];
        let mut edited = throat.is_some();
        for (i, b) in before.iter().enumerate() {
            let id = format!("{}Stage{:02}", self.feature, i + 1);
            let core = b.taper.is_none() && (b.disk.radius - old).abs() < EPS;
            let tip = b.taper.is_some_and(|t| t.narrow_radius == 0.);
            let movable = b.taper.is_none() && before.get(i + 1).is_some_and(|q| q.taper.is_none());
            let transition = b.taper.is_some() && !tip && i > 0 && i + 1 < before.len();
            let kind = if tip {
                "tip"
            } else if transition {
                "transition"
            } else if b.taper.is_some() {
                "countersink"
            } else if core {
                "throat"
            } else {
                "cylinder"
            };
            let mut info = json!({"feature":self.feature,"stage":id,"kind":kind,
                "expected_diameter_mm":2.*b.disk.radius,"expected_span_mm":[b.lo,b.hi],
                "can_set_diameter":!core && !tip && !transition,"can_move_high":movable});
            if let Some(t) = b.taper {
                info["angle_deg"] = json!(t.angle_deg);
            }
            report.push(info);
            if core {
                bands[i].disk.radius = new
            }
            if let Some(edit) = edits.remove(id.as_str()) {
                edited = true;
                ensure!(
                    (edit.expected_diameter_mm - 2. * b.disk.radius).abs() < EPS
                        && (edit.expected_span_mm[0] - b.lo).abs() < EPS
                        && (edit.expected_span_mm[1] - b.hi).abs() < EPS,
                    "Stale stage diameter or interval for {id}"
                );
                ensure!(
                    edit.diameter_mm.is_some() || edit.high_mm.is_some(),
                    "Empty stage edit"
                );
                if let Some(d) = edit.diameter_mm {
                    ensure!(
                        !core && !tip,
                        "Use bores to change the throat and drill point together"
                    );
                    ensure!(
                        !transition,
                        "Edit the cylinders on either side of the taper"
                    );
                    positive(d)?;
                    bands[i].disk.radius = d / 2.;
                }
                if let Some(z) = edit.high_mm {
                    ensure!(
                        movable && z.is_finite(),
                        "Move only an internal shoulder between cylinders"
                    );
                    bands[i].hi = z;
                    bands[i + 1].lo = z;
                }
            }
        }
        if edited {
            // A countersink anchors the mouth, a drill point anchors its base.
            for (i, b) in before.iter().enumerate() {
                let Some(mut t) = b.taper else { continue };
                let tangent = (t.angle_deg.to_radians() / 2.).tan();
                if t.narrow_radius == 0. {
                    bands[i].disk.radius = new;
                    let h = new / tangent;
                    if t.entry_high {
                        bands[i].lo = bands[i].hi - h;
                    } else {
                        bands[i].hi = bands[i].lo + h;
                    }
                } else {
                    let j = if t.entry_high {
                        i.checked_sub(1)
                    } else {
                        i.checked_add(1)
                    }
                    .context("Invalid countersink direction")?;
                    t.narrow_radius = bands
                        .get(j)
                        .context("Missing countersink neck")?
                        .disk
                        .radius;
                    // Keep the wide end fixed axially. Both radii follow the adjacent lands.
                    if i > 0 && i + 1 < bands.len() {
                        let wide = if t.entry_high { i + 1 } else { i - 1 };
                        bands[i].disk.radius = bands[wide].disk.radius;
                    }
                    let h = (bands[i].disk.radius - t.narrow_radius) / tangent;
                    ensure!(h > EPS, "Edit removes tapered section");
                    if t.entry_high {
                        bands[i].lo = bands[i].hi - h;
                        bands[j].hi = bands[i].lo;
                    } else {
                        bands[i].hi = bands[i].lo + h;
                        bands[j].lo = bands[i].hi;
                    }
                    bands[i].taper = Some(t);
                }
            }
        }
        for (i, b) in bands.iter().enumerate() {
            ensure!(b.lo + EPS < b.hi, "Reversed or collapsed stage after edit");
            if b.taper.is_none() && before[i].disk.radius - old >= EPS {
                ensure!(
                    b.disk.radius > new + EPS,
                    "Edit would remove the bore throat"
                );
            }
            if i > 0 {
                let previous = &bands[i - 1];
                ensure!((previous.hi - b.lo).abs() < EPS, "Disconnected stages");
                if previous.taper.is_none() && b.taper.is_none() {
                    let sign = (before[i].disk.radius - before[i - 1].disk.radius).signum();
                    ensure!(
                        sign * (b.disk.radius - previous.disk.radius) > EPS,
                        "Edit removes or reverses a shoulder"
                    );
                }
            }
            let wide = 2. * b.disk.radius;
            let ends = match b.taper {
                Some(t) if t.entry_high => [2. * t.narrow_radius, wide],
                Some(t) => [wide, 2. * t.narrow_radius],
                None => [wide, wide],
            };
            report[i]["end_diameters_mm"] = json!(ends);
            report[i]["diameter_mm"] = json!(wide);
            report[i]["span_mm"] = json!([b.lo, b.hi]);
            report[i]["removed_mm3"] = json!(b.volume());
        }
        out.extend(report);
        Ok(())
    }
}

struct Rim {
    disk: Disk,
    z: f64,
    positive: bool,
}
struct Caps {
    rings: Vec<Rim>,
    polygons: Vec<(Profile, f64, bool)>,
    partial: Vec<Wall>,
    openings: Vec<Opening>,
    sides: Vec<Vec<P3>>,
    volume: f64,
}
impl Caps {
    fn read(b: &Body, f: Frame) -> Result<Self> {
        let mut result = Self {
            rings: vec![],
            polygons: vec![],
            partial: vec![],
            openings: vec![],
            sides: vec![],
            volume: 0.,
        };
        for face in &b.planes {
            if !parallel(face.n, f.z) {
                ensure!(dot(face.n, f.z).abs() < 1e-7, "Sloped side");
                let mut panel = None;
                let blind_end = matches!(&face.loops[..], [Boundary3::Circle(..)]);
                for boundary in &face.loops {
                    match boundary {
                        Boundary3::Polygon(p) => {
                            ensure!(
                                p.len() == 4 && panel.is_none(),
                                "Side must be a four-edge extrusion"
                            );
                            panel = Some(p.clone());
                        }
                        Boundary3::Circle(center, r) => {
                            result.openings.push(Opening {
                                center: *center,
                                normal: face.n,
                                radius: *r,
                                blind_end,
                            });
                        }
                        _ => bail!("Non-axial side"),
                    }
                }
                if !blind_end {
                    result.sides.push(panel.context("Missing flat side")?)
                }
                continue;
            }
            let positive = dot(face.n, f.z) > 0.;
            let mut contours = vec![];
            for wire in &face.loops {
                let (point, profile) = match wire {
                    Boundary3::Mixed(edges) => (
                        edges[0].ends().0,
                        Profile::Mixed(outline::project(edges, f)?),
                    ),
                    Boundary3::Polygon(p) => {
                        (p[0], Profile::Polygon(p.iter().map(|&q| f.xy(q)).collect()))
                    }
                    Boundary3::Circle(c, r) => (
                        *c,
                        Profile::Round(Disk {
                            center: f.xy(*c),
                            radius: *r,
                        }),
                    ),
                };
                contours.push((profile.area()?, profile, dot(point, f.z)));
            }
            contours.sort_by(|a, b| b.0.total_cmp(&a.0));
            let (_, outer, z) = contours.first().context("Empty cap")?;
            let mut net = 0.;
            for (i, (value, profile, height)) in contours.iter().enumerate() {
                ensure!((height - z).abs() < EPS, "Unequal cap heights");
                let external = i == 0;
                net += if external { *value } else { -value };
                let positive = positive == external;
                match profile {
                    Profile::Polygon(_) | Profile::Mixed(_) => {
                        result.polygons.push((profile.clone(), *z, positive))
                    }
                    Profile::Round(disk) => {
                        if !external {
                            ensure!(
                                outer.surrounds(*disk)
                                    && contours[1..i].iter().all(|(_, q, _)| match q {
                                        Profile::Polygon(_) | Profile::Mixed(_) => true,
                                        Profile::Round(d) => d.apart(*disk),
                                    }),
                                "Invalid cap ring or overlapping openings"
                            )
                        }
                        result.rings.push(Rim {
                            disk: *disk,
                            z: *z,
                            positive,
                        });
                    }
                }
            }
            ensure!(net > EPS, "Empty cap");
            result.volume += if positive { net * z } else { -net * z };
        }
        Ok(result)
    }
    fn rim(&mut self, d: Disk, z: f64, positive: bool) -> Result<()> {
        let i = self
            .rings
            .iter()
            .position(|r| r.disk.same(d) && (r.z - z).abs() < EPS && r.positive == positive)
            .context("No matching oriented rim on cap")?;
        self.rings.swap_remove(i);
        Ok(())
    }
    fn stock(
        &mut self,
        f: Frame,
        outer: &mut Vec<Layer>,
        pockets: &mut Vec<Layer>,
    ) -> Result<Layer> {
        let mut stock = None;
        while let Some((p, za, positive)) = self.polygons.pop() {
            let segments = p.segments();
            let j = self
                .polygons
                .iter()
                .position(|(q, _, up)| {
                    let other = q.segments();
                    positive != *up
                        && segments.len() == other.len()
                        && segments.iter().all(|s| other.iter().any(|t| s.matches(*t)))
                })
                .context("Polygon ends have different outlines")?;
            let (_, zb, _) = self.polygons.swap_remove(j);
            let (bottom, top) = (za.min(zb), za.max(zb));
            ensure!(top - bottom > EPS, "Zero polygon depth");
            let external = positive == (za > zb);
            let ccw = signed_area(&segments) > 0.;
            for Segment {
                start: a,
                end: b,
                arc,
            } in segments
            {
                if let Some(arc) = arc {
                    let convex = ccw == (arc.sweep_rad > 0.);
                    let [ca, cb] = [za, zb].map(|z| f.world(arc.disk.center, z));
                    let wall = self
                        .partial
                        .iter_mut()
                        .find(|w| {
                            w.inward != (external == convex)
                                && (w.r - arc.disk.radius).abs() < EPS
                                && ((close(w.a, ca) && close(w.b, cb))
                                    || (close(w.a, cb) && close(w.b, ca)))
                        })
                        .context("Missing curved side")?;
                    wall.sweep -= arc.sweep_rad.abs();
                    let mid = f.world(arc.mid(), za);
                    wall.moment = sub(
                        wall.moment,
                        mul(unit(sub(mid, ca))?, 2. * (arc.sweep_rad.abs() / 2.).sin()),
                    );
                    continue;
                }
                let expected = [
                    f.world(a, za),
                    f.world(a, zb),
                    f.world(b, za),
                    f.world(b, zb),
                ];
                let side = self
                    .sides
                    .iter()
                    .position(|s| expected.iter().all(|&pt| s.iter().any(|&v| close(pt, v))))
                    .context("Missing polygon side")?;
                self.sides.swap_remove(side);
            }
            let layer = Layer {
                section: p,
                bottom,
                top,
            };
            if positive == (za > zb) {
                ensure!(
                    stock.replace(layer).is_none(),
                    "Multiple polygonal stock layers"
                );
            } else {
                pockets.push(layer)
            }
        }
        ensure!(
            self.partial
                .iter()
                .all(|w| w.sweep.abs() < 1e-6 && select::norm(w.moment) < 1e-6),
            "Unmatched curved sides"
        );
        ensure!(self.sides.is_empty(), "Unmatched vertical sides");
        if let Some(layer) = stock {
            return Ok(layer);
        }
        outer.sort_by(|a, b| {
            a.section
                .area()
                .unwrap_or_default()
                .total_cmp(&b.section.area().unwrap_or_default())
        });
        outer.pop().context("Missing solid stock")
    }
}
fn reconstruct(body: &Body, frame: Frame) -> Result<Model> {
    let mut caps = Caps::read(body, frame)?;
    let mut outer = vec![];
    let mut inner = vec![];
    for w in body.walls.iter().filter(|w| w.end_r > w.r) {
        ensure!(
            w.inward
                && parallel(unit(sub(w.a, w.b))?, frame.z)
                && (w.sweep - TAU).abs() < 1e-6
                && select::norm(w.moment) < 1e-6,
            "Expected a complete axial countersink"
        );
        let (a, b) = (dot(w.a, frame.z), dot(w.b, frame.z));
        let narrow = Disk {
            center: frame.xy(w.a),
            radius: w.r,
        };
        let wide = Disk {
            center: frame.xy(w.b),
            radius: w.end_r,
        };
        let entry_high = b > a;
        // Both a drill point and an internal taper share the wide rim with
        // a cylindrical wall. Reserve it for that wall, never a second cone.
        let at_cap = caps
            .rings
            .iter()
            .any(|r| r.disk.same(wide) && (r.z - b).abs() < EPS && r.positive != entry_high);
        if w.r == 0. || !at_cap {
            ensure!(
                body.walls.iter().any(|c| {
                    if !(c.inward
                        && c.r == c.end_r
                        && (c.sweep - TAU).abs() < 1e-6
                        && (c.r - wide.radius).abs() < EPS)
                    {
                        return false;
                    }
                    [(c.a, c.b), (c.b, c.a)].iter().any(|&(near, far)| {
                        select::norm(sub(near, w.b)) < EPS
                            && ((dot(far, frame.z) > b) == entry_high)
                    })
                }),
                "Missing adjoining cylindrical wall at the wide end"
            );
            caps.rings.push(Rim {
                disk: wide,
                z: b,
                positive: entry_high,
            });
        } else {
            caps.rim(wide, b, !entry_high)?;
        }
        if w.r > 0. {
            caps.rings.push(Rim {
                disk: narrow,
                z: a,
                positive: !entry_high,
            });
        }
        let band = Band {
            disk: wide,
            lo: a.min(b),
            hi: a.max(b),
            taper: Some(Taper {
                narrow_radius: w.r,
                entry_high,
                angle_deg: 2. * (w.end_r - w.r).atan2((b - a).abs()).to_degrees(),
            }),
        };
        // Integral of z*n_z over the inward sloping face.
        caps.volume += (b * wide.area() - a * narrow.area()) * (b - a).signum() - band.volume();
        inner.push(band);
    }
    let mut cross_walls = vec![];
    for w in body.walls.iter().filter(|w| w.end_r == w.r) {
        if dot(unit(sub(w.a, w.b))?, frame.z).abs() < 1e-7 {
            cross_walls.push(*w);
            continue;
        }
        ensure!(
            w.sweep <= TAU + 1e-6 && parallel(unit(sub(w.a, w.b))?, frame.z),
            "Invalid or transverse cylinder"
        );
        if w.sweep < TAU - 1e-6 {
            caps.partial.push(*w);
            continue;
        }
        ensure!(select::norm(w.moment) < 1e-6, "Incomplete cylinder");
        let disk = Disk {
            center: frame.xy(w.a),
            radius: w.r,
        };
        let mut z = [dot(w.a, frame.z), dot(w.b, frame.z)];
        z.sort_by(f64::total_cmp);
        caps.rim(disk, z[0], w.inward)?;
        caps.rim(disk, z[1], !w.inward)?;
        if w.inward {
            inner.push(Band {
                disk,
                taper: None,
                lo: z[0],
                hi: z[1],
            })
        } else {
            outer.push(Layer {
                section: Profile::Round(disk),
                bottom: z[0],
                top: z[1],
            })
        }
    }
    ensure!(caps.rings.is_empty(), "Unmatched openings");
    let mut pockets = vec![];
    let stock = caps.stock(frame, &mut outer, &mut pockets)?;
    let mut model = Model {
        frame,
        stock,
        bosses: vec![],
        pockets,
        holes: vec![],
        cross_holes: vec![],
    };
    while !outer.is_empty() {
        let mut found = None;
        for (i, item) in outer.iter().enumerate() {
            let Profile::Round(d) = item.section else {
                unreachable!()
            };
            let on_top = item.bottom >= model.stock.top - EPS;
            let below = item.top <= model.stock.bottom + EPS;
            ensure!(on_top || below, "Overlapping stock");
            if model.solids().any(|s| {
                let gap = if on_top {
                    item.bottom - s.top
                } else {
                    s.bottom - item.top
                };
                gap.abs() < EPS && s.section.surrounds(d)
            }) {
                found = Some(i);
                break;
            }
        }
        let item = outer.remove(found.context("Disconnected or overhanging boss")?);
        for previous in &model.bosses {
            if item.top.min(previous.top) - item.bottom.max(previous.bottom) > EPS {
                let (Profile::Round(a), Profile::Round(b)) = (&item.section, &previous.section)
                else {
                    unreachable!()
                };
                ensure!(a.apart(*b), "Overlapping bosses");
            }
        }
        model.bosses.push(item);
    }
    model.add_bores(inner)?;
    model.transverse(caps.openings, &cross_walls)?;
    // Side drilling removes flux through the curved wall, not either end cap.
    caps.volume -= model.cross_holes.iter().map(CrossHole::volume).sum::<f64>();
    let volume = model.volume()?;
    ensure!(
        volume > EPS && (volume - caps.volume).abs() < 1e-4 + volume * 1e-7,
        "Wall/cap integral mismatch"
    );
    if let Some(raw) = body.volume {
        ensure!(
            (volume - raw).abs() < 0.001 + volume * 1e-4,
            "Source volume mismatch ({volume} vs {raw} mm3)"
        )
    }
    Ok(model)
}

pub(super) fn recover(body: &Body, p: &Reconstruct) -> Result<Value> {
    let axes = if let Some(axis) = p.axis {
        vec![axis]
    } else if let Some(w) = body.walls.first() {
        let mut dirs = vec![sub(w.b, w.a)];
        for v in &body.walls {
            let dir = unit(sub(v.b, v.a))?;
            if dirs.len() < 3
                && dirs
                    .iter()
                    .all(|&n| !parallel(unit(n).unwrap_or_default(), dir))
            {
                dirs.push(dir)
            }
        }
        dirs
    } else {
        vec![[0., 0., 1.], [0., 1., 0.], [1., 0., 0.]]
            .into_iter()
            .chain(body.planes.iter().map(|f| f.n))
            .collect()
    };
    let mut reason = None;
    for mut axis in axes {
        if p.axis.is_none() {
            let k = (0..3)
                .max_by(|&i, &j| axis[i].abs().total_cmp(&axis[j].abs()))
                .unwrap_or(2);
            if axis[k] < 0. {
                axis = mul(axis, -1.)
            }
        }
        let direction = p.x_direction.or_else(|| {
            let n = unit(axis).ok()?;
            body.walls
                .iter()
                .map(|w| sub(w.b, w.a))
                .find(|&d| dot(n, d).abs() < 1e-7)
        });
        let attempt = Frame::new(axis, direction).and_then(|f| reconstruct(body, f));
        match attempt {
            Ok(mut model) => {
                let volume = model.volume()?;
                model.check_pockets()?;
                let stages = model.resize(
                    p.bores.as_deref().unwrap_or_default(),
                    p.bore_stages.as_deref().unwrap_or_default(),
                )?;
                model.check_pockets()?;
                model.check_transverse()?;
                let mut result = recipe::plan(&model, p)?;
                result["source_volume_mm3"] = json!(volume);
                result["measured_source_volume_mm3"] = json!(body.volume);
                result["model"] = json!(model);
                result["bore_stages"] = json!(stages);
                return Ok(result);
            }
            Err(e) => {
                reason.get_or_insert(e);
            }
        }
    }
    Err(reason.unwrap_or_else(|| anyhow::anyhow!("No extrusion axis")))
}
