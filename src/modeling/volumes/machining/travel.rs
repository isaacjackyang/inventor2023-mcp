//! Planar normal sweeps and turns about local X. Work in the cut frame,
//! with signed arc turns toward local +Y from the starting +Z tangent.
use super::*;
mod envelope;
mod mesh;
pub(super) mod spatial;
use mesh::Piece;

#[derive(Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub(super) enum Segment {
    Line {
        length_mm: f64,
    },
    /// Signed turn toward local +Y for positive angles. Tangent to the previous segment.
    Arc {
        radius_mm: f64,
        angle_deg: f64,
    },
}
#[derive(Clone, Copy)]
struct Station {
    center: P2,
    beta: f64,
}
impl Station {
    fn at(self, offset: f64) -> P2 {
        let (s, c) = self.beta.sin_cos();
        [self.center[0] + offset * c, self.center[1] - offset * s]
    }
    fn walk(self, length: f64, turn: f64) -> Self {
        let beta = self.beta + turn;
        let center = if turn == 0. {
            let (s, c) = self.beta.sin_cos();
            [self.center[0] + length * s, self.center[1] + length * c]
        } else {
            let (s, c) = (self.beta + turn / 2.).sin_cos();
            let chord = 2. * (length / turn) * (turn / 2.).sin();
            [self.center[0] + chord * s, self.center[1] + chord * c]
        };
        Self { center, beta }
    }
}
pub(super) struct Leg {
    pub mid: Option<P2>,
    pub end: P2,
    pub turn: f64,
    pub length: f64,
}
struct Motion {
    stations: Vec<Station>,
    legs: Vec<Leg>,
    full: bool,
    length: f64,
    // Integral of ds - y*d(beta) along the path, adjusted for reversed revolutions.
    y_weight: f64,
    max_sag: f64,
    bands: Vec<Band>,
}
struct Band {
    radius: f64,
    angle: f64,
    count: usize,
    outward: f64,
}

fn offset_span(plan: &Plan) -> P2 {
    plan.rings
        .iter()
        .flat_map(|r| r.points.iter())
        .fold([0., 0.], |[lo, hi], p| [lo.min(p[1]), hi.max(p[1])])
}
impl Motion {
    fn new(profile: &Footprint, span: P2, chord: f64) -> Result<Self> {
        let mut current = Station {
            center: [0.; 2],
            beta: 0.,
        };
        let mut motion = Self {
            stations: vec![current],
            legs: vec![],
            length: 0.,
            y_weight: 0.,
            full: false,
            max_sag: 0.,
            bands: vec![],
        };
        let mut cells = vec![];
        let sweep = matches!(profile, Footprint::Sweep { .. });
        let mut append = |length: f64, turn: f64, radius: f64| -> Result<()> {
            let start = current;
            let max_r = (radius - span[0]).abs().max((radius - span[1]).abs());
            let n = if turn == 0. {
                1
            } else {
                let step = (4. * (0.5 * chord / max_r).min(1.).sqrt().asin()).min(0.1);
                (turn.abs() / step).ceil().max(1.) as usize
            };
            ensure!(
                n <= 2048 && motion.stations.len() + n <= 2049,
                "Over 2048 path intervals. Increase chord_mm or shorten the path"
            );
            if turn != 0. {
                let angle = turn.abs() / n as f64;
                motion.max_sag = motion.max_sag.max(2. * max_r * (angle / 4.).sin().powi(2));
                motion.bands.push(Band {
                    radius,
                    angle,
                    count: n,
                    outward: if sweep { -turn.signum() } else { 1. },
                });
            }
            for i in 1..=n {
                let q = i as f64 / n as f64;
                let next = start.walk(length * q, turn * q);
                check::coord(next.center)?;
                if sweep {
                    envelope::extend(&mut cells, current, next, span, radius)?;
                }
                current = next;
                motion.stations.push(next);
            }
            motion.legs.push(Leg {
                mid: (turn != 0.).then(|| start.walk(length / 2., turn / 2.).center),
                end: current.center,
                turn,
                length,
            });
            motion.length += length;
            motion.y_weight += if sweep { -turn } else { turn.abs() };
            Ok(())
        };
        match profile {
            Footprint::Revolve { angle_deg, .. } => {
                ensure!(
                    span[0] >= 0. && span[1] > 0.,
                    "Revolve profile requires nonnegative local Y"
                );
                ensure!(
                    angle_deg.abs() >= 1e-5 && angle_deg.abs() <= 360.,
                    "Use a signed revolution of 0.00001 to 360 degrees"
                );
                append(0., -angle_deg.to_radians(), 0.)?;
                motion.full = angle_deg.abs() == 360.;
                if motion.full {
                    motion.stations.pop();
                }
            }
            Footprint::Sweep { segments, .. } => {
                ensure!(
                    (1..=128).contains(&segments.len()),
                    "Supply 1-128 tangent path segments"
                );
                for part in segments {
                    match *part {
                        Segment::Line { length_mm } => {
                            positive(length_mm)?;
                            append(length_mm, 0., 0.)?;
                        }
                        Segment::Arc {
                            radius_mm,
                            angle_deg,
                        } => {
                            positive(radius_mm)?;
                            ensure!(
                                angle_deg.abs() >= 1e-5 && angle_deg.abs() < 360.,
                                "Invalid sweep turn"
                            );
                            let turn = angle_deg.to_radians();
                            ensure!(
                                radius_mm
                                    > if turn > 0. {
                                        span[1] + 1e-6
                                    } else {
                                        -span[0] + 1e-6
                                    },
                                "Profile reaches the bend center"
                            );
                            append(radius_mm * turn.abs(), turn, radius_mm * turn.signum())?;
                        }
                    }
                }
            }
            _ => bail!("Expected revolve or sweep"),
        }
        Ok(motion)
    }
}

pub(super) struct Travel {
    pub legs: Vec<Leg>,
    pub spatial: Option<spatial::Data>,
    pub report: Value,
    pieces: Vec<Piece>,
}
fn world(frame: &Frame, yz: P2) -> P3 {
    add(frame.origin, add(mul(frame.y, yz[0]), mul(frame.z, yz[1])))
}
impl Travel {
    pub fn prepare(
        profile: &Footprint,
        plan: &Plan,
        frame: &Frame,
        copies: &pattern::Copies,
        chord: f64,
    ) -> Result<Self> {
        let motion = Motion::new(profile, offset_span(plan), chord)?;
        let n = motion.stations.len();
        let points = plan.rings.iter().map(|r| r.points.len()).sum::<usize>();
        ensure!(
            (n + 1) * points * copies.active().count() <= 125000,
            "Too many swept facets. Increase chord_mm or reduce path complexity"
        );
        let mut pieces = vec![];
        let mut boxes = vec![];
        for pose in copies.active() {
            let mut area = envelope::Box3::empty();
            for &outer in &plan.outer {
                let region = mesh::build(&motion, frame, pose, plan, outer)?;
                area.include(&region.range);
                pieces.push(region);
            }
            ensure!(
                boxes.iter().all(|other| area.separate(other)),
                "Swept pattern envelopes overlap or touch. Increase spacing"
            );
            boxes.push(area);
        }
        let seed = &pieces[..plan.outer.len()];
        let exact = seed.iter().map(|r| r.exact).sum::<f64>();
        let faceted = seed.iter().map(|r| r.surface.volume).sum::<f64>();
        let legs = motion
            .legs
            .iter()
            .map(|leg| {
                json!({"length_mm":leg.length,"turn_deg":leg.turn.to_degrees(),
             "mid_world_mm":leg.mid.map(|v|world(frame,v)),"end_world_mm":world(frame,leg.end)})
            })
            .collect::<Vec<_>>();
        let last = motion.stations.last().context("No stations")?;
        let mut report = json!({"seed_volume_mm3":exact,"active_volume_mm3":exact*copies.active().count() as f64,
            "seed_mesh_mm3":faceted,"max_sagitta_mm":motion.max_sag,"intervals":n-usize::from(!motion.full),
            "profile_volume_mm3":seed.iter().map(|r|r.exact).collect::<Vec<_>>(),
            "mesh_error_mm3":seed.iter().map(|r|[-r.excess,r.missing]).collect::<Vec<_>>()});
        match profile {
            Footprint::Revolve { angle_deg, .. } => {
                report["kind"] = json!("revolve");
                report["axis_origin_mm"] = json!(frame.origin);
                report["axis_direction"] = json!(frame.x);
                report["angle_deg"] = json!(angle_deg);
                report["full"] = json!(motion.full);
            }
            Footprint::Sweep { .. } => {
                report["kind"] = json!("sweep");
                report["start_world_mm"] = json!(frame.origin);
                report["path_length_mm"] = json!(motion.length);
                report["end_tangent"] = json!(add(
                    mul(frame.y, last.beta.sin()),
                    mul(frame.z, last.beta.cos())
                ));
                report["segments"] = json!(legs);
            }
            _ => bail!("Unexpected path kind"),
        }
        Ok(Self {
            legs: motion.legs,
            spatial: None,
            report,
            pieces,
        })
    }
    pub fn count(&self) -> usize {
        self.pieces.len()
    }
    pub fn estimate(&self, stock: &Surface, mesh: &Facets) -> Result<Estimate> {
        let bounds = envelope::Box3::from_mesh(mesh, 0.);
        let cuts = self
            .pieces
            .iter()
            .map(|p| p.intersection(stock, &bounds))
            .collect::<Result<Vec<_>>>()?;
        let n = cuts.len();
        Ok(Estimate {
            volume: stock.volume,
            cuts,
            recesses: vec![[0.; 2]; n],
            tips: vec![[0.; 2]; n],
            contained: vec![false; n],
            stock: vec![0.; n],
        })
    }
}

#[cfg(test)]
mod tests;
