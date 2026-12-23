//! Native path patterns and arc-length station checks on saved or active parts.
mod invert;
use super::*;
use check::{Symbols, index, indices};
use select::{distance, unit};
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Route {
    Edge {
        body: i32,
        edge: i32,
    },
    Planar {
        sketch: String,
        curves: Vec<EntityRef>,
    },
    Spatial {
        path: String,
        segments: Option<Vec<PathSegment3d>>,
    },
}
pub(super) fn planar_curves(curves: &[EntityRef]) -> Result<usize> {
    let n = planar::selection(curves)?;
    ensure!(
        curves.iter().all(|r| r.kind != Element::Point),
        "Path cannot contain sketch points"
    );
    Ok(n)
}
pub(super) fn planar_path(x: &Ctx<'_>, sketch: &str, curves: &[EntityRef]) -> Result<Obj> {
    let sk = x.sketch(sketch)?;
    let list = x.collection()?;
    for r in curves {
        let o = sk.obj(r.kind.collection())?.item(r.index)?;
        list.call("Add", vec![o.as_arg()])?;
    }
    x.features()?
        .make("CreateSpecifiedPath", vec![list.as_arg()])
}
impl Route {
    pub(super) fn validate(&self, s: &mut Symbols) -> Result<()> {
        match self {
            Self::Edge { body, edge } => {
                index(*body)?;
                index(*edge)?;
            }
            Self::Planar { sketch, curves } => {
                s.needs("sketch", sketch)?;
                s.budget += planar_curves(curves)?;
            }
            Self::Spatial { path, segments } => {
                PathSegment3d::validate_path(s, path, segments.as_deref(), &mut HashSet::new())?;
            }
        }
        Ok(())
    }
    pub(super) fn get(&self, x: &Ctx<'_>) -> Result<Obj> {
        match self {
            Self::Edge { body, edge } => x.body(*body)?.obj("Edges")?.item(*edge),
            Self::Planar { sketch, curves } => planar_path(x, sketch, curves),
            Self::Spatial { path, segments } => x.spatial_path(path, segments),
        }
    }
}
#[derive(Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum PathSpacing {
    Fixed {
        count: i32,
        pitch_mm: f64,
    },
    Fitted {
        count: i32,
        span_mm: f64,
    },
    FitPath {
        count: i32,
    },
    /// Cumulative distances from the seed, excluding 0. Creates one linked two-instance pattern per distance.
    Stations {
        distances_mm: Vec<f64>,
    },
}
impl PathSpacing {
    pub(super) fn validate(&self) -> Result<i32> {
        let n = match self {
            Self::Fixed { count, pitch_mm } => {
                positive(*pitch_mm)?;
                *count
            }
            Self::Fitted { count, span_mm } => {
                positive(*span_mm)?;
                *count
            }
            Self::FitPath { count } => *count,
            Self::Stations { distances_mm: v } => {
                ensure!(
                    (1..=128).contains(&v.len()),
                    "Supply 1-128 stations after the seed"
                );
                for &d in v {
                    positive(d)?;
                }
                ensure!(
                    v.windows(2).all(|w| w[0] < w[1]),
                    "Stations must strictly increase"
                );
                v.len() as i32 + 1
            }
        };
        ensure!(
            (2..=1000).contains(&n),
            "Use 2-1000 instances including the seed"
        );
        Ok(n)
    }
    pub(super) fn groups(&self) -> Vec<(i32, Option<f64>, i32)> {
        match self {
            Self::Fixed { count, pitch_mm } => vec![(*count, Some(*pitch_mm), 33537)],
            Self::Fitted { count, span_mm } => vec![(*count, Some(*span_mm), 33538)],
            Self::FitPath { count } => vec![(*count, None, 33539)],
            Self::Stations { distances_mm } => {
                distances_mm.iter().map(|&d| (2, Some(d), 33537)).collect()
            }
        }
    }
    fn distances(&self, total: f64, closed: bool) -> Result<Vec<f64>> {
        let n = self.validate()? as usize;
        let pitch = match self {
            Self::Fixed { pitch_mm, .. } => *pitch_mm,
            Self::Fitted { span_mm, .. } => *span_mm / (n - 1) as f64,
            Self::FitPath { .. } => total / if closed { n as f64 } else { (n - 1) as f64 },
            Self::Stations { .. } => 0.,
        };
        let ds = if let Self::Stations { distances_mm } = self {
            std::iter::once(0.)
                .chain(distances_mm.iter().copied())
                .collect::<Vec<_>>()
        } else {
            (0..n).map(|i| pitch * i as f64).collect()
        };
        ensure!(
            ds[n - 1] <= total + 1e-6,
            "Last station exceeds the path length of {total} mm"
        );
        ensure!(
            !closed || ds[n - 1] < total - 1e-6,
            "Closed path would duplicate the seed"
        );
        Ok(ds)
    }
}
request!(Stations{source:Source,target:BodyRef,edges:Vec<i32>,reverse_first:Option<bool>,spacing:PathSpacing,offset:Option<usize>});
struct Segment {
    eval: Obj,
    id: i32,
    reverse: bool,
    start: f64,
    length: f64,
    lo: f64,
    hi: f64,
}
impl Segment {
    fn at(&self, d: f64) -> Result<(P3, P3)> {
        let along = if self.reverse { self.length - d } else { d };
        let prediction = if along < 1e-8 {
            self.lo
        } else if along >= self.length - 1e-8 {
            self.hi
        } else {
            self.eval.parameter_at_mm(self.lo, along)?
        };
        let t = invert::checked_station([self.lo, self.hi], self.length, along, prediction, |p| {
            self.eval.length_mm(self.lo, p)
        })
        .with_context(|| format!("Curve station on edge {}", self.id))?;
        let dir = unit(self.eval.curve_value(t, true)?)?;
        Ok((
            self.eval.curve_value(t, false)?,
            if self.reverse { dir.map(|x| -x) } else { dir },
        ))
    }
}
pub fn curve_stations(p: Stations) -> Result<Value> {
    p.target.validate()?;
    indices(&p.edges)?;
    p.spacing.validate()?;
    p.source.read(|_,_,c|{
  let edges=p.target.get(c)?.obj("Edges")?;
  let mut path=vec![];let mut first=None;let mut prev=None;
  let mut total=0.;
  for &id in &p.edges{
   let eval=edges.item(id)?.obj("Evaluator")?;
   let [lo,hi]=eval.out_numbers::<2>("GetParamExtents")?;
   let a=eval.curve_value(lo,false)?;let b=eval.curve_value(hi,false)?;
   let length=eval.length_mm(lo,hi)?;
   ensure!(length>1e-6,"Edge {id} is degenerate");
   let reverse=match prev{
    None=>p.reverse_first.unwrap_or(false),
    Some(point)=>{
      let d=distance(point,a);let e=distance(point,b);
      ensure!(d.min(e)<=1e-5,"Disconnected edge {id}. Check edge order and reverse_first");
      e<d
    }
   };
   first.get_or_insert(if reverse{b}else{a});
   prev=Some(if reverse{a}else{b});
   path.push(Segment{eval,id,reverse,start:total,length,lo,hi});total+=length;
  }
  let closed=distance(first.context("Missing start")?,prev.context("Missing end")?)<=1e-5;
  let ds=p.spacing.distances(total,closed)?;
  let start=p.offset.unwrap_or(0).min(ds.len());let stop=(start+100).min(ds.len());
  let mut stations=vec![];
  for (i,&d) in ds.iter().enumerate().take(stop).skip(start){
    // At a junction return the outgoing tangent. At the final end use the incoming one.
    let segment=&path[path.partition_point(|s|s.start<=d+1e-8)-1];
    let (at,tangent)=segment.at((d-segment.start).clamp(0.,segment.length))?;
    stations.push(json!({"index":i+1,"edge":segment.id,"at_mm":at,"tangent":tangent,"station_mm":d}));
  }
  Ok(json!({"length_mm":total,"closed":closed,"total":ds.len(),"stations":stations,"next_offset":(stop<ds.len()).then_some(stop)}))
 })
}
#[test]
fn spacing_cases() -> Result<()> {
    let a = PathSpacing::FitPath { count: 4 };
    assert_eq!(a.distances(12., false)?, [0., 4., 8., 12.]);
    assert_eq!(a.distances(12., true)?, [0., 3., 6., 9.]);
    let b = PathSpacing::Stations {
        distances_mm: vec![1., 2., 5.],
    };
    assert_eq!(b.distances(6., false)?, [0., 1., 2., 5.]);
    assert_eq!(b.groups()[2], (2, Some(5.), 33537));
    assert!(b.distances(5., true).is_err());
    assert!(b.distances(4., false).is_err());
    Ok(())
}
