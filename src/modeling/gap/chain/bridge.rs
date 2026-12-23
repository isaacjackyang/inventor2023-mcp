//! Bridge two open chains with native boundary edges and connector lines.
//! Preserve the original edges and bind connectors to the end vertices.
use super::*;
mod caps;
mod multi;
pub use multi::*;
mod geometry;
pub use caps::*;
mod native;
use geometry::{Layout, Trace};

choices!(BridgePairing {
    Auto,
    Forward,
    Reverse
});
request!(BridgeEdge {
    target: BodyRef,
    edge: i32
});
request!(BridgeSpec{
    name:String,
    /// One to sixteen edges on the first rail, in connected order.
    first:Vec<BridgeEdge>,
    /// Opposite open rail. Edges may come from several work surfaces.
    second:Vec<BridgeEdge>,
    /// Maximum rail separation along normalized arc length, including approximation error.
    max_span_mm:f64,
    /// Arc-to-chord approximation per rail, default 0.01 mm.
    chord_error_mm:Option<f64>,
    /// Reverse the second traversal or allow automatic endpoint pairing.
    pairing:Option<BridgePairing>,
    /// Request tangent (G1) conditions per rail. False uses free (G0).
    tangent:Option<[bool;2]>
});
request!(BridgePlan {
    source: Source,
    bridge: BridgeSpec
});

struct Rail<'a> {
    edges: Vec<Obj>,
    chain: Chain<'a>,
    boundary: bool,
    keys: Vec<i32>,
}
impl<'a> Rail<'a> {
    fn read(app: &'a Obj, c: &Obj, items: &[BridgeEdge]) -> Result<Self> {
        let mut boundary = true;
        let mut edges = vec![];
        let mut keys = vec![];
        for e in items {
            let edge = e.target.get(c)?.obj("Edges")?.item(e.edge)?;
            boundary &= edge.obj("Faces")?.int("Count")? == 1;
            keys.push(edge.int("TransientKey")?);
            edges.push(edge);
        }
        let chain = Chain::build(edges.iter().map(|e| Native::new(app, e.clone())))?;
        Ok(Self {
            edges,
            chain,
            boundary,
            keys,
        })
    }
}
struct Prepared<'a> {
    rails: [Rail<'a>; 2],
    layout: Layout,
    fingerprint: String,
    eligible: bool,
}

impl BridgeSpec {
    fn helper(&self) -> String {
        format!("{}_Links", self.name)
    }
    pub(in crate::modeling) fn validate(&self) -> Result<()> {
        check::label(&self.name)?;
        check::label(&self.helper())?;
        ensure!(
            (1e-5..=1e6).contains(&self.max_span_mm),
            "Invalid max_span_mm"
        );
        ensure!(
            (1e-5..=10.).contains(&self.chord_error_mm.unwrap_or(0.01)),
            "Use chord_error_mm from 0.00001 through 10"
        );
        let mut seen = HashSet::new();
        for side in [&self.first, &self.second] {
            ensure!(
                (1..=MAX).contains(&side.len()),
                "Select 1..16 edges per bridge rail"
            );
            for e in side {
                e.target.validate()?;
                check::index(e.edge)?;
                ensure!(
                    seen.insert((e.target.work_surface, e.target.body, e.edge)),
                    "Repeated bridge edge"
                );
            }
        }
        Ok(())
    }
    fn spec(&self) -> Value {
        let side = |rail: &[BridgeEdge]| {
            rail.iter().map(|e|json!({"target":{"work_surface":e.target.work_surface,"body":e.target.body},"edge":e.edge})).collect::<Vec<_>>()
        };
        let pairing = match self.pairing.unwrap_or(BridgePairing::Auto) {
            BridgePairing::Auto => "auto",
            BridgePairing::Forward => "forward",
            BridgePairing::Reverse => "reverse",
        };
        json!({"name":self.name,"first":side(&self.first),"second":side(&self.second),
            "max_span_mm":self.max_span_mm,"chord_error_mm":self.chord_error_mm.unwrap_or(0.01),
            "tangent":self.tangent.unwrap_or_default(),"pairing":pairing})
    }
    fn prepare<'a>(&self, app: &'a Obj, c: &Obj, document: &str) -> Result<Prepared<'a>> {
        self.validate()?;
        let deadline = Instant::now() + Duration::from_secs(30);
        let left = Rail::read(app, c, &self.first).context("First rail")?;
        let right = Rail::read(app, c, &self.second).context("Second rail")?;
        let error = self.chord_error_mm.unwrap_or(0.01);
        let a = Trace::build(&left.chain, error, deadline).context("First rail")?;
        let b = Trace::build(&right.chain, error, deadline).context("Second rail")?;
        let layout = geometry::choose(
            &a,
            &b,
            self.pairing.unwrap_or(BridgePairing::Auto),
            self.max_span_mm,
        )?;
        let eligible = left.boundary && right.boundary;
        let fp = json!({"document":document,"geometry_version":c.text("ModelGeometryVersion")?,
            "spec":self.spec(),"keys":[left.keys,right.keys],"layout":layout.report,"boundary":eligible});
        let fingerprint = references::hash(&serde_json::to_vec(&fp)?);
        Ok(Prepared {
            rails: [left, right],
            layout,
            fingerprint,
            eligible,
        })
    }
    pub(in crate::modeling) fn create(&self, x: &Ctx<'_>, fp: &str) -> Result<Value> {
        let p = self.prepare(x.a, x.c, &id(x.d)?)?;
        ensure!(p.eligible, "Bridge requires single-face boundary edges");
        ensure!(
            p.fingerprint == fp,
            "Stale bridge preview. Re-run inventor_bridge_plan on the active part"
        );
        native::create(x, self, p)
    }
}

pub fn bridge_plan(p: BridgePlan) -> Result<Value> {
    p.bridge.validate()?;
    p.source.read(|app,_,c|{
        let document=p.source.document_id.as_deref();
        let plan=p.bridge.prepare(app,c,document.unwrap_or("offline"))?;
        let mut result=plan.layout.report;
        let mut blockers=vec![];
        if document.is_none(){blockers.push("Preview the active document before applying")}
        if !plan.eligible{blockers.push("Only single-face boundary edges can be used to create a bridge")}
        result["can_apply"]=json!(blockers.is_empty());
        result["surface_input"]=if blockers.is_empty(){json!({"edit":{"action":"bridge","bridge":p.bridge.spec(),"fingerprint":plan.fingerprint}})}else{Value::Null};
        result["blockers"]=json!(blockers);
        result["fingerprint"]=json!(plan.fingerprint);
        result["scope"]=json!("Sampled projection and arc-length strip for orientation and span checks. Not a kernel surface or a proof of no 3D intersections. Apply rechecks edge identities and geometry.");
        Ok(result)
    })
}
