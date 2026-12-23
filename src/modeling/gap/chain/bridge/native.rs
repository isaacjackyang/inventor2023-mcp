//! Called inside the existing part transaction. Endpoint links use
//! vertices, not copies of their coordinates.
use super::*;

fn endpoint(rail: &Rail<'_>, at_end: bool, expected: P3) -> Result<Obj> {
    let edge = if at_end {
        rail.edges.last()
    } else {
        rail.edges.first()
    }
    .context("Missing rail edge")?;
    let a = edge.obj("StartVertex")?;
    let b = edge.obj("StopVertex")?;
    let da = distance(xyz(&a.obj("Point")?)?, expected);
    let db = distance(xyz(&b.obj("Point")?)?, expected);
    ensure!(
        da.min(db) <= JOIN && da.max(db) > JOIN,
        "Cannot uniquely identify bridge vertex"
    );
    Ok(if da < db { a } else { b })
}

fn connectors(
    x: &Ctx<'_>,
    spec: &BridgeSpec,
    p: &Prepared<'_>,
) -> Result<(Option<Obj>, [Option<Obj>; 2])> {
    let mut result = [None, None];
    if p.layout.connectors.iter().all(Option::is_none) {
        return Ok((None, result));
    }
    let sk = x.c.obj("Sketches3D")?.make("Add", vec![])?;
    sk.set("Name", spec.helper().as_str())?;
    let lines = sk.obj("SketchLines3D")?;
    let [a, b] = &p.rails;
    for (i, link) in p.layout.connectors.iter().enumerate() {
        let Some([u, v]) = *link else { continue };
        let (start, end) = if i == 0 {
            (endpoint(a, true, u)?, endpoint(b, !p.layout.reverse, v)?)
        } else {
            (endpoint(b, p.layout.reverse, u)?, endpoint(a, false, v)?)
        };
        result[i] = Some(lines.make(
            "AddByTwoPoints",
            vec![start.as_arg(), end.as_arg(), false.into()],
        )?);
    }
    sk.call("Solve", vec![])?;
    for (line, pair) in result.iter().zip(p.layout.connectors) {
        if let (Some(l), Some([a, b])) = (line, pair) {
            let from = xyz(&l.obj("StartSketchPoint")?.obj("Geometry")?)?;
            let to = xyz(&l.obj("EndSketchPoint")?.obj("Geometry")?)?;
            ensure!(
                distance(a, from) <= JOIN
                    && distance(b, to) <= JOIN
                    && (l.number("Length")? * 10. - distance(a, b)).abs() <= JOIN,
                "Bridge connector moved while solving"
            );
        }
    }
    sk.set("Visible", false)?;
    Ok((Some(sk), result))
}

pub(super) struct Outline<'a> {
    pub outlines: Vec<&'a [P3]>,
    pub connectors: &'a [Option<[P3; 2]>],
    pub projected: f64,
    pub chains: Vec<&'a Chain<'a>>,
}

fn inspect_body(x: &Ctx<'_>, body: &Obj, layout: &Outline<'_>) -> Result<Value> {
    ensure!(!body.flag("IsSolid")?, "Expected a separate patch surface");
    let faces = body.obj("Faces")?;
    let count = faces.int("Count")?;
    ensure!(
        (1..=128).contains(&count),
        "Unexpected patch face count {count}"
    );
    let mut area = 0.;
    for i in 1..=count {
        area += faces.item(i)?.obj("Evaluator")?.number("Area")? * 100.;
    }
    ensure!(area.is_finite() && area > 1e-8, "Empty native patch");
    let edges = body.obj("Edges")?;
    let mut boundary = vec![];
    let n = edges.int("Count")?;
    ensure!((1..=256).contains(&n), "Unexpected patch edge count {n}");
    for i in 1..=n {
        let e = edges.item(i)?;
        if caps::free(&e)? {
            boundary.push(Native::new(x.a, e)?)
        }
    }
    ensure!(!boundary.is_empty(), "Missing patch boundary");
    if layout.outlines.len() > 1 {
        super::multi::verify_loops(&boundary, &layout.chains)?;
    }
    // Check in both directions so unexpected holes or extra edges cannot
    // pass solely because the requested outline was present.
    let deadline = Instant::now() + Duration::from_secs(30);
    let mut reverse_worst = 0_f64;
    let mut reverse_samples = 0;
    let links: Vec<_> = layout
        .connectors
        .iter()
        .flatten()
        .map(|&ends| Link {
            native: None,
            ends,
            length: distance(ends[0], ends[1]),
            id: 1,
            reversed: false,
        })
        .collect();
    for edge in &boundary {
        for t in [0., 0.25, 0.5, 0.75, 1.] {
            ensure!(Instant::now() < deadline, "Bridge verification time limit");
            let pt = edge.point(t)?;
            let mut best = f64::INFINITY;
            for link in links
                .iter()
                .chain(layout.chains.iter().flat_map(|chain| chain.links.iter()))
            {
                best = best.min(link.project(pt)?.gap);
                if best <= 1e-8 {
                    break;
                }
            }
            ensure!(
                best <= 1e-4,
                "Unexpected patch boundary point {best} mm from the selected outline"
            );
            reverse_worst = reverse_worst.max(best);
            reverse_samples += 1;
        }
    }
    let mut worst = 0_f64;
    let mut samples = 0;
    let check = layout
        .outlines
        .iter()
        .flat_map(|points| points.iter().step_by(points.len().div_ceil(48)).copied())
        .chain(
            layout
                .connectors
                .iter()
                .flatten()
                .flat_map(|&[a, b]| [a, b, std::array::from_fn(|i| (a[i] + b[i]) * 0.5)]),
        );
    for point in check {
        ensure!(Instant::now() < deadline, "Bridge verification time limit");
        let mut best = f64::INFINITY;
        for edge in &boundary {
            best = best.min(edge.project(point)?.gap);
            if best <= 1e-8 {
                break;
            }
        }
        ensure!(
            best <= 1e-4,
            "Patch misses a preview boundary sample by {best} mm"
        );
        samples += 1;
        worst = worst.max(best);
    }
    Ok(
        json!({"area_mm2":area,"face_count":count,"boundary_edges":boundary.len(),"verified_points":samples,"loop_count":layout.outlines.len(),
        "reverse_boundary_samples":reverse_samples,"max_reverse_sample_error_mm":reverse_worst,
        "max_boundary_sample_error_mm":worst,"area_minus_projected_mm2":area-layout.projected}),
    )
}

pub(super) fn create(x: &Ctx<'_>, spec: &BridgeSpec, p: Prepared<'_>) -> Result<Value> {
    let (helper, lines) = connectors(x, spec, &p)?;
    let objects = x.collection()?;
    let append = |o: &Obj| -> Result<()> {
        objects.call("Add", vec![o.as_arg()])?;
        Ok(())
    };
    for edge in &p.rails[0].edges {
        append(edge)?
    }
    if let Some(line) = &lines[0] {
        append(line)?
    }
    let second = &p.rails[1].edges;
    for i in 0..second.len() {
        append(
            &second[if p.layout.reverse {
                i
            } else {
                second.len() - 1 - i
            }],
        )?;
    }
    if let Some(line) = &lines[1] {
        append(line)?
    }
    let patches = x.features()?.obj("BoundaryPatchFeatures")?;
    let def = patches.make("CreateBoundaryPatchDefinition", vec![])?;
    let path = def
        .obj("BoundaryPatchLoops")?
        .make("Add", vec![objects.as_arg()])?;
    let tangent = spec.tangent.unwrap_or_default();
    for (side, &smooth) in p.rails.iter().zip(&tangent) {
        let code = if smooth { 63490 } else { 63489 };
        for edge in &side.edges {
            path.call("SetBoundaryCondition", vec![edge.as_arg(), code.into()])?;
            ensure!(
                i32::try_from(&path.call("GetBoundaryCondition", vec![edge.as_arg()])?)? == code,
                "Boundary condition was not retained"
            );
        }
    }
    let geometry = Outline {
        outlines: vec![&p.layout.outline],
        connectors: &p.layout.connectors,
        projected: p.layout.projected,
        chains: p.rails.iter().map(|r| &r.chain).collect(),
    };
    let mut result = commit(x, &patches, &def, &spec.name, &geometry)?;
    result["helper_sketch"] = json!(helper.map(|s| s.text("Name")).transpose()?);
    result["tangent"] = json!(tangent);
    result["preview"] = p.layout.report;
    Ok(result)
}
pub(super) fn commit(
    x: &Ctx<'_>,
    patches: &Obj,
    def: &Obj,
    name: &str,
    geometry: &Outline<'_>,
) -> Result<Value> {
    let feature = patches.make("Add", vec![def.as_arg()])?;
    let mut result = finish_feature(feature.clone(), name)?;
    ensure!(
        bool::try_from(&x.d.call("Update2", vec![false.into()])?)?
            && !x.d.flag("RequiresUpdate")?,
        "Patch rebuild failed"
    );
    ensure!(
        feature.int("HealthStatus")? == 11778,
        "Boundary patch is unhealthy"
    );
    let loops = feature.obj("Definition")?.obj("BoundaryPatchLoops")?;
    ensure!(
        loops.int("Count")? as usize == geometry.outlines.len(),
        "Patch lost or gained loops"
    );
    let bodies = feature.obj("SurfaceBodies")?;
    ensure!(bodies.int("Count")? == 1, "Expected one patch body");
    result["body"] = inspect_body(x, &bodies.item(1)?, geometry)?;
    result["health"] = json!(feature.int("HealthStatus")?);
    Ok(result)
}
