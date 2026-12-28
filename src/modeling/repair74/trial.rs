use super::*;

fn snapshot(x: &Ctx<'_>, p: &ImportRepair) -> Result<Value> {
    let (sha, version) = source_state(x, &p.document_id)?;
    let reviewed = if p.stitching() {
        stitch::review(x, p, &sha, &version)?
    } else {
        p.review(x)?.report
    };
    Ok(json!({"source_sha256":sha,"version":version,"selection":reviewed}))
}
pub(super) fn source_state(x: &Ctx<'_>, document_id: &str) -> Result<(String, String)> {
    ensure!(
        target(x.a, document_id, &[PART])?.same(x.d)?
            && x.d.flag("IsModifiable")?
            && !x.d.flag("Dirty")?
            && x.a
                .obj("TransactionManager")?
                .pending_transaction()?
                .is_none(),
        "Use an idle, saved and active IPT without unsaved changes"
    );
    let sha = files::digest(&files::path(x.d, "ipt")?)?;
    Ok((sha, x.c.text("ModelGeometryVersion")?))
}
fn compare(a: &Value, b: &Value) -> Result<()> {
    for k in [
        "geometry_sha256",
        "method",
        "feature_count",
        if a["method"] == "stitch_sheets" {
            "feature_keys"
        } else {
            "feature_key"
        },
        "faces",
        "edges",
        "shells",
        "closed",
        "validation_level",
    ] {
        ensure!(
            !a[k].is_null() && a[k] == b[k],
            "Repaired topology differs on {k}"
        );
    }
    if a["method"] == "stitch_sheets" {
        ensure!(
            a["selection"].is_object()
                && a["selection"] == b["selection"]
                && a["knit_count"] == b["knit_count"]
                && a["patch_count"] == b["patch_count"],
            "Stitch plan changed after reopening"
        );
    }
    if a["method"] == "patch_stitch" || a["method"] == "stitch_sheets" {
        ensure!(
            a["base_faces_sha256"].is_string() && a["base_faces_sha256"] == b["base_faces_sha256"],
            "Original sheet geometry differs after reopening"
        );
    }
    for k in ["area_mm2", "volume_mm3"] {
        ensure!(
            close(
                a[k].as_f64().context("Missing measurement")?,
                b[k].as_f64().context("Missing measurement")?
            ),
            "Repaired solid differs on {k}"
        );
    }
    for k in ["/center_mm", "/bounds_mm/min", "/bounds_mm/max"] {
        let read = |v: &Value| -> Result<P3> {
            Ok(serde_json::from_value(
                v.pointer(k).context("Missing point")?.clone(),
            )?)
        };
        ensure!(
            select::distance(read(a)?, read(b)?) <= 1e-5,
            "Repaired solid moved at {k}"
        );
    }
    Ok(())
}
fn private(
    x: &Ctx<'_>,
    p: &ImportRepair,
    state: &Value,
    dir: &Path,
) -> Result<(Value, Option<Obj>)> {
    let input = dir.join("Input.ipt");
    let output = dir.join("Repaired.ipt");
    let file = files::path(x.d, "ipt")?;
    let sha = state["source_sha256"]
        .as_str()
        .context("Missing file identity")?;
    files::duplicate(
        &BTreeMap::from([(file.clone(), sha.to_owned())]),
        &file,
        &input,
    )?;
    let before = &state["selection"];
    let candidate = if p.heal() {
        Some(
            files::run(x.a, &input, |q| p.candidate(q, before))
                .context("Private face healing failed")?,
        )
    } else {
        None
    };
    let edited = files::run(x.a, &input, |q| {
        let result = p.apply(q, before, candidate.as_ref().map(|v| &v.0))?;
        if let Some((_, hash)) = &candidate {
            ensure!(
                result["geometry_sha256"].as_str() == Some(hash.as_str()),
                "Redefine differs from the healed solid"
            );
        }
        files::save_copy(q.d, &input, &output)?;
        Ok(result)
    })
    .context("Apply repair to an isolated IPT")?;
    fs::remove_file(&input)?;
    let mut reopened = files::run(x.a, &output, |q| {
        ensure!(!q.d.flag("Dirty")?, "Repair changed on load");
        if p.stitching() {
            stitch::inspect(q, p, before, &edited["selection"])
        } else {
            p.inspect(q, before)
        }
    })
    .context("Check reopened repair")?;
    compare(&edited, &reopened)?;
    reopened["reopened"] = json!(true);
    Ok((reopened, candidate.map(|v| v.0)))
}

pub(super) fn run(a: &Obj, p: ImportRepair, export: bool) -> Result<Value> {
    p.validate()?;
    let d = target(a, &p.document_id, &[PART])?;
    let c = d.obj("ComponentDefinition")?;
    let x = Ctx { a, d: &d, c: &c };
    let tm = a.obj("TransactionManager")?;
    let docs = a.obj("Documents")?;
    let n = docs.int("Count")?;
    let history = History::read(&tm)?;
    let state = snapshot(&x, &p)?;
    let source = references::hash(&serde_json::to_vec(&(
        "import-repair-v2",
        &p.document_id,
        &state,
        &history,
    ))?);
    ensure!(
        p.expected_identity
            .as_ref()
            .is_none_or(|v| v.starts_with(&source[..32])),
        "Stale repair identity"
    );
    let mut work = tempfile::Builder::new();
    work.prefix("repair-");
    let dir = if export {
        work.tempdir_in(output_dir()?)?
    } else {
        work.tempdir()?
    };
    let silent = a.flag("SilentOperation")?;
    a.set("SilentOperation", true)?;
    let (preview, candidate) = files::with_cleanup(
        || private(&x, &p, &state, dir.path()),
        || {
            a.set("SilentOperation", silent)?;
            ensure!(
                docs.int("Count")? == n
                    && History::read(&tm)? == history
                    && snapshot(&x, &p)? == state,
                "Source or history changed during repair trial"
            );
            Ok(())
        },
    )?;
    // Pin both the reviewed source and the actual reopened geometry. Check
    // the first half before repeating a costly trial on a stale document.
    let result = references::hash(&serde_json::to_vec(&(
        &source,
        &preview["geometry_sha256"],
        &preview["method"],
    ))?);
    let identity = format!("{}{}", &source[..32], &result[..32]);
    ensure!(
        p.expected_identity.as_ref().is_none_or(|v| v == &identity),
        "Stale repair result identity"
    );
    let mut reply = if p.commit {
        dir.close()?;
        ensure!(
            snapshot(&x, &p)? == state && History::read(&tm)? == history,
            "Source changed before commit"
        );
        transaction(a, &d, "MCP repair imported base", || {
            let result = p.apply(&x, &state["selection"], candidate.as_ref())?;
            compare(&preview, &result)?;
            Ok(result)
        })?
    } else {
        let mut reply = json!({"committed":false,"source_unchanged":true,"history_verified":true,"isolated_copy":true,"exported":export,"result":preview});
        if export {
            reply["path"] = json!(dir.path().join("Repaired.ipt"));
            reply["directory"] = json!(dir.keep());
        } else {
            dir.close()?;
            reply["rollback_verified"] = json!(true);
        }
        reply
    };
    reply["identity"] = json!(identity);
    reply["reviewed"] = state["selection"].clone();
    if p.stitching() {
        let selection = reply["result"]
            .as_object_mut()
            .and_then(|r| r.remove("selection"))
            .context("Missing confirmed stitch plan")?;
        reply["reviewed"]["selection"] = selection;
    }
    Ok(reply)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reject_unbounded_or_ambiguous_requests() -> Result<()> {
        let mut v = json!({"document_id":"ipt","repair":{"kind":"heal_faces","faces":[1],"max_area_mm2":7.0},"expected_volume_mm3":100.});
        let test = |v: &Value| {
            serde_json::from_value::<ImportRepair>(v.clone())
                .unwrap()
                .validate()
        };
        test(&v)?;
        for faces in [
            json!([]),
            json!([0]),
            json!([1, 1]),
            json!((1..=65).collect::<Vec<_>>()),
        ] {
            v["repair"]["faces"] = faces;
            assert!(test(&v).is_err());
        }
        v["repair"] = json!({"kind":"cap","max_perimeter_mm":0.});
        assert!(test(&v).is_err());
        v["repair"]["max_perimeter_mm"] = json!(20.);
        test(&v)?;
        v["commit"] = json!(true);
        assert!(test(&v).is_err());
        v["expected_identity"] = json!("0".repeat(64));
        test(&v)?;
        v["expected_volume_mm3"] = json!(0);
        assert!(test(&v).is_err());
        Ok(())
    }
    #[test]
    fn match_all_rims_again_after_each_native_patch() -> Result<()> {
        let rim = |z| rim::Opening {
            report: json!({"center_mm":[0,0,z],"radius_mm":2.}),
            edges: vec![],
        };
        let selected = [rim(2), rim(4), rim(6)];
        assert_eq!(reconcile(&selected, &[rim(6), rim(4), rim(2)])?, [2, 1, 0]);
        for other in [[rim(2), rim(4), rim(8)], [rim(4), rim(4), rim(6)]] {
            assert!(reconcile(&selected, &other).is_err());
            assert!(reconcile(&other, &selected).is_err());
        }
        Ok(())
    }
    #[test]
    fn require_every_rim_id_and_finite_material_limits() -> Result<()> {
        for (count, ids) in [
            (0, vec![]),
            (2, vec![1]),
            (2, vec![1, 1]),
            (2, vec![0, 2]),
            (1, vec![2]),
            (33, (1..=33).collect()),
        ] {
            assert!(check_ids(count, &ids).is_err());
        }
        check_ids(32, &(1..=32).rev().collect::<Vec<_>>())?;
        let mut request = ImportRepair {
            document_id: "ipt".into(),
            repair: ImportRepairAction::CapOpenings {
                expected_openings: 2,
                fill_openings: vec![2, 1],
                max_perimeter_mm: 40.,
                max_total_area_mm2: 200.,
            },
            expected_volume_mm3: 1000.,
            expected_identity: None,
            commit: false,
        };
        request.validate()?;
        for bad in [0., -1., 1e13, f64::NAN, f64::INFINITY] {
            for (perimeter, area) in [(bad, 200.), (40., bad)] {
                request.repair = ImportRepairAction::CapOpenings {
                    expected_openings: 2,
                    fill_openings: vec![1, 2],
                    max_perimeter_mm: perimeter,
                    max_total_area_mm2: area,
                };
                assert!(request.validate().is_err());
            }
        }
        Ok(())
    }
    #[test]
    fn tiny_repair_volume_is_bounded_relative_to_the_request() {
        assert!(volume_matches(1.00001e-5, 1e-5));
        assert!(!volume_matches(1.9e-5, 1e-5));
        assert!(!volume_matches(1e-8, 1e-5));
        assert!(volume_matches(1200.0001, 1200.));
        assert!(!volume_matches(1200.01, 1200.));
    }
    #[test]
    fn comparison_checks_topology_and_position() {
        let a = json!({"geometry_sha256":"stamp","method":"redefine","feature_key":"base","feature_count":1,"faces":6,"edges":12,"shells":1,"closed":true,"validation_level":7,"volume_mm3":1,"area_mm2":6,"center_mm":[0.5,0.5,0.5],"bounds_mm":{"min":[0,0,0],"max":[1,1,1]}});
        assert!(compare(&a, &a).is_ok());
        for k in [
            "faces",
            "volume_mm3",
            "area_mm2",
            "feature_key",
            "edges",
            "feature_count",
        ] {
            let mut b = a.clone();
            b[k] = json!(0);
            assert!(compare(&a, &b).is_err());
        }
        let mut b = a.clone();
        b["center_mm"][1] = json!(0.5001);
        assert!(compare(&a, &b).is_err());
    }
}
