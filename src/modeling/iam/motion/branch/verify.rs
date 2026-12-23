use super::*;

fn file_path(file: &Obj) -> Result<PathBuf> {
    Ok(local(&file.text("FullFileName")?, &["iam", "ipt"])?.into())
}
fn graph(d: &Obj) -> Result<BTreeSet<PathBuf>> {
    let root = d.obj("File")?;
    let refs = root.obj("AllReferencedFiles")?;
    let n = refs.int("Count")?;
    ensure!(
        (1..=512).contains(&n),
        "Expected a resolved assembly with up to 512 references"
    );
    let mut all = BTreeSet::new();
    for i in 0..=n {
        let file = if i == 0 { root.clone() } else { refs.item(i)? };
        let path = file_path(&file)?;
        let descriptors = file.obj("ReferencedFileDescriptors")?;
        for j in 1..=descriptors.int("Count")? {
            let r = descriptors.item(j)?;
            ensure!(
                !r.flag("ReferenceMissing")?
                    && !r.flag("ReferenceDisabled")?
                    && !r.flag("ReferenceInternalNameDifferent")?,
                "Missing, disabled or mismatched reference in {}",
                path.display()
            );
        }
        all.insert(path);
    }
    Ok(all)
}
pub(super) fn inventory(d: &Obj) -> Result<Sources> {
    graph(d)?
        .into_iter()
        .map(|p| Ok((p.clone(), files::digest(&p)?)))
        .collect()
}
pub(super) fn private(d: &Obj, dir: &Path) -> Result<()> {
    for p in graph(d)? {
        ensure!(
            p.parent() == Some(dir),
            "A private reference resolved outside the package: {}",
            p.display()
        );
    }
    let docs = d.obj("AllReferencedDocuments")?;
    for i in 1..=docs.int("Count")? {
        let doc = typed(docs.item(i)?)?;
        ensure!(
            file_path(&doc)?.parent() == Some(dir),
            "Inventor reused a document outside the private copy"
        );
    }
    Ok(())
}
fn member_file(m: &Member) -> Result<&Path> {
    let name = m
        .reference
        .as_deref()
        .context("Occurrence lacks a file reference")?;
    Ok(Path::new(name.split_once('<').map_or(name, |v| v.0)))
}
pub(super) fn source<'a>(m: &Member, sources: &'a Sources) -> Result<&'a Path> {
    let path = member_file(m)?;
    let resolved = local(files::text(path)?, &["iam", "ipt"])?;
    sources
        .get_key_value(Path::new(&resolved))
        .map(|(p, _)| p.as_path())
        .context("Component missing from file graph")
}
pub(super) fn identity(scene: &Scene, d: &Obj) -> Result<Value> {
    let all = inventory(d)?;
    let mut digests = BTreeMap::new();
    for (p, h) in &all {
        ensure!(
            digests.insert(files::basename(p)?, h).is_none(),
            "Ambiguous package filenames"
        );
    }
    let mut rows = BTreeMap::new();
    for m in &scene.members {
        let file = files::basename(source(m, &all)?)?;
        let row = json!({"path":m.path,"file":file,"key":m.key,"model_state":m.model_state,
            "flexible":m.flexible,"suppressed":m.suppressed,"grounded":m.grounded});
        rows.insert(&m.path, row);
    }
    let state = current_state(&d.obj("ComponentDefinition")?)?;
    let rows = rows.into_values().collect::<Vec<_>>();
    let signature = hash(&(&state, &digests, &rows))?;
    Ok(json!({"identity_sha256":signature,"occurrences":rows,"files":digests,"root_state":state}))
}

fn state_descendant(path: &[String], changes: &[BranchChange], original: &[Member]) -> bool {
    // A redundant state alongside a flexibility edit must never exempt
    // the selected owner's children from pose and reference checks.
    changes.iter().any(|c| {
        c.model_state.is_some()
            && path.len() > c.path.len()
            && path.starts_with(&c.path)
            && original
                .iter()
                .any(|m| m.path == c.path && m.model_state != c.model_state)
    })
}
fn verify_member(
    old: &Member,
    now: &Member,
    change: Option<&BranchChange>,
    same_keys: bool,
) -> Result<()> {
    let p = &old.path;
    let expected_state = change
        .and_then(|c| c.model_state.as_ref())
        .or(old.model_state.as_ref());
    let expected_flex = change.and_then(|c| c.flexible).or(old.flexible);
    ensure!(
        old.part == now.part && old.suppressed == now.suppressed && old.grounded == now.grounded,
        "Changed component type, suppression or grounding at {p:?}"
    );
    ensure!(
        expected_state == now.model_state.as_ref() && expected_flex == now.flexible,
        "Unexpected state or flexibility at {p:?}, got {:?} / {:?}",
        now.model_state,
        now.flexible
    );
    ensure!(
        !same_keys || old.key == now.key,
        "An unselected occurrence changed identity at {p:?}"
    );
    ensure!(
        old.suppressed || old.pose.zip(now.pose).is_some_and(|(a, b)| a.near(&b)),
        "Unexpected movement at {p:?}"
    );
    Ok(())
}

pub(super) fn compare(
    scene: &Scene,
    r: &BranchReview,
    changes: &[BranchChange],
    dir: &Path,
) -> Result<()> {
    ensure!(
        scene.layout.constraints == r.scene.layout.constraints
            && scene.layout.joints == r.scene.layout.joints,
        "Root assembly constraints or joints changed"
    );
    for from in &r.scene.members {
        let p = &from.path;
        if state_descendant(p, changes, &r.scene.members) {
            continue;
        }
        let now = scene.member(p)?;
        let change = changes.iter().find(|c| &c.path == p);
        let replaced = r.copies.keys().any(|k| p.starts_with(k));
        verify_member(from, now, change, !replaced)?;
        let filename = match r.copies.get(p) {
            Some(new) => new.as_str(),
            None => files::basename(member_file(from)?)?,
        };
        let path = member_file(now)?;
        ensure!(
            path == dir.join(filename),
            "Incorrect component reference at {p:?}: {}",
            path.display()
        );
    }
    for m in &scene.members {
        if !state_descendant(&m.path, changes, &r.scene.members) {
            r.scene.member(&m.path)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample() -> Member {
        Member {
            path: vec!["West".to_string(), "A".to_string()],
            key: "old".to_string(),
            reference: Some("C:/work/Rail.iam<Service>".into()),
            suppressed: false,
            part: false,
            pose: Some(Pose {
                translation_mm: [5., 2., 1.],
                rotation: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            }),
            grounded: Some(true),
            flexible: Some(true),
            model_state: Some("[Primary]".to_string()),
        }
    }
    #[test]
    fn isolates_visibility_scope_and_unrequested_changes() -> Result<()> {
        let before = sample();
        assert_eq!(member_file(&before)?, Path::new("C:/work/Rail.iam"));
        let mut after = sample();
        let edit = BranchChange {
            path: after.path.clone(),
            flexible: Some(false),
            model_state: Some("Service".into()),
        };
        after.flexible = Some(false);
        after.model_state = Some("Service".to_string());
        after.key = "private".into();
        assert!(verify_member(&before, &after, None, false).is_err());
        assert!(verify_member(&before, &after, Some(&edit), true).is_err());
        verify_member(&before, &after, Some(&edit), false)?;
        after.pose.as_mut().unwrap().translation_mm[0] += 0.1;
        assert!(verify_member(&before, &after, Some(&edit), false).is_err());
        let sub = vec!["West".into(), "A".into(), "Shield".into()];
        let original = std::slice::from_ref(&before);
        assert!(state_descendant(
            &sub,
            std::slice::from_ref(&edit),
            original
        ));
        assert!(!state_descendant(
            &before.path,
            std::slice::from_ref(&edit),
            original
        ));
        assert!(!state_descendant(
            &["East".into(), "A".into(), "Shield".into()],
            &[edit],
            original
        ));
        Ok(())
    }

    #[test]
    fn redundant_state_keeps_rigid_descendants_in_scope() {
        let before = sample();
        let path = vec!["West".into(), "A".into(), "Slide".into()];
        let change = BranchChange {
            path: before.path.clone(),
            flexible: Some(false),
            model_state: before.model_state.clone(),
        };
        assert!(!state_descendant(&path, &[change], &[before]));
    }
}
